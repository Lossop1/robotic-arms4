# -*- coding: utf-8 -*-
"""跑一段动作并逐拍落 CSV：每拍记 t、各轴 pos 与 target_pos。

在香橙派上跑：

    python3 bench_capture.py --deployment arm4-idle --kind quad45 --out /tmp/quad45.csv
    python3 bench_capture.py --deployment arm4-idle --kind base20 --out /tmp/base20.csv

机器配置来自 profile（默认 tools/profiles/r4.json），轴数/限位/counts 换算不再写死。
先写 CSV 再补 sidecar：参数读不回来或超时，最多丢掉参数，不会丢逐拍数据。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, '/home/orangepi/arm-tools')
sys.path.insert(0, str(Path(__file__).resolve().parent))
from drive_bus import TcpBus, UnixEtherCATBus  # noqa: E402
from robot_profile import DEFAULT_PROFILE, RobotProfile  # noqa: E402

HZ = 200.0
DT = 1.0 / HZ
PARAM_TIMEOUT = 1.0

# 一条测试记录该带的配置项：驱动器参数（逐轴读回）。
# 名字按已入库 sidecar 的格式统一成 <项>_<对象号>_<子索引>，值是十进制整数。
PARAMS = [
    ('0x2002', 1, 'input_mode_0x2002_1'),
    ('0x6060', 0, 'mode_set_0x6060'),
    ('0x6080', 0, 'vel_limit_0x6080'),
    ('0x60C5', 0, 'vel_ramp_0x60C5'),
    ('0x607F', 0, 'max_profile_vel_0x607F'),
    ('0x6091', 1, 'gear_0x6091_1'),
    ('0x6076', 0, 'rated_torque_0x6076'),
    ('0x6072', 0, 'max_torque_0x6072'),
    ('0x2008', 1, 'vel_kp_0x2008_1'),
    ('0x2008', 4, 'pos_kp_0x2008_4'),
    ('0x2008', 5, 'pos_ki_0x2008_5'),
]


def collect_params(bus, n):
    """逐轴读回配置。某轴首个读失败就跳过该轴其余项，避免死轴拖几十秒。"""
    out = {name: [] for _, _, name in PARAMS}
    for i in range(1, n + 1):
        dead = False
        for idx, sub, name in PARAMS:
            if dead:
                out[name].append(None)
                continue
            try:
                v = bus.sdo_read(i, idx, sub)
            except OSError:
                v = None
                dead = True
            out[name].append(v)
    return out


def framework_version():
    here = Path(__file__).resolve()
    for p in (here.parent.parent / 'VERSION', here.parent / 'VERSION'):
        try:
            return p.read_text(encoding='utf-8').strip()
        except OSError:
            pass
    return 'unknown'


def software_info():
    """优先记 git 短哈希；设备上没有 .git 时记脚本内容的 sha256 前缀。"""
    path = Path(__file__).resolve()
    try:
        rev = subprocess.check_output(
            ['git', '-C', str(path.parent), 'rev-parse', '--short', 'HEAD'],
            stderr=subprocess.DEVNULL, timeout=2).decode().strip()
    except (OSError, subprocess.SubprocessError):
        rev = 'sha256:' + hashlib.sha256(path.read_bytes()).hexdigest()[:8]
    return 'tools/bench_capture.py @ %s (framework %s)' % (rev, framework_version())


def write_csv(path, rows, n):
    head = ['t_s', 'phase'] + ['cmd%d' % (i + 1) for i in range(n)] \
        + ['pos%d' % (i + 1) for i in range(n)] + ['tgt%d' % (i + 1) for i in range(n)]
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    os.replace(tmp, path)


def write_json(path, obj):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--deployment', required=True)
    ap.add_argument('--profile', default=str(DEFAULT_PROFILE))
    ap.add_argument('--axes', type=int, default=None)
    ap.add_argument('--kind', choices=['quad45', 'base20', 'j1_180'], default='quad45')
    ap.add_argument('--out', required=True)
    ap.add_argument('--speed', type=float, default=15.0)
    ap.add_argument('--transport', choices=['unix', 'tcp'], default='unix')
    ap.add_argument('--topology', default=None,
                    help='拓扑/从站描述，写进 sidecar；默认“轴数 @ 部署”')
    args = ap.parse_args()

    profile = RobotProfile.load(args.profile)
    if args.axes is not None:
        profile = profile.with_overrides(axes=args.axes)
    n = profile.n
    cpd = profile.counts_per_deg

    if args.transport == 'unix':
        bus = UnixEtherCATBus(args.deployment, n)
    else:
        bus = TcpBus(n)
    bus.open()

    st0 = bus.status()
    pos = st0["pos"]
    if any(p is None for p in pos):
        print('读不到位置', file=sys.stderr)
        return 2
    print('起始 pos =', pos)

    rows = []
    seq = 0
    t0 = time.monotonic()

    for _ in range(40):                       # 使能：保持
        seq += 1
        bus.send(seq, time.time_ns(), pos, mode=8)
        time.sleep(0.005)

    if args.kind == 'quad45':
        plan = [(+45.0, args.speed), (-45.0, args.speed)]
        base = list(pos)
    elif args.kind == 'j1_180':
        plan = [(+180.0, args.speed), (-180.0, args.speed)]
        base = list(pos)
    else:
        plan = None
        base = list(pos)

    def drive(target_of, secs, tag):
        nonlocal seq
        n_t = int(secs * HZ)
        t_start = time.monotonic()
        for k in range(n_t):
            u = (k + 1) / n_t
            s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            cmd = target_of(s)
            seq += 1
            bus.send(seq, time.time_ns(), cmd, mode=8)
            st = bus.status()
            p = st["pos"]
            tgt = [st["axes"][i].get("target_pos") for i in range(n)]
            if any(v is None for v in p):
                raise RuntimeError('采集中读不到位置（主站断开？）')
            rows.append([round(time.monotonic() - t0, 4), tag]
                        + [int(round(c)) for c in cmd]
                        + [int(round(v)) for v in p]
                        + [None if v is None else int(round(v)) for v in tgt])
            while time.monotonic() < t_start + (k + 1) * DT:
                time.sleep(0.0005)
        time.sleep(0.8)

    try:
        if plan:
            for idx, (deg, speed) in enumerate(plan):
                start = bus.status()["pos"]
                # j1_180 只动 J1；quad45 四轴同角度
                move = set(range(n)) if args.kind == 'quad45' else {0}
                target = [start[i] + (deg * cpd if i in move else 0.0)
                          for i in range(n)]
                drive(lambda s, st=start, tg=target: [st[i] + (tg[i] - st[i]) * s
                                                      for i in range(n)],
                      abs(deg) / speed, 'p%d' % (idx + 1))
        else:
            # 底座坐标：临时零点 = 当前位形，跑 +X20/-Z10
            import arm_control as AC
            arm = AC.Arm(profile=profile, bus=bus, verbose=False)
            q_cur = arm.joints(base)
            roll = q_cur[3] if n > 3 else 0.0
            p0 = [v * 1000 for v in arm.kin.fk([math.radians(v) for v in q_cur])]
            target = [p0[0] + 20, p0[1], p0[2] - 10]
            res = arm.kin.ik([v / 1000 for v in target], roll=math.radians(roll),
                             q_ref=[math.radians(v) for v in q_cur])
            if not res.get('ok'):
                print('不可达：' + res.get('reason', ''), file=sys.stderr)
                return 1
            q_goal = [math.degrees(v) for v in res['q']][:n]
            q_start = q_cur[:n]

            def target_of(s, st=q_start, tg=q_goal):
                return arm.counts([st[i] + (tg[i] - st[i]) * s for i in range(n)])

            dq = max(abs(q_goal[i] - q_start[i]) for i in range(n))
            drive(target_of, max(0.1, dq / args.speed), 'base20')
    except BaseException:
        bus.close()
        write_csv(args.out, rows, n)          # 中途失败/中断也先把已采到的拍数落盘
        raise

    bus.close()

    # 逐拍数据先落盘：后面读参数或写 sidecar 出任何问题都不影响 CSV。
    write_csv(args.out, rows, n)

    try:
        params = collect_params(bus, n)
    except Exception as e:                    # 参数是补充信息，失败不该丢数据
        params = {'error': repr(e)}

    meta = dict(
        schema_version=profile.schema_version,
        date=time.strftime('%Y-%m-%d %H:%M:%S'),
        host=socket.gethostname(),
        robot_id=profile.robot_id,
        profile=profile.source_label,
        profile_sha256=profile.profile_sha256,
        calibration_id=profile.calibration_id,
        deployment=args.deployment,
        topology=args.topology or ('%d-axis @ %s' % (n, args.deployment)),
        axes=n,
        kind=args.kind,
        speed_deg_s=args.speed,
        counts_per_deg=cpd,
        start_pos_counts=base,
        temp_zero_deg=[p / cpd for p in base],
        zero_note='临时零点=采集时的位形；不是机械零位',
        params=params,
        master_status=st0.get("top", {}),
        software=software_info(),
        csv=os.path.basename(args.out),
        rows=len(rows),
    )
    write_json(args.out + '.meta.json', meta)
    print('写 %d 行 -> %s（sidecar 同名 .meta.json）' % (len(rows), args.out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
