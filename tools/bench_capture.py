# -*- coding: utf-8 -*-
"""跑一段动作并逐拍落 CSV：每拍记 t、各轴 pos 与 target_pos。

以前只打印汇总，逐拍数据丢了；这个脚本是"落盘"的入口。
在香橙派上跑：

    python3 bench_capture.py --deployment arm4-idle --kind quad45 --out /tmp/quad45.csv
    python3 bench_capture.py --deployment arm4-idle --kind base20 --out /tmp/base20.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import socket
import sys
import time

sys.path.insert(0, '/home/orangepi/ethercat-master/tools')
sys.path.insert(0, '/home/orangepi/arm-tools')
from setpoint_send import encode_record  # noqa: E402

CPD = 16384 * 28 / 360.0
HZ = 200.0
DT = 1.0 / HZ

# 一条测试记录该带的配置项：驱动器参数（逐轴读回）
PARAMS = [
    ('0x2002', 1, 'input_mode'),
    ('0x6060', 0, 'mode_set'),
    ('0x6080', 0, 'vel_limit_counts_s'),
    ('0x60C5', 0, 'vel_ramp_counts_s2'),
    ('0x607F', 0, 'max_profile_vel_counts_s'),
    ('0x6091', 1, 'gear_ratio'),
    ('0x6076', 0, 'rated_torque'),
    ('0x6072', 0, 'max_torque'),
    ('0x2008', 1, 'vel_kp'),
    ('0x2008', 4, 'pos_kp'),
    ('0x2008', 5, 'pos_ki'),
]


def read_param(cmd_sock, slave, idx, sub):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(2)
    try:
        s.connect(cmd_sock)
        s.sendall(('sdo_read %d %s %d\n' % (slave, idx, sub)).encode())
        r = s.recv(4096).decode('utf-8', 'replace')
    finally:
        s.close()
    for kv in r.split(','):
        if kv.startswith('u='):
            return kv[2:]
    return '?'


def collect_params(cmd_sock, n):
    out = {}
    for idx, sub, name in PARAMS:
        out[name] = [read_param(cmd_sock, i, idx, sub) for i in range(1, n + 1)]
    return out


def status(cmd_sock):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(3)
    s.connect(cmd_sock)
    s.sendall(b'status\n')
    buf = b''
    while not buf.endswith(b'\n'):
        c = s.recv(16384)
        if not c:
            break
        buf += c
    s.close()
    return buf.decode()


def parse(line, n):
    pos = [None] * n
    tgt = [None] * n
    for p in line.split('|'):
        if len(p) > 3 and p[0] == 'a' and p[1].isdigit() and p[2] == ':':
            i = int(p[1]) - 1
            if 0 <= i < n:
                for kv in p[3:].split(','):
                    if kv.startswith('pos='):
                        pos[i] = int(float(kv.split('=', 1)[1]))
                    elif kv.startswith('target_pos='):
                        tgt[i] = int(float(kv.split('=', 1)[1]))
    return pos, tgt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--deployment', required=True)
    ap.add_argument('--axes', type=int, default=4)
    ap.add_argument('--kind', choices=['quad45', 'base20', 'j1_180'], default='quad45')
    ap.add_argument('--out', required=True)
    ap.add_argument('--speed', type=float, default=15.0)
    args = ap.parse_args()

    n = args.axes
    cmd_sock = f'/tmp/emaster-{args.deployment}.sock'
    sp_sock = f'/tmp/emaster-{args.deployment}-sp.sock'

    pos, _ = parse(status(cmd_sock), n)
    if any(p is None for p in pos):
        print('读不到位置', file=sys.stderr)
        return 2
    print('起始 pos =', pos)

    sp = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    sp.connect(sp_sock)
    rows = []
    seq = 0
    t0 = time.monotonic()

    for _ in range(40):                       # 使能：保持
        seq += 1
        sp.send(encode_record(seq, time.time_ns(), [(p, 0, 0, 0, 0) for p in pos], mode=8))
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
        n_t = int(secs * HZ)
        t_start = time.monotonic()
        for k in range(n_t):
            u = (k + 1) / n_t
            s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            cmd = target_of(s)
            seq_local = None
            nonlocal seq
            seq += 1
            sp.send(encode_record(seq, time.time_ns(),
                                  [(int(round(c)), 0, 0, 0, 0) for c in cmd], mode=8))
            p, tgt = parse(status(cmd_sock), n)
            rows.append([round(time.monotonic() - t0, 4), tag]
                        + [int(round(c)) for c in cmd] + p + tgt)
            while time.monotonic() < t_start + (k + 1) * DT:
                time.sleep(0.0005)
        time.sleep(0.8)

    if plan:
        for idx, (deg, speed) in enumerate(plan):
            start = parse(status(cmd_sock), n)[0]
            target = [start[i] + (deg * CPD if i < n else 0) for i in range(n)]
            drive(lambda s, st=start, tg=target: [st[i] + (tg[i] - st[i]) * s for i in range(n)],
                  abs(deg) / speed, 'p%d' % (idx + 1))
    else:
        # 底座坐标：临时零点 = 当前位形，跑 +X20/-Z10
        import arm_control as AC
        off = [p / CPD for p in base]
        arm = AC.Arm(deployment=args.deployment, axes=n, offset=off, verbose=False)
        arm.sp = sp
        arm.cmd_sock = cmd_sock
        arm.seq = seq
        arm.guard.follow = 8.0
        q_cur = arm.joints(base) + [0.0] * max(0, 4 - n)
        p0 = [v * 1000 for v in AC.T.fk([math.radians(v) for v in q_cur])]
        target = [p0[0] + 20, p0[1], p0[2] - 10]
        res = AC.T.ik([v / 1000 for v in target], roll=math.radians(q_cur[3]),
                      q_ref=[math.radians(v) for v in q_cur])
        if not res['ok']:
            print('不可达：' + res['reason'], file=sys.stderr)
            return 1
        q_goal = [math.degrees(v) for v in res['q']][:n]
        q_start = [arm.joints(base)[i] for i in range(n)]

        def target_of(s, st=q_start, tg=q_goal):
            return [arm.counts([st[i] + (tg[i] - st[i]) * s for i in range(n)])[i] for i in range(n)]

        dq = max(abs(q_goal[i] - q_start[i]) for i in range(n))
        drive(target_of, max(0.1, dq / args.speed), 'base20')

    sp.close()

    meta = dict(
        date=time.strftime('%Y-%m-%d %H:%M:%S'),
        host=socket.gethostname(),
        deployment=args.deployment,
        axes=n,
        kind=args.kind,
        speed_deg_s=args.speed,
        counts_per_deg=CPD,
        start_pos_counts=base,
        params=collect_params(cmd_sock, n),
        csv=args.out,
        rows=len(rows),
    )
    with open(args.out + '.meta.json', 'w', encoding='utf-8') as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)

    with open(args.out, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        head = ['t_s', 'phase'] + ['cmd%d' % (i + 1) for i in range(n)] \
            + ['pos%d' % (i + 1) for i in range(n)] + ['tgt%d' % (i + 1) for i in range(n)]
        w.writerow(head)
        w.writerows(rows)
    print('写 %d 行 -> %s' % (len(rows), args.out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
