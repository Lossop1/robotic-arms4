set +e
DEP=orangepi-current-bench-idle
BIN=~/ethercat-master/build/apps/master/emaster-master

echo "=== 先确认没有残留主站 ==="
pgrep -af 'emaster-master' | head -3 || echo "无"
sudo -n pkill -INT -f 'emaster-master --config-dir' 2>/dev/null
sleep 3
sudo -n rm -f /tmp/emaster-*.sock

echo
echo "=== 启动主站 ==="
sudo -n env EMASTER_SETPOINT=1 setsid nohup timeout 600 $BIN \
  --config-dir ~/bench-runtime-lz --deployment $DEP > /tmp/arm-bl3.log 2>&1 < /dev/null &

ok=0
for i in $(seq 1 40); do
  sleep 0.5
  [ -S /tmp/emaster-$DEP.sock ] && { ok=1; break; }
done
if [ "$ok" != "1" ]; then echo "命令口没起"; tail -8 /tmp/arm-bl3.log; exit 1; fi
sleep 1

echo "=== 主站状态 ==="
python3 - "$DEP" <<'PY'
import socket, sys
dep = sys.argv[1]
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM); s.settimeout(3)
s.connect(f"/tmp/emaster-{dep}.sock"); s.sendall(b"status\n")
d = b""
while not d.endswith(b"\n"):
    c = s.recv(8192)
    if not c: break
    d += c
print(d.decode().strip()[:200])
PY

echo
echo "=== 齿隙测试 ==="
python3 /tmp/repeatability.py --deployment $DEP --poses=0,4,8 --cycles 20 --mode multi --settle 1.5
echo "rc=$?"

sudo -n pkill -INT -f 'emaster-master --config-dir'
sleep 5
sudo -n rm -f /tmp/emaster-*.sock
