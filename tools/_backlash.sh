set +e
DEP=orangepi-current-bench-idle
BIN=~/ethercat-master/build/apps/master/emaster-master
sudo -n env EMASTER_SETPOINT=1 setsid nohup timeout 900 $BIN \
  --config-dir ~/bench-runtime-lz --deployment $DEP > /tmp/arm-backlash.log 2>&1 < /dev/null &
for i in $(seq 1 60); do [ -S /tmp/emaster-$DEP-sp.sock ] && break; sleep 0.5; done
[ -S /tmp/emaster-$DEP-sp.sock ] || { echo "socket 没起"; exit 1; }
sleep 1
echo "=== 齿隙：每个位置分别从下侧、上侧趋近 ==="
python3 /tmp/repeatability.py --deployment $DEP --poses=0,4,8 --cycles 20 --mode multi --settle 1.5
PID=$(pgrep -f 'emaster-master --config-dir' | head -1)
[ -n "$PID" ] && sudo -n kill -INT $PID
sleep 4
echo "故障行数: $(grep -ciE 'fault|error' /tmp/arm-backlash.log)"
