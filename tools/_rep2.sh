set +e
DEP=orangepi-current-bench-idle
BIN=~/ethercat-master/build/apps/master/emaster-master
sudo -n env EMASTER_SETPOINT=1 setsid nohup timeout 900 $BIN \
  --config-dir ~/bench-runtime-lz --deployment $DEP > /tmp/arm-rep.log 2>&1 < /dev/null &
for i in $(seq 1 60); do [ -S /tmp/emaster-$DEP-sp.sock ] && break; sleep 0.5; done
sleep 1

echo "=== 单向（ISO 9283：5 位姿 × 30 次）==="
python3 /tmp/repeatability.py --deployment $DEP --poses=-8,-4,0,4,8 --cycles 30 --mode uni
echo "rc=$?"

PID=$(pgrep -f 'emaster-master --config-dir' | head -1)
[ -n "$PID" ] && sudo -n kill -INT $PID
sleep 4
echo "故障行数: $(grep -ciE 'fault|error' /tmp/arm-rep.log)"
