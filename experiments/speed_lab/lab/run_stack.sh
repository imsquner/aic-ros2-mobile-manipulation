#!/usr/bin/env bash
set -eo pipefail
cd /home/ros/Desktop/AIC_SpeedLab
source /opt/ros/humble/setup.bash
source install/setup.bash
export DISPLAY=:0 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" AIC_SLOT_BOUNDARY_CHECK=0
export AIC_LOG_BASE="$PWD/logs" ROS_LOG_DIR="$PWD/logs/ros" TMPDIR="$PWD/checkpoints"
export AIC_LOG_MAX_MB=4 AIC_MIN_FREE_GB=4
export AIC_DRIVE_MAX_ACCEL="${AIC_DRIVE_MAX_ACCEL:-1}"
export AIC_CONTACT_TRACE="${AIC_CONTACT_TRACE:-0}"
export AIC_CONTACT_PLUGIN="$PWD/build/libspeed8_contact_trace.so"
export AIC_CONTACT_STATE="$PWD/checkpoints/contact_state.json"
export LAB_PURPOSE="${LAB_PURPOSE:-ready}"
printf '%s\n' "$PWD/logs/launch_$LAB_PURPOSE.log" >checkpoints/active_log.txt
python3 - <<'PY'
from pathlib import Path
import datetime,json,os,subprocess
r=Path.cwd();c=subprocess.check_output(['git','rev-parse','HEAD']).decode().strip()
dirty=subprocess.check_output(['git','status','--short','--','src']).decode()
if dirty:raise RuntimeError('Uncommitted test source: '+dirty)
record=Path('/home/ros/桌面/AIC_Competition_Work/run_records')/(datetime.datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+c[:8]+'_'+os.environ['LAB_PURPOSE'])
record.mkdir()
(record/'record.md').write_text('# Isolated Speed8 system launch\n\nSource '+c+'; source dirty false. Physical masses, inertia, friction, torque, wheel geometry unchanged. Drive acceleration command ceiling '+os.environ['AIC_DRIVE_MAX_ACCEL']+'; smoother limits set/read by each probe. Frozen inputs unchanged. Task parser disabled; no private configuration or API used.\n\nLog '+str(r/'logs'/('launch_'+os.environ['LAB_PURPOSE']+'.log'))+'\n\nStatus starting. PID/exit/cleanup recorded in lab checkpoints and appended on stop.\n')
with (record.parents[1]/'run_index.md').open('a') as f:f.write('\n- ['+record.name+'](run_records/'+record.name+'/record.md)\n')
(r/'checkpoints/current_record.txt').write_text(str(record))
(r/'checkpoints/state.json').write_text(json.dumps({'stage':'launch_'+os.environ['LAB_PURPOSE'],'source_commit':c,'drive_accel_ceiling':os.environ['AIC_DRIVE_MAX_ACCEL'],'record':str(record),'processes':'checkpoints/launcher.pid'}))
PY
setsid timeout --signal=INT --kill-after=30s 3600 python3 -u src/yzbot/start_competition.py --world world2 --no-task-parser "$@" >"logs/launch_$LAB_PURPOSE.log" 2>&1 &
launch_pid=$!
printf '%s\n' "$launch_pid" >checkpoints/launcher.pid
cleanup() {
    kill -INT -- -"$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT HUP INT TERM
while kill -0 "$launch_pid" 2>/dev/null; do
    printf 'STACK_HEARTBEAT %s purpose=%s pid=%s\n' "$(date -Is)" "$LAB_PURPOSE" "$launch_pid"
    tail -n 3 "logs/launch_$LAB_PURPOSE.log"
    sleep 10
done
set +e
wait "$launch_pid"
rc=$?
printf '%s\n' "$rc" >"checkpoints/launch_$LAB_PURPOSE.exit"
tail -n 12 "logs/launch_$LAB_PURPOSE.log"
exit "$rc"
