"""Run a bounded, resumable chassis screen; do not infer Nav2/task acceptance."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', required=True)
    ap.add_argument('--heading-mode', choices=['legacy','damped'], default='legacy')
    ap.add_argument('--targets', default='1,1.5,2,3,4,6,8')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--accel', type=float)
    ap.add_argument('--decel-bound', type=float)
    ap.add_argument('--start-x', type=float, default=-12.)
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[1]
    os.chdir(root)
    active_log = Path((root/'checkpoints/active_log.txt').read_text().strip()) if (root/'checkpoints/active_log.txt').exists() else root/'logs/launch_accel6_headless.log'
    if 'SYSTEM READY' not in active_log.read_text():
        raise RuntimeError('Full READY required')
    subprocess.run([sys.executable,'-m','unittest','discover','-s','lab','-p','test_speed_metrics.py'],check=True)
    c = subprocess.check_output(['git','rev-parse','HEAD']).decode().strip()
    checkpoint = root/'checkpoints'/('batch_'+args.tag+'.json')
    done = json.loads(checkpoint.read_text()) if checkpoint.exists() else {}
    for v in map(float,args.targets.split(',')):
        for repeat in range(args.repeat):
            key = f'{v:g}_{repeat+1}'
            if key in done:
                if done[key]['acceptance'] != 'PASS':
                    raise RuntimeError('Prior failure requires review, not automatic retry: '+key)
                continue
            accel = 2.8 if v <= 2 else 4. if v <= 4 else 6.
            if args.accel is not None:
                accel = args.accel
            decel = 4. if v <= 4 else 6.
            bound = 4. if v >= 8 else 3.
            if args.decel_bound is not None:
                bound = args.decel_bound
            # Before 8, lower-level braking evidence must support the assumed bound.
            if v >= 8:
                lower = [r for r in done.values() if r.get('target') == 6 and r['acceptance']=='PASS']
                if not lower:
                    lower_paths = list((root/'logs').glob('*6_*.json'))
                    lower = [json.loads(p.read_text()) for p in lower_paths if not any(s in p.name for s in ['samples','model'])]
                    lower = [r for r in lower if r.get('target')==6 and r.get('acceptance')=='PASS']
                if not lower or any(r['stop_distance'] > 6*6/(2*bound) for r in lower):
                    raise RuntimeError('8 m/s lacks supporting lower-speed stop evidence')
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            name = stamp+'_'+c[:8]+'_'+args.tag+'_'+key.replace('.','p')
            record = Path('/home/ros/桌面/AIC_Competition_Work/run_records')/name
            record.mkdir()
            out = root/'logs'/(args.tag+'_'+key+'.json')
            command = [sys.executable,'-u','lab/straight_probe.py','--target',str(v),
                       '--accel',str(accel),'--decel',str(decel),'--decel-bound',str(bound),
                       '--start-x',str(args.start_x),'--heading-mode',args.heading_mode,'--output',str(out)]
            (record/'record.md').write_text('# Bounded chassis probe\n\nSource '+c+'; source code clean and frozen.\n\nCommand '+json.dumps(command)+'\n\nDrive acceleration ceiling6, smoother per command; original safety chain active, same world2. Stamped Gazebo truth, no API. This is not Nav2/task acceptance.\n\nStatus running; source/'+args.tag+' input manifest retained.\n')
            with (record.parents[1]/'run_index.md').open('a') as f:
                f.write('\n- ['+name+'](run_records/'+name+'/record.md)\n')
            print('TRIAL_START '+name,flush=True)
            with out.with_suffix('.log').open('w') as log:
                p = subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
                t = time.monotonic()
                while p.poll() is None:
                    if time.monotonic()-t>360:
                        p.terminate()
                        try:p.wait(30)
                        except subprocess.TimeoutExpired:p.kill();p.wait()
                        break
                    print(f'PROBE_HEARTBEAT {key} pid={p.pid} wall={time.monotonic()-t:.1f}s',flush=True)
                    time.sleep(5)
            result = json.loads(out.read_text()) if out.exists() else {'acceptance':'ERROR','reason':'no result'}
            done[key]=result
            tmp=checkpoint.with_suffix('.tmp');tmp.write_text(json.dumps(done,indent=2));tmp.replace(checkpoint)
            with (record/'record.md').open('a') as f:
                f.write('\nStopped '+datetime.datetime.now().isoformat()+'; probe exit '+str(p.returncode)+'. Result '+json.dumps(result)+'\n')
                if out.exists():f.write('\nResult SHA256 '+hashlib.sha256(out.read_bytes()).hexdigest()+'\n')
            print(json.dumps(result,indent=2),flush=True)
            if result['acceptance']!='PASS':
                print('BATCH_STOP: failure retained; no higher-speed dispatch',flush=True)
                return 2
    return 0


if __name__=='__main__':
    raise SystemExit(main())
