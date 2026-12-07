"""Ten predefined tasks. Preserve runtime and strict-placement outcomes separately."""
import argparse,datetime,hashlib,json,os,subprocess,sys,time
from pathlib import Path

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--tag',required=True);args=ap.parse_args()
    root=Path(__file__).resolve().parents[1];os.chdir(root)
    checkpoint=root/'checkpoints'/('tasks_'+args.tag+'.json')
    done=json.loads(checkpoint.read_text()) if checkpoint.exists() else {}
    for i in range(10):
        key=str(i)
        if key in done:continue
        out=root/'logs'/(args.tag+'_case'+key+'.json')
        command=[sys.executable,'-u','lab/task_probe.py','--tag',args.tag,'--case',key,'--reset','--execution-gate']
        print('TASK_CASE_START '+args.tag+' '+key,flush=True)
        with out.with_suffix('.log').open('w') as log:
            p=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
            (root/'checkpoints/task_probe.pid').write_text(str(p.pid))
            start=time.monotonic()
            while p.poll() is None:
                if time.monotonic()-start>600:
                    p.terminate()
                    try:p.wait(30)
                    except subprocess.TimeoutExpired:p.kill();p.wait()
                    break
                print(json.dumps({'heartbeat':'paired_fixed_task','tag':args.tag,'case':i,'pid':p.pid,'wall':time.monotonic()-start}),flush=True)
                for line in out.with_suffix('.log').read_text().splitlines()[-2:]:print(line,flush=True)
                time.sleep(10)
        result=json.loads(out.read_text()) if out.exists() else {'acceptance':'ERROR','error':'no result','execution_pass':False}
        done[key]=result
        tmp=checkpoint.with_suffix('.tmp');tmp.write_text(json.dumps(done,indent=2));tmp.replace(checkpoint)
        print('TASK_CASE_RESULT '+json.dumps({'tag':args.tag,'case':i,'strict_acceptance':result.get('acceptance'),
            'execution_pass':result.get('execution_pass'),'strict_placement_count':result.get('strict_placement_count'),
            'elapsed':result.get('wall_duration'),'state':result.get('last_state') or result.get('task_result',{}).get('state')}),flush=True)
        # Infrastructure/control failure needs review before any more motion.
        if result.get('acceptance')=='ERROR' or result.get('last_state') in ('RESET_FAILED','CANCEL_FAILED'):
            print('TASK_BATCH_STOP: infrastructure/control gate failed; no silent retries',flush=True)
            return 2
    print('TEN_TASK_ATTEMPTS_RECORDED '+args.tag,flush=True)
    return 0

if __name__=='__main__':raise SystemExit(main())
