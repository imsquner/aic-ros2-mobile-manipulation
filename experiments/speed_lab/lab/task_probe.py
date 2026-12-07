"""Fixed-plan execution probe. No question generator, LLM, key, or paid API."""
import argparse
import datetime
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String, Bool
from gazebo_msgs.srv import GetEntityState
import yaml
from straight_probe import Probe
from contact_trace import read_trace,trace_delta
from control_handshake import publish_discovered

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/yzbot/aic_task'))
from aic_task.task_input.schema import StructuredTask
from aic_task.placement.zone_slots.geometry import point_inside_region
from aic_task.placement.zone_slots.models import Point2D

CASES=[('red',2,'A','blue',3,'B'),('blue',2,'B','red',3,'A'),
       ('red',2,'C','blue',3,'A'),('blue',2,'A','red',3,'C'),
       ('red',3,'B','blue',2,'C'),('blue',3,'C','red',2,'B'),
       ('red',3,'A','blue',2,'C'),('blue',3,'B','red',2,'C'),
       ('red',2,'B','blue',3,'A'),('blue',2,'C','red',3,'B')]


class TaskProbe(Probe):
    def __init__(self):
        super().__init__()
        self.state=None; self.state_at=0.; self.result=None; self.accepted=None; self.events=[]
        view=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String,'/competition/current_state',self.on_state,view)
        self.create_subscription(String,'/competition/plan_acceptance',self.on_accept,view)
        self.create_subscription(String,'/competition/task_result_json',self.on_result,10)
        self.create_subscription(String,'/competition/event',self.on_event,10)
        self.plan_pub=self.create_publisher(String,'/competition/task_plan_json',10)
        self.start_pub=self.create_publisher(Bool,'/competition/start',10)
        self.reset_pub=self.create_publisher(Bool,'/competition/reset',10)
        self.cancel_pub=self.create_publisher(Bool,'/competition/cancel',10)

    def on_state(self,m):
        self.state,self.state_at=m.data,time.monotonic()
        print('TASK_STATE '+m.data,flush=True)
    def on_accept(self,m):self.accepted=json.loads(m.data)
    def on_result(self,m):self.result=json.loads(m.data)
    def on_event(self,m):
        try:self.events.append(json.loads(m.data))
        except ValueError:pass
    def wait(self,predicate,seconds):
        end=time.monotonic()+seconds; last=0.
        while time.monotonic()<end:
            if predicate():return True
            self.spin(.03)
            if time.monotonic()-last>=5:
                print(json.dumps({'heartbeat':'task','state':self.state,'remaining_wall':end-time.monotonic(),'events':len(self.events)}),flush=True)
                last=time.monotonic()
        return bool(predicate())
    def control(self,publisher,message):
        if not publish_discovered(publisher,message,self.wait):
            raise RuntimeError('Control reader was not discovered: '+publisher.topic_name)
        print('CONTROL_SENT '+publisher.topic_name,flush=True)


def task_for(case,smoke=False):
    groups=[('red',1,'A')] if smoke else [CASES[case][:3],CASES[case][3:]]
    tasks=[{'sequence':i+1,'variable':chr(120+i),'color':c,'count':n,'zone':z} for i,(c,n,z) in enumerate(groups)]
    return {'schema_version':'1.0','question':'Fixed execution-chain audit; no API was called.',
            'mapping_rule':'Explicit fixed color/quantity/zone sequence for paired speed comparison.',
            'round_id':f'speedlab_case_{case}','generation':1,'valid':True,
            'ordered_tasks':tasks,'calculation':{t['variable']:t['count'] for t in tasks}}


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--case',type=int,default=0)
    ap.add_argument('--smoke',action='store_true')
    ap.add_argument('--tag',required=True)
    ap.add_argument('--reset',action='store_true')
    ap.add_argument('--execution-gate',action='store_true',help='Exit on execution/contact gate; strict placement still reported independently')
    args=ap.parse_args();os.chdir(ROOT)
    plan=task_for(args.case,args.smoke);errors=StructuredTask.from_deepseek_result(plan).validate()
    if errors:raise RuntimeError(errors)
    commit=subprocess.check_output(['git','rev-parse','HEAD']).decode().strip()
    stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S');name=stamp+'_'+commit[:8]+'_'+args.tag+'_case'+str(args.case)
    record=Path('/home/ros/桌面/AIC_Competition_Work/run_records')/name;record.mkdir()
    out=ROOT/'logs'/(args.tag+'_case'+str(args.case)+'.json')
    (record/'record.md').write_text('# Fixed task execution\n\nSource '+commit+'; parser disabled; no API. Task '+json.dumps(plan)+'\n\nStatus starting. Result and all failures will be retained in '+str(out)+'\n')
    with (record.parents[1]/'run_index.md').open('a') as f:f.write('\n- ['+name+'](run_records/'+name+'/record.md)\n')
    rclpy.init();node=TaskProbe();result={'acceptance':'ERROR','source_commit':commit,'plan':plan,'kind':'fixed_plan_execution_not_official_full_timing'}
    observer, contact_handle=None,None
    native_start=None
    try:
        if args.reset:
            node.wait(lambda:node.state is not None,10)
            reset_at=time.monotonic();node.control(node.reset_pub,Bool(data=True))
            if not node.wait(lambda:node.state=='READY' and node.state_at>reset_at,90):raise RuntimeError('Fresh scene reset not confirmed: '+str(node.state))
        elif not node.wait(lambda:node.state=='READY',40):raise RuntimeError('Task system not READY: '+str(node.state))
        node.accepted=None
        for i in range(3):
            node.control(node.plan_pub,String(data=json.dumps(plan)))
            if node.wait(lambda:node.accepted is not None and node.accepted.get('round_id')==plan['round_id'],3):break
        if not node.accepted or not node.accepted.get('accepted'):raise RuntimeError('Plan not accepted: '+str(node.accepted))
        if os.environ.get('AIC_CONTACT_BACKEND')=='world':
            native_start=read_trace(ROOT/'checkpoints/contact_state.json')
        else:
            contact_path=out.with_suffix('.contacts.log');contact_handle=contact_path.open('w')
            observer=subprocess.Popen([str(ROOT/'build/contact_observer')],stdout=contact_handle,stderr=subprocess.STDOUT)
            node.wait(lambda:False,1)
        node.result=None;node.recording=True;begin=time.monotonic();node.control(node.start_pub,Bool(data=True))
        if not node.wait(lambda:node.state not in (None,'READY') or node.result is not None,10):raise RuntimeError('Start not confirmed')
        if not node.wait(lambda:node.result is not None,360):raise RuntimeError('Task result deadline')
        node.recording=False
        result['task_result']=node.result;result['wall_duration']=time.monotonic()-begin
        points=yaml.safe_load((ROOT/'src/yzbot/aic_task/config/scenes/world2/points.yaml').read_text())
        checks=[]
        for item in node.result.get('items',[]):
            if not item.get('success'):continue
            req=GetEntityState.Request();req.name=item['cube'];req.reference_frame='world'
            response=node.call(node.get_entity,req)
            if not response.success:raise RuntimeError('Placed cube truth missing')
            p=response.state.pose.position
            zone=points['zones'][item['zone']]
            q=response.state.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            corners=[]
            for dx,dy in [(-.015,-.015),(-.015,.015),(.015,-.015),(.015,.015)]:
                xy=Point2D(p.x+math.cos(yaw)*dx-math.sin(yaw)*dy,p.y+math.sin(yaw)*dx+math.cos(yaw)*dy)
                corners.append(point_inside_region(zone,xy))
            checks.append({'cube':item['cube'],'zone':item['zone'],'xyz':[p.x,p.y,p.z],'strict_all_corners':all(corners)})
        result['physical_placement_checks']=checks
        expected=sum(t['count'] for t in plan['ordered_tasks'])
        result['execution_pass']=node.result.get('state')=='TASK_SUCCEEDED' and node.result.get('completed')==expected
        result['strict_placement_count']=sum(c['strict_all_corners'] for c in checks)
        result['acceptance']='PASS' if node.result.get('state')=='TASK_SUCCEEDED' and node.result.get('completed')==expected and len(checks)==expected and all(c['strict_all_corners'] for c in checks) else 'FAIL'
    except Exception as e:
        result.update(acceptance='ERROR',error=repr(e),last_state=node.state)
        node.control(node.cancel_pub,Bool(data=True))
        node.wait(lambda:node.state in ('CANCELLED','CANCEL_FAILED','RESET_FAILED','READY'),30)
    finally:
        node.recording=False
        if native_start is not None:
            try:result['contacts']=trace_delta(native_start,read_trace(ROOT/'checkpoints/contact_state.json'))
            except Exception as e:result['contacts']={'messages':0,'error':repr(e)}
            result['contact_policy']='Direct world-update contact details; ground/self excluded, gripper/link6-resource interactions permitted.'
            if not result['contacts'].get('messages') or result['contacts'].get('forbidden_robot_contacts',1)!=0:
                result['acceptance']='FAIL';result['execution_pass']=False
        if observer is not None:
            observer.terminate()
            try:observer.wait(5)
            except subprocess.TimeoutExpired:observer.kill();observer.wait()
            contact_handle.close()
            contact_lines=[json.loads(l) for l in contact_path.read_text().splitlines() if l.startswith('{')]
            result['contacts']=contact_lines[-1] if contact_lines else {'messages':0}
            result['contact_policy']='Ground and robot self excluded; gripper/link6-to-resource contacts permitted. Other robot external contacts fail.'
            if not result['contacts'].get('messages') or result['contacts'].get('forbidden_robot_contacts',1)!=0:
                result['acceptance']='FAIL'
                result['execution_pass']=False
        out.write_text(json.dumps(result,indent=2))
        out.with_suffix('.events.json').write_text(json.dumps(node.events))
        out.with_suffix('.samples.json').write_text(json.dumps(node.samples))
        with (record/'record.md').open('a') as f:f.write('\nFinished '+datetime.datetime.now().isoformat()+'; result '+json.dumps(result)+'\n')
        print(json.dumps(result,indent=2),flush=True)
        node.destroy_node();rclpy.shutdown()
    return 0 if (result.get('execution_pass') if args.execution_gate else result['acceptance']=='PASS') else 2


if __name__=='__main__':raise SystemExit(main())
