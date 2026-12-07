"""Bounded empty-chassis probe through smoother -> collision monitor -> drive.

Run only after full SYSTEM READY. Test relocation is inside existing world2;
no scene asset is edited. This is a straight-line probe, not Nav2 acceptance.
"""
import argparse
import os
from contact_trace import read_trace, trace_delta
import json
import math
import time
import subprocess
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState, GetEntityState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from rcl_interfaces.srv import SetParameters
from lifecycle_msgs.srv import GetState
from speed_metrics import summarize, distance_needed


class Probe(Node):
    def __init__(self):
        super().__init__('speed8_straight_probe')
        self.t = None
        self.pose = None
        self.received = 0.
        self.odom_v = 0.
        self.safe_v = 0.
        self.raw_v = 0.
        self.safe_w = 0.
        self.raw_w = 0.
        self.command_w = 0.
        self.last_command_at = 0.
        self.last_command_speed = None
        self.front = None
        self.samples = []
        self.model_samples = []
        self.recording = False
        self.pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.models, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_safe', self.safe, 10)
        self.create_subscription(Twist, '/cmd_vel', self.raw, 10)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.set_entity = self.create_client(SetEntityState, '/set_entity_state')
        self.pause_client = self.create_client(Empty, '/pause_physics')
        self.get_entity = self.create_client(GetEntityState, '/get_entity_state')
        self.pending_sample = None
        self.create_timer(.05, self.poll_truth)

    def poll_truth(self):
        if not self.recording or self.pending_sample is not None:
            return
        if not self.get_entity.service_is_ready():
            return
        req = GetEntityState.Request()
        req.name, req.reference_frame = 'six_arm', 'world'
        self.pending_sample = self.get_entity.call_async(req)
        self.pending_sample.add_done_callback(self.stamped_truth)

    def stamped_truth(self, future):
        self.pending_sample = None
        if not self.recording:
            return
        m = future.result()
        if m is None or not m.success:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
        p, v = m.state.pose.position, m.state.twist.linear
        q = m.state.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.samples.append({'t':t, 'wall':time.time(), 'x':p.x,'y':p.y,'z':p.z,'yaw':yaw,
            'truth_speed':math.hypot(v.x,v.y), 'odom_v':self.odom_v,
            'truth_w':m.state.twist.angular.z,'safe_w':self.safe_w,'raw_w':self.raw_w,'command_w':self.command_w,
            'safe_v':self.safe_v,'raw_v':self.raw_v,'front_range':self.front})

    def clock(self, m):
        self.t = m.clock.sec + m.clock.nanosec / 1e9

    def models(self, m):
        if 'six_arm' not in m.name:
            return
        i = m.name.index('six_arm')
        self.pose, self.twist = m.pose[i], m.twist[i]
        self.received = time.monotonic()
        if self.recording and self.t is not None:
            self.model_samples.append({'t': self.t, 'wall': time.time(),
                'x': self.pose.position.x, 'y': self.pose.position.y,
                'z': self.pose.position.z, 'truth_speed': math.hypot(self.twist.linear.x, self.twist.linear.y),
                'odom_v': self.odom_v, 'safe_v': self.safe_v, 'raw_v': self.raw_v,
                'front_range': self.front})

    def odom(self, m):
        self.odom_v = m.twist.twist.linear.x

    def safe(self, m):
        self.safe_v = m.linear.x
        self.safe_w = m.angular.z

    def raw(self, m):
        self.raw_v = m.linear.x
        self.raw_w = m.angular.z

    def scan(self, m):
        # Side-wall returns in a narrow corridor are not frontal obstacles.
        # Use projected points inside a 0.60 m lane; collision_monitor stays on.
        rays = [v * math.cos(m.angle_min + i*m.angle_increment)
                for i, v in enumerate(m.ranges)
                if math.isfinite(v) and v > m.range_min
                and abs(m.angle_min + i*m.angle_increment) < .5
                and abs(v * math.sin(m.angle_min + i*m.angle_increment)) < .30]
        self.front = min(rays, default=None)

    def spin(self, duration=.02):
        rclpy.spin_once(self, timeout_sec=duration)

    def call(self, client, request, timeout=15):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('Missing service: ' + client.srv_name)
        f = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not f.done() and time.monotonic() < deadline:
            self.spin()
        if not f.done() or f.result() is None:
            raise RuntimeError('Service timeout: ' + client.srv_name)
        return f.result()

    def lifecycle_ready(self):
        for name in ('velocity_smoother', 'collision_monitor'):
            c = self.create_client(GetState, '/' + name + '/get_state')
            state = self.call(c, GetState.Request()).current_state
            if state.id != 3:
                raise RuntimeError(name + ' is not active: ' + state.label)

    def relocate(self, pose):
        self.command(0.)
        req = SetEntityState.Request()
        req.state.name = 'six_arm'
        req.state.reference_frame = 'world'
        req.state.pose = pose
        result = self.call(self.set_entity, req)
        if not result.success:
            raise RuntimeError('Gazebo refused relocation')
        until = time.monotonic() + 2
        while time.monotonic() < until:
            self.command(0.)
            self.spin()

    def command(self, speed, angular=0.):
        now = time.monotonic()
        if speed == self.last_command_speed and now-self.last_command_at < .04:
            return
        self.last_command_at, self.last_command_speed = now, speed
        msg = Twist()
        msg.linear.x = float(speed)
        msg.angular.z = float(angular)
        self.command_w = angular
        self.pub.publish(msg)

    def set_smoother(self, speed, accel, decel):
        client = self.create_client(SetParameters, '/velocity_smoother/set_parameters')
        req = SetParameters.Request()
        values = {'max_velocity': [max(1.4, speed), 0., 2.2],
                  'max_accel': [accel, 0., 3.5], 'max_decel': [-decel, 0., -3.2]}
        req.parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]
        result = self.call(client, req)
        if not all(r.successful for r in result.results):
            raise RuntimeError('Smoother rejected parameters: ' + str([r.reason for r in result.results]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', type=float, required=True)
    ap.add_argument('--heading-mode', choices=['legacy','damped'], default='legacy')
    ap.add_argument('--decel-bound', type=float, default=.8)
    ap.add_argument('--accel', type=float, default=2.8)
    ap.add_argument('--decel', type=float, default=2.5)
    ap.add_argument('--start-x', type=float, default=-12.)
    ap.add_argument('--output', required=True)
    args = ap.parse_args()
    if not 0 < args.target <= 8:
        raise ValueError('Target outside approved ladder')
    rclpy.init()
    node = Probe()
    result = {'heading_mode':args.heading_mode, 'target': args.target, 'acceptance': 'NOT_RUN', 'kind': 'straight_chassis_only'}
    original = None
    observer, observer_handle = None, None
    native_start = None
    try:
        print('PROBE_PHASE inputs',flush=True)
        end = time.monotonic() + 20
        while (node.pose is None or node.t is None or node.front is None) and time.monotonic() < end:
            node.spin()
        if node.pose is None or node.t is None or node.front is None:
            raise RuntimeError('Clock/model states/scan missing')
        node.lifecycle_ready()
        original = node.pose
        from geometry_msgs.msg import Pose
        start = Pose()
        start.position.x, start.position.y, start.position.z = args.start_x, .05, .015
        start.orientation.w = 1.
        print('PROBE_PHASE relocate',flush=True)
        node.relocate(start)
        if abs(node.pose.position.x - args.start_x) > .1 or abs(node.pose.position.y - .05) > .1:
            raise RuntimeError('Relocation position not confirmed: '+repr(node.pose))
        node.set_smoother(args.target, args.accel, args.decel)
        if os.environ.get('AIC_CONTACT_BACKEND') == 'world':
            native_start = read_trace(Path(__file__).resolve().parents[1]/'checkpoints/contact_state.json')
        else:
            contact_path = Path(args.output).with_suffix('.contacts.log')
            observer_handle = contact_path.open('w')
            observer = subprocess.Popen([str(Path(__file__).resolve().parents[1]/'build/contact_observer')],
                                        stdout=observer_handle,stderr=subprocess.STDOUT)
        connect_until = time.monotonic()+1
        while time.monotonic()<connect_until:
            node.spin()
        print('PROBE_PHASE accelerate',flush=True)
        node.recording = True
        sim_start, wall_start = node.t, time.monotonic()
        last_print = wall_start
        reason, high_start = 'sim_timeout', None
        while node.t - sim_start < 30 and time.monotonic() - wall_start < 180:
            node.spin(.01)
            p = node.pose.position
            v = math.hypot(node.twist.linear.x, node.twist.linear.y)
            if time.monotonic() - node.received > 1:
                reason = 'stale_model_states'; break
            if abs(node.twist.angular.z) > 1.5 or abs(p.z - start.position.z) > .15:
                reason = 'attitude_guard'; break
            if abs(p.y - .05) > .18:
                reason = 'pose_guard'; break
            remaining = 13.0 - p.x
            reserve = distance_needed(v, args.decel_bound)
            if remaining <= reserve or (node.front is not None and node.front <= reserve):
                reason = 'braking_space_guard'; break
            # Only stamped displacement samples may end the hold. ModelStates
            # and /clock delivery rates differ and cannot establish duration.
            if summarize(node.samples, args.target)['sustained_seconds'] >= 1.1:
                reason = 'target_hold_completed'; break
            q = node.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            omega = max(-1.,min(1.,-2.*yaw-1.2*(p.y-.05)/max(v,.5)))
            if args.heading_mode == 'damped':
                from heading_control import damped_heading
                omega=damped_heading(yaw,p.y-.05,v,node.twist.angular.z)
            node.command(args.target, omega)
            if time.monotonic() - last_print > 3:
                print(json.dumps({'phase':'accelerate','target':args.target,'sim_elapsed':node.t-sim_start,
                    'actual':v,'x':p.x,'remaining':remaining,'safe_command':node.safe_v,'front':node.front}),flush=True)
                last_print = time.monotonic()
        node.command(0.)
        print('PROBE_PHASE brake',flush=True)
        stop_t, stop_x = node.t, node.pose.position.x
        stable_start = None
        physics_paused = False
        wall_deadline = time.monotonic() + 90
        while time.monotonic() < wall_deadline and node.t - stop_t < 20:
            node.command(0.)
            node.spin(.01)
            if node.pose.position.z > .15 or abs(node.twist.angular.z)>1.5:
                node.call(node.pause_client,Empty.Request(),timeout=5)
                physics_paused = True
                break
            v = math.hypot(node.twist.linear.x,node.twist.linear.y)
            if v < .03:
                stable_start = node.t if stable_start is None else stable_start
                if node.t - stable_start >= .5:
                    break
            else:
                stable_start = None
        metrics = summarize(node.samples, args.target)
        stopped = stable_start is not None and node.t - stable_start >= .5
        metrics.update({'reason':reason,'stopped':stopped,'stop_distance':node.pose.position.x-stop_x,
            'end_x':node.pose.position.x,'sim_duration':node.t-sim_start,
            'wall_duration':time.monotonic()-wall_start,'decel_bound':args.decel_bound})
        result.update(metrics)
        result['emergency_physics_paused'] = physics_paused
        result['max_height_m'] = max((r['z'] for r in node.model_samples),default=0.)
        result['max_lateral_error_m'] = max((abs(r['y']-.05) for r in node.model_samples),default=0.)
        result['safety_envelope_pass'] = result['max_height_m'] < .15 and result['max_lateral_error_m'] < .25
        result['sample_source'] = '/get_entity_state response pose and Header.stamp'
        result['acceptance'] = 'PASS' if reason == 'target_hold_completed' and stopped and metrics['sustained_seconds'] >= 1 and result['safety_envelope_pass'] else 'FAIL'
    except Exception as e:
        result.update(acceptance='ERROR', error=repr(e))
    finally:
        node.recording = False
        node.command(0.)
        deadline = time.monotonic() + 20
        while not result.get('emergency_physics_paused') and node.pose is not None and hasattr(node,'twist') and math.hypot(node.twist.linear.x,node.twist.linear.y)>.03 and time.monotonic()<deadline:
            node.command(0.)
            node.spin(.02)
        if native_start is not None:
            try:
                result['contacts'] = trace_delta(native_start, read_trace(Path(__file__).resolve().parents[1]/'checkpoints/contact_state.json'))
            except Exception as e:
                result['contacts'] = {'messages': 0, 'error': repr(e)}
            if not result['contacts'].get('messages') or result['contacts'].get('forbidden_robot_contacts', 1) != 0:
                result['acceptance'] = 'FAIL'
        if observer is not None:
            observer.terminate()
            try: observer.wait(timeout=5)
            except subprocess.TimeoutExpired: observer.kill(); observer.wait()
            observer_handle.close()
            contact_lines = [json.loads(line) for line in contact_path.read_text().splitlines() if line.startswith('{')]
            contacts = contact_lines[-1] if contact_lines else {'messages':0,'robot_non_ground_contacts':None}
            result['contacts'] = contacts
            if contacts['messages']==0 or contacts['robot_non_ground_contacts']!=0:
                result['acceptance']='FAIL'
        print('PROBE_PHASE cleanup',flush=True)
        # Restore only after confirmed stop, never teleport a moving robot to hide failure.
        if original is not None and result.get('stopped'):
            node.relocate(original)
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.with_suffix('.samples.json').write_text(json.dumps(node.samples))
        output.with_suffix('.model_samples.json').write_text(json.dumps(node.model_samples))
        output.write_text(json.dumps(result,indent=2))
        print(json.dumps(result,indent=2),flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result['acceptance'] == 'PASS' else 2


if __name__ == '__main__':
    raise SystemExit(main())
