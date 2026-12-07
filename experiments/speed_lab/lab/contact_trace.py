"""Require fresh, same-process physics-update coverage for contact evidence."""
import json,time
from pathlib import Path


def read_trace(path):
    s=json.loads(Path(path).read_text())
    if not s.get('never_drop_contact_details') or not s.get('ticks') or time.time()-s['wall_time']>1.:
        raise ValueError('Contact diagnostic is absent or stale')
    return s


def trace_delta(start,end):
    if start['pid']!=end['pid'] or end['ticks']<=start['ticks']:
        raise ValueError('World changed or no physics steps were covered')
    return {'messages':end['ticks']-start['ticks'],'coverage':'direct_world_update_ticks',
            **{k:end[k]-start[k] for k in ('all_contacts','robot_non_ground_contacts','forbidden_robot_contacts')}}
