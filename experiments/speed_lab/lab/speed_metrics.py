"""Trial metrics use Gazebo displacement and simulation time, never playback speed."""
import math


def distance_needed(speed, deceleration, latency=.2, margin=1.):
    if deceleration <= 0 or speed < 0:
        raise ValueError('speed/deceleration outside valid domain')
    return speed * speed / (2 * deceleration) + speed * latency + margin


def summarize(rows, target):
    # ModelStates can arrive much faster than /clock. Keep the final pose for
    # each simulation tick; differencing adjacent raw rows undercounts motion.
    ticks = {}
    for row in rows:
        ticks[row['t']] = row
    rows = [ticks[t] for t in sorted(ticks)]
    speeds, duration, longest = [], 0., 0.
    for a, b in zip(rows, rows[1:]):
        dt = b['t'] - a['t']
        if not 0 < dt <= .25:
            duration = 0.
            continue
        v = math.hypot(b['x'] - a['x'], b['y'] - a['y']) / dt
        if not math.isfinite(v):
            duration = 0.
            continue
        speeds.append(v)
        duration = duration + dt if v >= .95 * target else 0.
        longest = max(longest, duration)
    return {'peak_actual_mps': max(speeds, default=0.),
            'sustained_seconds': longest, 'samples': len(rows)}
