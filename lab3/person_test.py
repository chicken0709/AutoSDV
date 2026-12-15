#!/usr/bin/env python3
"""Segment 3's static test: does the stack see a person in front of the parked car?

    source scripts/env.sh
    lab3/person_test.py record [--seconds N]     beside the running stack; Ctrl-C stops it
    lab3/person_test.py report lab3/bags/<bag>   [--stands 3,2,1,0.5]

The car stands still, localized, with a goal set and Auto NOT pressed (obstacle_stop checks
objects against the planned path, so without a goal there is nothing to check). `record`
prints READY once the topics it needs arrive; then leave the lane empty for 20 s, stand
straight ahead of the car at each distance for 15 s, and walk well clear of the lane.

`report` measures from the front bumper to the nearest side of the object. It cannot know
where the person really stood: a distance in --stands that no object held is NOT SEEN.
The bag also has run_topics.txt's raw sensors, so `just lab3 replay` can use it.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUN_TOPICS = os.path.join(REPO, 'src/lab/autosdv_lab3/config/record/run_topics.txt')

OBJECTS = '/perception/object_recognition/objects'
ODOM = '/localization/kinematic_state'
TRAJECTORY = '/planning/scenario_planning/trajectory'
FACTORS = {'obstacle_stop': '/planning/planning_factors/obstacle_stop',
           'road_user_stop': '/planning/planning_factors/road_user_stop'}
NEEDED = [OBJECTS, ODOM, TRAJECTORY, *FACTORS.values()]
EXTRA = [
    '/perception/object_recognition/detection/clustering/objects',
    '/perception/object_recognition/detection/centerpoint/objects',
    '/perception/object_recognition/detection/camera_objects',       # the ZED, for comparison
    '/perception/object_recognition/detection/pointcloud_map_filtered/pointcloud',
]
LABELS = ['unknown', 'car', 'truck', 'bus', 'trailer', 'motorcycle', 'bicycle', 'pedestrian',
          'animal', 'hazard', 'over_drivable', 'under_drivable']

# vehicle_info.param.yaml: wheel_base + front_overhang; wheel_tread / 2 + overhang
FRONT = 0.319 + 0.043
HALF_WIDTH = 0.263 / 2 + 0.035
LATERAL_MARGIN = 0.3      # obstacle_stop.param.yaml lateral_margin
LOST = 0.3                # s; a longer dropout is reported. obstacle_stop has no grace period: in
                          # the simulator the stop went 0.1 s after the object did
SILENT = 1.0              # s without any objects message, empty ones included
AHEAD = 0.6               # m either side of the car's centre line: where the person stands
STILL = 0.2               # m; within this of the running median, the person has not moved
MIN_STAND = 4.0           # s; shorter is walking
EMPTY = 15.0              # s at the start with nobody there


# --- record ---------------------------------------------------------------------------

def record(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    topics = [t for t in open(RUN_TOPICS).read().split() if t]
    topics += [t for t in [*NEEDED, *EXTRA] if t not in topics]
    out = args.output or os.path.join(REPO, 'lab3/bags', time.strftime('person_%Y_%m_%d-%H_%M_%S'))
    if os.path.exists(out):
        sys.exit(f'{out} exists')
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)

    rclpy.init()
    node = rclpy.create_node('person_test')
    seen, subs = {}, {}
    deadline = time.time() + 20
    while time.time() < deadline and len(seen) < len(NEEDED):
        types = dict(node.get_topic_names_and_types())
        for t in NEEDED:
            if t in types and t not in subs:
                def cb(msg, t=t):
                    seen[t] = msg
                subs[t] = node.create_subscription(get_message(types[t][0]), t, cb,
                                                   qos_profile_sensor_data)
        rclpy.spin_once(node, timeout_sec=0.1)
    missing = [t for t in NEEDED if t not in seen]
    node.destroy_node()
    rclpy.shutdown()
    if missing:
        print('NOT READY, nothing on:\n  ' + '\n  '.join(missing))
        if TRAJECTORY in missing:
            print('No trajectory: is the car localized, with a 2D Goal Pose set?')
        sys.exit(1)

    # its own session: a Ctrl-C here reaches the recorder once, from us
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', out, *topics], start_new_session=True)
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append(1))
    time.sleep(3)
    if bag.poll() is not None:
        sys.exit('ros2 bag record stopped at once; see above')
    print(f'READY, recording to {out}\nLeave the lane empty for 20 s first.', flush=True)
    end = time.time() + args.seconds if args.seconds else math.inf
    while not stop and time.time() < end and bag.poll() is None:
        time.sleep(0.2)
    died = bag.poll() is not None
    if not died:
        bag.send_signal(signal.SIGINT)
        bag.wait()
    print(f'{"the recorder DIED; " if died else ""}recorded {out}\nreport: lab3/person_test.py report {out}')
    return 1 if died else 0


# --- geometry -------------------------------------------------------------------------

def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def outline(obj):
    """The object's outline in the map, with points every 5 cm or so."""
    pose, s = obj.kinematics.initial_pose_with_covariance.pose, obj.shape
    if s.type == 2 and s.footprint.points:
        corners = [(p.x, p.y) for p in s.footprint.points]
    elif s.type == 1:
        corners = [(s.dimensions.x / 2 * math.cos(a * math.pi / 8),
                    s.dimensions.x / 2 * math.sin(a * math.pi / 8)) for a in range(16)]
    else:
        x, y = s.dimensions.x / 2, s.dimensions.y / 2
        corners = [(x, y), (x, -y), (-x, -y), (-x, y)]
    c, n = math.cos(yaw(pose.orientation)), math.sin(yaw(pose.orientation))
    pts = [(pose.position.x + c * x - n * y, pose.position.y + n * x + c * y) for x, y in corners]
    return dense(pts + pts[:1])


def dense(pts, step=0.05):
    out = []
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        k = max(1, math.ceil(math.hypot(bx - ax, by - ay) / step))
        out += [(ax + (bx - ax) * i / k, ay + (by - ay) * i / k) for i in range(k)]
    return out + pts[-1:]


def path_gap(pts, path):
    """From the car's swept side to the object, m; <= LATERAL_MARGIN is in the way."""
    if not path:
        return math.inf
    return max(0.0, min(math.dist(p, q) for p in pts for q in path) - HALF_WIDTH)


# --- report ---------------------------------------------------------------------------

def read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in NEEDED if t in types]))
    msgs = {t: [] for t in NEEDED}
    while reader.has_next():
        topic, data, t = reader.read_next()
        msgs[topic].append((t * 1e-9, deserialize_message(data, get_message(types[topic]))))
    return msgs


def sightings(msgs):
    """[(t, [(distance, sideways, gap to the path, label)])] per objects message."""
    out, i, j = [], 0, 0
    odom, trajs = msgs[ODOM], msgs[TRAJECTORY]
    path, path_at = [], None
    for t, m in msgs[OBJECTS]:
        while i + 1 < len(odom) and odom[i + 1][0] <= t:
            i += 1
        while j + 1 < len(trajs) and trajs[j + 1][0] <= t:
            j += 1
        ego = odom[i][1].pose.pose
        c, n = math.cos(yaw(ego.orientation)), math.sin(yaw(ego.orientation))
        if trajs and trajs[j][0] <= t and path_at != j:
            path_at = j
            pts = [(p.pose.position.x, p.pose.position.y) for p in trajs[j][1].points]
            path = [p for p in dense(pts)
                    if math.dist(p, (ego.position.x, ego.position.y)) < 12] if len(pts) > 1 else []
        row = []
        for o in m.objects:
            pts = outline(o)
            rel = [(c * (x - ego.position.x) + n * (y - ego.position.y),
                    -n * (x - ego.position.x) + c * (y - ego.position.y)) for x, y in pts]
            label = max(o.classification, key=lambda k: k.probability).label if o.classification else 0
            near = min(rel)
            side = sum(y for _, y in rel) / len(rel)
            row.append((near[0] - FRONT, side, path_gap(pts, path), LABELS[label]))
        out.append((t, row))
    return out


def person(row):
    """The nearest object straight ahead, or None."""
    ahead = [o for o in row if -0.2 < o[0] < 8 and abs(o[1]) < AHEAD]
    return min(ahead) if ahead else None


def find_stands(seen):
    """Group the sightings into places the person stood still. A dropout does not end a
    stand: it ends when the object is next seen somewhere else."""
    stands = []
    for t, o in seen:
        if stands:
            recent = sorted(d for _, (d, *_) in stands[-1][-15:])
            if abs(o[0] - recent[len(recent) // 2]) < STILL:
                stands[-1].append((t, o))
                continue
        stands.append([(t, o)])
    merged = []        # one jumpy frame must not split a stand
    for s in stands:
        if len(s) < 5 and s[-1][0] - s[0][0] < 1:
            continue
        if merged and abs(median(merged[-1]) - median(s)) < STILL:
            merged[-1] += s
        else:
            merged.append(s)
    return [s for s in merged if s[-1][0] - s[0][0] >= MIN_STAND]


def median(stand):
    d = sorted(o[0] for _, o in stand)
    return d[len(d) // 2]


def stops(factors):
    """[(t, True when the module asks for a stop)]"""
    return [(t, any(f.behavior == 3 for f in m.factors)) for t, m in factors]


def share(series, a, b):
    inside = [v for t, v in series if a <= t <= b]
    return 100 * sum(inside) / len(inside) if inside else None


def report(args):
    msgs = read(args.bag)
    empty = [t for t in NEEDED if not msgs[t]]
    if OBJECTS in empty or ODOM in empty:
        sys.exit('the bag has no messages on: ' + ', '.join(empty))
    for t in empty:
        print(f'WARNING: no messages on {t}; its results below mean nothing')
    frames = sightings(msgs)
    t0, t1 = frames[0][0], frames[-1][0]
    times = [t for t, _ in frames]
    silent = max((b - a for a, b in zip(times, times[1:])), default=0)
    bad = []
    print(f'{args.bag}: {t1 - t0:.0f} s, {len(frames)} object messages '
          f'({len(frames) / max(t1 - t0, 1e-9):.1f} Hz, longest silence {silent:.2f} s)')
    if silent > SILENT:
        bad.append(f'{OBJECTS} itself went silent for {silent:.1f} s')
    a, b = msgs[ODOM][0][1].pose.pose.position, msgs[ODOM][-1][1].pose.pose.position
    if math.dist((a.x, a.y), (b.x, b.y)) > 0.2:
        bad.append('the car (or its localization) moved during the test')

    stop = {k: stops(msgs[t]) for k, t in FACTORS.items()}
    phantoms = [(t, o) for t, row in frames if t < t0 + args.empty
                for o in row if o[2] <= LATERAL_MARGIN]
    print(f'\nEmpty lane, first {args.empty:.0f} s: {len(phantoms)} sightings on the path')
    if phantoms:
        bad.append('objects on the path with nobody there (or someone stepped in early)')
        for t, o in phantoms[:3]:
            print(f'  at {t - t0:.1f} s: {o[3]}, {o[0]:.2f} m ahead, {o[1]:+.2f} m to the side')

    seen = [(t, p) for t, row in frames if t >= t0 + args.empty and (p := person(row))]
    stands = find_stands(seen)
    print('\n stood at   time      seen  longest gap  on path  label                  '
          'obstacle_stop  road_user_stop')
    for s in stands:
        a, b = s[0][0], s[-1][0]
        total = sum(a <= t <= b for t in times)
        gap = max(y[0] - x[0] for x, y in zip(s, s[1:]))
        labels = {}
        for _, o in s:
            labels[o[3]] = labels.get(o[3], 0) + 1
        names = ', '.join(f'{k} {100 * v // len(s)}%' for k, v in
                          sorted(labels.items(), key=lambda x: -x[1]))
        onpath = 100 * sum(o[2] <= LATERAL_MARGIN for _, o in s) // len(s)
        pct = {k: share(v, a + 1, b) for k, v in stop.items()}    # 1 s for the planner to react
        cells = ['no data' if p is None else f'{p:.0f}%' for p in pct.values()]
        d = median(s)
        print(f'  {d:5.2f} m {a - t0:5.0f}-{b - t0:<4.0f}s {100 * len(s) // total:4d}%  '
              f'{gap:8.2f} s  {onpath:5d}%  {names:22s} {cells[0]:>13s}  {cells[1]:>14s}')
        if gap > LOST:
            bad.append(f'at {d:.2f} m the object was lost for up to {gap:.1f} s, and the stop with it')
        if 'pedestrian' in labels:
            bad.append(f'at {d:.2f} m it was labelled pedestrian: road_user_stop applies (about 5 m)')
        if onpath < 90:
            bad.append(f'at {d:.2f} m it was beside the planned path, so no stop is expected there')
        elif pct['obstacle_stop'] is not None and pct['obstacle_stop'] < 100 * len(s) / total - 10:
            bad.append(f'at {d:.2f} m the object was seen {100 * len(s) // total}% of the time but '
                       f'obstacle_stop asked for a stop only {pct["obstacle_stop"]:.0f}%')
    for want in args.stands:
        if not any(abs(median(s) - want) <= max(0.2, 0.15 * want) for s in stands):
            bad.append(f'NOT SEEN at {want:g} m: no object held still there')

    if seen:
        last = seen[-1][0]
        print(f'\nLast seen straight ahead at {last - t0:.1f} s; the recording ends at {t1 - t0:.1f} s')
        for k, v in stop.items():
            asking = [t for t, on in v if on]
            if not asking:
                continue
            if asking[-1] > v[-1][0] - 0.5:
                bad.append(f'{k} was still asking for a stop when the recording ended')
            else:
                print(f'  {k} let go {asking[-1] - last:+.1f} s after that')

    print('\n' + ('PASS' if not bad else 'CHECK:\n  - ' + '\n  - '.join(bad)))
    return 1 if bad else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    r = sub.add_parser('record')
    r.add_argument('-o', '--output', help='bag folder (default lab3/bags/person_<date>)')
    r.add_argument('--seconds', type=float, help='stop by itself after this long')
    r.set_defaults(run=record)
    p = sub.add_parser('report')
    p.add_argument('bag')
    p.add_argument('--stands', type=lambda s: [float(x) for x in s.split(',')],
                   default=[3, 2, 1, 0.5], help='where the person stood, m (default 3,2,1,0.5)')
    p.add_argument('--empty', type=float, default=EMPTY, help='s with nobody there at the start')
    p.set_defaults(run=report)
    args = ap.parse_args()
    sys.exit(args.run(args))


if __name__ == '__main__':
    main()
