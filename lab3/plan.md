# Final Project (Option B): Corridor Navigation

Demo 2026-12-22. One route through four segments: parking (1), U-turn in the elevator
lobby (2), obstacle (3), speed control (4). Bonus for all four in one round.

## Step 1: new point cloud map, including the elevator lobby

The Lab 3 map has no points in the lobby: the forward-facing Robin-W never sees into it on
a clockwise drive. The U-turn happens there, so this bag drives into the lobby.

### Route

1. Start on segment 1's start line, facing east. This becomes the map origin.
2. Segment 1 eastbound, slowly past the parking slots. No need to enter them.
3. Into the lobby, one slow loop, out south.
4. Segment 3 southbound, then segment 4 westbound over the bump.
5. Up the left side back to the start, to close the loop. A second lap is optional.

### Constraints

- Still >= 10 s at the start and at the end.
- <= 0.8 m/s everywhere, and slower through the lobby loop.
- No people around, and elevator doors closed.
- Steer with the transmitter.

### Commands

```bash
# on the car
lab3/mapping.sh                          # terminal 1: sensors
lab3/record_map.sh                       # terminal 2: record; Ctrl-C after the end wait
lab3/check_bag.sh lab3/bags/<bag>        # all PASS, or re-record on the spot
mv lab3/bags/<bag> lab3/bags/final_map

# build (GPU; add robin_w_ready_cpu as 2nd arg without one)
lab3/glim.sh lab3/bags/final_map
ros2 run glim_ros offline_viewer --map_path lab3/glim   # VNC: prefix vglrun -d egl
#   "Do optimization?" No -> inspect -> File > Save > Export Points -> lab3/map.ply

# into lab3/map/
lab3/to_pcd.sh
rm lab3/map/lanelet2_map.osm lab3/map/lab3_map.yaml     # old frame, redrawn in step 2
```

### Check in the viewer before exporting

- [ ] Lobby walls on all sides, including either side of the opening.
- [ ] No phantom points behind the elevator doors (polished steel reflects like a mirror).
- [ ] Single, sharp corridor walls. A doubled wall means the loop didn't close.
- [ ] Parking slots and the speed bump visible.


## Step 2: lanelet map (`lab3/map/lanelet2_map.osm`)

Draw one open route in Vector Map Builder, from segment 1's start to segment 4's end. It
doesn't need to be a loop: the route planner searches the lanelet graph from the car to the
goal.

- **Segment 1, parking:** a detour to the **right** (south) into the slot, then left back
  out: straight -> bend right -> slot -> bend left -> straight.
  - **No straight lanelet alongside the detour.** The planner takes the shortest path and
    would skip the slot.
  - Gentle bends: a 1.5-2 m sideways shift over 3-4 m (the car's tightest turn has a
    0.88 m radius).
  - A lower `speed_limit` on the slot lanelet, for the "decelerate" points.
- **Segment 2, U-turn:** an inbound and an outbound lane through the lobby opening, side
  by side and sharing their middle boundary. **No two lanelets on the route may overlap, as the first simulation showed that if there are overlapping lanelets the routing gets cut.**
  - Autoware's behavior path planner (`cutOverlappedLanes`) compares each route lanelet
    with every one at least two steps later. At the first overlap larger than 0.001 m², it
    cuts the path. No parameter turns this off.
  - Consequence: with the way out drawn over the way in, the path ended at the lobby exit
    and the car never got past the U-turn.
  - Lanes that only touch (a shared boundary) overlap by zero area, so they are fine.
    Lanelets need not be 1 m wide: the car is 0.33 m wide, so two ~0.6 m lanes fit a narrow
    opening.
- **Segment 4:** per-lanelet speed limits only (table below). Skip a `speed_bump`
  element: that module is off by default (`launch_speed_bump_module: false`).

### Speed limits

The brief's limits are in m/s; lanelet `speed_limit` is in **km/h** (1 m/s = 3.6 km/h).

| lanelet | brief | `speed_limit` (km/h) |
|---|---|---|
| segments 1-3 | max 1 m/s | **3.6** |
| parking slot | "slow down" | lower, e.g. **2.0** |
| lobby loop | max 1 m/s | 3.6, or lower if the turn tracks badly |
| segment 4, bump sub-segment | avg 1 m/s | **3.6** |
| segment 4, 17.5 m sub-segment | max 3 m/s | **10.8** |

The global cap (`max_speed_kmh` in `speed_limit.yaml`) applies everywhere, so it can't do
this. Set it to 11 and let the lanelets limit each segment.

### Stop lines: two different things

- **The brown start/stop lines on the floor are for the graders, not for Autoware.** Don't
  draw them. A single round drives straight through them. To retry one segment, place the
  car at its start line and set the 2D Goal Pose at its end line.
- **The parking wait is a lanelet2 stop line, drawn in this map:**
  1. Draw a **Stop Line** linestring across the slot lanelet.
  2. Add a **traffic sign** regulatory element (stop sign) that references the stop line.
  3. Attach that element to the slot lanelet.

  The stop-line module is on by default. It stops the car, waits `stop_duration_sec`
  (configured in step 3), then continues. `stop_margin` is 0.0, so the car stops with its
  **front at the line**. Put the line near the far end of the parking box, so the whole car
  is inside it.

### Test

`just lab3 planning-sim lab3/map`. Don't use `just lab3 check-lanelet`: it checks for a
closed clockwise loop, and this map isn't one, so it will fail.

## Step 3: config

- [x] **Parking wait:** `planning_rc/stop_line.param.yaml`, `stop_duration_sec` 1.0 -> 3.0,
      loaded by `autosdv_planning_component.launch.xml` when `planning_profile:=rc`.
      Rebuild once: `colcon build --base-paths src --symlink-install --cmake-args
      -DCMAKE_BUILD_TYPE=Release --packages-select autosdv_launch`.
- [x] **U-turn emergency stop:** `planning_rc/velocity_smoother.param.yaml`,
      `sparse_min_interval_distance` 4.0 -> 0.5 m. (Another reason why the first simulations failed)
      - Beyond the first 2 s ahead of the car, the smoother keeps at least this much
        spacing between trajectory points.
      - 4 m chords across the ~9 m lobby loop left a 126° turn between neighbouring points.
        The planning validator rejects anything over 115° (`relative_angle`), so the car
        emergency-stopped as soon as the loop came into range, at the first parking bend.
      - At 0.5 m the sharpest turn between points is 46°. RViz never showed the fold,
        because it draws the path, not the smoother's resampled trajectory.
- [x] **3 m/s:** `autosdv_speed_limit`'s `MAX_KMH` 10 -> 11. Then set `max_speed_kmh: 11` in
      `src/planning/autosdv_speed_limit/config/speed_limit.yaml` (it applies within a
      second, no restart). Lower it while tuning other segments.
- [ ] **Obstacle stop:** the obstacle is a **person standing mid-lane**. `stop_margin` 0.5 ->
      1.0 m in `planning_rc/obstacle_stop.param.yaml`; verify on the car (Step 4a).
      - The stop has no grace period. In the simulator it went 0.1 s after the object did: with
        the car stopped in Auto, losing the object for 1 s let it drive 0.67 m, from 0.74 m to
        0.07 m away (margin 0.5 m). The larger margin only buys time.
      - It is measured along the path and only applies to objects on it, so it does not make
        the car stop for corridor walls.
- [ ] **Pedestrians: `road_user_stop`, a second stop module (left as it is).**
      - Autoware runs it by default, with upstream's `road_user_stop.param.yaml` from `/opt`.
        It stops **5.0 m** before **pedestrians and bicycles** (3.0 m at the goal) within 1.0 m
        sideways of the trajectory. The planner keeps the earliest stop.
      - It ignores `unknown`, which is what the LiDAR clustering calls everything. Only
        CenterPoint can label a person `pedestrian`; it is expected not to from a LiDAR this
        low, but that is unproven with the Robin-W and a real person.
      - If the static test ever shows `pedestrian`: add a `planning_rc/road_user_stop.param.yaml`
        with RC-scale margins.

## Step 3.5: simulate before the car

The RC simulator runs planning, control and the car's vehicle interface on a car model,
plus dummy perception. It has no LiDAR, no NDT and no real perception.

**Dummy objects reach the planner only since 2026-12-11.**
- Before, `rc_sim.launch.xml` passed `perception/enable_object_recognition:=false`.
- With that setting, Autoware's simulator does two things:
  - It publishes the RViz dummy objects only to `/perception/object_recognition/detection/objects`.
  - It runs an `empty_objects_publisher` that keeps `/perception/object_recognition/objects`
    empty.
- The planner reads `/objects`. So a dummy pedestrian on segment 3 was never seen, and the
  car drove past it.

Launch changes:
- `src/sim/autosdv_rc_sim/launch/rc_sim.launch.xml`: new `object_recognition` argument,
  passed to `perception/enable_object_recognition`. It defaults to `false`, so `just sim rc`,
  Lab 2 Part 1 and `just sim grade` are unchanged.
- `src/lab/autosdv_lab3/launch/lab3_planning_sim.launch.xml`: new `object_recognition`
  argument, default `true`, passed through. Autoware's tracker and map-based prediction now
  turn the dummy objects into `/objects`. Add `object_recognition:=false` for the old
  behaviour.
- The installed files are symlinks into `src/`, so no rebuild is needed.

```bash
just lab3 planning-sim lab3/map          # car spawns at the map origin = segment 1's start
```

In RViz: 2D Pose Estimate at the start if needed, then a 2D Goal Pose at segment 4's end,
then **Auto**. Set `max_speed_kmh: 11` first.

- [ ] **Route:** one goal drives all four segments. "No route" means a lanelet mistake.
- [ ] **Parking:** into the slot, stops with the whole car inside the box, waits 3 s, continues.
- [ ] **U-turn:** the planner accepts the loop and the car follows it. The real servo's
      turning radius is still checked on the car.
- [x] **Obstacle:** use RViz's 2D Dummy Car/Pedestrian tool to put an object on segment 3,
      **velocity 0**. A moving one may be treated as crossing, and `ignore_crossing_obstacle`
      is true. The car stops about 1 m before it, and continues after you delete it. This
      tests planning only.
      - Prefer a **dummy car** (or `unknown`, if the tool offers it). A **pedestrian** also
        triggers `road_user_stop` (Step 3), which stops ~5 m short. The real person is
        expected to be `unknown`, which it ignores.
      - Check that the object is on `/perception/object_recognition/objects`.
      - Check which module stopped the car: the stop wall's label in RViz, or
        `ros2 topic echo /api/planning/velocity_factors`.
      - **Passed 2026-12-11** with a dummy car, Velocity 0, `stop_margin` 0.5 m. The stop wall was 0.5 m before
        it, the car stopped there, and it drove on after the car was deleted.
      - The 2D Dummy Car tool defaults to **3 m/s** (Autoware's `autoware.rviz`), so the
        car drives off as soon as it is placed. Set Velocity to 0 under Panels → Tool
        Properties → 2D Dummy Car before placing it. The setting resets on every sim restart.
- [ ] **Speed:** 3.6 km/h over the bump, up to 10.8 km/h, then slows down.

**Localization** isn't in the simulator. Replay the mapping bag, which drives the course,
through the full stack:

```bash
just lab3 replay car_b lab3/map
ros2 bag play lab3/bags/final_map --clock     # second terminal
```

- [ ] The pose holds through the lobby loop.

## Step 4: tune each segment on the car, recording bags (`just lab3 record`)

### 4a. Does the LiDAR detect a person?

Static test first, then a recorded bag at home. **No Auto run with a real person until the
static test passes**; then start with a person-sized dummy, someone ready on the transmitter.

**1. Static test on the car** (no driving, no Auto), at **segment 1's start line**:

1. `lab3/run.sh`, 2D Pose Estimate in RViz, wait until localization is initialized.
2. **2D Goal Pose** further along the route, so the trajectory appears. Don't press Auto:
   obstacle_stop only checks objects against the planned path.
3. `source scripts/env.sh; lab3/person_test.py record`, and wait for READY.
4. Leave the lane empty for 20 s.
5. The person stands straight ahead, 3 m, 2 m, 1 m, then 0.5 m from the front bumper, 15 s
   each. Not 5 m: the route bends towards the slot about 4 m in, so that is off the path.
6. Walk well clear of the lane, wait 10 s, then Ctrl-C.
7. `lab3/person_test.py report lab3/bags/person_<date>`.

**If Claude Code runs the test** (on the car, or a machine that sees its ROS topics): the user
does steps 1-2 and is the person in steps 4-6; Claude does steps 3 and 7.
- Run `record` in the background and tell the user to walk out only once it prints READY. If it
  prints NOT READY, it names the missing topics; no trajectory means no goal is set.
- When the user is back and says so, stop it with `kill -INT <pid of person_test.py>`, wait for
  "recorded ...", then run `report` on that bag.
- Report each distance: seen or not, dropouts, label, whether obstacle_stop asked for a stop.
  `CHECK:` at the end lists every problem; exit code 1 means there was at least one.
- Never engage Auto. Nothing is analysed live, so this does not protect anyone.

Then repeat at **segment 3's start line**, at least at 1 m and 0.5 m
(`report ... --stands 1,0.5`): the walls there are different.

- [ ] Seen at every distance, no dropout over 0.3 s, obstacle_stop asking for a stop.
- [ ] Label always `unknown`. `pedestrian` means road_user_stop applies (Step 3).
- [ ] Empty lane: nothing on the path.

Things to know:
- The person stands upright, mid-lane, at least 0.5 m from both walls. The compare-map filter
  deletes points within about 0.5 m of the map (`distance_threshold` in
  `pointcloud_map_filter_indoor.param.yaml`): walls **and floor**. So a 30 cm box, or someone
  crouching or against a wall, may never become an object. The Lab 3 chair at the final corner
  was this case: 0.2-0.5 m from the wall.
- If a distance is NOT SEEN, find the stage that lost the person in RViz:
  `/perception/object_recognition/detection/pointcloud_map_filtered/pointcloud` (the map
  filter), then `.../detection/clustering/objects` (fewer than 10 points?), then
  `/perception/object_recognition/objects` (tracking).
- The ZED also detects people, on `/perception/object_recognition/detection/camera_objects`,
  but nothing reads that topic: the planner only gets the LiDAR's objects.
- Standing still is the **best case**: phantom wall objects and late detection only show up in
  motion. Hence the bag below.

**2. Record a bag, to iterate at home:** drive slowly toward a dummy by transmitter, stop
short of it, then have it removed. Record the raw sensors:

```bash
ros2 bag record -o lab3/bags/obstacle $(cat src/lab/autosdv_lab3/config/record/run_topics.txt)
```

At home, replay it through the full stack: real perception and obstacle stop, the same
as on the car.

```bash
just lab3 replay car_b lab3/map
ros2 bag play lab3/bags/obstacle --clock
```

Tune `planning_rc/obstacle_stop.param.yaml`, and perception if needed, against that bag
before taking the car out again.

## Step 5: full single-round runs (bonus)

## Step 6: deliverables

- Video and slides.
- `lab3/pack.sh`
- `team<N>_laps.zip`
