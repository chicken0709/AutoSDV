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
- **Segment 2, U-turn:** two lanes through the lobby opening, so the route never uses a
  lanelet twice:

  ```
           ┌─── lobby ───┐
           │   ╭──→──╮   │      loop turns right (clockwise)
           │   ↑     ↓   │      ~1.8 m between the lanes' centrelines
           │   │     │   │
   seg 1 ──┴─→─╯     ╰─→─┴── seg 3 (south)
    (east)  in: west lane   out: east lane
  ```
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
- [x] **3 m/s:** `autosdv_speed_limit`'s `MAX_KMH` 10 -> 11. Then set `max_speed_kmh: 11` in
      `src/planning/autosdv_speed_limit/config/speed_limit.yaml` (it applies within a
      second, no restart). Lower it while tuning other segments.
- [ ] **Obstacle stop:** verify, then tune (with step 4). Does the box appear on
      `/perception/object_recognition/objects`? Does the corridor's 1.2 m pinch, with its
      0.3 m lateral margin, stop the car with no box there? `stop_margin` is 0.5 m;
      change `planning_rc/obstacle_stop.param.yaml` only if testing says so.

## Step 4: tune each segment on the car, recording bags (`just lab3 record`)

## Step 5: full single-round runs (bonus)

## Step 6: deliverables

- Video and slides.
- `lab3/pack.sh`
- `team<N>_laps.zip`
