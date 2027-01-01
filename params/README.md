# Parameters

[← Documentation](../docs/README.md)

This folder holds the steering, vision-cruise, recording, display and camera
calibration values for the KIA K7 YG HEV. `controlsd` checks its two runtime
JSON files (`steering.json`, `adaptive_cruise.json`) every second, so a change
from the web console or by hand applies within a second, engaged or not,
keeping the control and PID state.

Who writes each file and which process reads it:

```mermaid
flowchart LR
    web["web console"]
    subgraph params["params/"]
        steering["steering.json"]
        cruise["adaptive_cruise.json"]
        recording["recording.json"]
        display["display.json"]
        calib["calibration.json"]
        flow["flow_calibration.json"]
    end
    web --> steering & cruise & recording & display
    steering --> controlsd
    cruise --> controlsd
    steering -.-> locationd
    recording --> recordd
    display --> modeld & overlayd & obdd
    calib <--> modeld
    flow <--> modeld
    classDef pixel fill:#e7f5f4,stroke:#1f9e9a,color:#1f2328
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef group fill:#ffffff,stroke:#d1d9e0,color:#59636e
    class params group
    class controlsd,locationd,modeld compute
    class overlayd pixel
    class web,steering,cruise,recording,display,calib,flow,recordd,obdd proc
```

modeld loads the two calibration files at start and saves them as it learns.
locationd reads only `steer_actuator_delay` from `steering.json`, once at start
(the dotted line).

The default directory is `params/` in the runtime's working directory. To use
another directory, set `EDGEPILOT_PARAMS_DIR=/path/to/params`. In the tables
below, the value is the one in the repository's file, and the range is what the
loader clamps a number to.

## Before tuning

- Change steering torque, fixed vehicle values and CAN communication values
  only while stopped.
- Do not let the driver tune the vision cruise while driving. A passenger
  changes one item at a time, by a small step.
- On the Panda, first check the data and the load in `nooutput` or with TX
  disabled.
- Change one value at a time, by a little, and keep logs from before and after
  the change.
- The loader clamps a number outside its allowed range to the range in the
  tables below.
- JSON has no comments, so the descriptions are kept in this document.
- Do not replace the vehicle specs with another car's values.
- The web console (port 8080) always runs with the manager. Its Vehicle tab
  chooses Auto-learn or Manual for each learner's values (`use_live_*` below);
  see [Runtime options](../docs/runtime-options.md#web-console).
- The web console greys out a value while another value leaves it unused and
  says why, for example the cruise gaps while vision cruise is off. It can
  still be edited. The conditions are the `unused` entries in
  `scripts/web_console/param_metadata.py`.

## recording.json

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `enabled` | false | bool | | Changed from the web Recording tab, or by a long press on the HUD's status pill. On, it saves the 1280x720 20 FPS frames the model actually selected with the AX630C hardware H.264 encoder (VENC), and records CAN RX/TX and the model and control state with them. |

A recording is created under `recordings/<time>/`. The video is split into
60 s H.264 segments (`road.h264`). The original capture time of each frame
is saved in each segment's `frames.bin`, CAN and state in 60 s chunks
`events/NNN.bin`, and the parameters of the time in `params/`. When the free
space is below 5 GiB or 10% of the total capacity, a new recording does not
start, or the one in progress ends.

## display.json

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `enabled` | true | bool | | Turns only the backlight on or off (duty 0); the LCD video pipeline keeps running. |
| `brightness_percent` | 100 | % | 1 to 100 | Duty of backlight PWM3 (pwmchip0/pwm3, 10 kHz, normal polarity). The actual duty is brightness x the board maximum (`disp_max_backlight` in `/boot/board`, default 95%). |
| `alert_volume_percent` | 40 | % | 0 to 100 | Volume of the alert sounds on the board speaker. 0 makes no sound. overlayd checks the file every second, applies a change and plays a confirmation tone once. |
| `lane_change_sound` | true | bool | | Plays the lane-change start sound, two short notes when a lane change starts ([Alert sounds](../docs/hud.md#alert-sounds)). Off, a lane change starts silently; the other alerts are not affected. Without a value it is on. |
| `obd_enabled` | false | bool | | Connects to the Bluetooth ELM327 in the OBD port. obdd checks the file every second and starts or stops `edgepilot-elm327.service`. Off, a lane change asked for from the web console starts after 2 s without the turn signal. Without an ELM327 around, the search slows Wi-Fi ([The ELM327 link](../docs/board-setup.md#the-elm327-link)). Without a value it is off. |
| `camera_offset_m` | 0.05 | m | -0.35 to 0.35 | When the board is mounted to one side of the car's centre, shifts the input image so the model sees as if from the car's centre (the sunnypilot camera offset method). Positive moves the car left within the lane (with the board on the driver's side, + by that distance). Applies in every path mode, and the HUD lane lines follow. Beyond ±0.35 m the lead and traffic-light detection get worse, so it is blocked. modeld checks the file every second and moves a changed value at 0.1 m/s. |
| `camera_height_m` | 1.22 | m | 0.8 to 2.0 | Height of the camera above the road. It sizes the effect of `camera_offset_m` and places the lead in the image for the optical-flow lead track. modeld moves a changed value at 0.1 m/s, as it does the offset. |
| `calibration_use_flow` | true | bool | | Takes the warp calibration's pitch and yaw from the optical-flow estimate (the direction of camera motion measured directly in the image, `flow_calibration.json`). It is used only while the flow estimate is usable (3 blocks or more, block-median standard deviation within 0.5°, within upstream's angle limits); otherwise the model pose calibration (`calibration.json`) is used. Roll is the pose calibration's value. modeld checks the file every second and switches to flow only while disengaged (if the setting changes while engaged, or the flow estimate appears while driving, it waits for the disengagement). If flow stops being usable (standard deviation over 0.8° and so on), it goes back to pose even while engaged. It moves the warp towards the new value by 1/5 of the remaining difference per second, at least 0.05°/s. While flow drives the warp (moving included), the pose calibrator pauses and leaves its last value and `calibration.json` as they are. Changed from the camera calibration card on the web Vehicle tab, which refuses it while engaged ([Flow calibration](../docs/flow-calibration.md)). Without a value it is off (pose). |

The settings are changed from the web Device settings tab. The web console only
edits the file; overlayd applies the backlight and the alert volume within 1 s,
and the backlight again every time it starts.

## adaptive_cruise.json

This feature uses the vision model's lead distance and relative speed, and if
wanted the speed the model plans, to press only the `SET-` and `RES+` buttons of
the stock fixed-speed cruise.

> [!WARNING]
> It does not control the throttle or the brakes, so it guarantees neither the
> gap nor any deceleration. The stock cruise slows by regenerative braking only,
> about 0.12 g at most, not below 30 km/h, and switches itself off near 29 km/h.
> The driver must always do the braking beyond that.

It works only while the stock cruise is engaged
([Stock cruise state](../docs/k7-panda-port.md#stock-cruise-state)): turn on the
cruise main switch before pressing `SET`. With the main switch off, `SET` starts
the steering but no cruise, so nothing can bring the speed back up.

Pressing the brake pedal turns it off together with the stock cruise
([Brake signals](../docs/k7-panda-port.md#brake-signals)). Button control starts
again only once the driver turns the stock cruise back on with `SET` or `RES`. A
foot that only rests on the pedal does not turn it off: the car goes on slowing
for a lead and does not speed up until the foot is gone.

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `enabled` | false | bool | | Turns on the vision-based stock cruise button control. Changing it to `false` releases the automatic button pulse in progress at once. |
| `standstill_gap_m` | 5.0 | m | 2 to 20 | Base distance added to the target gap whatever the speed. |
| `following_time_s` | 1.8 | s | 0.8 to 4.0 | Time gap multiplied by the current speed to make the dynamic gap. |
| `max_acceleration_kph_per_s` | 2.0 | km/h/s | 0.5 to 5 | How hard it speeds up at most. The set speed is raised only as far above the current speed as this needs ([how the stock cruise answers](../docs/lead-flow.md#how-the-stock-cruise-answers)). |
| `max_deceleration_kph_per_s` | 3.5 | km/h/s | 0.5 to 5 | How hard it slows at most, likewise. When that is not enough to keep 1 s to the lead, or the model's plan takes more than 0.55 m/s², it slows as hard as this K7's stock cruise can, about 4.3 (0.12 g). |
| `follow_model_slowdown` | false | bool | | Also slows where the model plans to slow down without a lead, mostly before curves and traffic lights ([how](../docs/lead-flow.md#slowing-for-the-road)). It slows to 30 km/h and does not stop: at a red light the driver has to brake. |

The rules of the button decision are code constants (`adaptive_cruise.cc`,
`stock_cruise.cc`):

- Behind a lead it looks at both cars 2.5 s ahead and slows or speeds up by the
  difference in speed and by the gap error, more when the car comes closer or is
  nearer than wanted, but no more than it takes to arrive at the wanted gap
  ([How it follows](../docs/lead-flow.md#how-it-follows)).
- With `follow_model_slowdown` it also slows for the speed the model plans 5 to
  10 s ahead, by about 10 km/h at most where the road does not bend and the
  model does not want to slow down a lot. `RES+` once the car has slowed by
  2 km/h makes it ignore the model for 10 s, `SET-` ends that ([Slowing for the
  road](../docs/lead-flow.md#slowing-for-the-road)).
- The stock cruise pulls harder the further its set speed is from the current
  speed. So the distance between them sets the strength: 14 km/h below for the
  default slow-down, 10 km/h above for the speed-up, and about 22 km/h below
  when it has to slow as hard as it can.
- A press lasts 40 ms, which is how long the driver's shortest counted press
  lasts, and `pandad` repeats it every millisecond so that the car misses fewer
  ([Cruise buttons](../docs/k7-panda-port.md#cruise-buttons)). It still misses
  about a quarter.
- `SET-` can follow every 0.2 s, the pace of a driver tapping fast, and `RES+`
  every 0.3 s.
- A lead within 60 m counts at once, a farther one once it has been seen for
  1.5 s. One that drops out is kept for 0.6 s. Then the car holds its current
  speed, or keeps its set speed if it was slowing hard, and 2 s after the lead
  is gone the set speed goes back up to the driver's
  ([why](../docs/lead-flow.md#coming-back-to-the-drivers-speed)).
- It presses when that brings the stock cruise nearer to the wanted strength by
  0.2 km/h/s. Behind a lead it takes 0.7 right after a press and 0.3 from 1.5 s
  on, and 0.5 more to turn back within 3 s, so noise in the lead measurement
  does not send `SET-` and `RES+` in turn. When it has to slow by more than
  1.5 km/h/s, it presses `SET-` for the slightest gain and no `RES+`.
- This car does not report the set speed on CAN, and a press may not count. So
  the controller keeps several possible set speeds and weighs them by how the
  car speeds up and slows down ([How it
  follows](../docs/lead-flow.md#how-it-follows)):
  - A press counts 2 km/h from the set speed, or from the current speed if the
    car is more than 2 km/h beyond it: after `RES+` in a slow-down the set speed
    is 2 km/h above the current speed ([What a press
    does](../docs/lead-flow.md#how-the-stock-cruise-answers)).
  - Presses that did not reach the car show up this way, and are repeated. After
    8 presses one way that the car does not follow, it waits 3 to 20 s before
    each further one. While it slows for a lead or the plan it goes on with
    `SET-`.
  - On a slope over 3.5%, measured with the body's acceleration sensor, a car
    that cannot hold its speed must not pile up presses. There it presses
    nothing once the driver's speed was held on the flat, and on the way back to
    it at most 12 times more than it takes if every press counts.
  - None of it counts until 3 s after the accelerator is released: the driver's
    pedal is not the set speed.
- If the steering or the vision cruise stops in the middle of a slow-down, the
  stock cruise keeps the set speed it has at that moment and goes on slowing to
  it: about 22 km/h below the car's speed when it slowed as hard as it can, else
  up to 14. In the middle of a speed-up it is up to 10 km/h above.
- The set speed cannot go under 30 km/h. At 30 the stock cruise ignored `SET-`
  23 times in the driver's test of 2026-12-31, and it ignores a `SET` below
  30 km/h (twice in the recordings). `RES` after such a `SET` goes back to the
  speed before it, and so does the vision cruise.
- The driver's speed is the speed at `SET`, also when `SET` is pressed while on
  the accelerator. `SET-` lowers it to one step below the car's speed or the
  current set speed, whichever is higher, `RES+` raises it but never lowers it,
  and `RES` after braking brings back the last one. Each press counts at once.
  After one against the car's motion, such as `RES+` while it slows, the way the
  car goes within 2 s decides what the press did, and the speed it then settles
  at replaces the count. After a press while the cruise is engaged the automatic
  buttons wait 2 s, after the press that engages it 1 s.
- A button held down moves the car as long as it is held, and the speed at its
  release is the set speed. That movement tells it from a tap, not the time: the
  car slows by 1.5 km/h while `SET-` is down, or speeds up by as much and past
  the estimate while `RES+` is. How long this stock cruise wants a button held
  has not been measured, and an estimate that is too low lets the car close in
  on a lead.

## steering.json

### Base torque limits

The torque limits are code constants, not settings: 384 at most, 3 up and 7
down per frame, and the driver clamp (allowance 50, multiplier 2) are what the
panda's Hyundai safety enforces (`kHyundaiSteer*` in `src/car/hyundai_can.h`,
`safety_hyundai.h`). To change them, change the panda firmware with them.

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `enabled` | true | bool | | `false` disables the steering controller. |
| `steering_pressed_threshold` | 200 | MDPS raw torque | 0 to 500 | Above this the driver is steering: the torque PID's integral stops and `lane_keeping_law` hands over. It goes through a 5-frame filter and is separate from the panda's driver clamp. Upstream's Hyundai value is 150; this car has used 200 since 2026-10-02. |

### openpilot torque controller

The values have the form of openpilot's `latcontrol_torque`
(lateral-acceleration space): torque = (FF + P + I) ÷ `torque_lat_accel_factor`
+ friction, so KP and KI compare with the upstream numbers whatever the factor
([Torque controller](../docs/lateral-control.md#torque-controller)).

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `torque_lat_accel_factor` | 2.66 | m/s² | 0.5 to 5.0 | Lateral acceleration that normalised torque 1.0 produces (openpilot `latAccelFactor`). torqued starts from it and learns. |
| `torque_kp` | 0.8 | gain | 0 to 10 | Proportional gain on the lateral-acceleration error from 30 m/s up (openpilot `KP`). It is the last point of upstream's gain by speed, whose points up to 15 m/s are fixed. |
| `torque_ki` | 0.3 | gain | 0 to 2 | Integral gain on the lateral-acceleration error (openpilot `KI`). A higher value clears a lasting error sooner, such as the drift at the end of a curve. Upstream has 0.15; with 0.3 the car keeps 1 to 3 % closer to the lane centre in replay. |
| `torque_friction` | 0.1 | normalised torque | 0 to 0.3 | Torque added in the error's direction to overcome the steering friction (openpilot `friction`). torqued starts from it and learns. |
| `steering_angle_deadzone_deg` | 1.0 | ° | 0 to 3 | No friction compensation while the error is within what this steering angle produces (openpilot `steeringAngleDeadzoneDeg`), up to 40 km/h and fading out by 60. With `torque_straight_kp_scale` it stops the K7's [wheel shake](../docs/lateral-control.md#low-speed-wheel-shake) on slow straights. 0 is upstream's Hyundai value. |
| `torque_straight_kp_scale` | 0.7 | factor | 0.3 to 1.0 | Factor on the proportional gain on straights up to 36 km/h, back to 1 by 54. 1 is upstream. |
| `torque_compare_delay` | 0.3 | s | 0 to 1.0 | The PID compares the wheel with the request sent this long ago. 0 uses the path delay, as upstream. Shorter turns the wheel earlier: less slow weave, more fine wheel motion. Longer than the car's own steering delay, the torque drops out as a curve tightens. |
| `steer_torque_max` | 280 | MDPS raw torque | 100 to 384 | The most torque the controller sends; its output, its integrator and the saturation check (`TAKE CONTROL`) stop here. The K7's MDPS follows a request only up to about 270 to 290 ([MDPS torque limit](../docs/lateral-control.md#mdps-torque-limit)): more buys no force and leaves late at the end of a curve. The normalisation and the panda's limit stay at 384. Another car starts from its `STEER_MAX` in opendbc. |

### Vehicle model and delay

On the web console's Vehicle tab each `use_live_*` switch reads Auto-learn or
Manual.

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `steer_ratio` | 16.23 | ratio | 8 to 25 | Steering-wheel angle to front-wheel angle. paramsd starts from it and learns. |
| `tire_stiffness_factor` | 0.83 | factor | 0.2 to 2.0 | Correction of the reference tyre stiffness. paramsd starts from it and learns. |
| `angle_offset_deg` | -1.77 | ° | -10 to 10 | Straight-ahead offset of the steering-angle sensor, subtracted before the curvature is computed. With it wrong, curves to one side look under-turned and to the other over-turned. |
| `torque_lat_accel_offset` | -0.23 | m/s² | -1.0 to 1.0 | Constant lateral-acceleration bias subtracted from the feed-forward (openpilot `latAccelOffset`). Positive corrects a pull to the right. torqued's own offset replaces it. |
| `steer_actuator_delay` | 0.42 | s | 0.01 to 1.0 | How far ahead the path is read until lagd's estimate is settled (the [read lead](../docs/lateral-control.md#read-lead) comes on top). |
| `path_read_lead_s` | 0.2 | s | 0 to 0.5 | Read this much further ahead than the delay; the lane path takes it only at speed. Less slow sway on straights, further inside in curves ([Read lead](../docs/lateral-control.md#read-lead)). openpilot with lagd adds nothing. |
| `min_steer_speed_mps` | 0.5 | m/s | 0.5 to 20 | At or below this speed steering rests (openpilot `CP.minSteerSpeed`): zero torque, the HUD reads `SPEED LOW`, and it stays engaged. The steer request stays on, unlike upstream. |
| `use_live_vehicle_params` | true | bool | | Uses what paramsd learns while driving (steering ratio, tyre stiffness, steering-angle zero, road roll) instead of the values above. If the learned values become invalid after calibration, it disengages with `paramsd_invalid`. Off, it only computes and records. The state is kept in `live_parameters.json`. |
| `use_live_torque_params` | true | bool | | Uses what torqued learns: the factor within ±30 %, the friction within ±50 %, and the offset. Until its buckets are full the saved values apply, or the ones above with an offset of 0. It leaves out points while the driver steers by upstream's Hyundai rule (more than 150 for 5 ticks) and pauses while the car is off. The state is kept in `live_torque_parameters.bin`. |
| `use_live_delay` | true | bool | | Uses the steering delay lagd estimates (desired curvature → actual yaw rate) for the path and for torqued, once it is settled (5 blocks). If locationd stops, the last estimate stays in use. |

### Lane mode

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `lane_path_weight` | 3.0 | weight | 0.5 to 10 | How hard the lane MPC pulls the car back to the lane centre (openpilot 0.9.4's `PATH_COST`, 1). In Laneless mode it acts only where that mode follows the lane path: beside a left pocket and while the car rolls slowly toward a stop. More: closer to the centre in curves, more lateral jerk ([Lane MPC](../docs/lateral-control.md#lane-mpc)). |
| `lane_keeping_law` | false | bool | | **KIA K7 YG HEV only**: its weights and steering plant were fitted to this car and are not learned while driving, so leave it off in any other car. In Lane mode above 30 km/h a fitted law steers instead of the lane MPC and the torque PID, which take over again at lower speed, on the model path, in lane changes, in hard bends and while the driver turns the wheel. While it steers, `torque_*`, `steer_actuator_delay`, `use_live_delay`, `path_read_lead_s`, `steering_angle_deadzone_deg` and `lane_path_weight` do not act. Switch it on only after lagd has settled, which does not learn while it steers. Gains and costs: [Lane keeping law](../docs/lateral-control.md#lane-keeping-law). |
| `lane_split_anchor` | true | bool | | Where an edge lane widens and splits (a pocket beside the leftmost lane; a right-turn lane, exit, merge or bus bay beside the rightmost), the path keeps half the pre-widening width from the line that continues, not the middle of the two lines. With a blinker toward the split that has not been used for a lane change or a turn, it follows that side's line into the new lane. Laneless mode does this only beside a left pocket. See [Lane splits](../docs/lateral-control.md#lane-splits). |

### Path mode

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `laneless_mode` | false | bool | | `false` is Lane mode: the lane centre while the lines are clear, the model path where they are not ([Model path](../docs/lateral-control.md#model-path)). `true` is Laneless mode, openpilot master's method (`get_curvature_from_plan`; the lane path only beside a [left pocket](../docs/lateral-control.md#left-pockets-in-laneless-mode) and while [the plan is too short](../docs/lateral-control.md#path-memory) before a stop): the desired curvature is `2·ψ(t_d)/(v·t_d) − ψ̇(0)/v` from the model plan, with t_d the steering delay plus the plan's age plus the read lead. The HUD shows the path in use as `LANE` or `LANELESS`. Lane changes work through the model's desire input in both. |
| `action_mode` | false | bool | | `true` is Action mode, the way openpilot master steers: the desired curvature is the model's own `action` output, `out_action[0] / max(2.5, v)²`, instead of a reading of its path, and `laneless_mode` is not looked at. **KIA K7 YG HEV only**, like `lane_keeping_law`: above 28 to 32 km/h, after 3 s of nearly straight driving, the torque comes from the inverse of the measured steering plant instead of the torque PID, and lagd does not learn meanwhile. The request stays within 0.35 m/s² (less below 18 km/h) plus 10 % of what the model path asks for 0.68 s ahead. Beside a left pocket that path is the one Laneless mode follows there (`lane_split_anchor`). An action that stays at that limit for 0.5 s, a value that is not a number and a model without `out_action` leave the path to steer. **Use it only with a model whose action was trained for this car**: with openpilot's own models, and ours up to 70, the action keeps the middle of the lane about half as well as the path. The model's longitudinal action is only recorded (this car's cruise takes buttons, not accelerations). The HUD shows `ACTION`. Judged in simulation only, not driven. See [Action mode](../docs/lateral-control.md#action-mode). |

### Lane change

Lane changes work as in openpilot's desire_helper, from 30 km/h up
(`kLaneChangeMinSpeedKph`; upstream 20 mph). Turning on the blinker and pushing
the wheel that way (driver torque over 150, 1.17 Nm at the column) starts one:
the model gets a lane-change desire pulse, the lane-line weight is taken away
over 0.2 s (openpilot takes 0.5 s), and the board plays a short two-note sound
([Alert sounds](../docs/hud.md#alert-sounds)). It ends when the model says the
lane change is done (`desire_state` lane-change probability below 0.02, not in
its first 0.5 s), when 10 s have passed, or when the steering is inactive
(openpilot `latActive`: also at a standstill and in the large-angle pause). At
the end the lane lines come back over 0.5 s (openpilot takes 1 s).

On top of openpilot:

- **One lane change per blinker.** With the blinker still on after a lane
  change, another needs the blinker switched off and on again (switching to the
  other side counts). A blinker left on through a ramp or a turn exit used to
  start a lane change every 4.5 s.
- **The push has its own threshold.** The start reads that tick's driver
  torque against a fixed 150, upstream's Hyundai `STEER_THRESHOLD`, and not
  `steering_pressed_threshold`, which is 200 on this car. With 200 the pushes
  peaked at 289 and some pushes after a one-touch blinker started nothing; the
  replay behind 150 is in
  [Lane changes and turns](../docs/lateral-control.md#lane-changes-and-turns).
- **A command from the web console.** The lane-change card on the Steering
  tab asks for a lane change to the left or right without the blinker and the
  push. The planner asks for that side's turn signal, which `obdd` lights
  through the car's gateway over the ELM327 in the OBD port
  ([Turn signal](../docs/lateral-control.md#turn-signal)), and starts 1 s
  after `CGW1` shows it on; if it is not on within 2 s (no ELM327, or the
  gateway refused) it starts without it. With that side's blinker already on,
  or a push that way while it waits, it starts at once. Pushing the wheel the
  other way while it waits, or steering stopping, gives up. The turn signal
  stays on until the change ends (done, cancelled, or steering off). Nothing
  checks the next lane. Any blinker on that side during such a change belongs
  to it, so the change does not wait for another push afterwards: the lit
  lamp's flashes are off for 0.55 s, longer than the 0.5 s the blinker is held
  between flashes, so it reads as switched on again every second. A lane
  change started with the lever and a push leaves the turn signal to the
  driver. The server refuses the command when
  `controlsd` is not steering, when steering is paused or faulted, below
  30 km/h, during a lane change or its turn signal, or
  when it arrives more than 2 s after the reading the press was made on (a
  Wi-Fi stall). The planner drops
  it when that side is a road edge, during a blinker turn, or with the other
  blinker (or one that already made its lane change) on. A dropped command
  is gone: nothing starts later. The command is a file in `/dev/shm` that
  `controlsd` reads and removes every 0.1 s
  (`src/controls/lane_change_request.h`). It is not recorded, so a replay of
  such a drive does not start that lane change.
- **Pushing back cancels.** Steering against the lane change for 0.2 s
  (filtered like the controller's steering-pressed) cancels it. The lane
  lines then come back at once, without a drop to the model path: the fade
  scales the lane probabilities after their 2/s rate limit. Before 2026-10-22
  it scaled them before the limit, and 11 of 13 cancels briefly fell back to
  the model path.
- **A blinker turn is a turn, not a lane change.** Below 55 km/h a lane change
  does not start while the car slows by more than 0.75 m/s² (the driver is
  braking for a turn). Turning the wheel 45° or more with the blinker on ends
  any lane change and blocks another for that blinker. Turned toward the
  blinker, the model gets a turn desire (repeated after 6.5 s, just before the
  pulse leaves the 6.6 s history; the repeat costs one frame without the turn,
  as modeld clears turn pulses on a frame without one, so it is not repeated
  sooner) and Lane mode follows the model path,
  until the wheel is back under 15° or 15 s have passed; then modeld drops the
  turn from the model's desire history. On the drives of 2026-10-14 and 15,
  4 of 27 lane changes were really intersection turns; replaying 12 drives, a
  turn desire came on 44 times, all in turns past 53°.

Holding the wheel does not reduce the requested torque (as in openpilot). Only
torque against the driver is reduced, gradually, by the driver clamp and the
rate limit above. While the driver turns the wheel past
`steering_pressed_threshold`, the torque controller's integrator stops and
`lane_keeping_law` hands over.

### Path limits

The lateral path limits are not runtime keys but fixed constants in
`src/controls/drive_helpers.h`: the largest lateral jerk `5.0 m/s³`, the
largest lateral acceleration `3.0 m/s²` (shifted by the learned road roll),
and the absolute cap on the final desired curvature, openpilot's `0.2 1/m`
(`kMaxCurvature`). None of them is exposed as a setting.

### Steering angle and LKAS fault protection

| Key | Value | Unit | Range | Description |
|---|---:|---|---|---|
| `avoid_lkas_fault_enabled` | true | bool | | Avoids the MDPS fault at large steering angles, as below. Off, upstream Hyundai's `common_fault_avoidance` is used (after 89 frames above 85° it cuts 2 frames with ToiFlt on), which faults on the K7. Do not turn it off. |

The K7's MDPS faults (ToiFlt, FailState) when the steer request stays on above
85° for about 1 s, whatever the torque. So above 85° the request goes on for 88
frames with the full torque and then off for 120 ms without ToiFlt, the torque
dropping straight to 0; then it comes back on, above 85° too, and is counted
again. Steering goes on meanwhile, and the HUD shows nothing. A request newly
turned on above 85° also waits until it has been off for 120 ms.

If the driver turned the wheel away from the plan above 85°, the request stays
off (`STEERING PAUSED`) until the wheel is under 15° with the hands off it, or
the plan has matched the wheel's curvature for 1 s below 120°, as on a ramp the
driver holds. So it does not push a driver who is straightening the wheel out of
a turn. A driver who turns the wheel further the way the plan wants helps, and
does not pause it. The measurements are in
[Large steering angles](../docs/lateral-control.md#large-steering-angles).

A request that would begin above 85° starts at once if it has been off for
120 ms, and otherwise waits out the rest:

```mermaid
stateDiagram-v2
    state "request on" as on
    state "above 85°<br>request on, full torque" as above
    state "request off 120 ms<br>no ToiFlt" as off
    state "request off<br>driver took over" as held
    [*] --> on
    on --> above: angle over 85°
    above --> on: back under 85°
    above --> off: 88 frames
    off --> above: 120 ms,<br>still over 85°
    off --> on: under 85°
    above --> held: 88 frames, driver turned<br>the wheel off the plan
    off --> held: driver turned the wheel<br>off the plan during the cut
    held --> on: under 15° and hands off, or<br>plan matches the wheel 1 s under 120°
```

The angle and the frame counts are code constants
(`src/controls/angle_fault_guard.h`), 10 frames below the shortest fault
measured. If a fault ever comes earlier, lower `kFaultAngleFrames`.

### State and CAN

These are code constants, as upstream (openpilot, opendbc, the community forks)
has them, and are not read from the file (`kModelTimeoutS` and
`kInactiveReleaseS` in `src/controls/control_params.h`, `kVehicleStateTimeoutS`
in `src/car/vehicle_can.h`; the MDPS speed is `kMdpsSpeedSpoofKph` in
`src/car/hyundai_can.cc`):

- the time after which the model path and the vehicle CAN state count as stale
  (250 ms, 500 ms);
- the time zero-torque frames keep being sent after a disengagement before the
  stock LKAS takes over (3 s, the same as openpilot_c2's default handover
  time);
- the speed written on the MDPS bus so the MDPS takes LKAS even at low speed
  (60 km/h).

## calibration.json

This file is not a normal tuning file but the saved state of the online camera
calibration. It is updated from the model pose and the actual vehicle speed. If
the board or the camera mounting angle changes, or the camera intrinsics are
measured again, do not keep using the old values; calibrate again.

The values here are the initial seed for a new install.
`scripts/upload_to_board.sh` does not overwrite a runtime file already on the
board, and puts this file in `params.defaults/`.

| Key | Value | Unit | Description |
|---|---:|---|---|
| `version` | 1 | schema version | Version of the storage format. Users do not change it. |
| `rpy_rad` | `[0, 0, 0]` | rad `[roll, pitch, yaw]` | Camera attitude correction. The valid range is upstream's: pitch -0.0907 to 0.17 and yaw ±0.0691 rad. A saved value outside the range is still loaded, and marked invalid. |
| `spread_rad` | `[0, 0, 0]` | rad `[roll, pitch, yaw]` | Spread of the calibration values between the valid blocks. The smaller, the steadier the observation. |
| `valid_blocks` | 0 | block | Number of saved valid calibration blocks. With 5 or more the state can become calibrated. |
| `height_m` | (absent → 1.22) | m | Height of the camera above the road, block-averaged from the model's road_transform z (upstream `extrinsicsCalibration.height`, added 2026-10-05). An old file without it starts at 1.22. After calibration, samples whose height standard deviation is over e^-3.5 (0.030 m) are dropped. Collecting again after a mount change takes it back to 1.22. Not yet used for `display.camera_height_m` (the size of the camera offset). |

The seed is all zero, the same as having no file: the input warp starts from
the camera's own axis and the online calibration learns the mount on the first
drive.

`OnlineCalibrator::restore()` uses the saved `valid_blocks` as it is (as
openpilot's calibrationd does). Below 5 (`kInputsNeeded`), `rpy_rad` is only
the starting point of the model input warp, and the state is `uncalibrated`, so
engagement is blocked. It becomes `calibrated` once 5 new blocks are collected.
With 0 saved blocks (a new calibration) the first block only moves the model
input warp to its value and is not counted, as in openpilot's calibrationd since
2026-10-28 (#39170): it is measured through the uncalibrated warp and can be
degrees off, and once the blocks were full the spread check took it for a
mount change. A block is 100 accepted samples (`kBlockSize`), and samples are
accepted only when driving straight at about 24 km/h or more, so a new
calibration (1 + 5 blocks) takes a little over 30 s of such driving.

The calibration status moves like this:

```mermaid
stateDiagram-v2
    [*] --> uncalibrated
    uncalibrated --> calibrated: 5 blocks,<br>within the range
    uncalibrated --> invalid: 5 blocks,<br>outside the range
    note right of uncalibrated: a new calibration's<br>first block only moves the warp
    calibrated --> recalibrating: spread over<br>yaw 2° or pitch 4°
    recalibrating --> calibrated: 5 new blocks
```

Deleting the file outright starts from `rpy=[0,0,0]` with no seed. This car's
pitch is -1.35°, so the model input warp is off by that much until the
calibration converges. To make it learn again, keeping `rpy_rad` and setting
`valid_blocks` to 0 is better than deleting the file.

After moving the camera mount, press **Reset calibration** on the web console's
Vehicle tab. It is accepted only while disengaged (like openpilot's Reset
Calibration). It creates `/dev/shm/edgepilot_calibration_reset`, and within
a second modeld deletes this file and `flow_calibration.json` and restarts the
calibrator from `rpy=[0,0,0]` with 0 blocks, and the flow calibrator with no
blocks. The old mount's values are wrong, so they are not kept as a seed. The
paramsd and torqued learned values are learned from the CAN yaw rate, so they
stay. If modeld is not running, the request file stays and is handled at the
next start.

When the spread between blocks goes over 2° in yaw or 4° in pitch, the
calibrator decides, as openpilot's calibrationd does, that the mount has
changed, and calibrates again by itself. It starts again from the last block's
value with 0 blocks, the state is `recalibrating` (HUD `RECAL`), the output
moves to the new value over 0.5 s (10 samples), and it is calibrated again once
5 new blocks are full (the warp is already at the new value, so the first block
counts). Nothing is saved in between. A smaller mount change mixes with the old
blocks and moves slowly, so reset it with this button.

To measure the intrinsics again and relearn while keeping the old values as the
seed: while stopped, stop the pipeline, back up the board's
`params/calibration.json`, rewrite it with `valid_blocks` set to 0, and start
the pipeline. On the road, drive fast enough on a nearly straight road, with
the camera fixed so that it cannot move.

## flow_calibration.json

A runtime file that is not in the repository. modeld saves the flow
calibrator's block medians (each the median of 20 windows, up to 30, oldest
first), so a restart starts straight from that estimate. The first estimate and
a mount change are written at once, otherwise once a minute and on exit. The
web console's calibration reset deletes it together with `calibration.json`.

| Key | Unit | Description |
|---|---|---|
| `version` | schema version | 1 |
| `yaw_rad`, `pitch_rad` | rad | The block medians. They must have the same length; if any value is not finite or exceeds 10°, the whole file is discarded |
| `windows` | count | Number of measurement windows accepted so far |
| `mount_changes` | count | Number of times old blocks were dropped for a mount change (the last 3 blocks over 0.5° on the same side, 0.25° right after boot) |

## Recommended tuning order

1. Fix the camera mount and complete the online calibration.
2. Set the lane-centre position first, with the device setting
   `camera_offset_m`.
3. Drive until the three learners on the Vehicle tab have settled. They find
   the steer ratio, the torque response and the delay themselves, so the manual
   values need no tuning.
4. Then adjust `torque_ki`, and `steer_torque_max` if the car asks for more
   torque than it gets in bends.

In **another car**, first fit `src/car`: the port expects a hybrid with the K7's
CAN messages, the MDPS on bus 1 and the K7's wheelbase (`car_specs.h`). Delete
`params/live_delay.json`, or lagd goes on from the K7's delay. Then turn
`lane_keeping_law` off, set `angle_offset_deg` and `torque_lat_accel_offset` to
0, and start from the car's entry in opendbc and upstream's values:

| Key | Start | Then |
|---|---:|---|
| `steer_ratio`, `tire_stiffness_factor` | opendbc | paramsd learns them |
| `torque_lat_accel_factor` | opendbc × 384 ÷ `STEER_MAX`, at most 5 | torqued learns it, within ±30 % |
| `torque_friction` | opendbc × `STEER_MAX` ÷ 384 | torqued learns it, within ±50 % |
| `steer_actuator_delay` | 0.3 | lagd learns it, up to 0.65 s |
| `steer_torque_max` | `STEER_MAX` in opendbc (384, 270, 255 or 170) | lower it if more request brings no more force |
| `steering_pressed_threshold` | 150 | raise it if it reads the road as the driver's hand |
| `torque_ki` | 0.15 | raise it if the car stays off the centre after curves |
| `torque_compare_delay` | 0 | slow weave on straights: half to two thirds of the delay lagd learned |
| `path_read_lead_s` | 0 | sway every 2 to 3 s at speed: raise it; the car then cuts further inside in curves |
| `steering_angle_deadzone_deg`, `torque_straight_kp_scale` | 0, 1 | wheel shakes at about 2 Hz on slow straights: raise the first, lower the second |
| `min_steer_speed_mps` | 0.5 | raise it if the MDPS does not follow at low speed. It is told 60 km/h while steering, so opendbc's `minSteerSpeed` need not apply |
| `max_acceleration_kph_per_s`, `max_deceleration_kph_per_s` | 1.5 | raise them if the vision cruise is slow to follow. The code assumes the K7's stock cruise (`kPullPerKph`, `kFullPullKphPerS`, 2 km/h per press) |

`torque_kp` and `lane_path_weight` come last: in [simulated
cars](../docs/lateral-control.md#another-car) with other steering motors, other
values gained at most 1 cm above 30 km/h. A car with 270 or 170 also needs
slower torque steps, in `kHyundaiSteer*` and in the panda firmware.

At each step, first check that you can disengage, that the torque against the
driver eases off when the driver steers against it, and that there are no CAN
errors and no MDPS faults.

## Related

- [Runtime options](../docs/runtime-options.md): the environment variables, how
  a changed file reaches the processes, and the web console
- [Runtime](../docs/runtime.md): the processes that read these files
- [Flow calibration](../docs/flow-calibration.md): the optical-flow calibrator
  behind `calibration_use_flow`
- [Lead flow](../docs/lead-flow.md): the lead track the vision cruise follows
- [K7 Panda port](../docs/k7-panda-port.md): the K7's CAN signals, the brake
  pedal and the transmit gates
- [Lateral control](../docs/lateral-control.md): how steering works and the
  measurements behind its constants
- [Recording](../docs/recording.md): the route that `recording.json` switches on
