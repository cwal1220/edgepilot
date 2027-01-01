# Lead flow

[← Documentation](README.md)

The flow worker in `modeld` also measures how fast the lead car's image grows,
its expansion rate (`ModelState.lead_flow`). The lead track fuses that rate with
the model's lead distance into a distance and a relative speed
(`ModelState.lead_track`), and the vision cruise follows the track.

From the model's lead to the vision cruise:

```mermaid
flowchart TB
    model["model lead<br>distance, probability"] --> box["lead box<br>in the full frame"]
    box --> points["points tracked<br>over 10 frames (0.5 s)"]
    points --> fit["similarity fit<br>scale ratio s"]
    fit --> rate["expansion rate<br>ModelState.lead_flow"]
    rate --> track["lead track<br>Kalman filter"]
    model --> track
    track --> cruise["vision cruise<br>in controlsd"]
    track --> bev["web BEV<br>lead card"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class model,box,points,fit,rate,track,cruise compute
    class bev proc
```

The lead flow runs only where the [flow calibration](flow-calibration.md)
runs: on the GDC zero-copy path, unless `EDGEPILOT_FLOW_CALIB=0` or an IVE that
cannot be set up turns it off. Without it the lead track runs on the model
distance alone.

## Why

supercombo's lead velocity barely follows the closing speed beyond 25 m. The
reference here is a linear fit of the model's own lead distance over ±2 s:

- At 25-40 m the lead velocity correlates 0.43 with it in the day and 0.39 at
  night.
- Its slope is 0.3-0.5, so it reports about half the closing speed.
- The vision cruise therefore slows down late for a slower lead.

That was the driving model of October 2026, set against the wheel speed. The
models since 2026-12-26 do better ([Which lead to
trust](#which-lead-to-trust)).

The image expansion of the lead's rear is a direct measurement:

- a scale ratio s over a window of T seconds gives the expansion rate
  r = ln(s) / T;
- the relative speed (range rate) is -x·r, with x the model distance, negative
  while closing;
- the time to collision is 1/r.

## How

### Expansion rate

The flow worker follows points on the lead's rear one frame at a time, in the
same IVE LK call as the [flow calibration](flow-calibration.md) points. Each
frame with a lead:

```mermaid
flowchart TB
    box["project_lead_box<br>last model lead"] --> copy["copy the box<br>neighbourhood"]
    copy --> fwd["IVE LK forward<br>shared call"]
    fwd --> back["IVE LK backward<br>lead points"]
    back --> check["forward-backward<br>check"]
    check --> refine["refine points<br>10 frames old"]
    refine --> fit["fit_similarity_scale<br>RANSAC 0.7 px"]
    fit --> rate["expansion rate<br>ln(s) / window_s"]
    rate --> topup["top up<br>below 32 points"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    class box,copy,fwd,back,check,refine,fit,rate,topup compute
```

| Step | Where | Notes |
| --- | --- | --- |
| Box | `project_lead_box` | the previous model frame's lead (x, y) with the warp calibration, camera height and mount offset. The rear is 1.8 m wide and 0.3-1.4 m above the road; the box is shrunk 12% at each side and 8% at top and bottom. Leads at 8-80 m with probability ≥ 0.5 |
| Corners | `pick_lead_corners` | full-resolution Shi-Tomasi (3x3 Sobel, 3x3 window) in the box, ≥ 1% of the strongest, 3 px apart, up to 64. The calibrator's 640x360 response leaves only a few points in a 25 px box |
| Tracking | IVE pyramidal LK | one frame at a time, in the same call as the calibration points (300 + 64 ≤ 500); then the lead points once more, backward |
| Forward-backward | `LeadFlowTracker::advance` | a point dies when tracking it back lands 0.3 px or more from where it started, when the LK loses it, or when it leaves the box by more than 40% |
| Top-up | `LeadFlowTracker::top_up` | below 32 live points, new corners fill the free slots, 3 px away from live points. The window keeps going |
| Refinement | `LeadFlowTracker::refine` | every point keeps a 9x9 template per frame. A point alive for 10 frames is matched against its template from 10 frames ago: translation-only inverse-compositional LK, starting from the chained position, within 2 px |
| Fit | `fit_similarity_scale` | similarity transform from the positions 10 frames ago to the refined ones; RANSAC at 0.7 px, then a least-squares refit. At least 8 pairs and 6 inliers |

The CPU copies the box's neighbourhood once per frame and picks the corners,
cuts the templates and refines on that copy. It reads the ring slot through a
cached mapping and invalidates the copied rows first: an uncached mapping made
the copy three to five times slower (a 38 KB neighbourhood took 0.68 ms instead
of 0.21 ms, a 312 KB one 5.2 ms instead of 0.94 ms; board, 2026-10-21).

All points are dropped when a frame is skipped, and when in one frame the lead's
distance jumps by more than 4 m and more than 15% of the distance (the larger of
the two), or its lateral position by more than 1.5 m (a cut-in or a lane change
brings another car).

Each step was checked by emulating the board algorithm with OpenCV on the same
frames. Correlation at 25-40 m, night / day:

- **Chained tracking alone:** 0.29 / 0.49. This was the first board version. It
  reseeded only below 8 points, so most windows ran on about 10.
- **Forward-backward check:** removes points that slide on taillight blooms and
  edges. Night: about 0.3 → 0.8.
- **Top-up:** keeps the point count up.
- **Refinement:** removes the error that piles up over 10 chained steps (√10
  times one step). Day, 40-60 m: 0.27 → 0.56.
- **CPU-only alternatives** to the backward IVE call stayed near 0.7 at night: a
  correlation gate, or matching the refined window back.

### Lead track

On its own, the flow rate is right in size but noisy from frame to frame. The
model distance jumps 0.6-1.6 m from frame to frame. `model/lead_tracker` fuses
the two into the lead's distance and relative speed, `ModelState.lead_track`.
`modeld` runs it once per model frame:

```mermaid
flowchart TB
    last["last state<br>distance, relative speed"] --> predict["predict<br>constant velocity"]
    predict --> dist["update: model distance<br>3σ gate"]
    model(["model lead distance"]) --> dist
    dist --> flow["update: flow rate −v/d<br>EKF, 3σ gate"]
    rate(["lead_flow rate<br>new frame id only"]) --> flow
    flow --> out["ModelState.lead_track"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class last,predict,dist,flow compute
    class model,rate,out proc
```

- **State and measurements.** The state is [distance from the camera, relative
  speed], at constant velocity:
  - The process noise is 4 (m/s²)²·s of relative acceleration.
  - The model distance has a noise of 0.5 + 0.025·d m. Around the ±2 s trend it
    scatters 0.7-1.9 m, or 3-7%.
  - The flow rate enters as a measurement of -v/d (an extended Kalman filter
    update). Its noise is 0.03/s, taken three times larger because one frame's
    0.5 s window overlaps the next nine.
  - A flow value is used once, by its frame id: the flow worker can lag a model
    frame.
- **Gates.** Both measurements pass a 3σ gate, so single spikes are dropped. The
  filter starts again only when the lead drops out, when frames stop for over
  0.5 s, or when 5 model distances in a row fall outside the gate (another car).
  - An offline version that started again at every 4 m jump of the model
    distance spiked: most such jumps are the model's noise, not a new lead.
- **Start.** It starts from the model's distance and its relative speed (0 when
  `controlsd` has no fresh vehicle speed).

### Output

- `ModelState.lead_flow` (`LeadFlowState`, recording v12, 32 B):
  - `frame_id`, `valid`;
  - `points` (pairs in the fit) and `inliers`;
  - `expansion_rate` (1/s, positive while closing in), `window_s` (about
    0.5 s);
  - `lead_x`, the model distance the box came from.
- `ModelState.lead_track` (`LeadTrackState`, recording v13, 24 B):
  - `valid` and `flags`: the flow was used, the flow or the model distance was
    gated out, the track started.
  - `distance_m` (from the camera, like `lead.x`) and `relative_speed_mps`
    (negative while closing).
  - `distance_std_m` and `relative_speed_std_mps`: the filter's standard
    deviations.
- The `modeld` log gets a `leadflow:` line per 1200 lead frames (about a
  minute).
- In a recording both are part of `ModelState`
  (`iter_states(route, RECORD_MODEL_STATE)` of
  `tools/model/recording_reader.py`).
- The web BEV draws the lead where the track puts it, with the model's own
  distance as a grey bar across the lane, and a card of both over time
  ([BEV tab](runtime-options.md#bev-tab)).

### Which lead to trust

Three things measure the lead, and the `LEAD` card of the
[BEV tab](runtime-options.md#bev-tab) shows all of them:

- **The model** gives a distance and the lead's own speed.
- **The flow** gives only a relative speed, for leads up to 80 m.
- **The track** fuses the model's distance with the flow.

The vision cruise takes the track's distance and the average of two relative
speeds, the track's and the model's (`observe_cruise_lead`). Whether there is a
lead at all is still the model's call, through its 0.5 probability threshold.
The departure alert keeps the model's lead: it has to be quick, and at a
standstill the model's lead is already steady (about 3 cm per frame).

```mermaid
flowchart LR
    lead["ModelState.lead<br>probability ≥ 0.5"] --> observe["observe_cruise_lead"]
    plan["ModelState.plan<br>the model's own<br>ego speed"] --> observe
    track["ModelState.lead_track"] --> observe
    observe --> cruise["vision cruise<br>distance, relative speed"]
    lead --> alert["departure alert<br>model's own lead"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    class lead,plan,track,observe,cruise,alert compute
```

**Behind a standing lead the truth is known.** The way that is still to go, by
the wheels, plus the gap at the end is the distance, and the car's own speed is
the closing speed. In 30 such approaches (drives of 2026-12-26 to 2027-01-01,
the wheel speed raised by 1.8% to match GPS):

| Distance to a standing lead | 5-10 m | 10-20 m | 20-30 m | 30-40 m | 40-50 m | 50-80 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Model's distance, error (RMS), m | 0.5 | 1.1 | 1.8 | 2.1 | 2.2 | 2.6 |
| Track's distance | 0.5 | 1.0 | 1.4 | 1.9 | 1.6 | 2.4 |
| Track's speed, error (RMS), m/s | 0.5 | 0.7 | 0.7 | 1.1 | 1.4 | 2.1 |
| Flow's speed | 0.7 | 0.9 | 1.0 | 1.5 | 1.7 | 2.0 |
| Model's speed | 0.1 | 0.3 | 0.4 | 0.7 | 0.8 | 0.7 |
| Average of track and model | 0.3 | 0.4 | 0.5 | 0.8 | 0.9 | 1.3 |

Both distances read 3 to 4% short on average, on the safe side.

**Behind a moving lead** the reference is the slope of its place on the road
over 6 s (27 000 moments in 9 of these drives). It is made from the model's
distance, so it favours the track:

| Relative speed, error (RMS), m/s | 5-15 m | 15-25 m | 25-40 m | 40-60 m | 60-80 m | 80-110 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Track | 0.6 | 0.5 | 0.8 | 1.1 | 2.0 | 3.0 |
| Flow | 0.6 | 0.7 | 1.3 | 2.2 | 4.4 | |
| Model, against the wheel speed | 1.1 | 0.9 | 1.3 | 1.9 | 2.4 | 2.9 |
| Model, against its own ego speed | 0.6 | 0.5 | 0.9 | 1.4 | 2.2 | 2.8 |
| Average of track and model | 0.5 | 0.4 | 0.6 | 1.0 | 1.6 | 1.9 |

- **The model's own ego speed.** The model is not told how fast the car goes. It
  guesses that from the pictures and is off by up to 2 m/s, and its lead speed
  is off by the same. So its lead speed is set against its own guess, read from
  the first 0.35 s of the plan: relative speed = wheel speed · (lead speed /
  guess - 1). openpilot does nearly the same for a lead without radar. Until
  2027-01-01 edgepilot subtracted the wheel speed, which doubled the error close
  by.
- **Why both.** The track tells 85-96% of a real closing speed but is 0.6 s late
  and shakes: the model's distance wanders by 10 m within seconds when the lead
  is far, and the track takes that for movement. The model is 0.25 s late and
  steady but tells only 58-83%. The average tells 74-89%.
- **What it is worth.** In the [simulation](#road-test) the car presses 11% less
  than with the track's speed alone, slows harder than 0.6 m/s² 10% less often
  and swings 4% less. The driver has to brake as often.
- **An example.** On 2027-01-01 a truck drove about 90 km/h some 90 m ahead. The
  track's speed fell to 14 km/h, and the car slowed from 100 to 87 km/h for
  nothing. With the average it slows to 95.

## Evidence

### Expansion rate

A board replay tool (removed on 2026-10-22) fed the recorded leads through the
same `FlowTracker` on the board. Against the reference above, correlation /
slope / residual (m/s):

| Range | Model lead velocity | Board, first version | Board, now | OpenCV prototype |
| --- | --- | --- | --- | --- |
| Night 8-25 m | 0.34 / 0.26 / 1.2 | 0.26 / 0.66 / 2.8 | 0.80 / 0.80 / 0.7 | 0.67 / 0.59 / 0.9 |
| Night 25-40 m | 0.39 / 0.29 / 1.5 | 0.29 / 0.44 / 2.3 | 0.86 / 0.83 / 0.8 | 0.69 / 0.59 / 1.1 |
| Night 40-60 m | -0.25 / -0.15 / 1.9 | 0.21 / 0.28 / 2.2 | 0.42 / 0.43 / 1.6 | 0.38 / 0.32 / 1.5 |
| Day 8-25 m | 0.65 / 0.77 / 0.6 | 0.26 / 0.63 / 1.6 | 0.64 / 0.75 / 0.7 | 0.73 / 0.76 / 0.5 |
| Day 25-40 m | 0.43 / 0.48 / 1.0 | 0.49 / 0.88 / 1.4 | 0.69 / 1.05 / 1.0 | 0.81 / 1.06 / 0.7 |
| Day 40-60 m | 0.06 / 0.06 / 1.0 | 0.36 / 0.93 / 1.7 | 0.38 / 0.80 / 1.4 | 0.48 / 0.95 / 1.3 |

Night is 2026-10-10 19:32 (4 segments, 1633 frames every column covers). Day is
2026-10-04 12:32 (5 segments, 4425 frames); its first-version column is the
OpenCV emulation of that version.

The correlation at 25-40 m from the table, the model's lead velocity against
the board's rate now:

```mermaid
---
config:
  xyChart:
    height: 260
  themeVariables:
    xyChart:
      plotColorPalette: "#2f81f7"
---
xychart-beta
    x-axis ["model, night", "board, night", "model, day", "board, day"]
    y-axis "correlation at 25-40 m" 0 --> 1
    bar [0.39, 0.86, 0.43, 0.69]
```

- **The prototype** picks fresh corners at every window start and tracks them
  straight to the window end, with a forward-backward check. The board cannot
  do that: the IVE LK clips at ±8 px, and the old frames are gone.
- **Day:** the board is a little under the emulation (25-40 m: 0.69 against
  0.75), because the IVE LK keeps slightly different points.
- **Timing:** the value covers the last 0.5 s. Stamped when it is available, at
  the window end, it trails the reference by 0.15 s (night) and 0.30 s (day).
  The model's velocity trails by 0.10 and 0.15 s. The gain is accuracy, not
  latency.
- **Coverage:** a rate on 84-92% of lead frames at night and 92-99% in the day.
- **Cost:** the replay runs on the IVE pyramid with the runtime up. It took
  1.4-2.0 ms of CPU and 8.4-10.3 ms of wall time per lead frame, against 0.7 ms
  and 6.6 ms for the first version. The backward call adds 1-2 ms of IVE time.

### Lead track

Against the same reference, on the 11 segments above (night 034/039/040/041 and
138/139 of 2026-10-10 19:32, day 2026-10-04 12:32), 8-40 m pooled, settings as
in the runtime:

| | Speed error | Corr / slope | Speed jitter per frame | Distance jitter per frame | Lag |
| --- | --- | --- | --- | --- | --- |
| Model lead (raw) | 3.8 km/h | 0.47 / 0.41 | 2.2 km/h | 0.91 m | 0.25 s |
| Flow rate alone | 3.1 km/h | 0.71 / 0.76 | 2.6 km/h | (model's) | 0.40 s |
| Model distance filtered alone | 4.2 km/h | 0.71 / 1.06 | 1.4 km/h | 0.24 m | 0.55 s |
| Lead track (model distance and flow) | 2.3 km/h | 0.82 / 0.81 | 0.7 km/h | 0.26 m | 0.60 s |

The speed error of each, in km/h:

```mermaid
---
config:
  xyChart:
    height: 260
  themeVariables:
    xyChart:
      plotColorPalette: "#2f81f7"
---
xychart-beta
    x-axis ["model lead", "flow alone", "distance filtered", "lead track"]
    y-axis "speed error (km/h)" 0 --> 5
    bar [3.8, 3.1, 4.2, 2.3]
```

- At about the same lag, the flow halves the speed error of a filter on the
  model distance alone, and halves its jitter. So the gain is more than
  smoothing.
- The flow for 138/139 came from the OpenCV emulation of the board algorithm,
  which matched the board.

### Vision cruise replay

Before the switch, the real `controlsd` code was replayed on 9 segments where
the vision cruise had pressed buttons behind a lead (2026-10-10 18:34: 042, 066,
069, 075; 19:32: 034, 039-042, 082):

- `diagnostics/replay_controls` fed in the track, computed offline with the
  emulated flow (an option removed on 2026-10-22).
- Each replay starts before its cruise session, because `controlsd` estimates
  the cruise state from the driver's SET/RES presses.
- The replay is open loop: the recorded car does not answer the replayed
  buttons.

| | Model lead | Lead track |
| --- | --- | --- |
| Cruise target vs the target from the reference lead (3545 frames): RMS / median error | 6.9 / 4.3 km/h | 4.2 / 2.0 km/h |
| Target bias / jitter per frame | -2.2 / 3.2 km/h | +0.0 / 1.3 km/h |
| Button presses (SET- / RES+) | 85 (68 / 17) | 72 (55 / 17) |
| Presses against the reference (SET- while the lead pulls away, RES+ while it closes) | 35 | 23 |
| First SET- after a closing episode starts (3 of 14 answered) / first RES+ after an opening (2-3 of 10) | 0.8 s / 4.3 s | 0.4 s / 2.5 s |

- The target is the formula of `AdaptiveCruiseController::target_speed`, fed
  each lead with the same ego speed and parameters.
- The reference target jitters 0.83 km/h per frame.

### How the stock cruise answers

On 2026-12-31 the driver tapped `SET-` and `RES+` every 0.2 s with the vision
cruise off, to see how hard the stock cruise pulls. It pulls harder the further
its set speed is from the current speed, and it slows by regenerative braking:

| Set speed away from the current speed | 2 km/h | 5 | 10 | 15 | 20 | 30 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Change of speed, km/h per second | 0.5 | 1.3 | 2.4 | 3.2 | 3.7 | 4.1 |
| In m/s² | 0.15 | 0.36 | 0.66 | 0.88 | 1.01 | 1.14 |

- **The formula.** 4.3 · tanh(0.27 · distance / 4.3) km/h per second, both
  ways, through a lag of 1.7 s. A slope is made up for in about 0.4 s.
- **Fit.** It was fitted to that test, to steady cruising and to the drive of
  2026-12-31 13:47, where some of our presses are lost. Fed with nothing but
  the driver's presses, it follows the recorded speed within 1.0 km/h (median
  RMS over 12 to 60 s, 15 stretches, worst 4.7 km/h). Models with more parts did
  not fit better.
- **Gear changes.** While the car slows hard, the motor lets go for 1 to 1.5 s
  at a gear change: its torque falls to a quarter, the deceleration from 0.8 to
  0.4 m/s².
- **By speed.** Below 45 km/h it brakes a fifth to a third harder than the
  formula and pulls that much weaker. Models with this in them gave the same
  results in the simulation.
- **It can overdo it.** In one stretch (4.7 km/h off) a speed-up from 35 to
  80 km/h ran past the set speed. The moment the car was 5 km/h over, the motor
  began to brake, and it let go so slowly that the car sank to 12 km/h under the
  set speed and came back by itself 15 s later. Nobody touched a button or a
  pedal. This happened once.
- **A held speed is the set speed.** In 27 minutes of stock cruise with only the
  driver's buttons, the speed held still for 2 s in 72% of the time, and 98% of
  that was within 1.8 km/h of the set speed. The vision cruise reads the set
  speed this way.
- **The acceleration gives the set speed away, too.** In 27 minutes with a
  certain set speed, the car's acceleration (1 s average) stayed within
  0.26 m/s² of the model 98% of the time. With 4 to 10 presses taken away from
  these recordings, which are mostly steady, the estimate is within 3 km/h again
  after 2.5 s (median; 90% within 6 s). It changed without need 3 times, by one
  press each. In the middle of a hard slow-down it takes much longer: there the
  stock cruise pulls almost as hard for a set speed 20 km/h below as for one
  35 km/h below.
- **What was believed before.** Until then edgepilot took the stock cruise for a
  car that only coasts, at 0.5 km/h per second however low the set speed. Its
  `SET-` presses had seemed to do little because the car [did not count a third
  of them](k7-panda-port.md#cruise-buttons), and it kept the set speed within
  6 km/h of the current speed.

### How it follows

The stock cruise answers late. A controller that looks at the gap of the moment
swings behind the lead, as the vision cruise did until 2026-12-31
([Road test](#road-test)). Now it asks where both cars will be in 2 s, if the
stock cruise goes on pulling as it does:

```mermaid
flowchart LR
    lead["lead speed<br>and acceleration"] --> ahead["both cars<br>in 2 s"]
    own["own speed and<br>present pull"] --> ahead
    ahead --> want["wanted strength<br>km/h per second"]
    want --> set["set speed that<br>pulls this hard"]
    rest["what the model<br>cannot explain"] --> set
    set --> press["SET- / RES+"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class ahead,want,set,rest compute
    class lead,own,press proc
```

- **Strength.** 0.3 · (lead speed - own speed) + 0.072 · (gap - wanted gap) in
  km/h per second, with speeds in km/h and gaps in m. The first term counts 1.3
  times while the car comes closer, the second 5 times while it is nearer than
  wanted.
- **Limits.** `max_deceleration_kph_per_s` and `max_acceleration_kph_per_s`
  limit it. If keeping 1 s to the lead takes more than 0.7 m/s², it slows as
  hard as the stock cruise can.
- **Lead speed.** Up to 60 m the track's speed is 0.8 m/s off (standard
  deviation, against a smooth of the lead's place on the road without delay). A
  filter of 0.3 s while it falls and 0.8 s while it rises takes some of that
  away. Joining gap and speed in one filter was no better.
- **Lead acceleration.** It is the model's own `lead.acceleration`. In 100
  minutes behind leads it told the lead's speed 2.5 s ahead better than the
  slope of the tracked speed did, whose noise swings back.
- **What the model cannot explain.** If the car speeds up or slows differently
  from the model for some 3 s, the set speed counts as off by that much, 8 km/h
  at most. That makes up for one or two lost presses and for slopes.
- **Buttons.** It presses once the set speed is three presses off, or one press
  for 3 s, and at once when it has to slow by more than 1.5 km/h per second.
  While it has to slow that hard, it does not press `RES+` unless the car slows
  even harder: if the estimate of the set speed is too low, raising it would
  bring the lead closer.
- **When the estimate cannot go lower.** During a long slow-down lost presses
  add up, and the estimate ends up 20 km/h under the real set speed. Then it
  says that the car is already told to slow as hard as allowed, or to 30 km/h,
  while the car slows too little. It keeps the estimate and goes on pressing
  `SET-` every 0.5 s until the car answers. At the strength limit it does so
  only while the car is still more than 1 m/s faster than the lead: if the
  presses did count and the car is just weak, more of them would only make it
  sink far under the lead.

A search over set speeds with a cost for gap, speed and acceleration over the
next 4 to 14 s was tried instead. It swung more and pressed more.

### Slowing for the road

Without a lead the vision cruise keeps the driver's speed, into curves and up to
red lights. With `follow_model_slowdown` on, which it is not by default
([settings](../params/README.md#adaptive_cruisejson)), it also follows the speed
that the driving model plans, and slows for whichever asks for more:

```mermaid
flowchart LR
    plan["planned speeds<br>and places<br>in 5 to 10 s"] --> need["slowing it takes<br>to get there"]
    own["own speed<br>in 2 s"] --> need
    need --> reason["what goes beyond<br>our own slowing<br>carried on"]
    reason --> stronger["the stronger<br>slowing"]
    lead["strength for<br>the lead"] --> stronger
    stronger --> set["set speed"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    class plan,own,need,reason,lead,stronger,set compute
```

- **The plan.** The model plans where the car will be at 33 times over the next
  10 s. `controlsd` takes the speed and the place at five of them, 5.2 to 10 s
  ahead, and scales both to the wheel speed the way it does for the [lead's
  speed](#which-lead-to-trust).
- **Strength.** For each of the five it takes the steady slowing that brings the
  car, from where it will be in 2 s, to that place at that speed. The strongest
  one counts. Following starts above 1.5 km/h per second and ends after 2 s
  under half of that. When it takes more than 0.7 m/s², the car slows as hard as
  the stock cruise can, as for a lead.
- **Its own slowing is no reason.** While the car slows, the model plans to go
  on slowing, whatever the road looks like: within 5 s by 3.3 times what the car
  loses per second now, within 10 s by 4.6 times, and now and then by twice as
  much. Taken at its word, every slow-down would feed itself. So only what goes
  beyond that counts.
- **The cause.** Either the planned path bends, so that it would take 1.5 m/s²
  sideways at the speed before the slow-down, or the model wants to lose 15 km/h
  within 10 s beyond its own slowing. In a bend the car follows the plan,
  otherwise it goes as slow as the model meant to go while it showed the cause.
  Without a cause it slows by 2 km/h per second and to about 10 km/h below the
  speed at which it began, at most. A slow-down on the way back counts from the
  same speed, so that passing wishes do not add up.
  In 176 minutes without a curve the path showed such a bend 0.01% of the time,
  and in 55 minutes of calm driving the model wanted to lose 15 km/h 1% of it.
- **In a curve** the car keeps its speed until the road straightens or the model
  wants to go faster.
- **Coming back.** Until the car is back at the driver's speed, the set speed
  stays within 3 km/h of the fastest speed the model plans, and 1 km/h more for
  every second in which the model does not want to slow down. Without that the
  speed went up and down where the model wants to go a little slower than the
  driver. `RES+` on the way back ends it: the driver wants to be there sooner.
- **The driver decides.** The plan is ignored while the accelerator is pressed,
  and for 10 s after `RES+` in the middle of a slow-down, unless `SET-` follows.
  A `RES+` before the car has lost 2 km/h is no refusal: the driver cannot have
  felt the slow-down yet.
- **At a red light the car does not stop.** It slows to 30 km/h; the driver does
  the rest.

The model's action output, which upstream steers and brakes with, would say the
same later. It is the acceleration 0.3 s ahead and agrees with the plan
(correlation 0.9), but asks for a slow-down 0.7 to 0.9 s after the plan does
(median), and the stock cruise answers 1.7 s late.

The simulation of the [road test](#road-test) runs the real controller on the
plans recorded in real drives, scaled to the simulated car's speed, with its
seven models of the stock cruise and 25% of the presses lost (medians):

| | Driver | Off | On |
| --- | ---: | ---: | ---: |
| Speed at the line, 13 stops without a lead, km/h | 0 | 59 | 40 |
| The same, 19 stops of earlier drives | 0 | 55 | 31 |
| Sideways acceleration in 12 sharp curves, m/s² | 3.5 | 4.7 | 3.8 |
| The same, 35 curves of earlier drives | 2.5 | 3.2 | 2.7 |
| The driver has to brake behind leads, times per hour | | 12 | 8 |
| Back within 30 s after a lead has left | 22% | 76% | 38% |

- **The drives.** The rules were made with the drives since 2026-12-26 (5.5 h,
  the current models). The earlier ones, 2026-12-02 to 12-25, ran older models
  for 9 h.
- **Needless slowing.** Where the driver kept the speed for 20 s without a lead,
  the car lost 5 km/h or more in 4% of the cases. In the pictures nearly all of
  them have a reason: a fork, a junction, a light that turned green in time.
  Over 80 km/h it lost nothing in 21 minutes.
- **Slower returns.** After a lead has left, the car also slows for what comes
  next, and it does not run ahead of the plan.
- **On real drives.** In the 38 minutes with the cruise on in five drives it
  would have begun to slow at eleven places, most of them red lights. One was a
  light above an underpass that the car then went into.
- **Not driven yet.**

### Coming back to the driver's speed

After slowing for a lead that then left, the car often did not speed up again.
The recordings show why:

- **The stock cruise was off.** With the main switch off, `SET` starts only the
  steering. The vision cruise took the stock cruise for engaged and pressed
  buttons on a car that was coasting: 122 of the 438 after 2026-10-07, 47 of
  them `RES+` ([Stock cruise state](k7-panda-port.md#stock-cruise-state)).
- **Far detections restarted the return.** Above 40 km/h, 88% of the model's
  lead detections last less than 1 s. In the 20 s after one longer than 2 s
  ended, a median of 7 more appeared, and each started the 2 s wait again.
- **The return itself was slow.** One `RES+` every 1 to 2 s, and at most two
  ahead of the car.
- **The estimate of the set speed drifted**, because presses were lost. The car
  stopped short of the driver's speed or settled above it.
- **The driver's own `RES+` made it worse.** It set the maximum to the lowered
  speed, so the car stayed there. So did `RES` after braking behind a lead.

[The rules](../params/README.md#adaptive_cruisejson) answer each of these.

### Road test

The drives of 2026-12-30 18:06 and 2026-12-31 03:15 were the first with the
vision cruise on the track for more than a minute: 7 minutes, 128 presses. It
did not work well, and the recordings show two causes:

- **Lost presses.** In the first stretch all 18 presses were lost. The estimate
  went from 64 down to 40 km/h while the car held 64 and closed in on the lead
  until the driver braked. Later 6 `RES+` in a row were lost, and the car stayed
  at 50 km/h while the lead drove off.
- **A weak hand.** With one press a second and the set speed never more than
  6 km/h below the car, even the presses that arrived gave half of what the
  stock cruise can do.

So since 2026-12-31 a press is [repeated until the car must have read
it](k7-panda-port.md#cruise-buttons), and the set speed goes as far from the
current speed as the wanted strength needs.

The drive of 2026-12-31 13:47 tried that in the rain: 9 minutes of vision
cruise, 470 presses. The car slowed for leads from 72 to 43 and from 108 to
30 km/h, and held 99.5 to 100.6 km/h without one. Three things were wrong:

- **It swung.** Behind a lead that drove 44 to 67 km/h, the car went up and down
  between 43 and 70 km/h every 18 s. The correction was too strong for the lag
  of the stock cruise. The simulation of that time had taken the stock cruise
  for quicker than it is.
- **A foot resting on the brake pedal stopped it**, but not the stock cruise
  ([Brake signals](k7-panda-port.md#brake-signals)).
- **The estimate of the set speed jumped.** It was more than 4.5 km/h off 17% of
  the time. Some jumps came from gear changes, which it took for lost presses.
  On the same recording it is now that far off 12% of the time.

[How it follows](#how-it-follows) is the answer to the first and the third. The
simulation runs the real controller against seven models of the stock cruise
that fit the recordings about equally well, let go at gear changes and lose 25%
of the presses, as [the car does](k7-panda-port.md#cruise-buttons). The camera
sees the car's own movement 0.35 s late. Behind the leads of that drive, the
version of that day swings like the real car:

| Speed swing (standard deviation), km/h | Real car | Simulated, then | Simulated, now |
| --- | ---: | ---: | ---: |
| 14:54 to 16:00 in the recording | 6.5 | 5.3 | 3.4 |
| 1:02 to 2:02 | 3.7 | 3.5 | 2.7 |
| 12:48 to 13:31 | 3.9 | 3.6 | 1.8 |

With the leads recorded in 59 drives (14.1 h, average of the seven models):

| | Driver | 2026-12-30 | 2026-12-31 | Now |
| --- | ---: | ---: | ---: | ---: |
| The driver has to brake, times per hour | | 50 | 16 | 13 |
| Time closer than 1 s to the lead | 11% | 6.6% | 1.9% | 1.6% |
| Time under 4 s to contact while closing | 1.2% | 3.4% | 1.6% | 1.3% |
| Speed swing behind a lead (RMS), km/h | 2.1 | 1.0 | 2.2 | 1.7 |
| Speed swing behind a steady lead, km/h | 1.3 | 0.9 | 2.0 | 1.5 |
| Time slowing harder than 0.6 m/s² | 2.4% | 0% | 4.2% | 3.3% |
| Gap to the lead (median) | 1.8 s | 2.6 s | 2.6 s | 3.0 s |
| Back within 30 s | 38% | 17% | 55% | 61% |
| Set speed estimate more than 4.5 km/h wrong | | 27% | 15% | 12% |
| Time more than 5 km/h over the driver's speed | 0% | 0% | 0.3% | 0% |
| Slowing with no lead there, seconds per hour | 149 | 2 | 22 | 25 |
| Button presses per hour | | 1260 | 3150 | 3000 |

- **The driver has to brake** when the gap falls under 0.6 s or 4 m, or the time
  to contact under 2.5 s, and the cruise put the car there. This is judged by
  how the lead's place on the road moves, not by the speed the cruise is given.
  The driver then drives as recorded and switches the cruise on again once there
  is room. City traffic that stops is in the recordings.
- **Swing** is the part of the speed with periods of 3 to 28 s. A steady lead
  swings less than 1.3 km/h itself.
- **Back** means within 3 km/h of the driver's speed, counting the returns that
  no new lead cut short.
- **Lost presses** in the simulation: 40% for 2026-12-30, else 25%, each by
  chance.
- **The price** is a gap that is 0.4 s longer in the median, because the car
  does not hurry after a lead that speeds up.
- **A lead that brakes** from steady following by 20 to 50 km/h, at 2 to
  5 km/h per second: the driver has to step in 21% of the time, not 57%.
- **Random approaches.** From the same start behind 4000 made-up leads, the
  driver has to brake in 14% of them, not 26%.
- **If the world differs.** With no presses lost, 10% or 45%, with a quarter or
  all of them counted twice, on slopes of 5%, with the camera 0.6 s late, and
  with other gaps and limits, the driver has to brake less often than before and
  the speed swings less, in all 17 cases. Not everything improves in all of
  them: with 45% lost the estimate is more than 8.5 km/h off 8% of the time, not
  5%, and with every press counted twice the car is more than 2 km/h too fast
  14% of the time, not 10%.
- **A weak stock cruise.** If it slows by only 0.7 m/s², as with a full battery
  on a descent, the car sinks up to 22 km/h under the lead (90% of the
  approaches), not 17, and falls farther behind.
- **Not driven yet.**

The version of 2026-12-31 drove once more on 2027-01-01 01:10, at night, with
the cruise on for 18 minutes, 12 of them at 65 to 105 km/h. Nothing was fitted
to this drive, so it tests the simulation and what is new:

| The 12 minutes | Real car | Simulated, then | Simulated, now |
| --- | ---: | ---: | ---: |
| Speed swing behind leads (RMS, 4 minutes), km/h | 2.5 | 2.3 | 1.5 |
| Mean speed behind them, km/h | 80.7 | 82.8 | 83.4 |
| Time slowing harder than 0.6 m/s² | 2.1% | 2.0% | 0.6% |

- **The formula** for the stock cruise explains this drive better than the one
  of 2026-12-31 in each of the four stretches with our presses.
- **The estimate** of the set speed, fed with the presses of the drive, is
  1.6 km/h off (RMS), not 1.8.
- **The brake.** The driver pressed it twice, and both times the stock cruise
  let go 0.1 s after the car's own brake signal.
- **Two new faults** showed: slowing for the noise in the speed of a far lead
  ([Which lead to trust](#which-lead-to-trust)), and a quarter of the presses
  lost, not a tenth. In a long slow-down that made the car stop pressing too
  early ([How it follows](#how-it-follows)).

An earlier drive, 2026-10-12--22-37-07-989, had the cruise on for only 54 s. The
lead sat 80-100 m away and its probability flickered. `modeld` starts the track
again whenever the lead's probability dips below 0.5, so the track restarted on
every dropout, more often the farther the lead:

| Lead distance | 8-40 m | 40-60 m | 60-80 m | beyond 80 m |
| --- | ---: | ---: | ---: | ---: |
| Track restarts per minute | 22 | 50 | 116 | 287 |

Beyond 80 m there is no flow either, since the flow covers leads up to 80 m.
Two fixes were tried in replay of this drive and of the vision cruise cases
above: the track coasting through short dropouts, and a slower drop of the
cruise target. Neither gave a clear gain, so neither was adopted. For the first
1 to 2 s after the track starts on a lead beyond 60 m, its relative speed is
wrong by about 6 m/s (RMS), so such a lead counts only after 1.5 s.

## Limits

- **Lag.** The lead track's price is lag: 0.6 s against the reference, 0.35 s
  more than the raw model lead.
  - Measuring the flow as a change of log distance over its window (a cloned
    state) could take some of that back.
  - A constant-acceleration variant that placed the flow at its window's centre
    overshot.
- **Far leads.** At 40-60 m the board's rate still correlates only 0.42 at night
  and 0.38 in the day. Beyond 60 m the vision cruise sees three quarters of a
  real closing speed.
- **Near leads.** The lead track does not use the flow rate while its distance
  is under 5 m.
- **Dropouts.** A single frame with the lead probability under 0.5 ends the
  track, and the next lead starts it again. A far lead whose probability
  flickers restarts it many times a minute ([Road test](#road-test)).
- **Far cut-ins.** Beyond 60 m the vision cruise starts to slow for a new lead
  1.5 s after the model first sees it.
- **Strength.** The stock cruise slows by at most about 0.12 g and not below
  30 km/h, and near 29 km/h it lets go by itself. A lead that brakes hard or
  stops is the driver's, and so is a red light.
- **What the model does not see.** With `follow_model_slowdown` the car slows
  only for what the model sees in time. It takes some lights late, and some that
  are not meant for this lane.

## Next

Drive with the cruise and recording on, behind leads within 60 m, and check how
much the speed swings behind a steady lead and what a foot on the brake pedal
does. Find out why the car misses a quarter of the presses. Far, flickering
leads need more such data before the track or the cruise is tuned for them. A
time-to-collision warning could follow.

## Related

- [Flow calibration](flow-calibration.md): the flow worker, the pyramid and the
  IVE behaviour this shares
- [Departure alerts](departure-alerts.md): the alerts that keep the model's lead
- [Runtime options](runtime-options.md#bev-tab): the web console's BEV and its
  lead card
- [Recording](recording.md): `lead_flow` and `lead_track` in the event log
- [Runtime](runtime.md): `controlsd` and the vision cruise
