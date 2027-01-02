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

The vision cruise takes the track's distance. Its relative speed is the model's,
moved 35% of the way to the track's but by 1 m/s at most
(`observe_cruise_lead`). Whether there is a lead at all is still the model's
call, through its 0.5 probability threshold. The departure alert keeps the
model's lead: it has to be quick, and at a standstill the model's lead is
already steady (about 3 cm per frame).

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
the closing speed. In 34 such approaches (drives of 2026-12-26 to 2027-01-01,
the wheel speed raised by 1.8% to match GPS):

| Distance to a standing lead | 5-10 m | 10-20 m | 20-30 m | 30-40 m | 40-50 m | 50-80 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Model's distance, error (RMS), m | 0.5 | 1.0 | 1.5 | 1.7 | 1.9 | 2.7 |
| Track's distance | 0.5 | 0.9 | 1.3 | 1.4 | 1.5 | 2.7 |
| Track's speed, error (RMS), m/s | 0.3 | 0.5 | 0.7 | 1.1 | 1.4 | 1.7 |
| Flow's speed | 0.3 | 0.6 | 0.9 | 1.5 | 1.6 | 1.8 |
| Model's speed | 0.1 | 0.3 | 0.4 | 0.6 | 0.8 | 0.7 |
| What the cruise gets | 0.1 | 0.3 | 0.5 | 0.7 | 0.9 | 0.8 |

Up to 40 m both distances read 2 to 5% short on average, on the safe side.

**Behind a moving lead** the reference is where the lead goes next: the slope of
its place on the road over the next 1 to 5 s, while it stays the same car (130
minutes in 14 drives). Part of the error is the lead changing its speed in those
seconds, which nothing can know:

| Lead's speed, error (RMS), m/s | 5-15 m | 15-25 m | 25-40 m | 40-60 m | 60-80 m | 80-110 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Track | 1.4 | 1.5 | 1.7 | 2.0 | 3.0 | 4.5 |
| Model | 1.3 | 1.4 | 1.5 | 1.6 | 2.0 | 2.7 |
| Average of both | 1.3 | 1.4 | 1.5 | 1.7 | 2.1 | 3.0 |
| What the cruise gets | 1.3 | 1.4 | 1.5 | 1.6 | 1.9 | 2.6 |

- **The model's own ego speed.** The model is not told how fast the car goes. It
  guesses that from the pictures and is off by up to 2 m/s, and its lead speed
  is off by the same. So its lead speed is set against its own guess, read from
  the first 0.35 s of the plan: relative speed = wheel speed · (lead speed /
  guess - 1). openpilot does nearly the same for a lead without radar.
- **Why mostly the model.** The track reads every change of the model's distance
  as movement: a far distance that wanders by 10 m within seconds, and the step
  when the nearest car is another one. When a car moved in at 85 km/h on
  2027-01-01, the track gave 19 km/h for a moment and the average of both 55.
  The cruise now gets 80. Within 0.7 s the track's speed shakes by 1.2 m/s up to
  60 m and by 2.9 beyond, what the cruise gets by 0.5 and 0.8.
- **Why the track at all.** Of a closing speed over 2 m/s in the next seconds
  the model tells 40 to 66%, the track 53 to 74%, the mix 44 to 69%.
- **What was believed before.** Until 2027-01-02 the reference was the slope
  over 6 s around the moment, and the average of both came out best. That slope
  jumps with the distance when the lead changes, just like the track.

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
its set speed is from the current speed, harder down than up, and it slows by
regenerative braking. Half of the pull comes at once. The rest takes seconds to
build up, and as long to let go:

| Set speed away from the current speed | 2 km/h | 5 | 10 | 15 | 20 | 30 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Slowing in the end, km/h per second | 0.5 | 1.7 | 3.3 | 4.4 | 5.0 | 5.6 |
| Speeding up in the end, km/h per second | 0.5 | 1.2 | 2.2 | 2.9 | 3.4 | 3.8 |

| After | 1 s | 2 s | 3 s | 5 s | 10 s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Share of that reached | 52% | 62% | 69% | 79% | 92% |

- **The formula.** It asks itself for 4.0 · tanh(0.25 · d / 4.0) km/h per second
  for a set speed d above the current speed, and for 5.8 · tanh(0.4 · (d - 0.7)
  / 5.8) for one d below. 45% of that comes within 0.3 s. The rest is built up
  by 0.18 per second of what is still missing. A car up to 0.7 km/h too fast is
  left alone. A slope is made up for, and a fifth more.
- **What a press does.** It moves the set speed by 2 km/h, but not always from
  where it was. `RES+` while the car is more than 2 km/h faster than its set
  speed counts from the speed of that moment, and so does `SET-` while the car
  is slower. One `RES+` in the middle of a slow-down therefore ends it, however
  low the set speed was:

```mermaid
flowchart LR
    press["RES+"] --> faster{"car more than<br>2 km/h faster<br>than the set speed?"}
    faster -- "no" --> set["set speed<br>+ 2"]
    faster -- "yes" --> speed["current speed<br>+ 2"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class faster,set,speed compute
    class press proc
```

  The car does not report its set speed, but its motion after a press shows
  this. A model with this rule explains each of six drives better than one that
  always counts from the set speed. The driver never pressed in such a moment,
  so it is known only for our presses.
- **Lost presses.** A quarter of ours is not counted, [in spells of a few
  seconds](k7-panda-port.md#cruise-buttons).
- **Fit.** The numbers were fitted to 66 minutes of eleven drives (2026-12-26 to
  2027-01-02), together with what became of every press. Six sets of numbers fit
  about equally well, and the simulation uses them all.
- **Gear changes.** While the car slows hard, the motor lets go for 1 to 1.5 s
  at a gear change: its torque falls to a quarter, the deceleration from 0.8 to
  0.4 m/s².
- **It can overdo it.** In one stretch a speed-up from 35 to 80 km/h ran past
  the set speed. The moment the car was 5 km/h over, the motor began to brake,
  and it let go so slowly that the car sank to 12 km/h under the set speed and
  came back by itself 15 s later. Nobody touched a button or a pedal.
- **A held speed is the set speed.** In 27 minutes of stock cruise with only the
  driver's buttons, the speed held still for 2 s in 72% of the time, and 98% of
  that was within 1.8 km/h of the set speed.
- **What was believed before.** Until 2026-12-31 edgepilot took the stock cruise
  for a car that only coasts, at 0.5 km/h per second however low the set speed.
  The drives of 2027-01-01 counted every press from the set speed: `RES+` in a
  slow-down was believed to end only 2 km/h of it, while the set speed jumped up
  by as much as 20, and the car ended up to 7 km/h above the driver's speed. The
  drives of 2027-01-02 took the whole pull to come 1.7 s late, and did not know
  that half of it builds up and lets go slowly.

### How it follows

The stock cruise answers late. A controller that looks at the gap of the moment
swings behind the lead, as the vision cruise did until 2026-12-31 ([Road
test](#road-test)). So it asks where both cars will be in 1.8 s, if no button is
pressed until then:

```mermaid
flowchart LR
    lead["lead speed<br>and acceleration"] --> ahead["both cars<br>in 1.8 s"]
    own["own speed and<br>present pull"] --> ahead
    ahead --> want["wanted strength<br>km/h per second"]
    motion["how the car<br>moves"] --> belief["possible<br>set speeds"]
    want --> choose["how far is the<br>set speed from<br>where it must be"]
    belief --> choose
    choose --> press["SET- / RES+"]
    press --> belief
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class ahead,want,belief,choose compute
    class lead,own,motion,press proc
```

- **Strength.** 0.2 · (lead speed - own speed) + 0.01 · (gap - wanted gap) in
  m/s², with speeds in m/s and gaps in m. The first term counts 2.5 times while
  the car comes closer or is nearer than wanted, the second 5 times while it is
  nearer. So a faster car that moves in close ahead hardly slows ours: it opens
  the gap by itself. Of a gap that is too large 30 m count, so the car does not
  race after a far lead.
- **No more than it takes.** While the gap is larger than wanted, the car slows
  by at most what brings it steadily to that gap at the lead's speed. The speed
  of a far lead is now and then wrong by 20 km/h for seconds, and an answer in
  proportion to it slowed the car for nothing.
- **Limits.** `max_deceleration_kph_per_s` and `max_acceleration_kph_per_s`
  limit it. If keeping 1 s to the lead takes more than 0.55 m/s², counting how
  hard the lead itself brakes, it slows as hard as the stock cruise can.
- **The driver's speed.** The set speed goes no higher, and the last step waits
  until the car is within 4 km/h. What has built up still carries the car about
  1 km/h over it, and the stock cruise brings it back by itself. `SET-` before
  that would end the speed-up, since it counts from the speed of that moment.
- **Lead speed.** A filter of 0.2 s while it falls and 0.8 s while it rises
  takes some of its noise away. The camera measures it against our own speed
  0.4 s ago. Added to the speed of now, a lead seemed to slow whenever our car
  did, so what our speed changed in that time is taken out.
- **Lead acceleration.** It is the model's own `lead.acceleration`. In 130
  minutes behind leads it told the lead's speed 2.5 s ahead better than the
  slope of the tracked speed did, whose noise swings back. It shows a third of
  the real one.
- **Possible set speeds.** The car says neither its set speed nor whether it
  counted a press. So the controller keeps up to 20 possible set speeds, each
  with a weight (`SetSpeedBelief` in `stock_cruise.h`). A press splits each of
  them into two: counted and not counted. Presses get lost in spells, so each
  also carries how likely it is in one: there nearly every press is missed,
  otherwise one in ten. Every tick each one predicts how the car should speed up
  or slow down by now, and the ones that do not fit lose weight. The set speed
  that the motion suggests always keeps a little weight, so that one nobody
  expected is found as well. A lost press shows within seconds this way. In the
  middle of a hard slow-down it takes longer, because there the stock cruise
  pulls almost as hard for a set speed 20 km/h below as for one 35 km/h below.
- **Which button.** For each possible set speed it takes how far that is from
  where it must be for the wanted strength to be there in 1.8 s. Because half of
  the pull comes late, that is further away at first than in the end: 19 km/h
  above the current speed for 2 km/h per second, then 9. If the average is off
  by more than 1 km/h, it presses, every 0.2 s either way. Behind a lead, whose
  speed is noisy, it takes 3.5 km/h to speed up and 2 km/h to slow down, which
  must not come late. To turn back within 3 s takes 2 km/h more.
- **While it has to slow**, by more than 0.5 km/h per second, it never presses
  `RES+`, since one that counts would end the slowing.
- **When the lead is lost** it presses nothing for 1 s, and for 2 s if the lead
  was slower than our car: detections drop out for about a second now and then.
  With a slow lead that drops out for 1.2 s every few seconds, the car comes
  nearer than 4 m in 2 of 100 approaches this way, and in 78 if it waits only
  1 s. Nor does it press while a slower car is in view that it does not take for
  the lead yet ([Coming back](#coming-back-to-the-drivers-speed)).
- **When presses do nothing.** A car that misses every press and a car without
  the strength look the same. So it also counts where the set speed would be if
  every press had counted. Once that is more than 24 km/h beyond where it must
  be, it waits 3 s before the next press, then 6, 12 and at most 20 s. It counts
  anew when the car follows: when it reaches 70% of the wanted strength, or
  moves by 1 km/h after such a press. While it slows for a lead or for the plan,
  `SET-` goes on.
- **On a slope** over 3.5% that bound is 4 km/h, because the set speed that was
  carried away is waiting at the top. Once the car has held the driver's speed
  on the flat, it presses nothing on a slope without a lead. On the way back to
  the driver's speed on a climb it presses at most 12 times beyond the bound.
- **The driver's own presses.** `RES+` raises the driver's speed by a step. If
  the car then goes more than 4 km/h faster than that, the set speed was higher
  than believed: this is our error, not the driver's wish, and it is taken back.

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
    own["own speed<br>in 1.8 s"] --> need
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
  car, from where it will be in 1.8 s, to that place at that speed. The
  strongest one counts. Following starts above 1.5 km/h per second and ends
  after 2 s under half of that. When it takes more than 0.55 m/s², the car slows
  as hard as the stock cruise can, as for a lead.
- **Behind a lead** the plan counts only if the road bends, or if the model
  wants to be more than 20 km/h slower than the lead in 10 s. A smaller wish is
  the model's own answer to the lead. Followed as well, it slowed the car where
  the lead did not: in the simulation the car then stayed 3.2 km/h under the
  lead's speed on average instead of 2.4.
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
  every second in which the model does not want to slow down. While it does, the
  car keeps the speed it had when that began, and slows again without a cause
  only for 2.3 km/h per second instead of 1.5. Without that the speed went up
  and down where the model wants to go a little slower than the driver. `RES+`
  on the way back ends it: the driver wants to be there sooner.
- **The driver decides.** The plan is ignored while the accelerator is pressed,
  and for 10 s after `RES+` in the middle of a slow-down, unless `SET-` follows.
  A `RES+` before the car has lost 2 km/h is no refusal: the driver cannot have
  felt the slow-down yet. Once the accelerator is released, our own `RES+` waits
  2 s, until the plan counts again.
- **At a red light the car does not stop.** It slows to 30 km/h; the driver does
  the rest.

The model's action output, which upstream steers and brakes with, would say the
same later. It is the acceleration 0.3 s ahead and agrees with the plan
(correlation 0.9), but asks for a slow-down 0.7 to 0.9 s after the plan does
(median), and the stock cruise answers late.

The simulation of the [road test](#road-test) runs the real controller on the
plans recorded in real drives, scaled to the simulated car's speed, with its six
models of the stock cruise and 25% of the presses lost (medians):

| | Driver | Off | On |
| --- | ---: | ---: | ---: |
| Speed at the line, 13 stops without a lead, km/h | 0 | 59 | 37 |
| The same, 19 stops of earlier drives | 0 | 55 | 30 |
| Sideways acceleration in 12 sharp curves, m/s² | 3.5 | 4.7 | 3.5 |
| The same, 35 curves of earlier drives | 2.5 | 3.2 | 2.5 |
| The driver has to brake behind leads, times per hour | | 9 | 5 |
| Back within 30 s after a lead has left | 22% | 96% | 57% |

- **The drives.** The rules were made with the drives since 2026-12-26 (5.5 h,
  models 69 and 70). The earlier ones, 2026-12-02 to 12-25, ran older models for
  9 h.
- **Needless slowing.** Where the driver kept the speed for 20 s without a lead,
  the car lost 5 km/h or more in 7% of the cases. Until 2027-01-02 it was 4%:
  the slow-downs began at the same places, but a stray `RES+` ended many of them
  early. In the pictures of the six largest, four have a reason: two ramps, a
  bend, slower cars ahead.
- **Slower returns.** After a lead has left, the car also slows for what comes
  next, and it does not run ahead of the plan.
- **On the road.** It was on in the two drives of 2027-01-01 afternoon. At one
  red light it slowed from 53 to 29 km/h for the queue and kept that through the
  turn.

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

Every drive with the vision cruise on showed faults, and the next version is the
answer to them:

| Drive | Vision cruise | What went wrong | Since then |
| --- | --- | --- | --- |
| 2026-12-30 18:06, 12-31 03:15 | 7 min, 128 presses | In one stretch all 18 presses were lost, and the set speed never went more than 6 km/h under the car. | A press is [repeated until the car must have read it](k7-panda-port.md#cruise-buttons), and the set speed goes as far as the strength needs. |
| 2026-12-31 13:47, in the rain | 9 min, 470 presses | Behind a lead at 44 to 67 km/h the car swung between 43 and 70 every 18 s. A foot resting on the brake stopped the vision cruise but not the stock cruise. | It looks as far ahead as the stock cruise is late. Only a real brake press ends it ([Brake signals](k7-panda-port.md#brake-signals)). |
| 2027-01-01 01:10, at night | 18 min, 475 presses | The car slowed for the noise in the speed of a far lead. | The speed comes from the track and the model ([Which lead to trust](#which-lead-to-trust)). |
| 2027-01-01 15:33 and 17:41 | 8 min, 352 presses | The car ran 7 km/h past the driver's speed after a lead had left, slowed for cars 90 to 110 m ahead, and pressed 38 to 62 times a minute. | It knows [what a press really does](#how-the-stock-cruise-answers) and answers a far lead by [no more than it takes](#how-it-follows). |
| 2027-01-02 17:34 and 18:01 | 19 min, 900 presses | See below. | |

The last two drives went at 40 to 100 km/h through evening traffic that kept
changing its speed, with `follow_model_slowdown` on and a gap of 3 m and 1.8 s:

- **It was slow to speed up.** While a lead went from 54 to 63 km/h in 6 s, the
  car stayed at 50 to 52, and 8 s later the gap had grown from 33 to 83 m.
- **It swung.** It lost 2.5 km/h or more 1.7 times a minute. Three of ten of
  these slow-downs were not needed: the gap never came within 8 m of the wanted
  one.

Both have the same causes:

- **Half of the stock cruise's pull builds up over seconds.** The controller did
  not know it. It took back its presses while the pull was still growing, and
  then had too much of it.
- **`RES+` came late.** Behind a lead it waited until a press was clearly worth
  it, which was one every 1 to 1.5 s.
- **It answered the speed of the lead too much and the gap too little.** The
  speed is the noisy one of the two.
- **It followed the model's plan behind a lead**, and that is slower than the
  lead.
- **It waited 2 s after every lead that was lost**, also when that had only left
  the lane.

The simulation runs the real controller against six models of the stock cruise
that fit the recordings about equally well, count a press as the car does and
miss 25% of them, by chance or in spells with much the same result. The camera
sees the car's own movement 0.35 s late. Behind the same leads, 18 minutes:

| | Real car | Simulated, then | Simulated, now |
| --- | ---: | ---: | ---: |
| Lead 5 km/h or more faster and the gap wide enough: share of the time | 6.8% | 12.6% | 8.3% |
| How hard it speeds up then, km/h per second | 0.88 | 0.57 | 0.81 |
| Gained in the first 5 s of that, km/h | 4.3 | 1.9 | 4.1 |
| Gap beyond the wanted one (mean), m | 13 | 23 | 16 |
| Speed lost without need, km/h per minute | 4.0 | 4.5 | 2.8 |
| Speed swing (RMS), km/h; the leads 2.2 | 1.8 | 1.6 | 1.4 |
| Time slowing harder than 0.6 m/s² | 3.4% | 3.3% | 2.6% |
| Button presses per minute | 48 | 43 | 49 |

The real car speeds up better than the simulated one, so the columns are only
good for a comparison with each other. Most of the swing that is left is the
lead's own.

A lead that speeds up by 20 km/h or leaves the lane, after steady following:

| | Gained in the first 5 s, then | Now | Within 3 km/h of it after, then | Now |
| --- | ---: | ---: | ---: | ---: |
| From 50 to 70 km/h by 3 km/h per second | 2.3 km/h | 4.3 | 18 s | 14 s |
| From 60 to 80 by 5 | 1.8 | 5.3 | 17 s | 13 s |
| Leaves at 50, the next one 40 m on at 70 | 2.5 | 5.5 | 17 s | 13 s |
| Leaves at 60, the next one 60 m on at 80 | 2.0 | 5.6 | 17 s | 13 s |
| Leaves at 50, nobody ahead, driver's speed 80 | 1.7 | 4.0 | 22 s | 20 s |

With the leads recorded in 59 drives (14.1 h, average of the six models):

| | Driver | Then | Now |
| --- | ---: | ---: | ---: |
| The driver has to brake, times per hour | | 7.2 | 7.3 |
| Time closer than 1 s to the lead | 11% | 0.9% | 1.0% |
| Time under 4 s to contact while closing | 1.2% | 1.1% | 1.1% |
| Speed swing behind a lead (RMS), km/h | 2.1 | 1.5 | 1.4 |
| Speed swing behind a steady lead, km/h | 1.3 | 1.2 | 1.0 |
| Time slowing harder than 0.6 m/s² | 2.4% | 2.7% | 2.3% |
| Gap to the lead (median) | 1.8 s | 2.7 s | 2.8 s |
| Back within 30 s | 38% | 89% | 88% |
| Set speed estimate more than 4.5 km/h wrong | | 4% | 6% |
| Time more than 2 km/h over the driver's speed | | 1.4% | 2.5% |
| Slowing for a lead that did not need it, seconds per hour | 25 | 23 | 26 |
| Slowing with no lead there, seconds per hour | 149 | 17 | 18 |
| Button presses per hour | | 2460 | 2860 |

- **The driver has to brake** when the gap falls under 0.6 s or 4 m, or the time
  to contact under 2.5 s, and the cruise put the car there. This is judged by
  how the lead's place on the road moves, not by the speed the cruise is given.
  The driver then drives as recorded and switches the cruise on again once there
  is room. City traffic that stops is in the recordings. Eight of ten times
  another car had just moved in.
- **Swing** is the part of the speed with periods of 3 to 28 s. A steady lead
  swings less than 1.3 km/h itself.
- **Back** means within 3 km/h of the driver's speed, counting the returns that
  no new lead cut short.
- **Did not need it**: the car slows by more than 0.15 m/s², though the gap is
  more than 10 m above the wanted one and less than 0.05 m/s² would do for how
  the lead moves on in the next seconds.
- **A lead that brakes** from steady following by 20 to 50 km/h, at 2 to 5 km/h
  per second: the driver has to step in 6% of the time, not 8%.
- **A lead that appears** 12 to 90 m ahead and is up to 30 km/h slower: the
  driver has to brake for 23 of 100, as before. The stock cruise is too late and
  too weak for them.
- **If the world differs.** With no presses lost, 10% or 45%, some or all of
  them counted twice, slopes of 5%, hills, the camera 0.6 s late or not late at
  all, and with other gaps and limits, the driver has to brake 9% less to 17%
  more often, on average 3% more. Behind a steady lead the car swings less in
  all of them. If a press counted from the set speed after all, the driver would
  have to brake 9% less, but the car would swing more.
- **A weaker stock cruise** looks like one that misses presses. With a third of
  the real strength the set speed goes up to 30 km/h above the driver's speed
  while the car speeds up, whatever the limit, and the car passes the driver's
  speed by 2 km/h.
- **Random drives.** In 144 h with leads that come, go, brake and flicker,
  hills, and a stock cruise 0.7 to 1.2 times as strong, the car was more than
  3 km/h over the driver's speed 0.2% of the time. Once 30 s had passed without
  a lead or a climb, it was more than 6 km/h under it 0.2% of the time, for 34 s
  at most.
- **Not driven yet.**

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
  and 0.38 in the day. Beyond 60 m the vision cruise sees two thirds of a real
  closing speed.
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

Drive with the cruise and recording on, and check how soon the car follows a
lead that pulls away and how often it slows without need. Find out why it misses
a quarter of the presses: try pulses of 60 and 80 ms, and let the driver press
`RES+` while the car slows. Far, flickering leads need more data before the
track or the cruise is tuned for them. A time-to-collision warning could follow.

## Related

- [Flow calibration](flow-calibration.md): the flow worker, the pyramid and the
  IVE behaviour this shares
- [Departure alerts](departure-alerts.md): the alerts that keep the model's lead
- [Runtime options](runtime-options.md#bev-tab): the web console's BEV and its
  lead card
- [Recording](recording.md): `lead_flow` and `lead_track` in the event log
- [Runtime](runtime.md): `controlsd` and the vision cruise
