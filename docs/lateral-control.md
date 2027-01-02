# Lateral control

[← Documentation](README.md)

Where edgepilot's lateral planner and torque controller differ from
openpilot's, and the measurements each difference rests on. Read it before
changing one of the constants in `src/planning/` or `src/controls/`; what
each setting does is in [Parameters](../params/README.md).

## Why

The lateral stack is openpilot's, ported to C++: the lane planner and lateral
MPC of 0.9.4 for Lane mode, master's steering by the model's action for
Laneless mode, its earlier plan-yaw law for the model path, and the torque
controller. Some of upstream's constants were wrong for this car, its
MDPS and Korean lane markings. Each was changed only after a recording or a
replay showed the problem.

The comment at a constant says what the rule is and why in a sentence. The
drives, the counts and the values that were tried and rejected are here, so
the code stays readable and the reasons are not lost.

## How

Each rule, where it lives, and where its evidence is:

| Rule | Code | Evidence |
| --- | --- | --- |
| Lane probability falls with lane width from 4.5 to 5.5 m (upstream 4 to 5 m) | `lateral_planner.cc`, lane probabilities | [Lane width](#lane-width) |
| An edge lane that widens keeps to the line that continues, or with a fresh blinker toward the split follows it | `lane_split.*`, `LaneSplit::update` | [Lane splits](#lane-splits) |
| Laneless mode follows that lane path too, but only while a left pocket opens beside the leftmost lane and for 1.5 s after | `lane_split.*`, `laneless_share` | [Left pockets in Laneless mode](#left-pockets-in-laneless-mode) |
| The switch to the model path reads the smallest lane std of the last 0.5 s, on a 0.25 to 0.5 band | `lateral_planner.cc`, `switch_std_mod` | [Lane std](#lane-std) |
| Without lanes the target is the plan-yaw law, mixed in over 0.5 s and out over 0.25 s | `lateral_planner.cc`, `update_path_source` | [Model path](#model-path) |
| Rolling below 18 km/h, a plan shorter than 5 m no longer pauses steering: the path the car was on is remembered and followed, by the lane lines where they lead the same way | `path_memory.*`, `update_short_plan_lanes` | [Path memory](#path-memory) |
| The lane MPC starts from 25 % measured curvature | `kMeasuredCurvatureSeed` | [Lane MPC](#lane-mpc) |
| The lane MPC's rotation radius is the camera lever, capped at 1.5 m | `car_specs.h` | [Pose correction](closed-loop-replay.md#pose-correction) |
| The lane MPC's path weight is 3 (upstream 1), and its heading weight falls from 1 to 0.15 between 5 and 10 m/s | `lane_path_weight`, `solve_lane_mpc` | [Lane MPC](#lane-mpc) |
| With `lane_keeping_law`, a fitted law and the inverse of the steering plant steer above 30 km/h in steady lane following | `lane_keeping_law.*`, `share_with_lane_keeping`, `inverse_torque` | [Lane keeping law](#lane-keeping-law) |
| In Laneless mode the request is the model's own action, near what its path asks for; above 28 to 32 km/h the inverse of the steering plant gives the torque, and each plan is blended with the last | `steer_by_action`, `share_with_inverse_torque`, `blend_with_last_path` | [Laneless mode](#laneless-mode) |
| The path is read 0.2 s beyond the learned delay, the lane path only at speed (none at 50 km/h, all from 80; a mixed path by its share) | `path_read_lead_s`, `drive_helpers.h` | [Read lead](#read-lead) |
| The request moves from one plan to the next over 50 ms | `LateralController::update_target_blend` | [Request between plans](#request-between-plans) |
| Below 30 km/h the model path's request is low-passed on straights (0.25 s up to 20 km/h) | `LateralController::smooth_slow_model_path` | [Slow model-path command](#slow-model-path-command) |
| The integrator is cleared while steering is inactive | `TorqueController::update` | [Integrator](#integrator) |
| The PID compares the wheel with the request of 0.3 s ago, and after a pause ignores the error for as long | `torque_compare_delay` | [Torque controller](#torque-controller) |
| Lower gain and a friction dead zone on slow straights | `torque_straight_kp_scale`, `steering_angle_deadzone_deg` | [Low-speed wheel shake](#low-speed-wheel-shake) |
| The controller stops at the torque the MDPS follows (`steer_torque_max`) | `torque_output_limit` | [MDPS torque limit](#mdps-torque-limit) |
| Above 85° the steer request is cut for 120 ms after each 0.88 s, or rests in a turn the driver took over | `angle_fault_guard.*` | [Large steering angles](#large-steering-angles) |
| A blinker turn is a turn; one lane change per blinker | `desire_helper.cc` | [Lane changes and turns](#lane-changes-and-turns) |
| The turn signal stays on through a lane change | `desire_helper.cc`, `src/obd/` | [Turn signal](#turn-signal) |
| Lost inputs pause steering, warn after 0.5 s and disengage after 3 s | `engagement.h` | [Interrupted inputs](#interrupted-inputs) |

## Evidence

### Lane width

Upstream scales the lane probabilities down when the lane is wider than 4 m
and to zero at 5 m. Where a road splits, Korean guide lines run down the
middle of the lane, and the white lines are then 4.2 to 5.0 m apart. With
upstream's band a probability of 0.95 fell below 0.3 there and the planner
went to the model path: on the approach to Jamsil bridge on 2026-09-22 it
switched 14.7 times a minute, and the distance to the right line moved 3.7
times as much as elsewhere. The band is 0.5 m higher. On the drives the 99th
percentile of the lane width was 4.69 m, so a width above 5.5 m is still
refused.

### Lane splits

Where a lane widens because another lane is opening beside it, the middle of
the two lines is the middle of two lanes. Before the left turn at Samjeon
station (2026-12-07, and the same on 2026-11-29) the leftmost lane widened
from 2.6 to 3.5 m over about 3 s: the car followed the middle, about 0.5 m
toward the pocket, and moved 0.4–0.5 m right over 2 s only when the divider
appeared. On 2026-12-07 the driver pushed it right before that. The width
band above does not act at 3.5 m.

So in the edge lane, where the outer line on that side is missing (outer
line probability, filtered over 0.5 s, below 0.3; back above 0.6), the path
moves toward the line that continues: in the leftmost lane the right line
minus half the reference width, in the rightmost lane the left line plus half.
The weight is 0 until the width 1.5 s ahead (at least 10 m) is 0.2 m over
the reference, 1 at 0.5 m, and moves at 2 per second. The reference is the
near width, following a narrowing over 0.5 s and a widening over 3 s; it
stops while the lane widens and starts again from the new lane after a lane
change. After 150 m of widening the reference follows again, so a lane that
simply stays wide goes back to its middle in a few seconds. While it anchors
the learned lane width (the distance kept from one line when the other is
faint) is not updated either. The setting is `lane_split_anchor`.

Closed-loop replay (`replay_closed_loop`, driver threshold 250 so that the
driver's own push does not end the simulation) of the pocket on the drives
that took that turn in Lane mode or replayed in Lane mode:

| Drive | Offset from the through lane's centre when the divider appears, m | Drift away from the right line, m |
| --- | ---: | ---: |
| 2026-12-07 (66) | 0.53 → 0.15 | 0.45 → 0.10 |
| 2026-11-29 (61) | 0.49 → 0.14 | 0.60 → 0.26 |
| 2026-11-26 (45) | 0.42 → 0.26 | 0.44 → 0.32 |
| 2026-11-16 (39, Laneless drive) | 0.43 → 0.31 | 0.58 → 0.48 |

On 45 and 39 the model shows the widening late and the near width grows
with the far one, so less is left to take. Three things did worse:

- The learned lane width as the reference (time constant 10 s) fired 1 s
  later on 2026-12-07: after the lane change it still held the previous
  lane's 3.2 m, against 2.6 m for the leftmost lane.
- A reference that followed widening as fast as narrowing (1 s) rose with
  the gradual tapers of 45 and 39 and took a quarter of the gain there.
- Lower start thresholds (0.15 and 0.1 m) took 2–4 cm more on 45 and 39 and
  were active twice and three times as long.
- A higher one (0.3 m, 2026-12-28) halves the anchored time and brings the car 1
  mm closer to the middle on straights, but at 31 left pockets of 39 other
  drives it went 1.7 cm further toward the pocket (33.3 → 35.0 cm, 39.8 without
  anchoring).

On 16 drives (9.8 h, town, ring road and motorway, 2026-11-07 to 12-07) it
was active 5.5 % of the time, 88 times an hour, mostly without a visible
move. 7.5 times an hour it moved the simulated car more than 0.15 m from
the old path for over a second; the 12 largest (0.3–0.7 m) were all real
splits on video: three passes of the same exit gore, a motorway exit, an
on-ramp merge, a ramp fork, a lane widening where a work-zone barrier ended,
and town right-side widenings. In each the car kept to the lane that went
on. The time within 0.2 m of a line stayed at 3.42 %, and the RMS rate of
the desired curvature rose 2 %.

With a blinker toward the split the anchoring works against the driver: at
exits and right-turn lanes it held the line of the lane they were leaving.
So a blinker that has not been used for a lane change or a turn
(`DesireHelper::fresh_blinker`) and points to the edge turns the anchor
round: the path follows the outer line, plus or minus half the reference
width, into the new lane. A blinker left on after a lane change does not
count. On 2026-12-07 it stayed on after the move into the leftmost lane and
the driver pushed toward the through lane; on 2026-11-29 (motorway, 2421 s)
the same pattern took an exit, and the signals cannot tell the two apart.
When the side changes while the path is anchored (the blinker comes on or
goes off mid-split), the weight goes down to 0 and comes up again on the new
side, at the same 2 per second, so the path crosses over in about a second.
Switching the side at once, as first written, moved the path by the whole
width excess in one frame: in hands-off replay of 11 drives 5 times by
more than 0.2 m, up to 0.65 m (2026-11-29, motorway, 495 s).

Hands-off replay (driver threshold 10000) of the 20 splits on 13 drives with
the blinker toward the edge, distance from where the car really went (m,
largest / 2 s after the split):

| Splits | Before anchoring | Anchoring | With the blinker |
| --- | --- | --- | --- |
| All 20 | 0.88 / 0.54 | 0.93 / 0.58 | 0.86 / 0.51 |
| The 8 where it acted | 0.68 / 0.52 | 0.75 / 0.57 | 0.62 / 0.45 |

The 8 were exit ramps, right-turn lanes, a right branch and lane changes;
in none did the driver push the other way. On the 16 drives the whole-drive
figures did not change, and it moved the car more than 0.15 m for over a
second 0.4 times an hour, each time toward the blinker on video. The
Samjeon pocket is unchanged (the blinker there had been used).

Keeping the lane path's share at the anchor weight while anchoring was also
tried: when the bending line blurs, the blend falls to the probability of
the continuing line alone (0.7–0.9 on 45 and 39) and the model path pulls
toward the middle. It took 2–4 cm more on 45 and 39, made the desired
curvature busier there and held the wrong line at one exit, so it was left
out.

### Left pockets in Laneless mode

The model's path drifts toward a left-turn pocket while it opens, and Laneless
mode has nothing against it. On the same road on 2026-11-29 (61) and
2026-12-26 (69) the car left the through lane's centre by more than 40 cm at
the same places, up to 1.1 m at 62 km/h, two different models alike.

So while a pocket opens beside the leftmost lane, Laneless mode follows the
anchored lane path of [Lane splits](#lane-splits), solved by the same lane MPC
and mixed with the model's path by the anchor weight. When the weight starts
to fall the share stays for 1.5 s and then goes back to the model over 1 s.
It is off below 25 km/h and full from 35. The setting is Lane mode's,
`lane_split_anchor`; with it off, the command is bit-identical to the model
path.

It hands back to the model without the wait, in 0.5 s, when

- a lane change starts, or both lines are faint (then after the smoothing of
  the line probabilities, 0.8 s in all);
- the lane is still wide and only its left line is clear: the lane path would
  follow that line, the pocket's outer one (0.7 m to the left in a synthetic
  replay). When both lines fade at the pocket, as they mostly do on the
  recordings, it waits;
- a left blinker comes on after the divider.

A fresh left blinker while the lane widens turns the anchor round, as in Lane
mode: the path follows the left line toward the pocket. Unlike Lane mode it
does not go on to follow the through lane from there. When the divider appears
or the blinker goes off the model's path takes over in 0.5 s, and for 150 m
after the last move to the left (that anchor, or a lane change) the right line
is not followed. The left line of a car that has not crossed yet becomes the
divider, and a driver who pushed the wheel into the pocket may still have the
blinker on in a lane that is still widening.

Closed-loop replay, largest distance from the through lane's centre at the
four splits of 2026-12-26, cm:

| Split | Model path | With the lane path | Lane mode |
| --- | ---: | ---: | ---: |
| 1 | 52 | 28 (28–38) | 32 |
| 2 | 63 | 45 (45–46) | 45 |
| 3 | 114 | 46 (46–70) | 45 |
| 4 | 55 | 30 (28–32) | 30 |

The through lane itself shifts right by about 0.65 m at the third. At the
first the wheel turns faster than before (14 against 9 °/s).

`replay_closed_loop` moves the model's positions with the simulated car but
not its yaw, so in Laneless mode nothing brings that car back. These figures
come from a copy of the tool in which the model plans its way back from the
offset over 3.5 s, the time measured on the recordings (the range is 2.5 to
5 s). That is an assumption about the model, and the rule was chosen on these
drives, so it still has to be confirmed on the road.

On eight Laneless drives (103 min, mostly town, no motorway) it moved the car
by more than 30 cm 14 times: 12 closer to the lane's centre, two the same.
Among the smaller moves two places got worse, 48 to 53 and 8 to 14 cm.

- Without the hold the third split came out between 51 and 101 cm depending on
  the assumed return time: the model's path still leans toward the pocket when
  the divider appears. Holds of 1.5, 3 and 5 s gave the same result.
- Anchoring the rightmost lane too made five places worse, exit ramps and
  right-turn lanes among them (up to 93 cm away from the ramp the model was
  taking), so Laneless mode leaves that side alone.

The left blinker was replayed by switching it on, hands off, at 15 pockets the
seven drives and the one of 2026-12-26 had passed in the through lane. The car
moved toward the pocket as far as in Lane mode (within 5 cm at 12, 7–17 cm
less at 3), but when the divider came into view it was past the divider's line
at only 2 of the 15. What the model would have seen from there is not known.
Handing over to the model there instead of holding lowers the pull back to the
right from 0.78 to 0.55 m/s² on average (at one pocket it stays 1.45).
So the blinker alone does not reliably take the car into a pocket in either
mode; a push on the wheel starts the lane change. In 27 drives (15 h) replayed
in Laneless mode the rule acted for more than a second four times: once on a
blinker set early for the next junction, once on a one-touch blinker, which
moved the car 0.2 m left and back, and twice where the driver took the wheel.

### Lane std

A lane line's std lowers its weight in the blend from 0.15 and removes it at
0.4 (upstream 0.3; a line that has just appeared has a high std, and the
wider band lets its weight rise sooner).

The switch to the model path reads the std differently from the blend:

| Finding | Measured |
| --- | --- |
| Clear lanes pass 0.4 for a moment | on 15 routes, 20 to 60 % of the frames with a probability above 0.5 had a std factor below 1; each one switched to the model path and back, 3 times a minute, 60 % of them within 1 s |
| A high std is a worse line | the error against the stock camera's `LKA14` is 3.9 cm at the median, 8.5 cm with a std of 0.4 to 0.6 |
| So the blend uses the frame's std and the switch the smallest of the last 0.5 s | only a std that stays high changes the path's source; junctions, where the probability falls, switch as before |

The switch also uses a wider band, 0.25 to 0.5. On the city drive of
2026-10-22 a lane line that came back started with a std of 0.62 (median of
88). With the blend's band the planner stayed on the model path until both
stds were under 0.3:

| Switch band | Lane seen to switch, median | p90 | Back on the model path within 1 s |
| --- | --- | --- | --- |
| 0.15 to 0.4, the blend's | 0.70 s | 1.81 s | 0.76 a minute |
| 0.25 to 0.5 | 0.55 s | 1.31 s | 0.53 a minute |

During that wait the car was 12 to 27 cm (median) from `LKA14`'s lane centre,
while a line with a std of 0.4 to 0.6 was 7 cm off. A band of 0.3 to 0.6
switched sooner still, but the frames it newly used had errors up to 55 cm at
the 90th percentile.

### Model path

Where no lane is visible, Lane mode steers by the yaw of the plan (openpilot's
`get_curvature_from_plan`): the desired curvature is
`2·ψ(t_d)/(v·t_d) − ψ̇(0)/v`, with t_d the steering delay plus the plan's age
plus the [read lead](#read-lead). Following the model path's position with the
lane MPC, as until 2026-10-05, turned 26 to 30 % less than that below 25 km/h
and 0.3 to 0.4 s later (replay), and drivers held 152 against 80 in slow turns.

It switches below an effective probability of 0.3 for 0.3 s, or below 0.15 at
once, and back above 0.4. Before the 0.3 s wait, 42 to 72 % of the switches
ended within a second while the stock camera saw both lines 79 to 96 % of the
time, and the lane-centre error on the model path is twice that on the lanes.
The wait cut the switches from 1.75 to 1.25 a minute without changing that
error.

The hand-over between the two is mixed in the output (heading and curvature).
At the switching threshold, an effective probability of 0.3, the lane blend
still gives the lanes a weight of 0.51, so a switch in one frame is a jump
(434 switches measured on 2026-09-13). Leaving the lanes takes 0.5 s and
returning 0.25 s.

### Path memory

A plan that reaches less than 5 m in 10 s is unusable for steering
(`path_from_plan` in `control_holds.*`): its headings mean nothing, and the
low-speed gain would raise them to the torque limit. But the plan of a car
that slows down to stop is short by nature, so steering paused
(`path_invalid`) before nearly every stop while the car still rolled, and came
back 0.5 s after the plan was long again. On 8 recorded drives (5.3 h engaged,
December 2026) it paused 95 times: from 7.5 km/h (median), for 1.9 s, and in
39 % the car did not even stop. In 28 the wheel was turned more than 20°.
Model 70 paused 47 times in 183 minutes.

Rolling slower than 18 km/h, the car now goes on the way it was going
(`path_memory.*`):

- **The last plan it steered by** is kept and moved by what the car drives and
  turns, and the car steers the arc to its point 5 m ahead. Always the last
  one: a plan that shortens because of something ahead also bends round it, and
  an older, longer plan would lead back. The last metre of a plan is dropped,
  because the points of a plan that stops lie in a heap, and the path goes on
  straight for 5 m from there.
- **The camera** is 2.05 m ahead of the rear axle (`kCameraAheadM`, measured
  from the model's pose below 27 km/h) and moves sideways as the car turns.
  Leaving that out asked for 1.8 times the wheel in a turn.
- **The turn** comes from the wheel angle. The yaw-rate sensor is 0.1 to
  0.4°/s off, which at walking speed turned a remembered straight road by up
  to 55° of wheel.
- **It hands back** over 0.25 s once the plan has been usable for 0.25 s. A
  plan that is long for less than that is not believed: one odd frame in a turn
  would otherwise become the path for seconds.
- **It is given up** when it runs out, when the car is more than 0.5 m or 14°
  off it (the driver turned), when a lane change or the opposite turn begins,
  and after a gap of 0.25 s in the frames. The turn desire coming on and going
  off in the middle of a turn does not end it.

**The lane lines** steer instead where they are clear by the thresholds of the
[model path](#model-path) and the lane's middle is within 0.3 m of the
remembered path at its point 5 m ahead (0.5 m to stay): they are seen now, the
path is from before. Laneless mode takes the lane path over 0.25 s and returns
to the model path over 0.5 s; Lane mode just goes on. Where the two differ the
car was leaving the lane, round a parked car for example, and with a blinker on
it is about to; then Laneless mode stays on the remembered path. Without
either, steering pauses as before: the short plan itself never steers.

**The driver's hand** ends both. While the plan is long, the model plans from
wherever the driver has taken the car; the remembered path and the lane lines
stay where they are and would pull against the hand, for 2.9 s in one turn of
the recorded drives and for the whole time it takes to pull over. So once the
driver holds the wheel more than 20° from what is asked for, pushing away from
it with more than 100 of raw torque for 0.25 s, steering rests in every mode
until the plan is long again, as it did before (`update_hands_away`).

At 0.5 m/s and below steering rests as before, and so it does above 18 km/h,
where a short plan is a model error. A lost model still pauses at once.

In closed-loop simulation on recorded pictures (model 70, 240 windows that slow
down or creep, 17 drives not used for tuning, 2027-01-01, not driven yet)
steering paused for 17 % of the rolling time before and for 0.7 % now, in
Laneless and in Lane mode. The car keeps its distance from the lane's middle
(5.9 cm in Laneless, 6.3 cm in Lane mode) and the wheel moves 9 % less. In 1 of
94 pauses on a straight road the request went more than 20° from the last one
(25°, in Lane mode 32°, just before a sharp turn).

Replaying nine recorded drives (4.8 h, models 69 and 70) through `ControlsTick`
turns 88 pauses of 210 s in all into 11 s: turns the driver made by hand, and
the last moment before standing still.

### Lane MPC

**Start curvature.** The MPC starts each solve from its own last solution
mixed with the measured curvature. From the last solution alone, that
solution's error carries into the next one, and the pull back to the centre
weakens as the steering delay grows; the car then stays on the inside of a
curve once it has turned slightly more than asked. In closed-loop replay on
2026-10-22 (five drives, three plants):

| Share of measured curvature | Inside offset while holding a right curve | 0.5 to 3 Hz lateral acceleration |
| --- | --- | --- |
| 0, as openpilot 0.8 | 11.0 cm | reference |
| 0.25 | 5.8 cm | +16 % |
| 0.5 | slightly less than at 0.25 | |
| 1.0, as openpilot 0.7 | slightly less than at 0.25 | +24 % |

More of the measured curvature follows the lane measurement's noise, so the
share stays at 0.25.

**Heading weight.** Lane mode uses Laneless mode's schedule. The heading
comes from the lane path, so with the heading weight fixed at 1.0 at speed
the lateral offset has no DC stiffness, and in curves the car settles 0.3 to
0.5 m outside (2026-08-25: requested curvature 3.4 % short and an outside
offset of 0.375 m).

**Reading the lane.** The MPC reads the lane path at speed times each node's
time, at the lane points' own distances and with the three-point quadratic of
the [lane-line filter](lane-line-filter.md#how). Until 2026-12-28 the lane was
first moved onto the plan's times (openpilot's `lane_t`) and read twice in
straight pieces. Each piece is a chord, so the path lay inside the curve, and a
plan that ends in a stop cut the lane off where the plan ended. Where the lines
are faint the model plan counts for the rest, read at its own distances from the
car: at the lane points' forward distances a plan that turns off at a junction
or ends in a stop is a cliff, and the request a few metres before it was several
times too large. Closed-loop replay with the measured steering plant, above 60
km/h:

| RMS from the middle, change with 95 % over drives | 20 drives it was tuned on | 39 others |
| --- | ---: | ---: |
| Curve entry | −2.9 % (−3.9 to −1.6) | −1.6 % (−2.3 to −0.9) |
| Holding the curve | −2.1 % (−3.7 to −0.4) | −2.1 % (−3.2 to −0.9) |

That is 1 to 4 mm. Torque, lateral acceleration and straights stay the same.

**Path weight.** openpilot 0.9.4's `PATH_COST` is 1. In closed-loop replay on
2026-10-05, 3 cut the inside bias on right-hand motorway curves from 13.4 to
10.6 cm, for 12 to 19 % more lateral jerk. On 48 drives (2026-12-01), 4 took
another 1.6 mm off the lane-centre error for 3.5 % more lateral acceleration
at 0.5 to 3 Hz.

### Lane keeping law

With `lane_keeping_law` on, Lane mode above 30 km/h is steered by a fitted
law (`LaneKeepingLaw`) and the inverse of the steering plant
(`TorqueController::inverse_torque`) instead of the lane MPC and the torque
PID. It is off by default.

**For the KIA K7 YG HEV only.** The weights and the steering plant are
constants fitted to this car, and nothing learns them while driving. In any
other car leave the setting off until the plant has been measured on its own
recordings and the weights fitted again.

**Why.** The MPC decides from one frame. The wheel follows a request about
0.27 s later and the car's path the wheel 0.11 s later, so for about 0.4 s
the MPC asks again for what is already on its way, and it takes a push from
the road for a heading error. Its weights, leads, delays and the line filter
together had 1 % left to give in replay. A linear law that sees only the
present frame was no better; one that also sees the last second of frames,
wheel angle and yaw rate and its latest requests was.

**The law.** The request (lateral acceleration) is a weighted sum of 72
values and a constant: the lane's centre at 12 times ahead, and at five of
them in six older frames; the requests sent in the last 0.25 s; the wheel;
the push (yaw rate beyond what the wheel explains 0.11 s before); and slow
means of the offset, the wheel and the push over 1, 3 and 8 s. One set of
weights holds up to 52 km/h and one from 60; between them the two requests
are mixed. The law looks back by itself, so it reads the lines as the model
gives them, not the [filtered ones](lane-line-filter.md). The slow mean of
the offset runs only while the law steers: kept while the MPC steered, it
held the car 10 to 13 cm off for some seconds after 3 of 38 crossings.

**The torque.** The steering plant was measured on 2026-12-24: 384 raw moves
the wheel's lateral acceleration by 1.8 m/s² at 28 km/h to 4.9 at 115, with
25 % of it plus 3 raw as friction, and the wheel drifts by −0.11 m/s² and
0.71 of the road's bank. `inverse_torque` gives the torque that the request
needs, with 0.84 of that force (fitted with the weights), adds the wheel's
lag and the friction for a changing request, and corrects the rest with a
limited P and an I term. In replay the wheel follows a request after 0.17 to
0.29 s, where the PID takes 0.25 to 0.35.

**The gain at low speed.** With a strong P term the wheel rings at 2 to 3 Hz
below 50 km/h, much as it did before 2026-10-15
([Low-speed wheel shake](#low-speed-wheel-shake)); the
plant above does not show it. On four steering models fitted to the bumps of
2026-12-02 (0.076 to 0.101° per raw, 2.8 to 3.5 Hz, 110 to 140 ms) a gain of
3.5 kept the wheel ringing after a bump and 2.0 let it settle as fast as the
PID does. The low-speed set has 1.74. While the car follows its lane at 35 to
50 km/h, the wheel settles 1.3 s after a bump, and with the PID after 1.6 to
4.2 s. The price is about half of the benefit below 60 km/h: with 3.5 the
sway fell by 16 to 19 % there.

**When it steers.** After 3 s of steady lane following it comes in over 1 s.
Its share is full from 35 km/h, with the lane's centre within 0.2 m of the
car over the next 0.45 s, and below 2.2 m/s², and falls to none at 30 km/h,
0.4 m and 2.7 m/s². Outside these limits, in a lane change, while the driver
turns the wheel (`steering_pressed_threshold`; a resting hand is not enough)
and on the model path the MPC and the PID take over within 0.5 s, and so they
do when the law is switched off or Laneless mode is chosen while it steers.
`controlState.hud_flags` bit 20 marks the ticks in which its torque is sent
([Laneless mode](#laneless-mode) marks its own too); lagd does not learn from
them and keeps the delay it has saved, so switch the law on only after lagd has
settled.

**Handing over.** Both sides run all the time, and the integral of the one
that does not steer follows the torque that is sent, with a time constant of
0.5 s (the inverse) or 30 s (the PID). Left alone, the PID's integral wound
up on an error it could not remove: after two minutes on the law at 45 km/h
the hand-back pushed a simulated car 17 to 26 cm aside, now 3 at most. With
2 s instead of 30 it took up the extra torque of a bend entry and pushed the
car aside after the bend, once to 158 cm from the centre (57 with 30 s, 61
with the PID alone). In the 15 s after 1220 hand-backs in 54 recorded drives
the car strays over 20 cm further than with the PID alone in 2, and less far
in 1; with 2 s it was 11 and 4.

**Broken frames.** What the law has seen stays in its memory for a second and in
its means for longer. A request above 5 m/s², or one that is not a number, comes
from a broken frame or input, or from a bend far beyond the law's limits: the
law forgets everything and the MPC steers from that frame on. (A lane point that
is not a number would stay in the lane-line filter too and stop the MPC; none of
2.2 million recorded frames had one.) On the 54 recorded drives no request
passed that limit while the law steered. With random faults in 4000 simulated
drives (invalid numbers, dropped frames, wrong lines, faint lines, the driver's
hand, switching, stops) the car left the lane as often and as far as with the
law off (by more than 1 m in 1371 and 1369 of them).

**How it was judged.** The weights come from 30 drives (2026-11-03 to 12-25):
fits by gradient through a model of the torque path on several variants of
the steering plant, then the best mixture of the fits in this code, with the
bumps above. The table is from 23 other drives (2026-10-29 to 12-26), each
replayed with the measured plant and with a slower one fitted to the
recordings. MPC and PID → the law; bold = better on the 95 % interval over
drives:

| Measure | 30–60 km/h, straight | 30–60 km/h, bends | 60+ km/h, straight | 60+ km/h, bends |
| --- | ---: | ---: | ---: | ---: |
| Distance from the lane's centre, RMS (cm) | **4.5 → 4.4 (−2 %)** | 7.1 → 7.3 (+2 %) | 4.3 → 4.0 (−6 %) | **8.0 → 6.5 (−19 %)** |
| Sway, 1.7 to 6 s, RMS (cm) | **1.62 → 1.47 (−9 %)** | **2.84 → 2.61 (−8 %)** | **1.56 → 1.36 (−13 %)** | **2.83 → 2.47 (−13 %)** |
| Lateral acceleration, 0.3 to 0.7 Hz (m/s²) | **0.0229 → 0.0208 (−9 %)** | 0.0392 → 0.0384 (−2 %) | **0.0327 → 0.0271 (−17 %)** | **0.0469 → 0.0407 (−14 %)** |
| Lateral acceleration, 0.7 to 2 Hz (m/s²) | 0.0149 → 0.0155 (+4 %) | 0.0205 → 0.0214 (+5 %) | 0.0307 → 0.0311 (+1 %) | **0.0379 → 0.0374 (−1 %)** |
| Lateral jerk below 0.6 Hz (m/s³) | **0.090 → 0.082 (−9 %)** | 0.188 → 0.189 (+0 %) | **0.111 → 0.098 (−11 %)** | 0.197 → 0.197 (−0 %) |
| Wheel, 0.7 to 2 Hz (°) | 0.138 → 0.139 (+1 %) | 0.187 → 0.192 (+3 %) | **0.132 → 0.111 (−16 %)** | **0.171 → 0.144 (−16 %)** |
| Torque, 0.7 to 5 Hz (raw) | **4.4 → 3.6 (−17 %)** | **6.9 → 5.9 (−14 %)** | **7.0 → 6.0 (−14 %)** | **10.1 → 8.7 (−15 %)** |

- **Below 60 km/h** the 0.7 to 2 Hz lateral acceleration rises by 4 to 5 %
  (0.0006 to 0.0009 m/s²). In bends the distance from the centre is 2 % more,
  4 % on the 30 drives of the fit, about 0.3 cm.
- **The wheel at 1.5 to 2.5 Hz** on straights moves 3 % more at 40 to 52 km/h
  and 9 to 11 % more at 52 to 80 (0.045° to 0.050°).
- **Fast torque:** at 5 to 15 Hz the sent torque is 21 % above the PID's on
  straights below 60 km/h and 36 % in bends there, and within 4 % above 60 (25
  drives, replay). Until 2026-12-28 it was twice the PID's below 60 and a third
  more above: the request runs straight from one plan to the next, and the lag
  and friction terms followed each kink of its slope. The slope is now
  low-passed over 50 ms, not 15; the rate limit then holds the torque back in 12
  % of the ticks in bends, as with the PID, not 21 %. The wheel's 0.7 to 3 Hz
  motion above 60 km/h grows by 2 % (0.002°).
- **The largest distance** grew most in a bend at 38 km/h and 1.6 m/s², from
  72 to 87 cm (93 with the slower plant).
- **Marks set beforehand and missed:** 10 % less sway and distance in three of
  the four columns (sway in two, distance in one), 10 % less sway on the
  drives of the fit too (6 to 14 %), nothing surely 3 % worse, no drive's
  largest distance 15 cm larger, the wheel at 1.5 to 2.5 Hz at most 3 and 5 %
  worse below and above 60 km/h, and no more simulated windows off the road
  (3 of 520 against 2).
- **A second replay** with tools of its own (18 drives, 11 of them the same)
  found 5 to 11 % less sway and 15 to 20 % less torque at 0.7 to 5 Hz.
- **Lane changes** settle as before (within 0.1 s).
- **If this car changes** (tyres, wear): with the plant's force off by 15 %,
  its lag by 25 %, its friction by 30 %, the motor 25 ms or the frame 30 ms
  later, the gains stay the same.
- **On the road** (2026-12-27, two drives, 64 min on the law) there was no
  fault. Against replays of the same recordings without it, the lateral
  acceleration at 0.3 to 0.7 Hz fell by 7 to 16 %, the wheel's 0.7 to 2 Hz
  motion by 15 to 30 %, and the sway by 5 to 7 % on straights above 60 km/h
  only. From 45 km/h up the wheel followed the request as in replay (0.22 s
  later at 50 to 60 km/h, 0.15 to 0.18 above); below that there is little data.
  In the 15 s after its 86 hand-backs the car strayed no further than with the
  PID all along. A drive of the same road with the law off is still missing.
- **At the torque limit** the law runs wider than the PID, which reaches the
  limit earlier: in simulated bends of 2.3 to 2.8 m/s² it left the middle by
  over 50 cm in 15 of 180 runs, the PID in 2.
- **Delay:** above 60 km/h the law stands less extra delay than the PID. With
  the plant 120 ms late (about 55 on the road) the wheel moves 0.26° at 1.5 to
  5 Hz, 0.16° with the PID.
- **On recorded images** (a simulator that shifts the camera's view with the
  car) the lateral acceleration at 0.3 to 0.7 Hz fell by 13 % at 30 to 60 km/h
  and by 24 % above, the wheel's movement by 11 and 13 % and the distance from
  the centre by 3 and 4 % (within the noise of 50 and 44 windows). The car
  strayed over 1.5 m from the recorded path in 15 of 2190 runs, in 13 without
  the law; the difference is one S-bend at 33 km/h with the motor at its
  limit. After 209 crossings without lines it finds the centre as before.
- **Tried and left out:** the MPC started from where the car will be when the
  request takes effect (7 to 15 % less lateral acceleration, no less sway);
  a stronger pull to the centre at 30 to 60 km/h (15 % less distance, 9 % more
  slow jerk in bends); handing over before a hard bend ahead (above 60 km/h
  and 1.6 m/s² the law keeps to 10.5 cm RMS, the MPC to 13.6).

### Laneless mode

Laneless mode steers the way openpilot master steers: the model itself says
which lateral acceleration to ask for now (`out_action[0]`), and the curvature
is that over `max(2.5, v)²`. What a [model path](#model-path) goes through
applies to it too: the request between plans, the slow low-pass, the limits,
lane changes through the desire input, the [remembered path](#path-memory)
while the plan is short. Until 2027-01-02 the mode steered by the yaw of the
model's path. Steering by the action has only been judged in simulation
(2027-01-01), not driven.

**Why.** A path has to serve every look-ahead and is trained to be a path. The
action is one number for one moment, and only it reads the last part of the
network (50 tensors), so it can be taught to drive this car in this
controller while the path, the lines and the lead stay what they were, bit for
bit. Lane mode does not notice the change.

**The model has to fit.** openpilot's own action (Scarab) is made for other
cars: here it keeps the middle of the lane about half as well as today's Lane
mode. So do our builds before 71, whose action was never taught: with build 70
the car runs 17 cm from the centre at 30–60 km/h and 11 cm above (by its path
11 and 4 cm) and the wheel moves twice as much below 30 km/h, though it stays on
the road. Use the mode only with a [model](../models/README.md#contract) whose
action was taught for this car.

**The arc.** `steer_by_action` puts a circular arc of that curvature in the
place of the model path. An arc reads the same at any time ahead, so the delay
and the blending need no special case. The look-ahead the action was taught for
(0.68 s: 0.39 s of steering delay, the picture's age and the holding of the
request) is a constant in the model; the rest of the network keeps 0.3 s, as in
every build so far.

**The torque.** Above 28 to 32 km/h it comes from the inverse of the steering
plant ([Lane keeping law](#lane-keeping-law)) instead of the PID, and the action
was taught with it. So the mode is **for the KIA K7 YG HEV only**. Three things
go with it, for the action and for the model path that steers in its place:

- **Read less far ahead.** The inverse follows small requests earlier than the
  PID, so the plan is read 0.13 s less far ahead. A single arc reads the same
  there, but not a blended one: without it the torque differs by 5 %.
- **Blended plans.** The model draws its action and its path a little anew in
  every frame. The last plan is turned by what the car has really turned since,
  and blended with the new one over 0.1 s, at the same moments of the road, so a
  planned bend is not late. The turn comes from the wheel 0.1 s before, because
  the yaw-rate sensor is 0.1 to 0.4°/s off. A plan that differs too much is
  another road and is not blended (1 m/s² by its heading or its curvature
  alone, which two arcs reach at 0.5 m/s²).
- **A quiet start.** It comes in over 1 s once the car has gone nearly straight
  (below 0.5 m/s²) for 3 s, and then stays in bends and lane changes. Taken over
  in a bend, the inverse's integral would keep the bend's torque and push the
  car outward for some 10 s after it. At 28 to 32 km/h, where it has only a part
  of the torque, a bend sends it back to the start: otherwise it came in inside
  the bend as the car sped up. Under the driver's hand, in bends over 2.45 m/s²
  (its part falls from 2.2) and at lower speed the PID takes over within 0.5 s.

lagd does not learn while the inverse gives the torque (`controlState.hud_flags`
bit 20, as with the law).

**A wrong action.** The request stays near what the path asks for 0.68 s
ahead: within 0.35 m/s² plus 10 % of it, and below 18 km/h within less (the
square of the speed, down to 0.09 m/s²), because the same acceleration is a
large wheel angle there. Once the action has been at that limit for 0.5 s the
path steers, until the action has been inside for 1 s. Frames inside count
back what frames at the limit counted up: cleared by one good frame, an action
that swung to and fro at 1 Hz was never caught. A value that is not a number
never steers. Above 28 km/h the plan is blended with the last one after this, so
the request can lag behind a path that changes quickly and be up to 0.5 m/s²
further from it for up to 0.5 s. In 2,000 simulated drives with random faults, a
wrong action of 0.5 to 3 m/s² for up to 3 s among them, the car went more than
0.3 m further out than by the path alone in 1 of 657 drives on gentle roads
(0.4 m) and in 2 of 617 with bends up to 1.6 m/s² (0.7 m, at the torque
limit). A wider limit (0.35 m/s² plus 30 %, no hand-over) let a stuck action
carry it 1.1 to 1.8 m out of such a bend. On roads the action had not learnt,
the limit cut 0.01 to 0.05 % of the pictures, and 7 % in turns.

An action that is wrong by less than the limit is never caught, however long it
lasts. The car moves over until the path's pull makes up for the error, and at
low speed that pull is weak: in recorded plans 0.25 m/s² per metre at 18 to
30 km/h, 0.5 to 0.7 above. In a simple closed loop a steady error of 0.3 m/s²
took the car 1.1 to 1.4 m aside at 20 to 25 km/h and 0.5 m at 60, and an output
stuck at 0 did as much on a winding road. On recorded pictures (365 windows) the
same error took it 0.5 to 0.6 m aside at 13 to 30 km/h and 0.3 to 0.4 m above,
and off the road in 10 % of the windows instead of 1 %; an error of 0.15 m/s²
took it 0.3 and 0.2 m aside.

**Beside a left pocket** the path can be wrong and the action right. There the
limit is taken from the [mixed path](#left-pockets-in-laneless-mode), which
keeps the through lane, and that path steers when the action is lost. Held to
the bare path, in a simple closed loop with a path that heads 1.2 m into the
pocket at 62 km/h, an action that kept the through lane was pulled 0.92 m aside
(now 0.26 m) and a missing one 0.96 m (now 0.37 m).

**How it was judged.** On recorded images in the simulator that shifts the
camera's view with the car: 18 drives that no model was trained on (365
windows, two disturbances), model 70 with a taught action against the same
model in Lane mode with the lane keeping law. Both ran the steering code of
2026-12-27, before the request's slope was low-passed over 50 ms and the lane
was read at its own distances, and without the lane path beside a left pocket.
Bold = better on the 95 % interval over drives; the last column is openpilot's
action (Scarab, its own vision, look-ahead 0.47 s) on the same car:

| Measure | Lane mode + law | Laneless mode | openpilot's action |
| --- | ---: | ---: | ---: |
| Distance from the lane's centre, RMS, 8–30 km/h (cm) | 7.2 | **6.5 (−10 %)** | 13.6 |
| The same at 30–60 km/h | 10.8 | 11.7 (+8 %, worse) | 17.7 |
| The same above 60 km/h | 4.2 | 4.0 (−3 %) | 16.0 |
| Wheel in 4 s, peak to peak, above 30 km/h | | **−11 %** | +19 % |
| Sway, 1.7 to 6 s, 8–30 / above 30 km/h | | **−12 / −8 %** | +22 / +37 % |
| Lateral acceleration, 0.3 to 0.7 Hz, above 30 km/h | | **−12 %** | +22 % |
| Lateral jerk above 30 km/h | | +1 % | +4 % |
| Windows in which the car leaves the road | 3 | the same 3 | 6 |

Judged again on the code of 2027-01-02 (the same drives and windows), and
against the same model steered by the yaw of its path, as the mode did before:

| Measure | Lane mode + law | By the action | By the path |
| --- | ---: | ---: | ---: |
| Distance from the lane's centre, RMS, 8–30 km/h (cm) | 7.2 | 6.5 | 6.9 |
| The same at 30–60 km/h | 10.9 | 11.8 | 10.8 |
| The same above 60 km/h | 4.2 | 4.0 | 4.0 |
| The same 1 to 5 s behind 159 crossings | 7.9 | 9.5 | 8.3 |
| Lateral acceleration, 0.3 to 0.7 Hz, 30–60 / above 60 km/h (mm/s²) | 28 / 22 | 22 / 22 | 30 / 29 |
| Lateral jerk against the path's, 30–60 / above 60 km/h | | −6 / −15 % | |
| Windows of 730 in which the car leaves the road | 5 | 6 | 6 |

So the action took the path's place: a quarter less side acceleration and less
jerk for 1 cm at 30 to 60 km/h and behind crossings. A third of that centimetre
comes from one crossing with road works at night. Against Lane mode it is a
trade, and Lane mode stays the default.

- **Another car:** with 20 % less or 25 % more force for the same torque, or
  with 0.1 s more delay, the simulated car shows the same differences.
- **On real pictures of five Lane-mode drives** (2026-12-27 to 2027-01-01,
  39 minutes with both lines in sight, night and wet road among them) the action
  asks on average for what the car's own steering did: it would stand 0.7 cm
  further right at 30 to 60 km/h and 2.0 cm above. That shows no lasting error;
  it says nothing about sway or crossings.
- **Lanes that open to the right** took the car more than 40 cm aside at 4 %
  of 25 places (Lane mode 12 %, by the path 8 %, openpilot's action 72 %).
- **The action or the torque?** Against 70's own path through the same torque
  path: 3 % nearer the centre, 16 % less sway below 30 km/h and 8 % less jerk,
  but 5 % more wheel below 30 km/h and 6 % more lateral acceleration. Most of
  the comfort comes from the torque path.
- **The wheel trembles** 19 to 21 % more at 1 to 3 Hz above 30 km/h (0.12 to
  0.14°) on the measured plant.
- **Bumps** below 60 km/h settle in 0.9 to 2.6 s (Lane mode 1.2 to 3.5 s).
- **The board's rounding** of the action is 5.8 mm/s² RMS, 33 at most (160
  pictures, the compiled model against its floating-point original), which
  changes each of these by about 1 % or less (estimated).
- **30 to 60 km/h** is the weak band: 1 cm further from the centre on these
  drives, 1 cm nearer on the 7 validation drives.

### Read lead

The request is read from the plan at lagd's delay plus the plan's age plus a
lead (`path_read_lead_s`, 0.2 s). The model path takes all of it at every speed,
the lane path none up to 50 km/h and all of it from 80 km/h (`path_read_lead` in
`drive_helpers.h`), and a plan that mixes the two, while Lane mode goes from one
to the other or beside a left pocket in Laneless mode, takes its share of each:
with 0.2 s at every speed, 16 instead of 8 of 54 turns under a 200 m radius came
within 20 cm of the inner line in replay. openpilot 0.9 added 0.2 s to its fixed
delay; today's, with lagd, adds nothing.

Without the lead the path loop amplifies side disturbances (bank, wind, ruts)
with a period of 2 to 3 s into a left-right sway: 2.4 times at 2.5 s, against
1.8 times with it. The price is that the car cuts further inside in curves; on
straights it moves as little within the lane as before (2 cm).

The model path has had the lead since 2026-11-15; in simulation it cut the slow
sway by 30 to 50 %. The lane path got it on 2026-12-24, after the motorway
drives of 2026-12-22 and 12-23, on which the driver felt the sway and too much
turn-in at curves.

Closed-loop replay (`--torque-diff`) of eight Lane-mode drives: 336 windows of
20 s on straights and 90 curves above 60 km/h (last two columns: 119 curves
above 45 km/h).

| Lead | Sway on straights, 0.3 to 0.7 Hz | Peak lateral acceleration above the road's at curve entry | Wheel past its hold angle at curve entry | Lane-centre RMS in curves | Inside offset at curve entry |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0, before | 0.039 m/s² | 0.21 m/s² | 0.89° | 7.8 cm | 2.9 cm |
| 0.1 s | 0.033 m/s² | 0.20 m/s² | 0.80° | 8.4 cm | 4.3 cm |
| **0.2 s** | **0.029 m/s²** | **0.19 m/s²** | **0.72°** | **9.4 cm** | **6.0 cm** |
| 0.3 s | 0.026 m/s² | 0.18 m/s² | 0.66° | 10.6 cm | 8.0 cm |

- **Curves:** the worst one runs 54 cm inside the centre instead of 43, 12 cm
  from the line. S-curves pay about twice the average.
- **Overshoot at curve entry** falls only a little: it differs from curve to
  curve about three times as much as its average, so no fixed timing removes it.
- **Lane changes** settle 0.4 s later, above 80 km/h 0.75 s.
- **Side pushes** that change over 8 to 60 s move the car 26 to 30 % further.
- **Between the paths** the lead jumped with the source of the path until
  2026-12-28, while the paths themselves were mixed over 0.5 s. By share, the
  largest change of the request in 0.1 s after a switch falls from 0.35 to
  0.31 m/s² (90th percentile of 901 switches, 20 drives).
- **lagd's delay** fell from 0.45 to 0.33 s over the two motorway drives, which
  adds about a fifth to the sway.
- **Also tried:** other torque gains changed nothing, other path weights made
  the same trade, and more friction compensation added torque noise. The lead
  and a [compared request](#torque-controller) of 0.2 s ago together cut the
  sway by 35 %, but lagd then learns a shorter delay: 28 % is left, for more
  fine wheel motion.

### Request between plans

The plan changes at 20 Hz and the controller runs at 100 Hz, so the desired
curvature stepped onto each new plan. The torque rate limit (3 up, 7 down per
frame) caught those steps unevenly, and in curves the torque sent stayed at
0.81 to 0.90 of the request (drives of 2026-10-10 to 10-18). Upstream
`modeld`'s `LAT_SMOOTH_SECONDS` filter sat in the same place and has been 0
since 2026-01.

Mixing from the previous plan to the new one over 50 ms, in closed-loop replay
on 2026-10-22:

| Measure | Stepped | Mixed over 50 ms |
| --- | --- | --- |
| Torque step RMS | 2.65 | 2.18 |
| Curve time on the rate limit | 59 % | 37 % |

100 ms reduced them less. On its own the mixing moved the car 0.6 to 1.3 cm
to the inside of curves; with the MPC's start curvature above, nothing was
left.

### Slow model-path command

On the model path below 30 km/h the request carries the plan's noise at about 2
Hz, where the wheel shakes too: on straights at 15 to 29 km/h the request moved
0.62° RMS at 1.5 to 2.5 Hz (as wheel angle) and the wheel 0.79°.

The request is low-passed there (`smooth_slow_model_path`): 0.25 s up to 20
km/h, falling to none at 30 km/h, and to none as the request or the last output
goes from 0.006 to 0.015 1/m, so turns keep the plain request. The lane path is
never smoothed. carrot's filter (`4e9f9869`) keeps 0.10 s at every speed and
curvature; that raised the error in turns by 4 % and is left out. A swing from
one side to the other passes the filter twice and crosses the middle 0.16 s
later (median of 23).

Until 2026-12-28 Laneless mode also read the request at least 4 m ahead. With
the low-pass that changed nothing from 15 km/h up; below it, in simulation, it
held a slow weave of the wheel (0.1 to 0.6 Hz, 10 to 45 % more without it). It
went with its two settings, because Lane mode never had it.

After a pause the request stays plain until the torque controller uses its error
again (0.3 s, `torque_compare_delay`). While steering rests the request is the
wheel's own curvature; low-passed from there, it was what the error was then
taken against, and mostly pushed the wheel back into the turn: the mean torque
0.3 to 0.8 s after the release moved by more than 10 units in 7 of 16 releases,
in 5 of them into the turn, and in none now.

56 drives from 2026-10-18 to 12-23, replayed through the controller with and
without it (2026-12-24):

| Measure, 15 to 29 km/h | Plain | Low-passed |
| --- | --- | --- |
| Request at 1.5 to 2.5 Hz on model-path straights (1,060 s, 31 drives) | 0.62° | 0.26° |
| The same on the Lane-mode drives of December (36 s, 4 drives) | 0.48° | 0.27° |
| Request against the driver's curvature in turns, median (646 s) | 0.218 m/s² | 0.219 m/s² |
| The same while a turn builds, median (133 s) | 0.149 m/s² | 0.162 m/s² |

The noise fell on all 26 drives with 8 s or more of such straights, by 17 to 64
%. At 5 to 15 km/h it fell by 37 %; from 29 km/h nothing changes. In closed-
loop replay of the 46 Lane-mode drives the lane path kept its tracking error
and lane-centre RMS (12.8 and 12.7 cm at 15 to 30 km/h). Closed-loop replay
cannot move the model path, so how much calmer the wheel gets shows only on the
road: driven since 2026-12-26, the wheel moved 36 % less at 1.4 to 2.6 Hz where
the plan was noisy (−59 to +1 %; 33 windows of 2 s before, 40 after).

### Torque controller

**Compared request.** Upstream compares the measured curvature with the request
of the path delay ago (lagd's estimate). Here it is the request of 0.3 s ago:
part of a change in the request stays in the error, so the PID turns the wheel
earlier. In closed-loop replay on 2026-11-07 (four drives, the plant timed to
the car) that cut the 3 to 8 s weave on straights by 12 to 15 %, for a fifth
more wheel motion at 0.5 to 2 Hz. On the road the next night the wheel followed
the request after 0.43 s, not 0.60 to 0.65. On 48 drives (2026-12-01) 0.3 s was
the best of 0, 0.2, 0.3 and 0.4. A request older than the car's own delay is
worse than none: when a curve tightens the error changes sign and the torque
drops out in the middle of it (with 0.46 s in 36 % of 69 such curves, with
0.34 in 14 %).

**After a pause** the error is ignored for as long, and only the feed-forward
is sent. While steering rests the requests are the measured curvature, so the
error would compare the wheel with where it was 0.3 s before: in 30 of 34
releases of the 85° pause (2026-10-14 to 22) the P term then pushed the wheel
back into the turn with over 100. The mean torque into the turn over the first
0.42 s went from 56 to −25 (64 releases, replay).

**Gain by speed** is upstream's `KP_INTERP` with its last point (`torque_kp`),
0.8. On 48 drives any last point from 0.5 to 1.2 steered the same.

### Low-speed wheel shake

On straights at 20 to 50 km/h the wheel shook at 1.7 to 2.3 Hz by 3 to 7°
(2026-10-10 to 10-15), for this share of the engaged straight time:

| Speed (km/h) | 10–20 | 20–30 | 30–40 | 40–50 | 60–80 | 80+ |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Shaking | 15.5 % | 11.5 % | 5.4 % | 2.7 % | 0.6 % | 0 % |

The request stays flat there. The proportional term and the friction
compensation push back on the angle, the torque rate limit delays that by
another 40 to 50°, and the loop closes on itself, most where the wheel is
light. So on straights (a request under 0.003 1/m, fading out to 0.008) the
gain is 0.7 of upstream's up to 36 km/h and all of it from 54, and the friction
term ignores an error within 1° of wheel up to 40 km/h, fading out by 60 (at
speed 1° would take away nearly all of the friction compensation). In a model
of the loop that shakes like the car, the ringing after a disturbance ends
after 0.9 s, not 4.7, at 20 km/h and after 0.5 s, not 2.1, at 40. Turns keep
the full gain: at 10 to 30 km/h the proportional term makes most of their
torque, and the car turns only 0.68 to 0.81 of the request.

### Another car

Which settings have to follow the car: 20 K7 drives in closed-loop replay with
another steering motor in the simulated car, and with the delay and the friction
its learners would find (2026-12-28, `lane_keeping_law` off).

| Steering motor | Path delay | Best `torque_compare_delay` | Best `path_read_lead_s` in bends above 60 km/h |
| --- | ---: | ---: | ---: |
| Quick (time constant 0.12 s) | 0.24 s | 0.1 to 0.2 s | 0.1 to 0.2 s |
| K7 (0.29 s) | 0.42 s | 0.2 to 0.3 s | 0 |
| Slow (0.55 s, 50 ms later) | 0.65 s, lagd's most | 0.3 to 0.4 s | 0 |
| Sticky (2.2 times the friction) | 0.42 s | 0.3 to 0.4 s | 0 to 0.1 s |

A longer lead calms the slow sway in all of them. With the slow motor and a
compare delay of 0 the car ran 13.6 cm RMS from the middle on straights at 30 to
60 km/h, with 0.3 s 10.2. On slow straights its wheel moved 2.5° at 1.4 to 3 Hz
with a `torque_straight_kp_scale` of 0.7 and 1.7° with 0.4; the K7's 2.0° with
0.7. `torque_kp` from 0.3 to 2 changed the distance from the middle by under 2
%, also with 0.6 and 1.6 times the force, and above 30 km/h a `lane_path_weight`
of 3 stayed within 1 cm of the best.

### MDPS torque limit

The K7's MDPS follows an LKAS request only up to a point: its output torque
(MDPS12 `CR_Mdps_OutTq`) reaches about 10.4 at a request of 270 to 290 and
stays there up to 384, at every speed and to both sides (mountain road,
2026-12-08, light hands; the same output reaches 48 when the driver turns the
wheel). With 384 allowed, the request spent 59 s of that drive above 290 for no
force, saturation was seen 0.3 s after the force had run out, and at the end of
a curve the force stayed on for 0.5 s while the request came back down. In
closed-loop replay with this limit in the simulated car, 290 and 384 steered
the same (curve drift within 0.02 cm).

### Integrator

Upstream (#24606) keeps the integrator while lateral control is inactive.
Here it is cleared. In closed-loop replay of 18 recordings from 2026-09-25 to
10-06, the integral that was kept (0.2 to 0.33 m/s² at the next engagement)
made the lane-centre error larger when setting off after a stop:

| Drive | Cleared | Kept |
| --- | --- | --- |
| 2026-10-04 | 0.079 m | 0.120 m |
| 2026-10-06 | 0.069 m | 0.090 m |

### Large steering angles

What the request does above 85° is in [Steering angle and LKAS fault
protection](../params/README.md#steering-angle-and-lkas-fault-protection). The
MDPS faults when the request stays on above 85° for 0.98 to 1.12 s, whatever
the torque (2026-09-18). At a standstill on 2026-12-05 (wheel at 170 to 235°,
no torque), its timer ran down about 9 times as fast with the request off as it
builds up with it on:

| Request off, after 0.89 s on | What followed |
| --- | --- |
| 100 ms | the next 0.89 s passed without a fault (13 of 13) |
| 70 ms | a fault about 750 ms after the request came back (3 of 3) |
| 50 ms | a fault after 550 to 650 ms (4 of 4) |
| 2 frames, 50 or 100 ms with the ToiFlt bit set, as upstream cuts | a fault within about 100 ms (20 of 20) |

The cut is 120 ms, for some margin.

Until 2026-12-04 the request stayed off until the wheel was back under 85°,
and the controller's own target stopped at 83°
(`avoid_lkas_fault_hold_angle_deg`), because the 2-frame cut of 2026-10-03
faulted at the moment the request came back. The standstill test of
2026-12-05 traced that fault to the ToiFlt bit set during the cut: without
it, a cut of 100 ms or more let the MDPS take the request again. So the 83°
target limit went, and above 85° steering now goes on with a 120 ms cut
after each 0.88 s on. During the cut the torque controller keeps running with
its output held at 0. Resting it instead would clear it, and after each cut it
would give only feed-forward for the delay time. Until 2026-12-07 the torque
was ramped down to 0 before each cut, which left about 31 % of the wanted
torque above 85°; dropping it to 0 in the frame the request goes off leaves
about 44 %. A standstill test that day ruled out keeping the torque through the
cut: with 50 still sent, the MDPS faulted 52 to 64 ms after the request went off
(14 of 14).

Two cases shaped the rule for a turn the driver took over, which still
rests:

| Case | What happened | Rule |
| --- | --- | --- |
| Leaving a junction, 2026-10-03 02:54 | the plan was straight, the wheel at 77°; steering came back on and pushed against the driver unwinding the wheel, with a torque of up to 213 | the request stays off until the wheel is under 15° and the hands are off |
| A ramp held by the driver after a brief pass over 85°, 2026-10-05 16:46 | the torque was 0 for 14 s, to the end of the curve | it also comes back once the plan has matched the wheel's curvature for 1 s (under 80° until 2026-12-05) |

How long the plan has to match was chosen in a replay of 15 recordings:

| Match time | Resumes | Of them leaving a junction | Earlier than the 15° rule alone |
| --- | --- | --- | --- |
| 0.3 s | 26 | 25 | |
| 1 s | 9 | 8 | 0.5 to 2.2 s |

At 0.3 s a wheel that paused for a moment while unwinding turned steering
back on. The ramp of 2026-10-05 resumed with either, 7 to 10 s earlier.

Since steering goes on above 85° (2026-12-05), two limits of this rule went:

- The plan match also resumes between 80° and 120°. The 5° margin below the
  fault angle was there only because the request could not come back above
  85°. Above 120° (junctions, U-turns) the plan follows the turn and often
  matches, but the driver then unwinds against it.
- A driver who turns the wheel further the way the plan wants does not take
  the turn over. The driver torque is on the side of the wheel angle and the
  plan wants at least 75 % of the wheel's curvature: the driver helps a
  system that turns too little. Steering goes on with the 120 ms cuts. A
  driver who holds the wheel back, or turns well past the plan (a junction
  turn the plan does not follow), still pauses it.

Laid open-loop over the 331 driver pauses recorded from 2026-10-07 to 11-29
(median 16 km/h, 188 of them past 180°). The plan curvature is the model's
yaw rate 0.6 s ahead over v. "Pushed against" counts the cases where, after
the point the system would steer again, the driver pushed the other way from
the plan for more than 0.3 s in total:

| Rule | Steering again | Pushed against | Paused time saved |
| --- | --- | --- | --- |
| Plan match under 80° (until 2026-12-05) | 14 | 1 | 8 s |
| Plan match at any angle | 208 | 63 | 762 s |
| Plan match under 120° (kept) | 70 | 20 (median 0.03 s, max 0.93 s) | 151 s |
| Helping the plan does not pause | 136 not paused, 53 of them to the end | 11 (max 0.88 s) | |

With no angle limit, the resumes at 120–180° and above 180° were pushed
against in 18 of 46 and 34 of 105 cases, against 11 of 57 under 120°.

Above 85° the torque is kept in full until the frame the request goes off,
and drops to 0 in that frame. From 2026-10-03 to 2026-12-07 it was kept only
while the down rate limit could still bring it to 0 by that frame (about
0.35 s at full torque, then 0.55 s down), and before that it was a linear
ramp to 0 over 0.69 s.

### Lane changes and turns

What the planner adds to upstream's desire helper, and the replay of 12
drives, is in [Lane change](../params/README.md#lane-change). Two things
came before it:

- Until 2026-09-27 two rules from a fork were in: a lane change was cancelled
  when the output stayed at 0.8 or more for 0.5 s, and the lane lines faded
  more slowly with speed (2.5 s at 60 km/h). The cancel fired at the moment
  the lanes held the car against the driver, and the driver had to hold the
  wheel for a long time, so both went back to upstream.
- The 45° that makes a blinker turn a turn: on the drives of 2026-10-14 and
  15 a lane change turned the wheel 29° at most, and the four junction turns
  that had started as lane changes went to 48° to 128°. On the left-turn exit
  of 2026-10-15 the torque was steady only because the mistaken lane-change
  desire happened to bend the path into the turn.

When a lane change starts, the lane lines leave the path over 0.2 s. Upstream
takes 0.5 s, and so did edgepilot until 2026-12-28: the request went on holding
the old lane while the driver pushed. 392 lane changes on 38 drives that were
not used to choose it, replayed on the recorded wheel and driver:

| After the start of a lane change | 0.5 s | 0.2 s |
| --- | ---: | ---: |
| The request passes 0.3 m/s² toward the new lane | after 0.50 s | after 0.37 s |
| Torque sent against the driver in the first second, raw × s | 20.7 | 17.2 |
| Request against what the driver steered, first 0.8 s | 0.43 m/s² | 0.33 m/s² |

The model's lane-change probability ends a change only after its first 0.5 s:
without that, 12 of 323 ended within a second, because the model had not
answered the desire yet. How much shorter the driver's push gets has to be seen
on the road.

The push that starts a lane change is read against 150 (1.17 Nm at the
column, upstream's Hyundai `STEER_THRESHOLD`), apart from the driver-steering
threshold, which is 200 on this car. With 200 the driver torque was 235 at
the tick that started the lane change and peaked at 289 (medians of 490 lane
changes on 48 drives, 25.3 h), and pushes after a one-touch blinker at 45 to
68 km/h started nothing. The same drives replayed with a lower push
threshold on 2026-12-01; all 490 lane changes start at every value:

| Push threshold | Missed pushes that start | Starts over 0.5 s sooner | More starts before a junction turn | Starts with resting hands |
| ---: | ---: | ---: | ---: | ---: |
| 150 | 5 | 29 | 3 | 0 |
| 100 | 6 | 51 | 4 | 0 |
| 80 | 7 | 59 | 5 | 1 |
| 60 | 7 | 69 | 7 | 2 |

With 200, 24 lane changes already started just before a junction turn, which
the 45° rule ends. Lowering the shared threshold to 150 instead would have
raised the driver-steering decisions outside lane changes, which stop the
integrator, from 104 to 187 an hour.

The push is read at the model frame only. Upstream's filtered
`steeringPressed` (6 ticks) misses short taps (4 of 130 did not start). The
largest torque since the last frame would start 2 more of them, one just
before a junction turn, and 10 changes 0.35 to 1.9 s early on short spikes
over 150.

### Turn signal

The car's integrated gateway lights a turn signal on a diagnostic request,
answering on 0x778 (UDS `2F BC 15 03` left, `2F BC 16 03` right, in the
extended session `10 03` with no security access; `2F BC 15|16 00` gives the
lamp back; without a tester present every few seconds the session closes and
the lamp goes off). It answers only on the OBD port's CAN: on 2026-12-02,
parked, neither the gateway nor any other ECU answered diagnostic requests on
the Panda's bus 0, while the MDPS and the camera answered on their own buses.
So `obdd` sends them through a Bluetooth ELM327 in the OBD port
([The ELM327 link](board-setup.md#the-elm327-link)):

| Measured parked, 2026-12-02 | Value |
| --- | --- |
| a request through the ELM327 | 230 ms, 55 to 62 ms with the response count ` 1` |
| from the request to the lamp on `CGW1` | 0.27 s |
| a flash's off phase on `CGW1` | 0.55 s, against 0.5 s held |

Only a lane change from the web console asks for the lamp; one started with
the lever and a push leaves it to the driver. A lamp lit this way reads on
`CGW1` like the driver's blinker, switched on again after every gap, so such
a change takes any blinker on its side as its own (see
[Lane change](../params/README.md#lane-change)).
The gateway takes the request while moving: in all ten web lane changes of
2026-12-06 and 12-08, at 60 to 109 km/h, the lamp was on `CGW1` 0.14 to 0.23 s
after the request, with the lever untouched. A refusal (`7F 2F 22` would be the
usual answer) shows on the web console's lane-change card, and a web command
then starts without the lamp after 2 s.

### Interrupted inputs

While engaged, a lost Panda permission or plan pauses steering at once. In
33 routes from 2026-09-25 to 10-18 the short losses that should pass without
a disengagement never lasted more than 0.3 s, so the warning shows after
0.5 s (upstream also takes about 0.5 s of a missing service for a
`commIssue`) and the controller disengages after 3 s, the soft-disable time.

## Limits

- The closed-loop numbers depend on the simulated car
  ([Limits](closed-loop-replay.md#limits)); they rank alternatives better
  than they predict centimetres on the road.
- Every drive is one car on its usual roads. A constant that a new road
  proves wrong is changed with a new measurement, added here.

## Related

- [Parameters](../params/README.md): what each steering setting does, and
  the evidence that belongs to a setting
- [Closed-loop replay](closed-loop-replay.md): the replay most of these
  comparisons ran in, and the camera lever
- [Lane-line filter](lane-line-filter.md): the filter in front of the lane
  planner
- [K7 Panda port](k7-panda-port.md): the car's signals and the send gates
- [Source layout](source-layout.md): where the planner and the controller
  live
