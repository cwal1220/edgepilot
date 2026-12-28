# Departure alerts

[← Documentation](README.md)

While the car waits at a stop in `D`, `controlsd` watches for two events: the
lead moving off, and the light turning green. It raises at most one alert per
stop, shown on the LCD for 3 s and sounded on the board speaker, whether or not
steering is engaged. The other alerts are in [HUD](hud.md#alert-card).

One stop, from standing still to the alert (`controls/departure_alert`):

```mermaid
stateDiagram-v2
    direction TB
    state "waiting for a stop" as idle
    state "stopped in D" as stopped
    state "lead armed" as lead
    state "green light armed<br>red light on the HUD" as green
    state "alert<br>3 s on the LCD" as alert
    state "done for this stop" as done
    [*] --> idle
    idle --> stopped: at most 0.1 m/s
    stopped --> lead: stood 1 s, then<br>a lead seen for 1 s
    stopped --> green: short plan for 1.5 s
    lead --> alert: lead departed
    green --> alert: green light
    alert --> done
    done --> [*]: not in D, gas,<br>or above 0.5 m/s
```

Leaving `D`, pressing the accelerator, moving above 0.5 m/s or a stale vehicle
state ends the stop from any state, not only from done. The lead and the green
light arm independently, so both can be armed at once; when both fire on the
same frame, the lead departure wins.

## Why

**No stop lines.** The deployed model (the openpilot master supercombo graph)
does not output `stop_lines`, so the signal wait cannot be read from a stop
line. Instead the alert takes "the model plans to stop here" as the sign of a
wait. What fires the alert does not use stop lines either: the model's path
opens beyond 10 m, or the model expects the driver to press the accelerator. So
a wrong arming alone does not sound the alert: the model must also see the road
open or expect the car to set off.

**No radar.** The car's radar input is not used. The lead comes from the model:

- distance: the model's lead x minus 1.52 m, the camera-to-radar reference
  distance (`kRadarToCameraDistanceM`);
- relative speed: the model's lead speed minus the ego speed;
- the lead counts only at a probability of 50% or more.

Vision distance is noisy, so the distance and the relative speed conditions
must hold together for 0.3 s before a departure counts. The alert reads the
model's lead directly rather than the lead track, which lags by about 0.35 s
([Lead flow](lead-flow.md#limits)): the alert must not be late, and at a stop
the model's lead is already steady.

**No cluster chime.** Two CAN paths to a chime in the instrument cluster were
tried on the car and neither worked ([Cluster chime test](#cluster-chime-test)),
so the alerts use the LCD and the board speaker.

## How

### The stop cycle

`DepartureAlertDetector::update` runs on every `controlsd` tick:

- **Stopped.** The car counts as stopped at 0.1 m/s or less, in `D`, with the
  accelerator released.
- **Reset.** Any of these ends the stop and readies the next stop cycle: the
  gear leaves `D`, the accelerator is pressed, the car moves above 0.5 m/s, or
  the vehicle state goes stale.
- **Creeping.** Between 0.1 and 0.5 m/s the stop time and both trackers start
  again, but the close-lead guard and whether this stop has already alerted
  are kept.
- **One alert.** A stop gives one event at most. The alert stays on the LCD
  for 3 s.

If both events are found on the same frame, the lead departure wins, since it
is the more specific reason.

### Lead departure

A vision lead counts at 1-30 m. Once the car has stood for 1 s and the lead has
been seen for 1 s, the lead tracker is armed. The lead has departed when, for
0.3 s:

- its distance is more than 0.5 m beyond the closest distance seen since it was
  first tracked, and
- its relative speed is above 0.5 m/s.

A vision lead that drops out for less than 0.5 s counts as still there. Before
that hold, a single missing frame restarted the arming, so the lead tracker was
almost never armed.

### Green light

While stopped, a short plan, one that reaches less than 5 m in 10 s, means the
model plans to stop here. After 1.5 s of that, the stop counts as a signal
wait: the green light tracker is armed and the HUD shows a red traffic light.
If the path opens beyond 10 m before then, the timing starts again.

Once armed, the green light comes in one of two ways:

- the path opens beyond 10 m for 0.3 s;
- the model's probability that the driver will be pressing the accelerator in
  2 s (meta `GAS_PRESS`) is 0.3 or more on two frames in a row.

The tracker arms with a lead in front too. When the lead pulls away the path
opens the same way, so the alert is still right.

Two exceptions keep the green light from firing early:

- **A standing lead within 15 m** (seen in the last 1 s). The alert waits
  until the path stays open for more than 1.5 s, or the lead really moves away
  (distance +0.5 m and relative speed above 0.5 m/s), after which the usual
  conditions apply. The gas probability is not used while the lead stands. The
  vision distance of a standing lead wobbles by up to 1 m while its relative
  speed stays below 0.12 m/s, so both are checked together.
- **A turn signal on.** While the driver waits with a blinker on, the gas
  probability is not used, and the alert comes when the path opens.

Which condition confirms the green light, once it is armed:

```mermaid
flowchart TB
    armed["green light armed"] --> close{"standing lead<br>within 15 m?"}
    close -- "yes, until it moves" --> long["plan open beyond 10 m<br>for 1.5 s"]
    close -- no --> blinker{"turn signal on?"}
    blinker -- yes --> open["plan open beyond 10 m<br>for 0.3 s"]
    blinker -- no --> either["plan open for 0.3 s<br>or gas probability<br>0.3 on two frames"]
    long --> alert["green light alert"]
    open --> alert
    either --> alert
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef safety fill:#eaf7ee,stroke:#2da44e,color:#1f2328
    class armed,alert compute
    class long,open,either safety
```

### On the LCD and the speaker

A departure alert shows on the alert card for 3 s, titled `LEAD VEHICLE MOVING`
or `GREEN LIGHT` ([HUD](hud.md#alert-card)). It plays the `signal_changed`
sound, three bright notes (B5 D6 G6), and leaves the log line
`overlayd: alert=signal_changed`. How `overlayd` picks and plays the sounds,
and what sets their volume, is in [HUD](hud.md#alert-sounds);
`alert_sound_preview` writes them to WAV files
([Diagnostics](diagnostics.md#alert-sounds)).

## Evidence

**Arm time.** The signal wait used to need 3 s of standing. On the car on
2026-10-04 that missed a light that turned green 2.7 s after the stop, so the
wait was cut to 1.5 s.

**Gas probability.** The drives of 2026-10-04 replayed with the fp32 model:

- At all eight green lights with no lead, the probability passed 0.3 within
  0.25 s of the green, including the two where the path never opened.
- During red lights it stayed below 0.21.
- The board's U16 model (the SmoothQuant build) passes 0.3 at six of the eight
  on the same input. At the other two, quantisation flips the model's decision
  to set off.
- With a lead standing in front it does not rise even at a green light; it
  rises when the lead moves.

**False alarms.** On 2026-10-05 the recordings up to that day (ten of them)
held two false alarms, which led to the two exceptions:

- Behind a car stopped 3 m ahead, the path opened for 0.3-0.5 s and closed
  again, and the alert sounded 23 s early. The standing lead's vision distance
  wobbled by up to 1 m, its relative speed stayed below 0.12 m/s.
- Waiting to turn left with the blinker on, the model saw the straight-ahead
  signal, the gas probability rose to 0.33, and the alert sounded 37 s early.

Replaying the recordings with the exceptions:

- The two false alarms became alerts 1.2-1.3 s before the car set off.
- Stops with no lead did not change.
- Eleven stops behind a lead lost their alert. In each of them the driver had
  already pressed the accelerator almost at the moment the lead set off.

### Cluster chime test

On 2026-07-30 the K7 answered neither `HDA_Chime` in `LFAHDA_MFC` (`0x485`) nor
`CF_Lkas_SysWarning` in `LKAS11` with a chime or anything on the cluster, in
gear `D` at a standstill, with no blocked or failed frame.

## Limits

- **Quantised model.** The board's U16 model misses the gas probability at two
  of eight green lights with no lead; there the alert waits for the path to
  open.
- **Driver first.** Behind a lead the alert waits for the lead to move, so a
  driver who presses the accelerator as the lead sets off ends the stop before
  any alert (eleven stops in the replay).
- **One per stop.** After an alert, no second departure alert comes until the
  stop cycle resets.

## Related

- [HUD](hud.md): the alert card, the alert sounds and the red traffic light on
  the LCD
- [Lead flow](lead-flow.md): the lead track the alert deliberately does not
  use
- [K7 Panda port](k7-panda-port.md): the K7's brake signals and the CGW1 body
  signals, among them the blinkers the alert reads
- [Runtime options](runtime-options.md): the web console's device settings
- [Parameters](../params/README.md): `alert_volume_percent` in
  `params/display.json`
- [Diagnostics](diagnostics.md): `alert_sound_preview`
