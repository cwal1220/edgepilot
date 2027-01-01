# HUD

[← Documentation](README.md)

`overlayd` drives the board's 2.4-inch LCD: the camera picture on one hardware
layer and the HUD, drawn by the CPU, on another. This document covers how the
two layers are made, when the HUD redraws, what it shows, and how touch, the
backlight and the alert sounds work.

The camera layer comes straight from the frame ring through IVPS; the HUD layer
is drawn from the shared-memory states:

```mermaid
flowchart TB
    ring["frame ring slot<br>NV12 1280x720"] -- IVPS --> video["VO video layer 0<br>centre 4:3 at 640x480"]
    shm["shared-memory states<br>model, control, panda, ..."] --> state["HUD state"]
    touch(["touchscreen"]) --> state
    state --> renderer["CPU renderer<br>portrait BGRA buffer"]
    renderer -- "changed tiles" --> fb0["graphic layer fb0"]
    video --> lcd(["LCD 480x640"])
    fb0 --> lcd
    state --> policy["alert policy"]
    policy --> speaker(["board speaker"])
    classDef pixel fill:#e7f5f4,stroke:#1f9e9a,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class ring,video,fb0,lcd pixel
    class shm,state,renderer,policy,touch,speaker proc
```

## Two layers

The hardware composes the two layers for the 480x640 portrait panel.

- **Layer 0 is the camera.** IVPS reads the newest ring slot, crops the centre
  4:3 (960x720 of 1280x720), and scales it to 640x480, so the preview is not
  stretched. A frame overwritten during the read is dropped. The VO pipeline
  turns the picture 90° for the portrait panel and applies the board's
  `disp_flip`/`disp_mirror`. The video layer is updated on every camera frame.
- **The graphic layer (`/dev/fb0`) is the HUD.** It is straight-alpha BGRA,
  drawn by the CPU renderer in the panel's portrait orientation into a cached
  buffer. There is no rotation pass: IVPS TDP rotation smears 32-bit BGRA
  edges (it spread G, R and A into the neighbouring pixels, which gave the path
  stepped edges and a bright rim). Only the 16 px tiles drawn this frame or
  last frame are cleared and copied into the visible fb0 page.

The renderer draws in 640x480 screen coordinates and the canvas transposes them
into the portrait buffer, in the orientation of this board's `disp_flip=1`,
`disp_mirror=0` (the touchscreen mapping assumes the same). Lanes and path are
anti-aliased.

## Redraw timing

The HUD is redrawn as soon as a new model output arrives, which gives 20 Hz,
and otherwise 100 ms after the last draw:

```mermaid
flowchart LR
    model["new model output<br>20 Hz"] -- "draw now" --> draw["draw the HUD"]
    floor["100 ms since<br>the last draw"] -- "draw now" --> draw
    state["control, panda, manager,<br>record, learner, localization,<br>taps, turn-signal step"] -. "shown at<br>the next draw" .-> draw
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef pixel fill:#e7f5f4,stroke:#1f9e9a,color:#1f2328
    class model,floor,state proc
    class draw pixel
```

- `overlayd`'s loop waits up to 5 ms for the next model output, so an output
  is drawn as soon as it is read. Drawing on a fixed 45 ms clock instead
  showed each output about 25 ms late on average (up to about 50 ms), because
  controlsd's 100 Hz state kept a redraw always pending.
- The other states, taps and the turn-signal step are read on every loop and
  show at the next draw. The 100 ms floor keeps the speed, alerts and cards
  moving when the model stops.
- With `EDGEPILOT_PROFILE=1` the status line's `lag=` is the mean time from a
  model output to the start of the draw that shows it.
- The turn-signal animation has its own 50 ms clock, counted from when the
  blinker changed, so it does not depend on how often the HUD redraws.
- A state older than 2 s counts as stale, and its values are zeroed: the speed
  shows 0, the set speed and gear cards show `-`, and the corner cards show
  `--`.

## What the HUD shows

The engaged HUD, from the off-line renderer (`hud_snapshot`, see
[HUD snapshots](diagnostics.md#hud-snapshots)):

<p align="center"><img src="images/hud/drive.jpg" width="480" alt="Engaged HUD: speed, set speed, gear and mode at the top, the path, the lead chevron and the lane-position marker on the road, board state, learned values, TPMS and calibration cards in the corners, and the torque bar at the bottom"></p>

| Where | What |
| --- | --- |
| Edge | border in the steering state colour |
| Top centre | speed with the turn-signal chevrons, `AUTO HOLD` under it |
| Top left | set speed and gear cards, steering mode chip, manoeuvre chip |
| Top right | status pill, network and GPS cards, chips that apply, green-light wait icon |
| Road | road edges, lane lines, path, vision lead, lane-position marker |
| Left, low | board state card above the TPMS card |
| Right, low | learned values card above the camera calibration card |
| Bottom centre | alert card above the steering torque bar |

### Steering state colour

The border and the mode chip's dot take the steering state colour:

| Colour | When |
| --- | --- |
| Red | steering fault, Panda fault, or disengaging in 3 s |
| Amber | waiting for services: a process is down or there is no fresh model |
| Green | steering in Lane mode |
| Blue | steering in Laneless or Action mode |
| Grey | engaged but not steering, including the large-angle pause |
| None | not engaged |

The mode chip reads `LANE`, `LANELESS` or `ACTION` while control is active,
`READY` or `OFF` when not engaged, and the reason when engaged but blocked.

### Top of the screen

- **Speed** in the centre, with yellow turn-signal chevrons beside it (three
  light in turn; both sides for the hazard lights).
- **`AUTO HOLD`**, a large green badge under the speed while the car holds the
  brake.
- **Set speed card** (`MAX`) at the top left: the driver's set speed, grey while
  the stock cruise is not engaged, with the vision cruise speed as an amber
  `SET` when it is lower.
- **Gear card** beside it (`R` in amber, `P` and `N` dim).
- **Steering mode chip** below them, with a manoeuvre chip below it while
  steering (`CHANGING LANES`, with an arrow to the side).
- **Status pill** at the top right: a red `REC` while `recordd` writes a route,
  an OBD-II connector for the ELM327 in the OBD port (see
  [The ELM327 link](board-setup.md#the-elm327-link)), a GPS satellite (see
  [GPS](gps.md#hud)) and a Wi-Fi fan lit by signal. Each of the three turns
  grey with a slash through it when its link is down: no ELM327 Bluetooth tty
  `/dev/rfcomm0` (checked every second), no GPS data for 3 s, or no `wlan` link
  associated with an AP (the USB link does not count). The satellite stays
  white with a slash while the module sends data but has no fix.
- **Chips** below the pill only when they apply: `PANDA` (not connected or not
  healthy), `STORAGE FULL` (SD reserve exhausted), `SD CARD SLOW` (recording
  stopped because the tmpfs staging filled), and a lead that only the car's
  SCC radar sees (`LEAD` and its distance). The K7 has no SCC radar, so that
  chip never shows on it.
- **Green-light wait** as a traffic-light icon (red lamp lit) while the
  green-light alert is armed
  ([Departure alerts](departure-alerts.md#green-light)).

### Road scene

- Road edges (red) and lane lines (wider and brighter the surer the model is)
  are drawn in Lane mode only. The path is drawn in every mode.
- Lanes and path fade with distance, out to the end of the plan (10-100 m).
- The path is translucent white when not engaged, grey when engaged but not
  steering, and green (Lane) or blue (Laneless, Action) while steering, turning
  amber as the steering output nears the controller's limit
  (`steer_torque_max`).
- The vision lead is a chevron that turns from white to amber, then red, the
  closer it is within 40 m and the faster it closes in. Its label is the
  distance, and the closing speed when it closes in by 3 km/h or more.
- A **lane-position marker** lies across the ego lane about 7 m ahead: ticks at
  both lane lines, the lane centre above the line and the car below it at true
  scale, and the offset in cm. It shows only when both ego lines are sure, and
  the offset is smoothed over about 0.5 s.

### Corner cards

TPMS and camera calibration cards sit in the bottom corners, with a pair of
cards above them:

| Card | Shows | Colours |
| --- | --- | --- |
| Board state (`SYSTEM`), above TPMS | CPU temperature, CPU, RAM, disk | amber from 70 °C or 90% (disk also when recording stopped for space), temperature red from 80 °C |
| `TPMS`, bottom left | the four tyre pressures in the car's unit (psi or bar) | amber below 32 psi (2.2 bar), red above 45 psi (2.8 bar), header red on the car's TPMS warning |
| Learned values (`LEARNED`), above calibration | steer ratio, angle offset, lateral-acceleration torque factor, steering delay | white while control uses the learned value, dim while it still uses the parameter |
| Camera calibration (`CAL`), bottom right | roll, pitch and yaw of the warp; `OK`, `FLOW`, `INVALID` or the progress (titled `RECAL` while recalibrating) | amber while calibrating, red when invalid |

### Steering torque bar

The torque bar along the bottom edge shows while engaged. It is openpilot's
mici UI torque bar: the sent torque / 384 fills from the centre toward the
turn, white, turning amber above 75% of the controller's limit
(`steer_torque_max`, 280 on this car, `params/README.md`). So here a
full-force turn fills just under 75% of the bar, all amber. The driver's
torque is on the same scale as a light-blue tick.

### Alert card

The alert card sits above the torque bar. It shows one alert at a time, the
first that applies in this order:

| Title | Detail | Bar | When |
| --- | --- | --- | --- |
| `UNABLE TO ENGAGE` | the reason | amber | for 3 s after an engage is refused, or until one succeeds |
| `TAKE CONTROL` | the reason | red | disengaging in 3 s |
| `STEERING FAULT` | model, car and Panda links | red | the MDPS reports a fault |
| `PANDA FAULT` | model, car and Panda links | red | the Panda reports a fault |
| `STEERING PAUSED` | when steering resumes | amber | the driver took over a turn past 85° |
| `TAKE CONTROL` | turn exceeds steering limit | amber | the curve needs more torque than allowed |
| `WAITING FOR SERVICES` | model, car and Panda links | amber | a process is down or the model is not fresh |
| `LANE CHANGE` | steer to start once safe | white | asks for the nudge that starts a lane change |
| `LEAD VEHICLE MOVING` | check the road and proceed | green | departure alert |
| `GREEN LIGHT` | check the road and proceed | green | departure alert |

`STEERING PAUSED` says the driver took over a turn past 85°, turning the
wheel away from the plan. Steering resumes when the driver lets go below 15°,
or once the wheel has followed the planned curve for 1 s below 120°, past 85°
too, as on a ramp the driver holds. A driver turning further the way the
plan wants does not pause it.

**Refusing an engage.** Right after `SET` the Panda reports `not ready` or
`controls off` until its next health reply, which is normal, so for these two
the refusal waits up to 1 s. A condition that would also end steering while
engaged (calibration, MDPS fault, paramsd) refuses at once and names itself,
also while the car stands.

**Taking control.** The red `TAKE CONTROL` comes on when steering will end, and
plays the `unable` tone once:

- **`CALIBRATING / RECALIBRATING / CALIB INVALID`.** The camera calibration is
  not complete, after a mount change for example. Steering goes on for 3 s and
  then disengages, unless the calibration completes before (openpilot's soft
  disable). The 3 s keep counting through a stop.
- **`STEER UNAVAILABLE`.** The MDPS reported a fault while the driver had not
  been steering for at least 1.5 s. Steering rests meanwhile and disengages if
  the fault does not clear within 3 s. A fault while the driver steers or the
  car stands shows only `STEERING FAULT`.
- **`MODEL LOST / CAR STALE / PLAN STALE / PLAN INVALID / PANDA CTRL OFF`.** An
  input stopped. Steering rests at once and resumes when it is back; the warning
  shows after 0.5 s (gaps up to 0.3 s are normal), and control disengages after
  3 s.

The amber one, `Turn exceeds steering limit`, needs all of these: at least
36 km/h; for more than 0.4 s the target curvature cut by the 3.0 m/s² limit or
the output at `steer_torque_max`; a target above 1 m/s² and at least 1.2 times
the actual lateral acceleration; and no hand on the wheel in the last 2 s.

The card grows with its text up to the gap between the bottom corner cards,
344 px, so a title or detail may be at most 288 px wide. `gtest_hud_canvas`
measures every alert text against that; the driver-held `STEERING PAUSED`
detail was 354 px and ran out of the card.

<table>
  <tr>
    <td width="33%" align="center" valign="top"><img src="images/hud/lane-change.jpg" width="240" alt="Lane change alert"><br><sub><code>LANE CHANGE</code>: blinker on</sub></td>
    <td width="33%" align="center" valign="top"><img src="images/hud/depart.jpg" width="240" alt="Green light alert"><br><sub><code>GREEN LIGHT</code> while held at a stop</sub></td>
    <td width="33%" align="center" valign="top"><img src="images/hud/saturated.jpg" width="240" alt="Take control alert"><br><sub><code>TAKE CONTROL</code>: steering limit</sub></td>
  </tr>
  <tr>
    <td width="33%" align="center" valign="top"><img src="images/hud/paused.jpg" width="240" alt="Steering paused alert"><br><sub><code>STEERING PAUSED</code>: grey border</sub></td>
    <td width="33%" align="center" valign="top"><img src="images/hud/fault.jpg" width="240" alt="Steering fault alert"><br><sub><code>STEERING FAULT</code>: red border</sub></td>
    <td width="33%"></td>
  </tr>
</table>

### Diagnostics card

A tap on the left column adds a card with what no other card shows:

- camera, model and HUD FPS
- steering torques
- paramsd stiffness and average offset
- torqued raw estimates and progress
- lagd's blocks

The learner lines are amber until they are valid.

## Touch

`overlayd` reads the touchscreen (`hyn_ts`, rotated clockwise 90° like
MaixCDK). Two gestures count, both on one spot (the finger stays within 40 px
of where it went down):

- a **tap**: let go within 0.6 s;
- a **long press**: hold for 1 s. It acts at 1 s, before the finger lifts, and
  that press is not also a tap.

A press that moves further, or that lets go between 0.6 and 1 s, does nothing.

| Gesture on | Action |
| --- | --- |
| tap on the status pill | opens a network card for 10 s (SSID, IPv4, interface, signal, or `Not connected`, plus the USB link's address) with a GPS card under it (fix and horizontal error, latitude and longitude, or `Searching` / `No data`); a second tap closes them |
| long press on the status pill | turns recording on or off: flips `enabled` in `params/recording.json`, the file the web console's recording switch writes, and `recordd` follows it within 250 ms. The red `REC` in the pill appears or goes within about a second; if the storage reserve is low, `STORAGE FULL` shows instead ([Recording](recording.md)) |
| tap on the left column (set speed and gear cards, chips, board state card) | shows or hides the diagnostics card, which is off when `overlayd` starts |
| tap anywhere else | closes the network and GPS cards |
| long press anywhere else | nothing |

Every gesture is logged: `overlayd: tap x=... y=... <action>` and
`overlayd: long press x=... y=... <action>` (`recording on`, `recording off`,
`recording toggle failed: <reason>` or `none`).

## Backlight

`overlayd` is the only process that sets the backlight
(`/sys/class/pwm/pwmchip0/pwm3`). It turns it on at start, because the MaixCDK
display leaves it at 0 when it closes, at the level in `/boot/configs`
(`maix_backlight_value`). Right after, it applies `enabled` and
`brightness_percent` from `params/display.json`, and again within 1 s of each
change. The duty is the 100 µs period x the brightness x `disp_max_backlight`
from `/boot/board`. A restart of `overlayd`, which follows every `camerad`
restart, therefore keeps the chosen level, and a screen turned off at night
stays off.

## Alert sounds

`overlayd` plays the alert sounds, short bell-like tones
(`src/hud/alert_tones.cc`), on the board speaker. It also shows departure
alerts and engage refusals on screen, and writes every alert as an
`overlayd: alert=...` log line.

At most one sound plays per loop, chosen in this order:

```mermaid
flowchart TB
    event{"new control<br>event?"} -- yes --> pick["refused, engage,<br>disengage or departure"]
    event -- no --> rise{"disengaging began, or<br>saturated in a new curve?"}
    rise -- yes --> take["take_control"]
    rise -- no --> avail{"just became<br>unavailable?"}
    avail -- yes --> unav["unavailable"]
    avail -- no --> lane{"lane change<br>just started?"}
    lane -- yes --> change["lane_change"]
    lane -- no --> none["no sound"]
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class event,pick,rise,take,avail,unav,lane,change,none proc
```

| Sound | Tone | When |
| --- | --- | --- |
| `unable` | the same note twice, then a fourth down | an engage is refused |
| `engage` | a fifth up | engaged |
| `disengage` | a fifth down | disengaged |
| `signal_changed` | three notes up | a departure alert |
| `take_control` | as `unable` | disengaging in 3 s, or the steering limit is reached (once per curve) |
| `unavailable` | a tritone, twice | control goes stale, the Panda drops out or faults, or the steering faults |
| `lane_change` | two light notes a third up, 3 dB quieter | a lane change starts: the driver's push or the web console's command was accepted |

- Control events come from `controlsd`'s event counters. The first snapshot
  after `overlayd` starts is a baseline, not an event, and a counter that goes
  down (a `controlsd` restart) sets a new baseline.
- The player has one waiting slot and a new sound cuts the one playing, so a
  loop picks one sound. Of several new control events only the first plays, in
  the order refused, engaged, disengaged, departure. `take_control` waits for
  the next loop and then cuts that sound off, because the warning matters more.
  `unavailable` is skipped, and so is `lane_change` when any other alert
  sounded in that loop or the second before.
- The steering limit sounds once per curve. Its flag can drop for 0.01 to
  0.3 s inside one curve (four sounds in 0.9 s on a ramp, 2026-12-08), so it
  sounds again only when the flag comes back after more than 2 s off. A
  deferred one plays only while the flag is still on, not after a
  `disengage`.
- `lane_change` plays on every lane change, so it is the short and quiet one:
  0.55 s to 30 dB down where the others take 0.8 to 1.0 s, on two notes (C6
  and E6) no other sound uses. It does not play while the blinker waits for
  the push, and not at the end. `lane_change_sound` in `params/display.json`
  (the web console's Device settings tab) turns this one sound off.
- A sound thread opens the playback device (`/dev/snd/pcmC0D1p`, through
  ALSA ioctls) when an alert fires and closes it as soon as the alert has
  played out (the last 60 ms in the ALSA buffer). An alert never starts a
  process, so neither the alert nor the loop stalls on the SD card. While the
  device is open the codec driver keeps the speaker amplifier on, and an
  amplifier that is on plays the supply noise of CPU and Wi-Fi load (a crackle
  while a video was copied over ssh on 2026-10-25, gone with the device
  closed, unchanged with 6 dB less analog gain). So the device stays closed
  between alerts. 0.15 s of silence goes first while the amplifier powers up,
  so the first note is not cut (with 80 or 120 ms it was clipped). A new
  alert cuts off the one playing.
- The volume is the web console's alert volume (`alert_volume_percent` in
  `params/display.json`); a change plays the engage tone once at the new
  volume.
- `pkill -USR1 -x overlayd` plays the next sound in turn (engage, disengage,
  unable, signal_changed, unavailable, lane_change), to check the speaker at
  the desk.

## Related

- [Runtime](runtime.md): the other processes and the topics `overlayd` reads
- [Departure alerts](departure-alerts.md): the lead-departure and green-light
  alerts at a stop
- [Diagnostics](diagnostics.md): rendering the HUD off-line with
  `hud_snapshot` and `hud_tools.py`
- [Runtime options](runtime-options.md): the web console's device settings
- [Flow calibration](flow-calibration.md): what `FLOW` on the calibration card
  means
