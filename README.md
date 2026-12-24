<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/brand/edgepilot-lockup-dark.svg">
    <img src="docs/images/brand/edgepilot-lockup.svg" alt="edgepilot · MaixCAM2" height="72">
  </picture>
</h1>

<table>
  <tr>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-day.webp" width="100%" alt="Daytime drive in lane mode at about 60 km/h behind a lead car: the HUD shows the green lane-mode path, the lead's distance and the car a few centimetres from the lane centre as the road turns into a right-hand curve"><br><sub><b>Day</b>: about 60 km/h behind a lead car, from a straight into a 250 m right-hand curve</sub></td>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-night.webp" width="100%" alt="Night drive in lane mode at about 77 km/h: the HUD shows the green lane-mode path and the car within about 10 cm of the lane centre, under overpasses and into a right-hand curve"><br><sub><b>Night</b>: about 77 km/h under overpasses, from a straight into a 240 m right-hand curve</sub></td>
  </tr>
</table>

<p align="center">
  <strong>openpilot perception and lateral control, native on a Sipeed MaixCAM2 (AX630C)</strong><br>
  <sub>Recorded drives in lane mode. The HUD is redrawn from the logged states by the board's own renderer;
  the load card shows typical values.</sub>
</p>

| Board | Vehicle | Model | Control | Runtime |
| --- | --- | --- | --- | --- |
| Sipeed MaixCAM2 (AX630C, 1 GB) | KIA K7 YG HEV | Smoked Cheddar supercombo, Pulsar2 | lateral (LKAS torque) | C++17, one process per job |

edgepilot runs openpilot's driving model and lateral control on small embedded
boards. This `main` branch targets the MaixCAM2; the [`k230`](../../tree/k230)
branch keeps the earlier Kendryte K230 port.

> [!WARNING]
> This is experimental vehicle-control software. Keep Panda safety enabled, run
> in shadow mode first, and validate every change in a controlled environment
> before road use.

## On the road

More recorded drives, drawn the same way:

<table>
  <tr>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-lane-change.webp" width="100%" alt="Daytime lane change to the left at about 65 km/h: the HUD asks the driver to steer left to start, then shows changing lanes while the blue path moves over one lane"><br><sub><b>Lane change</b>: blinker, then a nudge on the wheel, at 65 km/h</sub></td>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-green-light.webp" width="100%" alt="Stopped behind a car at a red light with AUTO HOLD: the green-light alert appears when the light changes, and the car pulls away with steering active again"><br><sub><b>Green light</b>: departure alert after an AUTO HOLD stop</sub></td>
  </tr>
  <tr>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-tunnel.webp" width="100%" alt="Lane mode through an 80 m curve into a tunnel at 40 to 54 km/h, the green path following the lane from daylight into the tunnel lights"><br><sub><b>Tunnel</b>: an 80 m curve into a tunnel, 40-54 km/h</sub></td>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-rain.webp" width="100%" alt="Heavy rain on the windscreen at about 100 km/h behind a lead car, the green lane-mode path holding the lane through the spray"><br><sub><b>Rain</b>: heavy rain behind a lead car, about 100 km/h</sub></td>
  </tr>
  <tr>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-night-turn.webp" width="100%" alt="Right turn at a night intersection with the blinker on: the blue path bends around the corner and the car follows it"><br><sub><b>Night turn</b>: the blinker turns the plan into a right turn (32 m radius)</sub></td>
    <td width="50%" align="center" valign="top"><img src="docs/images/drive-mountain-curve.webp" width="100%" alt="Mountain road with tight curves at 53 to 64 km/h: the HUD shows take control when the turn needs more torque than allowed"><br><sub><b>Mountain curve</b>: 55 m curves at 53-64 km/h, with the take-control alert</sub></td>
  </tr>
</table>

## Highlights

- **supercombo on the NPU.** openpilot's Smoked Cheddar driving model, compiled
  with Pulsar2, runs on one AX630C NPU core in 19.6 ms a frame, inside the
  20 Hz budget ([Model pipeline](docs/model-pipeline.md)).
- **Hardware all the way to the model.** The GDC warps each camera frame
  straight from a CMM frame ring into the model views, and IVPS scales it onto
  the LCD. No process copies a whole frame on the CPU.
- **openpilot's lateral stack in C++.** Lane planner, lateral MPC (an in-tree
  solver instead of acados), torque controller, calibration, and the paramsd,
  torqued and lagd learners, with no openpilot checkout on the board. A small
  network trained on the car's own drives adds the torque feed-forward
  ([Lateral NN](docs/lateral-nn.md)).
- **K7 YG HEV integration.** `LKAS11` and `MDPS12` at 100 Hz, `CLU11` at 50 Hz,
  the 60 kph MDPS speed helper, and short request cuts above 85° of wheel angle
  that keep the MDPS from faulting.
- **Vision cruise.** `SET-`/`RES+` pulses nudge the stock cruise setpoint to
  follow the vision lead; there is no longitudinal actuation.
- **Driving HUD.** Plan, lanes, lead and alerts over the camera preview on the
  640x480 LCD, at 20 Hz on a hardware overlay layer, with alert sounds on the
  board speaker.
- **Replay and tune.** Replay a recorded drive open- or closed-loop on the host,
  and change parameters live from a web editor.
- **Tested off the board.** 426 googletest cases run on macOS or Linux without
  the board or its SDK.

## How it works

### The pipeline

```mermaid
---
config:
  flowchart:
    wrappingWidth: 400
---
flowchart TB
    cam(["camera<br>OS04D10"]) --> camerad["camerad<br>ISP, 20 Hz"]
    camerad --> ring[("frame ring<br>8 CMM slots")]
    ring -- GDC --> modeld["modeld<br>supercombo on the NPU"]
    ring -- IVPS --> overlayd["overlayd<br>LCD video and HUD"]
    ring -- "IVPS, VENC" --> recordd["recordd<br>H.264, event log"]
    modeld --> controlsd["controlsd, 100 Hz<br>planner, MPC, torque"]
    modeld -- "frame it used" --> recordd
    imu(["board IMU"]) --> imud["imud"]
    imud --> locationd["locationd<br>pose, steering lag"]
    locationd --> controlsd
    controlsd <-- "CAN, sendcan" --> pandad["pandad"]
    pandad <-- USB --> panda(["Panda"])
    panda <-- CAN --> car(["K7 HEV"])
    controlsd -- "turn signal" --> obdd["obdd<br>Bluetooth"]
    obdd -- ELM327 --> car
    classDef pixel fill:#e7f5f4,stroke:#1f9e9a,color:#1f2328
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    class cam,camerad,ring,overlayd pixel
    class modeld,controlsd,locationd compute
    class recordd,imud,pandad,imu,obdd proc
    class panda,car external
    linkStyle 0,1,2,3,4 stroke:#1f9e9a,stroke-width:2px
    linkStyle 11,12,14 stroke:#f0883e,stroke-width:2px
```

Teal lines carry camera pixels through hardware buffers, black lines carry
states through `/dev/shm`, and orange lines leave the board (USB, CAN, and
Bluetooth to an ELM327 in the OBD port).

Each process does one job, as in openpilot, but without Cap'n Proto/cereal. The
CPU reads only small pieces of a frame, such as the model views and the box
around the lead that [lead flow](docs/lead-flow.md) tracks. Not drawn above:

- `manager.py` starts and supervises the processes, and
  `scripts/install_autostart.sh` runs it at boot in place of the stock launcher.
- The web console (`scripts/web_console/`) serves the tuning UI.
- `gpsd` reads the GPS module for the log and the HUD, and sets the board's
  clock from it ([GPS](docs/gps.md)).

See [Runtime](docs/runtime.md) for each process.

### One frame, end to end

Measured on the board by day (night capture takes about 43 ms). A frame
arrives every 50 ms, and `controlsd` uses the newest model output on its next
10 ms tick:

```mermaid
---
config:
  gantt:
    useWidth: 820
    fontSize: 13
    sectionFontSize: 13
    barHeight: 24
---
gantt
    dateFormat x
    axisFormat %-L ms
    tickInterval 10millisecond
    todayMarker off
    section One frame
    capture + ISP into the frame ring, about 24 ms :0, 24ms
    modeld frame (GDC warp, inputs, NPU 16.9 ms, outputs), 19.6 ms :24, 20ms
    model output, about 44 ms :milestone, 44, 0ms
    wait for the next controlsd tick, up to 10 ms :44, 10ms
    steering command, within 54 ms :milestone, 54, 0ms
```

### Lateral control

`controlsd` runs at 100 Hz; the learners refine the car model while driving:

```mermaid
---
config:
  flowchart:
    wrappingWidth: 400
---
flowchart TB
    model["supercombo<br>plan, lanes, lead"] --> lane["lane mode<br>lane-centre path + MPC"]
    model --> laneless["laneless mode<br>curvature from the plan"]
    lane --> desired["desired curvature<br>jerk-limited, lag-compensated"]
    laneless --> desired
    desired --> torque["torque controller<br>openpilot torque model,<br>learned feed-forward"]
    learners["learners<br>paramsd, torqued, lagd"] -.-> torque
    torque --> limits["Hyundai limits<br>rate, override, 85° cuts"]
    limits -- "LKAS11, MDPS12, CLU11" --> safety["Panda safety<br>hyundaiCommunity"]
    safety --> mdps(["MDPS"])
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    classDef safety fill:#eaf7ee,stroke:#2da44e,color:#1f2328
    class model,lane,laneless,desired,torque compute
    class learners proc
    class limits,safety safety
    class mdps external
```

One engaged minute at 41-66 km/h (2026-10-05): the car's measured curvature
(orange) follows the requested curvature (blue) with a correlation of 0.98, and
the driver steered 1.5% of the time:

```mermaid
---
config:
  xyChart:
    height: 300
  themeVariables:
    xyChart:
      plotColorPalette: "#2f81f7, #f0883e"
---
xychart-beta
    x-axis "time (s)" 0 --> 60
    y-axis "curvature (1/km)" -5 --> 25
    line [-0.4, -0.3, -0.6, -0.8, -0.8, -1.2, -1.5, -1.5, -1.3, -1.6, -1.9, -2.4, -2.3, -2.2, -2.2, -2.5, -2.6, -2.9, -2.8, -2.7, -2.6, -2.5, -2.2, -2.0, -2.7, -2.6, -2.9, -2.9, -3.1, -3.2, -2.9, -2.5, -1.7, -1.8, -1.9, -2.2, -3.0, -3.0, -3.1, -2.3, -2.0, -2.2, -2.6, -2.8, -2.8, -2.8, -3.0, -2.8, -2.4, -2.2, -2.0, -2.4, -2.2, -2.2, -2.6, -2.7, -2.5, -2.3, -2.6, -2.0, -2.4, -2.4, -2.4, -1.4, -0.7, -0.2, -0.0, -0.6, -0.4, -0.6, -1.1, -1.6, -1.5, -2.0, -2.2, -1.9, -1.8, -1.3, -0.7, -0.1, 0.4, 1.0, 2.5, 4.5, 7.6, 11.5, 13.1, 16.1, 15.3, 15.5, 15.8, 15.4, 15.7, 16.1, 15.2, 12.0, 13.8, 17.9, 18.3, 20.4, 18.0, 13.2, 8.1, 5.5, 4.2, 3.1, 2.0, 0.9, 0.1, 0.3, 0.3, 0.4, 0.2, 0.3, 0.1, -0.4, -0.8, -1.6, -2.3, -2.7, -2.2]
    line [-0.3, -0.5, -0.6, -0.6, -0.7, -0.9, -1.3, -1.5, -1.4, -1.5, -1.6, -2.1, -2.3, -2.3, -2.1, -2.3, -2.5, -2.5, -2.6, -2.7, -2.7, -2.7, -2.4, -2.2, -2.2, -2.2, -2.4, -2.7, -2.7, -3.0, -3.3, -2.6, -2.4, -1.6, -2.0, -2.0, -2.4, -2.9, -3.0, -2.9, -2.4, -2.0, -2.3, -2.6, -2.7, -2.6, -2.6, -2.9, -2.6, -2.2, -1.9, -2.1, -2.4, -2.4, -2.3, -2.5, -2.6, -2.5, -2.2, -2.2, -2.0, -2.3, -2.2, -1.9, -1.2, -0.2, 0.2, -0.3, -0.3, -0.3, -0.7, -1.1, -1.2, -1.4, -1.9, -2.0, -1.9, -1.7, -1.2, -0.7, 0.2, 0.6, 1.1, 3.4, 4.5, 8.9, 10.7, 13.7, 14.7, 15.1, 15.1, 15.0, 15.1, 15.1, 15.0, 13.8, 12.4, 12.4, 20.3, 22.3, 19.9, 19.4, 13.4, 5.8, 5.4, 4.3, 3.1, 2.0, 0.6, 0.2, 0.2, 0.4, 0.3, 0.2, 0.5, 0.2, -0.4, -0.9, -1.6, -2.3, -2.4]
```

### What it costs the board

CPU per process with the full pipeline at 20 Hz (60 s windows, 2026-10-07):
41% of one core in all, about a fifth of the two-core AX630C. `camerad` is
mostly the ISP's 3A thread, and the NPU runs the model for `modeld`:

```mermaid
---
config:
  xyChart:
    height: 340
    chartOrientation: horizontal
  themeVariables:
    xyChart:
      plotColorPalette: "#1f9e9a"
---
xychart-beta
    x-axis ["overlayd", "camerad", "modeld", "locationd", "controlsd", "imud", "web_console", "recordd", "pandad", "manager.py"]
    y-axis "CPU, % of one core" 0 --> 16
    bar [14.9, 11, 8.2, 2, 1.6, 1.3, 0.7, 0.5, 0.5, 0.3]
```

## The HUD

These states are rendered off-line by [`hud_snapshot`](diagnostics/README.md)
with the renderer `overlayd` runs on the board:

<table>
  <tr>
    <td width="33%" align="center" valign="top"><img src="docs/images/hud/drive.jpg" width="240" alt="Engaged"><br><sub><b>Engaged</b>: path, lead distance and closing speed, lane position</sub></td>
    <td width="33%" align="center" valign="top"><img src="docs/images/hud/lane-change.jpg" width="240" alt="Lane change"><br><sub><b>Lane change</b>: blinker on, steer to start once safe</sub></td>
    <td width="33%" align="center" valign="top"><img src="docs/images/hud/depart.jpg" width="240" alt="Green light"><br><sub><b>Green light</b>: departure alert while held at a stop</sub></td>
  </tr>
  <tr>
    <td width="33%" align="center" valign="top"><img src="docs/images/hud/saturated.jpg" width="240" alt="Take control"><br><sub><b>Take control</b>: the turn needs more torque than allowed</sub></td>
    <td width="33%" align="center" valign="top"><img src="docs/images/hud/paused.jpg" width="240" alt="Steering paused"><br><sub><b>Steering paused</b>: the driver turned the wheel past 85° off the plan; resumes on the plan or below 15°</sub></td>
    <td width="33%" align="center" valign="top"><img src="docs/images/hud/fault.jpg" width="240" alt="Steering fault"><br><sub><b>Steering fault</b>: the MDPS reports a fault</sub></td>
  </tr>
</table>

On the screen, tap the status pill for the network card (a long press turns
recording on or off) and the left column for a diagnostic card.

## Safety model

Every layer must agree before steering torque reaches the car:

```mermaid
---
config:
  flowchart:
    wrappingWidth: 400
---
flowchart TB
    gates["1 · controlsd gates<br>model, MPC, CAN, gear,<br>seatbelt, driver SET"] --> limits["2 · controller limits<br>curvature, jerk, torque rate,<br>85° request cuts"]
    limits --> tx["3 · EDGEPILOT_PANDA_TX<br>final transmit switch,<br>0 = shadow mode"]
    tx --> panda["4 · Panda safety<br>hyundaiCommunity,<br>never bypassed"]
    panda --> mdps(["MDPS"])
    classDef safety fill:#eaf7ee,stroke:#2da44e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    class gates,limits,tx,panda safety
    class mdps external
```

1. **`controlsd` gates** require a fresh model, a valid MPC solution, fresh
   vehicle state, the right gear, a fastened seatbelt, and an explicit driver
   SET press. A failing gate shows its reason on the HUD.
2. **Controller limits** cap the curvature at openpilot's `0.2 1/m` with a jerk
   limit, rate-limit the torque, and above 85° of wheel angle cut the steer
   request for 120 ms after each 0.88 s, before the MDPS's fault timer runs out.
3. **`EDGEPILOT_PANDA_TX`** is the final transmit switch; the controller never
   transmits on its own. On the MaixCAM2 the manager starts `pandad` only
   with `EDGEPILOT_ENABLE_PANDA=1`. `obdd`'s turn-signal requests take the OBD
   port instead and carry no steering.
4. **Panda safety firmware** (`hyundaiCommunity`) enforces the Hyundai torque,
   rate, and driver-override limits and is never bypassed.

## Hardware

The Panda joins the board to three of the car's CAN buses; TX lists the frames
edgepilot sends on each:

```mermaid
---
config:
  flowchart:
    wrappingWidth: 400
---
flowchart TB
    subgraph board["Sipeed MaixCAM2"]
        soc["AX630C<br>2x A53, NPU, 1 GB"]
        io["camera, 640x480 LCD,<br>speaker"]
    end
    board -- "USB-C, host mode" --> panda(["comma Panda"])
    panda -- "bus 0<br>TX LKAS11, CLU11 cruise buttons" --> pt["powertrain<br>cluster, brake, gear"]
    panda -- "bus 1<br>TX LKAS11, CLU11" --> mdps["MDPS<br>and SAS"]
    panda -- "bus 2<br>TX MDPS12" --> cam["stock LKAS<br>camera"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    classDef group fill:#ffffff,stroke:#d1d9e0,color:#59636e
    class board group
    class soc compute
    class io proc
    class panda,pt,mdps,cam external
```

- Sipeed MaixCAM2 (AX630C: 2x Cortex-A53 + NPU, 1 GB), with its stock
  `ov_os04d10` camera and 640x480 LCD, on the stock image (Ubuntu 22.04 arm64,
  AX runtime in `/opt/lib`, `libmaixcam_lib` 1.2.5)
- a comma Panda on the USB-C port (the manager switches it to host mode)
- a KIA K7 YG HEV
- optional: a Bluetooth ELM327 in the OBD port for the turn signal
  ([The ELM327 link](docs/board-setup.md#the-elm327-link)), and an ATGM336H
  GPS module on the front header's UART2 for position logging and the board
  clock ([GPS](docs/gps.md))

The MaixCAM2 has a single USB-C port, so a Panda setup needs power from another
source.

## Getting started

1. **Prepare the board.** Flash the stock image to the microSD card, put the
   Wi-Fi settings on its boot partition before the first boot, and install
   your SSH key: see [Board setup](docs/board-setup.md).
2. **Build.** Fetch the SDK and the board libraries once, then build in an
   arm64 Ubuntu 22.04 container
   ([details](docs/build-and-deploy.md)). The scripts that reach the board take
   its address from `EDGEPILOT_BOARD` (or their first argument):

   ```sh
   export EDGEPILOT_BOARD=root@<board-ip>
   scripts/fetch_maixcam2_sdk.sh
   tools/docker_ax630/build.sh          # -> build-ax630/bin
   ```

3. **Upload.** The model (`models/supercombo.axmodel`,
   [Model package](models/README.md)) is in the repository and is sent only
   when it changed:

   ```sh
   scripts/upload_to_board.sh
   scripts/install_autostart.sh   # also sets maix_npu_ai_isp=1
   ```

4. **Run.** On the board:

   ```sh
   python3 /root/edgepilot/manager.py
   ```

   The manager stops the stock launcher first. Tune parameters at
   `http://<board-ip>:8080`.
5. **Shadow run first.** Verify Panda RX, safety mode, and counters with TX off
   before enabling it; the gates are listed in
   [K7 Panda port](docs/k7-panda-port.md).

## Development

```sh
./scripts/run_host_tests.sh    # build and run every host test through ctest
```

[Host tests](tests/README.md) says what each test covers and how to add one. To
try a control change before driving it, replay a drive
[closed-loop](docs/closed-loop-replay.md) on the host, or
[rehearse](docs/rehearsal.md) it through the whole runtime on the board.

## Repository layout

```text
src/            runtime code, one folder per subsystem (docs/source-layout.md)
platform/       MaixCAM2 camera (VI), display (VO), CMM, GDC, IVE flow, touch, VDEC, VENC wrappers
params/         runtime parameters, hot-reloaded by the processes
models/         the axmodel, its manifest, and the lateral NN models
firmware/       the Panda firmware (firmware/panda)
tests/          host unit tests and the Python checks
diagnostics/    replay, dataset, and HUD tools
scripts/        SDK fetch, deploy, host tests, board-side Python
tools/          build container, route readers, model, HUD, rehearsal, and doc tools
docs/           documentation (index in docs/README.md) and the README pictures
```

## Documentation

The [documentation index](docs/README.md) maps each part of the system to the
document that covers it and gives a reading order.

- **Get started:** [Board setup](docs/board-setup.md) · [Build and deploy](docs/build-and-deploy.md) ·
  [Boot time](docs/boot-time.md) · [Rehearsal](docs/rehearsal.md)
- **How it works:** [Runtime](docs/runtime.md) · [Model pipeline](docs/model-pipeline.md) ·
  [HUD](docs/hud.md) · [Recording](docs/recording.md) · [GPS](docs/gps.md) ·
  [Source layout](docs/source-layout.md)
- **Operate and tune:** [Runtime options](docs/runtime-options.md) · [Parameters](params/README.md) ·
  [Diagnostics](docs/diagnostics.md) · [Verification](docs/verification.md)
- **Design notes:** [K7 Panda port](docs/k7-panda-port.md) · [Departure alerts](docs/departure-alerts.md) ·
  [Lateral control](docs/lateral-control.md) · [Closed-loop replay](docs/closed-loop-replay.md) ·
  [Flow calibration](docs/flow-calibration.md) ·
  [Lead flow](docs/lead-flow.md) · [Lane-line filter](docs/lane-line-filter.md) ·
  [Lateral NN](docs/lateral-nn.md)
- **Code and tools:** [Style guide](docs/style-guide.md) · [Host tests](tests/README.md) ·
  [Diagnostic tools](diagnostics/README.md) · [Scripts](scripts/README.md) ·
  [Model tools](tools/model/README.md) · [Model package](models/README.md) ·
  [Panda firmware](firmware/panda/README.md)

## Acknowledgements

- [openpilot](https://github.com/commaai/openpilot) by comma.ai: the supercombo
  model, and the planner, MPC, calibration, and parameter estimators this
  runtime ports
- [panda](https://github.com/commaai/panda) by comma.ai: the CAN interface, and
  the firmware in `firmware/panda` (MIT), by way of crwusiz's openpilot import
- [MaixCDK](https://github.com/sipeed/MaixCDK) by Sipeed: the MaixCAM2 MSP SDK
  and `libmaixcam_lib` headers
- Pulsar2 by Axera: the AX630C NPU compiler
