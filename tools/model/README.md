# Model tools

[← Documentation](../../docs/README.md)

Host scripts that read recorded routes and reproduce the device's model input
warp. Use them to summarise a drive, to compare the lanes with the stock
camera's, or to build model inputs from a recording.

Which tool reads which part of a route:

```mermaid
flowchart LR
    video["segments/NNN/<br>frames.bin, road.h264"]
    events["events/*.bin<br>ModelState, ControlState, CAN"]
    events --> bench["lane_benchmark.py"]
    events --> summary["drive_summary.py"]
    video --> bench
    bench --> card["scorecard and<br>scene frames"]
    summary --> drive["per-drive summary"]
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class video,events,bench,card,summary,drive proc
```

Both decode the route through `recording_reader.py`. The model itself is not
built here: the axmodel in [Model package](../../models/README.md) comes from
a separate model project, and that page lists what its build has to do for
this runtime.

## Host environment

```sh
python3 -m venv .model-venv
.model-venv/bin/pip install -r tools/model/requirements.txt
```

The requirements are `numpy`, `av` (the H.264 decoder behind
`recording_reader.py`) and `pillow` (for `tools/ui/hud_tools.py` compose);
nothing here needs a GPU or a compiler.

## Recording-driven helpers

`recording_reader.py` decodes a route and `model_warp.py` is a numpy model-input
warp: the matrices of `src/model/model_input_transform.cc` and the fixed-point
bilinear sampling of the CPU warp earlier builds carried (the board warps on the
GDC, within 1 LSB).

| File | What it does |
| --- | --- |
| `recording_reader.py` | the Python mirror of `src/recording/recording_format.h` and `src/common/ipc_messages.h` for the analysis tools |
| `lane_benchmark.py` | compares the model's ego lanes with the stock camera's (K7 `LKA14`) per drive, and draws both on the video frames where they disagree |
| `drive_summary.py` | summarises a drive: engagement, disengagements and their reasons, Laneless time, driver presses, pauses, lane changes, model timing, calibration, learned values, Panda counters |
| `model_warp.py` | the device warp in numpy, and the MaixCAM2 intrinsics in one place |

### `recording_reader.py`

It is checked against the C++ asserts by `tests/check_recording_reader.py`.
`iter_states` reads a route's event log one 60 s chunk at a time into NumPy
record arrays, and `RouteVideo` decodes one frame by `frame_id` from the
keyframe before it (`lane_benchmark.py` and `tools/ui/hud_tools.py`).
`scripts/web_console/` keeps its own standard-library copy of the layouts it
shows, checked by `tests/check_web_console.py`. ControlState's field at offset
56 is `cluster_speed_kph`, the cluster's display speed; `ego_speed_kph` is the
wheel speed the controller uses.

### `lane_benchmark.py`

```sh
python tools/model/lane_benchmark.py <route_dir> [<route_dir> ...] --out DIR [--scenes N] [--no-frames]
```

The K7's stock camera sends each ego lane line's position and heading in
`LKA14` (0x484, bus 2). The tool fits a cubic to each model lane over 0–50 m
and compares the position and slope at 1.5 m, where the two agree best. The
stock values arrive 0.3 s (position) and 0.1 s (heading) after the model's
capture. It prints one scorecard row per drive (the position RMS and
correlation per side, the lane-centre and width differences, and the heading
difference on straights) and writes `DIR/scorecard.json`.

It also picks the scenes where the two disagree: both see the line but differ
by more than 25 cm from the drive's median, or only one of them sees it. For
each scene it decodes that frame with `ffmpeg` from the previous keyframe and
draws both lanes on it (`DIR/<route>/scenes/*.jpg`, details in
`DIR/<route>/report.json`). The stock camera is not ground truth; the frames
are there to tell which one is on the paint. See
[Stock lane comparison](../../docs/diagnostics.md#stock-lane-comparison).

### `drive_summary.py`

```sh
python tools/model/drive_summary.py <route_dir> [<route_dir> ...] [--json out.json]
```

The review done by hand after each drive, in one pass over the event log:

- **Time:** length, moving time (over 10 km/h), top and mean speed.
- **Engagement:** the share of moving time engaged and steering, every
  disengagement with its block reason, refused engages, and why the car was
  engaged but not steering while moving.
- **Steering:** the Laneless share and entries per minute while steering over
  20 km/h; driver presses (the 5-tick `kHudFlagSteeringPressed` bit, merged
  within 2 s), and those that pushed against the command away from a blinker or
  lane change (±2 s), per hour and how many in Laneless; 85° pauses, soft
  disables, steer-limit alerts, lane changes and steering-fault time.
- **Model and calibration:** frame rate, lost frames, run time and
  capture-to-publish latency; the flow share, the warp's yaw and pitch at the
  start and end, flow mount changes.
- **Learners and Panda:** the learned values at the end, and the Panda's
  blocked sends (and how many of them were steering messages the MDPS reads,
  see [Bus split](../../docs/k7-panda-port.md#bus-split)), heartbeat losses and
  receive errors added during the drive.

`tests/check_drive_summary.py` checks its HUD bits against the C++ header and
its counts on a synthetic route.

### `model_warp.py`

It holds the MaixCAM2 intrinsics once (`maixcam2_intrinsics`, the
`src/common/app_config.h` values) for `lane_benchmark.py`, and the warp uses
them. A script that runs a model in fp32 on a recorded drive warps the frames
with it, so its inputs have the board's pixels.

It copies the 12-bit fixed-point sampling of the CPU warp earlier builds used
(the board's GDC matched it to about 1 LSB) and the runtime's projection:
openpilot's `get_warp_matrix` (a rotation about the camera centre) with the
camera-mount shift `modeld` applies (`camera_offset_m`, `camera_height_m`).
The runtime multiplies in single precision, so the matrices agree to a
relative 1e-5, well under a thousandth of a pixel.
`check_recording_reader.py` holds them to the golden values that
`gtest_model_input_transform` pins on the C++ side.

## Related

- [Model package](../../models/README.md): the shipped axmodel, its contract,
  its board numbers and what a build has to do
- [Model pipeline](../../docs/model-pipeline.md): the runtime warp and model
  that these tools reproduce
- [Recording](../../docs/recording.md): the route layout the reader decodes
- [Diagnostics](../../docs/diagnostics.md): the replay procedures
