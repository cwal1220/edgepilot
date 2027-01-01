# Host tests

[← Documentation](../docs/README.md)

The googletest tests and Python checks that run on the host, without the board.
Each test file is one executable (`gtest_<name>.cc` →
`build-host/bin/gtest_<name>`), and none of them is part of the board build. The
comment at the top of a file says in detail what it checks.

`scripts/run_host_tests.sh` builds the tests and runs them all:

```mermaid
flowchart TB
    script["scripts/run_host_tests.sh"] --> configure["configure build-host<br>runtime off, diagnostics on"]
    gtest(["googletest v1.18.0<br>first configure, SHA256 pinned"]) --> configure
    configure --> build["build the host_tests target<br>one gtest_* per test file"]
    build --> ctest["ctest<br>from the repository root"]
    ctest --> cpp["build-host/bin/gtest_*"]
    ctest --> py["Python checks<br>check_web_console.py, check_manager.py<br>check_recording_reader.py<br>check_drive_summary.py, check_docs.py"]
    py -.-> mjs["check_*.mjs files<br>jsc or node, if present"]
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    class script,configure,build,ctest,cpp,py,mjs proc
    class gtest external
```

## Run

```sh
./scripts/run_host_tests.sh
```

The script configures `build-host`, builds the `host_tests` target and runs
everything with `ctest`. googletest v1.18.0 is downloaded on the first configure
(its SHA256 is pinned).

`./scripts/run_host_tests.sh --linux` does the same in `build-linux-test/`
inside the board build's Docker image (GCC 11, as on the board). It covers what
the Mac build cannot: the futex wait in the IPC channels (macOS polls instead)
and the board compiler's floating-point results that the replay digests depend
on.

Two options check more in a build directory of their own:
`-DEDGEPILOT_SANITIZE=ON` builds with AddressSanitizer and
UndefinedBehaviorSanitizer, and `-DEDGEPILOT_WERROR=ON` turns warnings in
edgepilot code into errors (the board build has none either). On 2026-10-19
all tests passed under both:

```sh
cmake -S . -B build-san -DEDGEPILOT_BUILD_RUNTIME=OFF -DEDGEPILOT_BUILD_DIAGNOSTICS=ON \
  -DEDGEPILOT_SANITIZE=ON -DEDGEPILOT_WERROR=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build-san -j8 && ctest --test-dir build-san -j8
```

To run one test:

```sh
ctest --test-dir build-host -R LateralController.InactiveDesiredTracksActual --output-on-failure
build-host/bin/gtest_lateral_learners --gtest_filter='LateralLearners.Torque*'
```

The tests read `params/` by a relative path, so they must run from the
repository root. Run `ctest` from the root, and call an executable directly from
the root as well.

## Tests

| Executable | What it checks |
| --- | --- |
| `gtest_adaptive_cruise` | The vision cruise: sessions, button pacing, set-speed tracking and the approach to a lead on a car that slows as weakly as the K7 |
| `gtest_alert_tones` | The synthesised alert sounds: silence at both ends, level, length, all different |
| `gtest_background_writer` | Files written outside the loop: the newest content wins, `flush`, the retry after a failed write |
| `gtest_build_version` | The version marker in the executables |
| `gtest_calibration` | The online calibration against `calibrationd.py`, its saved state, the reset request and the flow source |
| `gtest_calibration_source` | Which calibration drives the warp, and which changes wait for a disengagement |
| `gtest_camera_stream` | The request file that keeps `streamd` sending |
| `gtest_car` | The CAN frames edgepilot sends against opendbc's packer, the torque limiter against opendbc and the Panda, and the decoding of the K7's CAN |
| `gtest_control_holds` | The path gate, and the holds for a Panda health gap and a malformed plan |
| `gtest_controls_tick` | Whole controlsd ticks fed with K7 CAN, a model and the Panda's state: engaging, disengaging, alerts, cruise, learners, parameters |
| `gtest_departure_alert` | The lead-departure and green-light alerts at a stop, and what must not set them off |
| `gtest_desire_helper` | Lane changes started by the wheel or the web console, turns, and what cancels them |
| `gtest_device_settings` | Reading `display.json`: clamps, defaults, bad values |
| `gtest_engagement` | The engagement state machine: buttons, refusals and timers |
| `gtest_flow_calibration` | The flow calibrator without its hardware: the geometry, the gates, the blocks and mount changes |
| `gtest_gateway_lamp` | The turn signal over the ELM327: replies, sessions, refusals |
| `gtest_hud_canvas` | Drawing the HUD: blending, polygons, text, clearing, and the cards |
| `gtest_hud_policy` | What the HUD shows and plays when: alerts, sounds, blinkers, taps |
| `gtest_hud_state` | The mapping from the runtime's state to the HUD, with a label for every block reason |
| `gtest_ipc_channels` | The shared-memory queues and latest-value channels, also under concurrent writes |
| `gtest_json_value` | The small JSON reader |
| `gtest_lane_keeping_law` | The lane keeping law: fixed requests for fixed inputs, and its behaviour on a simple car |
| `gtest_lane_line_filter` | The lane-line filter, and the golden output it shares with the web console |
| `gtest_lateral_controller` | The lateral controller: gates and holds, the 85° rule, the driver taking over, how the request is read and smoothed |
| `gtest_lateral_learners` | paramsd and torqued against their reference formulas, their saved state, and their wiring in controlsd |
| `gtest_lateral_mpc` | The lateral MPC's solution is optimal ([Verification](../docs/verification.md#lateral-mpc-solver)) |
| `gtest_lateral_planner` | The planner: Lane, Laneless and Action mode, the handover between them, the limit on the action, lane splits, the MPC's start |
| `gtest_lateral_torque` | The torque controller: gains, friction, integrator, learned values, and the lane keeping law's torque |
| `gtest_lead_flow` | The lead's expansion rate on a synthetic approach |
| `gtest_lead_tracker` | The lead track: noise, outliers and gaps |
| `gtest_localization` | locationd and lagd |
| `gtest_model_input_transform` | The warp matrix against openpilot's, and the YUV6 unpacking |
| `gtest_model_output` | The layout of the model's raw output and of its temporal inputs |
| `gtest_model_state_fill` | What `modeld` publishes, and what the HUD reads back from it |
| `gtest_nmea` | The GPS sentences, and when a fix sets the clock |
| `gtest_panda_can_codec` | Packing and unpacking the Panda's USB CAN stream |
| `gtest_panda_firmware` | The firmware image checks, and the frames we send against the firmware's own safety code |
| `gtest_path_memory` | The remembered path while the plan is short: how it moves with the car, when it takes over, hands back and is given up |
| `gtest_projection` | Road points on the screen |
| `gtest_recording` | A route on disk: chunks, index, manifest, parameters, storage limits |
| `gtest_stock_cruise` | The stock cruise's answer to a set speed, and the estimate of the set speed from the buttons and the car's movement |
| `gtest_replay_tools` | Every replay tool once on a synthetic route, and its option errors |
| `gtest_utils` | Writing and watching files, statistics windows, JSON values |

## Python checks

`ctest` runs five Python checks next to the googletest cases. The first four
are Python `unittest` files.

| Check | Needs | What it checks |
| --- | --- | --- |
| `check_web_console.py` | stdlib only, no fastapi | The web console: its layouts, ranges and constants against the C++ headers, the parameter store, each card's rules, the texts in both languages, and the page's modules through the `check_*.mjs` files |
| `check_manager.py` | stdlib only | `scripts/manager.py`: its shared-memory layout against the C++ header, the start order, restarts, shutdown, log trimming, and the choice of the driving model |
| `check_recording_reader.py` | numpy (skipped without it) | `tools/model/recording_reader.py` and `model_warp.py` against the C++ headers and golden values |
| `check_drive_summary.py` | numpy (skipped without it) | `tools/model/drive_summary.py` on a short synthetic route |
| `check_docs.py` | stdlib only | The documents (`docs/*.md` and the folder READMEs): the title matches the file name, the back link under the title, `## Related` as the last section, sentence-case headings, relative links and `#` anchors that exist, prose wrapped at 80 columns, English only (except `docs/style-guide.md`, which holds the Korean glossary), Mermaid `classDef` lines from the shared palette, image files that exist. The root README gets only the link and image checks |

The three checks that compare Python layouts with the C++ headers read the
fixed values (`static_assert` sizes, `EDGEPILOT_<struct>_AT` offsets,
`constexpr` constants) through `tests/cpp_headers.py`.
`check_recording_reader.py` and `check_drive_summary.py` exit with 77 when
numpy is missing, and `ctest` counts that as skipped. `check_docs.py` also
takes documents as arguments (`tests/check_docs.py docs/hud.md`) and checks
all of them when given none. It does not draw the diagrams;
`tools/docs/render_mermaid.py` does that (see the
[Style guide](../docs/style-guide.md)).

## Adding a test

1. Put the test and all its helpers in one `tests/gtest_<name>.cc`. There are no
   shared headers.
2. Add one line to [`CMakeLists.txt`](CMakeLists.txt):
   `add_host_test(gtest_<name> <libraries...>)`. Choose the libraries from those
   that `src/<folder>/CMakeLists.txt` defines: `common`, `utils_json`,
   `build_version`, `car`, `control_core`, `planning`, `learners`, `controls`,
   `localization`, `model`, `panda`, `obd`, `gps`, `recording`, `hud_state`,
   `hud`, `alert_tones`.
3. Write it to these rules:
   - At the top of the file, a Korean `//` comment says what is checked and
     against what.
   - TESTs and helpers go in an anonymous namespace.
   - Comments and failure messages are in Korean. Give the meaning of a group of
     assertions in one `//` line above it, and the meaning of a single assertion
     with `<< "..."`. Put a comment above a TEST only when its name is not
     enough.
   - Use assertions that show the values when they fail: `ASSERT_LT(a, b)`
     instead of `ASSERT_TRUE(a < b)`, and `ASSERT_NEAR(a, b, t)` instead of
     `ASSERT_TRUE(std::fabs(a - b) < t)`.
   - A helper that returns a value cannot use `ASSERT_*`, so it records the
     failure with `ADD_FAILURE() << ...; return {};`.
   - Print nothing when the test passes. A timing measurement without a verdict
     belongs in a benchmark in [`diagnostics/`](../diagnostics/README.md).

## Related

- [Build and deploy](../docs/build-and-deploy.md): the host build next to the
  board build
- [Scripts](../scripts/README.md): `run_host_tests.sh` and the other scripts
- [Diagnostic tools](../diagnostics/README.md): replay tools and benchmarks
  built in the same tree
- [Verification](../docs/verification.md): how the ported openpilot math is
  checked
- [Runtime options](../docs/runtime-options.md): the runtime's switches
- [Style guide](../docs/style-guide.md): the code and document rules that
  `check_docs.py` enforces
