# Model package

[← Documentation](../docs/README.md)

The NPU model the MaixCAM2 runtime runs: a driving model in the graph of
openpilot's Smoked Cheddar `driving_supercombo`, compiled with Pulsar2 6.0 as
an axmodel for the AX630C, with the checks that it is right. Read this before
replacing the model.

Where the model comes from and where it goes:

```mermaid
flowchart TB
    build["model project<br>training, Pulsar2 build"] --> axmodel
    subgraph pkg["models/"]
        axmodel["supercombo.axmodel<br>41 MB, NPU1, U16"]
        manifest["manifest.sha256<br>checksums"]
    end
    axmodel --> upload["upload_to_board.sh<br>sent when the SHA-256 differs"]
    upload --> board(["board<br>/root/edgepilot/models"])
    board --> modeld["modeld<br>checks the contract at load"]
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    classDef external fill:#fff3e8,stroke:#f0883e,color:#1f2328
    classDef group fill:#ffffff,stroke:#d1d9e0,color:#59636e
    class pkg group
    class axmodel,modeld compute
    class manifest,upload proc
    class build,board external
```

## Contents

| File | What it is |
| --- | --- |
| `supercombo.axmodel` | the model `modeld` loads |
| `manifest.sha256` | SHA-256 manifest for the tracked files |
| `.gitignore` | keeps a `work/` folder out of git |

The model runs with U16 activations and uint8 image inputs on the AX630C NPU.
It is compiled for one NPU core (NPU1) because the AI-ISP denoiser always uses
the other. It is trained and compiled in a separate model project (a private
repository), not here ([Build](#build)), and `scripts/upload_to_board.sh` puts
it on the board as `/root/edgepilot/models/supercombo.axmodel`.

`supercombo.axmodel` is the default. Other builds copied into the board's
`models/` as `<name>.axmodel` can be chosen on the web console's Steering tab
([Start the runtime](../docs/runtime.md#start-the-runtime)); the manager falls
back to the default when the chosen one keeps failing to load.

## Contract

```text
input_imgs          [1, 12, 128, 256]  uint8   road tower, frames t-4 and t
big_input_imgs      [1, 12, 128, 256]  uint8   wide tower, frames t-4 and t
desire              [1, 33, 8]         float   5 Hz max-pooled desire history (132 ticks)
features_buffer     [1, 32, 512]       float   5 Hz hidden-state history (128 ticks)
traffic_convention  [1, 2]             float
-> 13 outputs read by name (out_meta, out_pose, out_road_transform, out_lanes,
   out_lane_prob, out_road_edges, out_lead, out_lead_prob, out_hidden,
   out_plan_motion, out_plan_orient, out_desire_state, out_action), placed
   into the [2580] layout by src/model/model_output_assembly.h; the other
   outputs (out_desire_pred, out_wide_from_device, out_plan_std) are not read
```

This is the Smoked Cheddar graph (openpilot e170f08, 2026-11-24). The heads
are separate outputs so each gets its own U16 range. The release graph's
`action_t` input feeds the plan in this model, and the build fixes it to
`[0.3, 0.3]` inside the axmodel, for the action's own layers to `[0.68, 0.5]`.

**The action has to be taught for this car.** Laneless mode
[steers by it](../docs/lateral-control.md#laneless-mode). Every build has the
output, so `modeld` cannot tell one whose action does not fit: builds before 72
load and drive in Lane mode, but not well in Laneless mode. Those before 71 keep
the middle of the lane far less well, and 71 needs the low-pass that this code
no longer has ([Slow model-path
command](../docs/lateral-control.md#slow-model-path-command)). Take such a model
off the board, or stay in Lane mode with it.

Both image towers are active: the runtime warps one `1280x720` NV12 frame
through two calibrated virtual cameras (`medmodel` fl=910 and `sbigmodel`
fl=455) and keeps a 5-frame history per tower. The queues the released ONNX
keeps in its graph (images, desire, features) are kept on the CPU by
`src/model/model_temporal.h`; the 512-float hidden state at offset 1064 is fed
back through `features_buffer`.

`modeld` verifies this contract at load and refuses any other axmodel, so a
mismatched model fails loudly instead of being misparsed. The output layout is
in [Model output](../docs/model-pipeline.md#model-output).

Models of the release before Smoked Cheddar (desire `[1, 25, 8]`, features
`[1, 24, 512]`) do not meet it. That covers the builds this folder held until
2026-11-30 (sha256 `70fbc5da…` and, before 2026-11-06, `4ef2b2ab…`), which are
in the git history.

## Current build

The current build (2027-01-02, sha256 `9df9fa12…`, 41,416,554 bytes) is a
student model: it has Smoked Cheddar's graph and was trained by distillation
in the model project, where it is build 72 (`72_d70w10cdthrgv`). It is build
70, which the car ran from 2026-12-27, with the 50 tensors of its action taught
anew to steer this car. On 284 samples every other output is build 70's bit for
bit. Recorded routes name the model they ran by that name or by `supercombo`,
with the same sha256.

It replaced build 71 (`71_a70w10cdthrgv`, sha256 `fc09f99c…`), which is in the
git history. The two differ in the action alone: 71's was taught with a low-pass
on slow requests in the controller, 72's without it, so it is calmer by itself
([Slow model-path
command](../docs/lateral-control.md#slow-model-path-command)). In Lane mode they
drive the same.

Quantisation, against the same weights in fp32:

| Check | Result |
| --- | --- |
| Pulsar2 Reference on 32 calibration samples | plan y differs by 0.62 cm at 2 s (at most 2.2) and 1.28 cm at 4 s (at most 5.2), plan x by 0.14 m at 4 s |
| The plan's mean shift on the NPU, 160 frames | at most 0.0011 in raw plan values after the plan head's bias correction (0.29 before it) |
| The middle of the car's own lane | 0.9 cm RMS at 7 and 12 m, 1.7 cm at 27 m |
| 24 sharp-turn samples, NPU against fp32 slope | pose yaw rate 1.000, plan yaw at 2 s 0.998, plan lateral acceleration at 1 s 0.999, steering command of the path 0.995 |
| Desire pulses, 34 samples | the pulsed desire's probability is 0.76 in fp32 and on the NPU (they differ by 0.02 at most) |
| `out_action`, the lateral acceleration Laneless mode asks for, 160 frames | 5.8 mm/s² RMS, 33 at most, mean +0.3 |

- On one of the sharp-turn samples the pitch rate of the pose, which does not
  steer, is 0.00135 rad/s off, two steps of its grid. Builds 70 and 71 have the
  same value.
- In `pulsar2 run`, which the board repeats bit for bit, its answers to
  lane-change and turn desires match fp32 (0.92 to 1.00).
- It has not been driven yet. Its path is that of build 70, which has been
  driven in both modes and up to 123 km/h. Steering by the action was first
  driven on 2027-01-02, with build 71; for build 72 it has been [measured in
  simulation](../docs/lateral-control.md#laneless-mode) only.

## Verification

- At load `modeld` checks every input and output against the
  [contract](#contract).
- On the board with the camera, standing (2027-01-02): 20 fps, a `modeld` frame
  (warp, inputs, NPU run, outputs) takes 14.8 ms on average (14.4 to 15.7, 2
  minutes). Build 71, which has the same graph, took 15.3 ms over 54 minutes
  (14.1 to 21.3). Neither missed a frame. The NPU run alone is 11.3 ms
  (`ax_run_model`), some time after a boot also 16.9 ms, for both builds.
- On a 40 s [rehearsal](../docs/rehearsal.md) in Laneless mode it kept 20 fps
  and `controlsd` 100 Hz without a miss.

Before replacing the model, compare the new build with the current one: its
outputs on the board against `pulsar2 run` and fp32, and the same clips
through the whole runtime ([Rehearsal](../docs/rehearsal.md)). A build is also
checked where it is made, against its own fp32 weights, before it is copied to
a board.

## Build

The model project trains the model and compiles it; nothing in this
repository builds an axmodel. What a build has to do for this runtime, and why:

| Step | Why |
| --- | --- |
| Cut the history queues (images, desire, features) off the released graph | they are cheap tensor shuffles; the runtime keeps them on the CPU, and only the network runs on the NPU |
| Make every head its own output, with the names of `src/model/model_output_assembly.h`, and split the plan into motion, orientation and std | one U16 scale per tensor: with a single `[1, 2576]` output every value had the step of plan x (about 0.007), the plan yaw came out as 0 or ±0.007, and the steering wobbled (2026-09-29 road test) |
| Fix `action_t` to `[0.3, 0.3]`, openpilot's default, inside the axmodel, and to `[0.68, 0.5]` for the action's own layers | the runtime feeds the five inputs of the contract; it applies its own delays to the path after the model, and the action was taught with this look-ahead |
| uint8 image inputs, U16 activations with MinMax ranges, S8 conv weights, AX620E target, NPU1 | the AX630C's NPU; one core, because the AI-ISP denoiser uses the other |
| Run the first and third vision Gelu (`node_gelu`, `node_gelu_2`) in FP32 | a compiled U16 Gelu is a table interpolated over its whole calibrated input range, and these two have wide ranges (in the earlier release the first saw −150 to 138); as tables they were most of that build's error on the board |
| Round the 61 vision conv weights and the 74 matrix weights behind them with the layer's output in view (GPTQ; bias correction in the vision), then subtract the remaining mean shift of the plan and the action on the NPU from the biases of their heads | S8 weights shift the plan's mean: by up to 0.29 in raw plan values after GPTQ, 0.0011 after the subtraction (160 frames) |
| Calibrate on recorded drives that include desire pulses and sharp turns | with zero desire only, the desire range is `[0, 0]` and the model ignores a lane change; without sharp turns the ranges clip them |

Three things about Pulsar2 6.0 to know when checking a build:

- **Reference is not the board.** Pulsar2's Reference mode computes Gelu
  exactly. `pulsar2 run` on the compiled model matches the board bit for bit.
- **Elu is miscompiled at U16**, by Pulsar2 6.0 and 7.0. That broke
  openpilot's 0.9.4 model and is why the runtime moved to the master models.
- **Options that do not build:** every Gelu in FP32 (`ocm alloc with ddr_swap
  failed`), `highest_mix_precision`, and EasyQuant within Docker's 9.7 GB of
  memory.

## Related

- [Model pipeline](../docs/model-pipeline.md): how `modeld` feeds the model and
  reads its output
- [Rehearsal](../docs/rehearsal.md): replaying a recorded drive through the
  runtime on the board, with any model
- [Build and deploy](../docs/build-and-deploy.md): the upload that copies the
  model to the board
