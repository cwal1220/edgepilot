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
| `lateral_nn/<car>_v<version>.json` | the learned steering torque models `controlsd` chooses from |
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

`lateral_nn/` holds the torque feed-forward models of
[Lateral NN](../docs/lateral-nn.md), one file per car and version, copied from
the separate [edgepilot-nnlc][nnlc] repository's `models/`:

| File | Trained |
| --- | --- |
| `k7_hev_v3.json` | the trajectory that happened, 33 inputs, three nets, without the friction share the controller adds in curves |
| `k7_hev_v4.json` | the controller's runtime inputs (`replay_controls --nn-inputs`), 25 inputs without the steering angle, otherwise as `v3`; the default |

The earlier `k7_hev_v1` and `v2` learned the torque that was sent, friction
included, and were removed on 2026-10-17, here and in nnlc. Git history keeps
them, and every route keeps the model it ran as `models/lateral_nn.json`.

`params/lateral_nn.json` names the one `controlsd` uses, and the web console's
Steering tab changes it. `recordd` copies the chosen file into every route.
`scripts/upload_to_board.sh` sends the folder on every upload and leaves
models that exist only on the board in place.

## Contract

```text
input_imgs          [1, 12, 128, 256]  uint8   road tower, frames t-4 and t
big_input_imgs      [1, 12, 128, 256]  uint8   wide tower, frames t-4 and t
desire              [1, 33, 8]         float   5 Hz max-pooled desire history (132 ticks)
features_buffer     [1, 32, 512]       float   5 Hz hidden-state history (128 ticks)
traffic_convention  [1, 2]             float
-> 12 outputs read by name (out_meta, out_pose, out_road_transform, out_lanes,
   out_lane_prob, out_road_edges, out_lead, out_lead_prob, out_hidden,
   out_plan_motion, out_plan_orient, out_desire_state), placed into the
   [2576] layout by src/model/model_output_assembly.h; a build's other
   outputs (out_desire_pred, out_wide_from_device, out_plan_std, out_action)
   are not read
```

This is the Smoked Cheddar graph (openpilot e170f08, 2026-11-24). The heads
are separate outputs so each gets its own U16 range. The release graph's
`action_t` input feeds the plan in this model, and the build fixes it to
`[0.3, 0.3]` inside the axmodel.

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

The current build (2026-12-05, sha256 `1580f410…`, 41,416,666 bytes) is a
student model: it has Smoked Cheddar's graph and was trained by distillation
in the model project, where it is build 66 (`66_w3cw10cdthah`). Its weights
are the average of two fine-tunes of one model, the one best at leaving
junctions and the one smoothest below 30 km/h. It is compiled with the steps
and the calibration set (208 samples) of the build before it
([Build](#build)). The car has run it since 2026-12-05. Recorded routes name
the model they ran by that name or by `supercombo`, with the same sha256.

It replaced build 62 (`62_c3bw10cdthah`, sha256 `3c4b5704…`), the default
here from 2026-11-30 to 2026-12-08. Build 62 meets the same contract and is
in the git history.

Quantisation, against the same weights in fp32:

| Check | Result |
| --- | --- |
| Pulsar2 Reference on 32 calibration samples | plan y differs by 0.64 cm at 2 s (at most 3.0) and 1.61 cm at 4 s (at most 5.5), plan x by 0.11 m at 4 s |
| The plan's mean shift on the NPU, 160 frames | at most 0.0012 in raw plan values after the plan head's bias correction (0.44 before it) |
| 24 sharp-turn samples, NPU against fp32 slope | pose yaw rate 0.994, plan yaw at 2 s 0.995, plan lateral acceleration at 1 s 1.001, Laneless command 0.985; no sample at the end of a U16 range in the pose or the plan up to 6 s |
| Desire pulses, 34 samples | the pulsed desire's probability is 0.76 in fp32 and 0.75 on the NPU (they differ by 0.03 at most) |
| `out_action`, which the runtime does not read | within 1.6 % of its scale per element; one element's mean is off by 0.27 % of its scale, past the model project's own limit, and the build was kept because nothing here reads it |

- On the sharp-turn samples the plan yaw beyond 6 s, the lane lines and the
  road edges reach the end of their range on 3, 8 and 2 of the 24 samples.
  The check reports these without a limit.
- On the board (2026-12-05), before the car switched to it, its outputs on 8
  check samples were the same as `pulsar2 run` on the compiled model, and its
  answers to lane-change and turn desires matched fp32 (0.94 to 1.00).
- The clip comparison against fp32 through the whole runtime that build 62
  had (eight [rehearsals](../docs/rehearsal.md) on 2026-11-29) was not
  repeated for this build; it shares build 62's compile steps and calibration
  set.
- On the road (2026-12-07, Lane mode, 9.6 km of a commute) its lane position
  against five earlier Lane-mode drives of the same road (|offset| p95 in
  250 m segments) differed by −2.2 to +2.3 cm, none of it significant.

## Verification

- At load `modeld` checks every input and output against the
  [contract](#contract).
- On the board with the camera (2026-12-08, 27 minutes): 20 fps, a `modeld`
  frame (warp, inputs, NPU run, outputs) takes 19.6 ms on average (19.0 to
  23.7), with no missed frame and no error. The NPU run alone is 16.9 ms
  (2026-12-05).
- On the drive of 2026-12-07 the model answered every desire pulse (5 lane
  changes, 3 turns).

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
| Fix `action_t` to `[0.3, 0.3]`, openpilot's default, inside the axmodel | the runtime feeds the five inputs of the contract; it applies its own delays after the model |
| uint8 image inputs, U16 activations with MinMax ranges, S8 conv weights, AX620E target, NPU1 | the AX630C's NPU; one core, because the AI-ISP denoiser uses the other |
| Run the first and third vision Gelu (`node_gelu`, `node_gelu_2`) in FP32 | a compiled U16 Gelu is a table interpolated over its whole calibrated input range, and these two have wide ranges (in the earlier release the first saw −150 to 138); as tables they were most of that build's error on the board |
| Round the 61 vision conv weights with the layer's output in view (GPTQ with bias correction), then subtract the plan's remaining mean shift on the NPU from the plan head's bias | S8 weights shift the plan's mean: by up to 0.30 in raw plan values after GPTQ, 0.0007 after the subtraction (160 frames) |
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

[nnlc]: https://github.com/cwal1220/edgepilot-nnlc
