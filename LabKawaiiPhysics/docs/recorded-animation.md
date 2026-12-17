# Recorded animation format and playback (`t-anim-record`)

The demo augments its built-in procedural cycle with deterministic playback of a recorded skeletal/root-motion clip. The built-in clip lives at `examples/animations/skirt_sway.anim`; `--anim PATH` loads any clip in the same format.

## Format (version 1)

Plain UTF-8 text; `#` starts a comment to end of line; blank lines are ignored. Tokens are whitespace-separated.

```text
kawaii-anim 1
name <clip_name>
duration <seconds>
loop <0|1>
bone <bone_name> <time_s> <dx> <dy> <dz> <qx> <qy> <qz> <qw>
...
```

- `kawaii-anim 1` header is required; `duration > 0` is required (if omitted, the latest key time is used).
- `loop` is optional (default `1`). `name` is optional.
- Each `bone` line is a key for a VRM skeleton node resolved by `bone_name` (unknown names are rejected with line number). Keys may appear in any order/grouping; keys for a track are stably sorted by time. Key times must be in `[0, duration]`.
- `dx dy dz` is a translation delta in the bone's parent/local space, **added** to the rest local translation (`local.translation = rest.translation + delta`).
- `qx qy qz qw` is a unit quaternion rotation delta composed **after** the rest local rotation (`local.rotation = normalize(rest.rotation * delta)`). Keys are normalized on load.
- Root motion is authored on the hips/root bone track (translation sway/bob and yaw/roll/pitch rotation in `skirt_sway.anim`); the adapter applies it to the hips local pose in component space.
- Sampling uses linear interpolation for translation deltas and shortest-arc quaternion slerp for rotation deltas between neighboring keys (clamped at ends). Looping wraps `time mod duration`; non-loop playback holds the final key at/after `duration`. A seamless loop should include a key at `t = duration` matching the key at `t = 0` (as `skirt_sway.anim` does).
- The built-in `skirt_sway.anim` is a 3.6 s loop with 11 tracks and 275 keys: hips root sway/bob/yaw/roll with a third-harmonic turn, alternating upper-leg swing with knee bends, counter-rotating spine/chest/upperChest/head, and relaxed lowered arms with swing.

## Playback and controls

- `--recorded` enables recorded mode using the built-in clip.
- `--anim PATH` enables recorded mode with a specific clip file.
- `--no-loop` starts recorded playback with looping disabled (overrides `loop 1` in the clip).
- `--time SEC` pre-rolls recorded playback + physics for deterministic stills (same `--wind`, `--gust`, `--ground-*`, `--yaw` etc. apply).
- Runtime keys:
  - `L`: toggle recorded clip looping on/off and log the state.
  - `Enter` / Return: replay the recorded clip from time 0 (re-applies the t=0 pose immediately, even if paused).
  - `Space`: pause/resume scene time (recorded playback and physics).
  - `R`: existing camera/yaw/spin reset (does not reset clip time; use Enter).
- Per-frame order in recorded mode: `RecordedAnimation::apply` writes the pose from the clip -> `PhysicsNode::preUpdate` -> `evaluate` -> `stepPosed` applies physics component outputs back to the pose -> `VrmRenderer::updateSkinning` -> draw. Recorded mode uses the same `CharacterPhysics` chains, collisions, constraints, wind and ground setup as procedural mode.

## Verification

- Recorded mode loads and reports: `recorded animation 'skirt_sway_recorded' loaded ... (duration 3.60s, loop=on, tracks=11, keys=275)`.
- Loop seam: `--recorded --no-physics --no-animation --wind off --time 0` and `--time 3.6` produce byte-identical captures (pose at duration wraps to t=0).
- Non-loop hold: `--recorded --no-loop --no-physics ... --time 3.6` and `--time 5.0` produce byte-identical captures (clamped final pose).
- Physics response: recorded capture at t=1.8 with physics differs substantially from `--no-physics` (skirt deforms/swings with recorded leg/hip motion); repeated physics pre-roll at t=1.8 is byte-identical (deterministic).
- Bad `--anim` path exits non-zero with a clear error.
- Captures: `docs/demo-recorded.png` (t=1.2, `--wind off`) and `docs/demo-recorded-grid.png` (t=0, 0.6, 1.2 top row; 1.8, 2.4, 3.0 bottom row, recorded + physics + wind off).
