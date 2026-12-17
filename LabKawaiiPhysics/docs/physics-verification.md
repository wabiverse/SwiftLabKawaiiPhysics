# Physics visual verification & tuning

Task: `t-phys-visual` (colleague verification of character physics demo)
Scope verified: procedural animation -> `PhysicsNode` simulation -> skinning/render path, body collision/constraints, wind/gust forces, ground plane collision.

## Verdict

**accepted** (with documented residual risks/limitations below)

The demo visibly deforms the skirt/dress across motion phases and wind presets, follows the skeleton, keeps the skirt ring coherent without obvious body/leg penetration in the verified poses, and remains stable/deterministic under fixed pre-roll.

## Capture set (OpenGL reference capture; Metal readback caveat unchanged)

| Capture | What it shows |
| --- | --- |
| `docs/demo-scene.png` | Rest-pose textured character (`t-demo-scene`) before physics animation. |
| `docs/demo-physics.png` | Default procedural walk + physics at `--time 0.6 --wind off`. |
| `docs/demo-physics-grid.png` | t=0 / t=0.6 / t=1.2 physics vs t=1.2 `--no-physics` rigid skirt comparison. |
| `docs/demo-physics-phases.png` | Front views at t=0, 0.4, 0.8, 1.2, 1.6, 2.0 (`--wind off`) showing continuous sway/leg-swing response. |
| `docs/demo-physics-side-phases.png` | Side/back views at t=0.4, 0.8, 1.6 (`--wind off`) checking thigh/pelvis clearance and back skirt/apron behaviour. |
| `docs/demo-collision-grid.png` | t=0 / t=0.6 / t=1.2 with 5 collision shapes + 12 hem constraints, plus t=0.6 before collision/constraints. |
| `docs/demo-collision-yaw-grid.png` | Side (yaw 90°) and back (yaw 180°) views at t=0.6/1.2 with collisions/constraints. |
| `docs/demo-wind-grid.png` | Wind presets off / breeze / strong / storm at `--time 1.0` (top-left off, top-right breeze, bottom-left strong, bottom-right storm). |
| `docs/demo-wind-side.png` | Yaw 90° storm phases at t=0, 0.4, 0.8, 1.2, 1.6, 2.0 showing strong wind opening/wrapping the skirt around the legs. |
| `docs/demo-gust-grid.png` | Strong at t=0.5 without (left) vs with `--gust 9` (right): gust lifts/flares hem. |
| `docs/demo-ground-grid.png` | Diagnostic raised plane `--ground-height 0.78 --time 0.2 --wind off`: ground collision on (left, hem stopped/flattened on plane) vs `--no-ground` (right, hem hangs below/through plane). |

Reproduce key captures:

```sh
./build/bin/kawaii_demo_gl --still build/captures/phase_0.8.png --no-animation --time 0.8 --wind off
./build/bin/kawaii_demo_gl --still build/captures/wind_storm.png --no-animation --time 1.0 --wind storm
./build/bin/kawaii_demo_gl --still build/captures/gust.png --no-animation --time 0.5 --wind strong --gust 9
./build/bin/kawaii_demo_gl --still build/captures/ground_on.png --no-animation --time 0.2 --wind off --ground-height 0.78
./build/bin/kawaii_demo_gl --still build/captures/ground_off.png --no-animation --time 0.2 --wind off --ground-height 0.78 --no-ground
```

## Checks and observations

### Stability / jitter / determinism

- Repeated fixed pre-roll captures are byte-identical: verified for base physics (`--time 0.6`), wind storm (`--time 1.0`), gust (`--time 0.5 --wind strong --gust 9`), and a side-view phase capture (SHA-256 equal across runs).
- Multi-second pre-roll remains finite and visually stable: storm at 5 s and 20 s pre-roll completes and renders; no explosion, collapse, or NaN artifacts observed.
- Motion phase contact sheets show smooth progression; no visible frame-to-frame jitter at 60 Hz pre-roll resolution.
- Fixed substepping (`useFixedSubstepping`, 60 fps, max 4 substeps) with deterministic wind noise seed (`17`) keeps outputs reproducible.

### Clipping / collisions

- Front/side/back phase captures show the skirt staying outside the pelvis/legs; the hem ring remains coherent (constraints keep neighboring chains from crossing/inverting) and the skirt follows hip sway and leg swing.
- White regions visible inside/under the black skirt in some side views are inner white dress ruffles/sleeves/underskirt layers (asset coloring), not exposed body geometry from failed collision.
- Storm wind strongly opens/flips the skirt; at yaw 90° parts of the leg/underskirt become visible through the opened skirt and skirt panels wrap around the thigh. This is cloth opening/pose behaviour rather than a detected bone collider penetration; the collision solver is bone-point based (skinned mesh vertices are not directly collided), so extreme poses could still allow mesh-level interpenetration. Filed as residual risk below rather than a blocking defect.

### Tuning performed

- **Collision radii experiment:** tried increasing bone collision radius `0.02 m -> 0.025 m` and leg capsules (`upper 0.075 -> 0.085 m`, `lower 0.055 -> 0.060 m`). Pixel diff/review showed negligible visual change on the check poses, so reverted to original tuning (`radius 0.02 m`, upper `0.075 m`, lower `0.055 m`) and kept documented values.
- **Wind scale tuning:** with upstream preset magnitudes applied directly in meter space, even Breeze saturated the 45° cone limit and all presets looked identical. Added a `0.03` meter-space wind scale in `CharacterPhysics::setWindPreset`, giving a visible but gentle Breeze with Strong/Storm producing larger flares. `--wind off` disables the force; gust requests require wind enabled.
- **Ground verification:** default ground plane at y=0.0 m is below the skirt hem (~0.74 m), so ground collision normally only protects against extreme downward fall; raised-plane diagnostic (`--ground-height 0.78`) visibly holds/folds the hem above the plane compared with `--no-ground`.

### Performance

Pre-roll timings on this machine (OpenGL still capture at 2560×1600, including asset load/texture upload/PNG write; simulation-only pre-roll before the first render):

- `--time 0 --wind storm`: ~1.55 s wall
- `--time 5 --wind storm`: ~1.57 s wall
- `--time 20 --wind storm`: ~1.64 s wall

20 s of skeleton/skirt simulation adds only ~0.09 s over baseline; simulation cost is negligible relative to one-shot asset loading/skinning/PNG capture. Renderer compacts geometry to triangle-referenced vertices (~86k indices max) before re-skinning, avoiding re-skinning the full 773,966 source vertices each update. Interactive GPU/display FPS was not measured headlessly; residual risk is immediate-mode LabGL draw cost on the hair-heavy asset.

## Residual risks / follow-ups

1. **Mesh-level collision** (owner: optional `t-api-polish`/future): collision limits act on bone points, not the skinned mesh surface; strong wind/extreme motion can still show cloth opening or mesh interpenetration not caught by bone capsules. Adding mesh/surface collision or extra limits would require new engine features (out of scope for `t-phys-visual`).
2. **Lit shading readability** (owner: `t-api-polish`/future visual pass): renderer remains unlit; dark skirt folds and white-on-white layers are hard to read. User confirmed normals are good; lighting would improve fold readability in future captures.
3. **Metal screenshot readback** (known LabGL behavior): Metal captures remain white/overexposed; OpenGL captures are used for verification.
4. **Interactive FPS** not measured in headless captures; check once interactive windowing is exercised.
