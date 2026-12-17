# KawaiiPhysicsLib

A standalone, host-agnostic C++20 port of the [KawaiiPhysics](reference/KawaiiPhysics) UE plugin's bone-dynamics engine (Verlet-style pseudo-physics with collision limits, bone constraints, sync bones, external forces, procedural wind and shared collision), preserving upstream file/algorithm structure for future upstream merges while exposing a neutral API and an optional LabGL character demo.

## Status

- **Portable core library** (`include/KawaiiPhysics/`, `src/KawaiiPhysics/`):
  - Neutral `KawaiiPhysics::` math/types, limits/angle-limit solver, `PhysicsNode` simulation (chains, gravity/damping/stiffness, fixed substepping, spherical/capsule/tapered/box/planar/convex limits, cone/per-axis angle limits, bone constraints, ground/world/shared collision, sync bones, mirror utilities, runtime info).
  - Host contracts in `include/KawaiiPhysics/Integration/`: `SkeletonView`, `PoseBuffer`, `EvaluationContext`/`Services`, `CollisionWorld`, `GroundProvider`, `WindProvider`, `Curve1D/3D`, `ExternalForce`, `SharedCollisionService`, diagnostics/randomness.
  - Built-in external forces: Basic, Curve, Gravity, Wind (provider-sampled) and ProceduralWind (dynamic params, gusts, noise, WindPresetLibrary Breeze/Strong/Storm).
  - No Unreal Engine, LabGL, or Jolt dependency; only C++20 standard library and `Threads::Threads`. Jolt remains an unwired contingency option.
  - **8/8 CTest targets pass**; fresh Release configure/build/install and downstream `find_package(KawaiiPhysics)` consumer verified (`docs/usage.md`).
  - Upstream runtime mapping: 80/80 files recorded in `PROVENANCE.md` (13 hoist, 39 split, 28 UE-sidecar aspirational). Deferred parity items are tracked in `docs/review-core.md` and `docs/architecture.md` ("Implementation status").
- **LabGL character demo** (`examples/`, optional, requires local LabGL/LabCamera/LabGeomVoxSplat and a VRoid VRM asset):
  - Standalone gl+Metal showcase host, tron_demo/LabCamera interaction, `--still` PNG capture, cgltf/cgltf_vrm VRM loading for `Victoria_Rubin.vrm`.
  - CPU-skinned textured character rendering with live skeleton updates; yaw/spin inspection; optional `--no-vrm` cube fallback.
  - VRM skirt/dress physics (`VrmPose` + `CharacterPhysics`): 6 skirt chains (24 bones), pelvis sphere + leg capsule limits, 12 hem distance constraints, procedural animation cycle, recorded clip playback (`examples/animations/skirt_sway.anim`, `--recorded`/`--anim`, loop/replay controls), procedural wind presets/gusts, flat ground collision, runtime toggles (`W`/`B`/`G`/`L`/`Enter`).
  - Visual capture set and verification notes: `docs/demo-*.png`, `docs/physics-verification.md`, `docs/recorded-animation.md`; demo controls in `examples/README.md`.
  - Known demo limitations: unlit rendering (VRM MToon/outlines/alpha sorting not implemented), bone-point-only collision (mesh-level interpenetration possible in extreme wind poses), Metal screenshot readback white/overexposed (pre-existing LabGL behavior; OpenGL captures are reference), interactive FPS not measured headlessly.

## Repository layout

```text
include/KawaiiPhysics/
  Integration/              # portable host contracts (no SDK includes)
  Library/                  # public core headers (upstream basenames + neutral types)
src/KawaiiPhysics/Library/  # core implementations
tests/                      # portable unit tests + in-memory fakes
examples/                   # optional LabGL showcase demo + VRM assets/clip
  animations/               # recorded skeletal/root-motion clip(s)
docs/                       # design, reviews, verification, captures, usage guide
cmake/                      # install/export package config
PROVENANCE.md               # upstream 80-file mapping and project-owned files
CMakeLists.txt              # core library, tests, install/export, options
```

## Build and test (core library)

Requirements: CMake ≥ 3.20, a C++20 compiler, and Threads. No external libraries are needed for the core.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure   # 8 CTest targets
cmake --install build --prefix /path/to/kawaii-install
```

This produces the static library and the installed CMake package `KawaiiPhysics::KawaiiPhysics`. See `docs/usage.md` for a complete minimal host example and downstream consumer CMake (verified build/install/consume path including expected output). For a quick consumer start:

```cmake
find_package(KawaiiPhysics CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE KawaiiPhysics::KawaiiPhysics)
```

## Build and run the demo (optional)

```sh
cmake -S . -B build -DKAWAIIPHYSICS_BUILD_EXAMPLES=ON
cmake --build build -j
./build/bin/kawaii_demo_gl --probe-vrm
./build/bin/kawaii_demo_gl --still build/captures/demo.png --no-animation --time 0.6
./build/bin/kawaii_demo_gl --recorded --still build/captures/recorded.png --no-animation --time 1.2
```

The demo targets (`kawaii_demo_gl`, `kawaii_demo_mtl` on Apple) require local LabGL build/labshare, LabCamera, LabGeomVoxSplat build-tree library + vendored cgltf/cgltf_vrm headers, fonts, and the default VRM asset path; all paths are CMake cache variables documented in `examples/README.md`. A standalone examples build (`cmake -S examples -B examples/build`) also works. Demo options/controls (camera modes, yaw/spin, physics/wind/ground flags, recorded clip controls) and capture recipes are in `examples/README.md`.

## Documentation index

- `docs/usage.md` — installed-package usage and minimal host example.
- `docs/architecture.md` — architecture/public API sketch plus release implementation status and deferred items.
- `docs/abstraction.md`, `docs/layout.md`, `docs/source-survey.md` — abstraction, layout, upstream survey.
- `docs/recorded-animation.md` — recorded clip format (kawaii-anim v1), playback controls and verification.
- `docs/physics-verification.md` — demo capture set, stability/determinism/jitter/clipping checks, tuning notes, performance and residual risks.
- `docs/review-*.md` — survey/core/demo/physics reviews and follow-ups.
- `docs/demo-*.png` — verified OpenGL reference captures (scene, physics phases, collisions, wind/gust/ground, recorded clip).
- `examples/README.md` — demo build, options, controls, coordinate mapping, component overview.
- `PROVENANCE.md` — upstream commit mapping, split rationale, project-owned files, sidecar policy.

## Provenance and mergeability

Upstream source: `reference/KawaiiPhysics` at commit `5a2d0c2` (plugin v1.22.1), 80 runtime `.h`/`.cpp` files mapped in `PROVENANCE.md` (hoist/split/sidecar). `Library/` retains upstream basenames (including `AnimNode_KawaiiPhysics*.cpp`, `*DataAsset.h`) as provenance/merge identifiers while public C++ identifiers are neutral `KawaiiPhysics::` names; core sources/headers contain no UE or LabGL includes/types. UE-only wrappers, DataAssets, notifies, editor/blueprint/network code are mapped as aspirational sidecar destinations only and are not built locally (no UE installed); `KAWAIIPHYSICS_BUILD_UE_INTEGRATION` emits a warning. Upstream `KawaiiPhysicsDev` tests/goldens were not runnable locally and remain behavioral references only.

## Notes / residual risks

- Numerical parity with upstream UE was validated via portable invariant/behavior tests, not upstream goldens; simplified coordinate/transform adaptations may differ subtly.
- Core parity items deferred from this release: dummy/inter-bone/bridge subdivision bones, transient force/settings-multiplier node queues, shared publisher/wind adoption (Shared/Auto falls back to local), simple-world gathered non-ground shape consumer, per-bone settings curves, runtime reinit requests, and queued enable-from-disabled dynamic wind params (the demo applies presets directly).
- Demo was built/verified on macOS (OpenGL captures + Metal target smoke); interactive GPU/display FPS was not benchmarked headlessly, and Metal screenshot readback remains white/overexposed from LabGL behavior.
