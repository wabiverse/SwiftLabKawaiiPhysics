# Library usage guide

KawaiiPhysicsLib is a standalone C++20 static library. It has no Unreal Engine, LabGL, or Jolt dependency; only the C++ standard library and `Threads::Threads` are required. The LabGL character demo lives in `examples/` and is optional.

## Build, test, install

```sh
# From the repository root:
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
cmake --install build --prefix /path/to/kawaii-install
```

Options (all default `OFF` except tests when top-level):

- `KAWAIIPHYSICS_BUILD_TESTS` — build the portable unit tests (default `ON` when top-level).
- `KAWAIIPHYSICS_BUILD_EXAMPLES` — build the optional LabGL showcase demo (`examples/`).
- `KAWAIIPHYSICS_BUILD_LABGL_INTEGRATION` — placeholder status option; adapters live in the demo/examples, core never links LabGL.
- `KAWAIIPHYSICS_BUILD_UE_INTEGRATION` — aspirational UE sidecar switch; currently emits a warning and builds nothing locally.
- `KAWAIIPHYSICS_USE_JOLT` — optional JoltPhysics contingency placeholder; core pseudo-physics requires no real physics engine.

## Consuming the installed package (CMake)

```cmake
cmake_minimum_required(VERSION 3.20)
project(KawaiiConsumer LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(KawaiiPhysics CONFIG REQUIRED)
add_executable(kawaii_consumer main.cpp)
target_link_libraries(kawaii_consumer PRIVATE KawaiiPhysics::KawaiiPhysics)
```

Configure with `-DCMAKE_PREFIX_PATH=/path/to/kawaii-install`.

## Minimal host example

The library is host-agnostic: implement `SkeletonView` and `PoseBuffer`, provide a `Services` struct (all service pointers are optional), then drive `PhysicsNode` per frame.

```cpp
#include <KawaiiPhysics/Integration/Evaluation.h>
#include <KawaiiPhysics/Integration/Pose.h>
#include <KawaiiPhysics/Integration/Skeleton.h>
#include <KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h>

#include <cstdio>
#include <string>
#include <vector>

using namespace KawaiiPhysics;

// A tiny Y-up, meter-space three-bone chain: root -> mid -> tip.
class ChainSkeleton final : public SkeletonView {
public:
    struct Bone {
        std::string name;
        BoneIndex parent = kInvalidBone;
        Transform restLocal;
        Transform restComponent;
    };
    std::vector<Bone> bones;

    ChainSkeleton() {
        Transform rootLocal;
        rootLocal.translation = {0.0, 1.0, 0.0};
        bones.push_back({"root", kInvalidBone, rootLocal, rootLocal});

        Transform linkLocal;
        linkLocal.translation = {0.0, -0.2, 0.0}; // hang 0.2 m along -Y
        bones.push_back({"mid", 0, linkLocal, rootLocal * linkLocal});
        bones.push_back({"tip", 1, linkLocal, rootLocal * linkLocal * linkLocal});
    }

    int boneCount() const override { return static_cast<int>(bones.size()); }
    std::string_view boneName(BoneIndex bone) const override { return bones[bone].name; }
    BoneIndex parent(BoneIndex bone) const override { return bones[bone].parent; }
    Transform refPoseLocal(BoneIndex bone) const override { return bones[bone].restLocal; }
    BoneIndex findBone(std::string_view name) const override {
        for (size_t i = 0; i < bones.size(); ++i) {
            if (bones[i].name == name) return static_cast<BoneIndex>(i);
        }
        return kInvalidBone;
    }
};

class ChainPose final : public PoseBuffer {
public:
    void init(const ChainSkeleton& skeleton) {
        skeleton_ = &skeleton;
        local_.clear();
        for (const ChainSkeleton::Bone& bone : skeleton.bones) local_.push_back(bone.restLocal);
        recompute();
    }

    Transform getLocalSpace(BoneIndex bone) const override { return local_[bone]; }
    void setLocalSpace(BoneIndex bone, const Transform& transform) override {
        local_[bone] = transform;
        recompute();
    }
    Transform getComponentSpace(BoneIndex bone) const override { return component_[bone]; }
    void setComponentSpace(BoneIndex bone, const Transform& transform) override {
        const BoneIndex p = skeleton_->parent(bone);
        local_[bone] = p < 0 ? transform : component_[p].inverse() * transform;
        recompute();
    }

private:
    void recompute() {
        component_.resize(local_.size());
        for (size_t i = 0; i < local_.size(); ++i) {
            const BoneIndex p = skeleton_->parent(static_cast<BoneIndex>(i));
            component_[i] = p < 0 ? local_[i] : component_[p] * local_[i];
        }
    }

    const ChainSkeleton* skeleton_ = nullptr;
    std::vector<Transform> local_;
    std::vector<Transform> component_;
};

int main() {
    ChainSkeleton skeleton;
    ChainPose pose;
    pose.init(skeleton);

    SimulationSettings settings;
    settings.useFixedSubstepping = true;
    settings.worldGravity = {0.0, -9.8, 0.0}; // Y-up meters: -9.8 m/s^2

    Services services;
    services.settings = &settings;

    PhysicsNode node;
    node.rootBone.name = "root";
    node.gravity = settings.worldGravity;
    node.physicsSettings.damping = 0.12f;
    node.physicsSettings.stiffness = 0.10f;
    node.physicsSettings.radius = 0.02f;
    node.physicsSettings.limitAngle = 45.0f;
    if (!node.initialize(skeleton, services)) return 1;

    EvaluationContext context;
    context.skeleton = &skeleton;
    context.pose = &pose;
    context.services = &services;
    context.time.deltaTime = 1.0 / 60.0;

    std::vector<BoneTransform> outputs;
    for (int frame = 0; frame < 30; ++frame) {
        context.time.frameIndex = static_cast<uint64_t>(frame);
        context.time.timeSeconds = frame / 60.0;
        if (!node.evaluate(context, outputs)) return 1;
        for (const BoneTransform& output : outputs) {
            pose.setComponentSpace(output.bone, output.transform);
        }
    }

    const Transform tip = pose.getComponentSpace(2);
    std::printf("tip = (%.4f, %.4f, %.4f)\n",
                tip.translation.x, tip.translation.y, tip.translation.z);
    return 0;
}
```

Expected behavior: after 30 fixed steps the tip remains finite and hangs near the root under gravity with length/angle limits applied (the exact solver output is deterministic for the given inputs). For a real host, implement `SkeletonView` over your skeleton, keep `PoseBuffer` in sync with your animation, add optional providers (`GroundProvider`, `CollisionWorld`, `WindProvider`, `Logger`, `RandomSource`, `SharedCollisionService`, `GravityProvider`) to `Services`, and call `node.preUpdate(...)` before `node.evaluate(...)` each frame. The LabGL VRM demo in `examples/` is a complete reference integration.

## Notes / current parity status

- See `docs/architecture.md` ("Implementation status") and the review docs under `docs/` for the implemented surface versus deferred upstream parity items (subdivision/dummy bones, transient force/settings-multiplier queues, shared publisher/wind adoption, simple-world gathered shape consumption, per-bone settings curves, runtime reinit requests).
- Core headers/sources use only neutral `KawaiiPhysics::` identifiers and the standard library; no Unreal Engine or LabGL headers are included or linked. The aspirational UE sidecar mapping is documented in `PROVENANCE.md` but is not compiled locally.
- Units are host-defined and consistent: the demo uses VRM meters (`gravity (0,-9.8,0)`), while upstream-style settings use centimeters when the host supplies centimeter-space skeletons. Settings angles are degrees.
