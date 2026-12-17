# Portable abstraction layer and engine boundary

Task: `t-abstraction` (inceptor)
Depends on: `docs/source-survey.md`.

## 1. Goal and decisions

Define the portable contracts through which the KawaiiPhysics dynamics engine receives skeleton/pose data, collision and wind inputs, settings, forces and host services, without depending on Unreal Engine, LabGL, or a third-party physics engine. The sidecar integration layers adapt these contracts to UE or LabGL.

Decisions made here:

1. **The core owns a small, neutral math and container vocabulary.** Public and library headers use project-owned types (`KawaiiPhysics::Vec2`, `Vec3`, `Quat`, `Transform`, ...) and the C++ standard library (`std::vector`, `std::string`, `std::span`, `std::optional`, `std::mutex`, ...). No `FVector`/`TArray`/`FName`/`USTRUCT` aliases in the portable library and no UE includes. This satisfies the charter's "no references to Unreal Engine" and keeps core independent of LabGL.
2. **Integration is inverted: the engine calls interfaces, the host supplies them.** Services that upstream pulls from UE globals/components/world (`USkeletalMeshComponent`, `UWorld`, `UPhysicsSettings`, `UDeveloperSettings`, subsystem) are passed in per call or held as non-owning service references. The UE and LabGL sidecars implement these interfaces.
3. **Sidecar owns host features, not simulation state.** `FAnimNode_SkeletalControlBase`-style node lifecycle, DataAssets/reflection, Blueprint API, AnimNotifies, gameplay tags, editor debug/caches, UE asset conversion and world subsystem gathering live in `src/KawaiiPhysics/Integration/UE`. The portable engine owns the simulation state, collision data shapes, external force math, procedural wind, shared collision registry protocol and step result.
4. **Data model is neutralized first.** `FBoneReference` becomes `BoneReference { name, resolved index }`; bone containers become a `SkeletonView` + `PoseBuffer`; curves become a `Curve1D`/`Curve3D` interface; `FInstancedStruct` force arrays become owned polymorphic forces with clone support; assets become plain data structs with optional sidecar wrappers.
5. **No real physics engine dependency.** KawaiiPhysics-own pseudo-physics is the default and only required solver. JoltPhysics is a contingency only, to be brought in via CMake `FetchContent` if a future feature truly requires a rigid-body/real collision system. The interfaces below are deliberately solver-agnostic so a Jolt-backed `CollisionWorld` could implement `CollisionWorld` later.
6. **Host-independent determinism.** Time, random numbers, frame indices and performance hooks are injected. Core algorithms use a deterministic per-node PRNG rather than UE global random helpers. Exact bitwise parity with UE is not promised; numerical tests use tolerances and upstream goldens as reference where useful.

## 2. Layering

```text
include/KawaiiPhysics/Integration/      portable contracts (interfaces + POD context structs)
include/KawaiiPhysics/Library/          portable engine public headers (hoisted upstream names)
src/KawaiiPhysics/Library/              portable engine implementation (hoisted upstream files)
src/KawaiiPhysics/Integration/UE/       aspirational UE adapters (not built/tested locally)
src/KawaiiPhysics/Integration/LabGL/    optional demo/render adapters (separate target)
examples/                               showcase demo (LabGL harness, VRM, camera)
```

Dependency direction inside the library:

```text
Library (engine, data, math)
   ↑ depends only on
Integration contracts (pure header interfaces)
   ↑ implemented by
Integration/UE, Integration/LabGL, tests/fakes
```

`Library` may include `Integration/*.h` contracts (or contracts may live alongside library headers under a common namespace). `Integration/*` must never include host SDK headers. `Integration/UE` and `Integration/LabGL` may include `Library` and their host SDKs, but never each other. Core library build has no UE and no LabGL dependency; Jolt, if ever added, is a separate optional target.

## 3. Core vocabulary

### 3.1 Math and containers

Header: `include/KawaiiPhysics/Library/CoreTypes.h` (or split `Math.h`/`Containers.h` as implementation convenience).

Use a `double` based geometry vocabulary to match UE5's `FVector`/`FQuat`/`FTransform` precision and upstream golden behavior. Simulation tuning parameters remain `float` where upstream declares `float`; geometry/transform fields and conversion helpers use `double`. `Vec2` may be float/double; pick `double` for uniformity unless a specific algorithm needs `float`.

Minimum type set (illustrative names):

```cpp
namespace KawaiiPhysics {

using BoneIndex = int32_t;
inline constexpr BoneIndex kInvalidBone = -1;

struct Vec2 { double x = 0, y = 0; /* operators, dot, length */ };
struct Vec3 { double x = 0, y = 0, z = 0; /* operators, dot/cross, normalize, etc. */ };
struct Quat { double x = 0, y = 0, z = 0, w = 1; /* operators, rotate, inverse, normalize */ };
struct Mat4 { /* row-major or documented convention matching upstream matrix ops */ };
struct Transform {
    Vec3 translation;
    Quat rotation;
    Vec3 scale{1, 1, 1};
    // compose, inverse, transformPosition, transformVector, inverseTransformVector,
    // getLocation/getRotation/getScale3D/GetAxisX/Y/Z equivalents, normalizeRotation
};
struct Plane { Vec3 normal; double w = 0; };
struct Box { Vec3 min, max; };
struct Sphere { Vec3 center; double radius = 0; };
struct BoxSphereBounds { Vec3 origin; double boxExtent; double sphereRadius; };
struct IntervalF { float min = 0, max = 0; };
struct Color { float r = 0, g = 0, b = 0, a = 1; };

} // namespace KawaiiPhysics
```

Math functions are provided by the library (`clamp`, `lerp`, `saturate`, `isFinite`, `degreesToRadians`, `radiansToDegrees`, `sqrt`, `sin`, `cos`, `atan2`, `pow`, `abs`, `min/max`, `isNearlyEqual`, `dot`, `cross`, `normalize`, `rotationFromAxisAngle`, `quatSlerp`, `transformLocation`, etc.) with explicit documented semantics. Code that upstream writes as `FMath::...` becomes `KawaiiPhysics::...`; vector/quaternion operations remain local methods/free functions to keep algorithm bodies close to upstream shape.

Containers use standard types directly: `std::vector<T>`, `std::array<T,N>`, `std::span<const T>`, `std::string` for names, `std::optional`, `std::shared_ptr`, `std::mutex`/`std::shared_mutex`, `std::atomic`. Avoid unordered iteration where order affects behavior; use vectors or ordered maps where upstream iteration order matters.

### 3.2 Why not a UE compatibility shim?

A compatibility header defining `FVector`/`TArray` aliases would reduce edits in the first pass but would leak UE vocabulary into the "no UE references" library and make the public API look like a UE clone. The neutral vocabulary is only a mechanical rename layer; algorithm bodies can stay line-for-line recognizable. If an internal compatibility header is useful during porting, it must stay private, die before shipping, and not appear in public headers (prefer not to have one).

## 4. Integration contracts

All contracts live in `include/KawaiiPhysics/Integration/`. They are pure C++20, no host types, no virtual inheritance heavier than needed. Unless noted, pointers/references are non-owning and valid for the duration of the call/frame.

### 4.1 Skeleton, bone references and pose

```cpp
// Integration/Skeleton.h
struct BoneReference {
    std::string name;
    BoneIndex index = kInvalidBone; // cached resolution, filled by initialize()
};

class SkeletonView {
public:
    virtual ~SkeletonView() = default;
    virtual int boneCount() const = 0;
    virtual std::string_view boneName(BoneIndex) const = 0;
    virtual BoneIndex parent(BoneIndex) const = 0; // kInvalidBone for root
    virtual Transform refPoseLocal(BoneIndex) const = 0;
    virtual BoneIndex findBone(std::string_view name) const = 0;
};

struct BoneTransform {
    BoneIndex bone = kInvalidBone;
    Transform transform; // component-space transform
};
```

`BoneReference` mirrors `FBoneReference`'s name-plus-resolved-index role. A free `bool initializeBoneReference(BoneReference&, const SkeletonView&)` replaces `FBoneReference::Initialize(RequiredBones)`. Resolution failure leaves `kInvalidBone`.

Pose data is a mutable view the engine can read and write. The engine needs component-space and bone-local/component-space conversions equivalent to `FAnimationRuntime` helpers. Provide an interface rather than baking in one memory layout:

```cpp
// Integration/Pose.h
class PoseBuffer {
public:
    virtual ~PoseBuffer() = default;
    virtual Transform getLocalSpace(BoneIndex) const = 0;
    virtual void setLocalSpace(BoneIndex, const Transform&) = 0;
    virtual Transform getComponentSpace(BoneIndex) const = 0;
    virtual void setComponentSpace(BoneIndex, const Transform&) = 0;
};
```

The host may implement `PoseBuffer` over a UE `FCSPose`, a LabGL skeleton pose, or a test array. Core conversion helpers (`convertCSTransformToBoneSpace`, `convertBoneSpaceTransformToCS`) are implemented in the library using `SkeletonView` + `PoseBuffer` semantics. On evaluation the engine writes modified bone transforms through the buffer (and/or returns a `std::vector<BoneTransform>` output list; choose one canonical mechanism in implementation — recommended: engine returns `outBoneTransforms` in component space like upstream and integrates through `PoseBuffer` only for reads and root/parent conversions; the interface supports both).

### 4.2 Frame, time and services bundle

```cpp
// Integration/Evaluation.h
struct FrameTime {
    double deltaTime = 0.0;       // host frame delta (seconds), clamped by engine as upstream
    double timeSeconds = 0.0;     // optional host game time; used for shared wind/gust clocks if provided
    uint64_t frameIndex = 0;      // host frame counter; replaces GFrameCounter for cache keys/expiry
};

struct ComponentMotion {
    Transform componentToWorld;
    Vec3 moveTranslation;         // component movement since previous evaluation, in engine-expected space
    Quat moveRotation;
    bool isTeleport = false;
};

struct SimulationSettings {
    // portable subset/full replacement for UKawaiiPhysicsDeveloperSettings:
    bool useFixedSubstepping = true;
    int maxSubsteps = 4;
    float simpleWorldCollisionAutoGatherRadiusScale = 1.5f;
    float simpleWorldCollisionFadeInTime = 0.2f;
    float simpleWorldCollisionDistanceThrottleStart = 3000.f;
    float simpleWorldCollisionDistanceThrottleStop = 10000.f;
    int simpleWorldCollisionMaxGatheredComponents = 64;
    int simpleWorldCollisionMaxPhysicsAssetBodies = 32;
    int simpleWorldCollisionMaxConvexPlanes = 64;
    bool simpleWorldCollisionRegatherOnScaleChange = false;
    int interBoneDummyWarningThreshold = 100;
    int bridgeDummyWarningThreshold = 200;
    Vec3 worldGravity{0, 0, -980.0}; // gravity direction * magnitude; host supplies
};

struct Services {
    const SimulationSettings* settings = nullptr;   // required for initialization; value owned by host
    Logger* logger = nullptr;                       // optional; core has a no-op default
    RandomSource* random = nullptr;                 // optional; core has seeded deterministic default
    CollisionWorld* collisionWorld = nullptr;       // nullable; null = no world collision
    GroundProvider* groundProvider = nullptr;       // nullable
    WindProvider* windProvider = nullptr;           // nullable
    SharedCollisionService* sharedCollision = nullptr; // nullable; core registry can implement
    DebugRenderer* debugRenderer = nullptr;         // nullable
};
```

`Services` is a value struct of non-owning pointers supplied by the host (the architecture document uses the same shape). `SimulationSettings` is a value type. If a host has no implementation for an optional service, it passes `nullptr` and the engine performs the same "absent service" path as upstream (e.g. no world collision, no scene wind).

### 4.3 Evaluation context

```cpp
// Integration/Evaluation.h
struct EvaluationContext {
    const SkeletonView* skeleton = nullptr;
    PoseBuffer* pose = nullptr;
    FrameTime time;
    ComponentMotion motion;
    Services* services = nullptr;
    bool isWarmUp = false;
};

struct PreUpdateContext {
    const SkeletonView* skeleton = nullptr;
    FrameTime time;
    ComponentMotion motion;
    Services* services = nullptr;
};
```

The engine exposes `preUpdate(const PreUpdateContext&)` for game-thread-only sampling (scene wind samples at cached node/bone world positions, host shared-collision registration refresh) and `evaluate(EvaluationContext&, std::vector<BoneTransform>& outBoneTransforms)`. Hosts that evaluate both on one thread may call them back-to-back; UE calls `preUpdate` from `PreUpdate` and `evaluate` from `EvaluateSkeletalControl_AnyThread`.

### 4.4 Collision world, ground, and gathered shapes

Primitive collision limits (`SphericalLimit`, `CapsuleLimit`, `TaperedCapsuleLimit`, `BoxLimit`, `PlanarLimit`, `ConvexLimit`) remain core data types in `KawaiiPhysicsCollisionLimits.h`, stripped of editor GUIDs/reflection.

World collision (upstream `bAllowWorldCollision` sweeps):

```cpp
// Integration/CollisionWorld.h
struct CollisionFilter {
    uint64_t selfEntity = 0;                      // 0 = none; opaque host id
    std::span<const BoneReference> ignoreBones;
    std::span<const std::string> ignoreBonePrefixes;
};

struct SphereSweepQuery {
    Vec3 start, end;
    double radius = 0.0;
    bool multi = false;
    CollisionFilter filter;
};

struct CollisionHit {
    Vec3 location;
    Vec3 normal;
    double penetrationDepth = 0.0;
    bool startPenetrating = false;
    bool blocking = true;
    uint64_t entityId = 0;
    BoneIndex hitBone = kInvalidBone;
    std::string hitBoneName; // optional; host provides if available
};

class CollisionWorld {
public:
    virtual ~CollisionWorld() = default;
    virtual bool sweepSphere(const SphereSweepQuery&, std::vector<CollisionHit>& outHits) const = 0;
};
```

Hit filtering by self/bone/prefix may happen inside the adapter when the host can filter natively, or the engine can apply the portable filter; contract states hits must contain enough metadata (`entityId`, `hitBoneName`) for the engine to filter when requested. World collision channel/response settings (`bOverrideCollisionParams`, `CollisionChannelSettings`, `bIgnoreSelfComponent`) become portable plain config fields mapped to host-specific policy inside the adapter.

Ground sampling:

```cpp
// Integration/Ground.h
struct GroundHit {
    bool hit = false;
    bool noGround = false;
    Vec3 location;           // world
    Vec3 normal{0, 0, 1};    // world
    uint64_t componentId = 0; // optional host identity for tracking moving floors
};

class GroundProvider {
public:
    virtual ~GroundProvider() = default;
    virtual GroundHit sampleGround(uint64_t queryingEntity, const Transform& componentToWorld) const = 0;
};
```

This replaces `IKawaiiPhysicsGroundProvider`/`CharacterMovementComponent`/downward trace. The UE adapter maps `IKawaiiPhysicsGroundProvider` then `UCharacterMovementComponent::CurrentFloor` then trace. LabGL demo can provide a flat ground plane or ray query.

Gathered simple-world shapes:

- Core provides neutral shape conversion inputs: bounds (`BoxSphereBounds`), primitive/convex element descriptions (spheres/capsules/tapered/boxes/convex planes+vertices), and transforms. Implementations of `AppendBoundsLocalLimits`, `AppendConvexElemLocalLimit`, `AppendBodyLocalLimits`, `AppendPhysicsAssetLocalLimits`, `AppendFadedLocalLimits`, `AppendLocalLimitsTransformed` take neutral types.
- The UE sidecar (`Integration/UE`) holds `UPhysicsAsset`/`FKAggregateGeom`/`UWorld` overlap gathering and converts results into `SharedCollisionData`/`SimpleWorldCollisionDesc` before publishing to the core registry. The core's `SimpleWorldCollisionDesc` merge/ordering/ground-box transform helpers stay in `Library`.
- Core node-side consumer logic reads published `SharedCollisionData` from the registry/service. Host side is responsible for scheduling gathering/tick (UE subsystem, LabGL demo loop, tests fake).

### 4.5 Wind

```cpp
// Integration/Wind.h
struct WindSample {
    Vec3 direction; // world-space normalized direction
    double speed = 0.0;
    double minGust = 0.0;
    double maxGust = 0.0;
};

class WindProvider {
public:
    virtual ~WindProvider() = default;
    // Called on the allowed sampling thread (preUpdate) at world positions.
    virtual WindSample sampleWind(const Vec3& worldPosition) const = 0;
};
```

The engine samples center/per-bone positions in `preUpdate` and caches them for `evaluate`, matching upstream's game-thread/worker split. `ProceduralWind` math (sway/ripple/strength cycle/random noise/gust envelopes) stays in core and only needs the shared-publisher wind state provider/registry plus injected time/random values. Scene `WindDirectionalSource` is a UE adapter of `WindProvider`. LabGL supplies its own procedural/constant wind provider in `Integration/LabGL`.

Shared wind state structures (`SharedWindState`, `SharedPublisherState`, etc.) remain core plain data with opaque group keys (see 4.7).

### 4.6 External forces and curves

```cpp
// Integration/Curves.h
struct CurveSampleResult { float value = 0.0f; };

class Curve1D {
public:
    virtual ~Curve1D() = default;
    virtual bool isEmpty() const = 0;
    virtual float evaluate(float x, float defaultValue = 0.0f) const = 0;
};

class Curve3D {
public:
    virtual ~Curve3D() = default;
    virtual Vec3 evaluate(float x, Vec3 defaultValue = {}) const = 0;
};
```

A portable keyframe curve implementation may be provided by the library for users without a host curve system; UE adapters wrap `FRichCurve`/`FRuntimeFloatCurve`; LabGL adapters wrap its curve type or the portable curve. `FRuntimeFloatCurve` fields become `Curve1D*`/`std::shared_ptr<const Curve1D>` (or an owned portable curve) with clear nullable-empty semantics.

Force interface (portable analogue of `FKawaiiPhysics_ExternalForce`):

```cpp
// Integration/ExternalForce.h
struct ExternalForceContext {
    PhysicsNode& node;              // simulation state + conversion helpers
    const EvaluationContext& frame; // pose/services/time/motion
};

class ExternalForce {
public:
    virtual ~ExternalForce() = default;
    virtual std::unique_ptr<ExternalForce> clone() const = 0; // replaces FInstancedStruct copies
    virtual void initialize(const SkeletonView& skeleton, Services& services) {}
    virtual void preApply(ExternalForceContext&) {}
    virtual void apply(ModifyBone& bone, ExternalForceContext&, const Transform& boneTM) {}
    virtual void applyToVelocity(ModifyBone& bone, ExternalForceContext&, Vec3& inOutVelocity) {}
    virtual void postApply(ExternalForceContext&) {}
    virtual bool isDebugEnabled(bool inPersona = false) const { return false; }
    // common portable fields: enabled, applyDebug, ApplyBoneFilter/IgnoreBoneFilter,
    // ExternalForceSpace, RandomForceScaleRange, oneShot, runtimeInitialized, ownerTag (opaque uint64)
};
```

- Bone filters: `BoneReference` arrays; cache rebuild logic stays in core base class.
- Force space conversion helpers live on `PhysicsNode`/context and use `SkeletonView`/`PoseBuffer`/`ComponentMotion`.
- `ExternalOwner` (`TObjectPtr<UObject>`) becomes an opaque `uint64_t ownerTag` or disappears; UE sidecar can track owner UObjects externally for component add/remove helpers.
- `CustomExternalForce`: portable interface with `preApply(PhysicsNode&, ...)` / `apply(boneIndex, ...)` callbacks (or subclass of `ExternalForce` with user hook); UE `UKawaiiPhysics_CustomExternalForce` UObject wraps/delegates to it in the sidecar.
- Force container owned by `PhysicsNode` (`std::vector<std::unique_ptr<ExternalForce>>`) plus transient queue entries holding cloned forces/handles. One-shot removal/post-apply traversal logic becomes portable over this container.
- Gravity force reads `services.settings->worldGravity` and optionally a portable `GravityProvider` interface if character-specific gravity is needed; UE adapter supplies character gravity/scale. LabGL supplies configured gravity.

Randomness: `RandomSource` interface (`uniform01`, `range(lo,hi)`, `randomUnitVector`, `randomCone(direction, angle)`) is injected through `Services`. Core includes a deterministic default PRNG; tests seed it. This replaces `FMath::RandRange`, `FRandRange`, `VRand`, `VRandCone` and avoids hidden global state. Per-frame caching (e.g. wind noise sampled once per frame) uses `FrameTime::frameIndex`.

### 4.7 Shared collision and shared publisher protocol

Portable core owns the registry/state protocol (the non-UE part of `KawaiiPhysicsSharedCollisionSubsystem` and `KawaiiPhysicsSharedPublisherTypes`):

- **Opaque registry keys:** replace `(AActor family root + FGameplayTag)` with `SharedGroupKey`, an opaque value type owned by host/sidecar, e.g. `struct SharedGroupKey { uint64_t space = 0; uint64_t id = 0; }` with equality/hash. UE sidecar derives it from family root + mapped gameplay tag; LabGL/tests can use any pair. Source/provider/reader identities are opaque `uint64_t` ids assigned by the host/core.
- **SharedCollisionService / registry:** 
  ```cpp
  class SharedCollisionService {
  public:
      virtual ~SharedCollisionService() = default;
      // Publish a source slot snapshot for a group; entry/slot expiry uses FrameTime::frameIndex.
      virtual void publishCollision(SharedGroupKey, uint64_t sourceId, const SharedCollisionData&, uint64_t frame);
      virtual void removeCollisionSource(SharedGroupKey, uint64_t sourceId);
      virtual bool readMergedCollision(SharedGroupKey, SharedCollisionData& out) const = 0;
      // Shared publisher state/wind/gust protocol:
      virtual bool publishPublisherState(SharedGroupKey, uint64_t providerId, const SharedPublisherState&, uint64_t frame) = 0;
      virtual bool readPublisherState(SharedGroupKey, SharedPublisherState& out) const = 0;
      virtual void requestGust(SharedGroupKey, const GustRequest&) = 0; // queued protocol
      ...
  };
  ```
  A concrete `SharedCollisionRegistry` in `Library` can implement the lock-protected entries/slots/queries with no host dependency. The UE subsystem becomes a host adapter that owns/holds this registry, gathers shapes, supplies keys, and ticks. Simple-world gathering/trace/overlap/physics-asset conversion stays in UE sidecar; its neutral gathered-shape conversion math lives in `Library`.
- **Shared publisher node:** core provides node-independent `SharedPublisherHelper` (state accumulation, wind clock, pending requests, preset snapshot) operating on `SharedCollisionService` + `Services`; UE `FAnimNode_KawaiiPhysicsSharedPublisher` wraps it and adapts `FAnimNode_Base` lifecycle/tags/config.

### 4.8 Data, assets and configuration

Core data structs (plain C++ aggregates, no reflection macros):

- `SimulationSettings` (from `UKawaiiPhysicsDeveloperSettings`, without MCP/editor-only fields).
- `PhysicsSettings`, `PerAxisLimitAngle`, `SettingsMultiplier`, `PhysicsRootBoneSetting`, `ModifyBone` (`FKawaiiPhysicsModifyBone`), transient request/queue/state structs, runtime info structs.
- `CollisionLimitBase`, `SphericalLimit`, `CapsuleLimit`, `TaperedCapsuleLimit`, `BoxLimit`, `PlanarLimit`, `ConvexLimit`, `CollisionSourceType`, `CollisionLimitType`.
- `BoneConstraint` (`ModifyBoneConstraint`), `ModifyBoneConstraintData`, `ComplianceType`, regex-pattern helper data if kept.
- `LimitsData`, `BoneConstraintsData`, `Preset`, `WindPreset` and preset apply/match logic expressed as plain `std::optional`/field comparisons rather than `FProperty` reflection (preset property reflection UI stays UE-only).
- `SyncBone`/`SyncTarget`/`SyncTargetRoot` with portable curve references instead of `FRuntimeFloatCurve`.
- Wind dynamic params/presets/gust structs.

UE DataAssets (`UKawaiiPhysicsLimitsDataAsset`, `BoneConstraintsDataAsset`, `PresetDataAsset`, `WindPresetDataAsset`) live in `Integration/UE` as containers that convert to/from core plain data. `UDeveloperSettings` and gameplay tags live there too, reading config into `SimulationSettings` and mapping tags to `SharedGroupKey`. `FProperty` reflection helpers (`KawaiiPhysicsPropertyCompare.h`, property access in `KawaiiPhysicsLibrary`) are UE-only and excluded from core.

### 4.9 Diagnostics, logging, debug rendering

```cpp
enum class LogLevel { debug, info, warning, error };
class Logger { virtual void log(LogLevel, std::string_view category, std::string_view message) = 0; };
class DebugRenderer {
public:
    virtual void line(Vec3 a, Vec3 b, Color) = 0;
    virtual void sphere(Vec3 center, double radius, Color) = 0;
    // capsule/box/arrow/etc as needed
};
```

Core `NodeRuntimeInfo`, `RuntimeBoneInfo`, `RuntimeLimitInfo`, `RuntimeConstraintInfo` remain portable snapshot structs. UE debug draw/editor cache/console commands live in `Integration/UE`; LabGL debug renderer lives in `Integration/LabGL` or demo. Stats/profiling are optional hooks/no-ops in core; UE CSV/cycle stat instrumentation can be sidecar or compile-time adapter macros.

## 5. Portable engine API and state split

`FAnimNode_KawaiiPhysics` splits conceptually into:

- **`PhysicsNode`** (core, common): configuration fields mirroring upstream names/meaning (root bones, exclude bones, subdivision, physics settings, limits, constraints, sync bones, external forces, simulation space, gravity, wind settings, world/shared/simple-world collision config, transient queues, runtime debug/state caches) plus methods currently spread over the `AnimNode_KawaiiPhysics*.cpp` files:
  - `initialize(const SkeletonView&, Services&)`, `cacheBones(const SkeletonView&)`, `resetDynamics()`
  - `preUpdate(const PreUpdateContext&)`
  - `evaluate(EvaluationContext&, std::vector<BoneTransform>& outBoneTransforms)`
  - transient APIs (`requestTransientExternalForce`, gust, settings multiplier, stop/push; handle generation)
  - asset-data application functions that accept plain data (`applyLimitsData`, `applyBoneConstraintsData`, ...)
  - runtime info accessors/builders, collision query/source selection, etc.
- **`Integration/UE` anim node wrapper**: `FAnimNode_KawaiiPhysics : FAnimNode_SkeletalControlBase` owns a `PhysicsNode`, exposes UPROPERTY fields for editor/Blueprint (either mirrored fields or convert at boundaries), implements UE lifecycle overrides, maps `FComponentSpacePoseContext`/`FBoneContainer`/`FSkeletalMeshComponent` to contracts, translates UDataAsset/UPhysicsAsset/UMirrorDataTable into core data, injects UE services (world sweep, scene wind, subsystem, character gravity, developer settings), and forwards node API methods for Blueprint library.
- Upstream algorithm `.cpp` files keep names (`AnimNode_KawaiiPhysicsSimulation.cpp`, `AnimNode_KawaiiPhysicsCollision.cpp`, `AnimNode_KawaiiPhysicsModifyBones.cpp`, `AnimNode_KawaiiPhysicsSyncBone.cpp`, etc.) and implement `PhysicsNode` methods, preserving section/test structure for upstream diffs. Only UE-specific blocks (`#if WITH_EDITOR`, `USkeletalMeshComponent` reads, asset loops) are replaced by contract calls or moved to UE adapters.

Portable API should also provide host-facing convenience:
- `setRootBone(BoneReference)` / `setExcludeBones(...)` / settings setters or plain public config fields; `applyPreset(...)`.
- `getRuntimeInfo(NodeRuntimeInfo&)`.
- optional `resetDynamics()` / teleport hooks.

## 6. UE sidecar mapping (aspirational)

`src/KawaiiPhysics/Integration/UE/` contains (untested locally, built only behind an opt-in CMake flag):

| Upstream | Sidecar role |
|---|---|
| `AnimNode_KawaiiPhysics.{h,cpp}` wrapper/lifecycle/UE fields | `FAnimNode_SkeletalControlBase` adapter, pose/bone container adapters, services injection, UPROPERTY/Blueprint surface |
| `AnimNode_KawaiiPhysicsDebug.cpp` | UE DrawDebug/PDI implementation of `DebugRenderer` |
| `AnimNotifies/*` | UE notify classes calling portable node APIs |
| `KawaiiPhysicsLibrary.{h,cpp}` | Blueprint function library/property reflection/anim-node refs; pure helpers (`ResolveWindGustEnvelope`, `EvaluateEnvelopeAlpha01`, runtime-info builder) either re-export core or live in core |
| `KawaiiPhysicsCustomExternalForce.h`, `KawaiiPhysicsGroundProvider.h` | UObject/UINTERFACE adapters delegating to portable force/ground contracts |
| DataAssets (`Limits`, `BoneConstraints`, `Preset`, `WindPreset`), `DeveloperSettings`, tags | UDataAsset/UDeveloperSettings/native tags containers + conversion into core data/key types |
| `AnimNode_KawaiiPhysicsSharedPublisher.*`, `KawaiiPhysicsSharedPublisherTypes.*`, `SharedCollisionSubsystem.*` | UE anim node wrapper + world subsystem/gather/tick/simple-world overlap/ground/physics-asset conversion/registry hosting; portable protocols in core |
| `MirrorUtils`/`MirrorTableCache` | portable mirror math in core; `UMirrorDataTable` lookup/editor cache in sidecar |
| `KawaiiPhysics.h/.cpp`, `PropertyCompare.h`, `NodeWarning.h` | UE module/log glue, reflection compare, log macros in sidecar |

UE sidecar must not be a prerequisite for building/running/debugging the portable library or demo. Tests for it are deferred until a UE machine is available.

## 7. LabGL/demo boundary

The core engine has no rendering, window, input, GLTF, or LabGL dependency. The LabGL integration layer (optional target, never linked by `KawaiiPhysics` core) provides:

- **Skeleton/pose adapter:** maps the VRM/character skeleton to `SkeletonView`/`BoneReference` and `PoseBuffer`; drives procedural or recorded animation before `evaluate` and applies output bone transforms before skinning.
- **Collision/ground provider:** demo body colliders (capsules/spheres/planes for torso/legs), simple flat or scene ground; if needed, a LabGL mesh/ray query. Overlaps with real physics engine are a contingency; JoltPhysics via `FetchContent` would implement `CollisionWorld` or a rigid-body solver behind the same boundary, not leak into engine files.
- **Wind provider:** constant/gesture-driven or LabGL/engine-side procedural wind samples; procedural wind settings/presets are core.
- **Curves/assets/config:** demo constructs core structs from VRM data/hardcoded preset; no UE DataAsset required.
- **Debug renderer:** optional overlay lines/spheres/capsules for physics tuning and visual verification.
- **Camera/showcase harness:** `tron_demo` camera and sankey showcase integration entirely in `examples/` (or optional demo adapters), never in core headers.

If LabGL's math types are convenient for demo code, do conversions in the demo adapter; core public types stay project-owned and portable.

## 8. Threading, lifetime, determinism

- **Threads:** `preUpdate` is the host's allowed sampling phase (game thread for UE) used for scene-wind sampling and any host-thread-only setup; `evaluate` may run on a worker as upstream does, using only core state and injected services that are documented thread-safe. Transient request queues and shared collision/publisher registry use `std::mutex`/atomics; `PhysicsNode::evaluate` is not reentrant for the same node.
- **Lifetime:** services/skeleton/pose are non-owning and must outlive the call. Assets/curves/forces owned by the node or shared explicitly (`std::shared_ptr`). Transient forces are cloned into node-owned storage; custom force owner tracking is opaque (`ownerTag`) with host cleanup helpers. No raw `UObject*`/GC assumptions in core.
- **Time:** all time comes from `FrameTime` and node settings (`TimeScale`, `TargetFramerate`, substep settings); no `FPlatformTime`, `GFrameCounter` or world time reads. Optional `timeSeconds` supports shared clocks/gust real-time envelopes.
- **Randomness:** deterministic injected PRNG per node/default seeded; host can supply own `RandomSource`. Tests use fixed seeds; upstream goldens that depend on UE global random order are treated as behavioral references, not bitwise targets.
- **Error handling:** invalid bone names/indices resolve to `kInvalidBone` and are skipped like upstream; null optional services select no-op paths; errors reported through `Logger` and return status where upstream did bool/result enums. No exceptions expected across host boundaries; public API can be `noexcept` where practical.
- **Units/conventions:** keep upstream conventions: centimeters, seconds, degrees in settings (convert to radians internally), UE-compatible coordinate/rotation handedness so the same data yields the same poses after adaptation. Document the math conventions in `CoreTypes.h`.

## 9. Naming and porting mechanics

- Namespace: `KawaiiPhysics` for public library API/types; implementation details in `KawaiiPhysics::detail` or anonymous namespaces in `.cpp`. Avoid `F`/`U`/`T` prefixes in portable types; keep semantic names transformed mechanically (`FVector` -> `Vec3`, `FQuat` -> `Quat`, `FTransform` -> `Transform`, `FName`/`FString` bone names -> `std::string`, `TArray` -> `std::vector`, `TMap` -> ordered map/vector, `FRuntimeFloatCurve` -> `Curve1D`/portable curve, `FBoneReference` -> `BoneReference`, `FKawaiiPhysicsModifyBone` -> `ModifyBone` or keep `KawaiiPhysicsModifyBone` without prefix—decide during type task, document in PROVENANCE).
- Enum values/struct field names and algorithm comments stay as close to upstream as possible. Port in upstream file order; each hoisted file records upstream path + commit + transformation notes in `PROVENANCE.md`.
- `AnimNode_KawaiiPhysics.h`/`.cpp` split is the one significant reorganization; it should be recorded explicitly with a mapping of moved sections/functions. Other files should be relocated/renamed mechanically, not reorganized.

## 10. Consequences for follow-up tasks

- `t-layout` should encode the directory/target plan above, including optional `Integration/UE` off by default and `Integration/LabGL` as separate optional target; PROVENANCE draft should note the planned hoists and the `AnimNode` split.
- `t-arch-spec` should turn these into concrete headers (type definitions, method signatures, service lifetime rules) and a minimal build/usage flow.
- `t-core-scaffold` creates core types/math, contract headers, library target, fake/test adapters, and placeholders with no UE/LabGL includes.
- `t-core-types`/`t-core-external`/`t-core-sim`/`t-core-collision` port in upstream file order against contracts; any place needing a UE-only feature either gets a portable contract method or is deferred to `Integration/UE`.
- Tests can use in-memory `SkeletonView`, `PoseBuffer`, and fake providers; optionally extract fixtures/golden expectations from upstream `KawaiiPhysicsDev/Source/KawaiiPhysicsTests` without requiring UE.
