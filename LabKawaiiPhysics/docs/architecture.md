# Architecture and public API sketch

Task: `t-arch-spec` (author)
Inputs: `docs/source-survey.md`, `docs/abstraction.md`, `docs/layout.md`, `PROVENANCE.md`.

## 1. Purpose

KawaiiPhysicsLib is a standalone C++20 library that ports the KawaiiPhysics bone dynamics engine (Verlet-style pseudo-physics with collision limits, bone constraints, sync bones, external forces, procedural wind and shared collision) out of Unreal Engine. It keeps upstream file/algorithm structure for future upstream merges while exposing a neutral API usable by any host (LabGL demo, UE sidecar, tests).

This document consolidates the decisions from the survey, abstraction and layout tasks and specifies the public API, runtime data flow, threading/determinism/error rules, and demo integration. It is a design specification, not an implementation.

## 1.1 Implementation status (release)

This document was originally written as a forward-looking design specification during survey/architecture. The shipped library follows the boundaries below; where the sketch mentions future fields or helper APIs, the actual public headers under `include/KawaiiPhysics/` are the source of truth.

Implemented in the portable core (no engine/LabGL/physics-engine dependency; `Threads` only):

- All neutral math/types, limits, angle limit solver, bone constraint types/plain data, sync bones, mirror utilities, simple-world helpers, shared collision registry, runtime info types.
- `PhysicsNode` chain construction/simulation (Verlet/damping/gravity/stiffness/length restore), spherical/capsule/tapered/box/planar/convex limits, cone/per-axis angle limits, planar constraint, bone constraints, ground collision via `GroundProvider`, world sweep via `CollisionWorld`, shared collision consumption, external-force pipeline (Basic/Curve/Gravity/Wind/ProceduralWind with dynamic params/gusts/presets), fixed-substep determinism.
- Host contracts in `include/KawaiiPhysics/Integration/`: `SkeletonView`, `PoseBuffer`, `EvaluationContext`/`Services`, `CollisionWorld`, `GroundProvider`, `WindProvider`, `Curve1D`/`Curve3D`, `ExternalForce` base, `SharedCollisionService`, `Diagnostics`/`Logger`/`RandomSource`.
- Portable unit tests (8 CTest targets) and installed CMake package (`KawaiiPhysics::KawaiiPhysics`); minimal consumer example in `docs/usage.md`.

Deferred upstream-parity items (tracked in `docs/review-core.md` and `docs/review-physics.md`): inter-bone/bridge/tip dummy subdivision bones; transient force/gust/settings-multiplier node request queues; shared publisher/wind adoption (Shared/Auto falls back to local synthesis); simple-world gathered non-ground shape consumer; per-bone physics settings curves; runtime limit/constraint reinit requests; enabling a disabled force via queued dynamic params (demo applies presets directly). The `Integration/UE` sidecar paths in `PROVENANCE.md` are aspirational mappings only and are not built or present locally (no UE installed); `KAWAIIPHYSICS_BUILD_UE_INTEGRATION` emits a warning and builds nothing.

Demo status (`examples/`): LabGL showcase + LabCamera camera, VRM loader via LabGeomVoxSplat-vendored cgltf/cgltf_vrm, CPU-skinned character renderer with live updates, VRoid skirt chains (`VrmPose`/`CharacterPhysics`), body capsule/sphere limits + hem constraints, procedural animation cycle, recorded clip playback (`examples/animations/skirt_sway.anim`, replay/loop controls), procedural wind presets/gusts and flat ground collision with runtime toggles. Captures and verification notes are under `docs/` (`demo-*.png`, `physics-verification.md`, `recorded-animation.md`, `review-physics.md`). Residual demo limitations: unlit shading/MToon fidelity, bone-point-only collision, Metal screenshot readback white/overexposed, interactive FPS unmeasured headlessly.

## 2. System overview

```text
┌──────────────────────────── Host integration (not in core) ────────────────────────────┐
│  UE sidecar (aspirational)              LabGL demo / tests / other hosts               │
│  FAnimNode_KawaiiPhysics wrapper        VRM/LabGL skeleton+pose adapter, providers,     │
│  DataAssets/tags/world subsystem        camera/showcase/debug renderer, curves         │
└───────────────┬─────────────────────────────────────────────┬──────────────────────────┘
                │ implements Integration contracts            │
                ▼                                             ▼
┌──────────────────────────── KawaiiPhysics portable library ────────────────────────────┐
│  include/KawaiiPhysics/Integration/  pure host contracts (SkeletonView, PoseBuffer,     │
│                                      EvaluationContext, Services, CollisionWorld,      │
│                                      GroundProvider, WindProvider, Curve1D/3D,         │
│                                      ExternalForce, SharedCollisionService, Logger)   │
│  include/src/KawaiiPhysics/Library/  engine data types, math, PhysicsNode, collision   │
│                                      solver, constraints, sync bones, built-in forces, │
│                                      procedural wind, shared collision registry,       │
│                                      runtime diagnostics                                │
└─────────────────────────────────────────────────────────────────────────────────────────┘
```

Rules:

- Core `Library` uses only project-neutral types (`KawaiiPhysics::Vec3`, `Quat`, `Transform`, `std::vector`, `std::string`, `std::mutex`, ...) and the standard library. No UE or LabGL headers/types, no Jolt dependency.
- Core includes contracts in `Integration/`; host adapters implement them. Contracts never include host SDKs.
- Upstream algorithm `.cpp` files keep upstream basenames in `src/KawaiiPhysics/Library/` (`AnimNode_KawaiiPhysicsSimulation.cpp`, `...Collision.cpp`, `...ModifyBones.cpp`, `...SyncBone.cpp`, etc.) so upstream diffs map cleanly. The UE wrapper, Blueprint library, DataAssets, notifies, subsystem gathering, tags and editor/debug code live in `Integration/UE` and are configured off by default; they are aspirational/untested locally.
- A real physics engine is not required. If a future feature needs one, JoltPhysics is the contingency, fetched with CMake `FetchContent` behind the integration boundary; it must never leak into `Library/`.

## 3. Public API sketch (illustrative, not compiled)

Headers are grouped under `include/KawaiiPhysics/Library/` (engine/types) and `include/KawaiiPhysics/Integration/` (host contracts). All portable symbols live in `namespace KawaiiPhysics`. Names below are intended as the target shape; `t-core-scaffold`/`t-core-*` may refine parameter types without changing the boundaries.

### 3.1 Core vocabulary

```cpp
namespace KawaiiPhysics {

using BoneIndex = int32_t;
inline constexpr BoneIndex kInvalidBone = -1;

struct Vec2 { double x = 0, y = 0; };
struct Vec3 { double x = 0, y = 0, z = 0; };
struct Quat { double x = 0, y = 0, z = 0, w = 1; };
struct Transform { Vec3 translation; Quat rotation; Vec3 scale{1, 1, 1}; };
struct Plane { Vec3 normal; double w = 0; };
struct Box { Vec3 min, max; };
struct Sphere { Vec3 center; double radius = 0; };
struct BoxSphereBounds { Vec3 origin; double boxExtent = 0, sphereRadius = 0; };
struct IntervalF { float min = 0, max = 0; };

// Engine enums mirror upstream semantics (neutral names):
enum class SimulationSpace : uint8_t { ComponentSpace, WorldSpace, BaseBoneSpace };
enum class ExternalForceSpace : uint8_t { ComponentSpace, WorldSpace, BoneSpace };
enum class PlanarConstraint : uint8_t { None, X, Y, Z };
enum class BoneForwardAxis : uint8_t { XPositive, XNegative, YPositive, YNegative, ZPositive, ZNegative };
enum class CollisionLimitType : uint8_t { None, Spherical, Capsule, Box, Planar, TaperedCapsule, Convex };
enum class CollisionSourceType : uint8_t { AnimNode, DataAsset, PhysicsAsset, Mirror, SimpleWorld, Shared };
enum class LimitAngleMode : uint8_t { Cone, PerAxis };
enum class ComplianceType : uint8_t { Concrete, Wood, Leather, Tendon, Rubber, Muscle, Fat };
enum class SimpleWorldCollisionSource : uint8_t { Local, Shared, Auto };
enum class WindSampleMode : uint8_t { NodeCenter, PerBone };
enum class SyncBoneDirection : uint8_t { Both, Positive, Negative, None };

} // namespace KawaiiPhysics
```

Geometry uses `double` precision matching UE5 `FVector`/`FTransform` semantics; simulation tuning parameters keep `float` where upstream uses `float`. Math helpers (`clamp`, `lerp`, `isFinite`, `degreesToRadians`, `...`) live in the core math header. Containers are standard C++ types; ordering-sensitive maps use ordered containers or vectors.

### 3.2 Skeleton and pose contracts

```cpp
namespace KawaiiPhysics {

struct BoneReference {
    std::string name;
    BoneIndex index = kInvalidBone;
};

struct BoneTransform {
    BoneIndex bone = kInvalidBone;
    Transform transform; // component-space transform
};

class SkeletonView {
public:
    virtual ~SkeletonView() = default;
    virtual int boneCount() const = 0;
    virtual std::string_view boneName(BoneIndex) const = 0;
    virtual BoneIndex parent(BoneIndex) const = 0;
    virtual Transform refPoseLocal(BoneIndex) const = 0;
    virtual BoneIndex findBone(std::string_view name) const = 0;
};

class PoseBuffer {
public:
    virtual ~PoseBuffer() = default;
    virtual Transform getLocalSpace(BoneIndex) const = 0;
    virtual void setLocalSpace(BoneIndex, const Transform&) = 0;
    virtual Transform getComponentSpace(BoneIndex) const = 0;
    virtual void setComponentSpace(BoneIndex, const Transform&) = 0;
};

inline bool initializeBoneReference(BoneReference& ref, const SkeletonView& skeleton);
// sets ref.index from ref.name; invalid name leaves kInvalidBone

} // namespace KawaiiPhysics
```

`BoneReference` replaces `FBoneReference` name + resolved index. Core owns conversion helpers between local and component space built on `SkeletonView`/`PoseBuffer`.

### 3.3 Frame, settings, services and evaluation contexts

```cpp
// Integration/Evaluation.h
struct FrameTime {
    double deltaTime = 0.0;
    double timeSeconds = 0.0;   // optional host clock for shared wind/gust timelines
    uint64_t frameIndex = 0;    // host frame counter (replaces GFrameCounter)
};

struct ComponentMotion {
    Transform componentToWorld;
    Vec3 moveTranslation;       // component movement since prior evaluation
    Quat moveRotation;
    bool isTeleport = false;
};

struct SimulationSettings {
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
    Vec3 worldGravity{0, 0, -980.0};
};

struct Services {
    const SimulationSettings* settings = nullptr;
    Logger* logger = nullptr;
    RandomSource* random = nullptr;
    CollisionWorld* collisionWorld = nullptr;
    GroundProvider* groundProvider = nullptr;
    WindProvider* windProvider = nullptr;
    SharedCollisionService* sharedCollision = nullptr;
    DebugRenderer* debugRenderer = nullptr;
};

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

`Services` fields are optional; null selects upstream's absent-service path (no world collision, no scene wind, no debug renderer, etc.). `Logger`/`RandomSource` should be supplied for deterministic logging/RNG; core has safe defaults/no-ops.

### 3.4 Physics node, configuration and lifecycle

A `PhysicsNode` is the portable counterpart of upstream `FAnimNode_KawaiiPhysics`'s settings/state/simulation. A host may have multiple nodes on one skeleton (e.g. hair, skirt, accessories), each with its own root/exclude bones and forces.

Configuration fields (public plain values, named close to upstream; examples):

```cpp
class PhysicsNode {
public:
    // --- Chain construction / bones ---
    BoneReference rootBone;
    std::vector<BoneReference> excludeBones;
    std::vector<RootBoneSetting> additionalRootBones; // root + optional override excludes
    BoneReference simulationBaseBone;                 // for BaseBoneSpace
    SimulationSpace simulationSpace = SimulationSpace::ComponentSpace;
    float dummyBoneLength = 0.0f;
    int boneSubdivisionCount = 0;
    bool boneSubdivisionCollisionOnly = true;
    bool boneSubdivisionDensifyByRadius = false;
    int boneConstraintSubdivisionCount = 0;
    float boneConstraintSubdivisionFeedbackScale = 1.0f;

    // --- Core simulation settings ---
    PhysicsSettings physicsSettings;
    int targetFramerate = 60;
    float timeScale = 1.0f;
    int warmUpFrames = 0;
    bool useWarmUpWhenResetDynamics = true;
    float teleportDistanceThreshold = 300.0f;
    float teleportRotationThreshold = 10.0f;
    Vec3 skelCompMoveScale{1, 1, 1};
    bool updatePhysicsSettingsInGame = true;
    bool resetBoneTransformWhenBoneNotFound = false;

    // --- Limits / constraints / sync ---
    std::vector<SphericalLimit> sphericalLimits;
    std::vector<CapsuleLimit> capsuleLimits;
    std::vector<TaperedCapsuleLimit> taperedCapsuleLimits;
    std::vector<BoxLimit> boxLimits;
    std::vector<PlanarLimit> planarLimits;
    std::vector<ModifyBoneConstraint> boneConstraints;
    int boneConstraintIterationCountBeforeCollision = 1;
    int boneConstraintIterationCountAfterCollision = 1;
    bool autoAddChildDummyBoneConstraint = true;
    std::vector<SyncBone> syncBones;

    // --- Gravity / wind / external forces ---
    Vec3 gravity{0, 0, 0};
    bool useLegacyGravity = false;
    bool useDefaultGravityZProjectSetting = false;
    bool useWorldSpaceGravity = true;
    bool enableWind = false;
    float windScale = 1.0f;
    float windDirectionNoiseAngle = 0.0f;
    WindSampleMode windSampleMode = WindSampleMode::NodeCenter;
    std::vector<ExternalForcePtr> externalForces; // owned polymorphic forces

    // --- World / shared / simple-world collision options ---
    bool allowWorldCollision = false;
    bool overrideCollisionParams = false;
    CollisionChannelSettings collisionChannelSettings;
    bool ignoreSelfComponent = true;
    std::vector<BoneReference> ignoreBones;
    std::vector<std::string> ignoreBoneNamePrefix;
    bool useSharedCollision = false;
    SharedCollisionMode sharedCollisionSource = SharedCollisionSource::Local;
    SharedGroupKey sharedCollisionGroupTag; // opaque host key
    bool useSimpleWorldCollision = false;
    SimpleWorldCollisionSource simpleWorldCollisionSource = SimpleWorldCollisionSource::Local;
    float simpleWorldCollisionGatherInterval = 0.2f;
    std::vector<CollisionObjectType> simpleWorldCollisionObjectTypes;
    bool overrideSimpleWorldCollisionGatherRadius = false;
    float simpleWorldCollisionGatherRadius = 200.0f;
    bool simpleWorldCollisionGroundCollision = true;
    SimpleWorldConvexFallbackShape simpleWorldCollisionConvexFallbackShape = SimpleWorldConvexFallbackShape::ConvexHull;
    SimpleWorldSkeletalMeshCollision simpleWorldCollisionSkeletalMeshCollision = SimpleWorldSkeletalMeshCollision::None;
    SimpleWorldGatherScope simpleWorldCollisionGatherScope = SimpleWorldGatherScope::SkeletalMeshComponent;
    bool simpleWorldCollisionGatherFamilyMembers = false;
    // ... remaining upstream collision/options fields exposed as portable config ...

    // --- Lifecycle ---
    bool initialize(const SkeletonView& skeleton, Services& services);
    void cacheBones(const SkeletonView& skeleton);
    void resetDynamics();

    // Host-thread sampling phase (e.g. UE PreUpdate / LabGL game loop before evaluate):
    void preUpdate(const PreUpdateContext& context);

    // Main update: simulates chains and writes modified component-space transforms.
    // Returns false only for catastrophic misuse; recoverable issues log/return status.
    bool evaluate(EvaluationContext& context, std::vector<BoneTransform>& outBoneTransforms);

    // --- Runtime data application (plain data; asset wrappers are sidecars) ---
    void applyLimitsData(const LimitsData& limits);
    void applyBoneConstraintsData(const BoneConstraintsData& constraints);
    void applyPreset(const PresetData& preset, const PresetApplyOptions& options = {});
    void applyMirrorLimits(const MirrorData& mirror); // host/adaptor provides neutral mirror mapping

    // --- External force management ---
    bool addExternalForce(std::unique_ptr<ExternalForce> force);
    bool removeExternalForcesByOwner(uint64_t ownerTag);
    void clearExternalForces();
    int externalForceCount() const;

    // --- Transient effects (thread-safe request APIs, upstream parity) ---
    TransientHandle requestTransientExternalForce(std::unique_ptr<ExternalForce> force, float lifetimeSeconds);
    TransientHandle requestTransientGust(const GustRequest& request); // strength/times/direction/inherit
    void requestStopTransientExternalForce(TransientHandle handle, float blendOutTime);
    TransientHandle requestStartSettingsMultiplier(const SettingsMultiplier& scale, const SettingsMultiplierTiming& timing);
    bool requestPushSettingsMultiplier(const SettingsMultiplier& scale, float alpha, TransientHandle handle,
                                      int leaseEvaluations = 0, float leaseExpireBlendOutTime = 0.2f);
    void requestStopSettingsMultiplier(TransientHandle handle, float blendOutTime);

    // --- Runtime diagnostics / queries ---
    void buildRuntimeInfo(RuntimeNodeInfo& outInfo) const;
    int simpleWorldColliderCount() const;
    bool isEvaluated() const;
    // ... accessors/read-only queries as needed by hosts/tests ...
};
```

Not all fields need to be public forever; this sketch mirrors upstream's data-oriented node config so algorithm ports remain straightforward. Generic property reflection/Blueprint accessors are UE sidecar concerns and not core. `PhysicsNode` owns its simulation state (`modifyBones`, per-node caches, transient queues, shared registry handles, derived constraint data, interpolated pose/output state) privately/internal to the library.

### 3.5 External forces and curves

```cpp
struct ExternalForceContext {
    PhysicsNode& node;
    const EvaluationContext& frame;
};

class ExternalForce {
public:
    virtual ~ExternalForce() = default;
    virtual std::unique_ptr<ExternalForce> clone() const = 0;
    virtual void initialize(const SkeletonView& skeleton, Services& services) {}
    virtual void preApply(ExternalForceContext&) {}
    virtual void apply(ModifyBone& bone, ExternalForceContext&, const Transform& boneTM) {}
    virtual void applyToVelocity(ModifyBone& bone, ExternalForceContext&, Vec3& inOutVelocity) {}
    virtual void postApply(ExternalForceContext&) {}
    virtual bool isDebugEnabled(bool inPersona = false) const { return false; }

    // Common portable properties (exposed via base or accessors):
    bool enabled = true;
    bool drawDebug = false;
    std::vector<BoneReference> applyBoneFilter;
    std::vector<BoneReference> ignoreBoneFilter;
    ExternalForceSpace forceSpace = ExternalForceSpace::WorldSpace;
    IntervalF randomForceScaleRange{1.0f, 1.0f};
    uint64_t ownerTag = 0;   // opaque replacement for ExternalOwner
    bool isOneShot = false;
};

// Built-in concrete forces:
class ExternalForceBasic;    // constant/interval force with Curve1D rate curve
class ExternalForceCurve;    // curve-driven force (Curve1D/Curve3D)
class ExternalForceGravity;  // gravity/override/character gravity via services/settings
class ExternalForceWind;     // scene wind from injected WindProvider samples
class ExternalForceProceduralWind; // portable wind generator + shared wind protocol

// Custom host force can derive from ExternalForce; UE UObject wrapper delegates to it.

class Curve1D { public: virtual ~Curve1D() = default; virtual bool isEmpty() const = 0;
                virtual float evaluate(float x, float defaultValue = 0.0f) const = 0; };
class Curve3D { public: virtual ~Curve3D() = default;
                virtual Vec3 evaluate(float x, Vec3 defaultValue = {}) const = 0; };
```

Owned force arrays use `std::unique_ptr<ExternalForce>` with `clone()` for transient copies (replacing `TArray<FInstancedStruct>` copies). `ownerTag` replaces `UObject` ownership; UE sidecar maps `ownerTag`/component cleanup externally. Core provides portable built-in forces; a portable keyframe curve implementation is provided for hosts without native curves.

### 3.6 Collision, ground, wind and shared services

```cpp
struct CollisionFilter {
    uint64_t selfEntity = 0;
    std::span<const BoneReference> ignoreBones;
    std::span<const std::string> ignoreBonePrefixes;
};
struct SphereSweepQuery { Vec3 start, end; double radius = 0; bool multi = false; CollisionFilter filter; };
struct CollisionHit {
    Vec3 location; Vec3 normal; double penetrationDepth = 0; bool startPenetrating = false;
    bool blocking = true; uint64_t entityId = 0; BoneIndex hitBone = kInvalidBone; std::string hitBoneName;
};
class CollisionWorld {
public:
    virtual ~CollisionWorld() = default;
    virtual bool sweepSphere(const SphereSweepQuery&, std::vector<CollisionHit>& outHits) const = 0;
};

struct GroundHit { bool hit = false, noGround = false; Vec3 location; Vec3 normal{0, 0, 1}; uint64_t componentId = 0; };
class GroundProvider {
public:
    virtual GroundHit sampleGround(uint64_t queryingEntity, const Transform& componentToWorld) const = 0;
};

struct WindSample { Vec3 direction; double speed = 0; double minGust = 0, maxGust = 0; };
class WindProvider {
public:
    virtual WindSample sampleWind(const Vec3& worldPosition) const = 0;
};

class SharedCollisionService {
public:
    virtual void publishCollision(SharedGroupKey group, uint64_t sourceId, const SharedCollisionData&, uint64_t frame) = 0;
    virtual void removeCollisionSource(SharedGroupKey group, uint64_t sourceId) = 0;
    virtual bool readMergedCollision(SharedGroupKey group, SharedCollisionData& out) const = 0;
    virtual bool publishPublisherState(SharedGroupKey group, uint64_t providerId, const SharedPublisherState&, uint64_t frame) = 0;
    virtual bool readPublisherState(SharedGroupKey group, SharedPublisherState& out) const = 0;
    virtual void requestGust(SharedGroupKey group, const GustRequest&) = 0;
    // registry entry/slot lifecycle/expiry helpers as specified by core implementation
};
```

Core provides a concrete thread-safe `SharedCollisionRegistry` implementing `SharedCollisionService` (upstream entry/slot/merge/expiry protocol) with opaque `SharedGroupKey`; UE world subsystem/LabGL demo host adapters supply gathering/ticks and group keys. Collision limit shapes (`SphericalLimit`, `CapsuleLimit`, `TaperedCapsuleLimit`, `BoxLimit`, `PlanarLimit`, `ConvexLimit`) and simple-world conversion/merge helpers are core; UE `UPhysicsAsset`/`FKAggregateGeom`/overlap gathering conversion is sidecar.

### 3.7 Data, diagnostics and helpers

- Plain data structs replace UDataAssets: `LimitsData`, `BoneConstraintsData`, `PresetData`, `PresetApplyOptions`, `WindPreset`/wind params/gusts, `RootBoneSetting`, `PhysicsSettings`, `PerAxisLimitAngle`, `SettingsMultiplier`, `SyncBone`/`SyncTarget*`, `RuntimeNodeInfo`/`RuntimeBoneInfo`/`RuntimeLimitInfo`/`RuntimeConstraintInfo`, collision/descriptor structs. `PresetApplyOptions` uses booleans/enums in place of `FProperty` classification.
- Pure helper APIs in core `Library/KawaiiPhysicsLibrary.h`: `ResolveWindGustEnvelope`, `EvaluateEnvelopeAlpha01`, envelope evaluation used by temporary effects, runtime-info builder, settings-multiplier request builder (name/namespace to be fixed during port; keep upstream signatures with neutral types).
- Diagnostics contracts: `Logger` (`debug/info/warning/error`), `RandomSource` (`uniform01`, `range`, `randomUnitVector`, `randomCone`), `DebugRenderer` (`line`, `sphere`, capsule/box/arrow as needed). Core formats node context from portable names/indices; UE log macros/debug drawing stay sidecar.

## 4. Runtime data flow and update order

Per evaluation of one `PhysicsNode`:

1. **Host setup/init:** host provides `SkeletonView` and `Services`. `initialize` resolves `BoneReference`s, applies plain limits/constraints/preset data, initializes built-in/attached forces, resets simulation state/substep accumulator/transient queues, and establishes caches (upstream `Initialize_AnyThread` semantics).
2. **`preUpdate` (host-thread sampling phase):**
   - Cache any game-thread-only data the host adapter exposes through services (UE scene wind sampling at cached node/bone world positions using `WindProvider`; LabGL providers can be sampled directly here or inside `evaluate` if single-threaded — contract requires sampling on the host's `preUpdate` call for parity).
   - Refresh/register shared-collision/shared-publisher reader state as needed via `SharedCollisionService`.
   - Cache component motion state used for teleport/gravity/wind transforms.
3. **`evaluate` (may be worker thread in UE):**
   - Read current pose/component motion; determine teleport/skip flags and delta time (fixed substep planning, time scale, warm-up, zero-dt paths).
   - Consume queued transient external forces/gusts/settings multipliers; compute effective per-bone settings (temporary multipliers and curves).
   - Rebuild/reinit derived data when requested/config changed: `ModifyBones` chains from root/exclude bones, dummy/subdivision/bridge bones, sync-target links, merged constraints, limit caches, shared/simple-world collision shape caches, force filter caches.
   - Simulate each fixed substep/iteration: update pose targets and world/component-space transforms; apply gravity/simple force/wind/external forces; Verlet integration with damping/stiffness; apply angle/planar/length limits and bone constraints; resolve spherical/capsule/tapered/box/planar/convex limits, sync bones, collision-only/bridge dummies, ground/world/shared/simple-world collision; feed back constraint/dummy corrections; handle warm-up and teleport branches.
   - Finalize output locations/interpolation (`OutputLocation` / component-space transforms), write `BoneTransform` outputs, update runtime-info/diagnostic caches, and apply one-shot removal/pre/post force lifecycle.
4. **Host post-step:** apply output bone transforms to pose/skinning (UE pose output/LabGL skin matrices), render/debug, optionally record metrics/captures.

`resetDynamics()` clears dynamic state and schedules warm-up per settings. Request APIs for transient forces/gusts/multipliers are queue-based and safe to call from other threads relative to `evaluate`; they are consumed at defined points inside evaluation matching upstream semantics (once per evaluation, not per substep).

## 5. Threading, determinism, lifetime and error handling

- **Threading contract:** `preUpdate` is the host-allowed sampling phase (UE game thread); `evaluate` may run on an animation worker and must only touch node/core state and injected services documented safe for that phase. Transient queues and shared registry use `std::mutex`/atomics; `PhysicsNode` itself is not concurrently evaluable for the same node. Host services that are game-thread-only must not be called from `evaluate`; their sampled values are carried in caches prepared by `preUpdate`.
- **Time/frame:** all time comes from `FrameTime` and node settings (`timeScale`, `targetFramerate`, fixed-substep settings); no host clock/frame-counter globals. `frameIndex` keys frame-level caches/expiry. Optional `timeSeconds` supports shared clocks/gust real-time envelopes.
- **Determinism:** core uses an injected `RandomSource` (default deterministic seeded per-node PRNG; hosts can seed or supply their own), avoids global RNG/static mutable state except handle-id atomic. Algorithmic results should be reproducible for a fixed skeleton/pose/config/time/random sequence within floating-point tolerance; upstream golden tests inform expected behavior though UE global-random sequences are not bitwise targets.
- **Lifetime/ownership:** `SkeletonView`, `PoseBuffer`, `Services`, curves/providers are non-owning and must outlive calls; nodes/forces own their data and transient copies; shared registry entries are thread-safe and expire by host/engine frame counters. No `UObject`/GC assumptions in core. `ownerTag` is an opaque host cleanup key.
- **Error handling and validation:** missing/invalid bones resolve to `kInvalidBone` and are skipped/logged like upstream; invalid/NaN times/settings are clamped or rejected per upstream safeguards; null optional services select no-op paths; missing providers mean no collision/wind/ground. API returns bool/status/enums for user-facing operations where upstream does; no exceptions escape public host boundaries. Logger reports warnings once per node where upstream guards repeated warnings.
- **Units/conventions:** centimeters, seconds, degrees in settings (converted internally), upstream-compatible coordinate/rotation/scale semantics (documented in core math header). Non-uniform scale approximation and transform-scale stripping behavior follow upstream limit/transform code.

## 6. Demo integration flow (LabGL showcase)

The demo uses a VRoid character with a skirt/dress from `~/assets/VRM/vrm-samples/vroid` loaded via `~/lab/LabGeomVoxSplat` cgltf-vrm, rendered in the LabGL showcase harness following `~/lab/sankey` integration and `tron_demo` camera handling.

```text
VRM file (cgltf-vrm)
   │ load meshes/materials/skin/skeleton/humanoid info
   ▼
Demo character model (LabGL buffers, skeleton, skin weights, bind/rest transforms)
   │
   ├─ Procedural/recorded animation writes pose bone local transforms (and root/component motion)
   │        │
   │        ▼
   │   Demo SkeletonView + PoseBuffer adapters (names/parents/ref pose/current pose/componentToWorld)
   │        │
   │        ▼
   │   KawaiiPhysics::PhysicsNode(s) configured for skirt/dress bone chains:
   │     root/exclude bones, physics settings, subdivision, angle limits,
   │     body collision capsules/spheres/planes (driven by animation bones),
   │     bone constraints, sync bones (optional), gravity, external forces/wind,
   │     ground/collision providers
   │        │
   │        ├─ preUpdate(EvaluationContext services: WindProvider, GroundProvider,
   │        │              CollisionWorld/collision providers, Logger, RandomSource)
   │        └─ evaluate(...) → output BoneTransform list for physics-modified bones
   │        │
   │        ▼
   └─ Demo applies output component-space transforms back to pose, computes final
      local transforms/skinning matrices, uploads/renders skinned character via LabGL
      showcase; optional debug renderer draws simulated bones/colliders/forces.
```

Notes:

- The demo adapts the VRM skeleton into `SkeletonView`/`BoneReference`/`PoseBuffer`; it maps VRM coordinate/rest pose conventions to core conventions in the adapter, not in engine code. Skirt/dress chains are discovered from skeleton/humanoid names or configured bone lists; body colliders follow torso/leg bone poses.
- Procedural animation (first phase) computes simple body sway/rotation/leg or hip motion per frame and writes the input pose; later a recorded animation sequence drives the same pose path. Per-frame order: animate pose -> `preUpdate` -> `evaluate` -> apply outputs -> skin/render.
- Providers are demo implementations of contracts: flat/ground-height `GroundProvider`, optional lab wind `WindProvider`, body colliders as core limits or `CollisionWorld` for scene obstacles. No UE DataAssets/reflection are used; demo config constructs core plain structs directly (optionally loading saved portable settings later).
- Camera/showcase harness/input/capture stays in `examples/`/optional `Integration/LabGL` adapters. Core library never includes LabGL. If a contingency needs real rigid-body/collision behavior, a Jolt-backed provider/adapter would sit here or in an optional target behind `FetchContent`, not inside `Library/`.

## 7. Verification and mergeability

- Unit tests live in `tests/` using in-memory `SkeletonView`/`PoseBuffer`/services fakes: types/value semantics, angle limits, force responses, simulation invariants/determinism, collision/constraint behavior, shared registry protocol, header self-containment. Upstream `KawaiiPhysicsDev` tests and goldens are behavioral references.
- Each hoisted/split file follows `PROVENANCE.md`; core headers/sources carry no UE/LabGL names/includes. Sidecar UE files stay isolated/off by default and are clearly marked aspirational/temporarily untested locally.
- Review gate `r-survey` should check this architecture against the charter: neutral reusable C++ library, upstream mergeability, asset/DataAsset/Blueprint integration correctly pushed to sidecar, no hard physics dependency, clear seam for LabGL demo and future UE contribution.
