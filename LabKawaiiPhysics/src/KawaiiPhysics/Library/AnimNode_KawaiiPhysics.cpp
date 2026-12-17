#include "KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h"

#include <utility>

namespace KawaiiPhysics {

bool PhysicsNode::getWindSample(int32_t boneIndex, Vec3& outDirection, float& outSpeed) const {
    if (windSampleMode == WindSampleMode::PerBone) {
        if (boneIndex < 0) {
            return false;
        }
        const auto index = static_cast<std::size_t>(boneIndex);
        if (index >= windBoneDirections.size() || index >= windBoneSpeeds.size()) {
            return false;
        }
        if (windBoneSpeeds[index] < 0.0f) {
            return false;
        }
        outDirection = windBoneDirections[index];
        outSpeed = windBoneSpeeds[index];
        return true;
    }

    if (!hasWindCenterSample) {
        return false;
    }
    outDirection = windCenterDirection;
    outSpeed = windCenterSpeed;
    return true;
}

bool PhysicsNode::addExternalForce(ExternalForcePtr force) {
    if (!force) {
        return false;
    }
    if (cachedSkeleton && cachedServices) {
        force->initialize(*cachedSkeleton, *cachedServices);
    }
    externalForces.push_back(std::move(force));
    return true;
}

bool PhysicsNode::removeExternalForcesByOwner(uint64_t ownerTag) {
    bool removed = false;
    for (auto it = externalForces.begin(); it != externalForces.end();) {
        if (*it && (*it)->ownerTag == ownerTag) {
            it = externalForces.erase(it);
            removed = true;
        } else {
            ++it;
        }
    }
    return removed;
}

Transform PhysicsNode::spaceToComponentTransform(const EvaluationContext& frame, SimulationSpace space) const {
    switch (space) {
    case SimulationSpace::ComponentSpace:
        return Transform::identity();
    case SimulationSpace::WorldSpace:
        return frame.motion.componentToWorld.inverse();
    case SimulationSpace::BaseBoneSpace:
        return baseBoneSpace2ComponentSpace;
    }
    return Transform::identity();
}

Transform PhysicsNode::componentToSpaceTransform(const EvaluationContext& frame, SimulationSpace space) const {
    switch (space) {
    case SimulationSpace::ComponentSpace:
        return Transform::identity();
    case SimulationSpace::WorldSpace:
        return frame.motion.componentToWorld;
    case SimulationSpace::BaseBoneSpace:
        return baseBoneSpace2ComponentSpace.inverse();
    }
    return Transform::identity();
}

Vec3 PhysicsNode::convertSimulationSpaceVector(const EvaluationContext& frame, SimulationSpace from,
                                               SimulationSpace to, const Vec3& inVector) const {
    if (from == to) {
        return inVector;
    }
    const Vec3 componentVector = spaceToComponentTransform(frame, from).transformVector(inVector);
    return componentToSpaceTransform(frame, to).transformVector(componentVector);
}

Vec3 PhysicsNode::convertSimulationSpaceLocation(const EvaluationContext& frame, SimulationSpace from,
                                                 SimulationSpace to, const Vec3& inLocation) const {
    if (from == to) {
        return inLocation;
    }
    const Vec3 componentLocation = spaceToComponentTransform(frame, from).transformPosition(inLocation);
    return componentToSpaceTransform(frame, to).transformPosition(componentLocation);
}

Vec3 PhysicsNode::convertComponentVectorToSimulationSpace(const EvaluationContext& frame,
                                                          const Vec3& inVector) const {
    return convertSimulationSpaceVector(frame, SimulationSpace::ComponentSpace, simulationSpace, inVector);
}

Transform PhysicsNode::convertSimulationSpaceTransform(const EvaluationContext& frame,
                                                       SimulationSpace from, SimulationSpace to,
                                                       const Transform& inTransform) const {
    if (from == to) {
        return inTransform;
    }
    const Transform fromToComponent = spaceToComponentTransform(frame, from);
    const Transform componentToTarget = componentToSpaceTransform(frame, to);
    return componentToTarget * fromToComponent * inTransform;
}

} // namespace KawaiiPhysics
