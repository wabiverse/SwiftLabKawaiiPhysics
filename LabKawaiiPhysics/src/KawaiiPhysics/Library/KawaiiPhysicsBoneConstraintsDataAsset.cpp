#include "KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintsDataAsset.h"

namespace KawaiiPhysics {

std::vector<ModifyBoneConstraint> BoneConstraintsData::generateBoneConstraints() const {
    std::vector<ModifyBoneConstraint> constraints;
    constraints.reserve(boneConstraintsData.size());
    for (const ModifyBoneConstraintData& data : boneConstraintsData) {
        ModifyBoneConstraint constraint;
        constraint.bone1 = data.boneReference1;
        constraint.bone2 = data.boneReference2;
        constraint.overrideCompliance = data.overrideCompliance;
        constraint.complianceType = data.complianceType;
        constraint.excludeFromSubdivision = data.excludeFromSubdivision;
        constraints.push_back(constraint);
    }
    return constraints;
}

} // namespace KawaiiPhysics
