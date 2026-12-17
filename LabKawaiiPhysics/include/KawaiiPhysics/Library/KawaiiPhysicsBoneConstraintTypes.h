#pragma once

#include <KawaiiPhysics/Integration/Skeleton.h>

#include <cstdint>

namespace KawaiiPhysics {

enum class ComplianceType : uint8_t {
    Concrete,
    Wood,
    Leather,
    Tendon,
    Rubber,
    Muscle,
    Fat,
};

// Port of FModifyBoneConstraint. Constraint length is initialized from the
// resolved bone positions when the chain is built.
struct ModifyBoneConstraint {
    BoneReference bone1;
    BoneReference bone2;
    bool overrideCompliance = false;
    ComplianceType complianceType = ComplianceType::Leather;
    bool excludeFromSubdivision = false;
    int32_t modifyBoneIndex1 = -1;
    int32_t modifyBoneIndex2 = -1;
    float length = -1.0f;
    bool isDummy = false;
    float lambda = 0.0f;

    bool operator==(const ModifyBoneConstraint& other) const {
        const bool bonesSame = (bone1.name == other.bone1.name && bone2.name == other.bone2.name) ||
                               (bone1.name == other.bone2.name && bone2.name == other.bone1.name);
        return bonesSame && complianceType == other.complianceType;
    }
    bool isBoneReferenceValid() const { return modifyBoneIndex1 >= 0 && modifyBoneIndex2 >= 0; }
    bool isValid() const { return length > 0.0f; }
};

struct ModifyBoneConstraintData {
    BoneReference boneReference1;
    BoneReference boneReference2;
    bool overrideCompliance = false;
    ComplianceType complianceType = ComplianceType::Leather;
    bool excludeFromSubdivision = false;

    void updateFrom(const ModifyBoneConstraint& constraint) {
        boneReference1 = constraint.bone1;
        boneReference2 = constraint.bone2;
        overrideCompliance = constraint.overrideCompliance;
        complianceType = constraint.complianceType;
        excludeFromSubdivision = constraint.excludeFromSubdivision;
    }
};

struct RegexPatternBoneSet {
    std::string regexPatternBone1;
    std::string regexPatternBone2;
};

} // namespace KawaiiPhysics
