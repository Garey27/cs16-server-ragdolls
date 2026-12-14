#pragma once

#include "ragdoll_core/types.h"
#include <cstddef>
#include <cstdint>

namespace ragdoll {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kRadToDeg = 180.0f / kPi;
constexpr float kHlToMeters = 0.0254f;
constexpr float kMetersToHl = 1.0f / kHlToMeters;

float Dot(const Vec3& a, const Vec3& b);
Vec3 Cross(const Vec3& a, const Vec3& b);
float LengthSq(const Vec3& v);
float Length(const Vec3& v);
Vec3 Normalize(const Vec3& v);
Vec3 Lerp(const Vec3& a, const Vec3& b, float t);

Vec3 TransformPoint(const Mat3x4& m, const Vec3& p);
Vec3 TransformVector(const Mat3x4& m, const Vec3& v);
Mat3x4 ConcatTransforms(const Mat3x4& a, const Mat3x4& b);
Mat3x4 InverseRigid(const Mat3x4& m);

void AngleQuaternionRad(const float anglesRad[3], Quat& out);
void QuaternionMatrix(const Quat& q, Mat3x4& out);
Quat MatrixToQuaternion(const Mat3x4& m);
Quat QuatSlerp(const Quat& a, const Quat& b, float t);
Quat QuatNormalize(const Quat& q);
Quat QuatMul(const Quat& a, const Quat& b);

// GoldSrc AngleMatrix (studio_util.cpp:21-49)
void GoldSrcAngleMatrix(const float anglesDeg[3], Mat3x4& out);

// GoldSrc StudioSetUpTransform rotation matrix (negates pitch before AngleMatrix)
void StudioAnglesToMatrix(const float netAnglesDeg[3], Mat3x4& out);

// Exact inverse of StudioAnglesToMatrix: converts orthonormal 3x4 basis to GoldSrc net pev->angles
void MatrixToStudioAngles(const Mat3x4& m, const Vec3* prevAnglesDeg, Vec3& outAnglesDeg);

float NormalizeAngleDeg(float a);
uint32_t ComputeCrc32(const void* data, size_t len);

} // namespace ragdoll
