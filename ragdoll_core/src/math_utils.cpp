#include "ragdoll_core/math_utils.h"

#include <algorithm>
#include <cmath>

namespace ragdoll {

float Dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 Cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

float LengthSq(const Vec3& v) {
    return Dot(v, v);
}

float Length(const Vec3& v) {
    return std::sqrt(LengthSq(v));
}

Vec3 Normalize(const Vec3& v) {
    const float len = Length(v);
    if (len < 1e-8f) {
        return {0.0f, 0.0f, 1.0f};
    }
    return v / len;
}

Vec3 Lerp(const Vec3& a, const Vec3& b, float t) {
    return {
        a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t,
        a.z + (b.z - a.z) * t
    };
}

Vec3 TransformPoint(const Mat3x4& m, const Vec3& p) {
    return {
        m.m[0][0] * p.x + m.m[0][1] * p.y + m.m[0][2] * p.z + m.m[0][3],
        m.m[1][0] * p.x + m.m[1][1] * p.y + m.m[1][2] * p.z + m.m[1][3],
        m.m[2][0] * p.x + m.m[2][1] * p.y + m.m[2][2] * p.z + m.m[2][3]
    };
}

Vec3 TransformVector(const Mat3x4& m, const Vec3& v) {
    return {
        m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z,
        m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z,
        m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z
    };
}

Mat3x4 ConcatTransforms(const Mat3x4& a, const Mat3x4& b) {
    Mat3x4 out;
    for (int i = 0; i < 3; ++i) {
        out.m[i][0] = a.m[i][0] * b.m[0][0] + a.m[i][1] * b.m[1][0] + a.m[i][2] * b.m[2][0];
        out.m[i][1] = a.m[i][0] * b.m[0][1] + a.m[i][1] * b.m[1][1] + a.m[i][2] * b.m[2][1];
        out.m[i][2] = a.m[i][0] * b.m[0][2] + a.m[i][1] * b.m[1][2] + a.m[i][2] * b.m[2][2];
        out.m[i][3] = a.m[i][0] * b.m[0][3] + a.m[i][1] * b.m[1][3] + a.m[i][2] * b.m[2][3] + a.m[i][3];
    }
    return out;
}

Mat3x4 InverseRigid(const Mat3x4& in) {
    Mat3x4 out;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            out.m[i][j] = in.m[j][i];
        }
    }
    const Vec3 t = in.Translation();
    out.m[0][3] = -(out.m[0][0] * t.x + out.m[0][1] * t.y + out.m[0][2] * t.z);
    out.m[1][3] = -(out.m[1][0] * t.x + out.m[1][1] * t.y + out.m[1][2] * t.z);
    out.m[2][3] = -(out.m[2][0] * t.x + out.m[2][1] * t.y + out.m[2][2] * t.z);
    return out;
}

void AngleQuaternionRad(const float anglesRad[3], Quat& out) {
    const float sy = std::sin(anglesRad[2] * 0.5f);
    const float cy = std::cos(anglesRad[2] * 0.5f);
    const float sp = std::sin(anglesRad[1] * 0.5f);
    const float cp = std::cos(anglesRad[1] * 0.5f);
    const float sr = std::sin(anglesRad[0] * 0.5f);
    const float cr = std::cos(anglesRad[0] * 0.5f);

    out.x = sr * cp * cy - cr * sp * sy;
    out.y = cr * sp * cy + sr * cp * sy;
    out.z = cr * cp * sy - sr * sp * cy;
    out.w = cr * cp * cy + sr * sp * sy;
}

void QuaternionMatrix(const Quat& q, Mat3x4& out) {
    out.m[0][0] = 1.0f - 2.0f * q.y * q.y - 2.0f * q.z * q.z;
    out.m[1][0] = 2.0f * q.x * q.y + 2.0f * q.w * q.z;
    out.m[2][0] = 2.0f * q.x * q.z - 2.0f * q.w * q.y;

    out.m[0][1] = 2.0f * q.x * q.y - 2.0f * q.w * q.z;
    out.m[1][1] = 1.0f - 2.0f * q.x * q.x - 2.0f * q.z * q.z;
    out.m[2][1] = 2.0f * q.y * q.z + 2.0f * q.w * q.x;

    out.m[0][2] = 2.0f * q.x * q.z + 2.0f * q.w * q.y;
    out.m[1][2] = 2.0f * q.y * q.z - 2.0f * q.w * q.x;
    out.m[2][2] = 1.0f - 2.0f * q.x * q.x - 2.0f * q.y * q.y;

    out.m[0][3] = 0.0f;
    out.m[1][3] = 0.0f;
    out.m[2][3] = 0.0f;
}

Quat QuatNormalize(const Quat& q) {
    const float n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (n < 1e-8f) {
        return {0.0f, 0.0f, 0.0f, 1.0f};
    }
    return {q.x / n, q.y / n, q.z / n, q.w / n};
}

Quat QuatMul(const Quat& a, const Quat& b) {
    return {
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
    };
}

Quat MatrixToQuaternion(const Mat3x4& m) {
    Quat q;
    const float trace = m.m[0][0] + m.m[1][1] + m.m[2][2];
    if (trace > 0.0f) {
        const float s = std::sqrt(trace + 1.0f) * 2.0f;
        q.w = 0.25f * s;
        q.x = (m.m[2][1] - m.m[1][2]) / s;
        q.y = (m.m[0][2] - m.m[2][0]) / s;
        q.z = (m.m[1][0] - m.m[0][1]) / s;
    } else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
        const float s = std::sqrt(1.0f + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2.0f;
        q.w = (m.m[2][1] - m.m[1][2]) / s;
        q.x = 0.25f * s;
        q.y = (m.m[0][1] + m.m[1][0]) / s;
        q.z = (m.m[0][2] + m.m[2][0]) / s;
    } else if (m.m[1][1] > m.m[2][2]) {
        const float s = std::sqrt(1.0f + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2.0f;
        q.w = (m.m[0][2] - m.m[2][0]) / s;
        q.x = (m.m[0][1] + m.m[1][0]) / s;
        q.y = 0.25f * s;
        q.z = (m.m[1][2] + m.m[2][1]) / s;
    } else {
        const float s = std::sqrt(1.0f + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2.0f;
        q.w = (m.m[1][0] - m.m[0][1]) / s;
        q.x = (m.m[0][2] + m.m[2][0]) / s;
        q.y = (m.m[1][2] + m.m[2][1]) / s;
        q.z = 0.25f * s;
    }
    return QuatNormalize(q);
}

Quat QuatSlerp(const Quat& a, const Quat& b, float t) {
    Quat q2 = b;
    float cosom = a.x * q2.x + a.y * q2.y + a.z * q2.z + a.w * q2.w;
    if (cosom < 0.0f) {
        cosom = -cosom;
        q2.x = -q2.x;
        q2.y = -q2.y;
        q2.z = -q2.z;
        q2.w = -q2.w;
    }
    float sclp, sclq;
    if (1.0f - cosom > 1e-4f) {
        const float omega = std::acos(std::clamp(cosom, -1.0f, 1.0f));
        const float sinom = std::sin(omega);
        sclp = std::sin((1.0f - t) * omega) / sinom;
        sclq = std::sin(t * omega) / sinom;
    } else {
        sclp = 1.0f - t;
        sclq = t;
    }
    return QuatNormalize({
        sclp * a.x + sclq * q2.x,
        sclp * a.y + sclq * q2.y,
        sclp * a.z + sclq * q2.z,
        sclp * a.w + sclq * q2.w
    });
}

void GoldSrcAngleMatrix(const float anglesDeg[3], Mat3x4& out) {
    const float sy = std::sin(anglesDeg[1] * kDegToRad);
    const float cy = std::cos(anglesDeg[1] * kDegToRad);
    const float sp = std::sin(anglesDeg[0] * kDegToRad);
    const float cp = std::cos(anglesDeg[0] * kDegToRad);
    const float sr = std::sin(anglesDeg[2] * kDegToRad);
    const float cr = std::cos(anglesDeg[2] * kDegToRad);

    // matrix = (YAW * PITCH) * ROLL (matches studio_util.cpp:37-48)
    out.m[0][0] = cp * cy;
    out.m[1][0] = cp * sy;
    out.m[2][0] = -sp;

    out.m[0][1] = sr * sp * cy - cr * sy;
    out.m[1][1] = sr * sp * sy + cr * cy;
    out.m[2][1] = sr * cp;

    out.m[0][2] = cr * sp * cy + sr * sy;
    out.m[1][2] = cr * sp * sy - sr * cy;
    out.m[2][2] = cr * cp;

    out.m[0][3] = 0.0f;
    out.m[1][3] = 0.0f;
    out.m[2][3] = 0.0f;
}

void StudioAnglesToMatrix(const float netAnglesDeg[3], Mat3x4& out) {
    const float internalAngles[3] = {
        -netAnglesDeg[0], // StudioSetUpTransform negates PITCH
        netAnglesDeg[1],
        netAnglesDeg[2]
    };
    GoldSrcAngleMatrix(internalAngles, out);
}

float NormalizeAngleDeg(float a) {
    a = std::fmod(a, 360.0f);
    if (a > 180.0f) a -= 360.0f;
    if (a < -180.0f) a += 360.0f;
    return a;
}

void MatrixToStudioAngles(const Mat3x4& m, const Vec3* prevAnglesDeg, Vec3& outAnglesDeg) {
    // Invert StudioAnglesToMatrix:
    // internal pitch p has -sin(p) = m[2][0] => sin(p) = -m[2][0]
    // net_pitch = -p
    const float sp = std::clamp(-m.m[2][0], -1.0f, 1.0f);
    const float internalPitchRad = std::asin(sp);
    const float cp = std::sqrt(m.m[0][0] * m.m[0][0] + m.m[1][0] * m.m[1][0]);

    float yawDeg = 0.0f;
    float rollDeg = 0.0f;

    if (cp > 1e-4f) {
        yawDeg = std::atan2(m.m[1][0], m.m[0][0]) * kRadToDeg;
        rollDeg = std::atan2(m.m[2][1], m.m[2][2]) * kRadToDeg;
    } else {
        // Gimbal lock: sp ~ +1 or -1.
        // For sp = +1: m[0][1] = sin(r - y), m[1][1] = cos(r - y) => r - y = atan2(m[0][1], m[1][1]) => y = r - atan2(m[0][1], m[1][1])
        // For sp = -1: m[0][1] = -sin(r + y), m[1][1] = cos(r + y) => r + y = atan2(-m[0][1], m[1][1]) => y = atan2(-m[0][1], m[1][1]) - r
        rollDeg = prevAnglesDeg ? prevAnglesDeg->z : 0.0f;
        if (sp > 0.0f) {
            const float diffDeg = std::atan2(m.m[0][1], m.m[1][1]) * kRadToDeg;
            yawDeg = rollDeg - diffDeg;
        } else {
            const float sumDeg = std::atan2(-m.m[0][1], m.m[1][1]) * kRadToDeg;
            yawDeg = sumDeg - rollDeg;
        }
    }

    outAnglesDeg.x = NormalizeAngleDeg(-internalPitchRad * kRadToDeg);
    outAnglesDeg.y = NormalizeAngleDeg(yawDeg);
    outAnglesDeg.z = NormalizeAngleDeg(rollDeg);
}

uint32_t ComputeCrc32(const void* data, size_t len) {
    static uint32_t table[256];
    static bool initialized = false;
    if (!initialized) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int j = 0; j < 8; ++j) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            table[i] = c;
        }
        initialized = true;
    }
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc = table[(crc ^ bytes[i]) & 0xFFu] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

} // namespace ragdoll
