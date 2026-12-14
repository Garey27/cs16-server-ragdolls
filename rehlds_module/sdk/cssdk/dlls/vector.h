#pragma once
/***
 *
 *	Copyright (c) 1999, Valve LLC. All rights reserved.
 *
 *	This product contains software technology licensed from Id
 *	Software, Inc. ("Id Technology").  Id Technology (c) 1996 Id Software, Inc.
 *	All Rights Reserved.
 *
 *   Use, distribution, and modification of this source code and/or resulting
 *   object code is restricted to non-commercial enhancements to products from
 *   Valve LLC.  All other use, distribution, or modification is prohibited
 *   without written permission from Valve LLC.
 *
 ****/
 //  Vector.h
 // A subset of the extdll.h in the project HL Entity DLL
 //

#    define PITCH 0  // up/down
#    define YAW   1  // left/right
#    define ROLL  2  // fall over
// Misc C-runtime library headers
#    define _USE_MATH_DEFINES
//#    include "MATH.H"
#    include "cmath"
// Header file containing definition of globalvars_t and entvars_t
//typedef int func_t;    //
//typedef int string_t;  // from engine's pr_comp.h;
typedef float vec_t;   // needed before including progdefs.h

#define RAD2DEG(x) ((float)(x) * (float)(180 / M_PI))
//=========================================================
// 2DVector - used for many pathfinding and many other
// operations that are treated as planar rather than 3d.
//=========================================================
//=========================================================
// 2DVector - used for many pathfinding and many other
// operations that are treated as planar rather than 3d.
//=========================================================
class Vector2D {
public:
    inline Vector2D()
        : x(0.0f)
        , y(0.0f)
    {
    }

    inline Vector2D(float X, float Y)
        : x(X)
        , y(Y)
    {
    }

    inline Vector2D(float XY)
        : x(XY)
        , y(XY)
    {
    }

    inline float operator[](int i) const { return ((float*)this)[i]; }

    inline float& operator[](int i) { return ((float*)this)[i]; }

    inline Vector2D& operator+=(const Vector2D& v)
    {
        x += v.x;
        y += v.y;

        return *this;
    }

    inline Vector2D& operator-=(const Vector2D& v)
    {
        x -= v.x;
        y -= v.y;

        return *this;
    }

    inline Vector2D& operator*=(const Vector2D& v)
    {
        x *= v.x;
        y *= v.y;

        return *this;
    }

    inline Vector2D& operator/=(const Vector2D& v)
    {
        x /= v.x;
        y /= v.y;

        return *this;
    }

    inline Vector2D& operator+=(float v)
    {
        x += v;
        y += v;

        return *this;
    }

    inline Vector2D& operator-=(float v)
    {
        x -= v;
        y -= v;

        return *this;
    }

    inline Vector2D& operator*=(float v)
    {
        x *= v;
        y *= v;

        return *this;
    }

    inline Vector2D& operator/=(float v)
    {
        x /= v;
        y /= v;

        return *this;
    }

    inline Vector2D operator-() const { return Vector2D(-x, -y); }

    inline Vector2D operator-(const Vector2D& v) const
    {
        return Vector2D(x - v.x, y - v.y);
    }

    inline Vector2D operator+(const Vector2D& v) const
    {
        return Vector2D(x + v.x, y + v.y);
    }

    inline Vector2D operator*(const Vector2D& v) const
    {
        return Vector2D(x * v.x, y * v.y);
    }

    inline Vector2D operator/(const Vector2D& v) const
    {
        return Vector2D(x / v.x, y / v.y);
    }

    inline float Length() const { return sqrtf(x * x + y * y); }

    inline float LengthSqr() const { return (x * x + y * y); }

    inline bool IsZero() const
    {
        return (x > -0.01f && x < 0.01f && y > -0.01f && y < 0.01f);
    }

    inline float DistTo(const Vector2D& v) const
    {
        return (*this - v).Length();
    }

    inline float DistToSqr(const Vector2D& v) const
    {
        return (*this - v).LengthSqr();
    }

    inline float Dot(const Vector2D& v) const { return (x * v.x + y * v.y); }

    inline operator float* () { return &x; }

    inline operator const float* () const { return &x; }

    inline Vector2D Normalize(void) const
    {
        float flLen = Length();

        if (!flLen) {
            return Vector2D(0.0f, 0.0f);
        }
        else {
            flLen = 1.0f / flLen;

            return Vector2D(x * flLen, y * flLen);
        }
    }

    vec_t x, y;
};

inline float DotProduct(const Vector2D& a, const Vector2D& b)
{
    return (a.x * b.x + a.y * b.y);
}
inline Vector2D operator*(float fl, const Vector2D& v)
{
    return v * fl;
}
class QAngle;
//=========================================================
// 3D Vector
//=========================================================
class Vector  // same data-layout as engine's vec3_t,
{             //		which is a vec_t[3]
public:
    inline bool IsZero2D() const { return x == 0 && y == 0; }

    inline Vector GetNormalize()
    {
        const float flVectorLength = Length();
        float flRecipLength = 1.f;

        if (flVectorLength)
            flRecipLength /= flVectorLength;

        return Vector(x * flRecipLength, y * flRecipLength, z * flRecipLength);
    }
    QAngle ToEulerAngles();
    QAngle ToEulerAngles(Vector* PseudoUp);

    Vector& CrossProduct(const Vector& a, const Vector& b)
    {
        x = a.y * b.z - a.z * b.y;
        y = a.z * b.x - a.x * b.z;
        z = a.x * b.y - a.y * b.x;

        return *this;
    }
    // Construction/destruction
    inline Vector(void) { x = y = z = 0.f; }
    inline Vector(float X, float Y, float Z)
    {
        x = X;
        y = Y;
        z = Z;
    }
    inline Vector(double X, double Y, double Z)
    {
        x = (float)X;
        y = (float)Y;
        z = (float)Z;
    }
    inline Vector(int X, int Y, int Z)
    {
        x = (float)X;
        y = (float)Y;
        z = (float)Z;
    }
    inline Vector(const Vector& v)
    {
        x = v.x;
        y = v.y;
        z = v.z;
    }
    inline Vector(float rgfl[3])
    {
        x = rgfl[0];
        y = rgfl[1];
        z = rgfl[2];
    }

    // Operators
    inline Vector operator-(void) const { return Vector(-x, -y, -z); }
    inline int operator==(const Vector& v) const
    {
        return x == v.x && y == v.y && z == v.z;
    }
    inline int operator!=(const Vector& v) const { return !(*this == v); }
    inline Vector operator+(const Vector& v) const
    {
        return Vector(x + v.x, y + v.y, z + v.z);
    }
    inline Vector operator-(const Vector& v) const
    {
        return Vector(x - v.x, y - v.y, z - v.z);
    }
    inline Vector operator*(float fl) const
    {
        return Vector(x * fl, y * fl, z * fl);
    }
    inline Vector operator/(float fl) const
    {
        return Vector(x / fl, y / fl, z / fl);
    }

    // Methods
    inline void CopyToArray(float* rgfl) const
    {
        rgfl[0] = x, rgfl[1] = y, rgfl[2] = z;
    }
    inline float Length(void) const
    {
        return (float)sqrt(x * x + y * y + z * z);
    }
    operator float* ()
    {
        return &x;
    }  // Vectors will now automatically convert to float * when needed
    operator const float* () const
    {
        return &x;
    }  // Vectors will now automatically convert to float * when needed
    inline Vector Normalize(void) const
    {
        float flLen = Length();
        if (flLen == 0)
            return Vector(0, 0, 1);  // ????
        flLen = 1 / flLen;
        return Vector(x * flLen, y * flLen, z * flLen);
    }

    inline Vector2D Make2D(void) const
    {
        Vector2D Vec2;

        Vec2.x = x;
        Vec2.y = y;

        return Vec2;
    }
    inline float Length2D(void) const { return (float)sqrt(x * x + y * y); }

    // Members
    vec_t x{}, y{}, z{};

};

inline int VectorCompare(const vec_t* v1, const vec_t* v2)
{
    for (int i = 0; i < 3; i++) {
        if (v1[i] != v2[i])
            return 0;
    }

    return 1;
}
inline void CrossProduct(const vec_t* v1, const vec_t* v2, vec_t* cross)
{
    cross[0] = v1[1] * v2[2] - v1[2] * v2[1];
    cross[1] = v1[2] * v2[0] - v1[0] * v2[2];
    cross[2] = v1[0] * v2[1] - v1[1] * v2[0];
}
inline Vector operator*(float fl, const Vector& v)
{
    return v * fl;
}

inline float DotProduct(const Vector& a, const Vector& b)
{
    return (a.x * b.x + a.y * b.y + a.z * b.z);
}

typedef float real_t;
typedef real_t real3_t[3];
#if 0
inline float VectorNormalize(vec_t* v)
{
    float length;
    float ilength;

    length = sqrt(float(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]));

    if (length) {
        ilength = 1.f / length;

        v[0] *= ilength;
        v[1] *= ilength;
        v[2] *= ilength;
    }

    return length;
}
#endif
float VectorNormalize(vec_t* v);
inline void AngleMatrix(const vec_t* angles, float (*matrix)[4])
{
    float sr, sp, sy, cr, cp, cy;

    float angle;
    angle = (float)(angles[ROLL] * (M_PI * 2 / 360));
    sy = sin(angle);
    cy = cos(angle);
    angle = (float)(angles[YAW] * (M_PI * 2 / 360));
    sp = sin(angle);
    cp = cos(angle);
    angle = (float)(angles[PITCH] * (M_PI * 2 / 360));
    sr = sin(angle);
    cr = cos(angle);

    matrix[0][0] = cr * cp;
    matrix[0][1] = sy * sr * cp - cy * sp;
    matrix[0][2] = cy * sr * cp + sy * sp;
    matrix[0][3] = 0.0f;

    matrix[1][0] = cr * sp;
    matrix[1][1] = sy * sr * sp + cy * cp;
    matrix[1][2] = cy * sr * sp - sy * cp;
    matrix[1][3] = 0.0f;

    matrix[2][0] = -sr;
    matrix[2][1] = sy * cr;
    matrix[2][2] = cy * cr;
    matrix[2][3] = 0.0f;
}
inline float Length(const vec_t* v)
{
    float length = 0.0f;

    for (int i = 0; i < 3; i++)
        length += v[i] * v[i];

    return sqrt(length);
}

inline void VectorMA(const vec_t* veca,
    float scale,
    const vec_t* vecb,
    vec_t* vecc)
{
    vecc[0] = veca[0] + scale * vecb[0];
    vecc[1] = veca[1] + scale * vecb[1];
    vecc[2] = veca[2] + scale * vecb[2];
}



extern void AngleVectors(const vec_t* angles,
    vec_t* forward,
    vec_t* right,
    vec_t* up);

inline bool VectorIsZero(const vec_t* in)
{
    return (in[0] == 0.0f && in[1] == 0.0f && in[2] == 0.0f);
}

inline void VectorNegate(const vec_t* in, vec_t* out)
{
    out[0] = -in[0];
    out[1] = -in[1];
    out[2] = -in[2];
}


inline void AngleVectorsTranspose(const vec_t* angles,
    vec_t* forward,
    vec_t* right,
    vec_t* up)
{
    float sr, sp, sy, cr, cp, cy;

    float angle;
    angle = (float)(angles[YAW] * (M_PI * 2 / 360));
    sy = sin(angle);
    cy = cos(angle);
    angle = (float)(angles[PITCH] * (M_PI * 2 / 360));
    sp = sin(angle);
    cp = cos(angle);
    angle = (float)(angles[ROLL] * (M_PI * 2 / 360));
    sr = sin(angle);
    cr = cos(angle);

    if (forward) {
        forward[0] = cp * cy;
        forward[1] = (sr * sp * cy + cr * -sy);
        forward[2] = (cr * sp * cy + -sr * -sy);
    }
    if (right) {
        right[0] = cp * sy;
        right[1] = (sr * sp * sy + cr * cy);
        right[2] = (cr * sp * sy + -sr * cy);
    }
    if (up) {
        up[0] = -sp;
        up[1] = sr * cp;
        up[2] = cr * cp;
    }
}

inline real_t _DotProduct(const vec_t* v1, const vec_t* v2)
{
    return v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
}

#    define DotProduct(x, y) \
        ((x)[0] * (y)[0] + (x)[1] * (y)[1] + (x)[2] * (y)[2])
#define DotProduct2D(x, y) ((x)[0] * (y)[0] + (x)[1] * (y)[1])
#    define VectorSubtract(a, b, c) \
        ((c)[0] = (a)[0] - (b)[0],  \
         (c)[1] = (a)[1] - (b)[1],  \
         (c)[2] = (a)[2] - (b)[2])
#    define VectorAdd(a, b, c)     \
        ((c)[0] = (a)[0] + (b)[0], \
         (c)[1] = (a)[1] + (b)[1], \
         (c)[2] = (a)[2] + (b)[2])
#    define VectorCopy(a, b) ((b)[0] = (a)[0], (b)[1] = (a)[1], (b)[2] = (a)[2])
#    define VectorScale(v, s, o) \
        ((o)[0] = (v)[0] * (s), (o)[1] = (v)[1] * (s), (o)[2] = (v)[2] * (s))
#    define VectorMA(v, s, b, o)         \
        ((o)[0] = (v)[0] + (b)[0] * (s), \
         (o)[1] = (v)[1] + (b)[1] * (s), \
         (o)[2] = (v)[2] + (b)[2] * (s))

#    define VectorClear(a) ((a)[0] = (a)[1] = (a)[2] = 0)
#    define VectorNegate(a, b) \
        ((b)[0] = -(a)[0], (b)[1] = -(a)[1], (b)[2] = -(a)[2])
#    define VectorSet(v, x, y, z) ((v)[0] = (x), (v)[1] = (y), (v)[2] = (z))
#    define Vector4Copy(a, b) \
        ((b)[0] = (a)[0], (b)[1] = (a)[1], (b)[2] = (a)[2], (b)[3] = (a)[3])
class QAngle;
class Vector;

class QAngle {
public:
    QAngle(void)
        : x(0)
        , y(0)
        , z(0)
    {
    }

    QAngle(float X, float Y, float Z)
        : x(X)
        , y(Y)
        , z(Z)
    {
    }

    QAngle(float* p) { *this = p; };

    QAngle(QAngle& in) { *this = in; };

    ~QAngle() {}

    inline QAngle& operator=(const QAngle& in);
    inline QAngle& operator=(float* p);
    inline QAngle& operator=(float f);

    inline float& operator[](int i) const;

    inline bool operator!(void) const;

    inline bool operator==(const QAngle& other) const;

    inline bool operator!=(const QAngle& other) const;

    inline QAngle& operator+=(const QAngle& other);
    inline QAngle& operator+=(float* p);
    inline QAngle& operator+=(float f);

    inline QAngle& operator-=(const QAngle& other);
    inline QAngle& operator-=(float* p);
    inline QAngle& operator-=(float f);

    inline QAngle& operator*=(const QAngle& other);
    inline QAngle& operator*=(float* p);
    inline QAngle& operator*=(float f);

    inline QAngle& operator/=(const QAngle& other);
    inline QAngle& operator/=(float* p);
    inline QAngle& operator/=(float f);

    inline QAngle operator+(const QAngle& other) const;
    inline QAngle operator+(float* p) const;
    inline QAngle operator+(float f) const;

    inline QAngle operator-(const QAngle& other) const;
    inline QAngle operator-(float* p) const;
    inline QAngle operator-(float f) const;
    inline QAngle operator-(void) const;

    inline QAngle operator*(const QAngle& other) const;
    inline QAngle operator*(float* p) const;
    inline QAngle operator*(float f) const;

    inline QAngle operator/(const QAngle& other) const;
    inline QAngle operator/(float* p) const;
    inline QAngle operator/(float f) const;

    operator float* () { return &x; }
    operator const float* () const { return &x; }

    inline bool IsZero(void) const { return x == 0 && y == 0 && z == 0; }

    inline bool IsZero2D(void) { return x == 0 && y == 0; }

    inline QAngle& Clear(void)
    {
        x = y = z = 0;

        return *this;
    }

    inline QAngle& Init(float X, float Y, float Z)
    {
        x = X;
        y = Y;
        z = Z;

        return *this;
    }

    inline QAngle& Init(const Vector& v)
    {
        x = v.x;
        y = v.y;
        z = v.z;

        return *this;
    }

    inline QAngle& Init(float* p)
    {
        *this = p;

        return *this;
    }

    inline QAngle& Negate(void)
    {
        x = -x;
        y = -y;
        z = -z;

        return *this;
    }

    QAngle& Normalize(void)
    {
        float* Pointer = (float*)this;

        for (int i = 0; i < 3; ++i) {
            if (Pointer[i] > 180)
                Pointer[i] -= 360;
            else if (Pointer[i] < -180)
                Pointer[i] += 360;
        }

        return *this;
    }

    QAngle Delta360(QAngle& other)
    {
        QAngle OutDifference = other - *this;

        for (int i = 0; i < 3; ++i) {
            if (OutDifference[i] < 0) {
                OutDifference[i] = -OutDifference[i];

                if (OutDifference[i] > 180)
                    OutDifference[i] = 360 - OutDifference[i];
            }
        }

        return OutDifference;
    }

    bool IsWithinFOV(QAngle& AngIn, float fovX, float fovY)
    {
        QAngle AngleDifference = Delta360(AngIn);

        return AngleDifference.x <= fovX && AngleDifference.y <= fovY;
    }

    void AngleVectors(Vector* Forward, Vector* Right, Vector* Up);
    void AngleVectorsTranspose(Vector* Forward, Vector* Right, Vector* Up);

    inline bool IsValid() { return isfinite(x) && isfinite(y) && isfinite(z); }

public:
    float x, y, z;
};

inline QAngle& QAngle::operator=(const QAngle& in)
{
    x = in.x;
    y = in.y;
    z = in.z;

    return *this;
}

inline QAngle& QAngle::operator=(float* p)
{
    if (p) {
        x = p[0];
        y = p[1];
        z = p[2];
    }
    else {
        x = y = z = 0;
    }

    return *this;
}

inline QAngle& QAngle::operator=(float f)
{
    x = y = z = f;

    return *this;
}

inline float& QAngle::operator[](int i) const
{
    if (i >= 0 && i < 3)
        return ((float*)this)[i];

    return ((float*)this)[0];
}

inline bool QAngle::operator!(void) const
{
    return IsZero();
}

inline bool QAngle::operator==(const QAngle& other) const
{
    return x == other.x && y == other.y && z == other.z;
}

inline bool QAngle::operator!=(const QAngle& other) const
{
    return x != other.x || y != other.y || z != other.z;
}

inline QAngle& QAngle::operator+=(const QAngle& other)
{
    x += other.x;
    y += other.y;
    z += other.z;

    return *this;
}

inline QAngle& QAngle::operator+=(float* p)
{
    x += p[0];
    y += p[1];
    z += p[2];

    return *this;
}

inline QAngle& QAngle::operator+=(float f)
{
    x += f;
    y += f;
    z += f;

    return *this;
}

inline QAngle& QAngle::operator-=(const QAngle& other)
{
    x -= other.x;
    y -= other.y;
    z -= other.z;

    return *this;
}

inline QAngle& QAngle::operator-=(float* p)
{
    x -= p[0];
    y -= p[1];
    z -= p[2];

    return *this;
}
inline QAngle& QAngle::operator-=(float f)
{
    x -= f;
    y -= f;
    z -= f;

    return *this;
}

inline QAngle& QAngle::operator*=(const QAngle& other)
{
    x *= other.x;
    y *= other.y;
    z *= other.z;

    return *this;
}

inline QAngle& QAngle::operator*=(float* p)
{
    x *= p[0];
    y *= p[1];
    z *= p[2];

    return *this;
}

inline QAngle& QAngle::operator*=(float f)
{
    x *= f;
    y *= f;
    z *= f;

    return *this;
}

inline QAngle& QAngle::operator/=(const QAngle& other)
{
    if (other.x && other.y && other.z) {
        x /= other.x;
        y /= other.y;
        z /= other.z;
    }

    return *this;
}

inline QAngle& QAngle::operator/=(float* p)
{
    if (p[0] && p[1] && p[2]) {
        x /= p[0];
        y /= p[1];
        z /= p[2];
    }

    return *this;
}

inline QAngle& QAngle::operator/=(float f)
{
    if (f) {
        x /= f;
        y /= f;
        z /= f;
    }

    return *this;
}

inline QAngle QAngle::operator+(const QAngle& other) const
{
    return QAngle(x + other.x, y + other.y, z + other.z);
}

inline QAngle QAngle::operator+(float* p) const
{
    return QAngle(x + p[0], y + p[1], z + p[2]);
}

inline QAngle QAngle::operator+(float f) const
{
    return QAngle(x + f, y + f, z + f);
}

inline QAngle QAngle::operator-(const QAngle& other) const
{
    return QAngle(x - other.x, y - other.y, z - other.z);
}

inline QAngle QAngle::operator-(float* p) const
{
    return QAngle(x - p[0], y - p[1], z - p[2]);
}

inline QAngle QAngle::operator-(float f) const
{
    return QAngle(x - f, y - f, z - f);
}

inline QAngle QAngle::operator-(void) const
{
    return QAngle(-x, -y, -z);
}

inline QAngle QAngle::operator*(const QAngle& other) const
{
    return QAngle(x * other.x, y * other.y, z * other.z);
}

inline QAngle QAngle::operator*(float* p) const
{
    return QAngle(x * p[0], y * p[1], z * p[2]);
}

inline QAngle QAngle::operator*(float f) const
{
    return QAngle(x * f, y * f, z * f);
}

inline QAngle QAngle::operator/(const QAngle& other) const
{
    if (other.x && other.y && other.z)
        return QAngle(x / other.x, y / other.y, z / other.z);

    return QAngle(0, 0, 0);
}

inline QAngle QAngle::operator/(float* p) const
{
    if (p[0] && p[1] && p[2])
        return QAngle(x / p[0], y / p[1], z / p[2]);

    return QAngle(0, 0, 0);
}

inline QAngle QAngle::operator/(float f) const
{
    if (f)
        return QAngle(x / f, y / f, z / f);

    return QAngle(0, 0, 0);
}

inline QAngle operator*(float fl, const QAngle& v)
{
    return v * fl;
};

inline QAngle Vector::ToEulerAngles(Vector* vecPseudoUp)
{
    float flYaw, flPitch, flRoll;
    float flLength = Length2D();

    if (vecPseudoUp) {
        Vector vecLeft;
        vecLeft.CrossProduct(*vecPseudoUp, *this);
        vecLeft.Normalize();

        if (flLength > 0.001f) {
            flPitch = RAD2DEG(atan2(-z, flLength));

            if (flPitch < 0.f)
                flPitch += 360.f;

            flYaw = RAD2DEG(atan2(y, x));

            if (flYaw < 0.f)
                flYaw += 360.f;

            float up_z = (vecLeft[1] * x) - (vecLeft[0] * y);

            flRoll = RAD2DEG(atan2(vecLeft[2], up_z));

            if (flRoll < 0.f)
                flRoll += 360.f;
        }
        else {
            flYaw = RAD2DEG(atan2(y, x));

            if (flYaw < 0.f)
                flYaw += 360.f;

            flPitch = RAD2DEG(atan2(-z, flLength));

            if (flPitch < 0.f)
                flPitch += 360.f;

            flRoll = 0.f;
        }
    }
    else {
        if (flLength > 0.f) {
            flPitch = RAD2DEG(atan2(-z, flLength));

            if (flPitch < 0.f)
                flPitch += 360.f;

            flYaw = RAD2DEG(atan2(y, x));

            if (flYaw < 0.f)
                flYaw += 360.f;
        }
        else {
            flPitch = (z > 0.f) ? 270.f : 90.f;
            flYaw = 0.f;
        }

        flRoll = 0.f;
    }

    return QAngle(flPitch, flYaw, flRoll);
}

inline void QAngle::AngleVectors(Vector* Forward, Vector* Right, Vector* Up)
{
    float radx = x * (M_PI * 2.f / 360.f);
    float rady = y * (M_PI * 2.f / 360.f);
    float radz = z * (M_PI * 2.f / 360.f);

    float sp = sin(radx);
    float sy = sin(rady);
    float sr = sin(radz);

    float cp = cos(radx);
    float cy = cos(rady);
    float cr = cos(radz);

    if (Forward) {
        Forward->x = cp * cy;
        Forward->y = cp * sy;
        Forward->z = -sp;
    }

    if (Right) {
        Right->x = -1.f * sr * sp * cy + -1.f * cr * -sy;
        Right->y = -1.f * sr * sp * sy + -1.f * cr * cy;
        Right->z = -1.f * sr * cp;
    }

    if (Up) {
        Up->x = cr * sp * cy + -sr * -sy;
        Up->y = cr * sp * sy + -sr * cy;
        Up->z = cr * cp;
    }
}

#define Q_cos cos
#define Q_sin sin
#define Q_pow pow

inline float VectorNormalize(vec3_t v)
{
    float length, ilength;
    length = Length(v);

    const int res = clamp(0.0, 1.0, 2.0);

    if (length)
    {
        ilength = 1 / length;
        v[0] *= ilength;
        v[1] *= ilength;
        v[2] *= ilength;
    }

    return length;
}

inline void AngleVectors(const vec_t* angles, vec_t* forward, vec_t* right, vec_t* up)
{
    float sr, sp, sy, cr, cp;

    real_t cy;
    real_t angle;

    angle = real_t(angles[YAW] * (M_PI * 2 / 360));
    sy = Q_sin(angle);
    cy = Q_cos(angle);

    angle = real_t(angles[PITCH] * (M_PI * 2 / 360));
    sp = Q_sin(angle);
    cp = Q_cos(angle);

    angle = real_t(angles[ROLL] * (M_PI * 2 / 360));
    sr = Q_sin(angle);
    cr = Q_cos(angle);

    if (forward)
    {
        forward[0] = cp * cy;
        forward[1] = cp * sy;
        forward[2] = -sp;
    }
    if (right)
    {
        right[0] = (-1 * sr * sp * cy + -1 * cr * -sy);
        right[1] = (-1 * sr * sp * sy + -1 * cr * cy);
        right[2] = -1 * sr * cp;
    }
    if (up)
    {
        up[0] = (cr * sp * cy + -sr * -sy);
        up[1] = (cr * sp * sy + -sr * cy);
        up[2] = cr * cp;
    }
}

#define vec3_t Vector