// Small flat-earth helpers. Patrol sectors are 1 to 2 km across, so a local
// tangent plane around a reference point is accurate to centimetres.
#pragma once
#include <math.h>
#include <stdint.h>

namespace ms60 {

constexpr float kPi = 3.14159265358979f;
inline float deg2rad(float d) { return d * kPi / 180.0f; }
inline float rad2deg(float r) { return r * 180.0f / kPi; }

// Wrap to (-180, 180]
inline float wrap180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}
inline float wrap360(float a) {
    while (a >= 360.0f) a -= 360.0f;
    while (a < 0.0f) a += 360.0f;
    return a;
}
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline int32_t toE7(double deg) { return int32_t(deg * 1e7 + (deg >= 0 ? 0.5 : -0.5)); }
inline double fromE7(int32_t v) { return v * 1e-7; }

struct Vec2 { float x = 0, y = 0; };  // x = east, y = north (metres)
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator*(Vec2 a, float k) { return {a.x * k, a.y * k}; }
inline float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline float norm(Vec2 a) { return sqrtf(a.x * a.x + a.y * a.y); }
// Compass bearing (0 = north, clockwise) of a vector.
inline float bearingOf(Vec2 v) { return wrap360(rad2deg(atan2f(v.x, v.y))); }
inline Vec2 fromBearing(float deg, float len) {
    return {len * sinf(deg2rad(deg)), len * cosf(deg2rad(deg))};
}

class LocalFrame {
public:
    void setOrigin(double lat, double lon) {
        lat0_ = lat; lon0_ = lon;
        mPerDegLat_ = 111132.92 - 559.82 * cos(2 * lat * M_PI / 180.0);
        mPerDegLon_ = 111412.84 * cos(lat * M_PI / 180.0);
        set_ = true;
    }
    bool hasOrigin() const { return set_; }
    Vec2 toLocal(double lat, double lon) const {
        return {float((lon - lon0_) * mPerDegLon_), float((lat - lat0_) * mPerDegLat_)};
    }
    void toGeo(Vec2 p, double* lat, double* lon) const {
        *lat = lat0_ + p.y / mPerDegLat_;
        *lon = lon0_ + p.x / mPerDegLon_;
    }
private:
    double lat0_ = 0, lon0_ = 0, mPerDegLat_ = 111000, mPerDegLon_ = 111000;
    bool set_ = false;
};

// Signed cross-track distance of p from the line a->b (+ = right of track)
// and the along-track fraction t (0 at a, 1 at b).
inline void trackGeometry(Vec2 a, Vec2 b, Vec2 p, float* xtrack, float* t) {
    Vec2 ab = b - a;
    float L2 = dot(ab, ab);
    if (L2 < 1e-6f) { *xtrack = norm(p - a); *t = 1; return; }
    Vec2 ap = p - a;
    *t = dot(ap, ab) / L2;
    float L = sqrtf(L2);
    // cross(ab, ap) / |ab|, sign so that right-of-track is positive
    *xtrack = (ab.y * ap.x - ab.x * ap.y) / L;
}

}  // namespace ms60
