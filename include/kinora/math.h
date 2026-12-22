// Kinora — vectors, matrices, noise and colour.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

namespace kinora {

constexpr float PI = 3.14159265358979f;
constexpr float TAU = 6.28318530717959f;
inline float rad(float deg) { return deg * (PI / 180.f); }
inline float clamp(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
inline float clamp01(float v) { return clamp(v, 0.f, 1.f); }
template <class T> inline T mix(const T& a, const T& b, float t) { return a * (1.f - t) + b * t; }
inline float smoothstep(float a, float b, float x) { x = clamp01((x - a) / (b - a)); return x * x * (3 - 2 * x); }
inline float remap(float x, float a, float b, float c, float d) { return c + (d - c) * clamp01((x - a) / (b - a)); }
inline float fract(float x) { return x - std::floor(x); }

struct vec2 {
  float x = 0, y = 0;
  vec2() = default;
  vec2(float a, float b) : x(a), y(b) {}
  explicit vec2(float a) : x(a), y(a) {}
  vec2 operator+(vec2 o) const { return {x + o.x, y + o.y}; }
  vec2 operator-(vec2 o) const { return {x - o.x, y - o.y}; }
  vec2 operator*(vec2 o) const { return {x * o.x, y * o.y}; }
  vec2 operator*(float s) const { return {x * s, y * s}; }
  vec2 operator/(float s) const { return {x / s, y / s}; }
  vec2 operator-() const { return {-x, -y}; }
  vec2& operator+=(vec2 o) { x += o.x; y += o.y; return *this; }
};
inline float dot(vec2 a, vec2 b) { return a.x * b.x + a.y * b.y; }
inline float cross(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }
inline float length(vec2 a) { return std::sqrt(dot(a, a)); }
inline vec2 normalize(vec2 a) { float l = length(a); return l > 1e-12f ? a / l : vec2(0, 0); }
inline vec2 polar(float angle, float r) { return {std::cos(angle) * r, std::sin(angle) * r}; }

struct vec3 {
  float x = 0, y = 0, z = 0;
  vec3() = default;
  vec3(float a, float b, float c) : x(a), y(b), z(c) {}
  explicit vec3(float a) : x(a), y(a), z(a) {}
  vec3 operator+(vec3 o) const { return {x + o.x, y + o.y, z + o.z}; }
  vec3 operator-(vec3 o) const { return {x - o.x, y - o.y, z - o.z}; }
  vec3 operator*(vec3 o) const { return {x * o.x, y * o.y, z * o.z}; }
  vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  vec3 operator/(float s) const { float i = 1.f / s; return {x * i, y * i, z * i}; }
  vec3 operator-() const { return {-x, -y, -z}; }
  vec3& operator+=(vec3 o) { x += o.x; y += o.y; z += o.z; return *this; }
  vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
  vec3& operator*=(vec3 o) { x *= o.x; y *= o.y; z *= o.z; return *this; }
};
inline vec3 operator*(float s, vec3 v) { return v * s; }
inline float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline vec3 cross(vec3 a, vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float length(vec3 a) { return std::sqrt(dot(a, a)); }
inline vec3 normalize(vec3 a) { float l = length(a); return l > 1e-20f ? a * (1.f / l) : vec3(0, 1, 0); }
inline vec3 reflect(vec3 i, vec3 n) { return i - n * (2.f * dot(i, n)); }
inline vec3 vmin(vec3 a, vec3 b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
inline vec3 vmax(vec3 a, vec3 b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }
inline float luma(vec3 c) { return 0.2126f * c.x + 0.7152f * c.y + 0.0722f * c.z; }

struct vec4 {
  float x = 0, y = 0, z = 0, w = 0;
  vec4() = default;
  vec4(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
  vec4(vec3 v, float d) : x(v.x), y(v.y), z(v.z), w(d) {}
  vec4 operator+(vec4 o) const { return {x + o.x, y + o.y, z + o.z, w + o.w}; }
  vec4 operator*(float s) const { return {x * s, y * s, z * s, w * s}; }
  vec4& operator+=(vec4 o) { x += o.x; y += o.y; z += o.z; w += o.w; return *this; }
  vec3 xyz() const { return {x, y, z}; }
};

struct quat {
  float x = 0, y = 0, z = 0, w = 1;
  static quat axis(vec3 a, float angle) {
    a = normalize(a); float s = std::sin(angle * .5f);
    return {a.x * s, a.y * s, a.z * s, std::cos(angle * .5f)};
  }
};
inline quat slerp(quat a, quat b, float t) {
  float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  if (d < 0) { b = {-b.x, -b.y, -b.z, -b.w}; d = -d; }
  float ka = 1 - t, kb = t;
  if (d < .9995f) { float th = std::acos(d), s = std::sin(th); ka = std::sin((1 - t) * th) / s; kb = std::sin(t * th) / s; }
  quat q{a.x * ka + b.x * kb, a.y * ka + b.y * kb, a.z * ka + b.z * kb, a.w * ka + b.w * kb};
  float l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  return {q.x / l, q.y / l, q.z / l, q.w / l};
}

// Column-major 4x4. Chain transforms left to right: translate(..) * rotateY(..) * scale(..).
struct mat4 {
  float m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  mat4 operator*(const mat4& b) const {
    mat4 r;
    for (int c = 0; c < 4; c++)
      for (int i = 0; i < 4; i++)
        r.m[c * 4 + i] = m[i] * b.m[c * 4] + m[4 + i] * b.m[c * 4 + 1] + m[8 + i] * b.m[c * 4 + 2] + m[12 + i] * b.m[c * 4 + 3];
    return r;
  }
  vec4 operator*(vec4 v) const {
    return {m[0] * v.x + m[4] * v.y + m[8] * v.z + m[12] * v.w, m[1] * v.x + m[5] * v.y + m[9] * v.z + m[13] * v.w,
            m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14] * v.w, m[3] * v.x + m[7] * v.y + m[11] * v.z + m[15] * v.w};
  }
  vec3 point(vec3 p) const {
    return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12], m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13],
            m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
  }
  vec3 dir(vec3 p) const {
    return {m[0] * p.x + m[4] * p.y + m[8] * p.z, m[1] * p.x + m[5] * p.y + m[9] * p.z, m[2] * p.x + m[6] * p.y + m[10] * p.z};
  }
  // Transforms a normal by the inverse transpose (cofactors), so uneven scales stay correct.
  vec3 normal(vec3 n) const {
    vec3 a{m[0], m[1], m[2]}, b{m[4], m[5], m[6]}, c{m[8], m[9], m[10]};
    vec3 r = cross(b, c) * n.x + cross(c, a) * n.y + cross(a, b) * n.z;
    return dot(a, cross(b, c)) < 0 ? -r : r;
  }
  float maxScale() const {
    return std::sqrt(std::max({m[0] * m[0] + m[1] * m[1] + m[2] * m[2], m[4] * m[4] + m[5] * m[5] + m[6] * m[6],
                               m[8] * m[8] + m[9] * m[9] + m[10] * m[10]}));
  }
  float det3() const { return dot(vec3(m[0], m[1], m[2]), cross(vec3(m[4], m[5], m[6]), vec3(m[8], m[9], m[10]))); }
};
inline mat4 translate(float x, float y, float z) { mat4 r; r.m[12] = x; r.m[13] = y; r.m[14] = z; return r; }
inline mat4 translate(vec3 v) { return translate(v.x, v.y, v.z); }
inline mat4 scale(float x, float y, float z) { mat4 r; r.m[0] = x; r.m[5] = y; r.m[10] = z; return r; }
inline mat4 scale(vec3 v) { return scale(v.x, v.y, v.z); }
inline mat4 scale(float s) { return scale(s, s, s); }
inline mat4 rotateX(float a) { mat4 r; float c = std::cos(a), s = std::sin(a); r.m[5] = c; r.m[6] = s; r.m[9] = -s; r.m[10] = c; return r; }
inline mat4 rotateY(float a) { mat4 r; float c = std::cos(a), s = std::sin(a); r.m[0] = c; r.m[2] = -s; r.m[8] = s; r.m[10] = c; return r; }
inline mat4 rotateZ(float a) { mat4 r; float c = std::cos(a), s = std::sin(a); r.m[0] = c; r.m[1] = s; r.m[4] = -s; r.m[5] = c; return r; }
inline mat4 rotate(quat q) {
  mat4 r; float x = q.x, y = q.y, z = q.z, w = q.w;
  r.m[0] = 1 - 2 * (y * y + z * z); r.m[1] = 2 * (x * y + z * w); r.m[2] = 2 * (x * z - y * w);
  r.m[4] = 2 * (x * y - z * w); r.m[5] = 1 - 2 * (x * x + z * z); r.m[6] = 2 * (y * z + x * w);
  r.m[8] = 2 * (x * z + y * w); r.m[9] = 2 * (y * z - x * w); r.m[10] = 1 - 2 * (x * x + y * y);
  return r;
}
inline mat4 rotate(vec3 axis, float angle) { return rotate(quat::axis(axis, angle)); }
// Rotation that points local +Z along d.
inline mat4 facing(vec3 d, vec3 up = {0, 1, 0}) {
  vec3 z = normalize(d), x = cross(up, z);
  if (dot(x, x) < 1e-8f) x = cross(vec3(1, 0, 0), z);
  x = normalize(x); vec3 y = cross(z, x); mat4 r;
  r.m[0] = x.x; r.m[1] = x.y; r.m[2] = x.z; r.m[4] = y.x; r.m[5] = y.y; r.m[6] = y.z; r.m[8] = z.x; r.m[9] = z.y; r.m[10] = z.z;
  return r;
}

// ---- deterministic randomness -------------------------------------------------------------
inline uint32_t hash32(uint32_t x) { x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16; return x; }
inline float hash1(uint32_t x) { return (hash32(x + 0x9e3779b9U) >> 8) * (1.f / 16777216.f); }
inline float hash1(int x, int y, int z = 0) { return hash1(hash32(uint32_t(x) * 73856093U ^ uint32_t(y) * 19349663U ^ uint32_t(z) * 83492791U)); }
struct Rng {
  uint32_t s;
  explicit Rng(uint32_t seed = 1) : s(hash32(seed + 0x51ed27U)) {}
  float next() { s = s * 1664525U + 1013904223U; return (hash32(s) >> 8) * (1.f / 16777216.f); }
  float range(float a, float b) { return a + (b - a) * next(); }
  int pick(int n) { return std::min(n - 1, int(next() * n)); }
  vec3 onSphere() { float z = range(-1, 1), a = range(0, TAU), r = std::sqrt(1 - z * z); return {r * std::cos(a), r * std::sin(a), z}; }
};
float noise(float x, float y = 0, float z = 0);              // smooth gradient noise, about -1..1
inline float noise(vec3 p) { return noise(p.x, p.y, p.z); }
float fbm(vec3 p, int octaves = 4, float gain = .5f);        // layered noise, about -1..1

// ---- colour -------------------------------------------------------------------------------
// Colours are written the way designers write them: sRGB, 0..1, or hex.
struct Color {
  float r = 1, g = 1, b = 1, a = 1;
  Color() = default;
  Color(float r_, float g_, float b_, float a_ = 1) : r(r_), g(g_), b(b_), a(a_) {}
  Color(const char* hex);                                    // "#rgb", "#rrggbb", "#rrggbbaa"
  Color(const std::string& hex) : Color(hex.c_str()) {}
  Color alpha(float k) const { return {r, g, b, a * k}; }
  Color lighten(float k) const;                              // perceptual; negative darkens
  vec3 linear() const;
  static Color fromLinear(vec3 v, float a = 1);
  static Color hsl(float h, float s, float l, float a = 1);  // h in degrees
  static Color oklch(float L, float C, float h, float a = 1);
};
Color mix(Color a, Color b, float t);                        // blends in OKLab, no muddy middle
Color palette(const std::vector<Color>& stops, float t);     // t 0..1 across the stops
float toLinear(float srgb);
float toSrgb(float lin);

}  // namespace kinora
