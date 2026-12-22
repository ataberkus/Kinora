// Kinora — easing, keyframes, staggering, small text helpers. Everything is a pure function of time.
#pragma once
#include <functional>
#include <string>
#include <vector>
#include "math.h"

namespace kinora {

// An easing curve: any ease:: function, or a custom graph-editor curve.
struct Ease {
  enum Kind { Fn, Bezier, Steps } kind = Fn;
  float (*fn)(float) = nullptr;
  float x1 = 0, y1 = 0, x2 = 1, y2 = 1;
  Ease() = default;
  Ease(float (*f)(float)) : fn(f) {}
  static Ease bezier(float x1, float y1, float x2, float y2) { Ease e; e.kind = Bezier; e.x1 = x1; e.y1 = y1; e.x2 = x2; e.y2 = y2; return e; }  // same numbers as CSS cubic-bezier
  static Ease influence(float out, float in) { return bezier(out / 100, 0, 1 - in / 100, 1); }  // After Effects style: outgoing and incoming influence in percent
  static Ease steps(int n) { Ease e; e.kind = Steps; e.x1 = float(n); return e; }
  float operator()(float t) const;
};
namespace ease {
inline float linear(float t) { return t; }
inline float inQuad(float t) { return t * t; }
inline float outQuad(float t) { return 1 - (1 - t) * (1 - t); }
inline float inOutQuad(float t) { return t < .5f ? 2 * t * t : 1 - 2 * (1 - t) * (1 - t); }
inline float inCubic(float t) { return t * t * t; }
inline float outCubic(float t) { float u = 1 - t; return 1 - u * u * u; }
inline float inOutCubic(float t) { float u = 1 - t; return t < .5f ? 4 * t * t * t : 1 - 4 * u * u * u; }
inline float inQuint(float t) { return t * t * t * t * t; }
inline float outQuint(float t) { float u = 1 - t; return 1 - u * u * u * u * u; }
inline float inOutQuint(float t) { float u = 1 - t; return t < .5f ? 16 * t * t * t * t * t : 1 - 16 * u * u * u * u * u; }
inline float inExpo(float t) { return t <= 0 ? 0.f : std::pow(2.f, 10 * t - 10); }
inline float outExpo(float t) { return t >= 1 ? 1.f : 1 - std::pow(2.f, -10 * t); }
inline float inOutExpo(float t) { return t <= 0 ? 0.f : t >= 1 ? 1.f : t < .5f ? std::pow(2.f, 20 * t - 10) / 2 : (2 - std::pow(2.f, -20 * t + 10)) / 2; }
inline float inOutSine(float t) { return .5f - .5f * std::cos(PI * t); }
inline float inBack(float t) { return 2.70158f * t * t * t - 1.70158f * t * t; }
inline float outBack(float t) { float u = t - 1; return 1 + 2.70158f * u * u * u + 1.70158f * u * u; }
inline float outElastic(float t) { return t <= 0 ? 0.f : t >= 1 ? 1.f : std::pow(2.f, -10 * t) * std::sin((t * 10 - .75f) * TAU / 3) + 1; }
inline float outBounce(float t) {
  const float n = 7.5625f, d = 2.75f;
  if (t < 1 / d) return n * t * t;
  if (t < 2 / d) { t -= 1.5f / d; return n * t * t + .75f; }
  if (t < 2.5f / d) { t -= 2.25f / d; return n * t * t + .9375f; }
  t -= 2.625f / d; return n * t * t + .984375f;
}
inline float anticipate(float t) { return t < .3f ? -.12f * std::sin(t / .3f * PI) : 1 - std::pow(1 - (t - .3f) / .7f, 4.f); }  // pulls back, then goes
inline const Ease snappy = Ease::bezier(.16f, 1, .3f, 1);      // fast start, long soft landing
inline const Ease swift = Ease::bezier(.76f, 0, .18f, 1);      // the motion-design S curve
inline const Ease punch = Ease::bezier(.2f, 1.4f, .35f, 1);    // small overshoot
}  // namespace ease

// 0 before `from`, 1 after `to`, eased between.
inline float ramp(double t, double from, double to, const Ease& e = ease::inOutCubic) {
  if (to <= from) return t >= to ? 1.f : 0.f;
  return e(clamp01(float((t - from) / (to - from))));
}
// In at `in`, out at `out`, each taking `fade` seconds. Good for "appear, hold, leave".
inline float window(double t, double in, double out, double fade = .4, const Ease& e = ease::inOutCubic) {
  return ramp(t, in, in + fade, e) * (1 - ramp(t, out - fade, out, e));
}
// The i-th item of a staggered group.
inline float stagger(double t, int i, double gap = .06, double dur = .6, const Ease& e = ease::outCubic) { return ramp(t, i * gap, i * gap + dur, e); }
// Physical spring from 0 to 1 released at t = 0. bounce 0 = no overshoot, 0.6 = lively.
inline float spring(double t, float speed = 12.f, float bounce = .35f) {
  if (t <= 0) return 0;
  float z = clamp(1 - bounce, .02f, .999f), wd = speed * std::sqrt(1 - z * z), x = float(t);
  return 1 - std::exp(-z * speed * x) * (std::cos(wd * x) + z * speed / wd * std::sin(wd * x));
}
inline float wave(double t, float period = 1.f, float phase = 0.f) { return float(std::sin((t / period + phase) * 6.283185307179586)); }
// Decaying pulse on every beat: 1 on the beat, falling to 0.
inline float beat(double t, double bpm, float sharp = 6.f) { double b = t * bpm / 60; return t < 0 ? 0.f : std::exp(-sharp * float(b - std::floor(b))); }
inline vec3 shake(double t, float amount = .02f, float speed = 6.f) {
  float x = float(t) * speed;
  return vec3(noise(x, 1.7f), noise(x, 9.2f), noise(x, 23.1f)) * amount;
}

// Keyframes: Track<vec3> cam{{0, {0,1,5}}, {2, {3,1,4}, ease::outExpo}}; cam.at(t). Each ease shapes the move INTO its key.
template <class T> struct Key {
  double t; T v; Ease e;
  Key(double t_, T v_, Ease e_ = ease::inOutCubic) : t(t_), v(std::move(v_)), e(e_) {}
};
template <class T> class Track {
 public:
  Track() = default;
  Track(T constant) : keys_{Key<T>(0, std::move(constant))} {}
  Track(std::initializer_list<Key<T>> k) : keys_(k) { std::stable_sort(keys_.begin(), keys_.end(), [](auto& a, auto& b) { return a.t < b.t; }); }
  T at(double t) const {
    if (keys_.empty()) return T{};
    if (t <= keys_.front().t) return keys_.front().v;
    for (size_t i = 1; i < keys_.size(); i++)
      if (t < keys_[i].t) return mix(keys_[i - 1].v, keys_[i].v, ramp(t, keys_[i - 1].t, keys_[i].t, keys_[i].e));
    return keys_.back().v;
  }
  bool empty() const { return keys_.empty(); }
  Track& key(double t, T v, Ease e = ease::inOutCubic) { keys_.push_back({t, std::move(v), e}); std::stable_sort(keys_.begin(), keys_.end(), [](auto& a, auto& b) { return a.t < b.t; }); return *this; }
  double end() const { return keys_.empty() ? 0 : keys_.back().t; }
 private:
  std::vector<Key<T>> keys_;
};
// Smooth curve through all points (Catmull-Rom), u 0..1.
template <class T> T along(const std::vector<T>& p, float u) {
  if (p.empty()) return T{};
  if (p.size() == 1) return p[0];
  int n = int(p.size()) - 1; float x = clamp01(u) * n; int i = std::min(int(x), n - 1); float t = x - i;
  T a = p[std::max(i - 1, 0)], b = p[i], c = p[i + 1], d = p[std::min(i + 2, n)];
  return (b * 2.f + (c - a) * t + (a * 2.f - b * 5.f + c * 4.f - d) * (t * t) + (b * 3.f - a - c * 3.f + d) * (t * t * t)) * .5f;
}

std::string number(double v, int decimals = 0, char group = '.', char point = ',');   // 1234567.8 -> "1.234.567,8"
std::vector<uint32_t> decodeUtf8(const std::string& s);
std::string firstChars(const std::string& s, int n);                                  // utf-8 safe prefix

}  // namespace kinora
