// Kinora — motion design: keyframed layers with parents, mattes and motion blur, a 2.5D camera, repeaters,
// kinetic type and ready-made accents.
#pragma once
#include <map>
#include "canvas.h"

namespace kinora {

// The animatable transform of a layer. Track<Pose> or separate tracks both work.
struct Pose {
  vec2 pos{0, 0};
  vec2 scale{1, 1};
  float rotate = 0;            // radians
  float opacity = 1;
  float blur = 0;              // px
  float skew = 0;              // radians
  mat3x2 matrix(vec2 anchor = {0, 0}) const;
};
Pose mix(const Pose& a, const Pose& b, float t);

struct MotionLayer {
  std::string name;
  double in = 0, out = 1e9;    // seconds in the composition
  vec2 anchor{0, 0};           // the point that scales and rotates in place, in the layer's own space
  Track<Pose> pose;            // whole pose as keyframes ...
  Track<vec2> pos, scale;      // ... or one property at a time (these win when set)
  Track<float> rotate, opacity, blur;
  std::function<Pose(double t, Pose p)> rig;   // last word, like an expression: wiggle, follow, squash
  std::string parent;          // moves with that layer; an empty `draw` makes a null
  float z = 0;                 // depth for the camera: positive is further away
  Blend blend = Blend::Normal;
  std::string matte;           // name of the layer used as matte (it is not drawn itself)
  Matte matteMode = Matte::Alpha;
  float goo = 0;
  bool motionBlur = true;
  std::function<void(Canvas&, double t)> draw;  // t counts from the layer's `in`
};

struct MotionCamera {
  Track<vec2> pos{vec2(0, 0)}; // offset from the frame centre
  Track<float> zoom{1.f}, rotate{0.f}, dolly{0.f};   // dolly moves forward through the layers
  float lens = 1000;           // px; smaller = stronger parallax
  float focusZ = 0, aperture = 0;                      // blurs layers away from focusZ
};

// A composition: add layers back to front, then render at any time.
class Comp {
 public:
  MotionCamera camera;
  bool useCamera = false;      // turned on by touching `cam()`
  float shutter = .5f;         // 0.5 = 180 degrees
  int maxSamples = 16;
  MotionCamera& cam() { useCamera = true; return camera; }
  MotionLayer& add(std::string name, std::function<void(Canvas&, double)> draw = {});
  MotionLayer* find(const std::string& name);
  void render(Canvas& c, double t) const;
 private:
  std::vector<std::unique_ptr<MotionLayer>> layers_;
  const MotionLayer* get(const std::string& n) const;
  Pose poseAt(const MotionLayer& l, double t) const;
  mat3x2 matrixAt(const Canvas& c, const MotionLayer& l, double t, float* opacity, float* blur, int depth = 0) const;
  void drawLayer(Canvas& c, const MotionLayer& l, double t) const;
};

// ---- helpers ------------------------------------------------------------------------------
inline vec2 wiggle(double t, float perSecond, float amount, int seed = 0) { float x = float(t) * perSecond; return vec2(noise(x, seed + .5f, 3.1f), noise(x, seed + .5f, 71.7f)) * (amount * 1.6f); }
inline vec2 squash(float k) { return {1 + k, 1 / (1 + k)}; }                    // keeps volume; negative stretches upwards
// Jump along an arc from a to b with height h.
inline vec2 arcMove(vec2 a, vec2 b, float h, float u) { return a + (b - a) * u - vec2(0, 4 * h * u * (1 - u)); }

struct Rep { int i, n, col = 0, row = 0; float u; };                             // u: 0..1 through the group
void repeatLine(Canvas& c, int n, vec2 step, const std::function<void(Canvas&, Rep)>& fn);
void repeatRadial(Canvas& c, int n, vec2 center, float radius, const std::function<void(Canvas&, Rep)>& fn, bool orient = true);
void repeatGrid(Canvas& c, int cols, int rows, vec2 center, vec2 gap, const std::function<void(Canvas&, Rep)>& fn);
enum class Order { Forward, Reverse, Center, Edges, Random, Diagonal };
float delayOf(const Rep& r, Order o, int cols = 0, int rows = 0);                // 0..1, multiply by the spread in seconds

// Lines of text slide out from behind an invisible edge, one after another. leaveAt < 0 = stays.
TextBox maskedText(Canvas& c, const std::string& s, vec2 pos, const TextStyle& st, double t, double gap = .09, double dur = .8, double leaveAt = -1);
// Digits roll like an odometer to `value`.
void odometer(Canvas& c, double value, vec2 pos, const TextStyle& st, int decimals = 0, char group = '.', char point = ',');

// Accents, t = seconds since the hit.
void burst(Canvas& c, vec2 at, double t, const Paint& paint, int rays = 12, float r0 = 40, float r1 = 140, float width = 6, double dur = .6);
void ring(Canvas& c, vec2 at, double t, const Paint& paint, float radius = 160, float width = 18, double dur = .7);
void confetti(Canvas& c, vec2 at, double t, const std::vector<Color>& colors, int count = 90, float power = 900, uint32_t seed = 1);
// Full-frame colour bands that sweep across: cover at p 0..0.5, uncover at 0.5..1. Cut the content at p = 0.5.
void bandWipe(Canvas& c, float p, const std::vector<Color>& colors, float angle = 0);

}  // namespace kinora
