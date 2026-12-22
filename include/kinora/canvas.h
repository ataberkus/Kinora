// Kinora — the frame. 2D vector drawing, text, images, layers, pixel shaders, and 3D scenes as a layer.
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "anim.h"
#include "math.h"

namespace kinora {

struct World;

struct Rect {
  float x = 0, y = 0, w = 0, h = 0;
  Rect inset(float d) const { return {x + d, y + d, w - 2 * d, h - 2 * d}; }
  vec2 center() const { return {x + w / 2, y + h / 2}; }
  static Rect centered(float cx, float cy, float w, float h) { return {cx - w / 2, cy - h / 2, w, h}; }
};

struct mat3x2 {  // 2D affine
  float a = 1, b = 0, c = 0, d = 1, e = 0, f = 0;
  vec2 operator*(vec2 p) const { return {a * p.x + c * p.y + e, b * p.x + d * p.y + f}; }
  mat3x2 operator*(const mat3x2& o) const {
    return {a * o.a + c * o.b, b * o.a + d * o.b, a * o.c + c * o.d, b * o.c + d * o.d, a * o.e + c * o.f + e, b * o.e + d * o.f + f};
  }
  mat3x2 inverse() const {
    float k = 1.f / (a * d - b * c);
    return {d * k, -b * k, -c * k, a * k, (c * f - d * e) * k, (b * e - a * f) * k};
  }
  float scale() const { return std::sqrt(std::fabs(a * d - b * c)); }
};

class Path {
 public:
  Path& moveTo(vec2 p);
  Path& lineTo(vec2 p);
  Path& quadTo(vec2 c, vec2 p);
  Path& cubicTo(vec2 c1, vec2 c2, vec2 p);
  Path& arc(vec2 c, float r, float a0, float a1);
  Path& close();
  Path& add(const Path& p, const mat3x2& m = {});
  Path transformed(const mat3x2& m) const { Path r; r.add(*this, m); return r; }
  bool empty() const { return cmds_.empty(); }
  float length() const;
  vec2 pointAt(float u, vec2* tangent = nullptr) const;      // u 0..1 along the whole path
  Rect bounds() const;

  static Path rect(Rect r, float radius = 0);
  static Path circle(vec2 c, float r);
  static Path ellipse(vec2 c, float rx, float ry);
  static Path line(vec2 a, vec2 b);
  static Path polyline(const std::vector<vec2>& p, bool closed = false);
  static Path smooth(const std::vector<vec2>& p, bool closed = false);  // curve through the points
  static Path star(vec2 c, int points, float outer, float inner, float rot = -PI / 2);
  static Path svg(const std::string& d);                                // SVG path data, all commands

  struct Contour { std::vector<vec2> p; bool closed = false; };
  std::vector<Contour> flatten(const mat3x2& m = {}, float tol = .1f) const;

 private:
  struct Cmd { char op; vec2 a, b, c; };
  std::vector<Cmd> cmds_;
  vec2 cur_, start_;
};

struct Stop { float t; Color c; };
struct Paint {
  enum Kind { Solid, Linear, Radial, Conic } kind = Solid;
  Color color;
  vec2 p0, p1;
  float radius = 0, angle = 0;
  std::vector<Stop> stops;
  Paint() = default;
  Paint(Color c) : color(c) {}
  Paint(const char* hex) : color(hex) {}
  static Paint linear(vec2 a, vec2 b, std::vector<Stop> s) { Paint p; p.kind = Linear; p.p0 = a; p.p1 = b; p.stops = std::move(s); return p; }
  static Paint radial(vec2 c, float r, std::vector<Stop> s) { Paint p; p.kind = Radial; p.p0 = c; p.radius = r; p.stops = std::move(s); return p; }
  static Paint conic(vec2 c, float angle, std::vector<Stop> s) { Paint p; p.kind = Conic; p.p0 = c; p.angle = angle; p.stops = std::move(s); return p; }
};

enum class Blend { Normal, Add, Screen, Multiply };
enum class Align { Left, Center, Right };

struct Stroke {
  float width = 2;
  bool round = true;                     // round caps; joins are always round
  std::vector<float> dash;
  float dashOffset = 0;
  float from = 0, to = 1;                // draw only this part of each contour: animate `to` for a draw-on line
};

// ---- fonts and text -----------------------------------------------------------------------
class Font {
 public:
  struct Data;
  Font();                                              // bundled Sora 600
  static Font sans(int weight = 600);                  // Sora 400, 600, 800
  static Font mono(int weight = 400);                  // JetBrains Mono 400, 700
  static Font load(const std::string& path, int index = 0);
  float advance(uint32_t cp, uint32_t next = 0) const;  // for size 1, kerning included
  const Path& glyph(uint32_t cp) const;                 // outline for size 1, baseline at 0, y down
  float ascent() const;
  float descent() const;
  float capHeight() const;
  bool has(uint32_t cp) const;
 private:
  explicit Font(std::shared_ptr<Data> d) : d_(std::move(d)) {}
  std::shared_ptr<Data> d_;
};

struct Glyph {                 // what a per-letter animation can change
  int index, count, word, words, line;
  uint32_t cp;
  vec2 pos;                    // pen position of the letter
  float width, size;           // advance and font size, px
  float dx = 0, dy = 0, scale = 1, rotate = 0, alpha = 1;
  Color color; bool recolor = false;
};
using GlyphFx = std::function<void(Glyph&)>;

struct TextStyle {
  float size = 64;
  Paint paint = Color(1, 1, 1);
  Font font;
  Align align = Align::Left;
  float tracking = 0;          // extra space between letters, in em
  float leading = 1.2f;        // line height, in em
  float maxWidth = 0;          // wraps when > 0
  GlyphFx fx;
};
struct TextBox { float width = 0, height = 0; int lines = 0; };

namespace reveal {             // ready-made letter animations: style.fx = reveal::rise(t)
GlyphFx rise(double t, double gap = .03, double dur = .6, float dist = .6f);       // letters rise and fade in
GlyphFx words(double t, double gap = .09, double dur = .7, float dist = .45f);     // the same, word by word
GlyphFx pop(double t, double gap = .04);                                           // springy scale
GlyphFx type(double t, double lettersPerSecond = 22);                              // typewriter
GlyphFx scatter(double t, double gap = .015, double dur = .9, float dist = 3.f);   // fly in from random places
GlyphFx sink(double t, double gap = .02, double dur = .45, float dist = .5f);      // leave downwards
}  // namespace reveal

// ---- images -------------------------------------------------------------------------------
class Texture {                // sRGB image or rendered canvas; use it in 2D or on a 3D material
 public:
  struct Data;
  Texture() = default;
  static Texture load(const std::string& path);
  static Texture fromPixels(int w, int h, const std::vector<uint8_t>& rgba);
  static Texture draw(int w, int h, const std::function<void(class Canvas&)>& fn);  // draw it with Canvas
  int width() const;
  int height() const;
  explicit operator bool() const { return bool(d); }
  vec4 sample(float u, float v, float lod = 0) const;     // premultiplied, sRGB-encoded, repeats
  std::shared_ptr<Data> d;
};
enum class Fit { Cover, Contain, Stretch };

struct Layer {
  float alpha = 1;
  float blur = 0;              // px, logical
  Blend blend = Blend::Normal;
  float goo = 0;               // px: shapes in the layer melt into each other like liquid
  const Path* mask = nullptr;  // keep only what is inside
};
enum class Matte { Alpha, AlphaInverted, Luma, LumaInverted };

struct RenderOptions { bool motionBlur = true; int samples = 4; float shutter = .5f; double fps = 30; float detail = 1; };

class Canvas {
 public:
  float w, h;                  // logical size: what you draw in, whatever the output resolution
  Canvas(float width, float height, float pixelScale = 1);
  ~Canvas();
  Canvas(const Canvas&) = delete;
  Canvas& operator=(const Canvas&) = delete;

  vec2 center() const { return {w / 2, h / 2}; }
  Rect bounds() const { return {0, 0, w, h}; }
  bool portrait() const { return h > w; }

  Canvas& save();
  Canvas& restore();
  size_t depth() const;                    // open save() calls
  void restoreTo(size_t depth);
  Canvas& translate(float x, float y);
  Canvas& scale(float x, float y);
  Canvas& scale(float s) { return scale(s, s); }
  Canvas& rotate(float a);
  Canvas& scaleAround(vec2 c, float s) { return translate(c.x, c.y).scale(s).translate(-c.x, -c.y); }
  Canvas& rotateAround(vec2 c, float a) { return translate(c.x, c.y).rotate(a).translate(-c.x, -c.y); }
  Canvas& alpha(float a);      // multiplies the current alpha
  Canvas& blend(Blend b);
  Canvas& clip(const Path& p); // intersects
  Canvas& transform(const mat3x2& m);
  mat3x2 matrix() const;       // current logical transform, in pixels

  void clear(const Paint& p);
  void fill(const Path& p, const Paint& paint);
  void stroke(const Path& p, const Paint& paint, const Stroke& s = {});
  void stroke(const Path& p, const Paint& paint, float width) { Stroke s; s.width = width; stroke(p, paint, s); }
  void rect(Rect r, const Paint& paint, float radius = 0) { fill(Path::rect(r, radius), paint); }
  void circle(vec2 c, float r, const Paint& paint) { fill(Path::circle(c, r), paint); }
  void line(vec2 a, vec2 b, const Paint& paint, float width = 2) { stroke(Path::line(a, b), paint, width); }
  void shadow(const Path& p, Color c, float blur, vec2 offset = {0, 0});   // draw before the shape
  void glow(const Path& p, Color c, float radius);                         // additive

  TextBox text(const std::string& s, vec2 pos, const TextStyle& st);       // pos = baseline of the first line
  TextBox textCentered(const std::string& s, Rect box, TextStyle st);      // centred both ways
  TextBox measure(const std::string& s, const TextStyle& st) const;
  Path textPath(const std::string& s, vec2 pos, const TextStyle& st) const;
  void textOnPath(const std::string& s, const Path& path, const TextStyle& st, float offset = 0);  // offset 0..1 along the path

  void image(const Texture& t, Rect r, Fit fit = Fit::Cover, float radius = 0);
  void place(const Canvas& other);                                         // draws another canvas over the full frame, under the current transform
  void shade(Rect r, const std::function<vec4(vec2 uv, vec2 px)>& fn);     // per-pixel, returns sRGB + alpha
  void layer(const Layer& l, const std::function<void(Canvas&)>& fn);
  // `content` shows only where `matte` is drawn (or bright, or empty: see Matte).
  void matte(const std::function<void(Canvas&)>& content, const std::function<void(Canvas&)>& matte, Matte mode = Matte::Alpha);
  // Real motion blur for 2D: draws `fn` at several moments inside the shutter and averages them.
  void motionBlur(double t, const std::function<void(Canvas&, double)>& fn, int samples = 8, float shutter = .5f);
  void backdropBlur(const Path& p, float radius, Color tint = {1, 1, 1, .08f});  // frosted glass

  // 3D scene as a layer. `build` fills the World for a given time and must depend only on that time:
  // the engine also calls it a moment earlier to get real motion blur.
  void scene3d(double t, const std::function<void(World&, double)>& build);

  void vignette(float amount = .35f, float size = .75f);
  void grain(float amount, uint32_t seed);
  void blur(float radius);     // the whole canvas

  // Low level: premultiplied, sRGB-encoded RGBA floats.
  int pw, ph;
  float ps;
  std::vector<float> px;
  RenderOptions options;
  void composite(const Canvas& src, float alpha = 1, Blend b = Blend::Normal);
  std::vector<uint8_t> rgba8(bool unpremultiply = false) const;
  bool savePng(const std::string& path) const;

 private:
  struct State;
  struct Mask;
  std::vector<State> st_;
  int dx0_ = 1 << 30, dy0_ = 1 << 30, dx1_ = 0, dy1_ = 0;   // region drawn so far
  void touch(int x0, int y0, int x1, int y1);
  template <class F> void blendMask(const Mask& m, float k, Blend b, const F& src);
  void paintMask(const Mask& m, const Paint& p, Blend b);
  void blendSolid(const Mask& m, float k, vec4 c);
  void rasterize(const std::vector<Path::Contour>& c, Mask& out, int pad = 0) const;
  struct Line { std::vector<uint32_t> cps; int firstWord; float width; };
  std::vector<Line> layout(const std::string& s, const TextStyle& st, int& words) const;
};

Path mix(const Path& a, const Path& b, float t);   // shape morph; Track<Path> gives shape keyframes

// Separable blur of an interleaved float image; near-Gaussian, cost independent of sigma.
void blurImage(std::vector<float>& img, int w, int h, int channels, float sigma);

}  // namespace kinora
