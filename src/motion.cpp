#include "kinora/motion.h"
#include <stdexcept>

namespace kinora {

mat3x2 Pose::matrix(vec2 a) const {
  float c = std::cos(rotate), s = std::sin(rotate);
  return mat3x2{1, 0, 0, 1, pos.x, pos.y} * mat3x2{c, s, -s, c, 0, 0} * mat3x2{1, 0, std::tan(skew), 1, 0, 0} * mat3x2{scale.x, 0, 0, scale.y, 0, 0} * mat3x2{1, 0, 0, 1, -a.x, -a.y};
}
Pose mix(const Pose& a, const Pose& b, float t) {
  Pose p;
  auto f = [t](float x, float y) { return x + (y - x) * t; };
  p.pos = a.pos + (b.pos - a.pos) * t; p.scale = a.scale + (b.scale - a.scale) * t;
  p.rotate = f(a.rotate, b.rotate); p.opacity = clamp01(f(a.opacity, b.opacity)); p.blur = std::max(0.f, f(a.blur, b.blur)); p.skew = f(a.skew, b.skew);
  return p;
}

MotionLayer& Comp::add(std::string name, std::function<void(Canvas&, double)> draw) {
  layers_.push_back(std::make_unique<MotionLayer>());
  layers_.back()->name = std::move(name);
  layers_.back()->draw = std::move(draw);
  return *layers_.back();
}
MotionLayer* Comp::find(const std::string& n) { return const_cast<MotionLayer*>(get(n)); }
const MotionLayer* Comp::get(const std::string& n) const {
  for (auto& l : layers_) if (l->name == n) return l.get();
  return nullptr;
}
Pose Comp::poseAt(const MotionLayer& l, double t) const {
  double u = t - l.in;
  Pose p = l.pose.at(u);
  if (!l.pos.empty()) p.pos = l.pos.at(u);
  if (!l.scale.empty()) p.scale = l.scale.at(u);
  if (!l.rotate.empty()) p.rotate = l.rotate.at(u);
  if (!l.opacity.empty()) p.opacity = clamp01(l.opacity.at(u));
  if (!l.blur.empty()) p.blur = l.blur.at(u);
  return l.rig ? l.rig(u, p) : p;
}
mat3x2 Comp::matrixAt(const Canvas& c, const MotionLayer& l, double t, float* op, float* bl, int depth) const {
  if (depth > 32) throw std::runtime_error("layer parents form a loop at: " + l.name);
  Pose p = poseAt(l, t);
  if (op) *op = p.opacity;
  if (bl) *bl = p.blur;
  mat3x2 m = p.matrix(l.anchor);
  if (!l.parent.empty()) {
    const MotionLayer* q = get(l.parent);
    if (!q) throw std::runtime_error("layer \"" + l.name + "\" has an unknown parent: " + l.parent);
    return matrixAt(c, *q, t, nullptr, nullptr, depth + 1) * m;     // the root of the chain applies the camera
  }
  return m;
}
void Comp::drawLayer(Canvas& c, const MotionLayer& l, double t) const {
  if (!l.draw || t < l.in || t >= l.out) return;
  float op, bl;
  auto world = [&](double at) {
    mat3x2 m = matrixAt(c, l, at, &op, &bl);
    if (!useCamera) return m;
    float d = camera.lens + l.z - camera.dolly.at(at), s = camera.zoom.at(at) * camera.lens / std::max(1.f, d);
    vec2 p = camera.pos.at(at);
    float r = -camera.rotate.at(at), cs = std::cos(r) * s, sn = std::sin(r) * s;
    if (d <= 1) op = 0;
    bl += camera.aperture * std::fabs(l.z - camera.focusZ) / std::max(1.f, d) * 40 * s;
    return mat3x2{1, 0, 0, 1, c.w / 2, c.h / 2} * mat3x2{cs, sn, -sn, cs, 0, 0} * mat3x2{1, 0, 0, 1, -c.w / 2 - p.x, -c.h / 2 - p.y} * m;
  };
  mat3x2 now = world(t);
  if (op <= .002f) return;
  float opacity = op, blur = bl;
  auto body = [&](Canvas& k, double at) {
    k.save();
    k.transform(world(at));
    l.draw(k, std::max(0.0, at - l.in));
    k.restore();
  };
  // As many motion-blur samples as the layer's own movement needs, none when it rests.
  int n = 1;
  if (l.motionBlur && c.options.motionBlur && shutter > 0) {
    double dt = shutter / c.options.fps;
    mat3x2 was = world(std::max(l.in, t - dt)), k = now;
    float r = 0, px = c.matrix().scale();
    for (vec2 q : {l.anchor, l.anchor + vec2(c.w * .12f, 0), l.anchor + vec2(0, c.h * .12f), l.anchor - vec2(c.w * .12f, 0)}) r = std::max(r, length(k * q - was * q) * px);
    if (r > 1.2f) n = std::min(maxSamples, std::max(3, int(r / 2.5f)));
  }
  auto paint = [&](Canvas& k) { if (n > 1) k.motionBlur(t, [&](Canvas& q, double at) { body(q, std::max(l.in, at)); }, n, shutter); else body(k, t); };
  bool plain = opacity > .998f && blur < .3f && l.goo <= 0 && l.blend == Blend::Normal && l.matte.empty();
  if (plain) { paint(c); return; }
  Layer o;
  o.alpha = opacity; o.blur = blur; o.goo = l.goo; o.blend = l.blend;
  if (l.matte.empty()) { c.layer(o, paint); return; }
  const MotionLayer* m = get(l.matte);
  if (!m) throw std::runtime_error("layer \"" + l.name + "\" has an unknown matte: " + l.matte);
  c.layer(o, [&](Canvas& k) { k.matte(paint, [&](Canvas& q) { drawLayer(q, *m, t); }, l.matteMode); });
}
void Comp::render(Canvas& c, double t) const {
  for (auto& l : layers_) {
    bool used = false;
    for (auto& k : layers_) used = used || k->matte == l->name;
    if (!used) drawLayer(c, *l, t);
  }
}

// ---- repeaters ----------------------------------------------------------------------------
void repeatLine(Canvas& c, int n, vec2 step, const std::function<void(Canvas&, Rep)>& fn) {
  for (int i = 0; i < n; i++) { c.save(); c.translate(step.x * (i - (n - 1) * .5f), step.y * (i - (n - 1) * .5f)); fn(c, {i, n, i, 0, n > 1 ? float(i) / (n - 1) : 0}); c.restore(); }
}
void repeatRadial(Canvas& c, int n, vec2 ctr, float r, const std::function<void(Canvas&, Rep)>& fn, bool orient) {
  for (int i = 0; i < n; i++) {
    float a = TAU * i / n - PI / 2;
    vec2 p = ctr + polar(a, r);
    c.save(); c.translate(p.x, p.y);
    if (orient) c.rotate(a + PI / 2);
    fn(c, {i, n, i, 0, float(i) / n});
    c.restore();
  }
}
void repeatGrid(Canvas& c, int cols, int rows, vec2 ctr, vec2 gap, const std::function<void(Canvas&, Rep)>& fn) {
  for (int y = 0; y < rows; y++) for (int x = 0; x < cols; x++) {
    c.save(); c.translate(ctr.x + (x - (cols - 1) * .5f) * gap.x, ctr.y + (y - (rows - 1) * .5f) * gap.y);
    int i = y * cols + x;
    fn(c, {i, cols * rows, x, y, cols * rows > 1 ? float(i) / (cols * rows - 1) : 0});
    c.restore();
  }
}
float delayOf(const Rep& r, Order o, int cols, int rows) {
  float x = cols > 1 ? float(r.col) / (cols - 1) : r.u, y = rows > 1 ? float(r.row) / (rows - 1) : (cols > 1 ? .5f : r.u);
  switch (o) {
    case Order::Forward: return r.u;
    case Order::Reverse: return 1 - r.u;
    case Order::Center: return clamp01(length(vec2(x - .5f, y - .5f)) / (rows > 1 && cols > 1 ? .7072f : .5f));
    case Order::Edges: return 1 - clamp01(length(vec2(x - .5f, y - .5f)) / (rows > 1 && cols > 1 ? .7072f : .5f));
    case Order::Random: return hash1(uint32_t(r.i) * 7 + 5);
    case Order::Diagonal: return (x + y) * .5f;
  }
  return 0;
}

// ---- kinetic type -------------------------------------------------------------------------
TextBox maskedText(Canvas& c, const std::string& s, vec2 pos, const TextStyle& st, double t, double gap, double dur, double leave) {
  TextBox box = c.measure(s, st);
  float x0 = pos.x - (st.align == Align::Center ? box.width / 2 : st.align == Align::Right ? box.width : 0);
  float lh = st.leading * st.size, top = st.font.capHeight() * st.size * 1.38f, low = st.size * .3f, travel = top + low;
  for (int i = 0; i < box.lines; i++) {
    float in = ramp(t, i * gap, i * gap + dur, ease::snappy), away = leave >= 0 ? ramp(t, leave + i * gap * .6, leave + i * gap * .6 + dur * .6, ease::inQuint) : 0;
    if (in <= 0 || away >= 1) continue;
    float base = pos.y + i * lh;
    TextStyle one = st;
    GlyphFx user = st.fx;
    one.fx = [i, user](Glyph& g) { if (g.line != i) g.alpha = 0; else if (user) user(g); };
    c.save();
    c.clip(Path::rect({x0 - st.size, base - top, box.width + st.size * 2, travel}));
    c.text(s, {pos.x, pos.y + (1 - in) * travel - away * travel}, one);
    c.restore();
  }
  return box;
}
void odometer(Canvas& c, double value, vec2 pos, const TextStyle& st, int dec, char group, char point) {
  double pw = std::pow(10.0, dec), units = std::max(0.0, value) * pw;
  std::string s = number(std::floor(units) / pw, dec, group, point);
  float dw = 0;
  for (char d = '0'; d <= '9'; d++) dw = std::max(dw, st.font.advance(uint32_t(d)) * st.size);
  auto adv = [&](char ch) { return ch >= '0' && ch <= '9' ? dw + st.tracking * st.size : (st.font.advance(uint32_t(ch)) + st.tracking) * st.size; };
  float total = 0;
  for (char ch : s) total += adv(ch);
  float x = pos.x - (st.align == Align::Center ? total / 2 : st.align == Align::Right ? total : 0), lh = st.size * 1.15f, cap = st.font.capHeight() * st.size;
  int place = 0;
  for (char ch : s) place += ch >= '0' && ch <= '9';
  for (char ch : s) {
    TextStyle one = st;
    one.align = Align::Center;
    float a = adv(ch);
    if (ch < '0' || ch > '9') { c.text(std::string(1, ch), {x + a / 2, pos.y}, one); x += a; continue; }
    place--;
    // A wheel turns only while every wheel to its right passes from 9 to 0.
    double p10 = std::pow(10.0, place), v = units / p10, whole = std::floor(v), frac = v - whole;
    float roll = place == 0 ? float(frac) : clamp01(float((frac - (1 - 1 / p10)) * p10));
    int d = int(std::fmod(whole, 10.0));
    c.save();
    c.clip(Path::rect({x - 2, pos.y - cap * 1.25f, a + 4, cap * 1.5f}));
    c.text(std::string(1, char('0' + d)), {x + a / 2, pos.y - roll * lh}, one);
    if (roll > .001f) c.text(std::string(1, char('0' + (d + 1) % 10)), {x + a / 2, pos.y + (1 - roll) * lh}, one);
    c.restore();
    x += a;
  }
}

// ---- accents ------------------------------------------------------------------------------
void burst(Canvas& c, vec2 at, double t, const Paint& paint, int rays, float r0, float r1, float width, double dur) {
  if (t < 0 || t > dur) return;
  float head = ramp(t, 0, dur * .8, ease::outQuint), tail = ramp(t, dur * .12, dur, ease::outCubic);
  for (int i = 0; i < rays; i++) {
    vec2 d = polar(TAU * i / rays - PI / 2, 1);
    c.stroke(Path::line(at + d * mix(r0, r1, tail), at + d * mix(r0, r1, head)), paint, width * (1 - tail * .7f));
  }
}
void ring(Canvas& c, vec2 at, double t, const Paint& paint, float radius, float width, double dur) {
  if (t < 0 || t > dur) return;
  float p = ramp(t, 0, dur, ease::outQuint), k = 1 - ramp(t, 0, dur, ease::outCubic);
  if (k > .01f) c.stroke(Path::circle(at, std::max(1.f, radius * p)), paint, width * k);
}
void confetti(Canvas& c, vec2 at, double t, const std::vector<Color>& colors, int count, float power, uint32_t seed) {
  if (t < 0 || colors.empty()) return;
  float T = float(t);
  for (int i = 0; i < count; i++) {
    Rng r(seed * 7919 + i);
    float an = -PI / 2 + r.range(-1.25f, 1.25f), v = power * r.range(.35f, 1), drag = r.range(1.6f, 2.8f), k = (1 - std::exp(-drag * T)) / drag;
    vec2 p = at + polar(an, v) * k + vec2(std::sin(T * r.range(3, 7) + r.range(0, TAU)) * 18 * T, 340 * T * T * r.range(.7f, 1.1f));
    float s = r.range(9, 20), flip = std::cos(T * r.range(6, 14) + r.range(0, TAU));
    Color col = colors[r.pick(int(colors.size()))];
    bool round = r.next() < .25f;
    if (p.y > c.h + 40) continue;
    c.save();
    c.translate(p.x, p.y); c.rotate(r.range(0, TAU) + T * r.range(-5, 5));
    c.scale(1, std::max(.08f, std::fabs(flip)));
    c.fill(round ? Path::circle({0, 0}, s * .5f) : Path::rect({-s * .5f, -s * .3f, s, s * .6f}, 1.5f), flip < 0 ? col.lighten(-.1f) : col);
    c.restore();
  }
}
void bandWipe(Canvas& c, float p, const std::vector<Color>& cols, float angle) {
  if (p <= 0 || p >= 1 || cols.empty()) return;
  float diag = std::sqrt(c.w * c.w + c.h * c.h);
  int n = int(cols.size());
  c.save();
  c.translate(c.w / 2, c.h / 2); c.rotate(angle);
  for (int i = 0; i < n; i++) {  // the last colour arrives last and leaves first
    float lag = n > 1 ? float(i) / (n - 1) * .3f : 0;
    float a = clamp01((p * 2 - lag) / .7f), b = clamp01((p * 2 - 1 - (.3f - lag)) / .7f);
    a = ease::swift(a); b = ease::swift(b);
    if (a <= 0 || b >= 1) continue;
    c.rect({-diag / 2 + diag * b, -diag / 2, diag * (a - b), diag}, cols[i]);
  }
  c.restore();
}

}  // namespace kinora
