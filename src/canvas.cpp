#include "kinora/canvas.h"
#include <cstring>
#include <mutex>
#include <stdexcept>
#include "kinora/parallel.h"
#include "kinora/scene3d.h"
#include "stb_image.h"
#ifdef __AVX2__
#include <immintrin.h>
#endif
#include "stb_image_write.h"

namespace kinora {

struct Canvas::Mask {
  int x0 = 0, y0 = 0, w = 0, h = 0;
  std::vector<float> a;
};
struct Canvas::State {
  mat3x2 m;
  float alpha = 1;
  Blend blend = Blend::Normal;
  std::shared_ptr<Mask> clip;
};

// Frame buffers are recycled: a layer costs only the pixels it touched.
// (Never destroyed: canvases in a film's globals may outlive this file's.)
static std::vector<std::vector<float>>& pool() { static auto* p = new std::vector<std::vector<float>>; return *p; }
static std::mutex g_poolM;

Canvas::Canvas(float width, float height, float scale) : w(width), h(height) {
  pw = std::max(1, int(std::lround(width * scale)));
  ph = std::max(1, int(std::lround(height * scale)));
  ps = scale;
  size_t n = size_t(pw) * ph * 4;
  {
    std::lock_guard<std::mutex> l(g_poolM);
    auto& free = pool();
    for (size_t i = 0; i < free.size(); i++)
      if (free[i].size() == n) { px = std::move(free[i]); free.erase(free.begin() + i); break; }
  }
  if (px.empty()) px.assign(n, 0.f);
  State s;
  s.m = {ps, 0, 0, ps, 0, 0};
  st_.push_back(s);
}
Canvas::~Canvas() {
  if (px.size() != size_t(pw) * ph * 4) return;
  if (dx1_ > dx0_) parallelFor(dy1_ - dy0_, 64, [&](int a, int b) {
    for (int y = dy0_ + a; y < dy0_ + b; y++) std::memset(&px[(size_t(y) * pw + dx0_) * 4], 0, size_t(dx1_ - dx0_) * 16);
  });
  std::lock_guard<std::mutex> l(g_poolM);
  if (pool().size() < 6) pool().push_back(std::move(px));
}
void Canvas::touch(int x0, int y0, int x1, int y1) {
  dx0_ = std::min(dx0_, std::max(0, x0)); dy0_ = std::min(dy0_, std::max(0, y0));
  dx1_ = std::max(dx1_, std::min(pw, x1)); dy1_ = std::max(dy1_, std::min(ph, y1));
}

Canvas& Canvas::save() { st_.push_back(State(st_.back())); return *this; }
Canvas& Canvas::restore() { if (st_.size() > 1) st_.pop_back(); return *this; }
size_t Canvas::depth() const { return st_.size(); }
void Canvas::restoreTo(size_t n) { while (st_.size() > std::max<size_t>(1, n)) st_.pop_back(); }
Canvas& Canvas::translate(float x, float y) { st_.back().m = st_.back().m * mat3x2{1, 0, 0, 1, x, y}; return *this; }
Canvas& Canvas::scale(float x, float y) { st_.back().m = st_.back().m * mat3x2{x, 0, 0, y, 0, 0}; return *this; }
Canvas& Canvas::rotate(float a) { float c = std::cos(a), s = std::sin(a); st_.back().m = st_.back().m * mat3x2{c, s, -s, c, 0, 0}; return *this; }
Canvas& Canvas::transform(const mat3x2& m) { st_.back().m = st_.back().m * m; return *this; }
mat3x2 Canvas::matrix() const { return st_.back().m; }
Canvas& Canvas::alpha(float a) { st_.back().alpha *= clamp01(a); return *this; }
Canvas& Canvas::blend(Blend b) { st_.back().blend = b; return *this; }

// Exact-area coverage: every edge deposits signed area per row, a running sum turns it into coverage.
void Canvas::rasterize(const std::vector<Path::Contour>& cs, Mask& m, int pad) const {
  float x0 = 1e30f, y0 = 1e30f, x1 = -1e30f, y1 = -1e30f;
  size_t edges = 0;
  for (auto& c : cs) for (auto p : c.p) {
    if (!(std::fabs(p.x) < 1e8f && std::fabs(p.y) < 1e8f)) { m.w = m.h = 0; return; }  // NaN too
    x0 = std::min(x0, p.x); y0 = std::min(y0, p.y); x1 = std::max(x1, p.x); y1 = std::max(y1, p.y); edges++;
  }
  x0 = clamp(x0, float(-pad), float(pw + pad)); x1 = clamp(x1, float(-pad), float(pw + pad));
  y0 = clamp(y0, float(-pad), float(ph + pad)); y1 = clamp(y1, float(-pad), float(ph + pad));
  m.x0 = int(std::floor(x0)) - pad; m.y0 = int(std::floor(y0)) - pad;
  m.w = int(std::ceil(x1)) + pad - m.x0; m.h = int(std::ceil(y1)) + pad - m.y0;
  if (edges < 3 || x1 <= x0 || y1 <= y0) { m.w = m.h = 0; return; }
  const int W = m.w, H = m.h, stride = W + 2;
  // Kept between calls and always handed back as zeros, so a shape costs its outline here, not its bounding box.
  static thread_local std::vector<float> kept;
  if (kept.size() < size_t(stride) * H) kept.assign(size_t(stride) * H, 0.f);
  float* acc = kept.data();
  m.a.assign(size_t(W) * H, 0.f);
  auto band = [&, acc](int ya, int yb) {
    std::vector<std::pair<int, int>> span(size_t(yb - ya), {W + 2, 0});   // the columns of each row an edge touched
    auto edge = [&](vec2 p, vec2 q) {
      p.x -= m.x0; q.x -= m.x0; p.y -= m.y0; q.y -= m.y0;
      if (p.y == q.y) return;
      float dir = 1;
      if (p.y > q.y) { std::swap(p, q); dir = -1; }
      if (q.y <= ya || p.y >= yb) return;
      float dxdy = (q.x - p.x) / (q.y - p.y), x = p.x;
      if (p.y < ya) x += (ya - p.y) * dxdy;
      int last = std::min(yb, int(std::ceil(q.y)));
      for (int y = std::max(ya, int(p.y)); y < last; y++) {
        float* row = acc + size_t(y) * stride;
        float dy = std::min(float(y + 1), q.y) - std::max(float(y), p.y), xn = x + dxdy * dy, d = dy * dir;
        float a = clamp(std::min(x, xn), 0.f, float(W)), b = clamp(std::max(x, xn), 0.f, float(W));
        x = xn;
        int ai = int(a), bi = int(std::ceil(b));
        auto& sp = span[size_t(y - ya)];
        sp.first = std::min(sp.first, ai); sp.second = std::max(sp.second, std::max(ai + 2, bi + 1));
        if (bi <= ai + 1) { float mid = .5f * (a + b) - ai; row[ai] += d * (1 - mid); row[ai + 1] += d * mid; }
        else {
          float s = 1 / (b - a), af = a - ai, a0 = .5f * s * (1 - af) * (1 - af), bf = b - bi + 1, am = .5f * s * bf * bf;
          row[ai] += d * a0;
          if (bi == ai + 2) row[ai + 1] += d * (1 - a0 - am);
          else {
            float a1 = s * (1.5f - af);
            row[ai + 1] += d * (a1 - a0);
            for (int xi = ai + 2; xi < bi - 1; xi++) row[xi] += d * s;
            row[bi - 1] += d * (1 - (a1 + (bi - ai - 3) * s) - am);
          }
          row[bi] += d * am;
        }
      }
    };
    for (auto& c : cs) {
      if (c.p.size() < 2) continue;
      for (size_t i = 1; i < c.p.size(); i++) edge(c.p[i - 1], c.p[i]);
      edge(c.p.back(), c.p[0]);
    }
    for (int y = ya; y < yb; y++) {
      float* r = acc + size_t(y) * stride;
      float* o = &m.a[size_t(y) * W];
      auto [x, end] = span[size_t(y - ya)];
      if (x >= end) continue;
      float s = 0, v = 0;
      const int in = std::min(end, W);
      auto one = [&] { s += r[x]; r[x] = 0; v = std::fabs(s); v = v > 1 ? 1 : (v < .002f ? 0 : v); o[x] = v; x++; };
#ifdef __AVX2__
      while (x + 8 <= in) {
        __m256i e = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(r + x));
        if (_mm256_testz_si256(e, e)) { if (v != 0) _mm256_storeu_ps(o + x, _mm256_set1_ps(v)); x += 8; }   // between edges
        else for (int i = 0; i < 8; i++) one();
      }
#endif
      while (x < in) one();
      for (int i = in; i < end; i++) r[i] = 0;
      if (v != 0) std::fill(o + in, o + W, v);
    }
  };
  if (size_t(W) * H < 60000) band(0, H);
  else parallelFor(H, 64, band);
}

template <class F> void Canvas::blendMask(const Mask& m, float k, Blend mode, const F& src) {
  const State& s = st_.back();
  int x0 = std::max(0, m.x0), x1 = std::min(pw, m.x0 + m.w), y0 = std::max(0, m.y0), y1 = std::min(ph, m.y0 + m.h);
  const Mask* c = s.clip.get();
  if (c) { x0 = std::max(x0, c->x0); x1 = std::min(x1, c->x0 + c->w); y0 = std::max(y0, c->y0); y1 = std::min(y1, c->y0 + c->h); }
  if (x1 <= x0 || y1 <= y0 || k <= 0) return;
  touch(x0, y0, x1, y1);
  auto rows = [&](int a, int b) {
    for (int y = y0 + a; y < y0 + b; y++) {
      const float* ma = m.a.data() + ptrdiff_t(y - m.y0) * m.w - m.x0;
      const float* ca = c ? c->a.data() + ptrdiff_t(y - c->y0) * c->w - c->x0 : nullptr;
      float* d = &px[size_t(y) * pw * 4];
      for (int x = x0; x < x1; x++) {
        float cov = ma[x] * k;
        if (ca) cov *= ca[x];
        if (cov <= 0) continue;
        vec4 v = src(x, y);
        float sr = v.x * cov, sg = v.y * cov, sb = v.z * cov, sa = v.w * cov, *q = d + x * 4, ia = 1 - sa;
        switch (mode) {
          case Blend::Normal: q[0] = sr + q[0] * ia; q[1] = sg + q[1] * ia; q[2] = sb + q[2] * ia; q[3] = sa + q[3] * ia; break;
          case Blend::Add: q[0] += sr; q[1] += sg; q[2] += sb; break;
          case Blend::Screen: q[0] += sr - sr * q[0]; q[1] += sg - sg * q[1]; q[2] += sb - sb * q[2]; q[3] = sa + q[3] * ia; break;
          case Blend::Multiply: {
            float da = 1 - q[3];
            q[0] = sr * q[0] + sr * da + q[0] * ia; q[1] = sg * q[1] + sg * da + q[1] * ia; q[2] = sb * q[2] + sb * da + q[2] * ia;
            q[3] = sa + q[3] * ia; break;
          }
        }
      }
    }
  };
  if ((x1 - x0) * (y1 - y0) < 40000) rows(0, y1 - y0);
  else parallelFor(y1 - y0, 32, rows);
}

static vec4 premul(Color c) { return {c.r * c.a, c.g * c.a, c.b * c.a, c.a}; }

// blendMask for one colour in normal mode, which is most of what a 2D film draws. Same arithmetic, eight pixels at a time.
void Canvas::blendSolid(const Mask& m, float k, vec4 c) {
#if defined(__AVX2__) && defined(__FMA__)
  const Mask* cl = st_.back().clip.get();
  int x0 = std::max(0, m.x0), x1 = std::min(pw, m.x0 + m.w), y0 = std::max(0, m.y0), y1 = std::min(ph, m.y0 + m.h);
  if (cl) { x0 = std::max(x0, cl->x0); x1 = std::min(x1, cl->x0 + cl->w); y0 = std::max(y0, cl->y0); y1 = std::min(y1, cl->y0 + cl->h); }
  if (x1 <= x0 || y1 <= y0 || k <= 0) return;
  touch(x0, y0, x1, y1);
  auto rows = [&](int a, int b) {
    const __m128 c4 = _mm_setr_ps(c.x, c.y, c.z, c.w);
    const __m256 color = _mm256_set_m128(c4, c4), alpha = _mm256_set1_ps(c.w), one = _mm256_set1_ps(1), k8 = _mm256_set1_ps(k);
    const __m256i pair[4] = {_mm256_setr_epi32(0, 0, 0, 0, 1, 1, 1, 1), _mm256_setr_epi32(2, 2, 2, 2, 3, 3, 3, 3),
                             _mm256_setr_epi32(4, 4, 4, 4, 5, 5, 5, 5), _mm256_setr_epi32(6, 6, 6, 6, 7, 7, 7, 7)};
    for (int y = y0 + a; y < y0 + b; y++) {
      const float* ma = m.a.data() + ptrdiff_t(y - m.y0) * m.w - m.x0;
      const float* ca = cl ? cl->a.data() + ptrdiff_t(y - cl->y0) * cl->w - cl->x0 : nullptr;
      float* d = &px[size_t(y) * pw * 4];
      int x = x0;
      for (; x + 8 <= x1; x += 8) {
        __m256 cov = _mm256_mul_ps(_mm256_loadu_ps(ma + x), k8);
        if (ca) cov = _mm256_mul_ps(cov, _mm256_loadu_ps(ca + x));
        if (!_mm256_movemask_ps(_mm256_cmp_ps(cov, _mm256_setzero_ps(), _CMP_GT_OQ))) continue;
        float* q = d + x * 4;
        if (c.w == 1 && _mm256_movemask_ps(_mm256_cmp_ps(cov, one, _CMP_EQ_OQ)) == 255) {
          for (int i = 0; i < 4; i++) _mm256_storeu_ps(q + i * 8, color);
          continue;
        }
        for (int i = 0; i < 4; i++) {
          __m256 v = _mm256_permutevar8x32_ps(cov, pair[i]), keep = _mm256_fnmadd_ps(alpha, v, one);
          _mm256_storeu_ps(q + i * 8, _mm256_fmadd_ps(_mm256_loadu_ps(q + i * 8), keep, _mm256_mul_ps(color, v)));
        }
      }
      for (; x < x1; x++) {
        float cov = ma[x] * k;
        if (ca) cov *= ca[x];
        if (cov <= 0) continue;
        __m128 v = _mm_set1_ps(cov), keep = _mm_set1_ps(1 - c.w * cov);
        _mm_storeu_ps(d + x * 4, _mm_fmadd_ps(_mm_loadu_ps(d + x * 4), keep, _mm_mul_ps(c4, v)));
      }
    }
  };
  if ((x1 - x0) * (y1 - y0) < 40000) rows(0, y1 - y0);
  else parallelFor(y1 - y0, 32, rows);
#else
  blendMask(m, k, Blend::Normal, [c](int, int) { return c; });
#endif
}

void Canvas::paintMask(const Mask& m, const Paint& p, Blend b) {
  float k = st_.back().alpha;
  if (p.kind == Paint::Solid || p.stops.empty()) {
    vec4 c = premul(p.kind == Paint::Solid ? p.color : Color(0, 0, 0, 0));
    if (b == Blend::Normal) blendSolid(m, k, c);
    else blendMask(m, k, b, [c](int, int) { return c; });
    return;
  }
  const int N = 512;
  std::vector<vec4> lut(N + 1);
  for (int i = 0, j = 0; i <= N; i++) {
    float t = float(i) / N;
    while (j + 1 < int(p.stops.size()) && p.stops[j + 1].t < t) j++;
    const Stop &a = p.stops[j], &c = p.stops[std::min(j + 1, int(p.stops.size()) - 1)];
    lut[i] = premul(mix(a.c, c.c, c.t > a.t ? (t - a.t) / (c.t - a.t) : (t >= c.t ? 1.f : 0.f)));
  }
  auto at = [&lut](float t) { t = clamp01(t) * N; int i = std::min(int(t), N - 1); float f = t - i; return lut[i] * (1 - f) + lut[i + 1] * f; };
  mat3x2 inv = st_.back().m.inverse();
  if (p.kind == Paint::Linear) {
    vec2 d = p.p1 - p.p0; float l = 1 / std::max(1e-9f, dot(d, d));
    blendMask(m, k, b, [&](int x, int y) { return at(dot(inv * vec2(x + .5f, y + .5f) - p.p0, d) * l); });
  } else if (p.kind == Paint::Radial) {
    float l = 1 / std::max(1e-6f, p.radius);
    blendMask(m, k, b, [&](int x, int y) { return at(length(inv * vec2(x + .5f, y + .5f) - p.p0) * l); });
  } else {
    blendMask(m, k, b, [&](int x, int y) { vec2 q = inv * vec2(x + .5f, y + .5f) - p.p0; return at(fract((std::atan2(q.y, q.x) - p.angle) / TAU)); });
  }
}

void Canvas::clear(const Paint& p) {
  if (p.kind == Paint::Solid) {
    vec4 c = premul(p.color);
    touch(0, 0, pw, ph);
    parallelFor(ph, 64, [&](int a, int b) {
      size_t i = size_t(a) * pw, e = size_t(b) * pw;
#ifdef __AVX2__
      // Past the caches: a frame is bigger than they are, and reading the old pixels first would be for nothing.
      if (reinterpret_cast<uintptr_t>(px.data()) % 16 == 0 && size_t(pw) * ph > 500000) {
        const __m128 v = _mm_setr_ps(c.x, c.y, c.z, c.w);
        for (; i < e; i++) _mm_stream_ps(&px[i * 4], v);
        _mm_sfence();
      }
#endif
      for (; i < e; i++) std::memcpy(&px[i * 4], &c, 16);
    });
    return;
  }
  save();
  st_.back().m = {ps, 0, 0, ps, 0, 0}; st_.back().alpha = 1; st_.back().clip.reset(); st_.back().blend = Blend::Normal;
  rect(bounds(), p);
  restore();
}
void Canvas::fill(const Path& p, const Paint& paint) {
  if (st_.back().alpha <= 0) return;
  Mask m;
  rasterize(p.flatten(st_.back().m), m);
  if (m.w) paintMask(m, paint, st_.back().blend);
}
Canvas& Canvas::clip(const Path& p) {
  auto m = std::make_shared<Mask>();
  rasterize(p.flatten(st_.back().m), *m);
  auto old = st_.back().clip;
  if (old && m->w) {
    parallelFor(m->h, 64, [&](int a, int b) {
      for (int y = a; y < b; y++) for (int x = 0; x < m->w; x++) {
        int ox = x + m->x0 - old->x0, oy = y + m->y0 - old->y0;
        m->a[size_t(y) * m->w + x] *= ox >= 0 && oy >= 0 && ox < old->w && oy < old->h ? old->a[size_t(oy) * old->w + ox] : 0.f;
      }
    });
  }
  st_.back().clip = m;
  return *this;
}

// ---- strokes ------------------------------------------------------------------------------
static void strokeContour(const std::vector<vec2>& in, bool closed, float r, bool round, std::vector<Path::Contour>& out) {
  std::vector<vec2> p;
  for (auto v : in) if (p.empty() || length(v - p.back()) > 1e-3f) p.push_back(v);
  if (closed && p.size() > 2 && length(p.front() - p.back()) < 1e-3f) p.pop_back();
  int n = int(p.size());
  auto arc = [&](std::vector<vec2>& o, vec2 c, float a0, float a1) {
    int k = std::max(1, int(std::ceil(std::fabs(a1 - a0) / std::max(.12f, 2 * std::acos(std::max(0.f, 1 - .1f / std::max(r, .11f)))))));
    for (int i = 0; i <= k; i++) o.push_back(c + polar(a0 + (a1 - a0) * i / k, r));
  };
  if (n == 1) { if (round) { Path::Contour c; arc(c.p, p[0], 0, TAU); c.closed = true; out.push_back(c); } return; }
  if (n < 2) return;
  if (n < 3) closed = false;
  auto dirAt = [&](int i) { return normalize(p[(i + 1) % n] - p[i % n]); };
  // Offsets one side; positive side is to the left of travel in y-down space.
  auto side = [&](std::vector<vec2>& o, float s) {
    int segs = closed ? n : n - 1;
    for (int j = closed ? 0 : 1; j < (closed ? n : n - 1); j++) {
      vec2 a = dirAt((j - 1 + segs) % segs), b = dirAt(j), na = vec2(a.y, -a.x) * s, nb = vec2(b.y, -b.x) * s;
      float cs = dot(a, b), turn = cross(a, b) * s;
      if (cs > .92f) { vec2 m = normalize(na + nb); o.push_back(p[j] + m * (r / std::max(.5f, dot(m, na)))); }
      else if (turn > 0) {
        float a0 = std::atan2(na.y, na.x), a1 = std::atan2(nb.y, nb.x);
        while (a1 - a0 > PI) a1 -= TAU;
        while (a1 - a0 < -PI) a1 += TAU;
        arc(o, p[j], a0, a1);
      } else { o.push_back(p[j] + na * r); o.push_back(p[j]); o.push_back(p[j] + nb * r); }
    }
  };
  if (closed) {
    Path::Contour a, b;
    a.closed = b.closed = true;
    side(a.p, 1); side(b.p, -1);
    std::reverse(b.p.begin(), b.p.end());
    out.push_back(a); out.push_back(b);
    return;
  }
  Path::Contour c;
  c.closed = true;
  vec2 d0 = dirAt(0), d1 = dirAt(n - 2), n0(d0.y, -d0.x), n1(d1.y, -d1.x);
  c.p.push_back(p[0] + n0 * r);
  side(c.p, 1);
  c.p.push_back(p[n - 1] + n1 * r);
  if (round) { float a = std::atan2(n1.y, n1.x); arc(c.p, p[n - 1], a, a + PI); }
  std::vector<vec2> back{p[0] - n0 * r};
  side(back, -1);
  back.push_back(p[n - 1] - n1 * r);
  c.p.insert(c.p.end(), back.rbegin(), back.rend());
  if (round) { float a = std::atan2(-n0.y, -n0.x); arc(c.p, p[0], a, a + PI); }
  out.push_back(c);
}

void Canvas::stroke(const Path& path, const Paint& paint, const Stroke& s) {
  if (st_.back().alpha <= 0 || s.width <= 0 || s.to <= s.from) return;
  const mat3x2& m = st_.back().m;
  float k = m.scale(), r = s.width * k * .5f, thin = 1;
  if (r < .35f) { thin = r / .35f; r = .35f; }  // hairlines fade instead of breaking up
  std::vector<Path::Contour> out;
  for (auto& c : path.flatten(m)) {
    bool whole = s.from <= 0 && s.to >= 1 && s.dash.empty();
    if (whole) { strokeContour(c.p, c.closed, r, s.round, out); continue; }
    std::vector<vec2> p = c.p;
    if (c.closed && !p.empty()) p.push_back(p[0]);
    float len = 0;
    for (size_t i = 1; i < p.size(); i++) len += length(p[i] - p[i - 1]);
    float a = clamp01(s.from) * len, b = clamp01(s.to) * len;
    std::vector<vec2> ranges;
    float cyc = 0;
    for (float d : s.dash) cyc += d * k;
    if (s.dash.empty() || cyc <= .01f) ranges.push_back({a, b});
    else {
      float x = -std::fmod(s.dashOffset * k, cyc);
      if (x > 0) x -= cyc;
      for (size_t i = 0; x < b; i++) {
        float d = s.dash[i % s.dash.size()] * k;
        if (i % 2 == 0 && x + d > a) ranges.push_back({std::max(a, x), std::min(b, x + d)});
        x += d;
      }
    }
    size_t i = 1;
    float at = 0;
    for (auto g : ranges) {
      if (g.y <= g.x) continue;
      std::vector<vec2> q;
      while (i < p.size() && at + length(p[i] - p[i - 1]) < g.x) { at += length(p[i] - p[i - 1]); i++; }
      size_t j = i;
      float t = at;
      for (; j < p.size(); j++) {
        float l = length(p[j] - p[j - 1]);
        if (q.empty()) q.push_back(l > 0 ? mix(p[j - 1], p[j], (g.x - t) / l) : p[j]);
        if (t + l >= g.y) { q.push_back(l > 0 ? mix(p[j - 1], p[j], (g.y - t) / l) : p[j]); break; }
        q.push_back(p[j]);
        t += l;
      }
      strokeContour(q, false, r, s.round, out);
    }
  }
  Mask mask;
  rasterize(out, mask);
  if (!mask.w) return;
  if (thin < 1) for (auto& v : mask.a) v *= thin;
  paintMask(mask, paint, st_.back().blend);
}

// ---- blur ---------------------------------------------------------------------------------
static void boxBlur(std::vector<float>& img, int w, int h, int ch, float sigma) {
  int rad[3];
  float ideal = std::sqrt(4 * sigma * sigma + 1);
  int wl = int(ideal);
  if (wl % 2 == 0) wl--;
  int mm = int(std::lround((12 * sigma * sigma - 3 * wl * wl - 12 * wl - 9) / (-4.f * wl - 4)));
  for (int i = 0; i < 3; i++) rad[i] = ((i < mm ? wl : wl + 2) - 1) / 2;
  std::vector<float> tmp(img.size());
  for (int pass = 0; pass < 3; pass++) {
    int r = rad[pass];
    if (r <= 0) continue;
    float k = 1.f / (2 * r + 1);
    parallelFor(h, 32, [&](int a, int b) {
      for (int y = a; y < b; y++) for (int c = 0; c < ch; c++) {
        const float* s = &img[size_t(y) * w * ch] + c;
        float *d = &tmp[size_t(y) * w * ch] + c, sum = 0;
        for (int x = 0; x < std::min(w, r); x++) sum += s[x * ch];
        for (int x = 0; x < w; x++) {
          if (x + r < w) sum += s[(x + r) * ch];
          if (x - r - 1 >= 0) sum -= s[(x - r - 1) * ch];
          d[x * ch] = sum * k;
        }
      }
    });
    int cols = w * ch;
    parallelFor(cols, 256, [&](int a, int b) {
      std::vector<float> sum(b - a, 0.f);
      for (int y = 0; y < std::min(h, r); y++) { const float* s = &tmp[size_t(y) * cols]; for (int x = a; x < b; x++) sum[x - a] += s[x]; }
      for (int y = 0; y < h; y++) {
        if (y + r < h) { const float* s = &tmp[size_t(y + r) * cols]; for (int x = a; x < b; x++) sum[x - a] += s[x]; }
        if (y - r - 1 >= 0) { const float* s = &tmp[size_t(y - r - 1) * cols]; for (int x = a; x < b; x++) sum[x - a] -= s[x]; }
        float* d = &img[size_t(y) * cols];
        for (int x = a; x < b; x++) d[x] = sum[x - a] * k;
      }
    });
  }
}
void blurImage(std::vector<float>& img, int w, int h, int ch, float sigma) {
  if (sigma < .3f || w <= 0 || h <= 0) return;
  int f = sigma > 24 ? 8 : sigma > 12 ? 4 : sigma > 6 ? 2 : 1;
  if (f == 1) { boxBlur(img, w, h, ch, sigma); return; }
  int W = (w + f - 1) / f + 1, H = (h + f - 1) / f + 1;
  std::vector<float> s(size_t(W) * H * ch, 0.f);
  float k = 1.f / (f * f);
  parallelFor(H, 16, [&](int a, int b) {
    for (int y = a; y < b; y++) for (int yy = y * f; yy < std::min(h, y * f + f); yy++) {
      const float* p = &img[size_t(yy) * w * ch];
      float* d = &s[size_t(y) * W * ch];
      for (int x = 0; x < w; x++) for (int c = 0; c < ch; c++) d[x / f * ch + c] += p[x * ch + c] * k;
    }
  });
  boxBlur(s, W, H, ch, sigma / f);
  parallelFor(h, 32, [&](int a, int b) {
    for (int y = a; y < b; y++) {
      float v = std::max(0.f, (y + .5f) / f - .5f);
      int y0 = int(v), y1 = std::min(y0 + 1, H - 1);
      float fy = v - y0;
      const float *A = &s[size_t(y0) * W * ch], *B = &s[size_t(y1) * W * ch];
      float* d = &img[size_t(y) * w * ch];
      for (int x = 0; x < w; x++) {
        float u = std::max(0.f, (x + .5f) / f - .5f);
        int x0 = int(u), x1 = std::min(x0 + 1, W - 1);
        float fx = u - x0;
        for (int c = 0; c < ch; c++)
          d[x * ch + c] = (A[x0 * ch + c] * (1 - fx) + A[x1 * ch + c] * fx) * (1 - fy) + (B[x0 * ch + c] * (1 - fx) + B[x1 * ch + c] * fx) * fy;
      }
    }
  });
}

void Canvas::shadow(const Path& p, Color c, float blur, vec2 off) {
  if (st_.back().alpha <= 0) return;
  float sigma = blur * .5f * st_.back().m.scale();
  Mask m;
  rasterize(p.flatten(st_.back().m * mat3x2{1, 0, 0, 1, off.x, off.y}), m, int(std::ceil(sigma * 3)) + 2);
  if (!m.w) return;
  blurImage(m.a, m.w, m.h, 1, sigma);
  paintMask(m, c, st_.back().blend);
}
void Canvas::glow(const Path& p, Color c, float radius) {
  save();
  blend(Blend::Add);
  shadow(p, c, radius);
  shadow(p, c.alpha(.6f), radius * .35f);
  restore();
}
void Canvas::blur(float r) {
  float sigma = r * .5f * ps;
  if (sigma < .3f || dx1_ <= dx0_) return;
  int pad = int(std::ceil(sigma * 3)) + 2;
  int x0 = std::max(0, dx0_ - pad), y0 = std::max(0, dy0_ - pad), x1 = std::min(pw, dx1_ + pad), y1 = std::min(ph, dy1_ + pad), W = x1 - x0, H = y1 - y0;
  if (W == pw && H == ph) {  // full frame: fade edges in from the border colour instead of black
    int P = std::min(pad, 256), WW = pw + 2 * P, HH = ph + 2 * P;
    std::vector<float> t(size_t(WW) * HH * 4);
    parallelFor(HH, 64, [&](int a, int b) { for (int y = a; y < b; y++) { int sy = std::max(0, std::min(ph - 1, y - P)); for (int x = 0; x < WW; x++) std::memcpy(&t[(size_t(y) * WW + x) * 4], &px[(size_t(sy) * pw + std::max(0, std::min(pw - 1, x - P))) * 4], 16); } });
    blurImage(t, WW, HH, 4, sigma);
    parallelFor(ph, 64, [&](int a, int b) { for (int y = a; y < b; y++) std::memcpy(&px[size_t(y) * pw * 4], &t[(size_t(y + P) * WW + P) * 4], size_t(pw) * 16); });
    return;
  }
  std::vector<float> t(size_t(W) * H * 4);
  for (int y = 0; y < H; y++) std::memcpy(&t[size_t(y) * W * 4], &px[(size_t(y + y0) * pw + x0) * 4], size_t(W) * 16);
  blurImage(t, W, H, 4, sigma);
  for (int y = 0; y < H; y++) std::memcpy(&px[(size_t(y + y0) * pw + x0) * 4], &t[size_t(y) * W * 4], size_t(W) * 16);
  touch(x0, y0, x1, y1);
}
void Canvas::backdropBlur(const Path& p, float radius, Color tint) {
  Mask m;
  rasterize(p.flatten(st_.back().m), m);
  if (!m.w) return;
  float sigma = radius * .5f * st_.back().m.scale();
  int pad = int(std::ceil(sigma * 2)) + 2, W = m.w + 2 * pad, H = m.h + 2 * pad;
  std::vector<float> t(size_t(W) * H * 4);
  parallelFor(H, 64, [&](int a, int b) {
    for (int y = a; y < b; y++) for (int x = 0; x < W; x++)
      std::memcpy(&t[(size_t(y) * W + x) * 4], &px[(size_t(std::max(0, std::min(ph - 1, y + m.y0 - pad))) * pw + std::max(0, std::min(pw - 1, x + m.x0 - pad))) * 4], 16);
  });
  blurImage(t, W, H, 4, sigma);
  vec4 c = premul(tint);
  blendMask(m, st_.back().alpha, Blend::Normal, [&](int x, int y) { const float* s = &t[(size_t(y - m.y0 + pad) * W + x - m.x0 + pad) * 4]; return c + vec4(s[0], s[1], s[2], s[3]) * (1 - c.w); });
}

void Canvas::composite(const Canvas& s, float k, Blend b) {
  if (s.dx1_ <= s.dx0_ || s.pw != pw || s.ph != ph) return;
  Mask m;
  m.x0 = s.dx0_; m.y0 = s.dy0_; m.w = s.dx1_ - s.dx0_; m.h = s.dy1_ - s.dy0_;
  m.a.assign(size_t(m.w) * m.h, 1.f);
  const float* q = s.px.data();
  int W = pw;
  blendMask(m, k, b, [q, W](int x, int y) { const float* p = q + (size_t(y) * W + x) * 4; return vec4(p[0], p[1], p[2], p[3]); });
}
void Canvas::place(const Canvas& s) {
  if (s.dx1_ <= s.dx0_) return;
  Mask m;
  rasterize(Path::rect(bounds()).flatten(st_.back().m), m);
  if (!m.w) return;
  mat3x2 inv = st_.back().m.inverse();
  float kx = s.pw / w, ky = s.ph / h;
  const float* q = s.px.data();
  int W = s.pw, H = s.ph;
  blendMask(m, st_.back().alpha, st_.back().blend, [&](int x, int y) {
    vec2 p = inv * vec2(x + .5f, y + .5f);
    float u = clamp(p.x * kx - .5f, 0, W - 1.f), v = clamp(p.y * ky - .5f, 0, H - 1.f);
    int xi = int(u), yi = int(v), x1 = std::min(W - 1, xi + 1), y1 = std::min(H - 1, yi + 1);
    float fx = u - xi, fy = v - yi, o[4];
    const float *a = q + (size_t(yi) * W + xi) * 4, *b = q + (size_t(yi) * W + x1) * 4, *c = q + (size_t(y1) * W + xi) * 4, *d = q + (size_t(y1) * W + x1) * 4;
    for (int i = 0; i < 4; i++) o[i] = (a[i] * (1 - fx) + b[i] * fx) * (1 - fy) + (c[i] * (1 - fx) + d[i] * fx) * fy;
    return vec4(o[0], o[1], o[2], o[3]);
  });
}
void Canvas::layer(const Layer& l, const std::function<void(Canvas&)>& fn) {
  if (l.alpha <= 0 || st_.back().alpha <= 0) return;
  Canvas t(w, h, ps);
  t.options = options;
  t.st_.back().m = st_.back().m;
  fn(t);
  if (l.blur > 0) t.blur(l.blur * st_.back().m.scale() / ps);
  if (l.goo > 0) {
    t.blur(l.goo * st_.back().m.scale() / ps);
    float k = std::max(4.f, l.goo * st_.back().m.scale() * .55f);  // threshold keeps the edge about one pixel wide
    parallelFor(t.dy1_ - t.dy0_, 32, [&](int a, int b) {
      for (int y = t.dy0_ + a; y < t.dy0_ + b; y++) for (int x = t.dx0_; x < t.dx1_; x++) {
        float* p = &t.px[(size_t(y) * pw + x) * 4];
        float A = p[3], n = clamp01((A - .5f) * k + .5f), s = A > 1e-4f ? n / A : 0;
        for (int c = 0; c < 4; c++) p[c] *= s;
      }
    });
  }
  save();
  if (l.mask) clip(*l.mask);
  composite(t, l.alpha * st_.back().alpha, l.blend);
  restore();
}
void Canvas::matte(const std::function<void(Canvas&)>& content, const std::function<void(Canvas&)>& mt, Matte mode) {
  Canvas a(w, h, ps), b(w, h, ps);
  a.options = b.options = options;
  a.st_.back().m = b.st_.back().m = st_.back().m;
  content(a);
  if (a.dx1_ <= a.dx0_) return;
  mt(b);
  bool luma_ = mode == Matte::Luma || mode == Matte::LumaInverted, inv = mode == Matte::AlphaInverted || mode == Matte::LumaInverted;
  parallelFor(a.dy1_ - a.dy0_, 32, [&](int s, int e) {
    for (int y = a.dy0_ + s; y < a.dy0_ + e; y++) for (int x = a.dx0_; x < a.dx1_; x++) {
      float *p = &a.px[(size_t(y) * pw + x) * 4], *q = &b.px[(size_t(y) * pw + x) * 4];
      float k = clamp01(luma_ ? luma({q[0], q[1], q[2]}) : q[3]);
      if (inv) k = 1 - k;
      for (int c = 0; c < 4; c++) p[c] *= k;
    }
  });
  composite(a, st_.back().alpha, st_.back().blend);
}
void Canvas::motionBlur(double t, const std::function<void(Canvas&, double)>& fn, int n, float shutter) {
  if (!options.motionBlur || n <= 1) { fn(*this, t); return; }
  double dt = shutter / options.fps;
  auto draw = [&](Canvas& f, int i) {
    f.options = options; f.options.motionBlur = false;
    State s;
    s.m = st_.back().m;
    f.st_.assign(1, s);
    fn(f, t - dt * (n - 1 - i) / n);
  };
  Canvas first(w, h, ps), last(w, h, ps);
  draw(first, 0);
  draw(last, n - 1);
  // Nothing moved while the shutter was open: the average of equal pictures is that picture.
  bool rest = first.dx0_ == last.dx0_ && first.dy0_ == last.dy0_ && first.dx1_ == last.dx1_ && first.dy1_ == last.dy1_;
  for (int y = last.dy0_; rest && y < last.dy1_; y++) {
    size_t o = (size_t(y) * pw + last.dx0_) * 4;
    rest = last.dx1_ <= last.dx0_ || std::memcmp(&first.px[o], &last.px[o], size_t(last.dx1_ - last.dx0_) * 16) == 0;
  }
  if (rest) { composite(last, st_.back().alpha, st_.back().blend); return; }
  Canvas sum(w, h, ps);
  const float k = 1.f / n;
  // Adds f and leaves it blank for the next moment, in one pass over its pixels.
  auto add = [&](Canvas& f) {
    if (f.dx1_ <= f.dx0_) return;
    sum.touch(f.dx0_, f.dy0_, f.dx1_, f.dy1_);
    parallelFor(f.dy1_ - f.dy0_, 64, [&](int a, int b) {
      for (int y = f.dy0_ + a; y < f.dy0_ + b; y++) {
        float* s = &f.px[(size_t(y) * pw + f.dx0_) * 4];
        float* d = &sum.px[(size_t(y) * pw + f.dx0_) * 4];
        for (int x = 0; x < (f.dx1_ - f.dx0_) * 4; x++) { d[x] += s[x] * k; s[x] = 0; }
      }
    });
    f.dx0_ = f.dy0_ = 1 << 30; f.dx1_ = f.dy1_ = 0;
  };
  add(first);
  for (int i = 1; i < n - 1; i++) { draw(first, i); add(first); }
  add(last);
  composite(sum, st_.back().alpha, st_.back().blend);
}
void Canvas::shade(Rect r, const std::function<vec4(vec2, vec2)>& fn) {
  Mask m;
  rasterize(Path::rect(r).flatten(st_.back().m), m);
  if (!m.w) return;
  mat3x2 inv = st_.back().m.inverse();
  blendMask(m, st_.back().alpha, st_.back().blend, [&](int x, int y) {
    vec2 p = inv * vec2(x + .5f, y + .5f);
    vec4 c = fn({(p.x - r.x) / r.w, (p.y - r.y) / r.h}, p);
    return vec4(c.x * c.w, c.y * c.w, c.z * c.w, c.w);
  });
}
void Canvas::vignette(float k, float size) {
  touch(0, 0, pw, ph);
  parallelFor(ph, 32, [&](int a, int b) {
    for (int y = a; y < b; y++) for (int x = 0; x < pw; x++) {
      float u = (x + .5f) / pw * 2 - 1, v = (y + .5f) / ph * 2 - 1, d = std::sqrt((u * u + v * v) * .5f), f = 1 - k * smoothstep(size * .45f, 1.15f, d);
      float* q = &px[(size_t(y) * pw + x) * 4];
      q[0] *= f; q[1] *= f; q[2] *= f;
    }
  });
}
void Canvas::grain(float k, uint32_t seed) {
  parallelFor(ph, 32, [&](int a, int b) {
    for (int y = a; y < b; y++) for (int x = 0; x < pw; x++) {
      uint32_t r = hash32(uint32_t(y * pw + x) ^ hash32(seed * 7919u + 13u));
      float n = ((r & 0xFFFF) + (r >> 16)) * (1.f / 65535.f) - 1;
      float* q = &px[(size_t(y) * pw + x) * 4];
      float l = (q[0] + q[1] + q[2]) * (1 / 3.f), g = n * k * (.35f + .65f * (1 - std::fabs(2 * clamp01(l) - 1))) * q[3];
      q[0] = std::max(0.f, q[0] + g); q[1] = std::max(0.f, q[1] + g); q[2] = std::max(0.f, q[2] + g);
    }
  });
}

// ---- text ---------------------------------------------------------------------------------
std::vector<Canvas::Line> Canvas::layout(const std::string& s, const TextStyle& st, int& words) const {
  std::vector<uint32_t> cps = decodeUtf8(s);
  std::vector<Line> out;
  words = 0;
  auto width = [&](const std::vector<uint32_t>& v, size_t a, size_t b) {
    float x = 0;
    for (size_t i = a; i < b; i++) x += st.font.advance(v[i], i + 1 < b ? v[i + 1] : 0) + (i + 1 < b ? st.tracking : 0);
    return x * st.size;
  };
  size_t i = 0;
  while (i <= cps.size()) {
    size_t e = i;
    while (e < cps.size() && cps[e] != '\n') e++;
    size_t a = i;
    do {  // one paragraph, possibly wrapped
      size_t b = e;
      if (st.maxWidth > 0 && width(cps, a, e) > st.maxWidth) {
        size_t fit = 0;
        for (size_t k = a; k <= e; k++)
          if (k == e || cps[k] == ' ') { if (width(cps, a, k) <= st.maxWidth || !fit) fit = k; else break; }
        b = fit ? fit : e;
      }
      Line l;
      l.cps.assign(cps.begin() + a, cps.begin() + b);
      while (!l.cps.empty() && l.cps.back() == ' ') l.cps.pop_back();
      l.firstWord = words;
      l.width = width(l.cps, 0, l.cps.size());
      bool in = false;
      for (auto c : l.cps) { if (c != ' ' && !in) words++; in = c != ' '; }
      out.push_back(l);
      a = b;
      while (a < e && cps[a] == ' ') a++;
    } while (a < e);
    i = e + 1;
  }
  return out;
}
TextBox Canvas::measure(const std::string& s, const TextStyle& st) const {
  int words;
  TextBox b;
  auto l = layout(s, st, words);
  for (auto& x : l) b.width = std::max(b.width, x.width);
  b.lines = int(l.size());
  b.height = ((b.lines - 1) * st.leading + st.font.capHeight()) * st.size;
  return b;
}
Path Canvas::textPath(const std::string& s, vec2 pos, const TextStyle& st) const {
  int words;
  Path all;
  float y = pos.y;
  for (auto& l : layout(s, st, words)) {
    float x = pos.x - (st.align == Align::Center ? l.width / 2 : st.align == Align::Right ? l.width : 0);
    for (size_t i = 0; i < l.cps.size(); i++) {
      all.add(st.font.glyph(l.cps[i]), {st.size, 0, 0, st.size, x, y});
      x += (st.font.advance(l.cps[i], i + 1 < l.cps.size() ? l.cps[i + 1] : 0) + st.tracking) * st.size;
    }
    y += st.leading * st.size;
  }
  return all;
}
TextBox Canvas::text(const std::string& s, vec2 pos, const TextStyle& st) {
  TextBox box = measure(s, st);
  if (!st.fx) { fill(textPath(s, pos, st), st.paint); return box; }
  int words, idx = 0, count = 0, ln = 0;
  auto lines = layout(s, st, words);
  for (auto& l : lines) for (auto c : l.cps) count += c != ' ';
  float y = pos.y;
  for (auto& l : lines) {
    float x = pos.x - (st.align == Align::Center ? l.width / 2 : st.align == Align::Right ? l.width : 0);
    int word = l.firstWord - 1;
    bool in = false;
    for (size_t i = 0; i < l.cps.size(); i++) {
      uint32_t c = l.cps[i];
      float adv = (st.font.advance(c, i + 1 < l.cps.size() ? l.cps[i + 1] : 0) + st.tracking) * st.size;
      if (c != ' ') {
        if (!in) word++;
        Glyph g;
        g.index = idx++; g.count = count; g.word = word; g.words = words; g.line = ln; g.cp = c; g.pos = {x, y}; g.width = adv; g.size = st.size;
        g.color = st.paint.color;
        st.fx(g);
        if (g.alpha > .002f && g.scale > .001f) {
          vec2 piv(adv / 2, -st.font.capHeight() * st.size / 2);
          float cs = std::cos(g.rotate) * g.scale, sn = std::sin(g.rotate) * g.scale;
          mat3x2 m = mat3x2{1, 0, 0, 1, x + g.dx + piv.x, y + g.dy + piv.y} * mat3x2{cs, sn, -sn, cs, 0, 0} * mat3x2{st.size, 0, 0, st.size, -piv.x, -piv.y};
          save();
          alpha(g.alpha);
          fill(st.font.glyph(c).transformed(m), g.recolor ? Paint(g.color) : st.paint);
          restore();
        }
      }
      in = c != ' ';
      x += adv;
    }
    y += st.leading * st.size;
    ln++;
  }
  return box;
}
void Canvas::textOnPath(const std::string& s, const Path& path, const TextStyle& st, float offset) {
  auto cps = decodeUtf8(s);
  float len = path.length(), total = 0;
  if (len <= 0) return;
  std::vector<float> adv;
  for (size_t i = 0; i < cps.size(); i++) { adv.push_back((st.font.advance(cps[i], i + 1 < cps.size() ? cps[i + 1] : 0) + st.tracking) * st.size); total += adv.back(); }
  float x = offset * len - (st.align == Align::Center ? total / 2 : st.align == Align::Right ? total : 0);
  for (size_t i = 0; i < cps.size(); i++) {
    float m = (x + adv[i] / 2) / len;
    x += adv[i];
    if (cps[i] == ' ' || m < 0 || m > 1) continue;
    vec2 tan(1, 0), p = path.pointAt(m, &tan);
    Glyph g;
    g.index = int(i); g.count = int(cps.size()); g.word = g.words = g.line = 0; g.cp = cps[i]; g.pos = p; g.width = adv[i]; g.size = st.size; g.color = st.paint.color;
    if (st.fx) st.fx(g);
    if (g.alpha <= .002f) continue;
    float a = std::atan2(tan.y, tan.x) + g.rotate;
    save();
    translate(p.x, p.y); rotate(a); translate(g.dx, g.dy); scale(g.scale); alpha(g.alpha);
    fill(st.font.glyph(cps[i]).transformed({st.size, 0, 0, st.size, -adv[i] / 2, 0}), g.recolor ? Paint(g.color) : st.paint);
    restore();
  }
}
TextBox Canvas::textCentered(const std::string& s, Rect r, TextStyle st) {
  st.align = Align::Center;
  TextBox b = measure(s, st);
  return text(s, {r.x + r.w / 2, r.y + r.h / 2 - b.height / 2 + st.font.capHeight() * st.size}, st);
}

namespace reveal {
GlyphFx rise(double t, double gap, double dur, float dist) {
  return [=](Glyph& g) { float p = stagger(t, g.index, gap, dur, ease::outQuint); g.alpha *= clamp01(p * 1.6f); g.dy += (1 - p) * dist * g.size; };
}
GlyphFx words(double t, double gap, double dur, float dist) {
  return [=](Glyph& g) { float p = stagger(t, g.word, gap, dur, ease::outQuint); g.alpha *= clamp01(p * 1.4f); g.dy += (1 - p) * dist * g.size; };
}
GlyphFx pop(double t, double gap) {
  return [=](Glyph& g) { double u = t - g.index * gap; g.scale *= spring(u, 14, .45f); g.alpha *= ramp(u, 0, .12, ease::linear); };
}
GlyphFx type(double t, double cps) {
  return [=](Glyph& g) { g.alpha *= t * cps > g.index ? 1.f : 0.f; };
}
GlyphFx scatter(double t, double gap, double dur, float dist) {
  return [=](Glyph& g) {
    float p = stagger(t, g.index, gap, dur, ease::outExpo), k = (1 - p) * dist * g.size;
    g.dx += (hash1(g.index * 3u) * 2 - 1) * k; g.dy += (hash1(g.index * 3u + 1) * 2 - 1) * k; g.rotate += (hash1(g.index * 3u + 2) * 2 - 1) * (1 - p) * 2; g.alpha *= clamp01(p * 1.5f);
  };
}
GlyphFx sink(double t, double gap, double dur, float dist) {
  return [=](Glyph& g) { float p = stagger(t, g.index, gap, dur, ease::inCubic); g.alpha *= 1 - p; g.dy += p * dist * g.size; };
}
}  // namespace reveal

// ---- images -------------------------------------------------------------------------------
struct Texture::Data {
  struct Level { int w, h; std::vector<uint8_t> p; };
  std::vector<Level> mip;
};
Texture Texture::fromPixels(int w, int h, const std::vector<uint8_t>& rgba) {
  Texture t;
  t.d = std::make_shared<Data>();
  Data::Level l{w, h, rgba};
  for (size_t i = 0; i < l.p.size(); i += 4) if (l.p[i + 3] != 255) for (int c = 0; c < 3; c++) l.p[i + c] = uint8_t((l.p[i + c] * l.p[i + 3] + 127) / 255);
  t.d->mip.push_back(std::move(l));
  while (t.d->mip.back().w > 1 || t.d->mip.back().h > 1) {
    const auto& a = t.d->mip.back();
    Data::Level b{std::max(1, a.w / 2), std::max(1, a.h / 2), {}};
    b.p.resize(size_t(b.w) * b.h * 4);
    for (int y = 0; y < b.h; y++) for (int x = 0; x < b.w; x++) for (int c = 0; c < 4; c++) {
      int x0 = std::min(x * 2, a.w - 1), x1 = std::min(x * 2 + 1, a.w - 1), y0 = std::min(y * 2, a.h - 1), y1 = std::min(y * 2 + 1, a.h - 1);
      auto A = [&](int X, int Y) { return int(a.p[(size_t(Y) * a.w + X) * 4 + c]); };
      b.p[(size_t(y) * b.w + x) * 4 + c] = uint8_t((A(x0, y0) + A(x1, y0) + A(x0, y1) + A(x1, y1) + 2) / 4);
    }
    t.d->mip.push_back(std::move(b));
  }
  return t;
}
Texture Texture::load(const std::string& path) {
  int w, h, n;
  uint8_t* p = stbi_load(path.c_str(), &w, &h, &n, 4);
  if (!p) throw std::runtime_error("cannot read image: " + path);
  std::vector<uint8_t> v(p, p + size_t(w) * h * 4);
  stbi_image_free(p);
  return fromPixels(w, h, v);
}
Texture Texture::draw(int w, int h, const std::function<void(Canvas&)>& fn) {
  Canvas c{float(w), float(h)};
  fn(c);
  return fromPixels(w, h, c.rgba8(true));
}
int Texture::width() const { return d ? d->mip[0].w : 0; }
int Texture::height() const { return d ? d->mip[0].h : 0; }
static vec4 bilinear(const Texture::Data::Level& l, float u, float v) {
  float x = u * l.w - .5f, y = v * l.h - .5f;
  int xi = int(std::floor(x)), yi = int(std::floor(y));
  float fx = x - xi, fy = y - yi;
  auto wrap = [](int a, int n) { a %= n; return a < 0 ? a + n : a; };
  int x0 = wrap(xi, l.w), x1 = wrap(xi + 1, l.w), y0 = wrap(yi, l.h), y1 = wrap(yi + 1, l.h);
  const uint8_t *a = &l.p[(size_t(y0) * l.w + x0) * 4], *b = &l.p[(size_t(y0) * l.w + x1) * 4], *c = &l.p[(size_t(y1) * l.w + x0) * 4], *e = &l.p[(size_t(y1) * l.w + x1) * 4];
  float o[4];
  for (int i = 0; i < 4; i++) o[i] = ((a[i] * (1 - fx) + b[i] * fx) * (1 - fy) + (c[i] * (1 - fx) + e[i] * fx) * fy) * (1 / 255.f);
  return {o[0], o[1], o[2], o[3]};
}
vec4 Texture::sample(float u, float v, float lod) const {
  if (!d) return {1, 1, 1, 1};
  lod = clamp(lod, 0, float(d->mip.size() - 1));
  int i = int(lod);
  float f = lod - i;
  vec4 a = bilinear(d->mip[i], u, v);
  return f < .02f || i + 1 >= int(d->mip.size()) ? a : a * (1 - f) + bilinear(d->mip[i + 1], u, v) * f;
}
void Canvas::image(const Texture& t, Rect r, Fit fit, float radius) {
  if (!t || r.w <= 0 || r.h <= 0 || st_.back().alpha <= 0) return;
  float tw = float(t.width()), th = float(t.height()), sx = r.w / tw, sy = r.h / th;
  if (fit == Fit::Cover) sx = sy = std::max(sx, sy);
  if (fit == Fit::Contain) { sx = sy = std::min(sx, sy); r = Rect::centered(r.x + r.w / 2, r.y + r.h / 2, tw * sx, th * sy); }
  Mask m;
  rasterize(Path::rect(r, radius).flatten(st_.back().m), m);
  if (!m.w) return;
  mat3x2 inv = st_.back().m.inverse();
  vec2 c = r.center();
  float lod = std::log2(std::max(1.f, inv.scale() / std::min(sx, sy)));
  float eu = .5f / tw, ev = .5f / th;
  blendMask(m, st_.back().alpha, st_.back().blend, [&](int x, int y) {
    vec2 p = inv * vec2(x + .5f, y + .5f) - c;
    return t.sample(clamp(p.x / (tw * sx) + .5f, eu, 1 - eu), clamp(p.y / (th * sy) + .5f, ev, 1 - ev), lod);
  });
}

// ---- 3D and output ------------------------------------------------------------------------
void Canvas::scene3d(double t, const std::function<void(World&, double)>& build) {
  if (st_.back().alpha <= 0) return;
  World now, before;
  now.time = t;
  build(now, t);
  bool blur = options.motionBlur && now.look.motionBlur > 0;
  double dt = options.shutter * now.look.motionBlur / options.fps;
  before.time = t - dt;
  if (blur) build(before, t - dt);
  Rect v = now.viewport.w > 0 ? now.viewport : bounds();
  int vx = int(std::lround(v.x * ps)), vy = int(std::lround(v.y * ps)), vw = int(std::lround(v.w * ps)), vh = int(std::lround(v.h * ps));
  if (vw <= 0 || vh <= 0) return;
  std::vector<float> img;
  renderWorld(now, blur ? &before : nullptr, vw, vh, options, img);
  Mask m;
  m.x0 = vx; m.y0 = vy; m.w = vw; m.h = vh;
  m.a.assign(size_t(vw) * vh, 1.f);
  blendMask(m, st_.back().alpha, st_.back().blend, [&](int x, int y) { const float* p = &img[(size_t(y - vy) * vw + x - vx) * 4]; return vec4(p[0], p[1], p[2], p[3]); });
}
std::vector<uint8_t> Canvas::rgba8(bool un) const {
  std::vector<uint8_t> o(px.size());
  parallelFor(ph, 64, [&](int a, int b) {
    for (size_t i = size_t(a) * pw * 4; i < size_t(b) * pw * 4; i += 4) {
      float k = un && px[i + 3] > 1e-5f ? 1 / std::min(1.f, px[i + 3]) : 1;
      for (int c = 0; c < 4; c++) o[i + c] = uint8_t(clamp01(c < 3 ? px[i + c] * k : px[i + c]) * 255 + .5f);
    }
  });
  return o;
}
bool Canvas::savePng(const std::string& path) const {
  auto p = rgba8(true);
  stbi_write_png_compression_level = 5;
  return stbi_write_png(path.c_str(), pw, ph, 4, p.data(), pw * 4) != 0;
}

}  // namespace kinora
