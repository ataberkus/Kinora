// Software renderer: multisampled visibility buffer -> deferred physically based shading -> post effects.
#include <algorithm>
#include <cstring>
#include <mutex>
#include "env.h"
#include "kinora/parallel.h"
#include "kinora/scene3d.h"

namespace kinora {
namespace {

constexpr float FAR_D = 1e9f;
const float SX[4] = {.375f, .875f, .125f, .625f}, SY[4] = {.125f, .375f, .625f, .875f};

struct CamBasis {
  vec3 pos, r, u, f;
  float k = 1, cx = 0, cy = 0, nearP = .05f;
  CamBasis() = default;
  CamBasis(const Camera& c, int W, int H) {
    pos = c.pos;
    f = normalize(c.target - c.pos);
    r = cross(f, c.up);
    if (dot(r, r) < 1e-8f) r = cross(f, vec3(0, 0, -1));
    r = normalize(r); u = cross(r, f);
    if (c.roll != 0) { float cs = std::cos(c.roll), sn = std::sin(c.roll); vec3 a = r * cs + u * sn; u = u * cs - r * sn; r = a; }
    k = std::min(W, H) * .5f / std::tan(rad(c.fov) * .5f);
    if (W >= H) k = H * .5f / std::tan(rad(c.fov) * .5f);
    cx = W * .5f; cy = H * .5f; nearP = c.nearPlane;
  }
  float depth(vec3 p) const { return dot(f, p - pos); }
  bool project(vec3 p, float& x, float& y, float& d) const {
    vec3 q = p - pos;
    d = dot(f, q);
    if (d < nearP) return false;
    float i = k / d;
    x = cx + dot(r, q) * i; y = cy - dot(u, q) * i;
    return true;
  }
  vec3 ray(float x, float y) const { return f + r * ((x - cx) / k) - u * ((y - cy) / k); }  // depth 1 along f
};

struct V { float x, y, iw; vec3 p, n; vec2 uv; float vx, vy; };
struct Tri { uint32_t a, b, c, inst; };

struct ShadowMap {
  int res = 0, light = 0;
  bool persp = false;
  vec3 o, r, u, f;     // origin and axes; f points away from the light
  float k = 1;         // texels per world unit (sun) or per unit tangent (spot)
  float extent = 1;
  std::vector<float> d;  // distance along f, FAR_D where empty
};

struct Buffers {
  std::vector<float> z[4], hdr, depth, vel, nrm, ao, tmp;
  std::vector<uint32_t> id[4];
  std::vector<std::vector<float>> shadow;
  std::vector<V> v;
  std::vector<Tri> op, tr;
};
Buffers g_buf[2];
std::mutex g_renderM;

struct Pyramid {  // rgba float mips of an image
  struct L { int w, h; std::vector<float> p; };
  std::vector<L> l;
  void build(const std::vector<float>& src, int w, int h, int levels) {
    l.clear();
    l.push_back({w, h, src});
    for (int i = 1; i < levels && (l.back().w > 2 && l.back().h > 2); i++) {
      const L& a = l.back();
      L b{std::max(1, a.w / 2), std::max(1, a.h / 2), {}};
      b.p.resize(size_t(b.w) * b.h * 4);
      parallelFor(b.h, 32, [&](int y0, int y1) {
        for (int y = y0; y < y1; y++) for (int x = 0; x < b.w; x++) {
          const float *p = &a.p[(size_t(y * 2) * a.w + x * 2) * 4], *q = p + size_t(std::min(1, a.h - 1 - y * 2)) * a.w * 4;
          int s = x * 2 + 1 < a.w ? 4 : 0;
          for (int c = 0; c < 4; c++) b.p[(size_t(y) * b.w + x) * 4 + c] = (p[c] + p[c + s] + q[c] + q[c + s]) * .25f;
        }
      });
      l.push_back(std::move(b));
    }
  }
  static vec4 bil(const L& a, float u, float v) {
    float x = clamp(u * a.w - .5f, 0, a.w - 1.001f), y = clamp(v * a.h - .5f, 0, a.h - 1.001f);
    int xi = int(x), yi = int(y), x1 = std::min(xi + 1, a.w - 1), y1 = std::min(yi + 1, a.h - 1);
    float fx = x - xi, fy = y - yi, o[4];
    const float *p = &a.p[(size_t(yi) * a.w + xi) * 4], *q = &a.p[(size_t(yi) * a.w + x1) * 4], *r = &a.p[(size_t(y1) * a.w + xi) * 4], *s = &a.p[(size_t(y1) * a.w + x1) * 4];
    for (int c = 0; c < 4; c++) o[c] = (p[c] * (1 - fx) + q[c] * fx) * (1 - fy) + (r[c] * (1 - fx) + s[c] * fx) * fy;
    return {o[0], o[1], o[2], o[3]};
  }
  vec4 at(float u, float v, float lod) const {
    lod = clamp(lod, 0, float(l.size() - 1));
    int i = int(lod);
    float f = lod - i;
    vec4 a = bil(l[i], u, v);
    return f < .01f || i + 1 >= int(l.size()) ? a : a * (1 - f) + bil(l[i + 1], u, v) * f;
  }
};

// Everything one view needs.
struct Ctx {
  const World* w = nullptr;
  const World* prev = nullptr;
  CamBasis cam, prevCam;
  int W = 0, H = 0, S = 4;
  bool mirror = false, fast = false;
  float planeY = 0;
  std::shared_ptr<const BakedEnv> env;
  const std::vector<ShadowMap>* sm = nullptr;
  const Pyramid *reflection = nullptr, *behind = nullptr;
  Buffers* b = nullptr;
  vec3 eye;
  float rotC = 1, rotS = 0;
  std::vector<mat4> inv;
  bool transparentBg = false;
  vec3 envDir(vec3 d) const { return {d.x * rotC - d.z * rotS, d.y, d.x * rotS + d.z * rotC}; }
};

mat4 inverseAffine(const mat4& a) {
  vec3 x(a.m[0], a.m[1], a.m[2]), y(a.m[4], a.m[5], a.m[6]), z(a.m[8], a.m[9], a.m[10]), t(a.m[12], a.m[13], a.m[14]);
  float d = dot(x, cross(y, z));
  float i = std::fabs(d) > 1e-20f ? 1 / d : 0;
  vec3 r0 = cross(y, z) * i, r1 = cross(z, x) * i, r2 = cross(x, y) * i;
  mat4 o;
  o.m[0] = r0.x; o.m[4] = r0.y; o.m[8] = r0.z; o.m[12] = -dot(r0, t);
  o.m[1] = r1.x; o.m[5] = r1.y; o.m[9] = r1.z; o.m[13] = -dot(r1, t);
  o.m[2] = r2.x; o.m[6] = r2.y; o.m[10] = r2.z; o.m[14] = -dot(r2, t);
  return o;
}

// ---- geometry -----------------------------------------------------------------------------
struct Chunk { std::vector<V> v; std::vector<Tri> op, tr; };

void project(const Ctx& c, V& v) {
  vec3 q = v.p;
  if (c.mirror) q.y = 2 * c.planeY - q.y;
  float d;
  if (!c.cam.project(q, v.x, v.y, d)) { v.iw = -1; return; }
  v.iw = 1 / d;
}

void processInstance(const Ctx& c, uint32_t i, Chunk& o) {
  const Instance& it = c.w->items[i];
  if (!it.visible || !it.mesh.d || it.mesh.d->idx.empty() || it.mat.opacity <= .002f) return;
  if (c.mirror && it.mat.mirror > 0) return;
  const MeshData& m = *it.mesh.d;
  vec3 bc = it.xf.point(m.center);
  float br = m.radius * it.xf.maxScale();
  if (c.mirror) { if (bc.y + br < c.planeY) return; bc.y = 2 * c.planeY - bc.y; }
  {
    vec3 q = bc - c.cam.pos;
    float d = dot(c.cam.f, q);
    if (d < c.cam.nearP - br) return;
    float hx = c.W * .5f, hy = c.H * .5f, k = c.cam.k;
    if (std::fabs(dot(c.cam.r, q)) * k > hx * d + br * std::sqrt(k * k + hx * hx)) return;
    if (std::fabs(dot(c.cam.u, q)) * k > hy * d + br * std::sqrt(k * k + hy * hy)) return;
  }
  const Instance* pi = nullptr;
  if (c.prev && c.prev->items.size() == c.w->items.size()) {
    pi = &c.prev->items[i];
    if (!pi->mesh.d || pi->mesh.d->pos.size() != m.pos.size()) pi = nullptr;
  }
  uint32_t base = uint32_t(o.v.size());
  size_t n = m.pos.size();
  o.v.resize(base + n);
  for (size_t j = 0; j < n; j++) {
    V& v = o.v[base + j];
    v.p = it.xf.point(m.pos[j]);
    v.n = normalize(it.xf.normal(m.nrm[j]));
    v.uv = m.uv[j];
    v.vx = v.vy = 0;
    project(c, v);
    if (c.prev && v.iw > 0) {
      float x, y, d;
      if (c.prevCam.project(pi ? pi->xf.point(pi->mesh.d->pos[j]) : v.p, x, y, d)) { v.vx = v.x - x; v.vy = v.y - y; }
    }
  }
  bool see = it.mat.opacity < .998f || it.mat.glass > 0;
  bool flip = (it.xf.det3() < 0) != c.mirror;
  std::vector<Tri>& out = see ? o.tr : o.op;
  auto emit = [&](uint32_t A, uint32_t B, uint32_t C) {
    const V &a = o.v[A], &b = o.v[B], &d = o.v[C];
    float ar = (b.x - a.x) * (d.y - a.y) - (b.y - a.y) * (d.x - a.x);
    if (flip) ar = -ar;
    if (ar == 0 || (ar > 0 && !it.mat.doubleSided)) return;
    if (std::max({a.x, b.x, d.x}) < 0 || std::min({a.x, b.x, d.x}) > c.W || std::max({a.y, b.y, d.y}) < 0 || std::min({a.y, b.y, d.y}) > c.H) return;
    out.push_back({A, B, C, i});
  };
  bool cut = c.mirror && it.xf.point(m.center).y - br < c.planeY;
  for (size_t t = 0; t + 2 < m.idx.size(); t += 3) {
    uint32_t q[3] = {base + m.idx[t], base + m.idx[t + 1], base + m.idx[t + 2]};
    int bad = 0;
    for (auto x : q) bad += o.v[x].iw <= 0 || (cut && o.v[x].p.y < c.planeY);
    if (bad == 0) { emit(q[0], q[1], q[2]); continue; }
    // Clip against the near plane, and against the mirror floor.
    std::vector<V> poly{o.v[q[0]], o.v[q[1]], o.v[q[2]]};
    for (int plane = 0; plane < (cut ? 2 : 1); plane++) {
      std::vector<V> r;
      auto dist = [&](const V& v) {
        if (plane) return v.p.y - c.planeY;
        vec3 p = v.p;
        if (c.mirror) p.y = 2 * c.planeY - p.y;
        return c.cam.depth(p) - c.cam.nearP * 1.01f;
      };
      for (size_t k = 0; k < poly.size(); k++) {
        const V &a = poly[k], &b = poly[(k + 1) % poly.size()];
        float da = dist(a), db = dist(b);
        if (da >= 0) r.push_back(a);
        if ((da >= 0) != (db >= 0)) {
          float s = da / (da - db);
          V v;
          v.p = mix(a.p, b.p, s); v.n = mix(a.n, b.n, s); v.uv = mix(a.uv, b.uv, s); v.vx = v.vy = 0;
          r.push_back(v);
        }
      }
      poly.swap(r);
      if (poly.size() < 3) break;
    }
    if (poly.size() < 3) continue;
    uint32_t b0 = uint32_t(o.v.size());
    bool ok = true;
    for (auto& v : poly) { project(c, v); ok = ok && v.iw > 0; o.v.push_back(v); }
    if (ok) for (uint32_t k = 2; k < poly.size(); k++) emit(b0, b0 + k - 1, b0 + k);
  }
}

void buildGeometry(Ctx& c) {
  Buffers& b = *c.b;
  int n = int(c.w->items.size());
  std::vector<int> cuts{0};
  size_t acc = 0;
  for (int i = 0; i < n; i++) {
    acc += c.w->items[i].mesh.d ? c.w->items[i].mesh.d->pos.size() : 0;
    if (acc > 20000 || i + 1 == n) { cuts.push_back(i + 1); acc = 0; }
  }
  std::vector<Chunk> ch(cuts.size() - 1);
  parallelFor(int(ch.size()), 1, [&](int s, int e) { for (int k = s; k < e; k++) for (int i = cuts[k]; i < cuts[k + 1]; i++) processInstance(c, uint32_t(i), ch[k]); });
  b.v.clear(); b.op.clear(); b.tr.clear();
  for (auto& k : ch) {
    uint32_t base = uint32_t(b.v.size());
    b.v.insert(b.v.end(), k.v.begin(), k.v.end());
    for (auto t : k.op) b.op.push_back({t.a + base, t.b + base, t.c + base, t.inst});
    for (auto t : k.tr) b.tr.push_back({t.a + base, t.b + base, t.c + base, t.inst});
  }
}

// ---- rasterisation ------------------------------------------------------------------------
// Walks the pixels of a triangle whose sample point (x + ox, y + oy) is inside. Shared edges are computed
// identically from both sides, so there are no cracks.
template <class F> inline void scan(float x0, float y0, float x1, float y1, float x2, float y2, float ox, float oy, int W, int ya, int yb, const F& span) {
  if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); }
  if (y1 > y2) { std::swap(x1, x2); std::swap(y1, y2); }
  if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); }
  int s = std::max(ya, int(std::ceil(std::max(y0 - oy, -1.f)))), e = std::min(yb, int(std::ceil(std::min(y2 - oy, 1e6f))));
  if (s >= e) return;
  float kl = (x2 - x0) / (y2 - y0), ka = y1 > y0 ? (x1 - x0) / (y1 - y0) : 0, kb = y2 > y1 ? (x2 - x1) / (y2 - y1) : 0;
  for (int y = s; y < e; y++) {
    float yy = y + oy, l = x0 + (yy - y0) * kl, r = yy < y1 ? x0 + (yy - y0) * ka : x1 + (yy - y1) * kb;
    if (l > r) std::swap(l, r);
    int a = int(std::ceil(clamp(l - ox, 0, float(W)))), b = int(std::ceil(clamp(r - ox, 0, float(W))));
    if (a < b) span(y, a, b);
  }
}
struct Plane { float o, gx, gy, lo, hi; };  // value(x, y) = o + gx*x + gy*y
inline Plane planeOf(float x0, float y0, float a, float x1, float y1, float b, float x2, float y2, float c) {
  float ar = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0), i = 1 / ar;
  float gx = ((b - a) * (y2 - y0) - (c - a) * (y1 - y0)) * i, gy = ((c - a) * (x1 - x0) - (b - a) * (x2 - x0)) * i;
  return {a - gx * x0 - gy * y0, gx, gy, std::min({a, b, c}), std::max({a, b, c})};
}
// Counting sort of triangles into horizontal bands.
template <class Y> void binBands(size_t n, int H, int bh, const Y& range, std::vector<uint32_t>& start, std::vector<uint32_t>& list) {
  int bands = (H + bh - 1) / bh;
  start.assign(bands + 2, 0);
  std::vector<std::pair<int, int>> r(n);
  for (size_t i = 0; i < n; i++) {
    float a, b;
    range(i, a, b);
    int s = std::max(0, int(std::max(a, 0.f)) / bh), e = std::min(bands - 1, int(clamp(b, 0, float(H))) / bh);
    r[i] = {s, e};
    for (int k = s; k <= e; k++) start[k + 2]++;
  }
  for (size_t k = 2; k < start.size(); k++) start[k] += start[k - 1];
  list.resize(start.back());
  for (size_t i = 0; i < n; i++) for (int k = r[i].first; k <= r[i].second; k++) list[start[k + 1]++] = uint32_t(i);
}

void rasterVisibility(Ctx& c) {
  Buffers& b = *c.b;
  const int W = c.W, H = c.H, bh = 16;
  size_t n = size_t(W) * H;
  for (int s = 0; s < c.S; s++) { if (b.z[s].size() < n) { b.z[s].resize(n); b.id[s].resize(n); } }
  std::vector<uint32_t> st, ls;
  binBands(b.op.size(), H, bh, [&](size_t i, float& lo, float& hi) { const Tri& t = b.op[i]; float p = b.v[t.a].y, q = b.v[t.b].y, r = b.v[t.c].y; lo = std::min({p, q, r}); hi = std::max({p, q, r}); }, st, ls);
  parallelFor((H + bh - 1) / bh, 1, [&](int ba, int be) {
    for (int k = ba; k < be; k++) {
      int y0 = k * bh, y1 = std::min(H, y0 + bh);
      for (int s = 0; s < c.S; s++) {
        std::memset(&b.z[s][size_t(y0) * W], 0, size_t(y1 - y0) * W * 4);
        std::memset(&b.id[s][size_t(y0) * W], 0, size_t(y1 - y0) * W * 4);
      }
      for (uint32_t li = st[k]; li < st[k + 1]; li++) {
        uint32_t ti = ls[li], id = ti + 1;
        const Tri& t = b.op[ti];
        const V &p = b.v[t.a], &q = b.v[t.b], &r = b.v[t.c];
        Plane pl = planeOf(p.x, p.y, p.iw, q.x, q.y, q.iw, r.x, r.y, r.iw);
        for (int s = 0; s < c.S; s++) {
          float ox = c.S == 1 ? .5f : SX[s], oy = c.S == 1 ? .5f : SY[s];
          float* Z = b.z[s].data();
          uint32_t* I = b.id[s].data();
          scan(p.x, p.y, q.x, q.y, r.x, r.y, ox, oy, W, y0, y1, [&](int y, int xa, int xb) {
            float base = pl.o + pl.gy * (y + oy) + pl.gx * ox, gx = pl.gx, lo = pl.lo, hi = pl.hi;
            float* __restrict zr = Z + size_t(y) * W;
            uint32_t* __restrict ir = I + size_t(y) * W;
            for (int x = xa; x < xb; x++) {
              float z = base + gx * x;
              z = z < lo ? lo : (z > hi ? hi : z);
              bool nearer = z > zr[x];
              zr[x] = nearer ? z : zr[x];
              ir[x] = nearer ? id : ir[x];
            }
          });
        }
      }
    }
  });
}

// ---- shadows ------------------------------------------------------------------------------
void buildShadows(const World& w, const CamBasis& cam, bool fast, std::vector<ShadowMap>& out) {
  auto casts = [](const Instance& i) { return i.visible && i.castShadow && i.mesh.d && !i.mesh.d->idx.empty() && i.mat.mirror <= 0 && i.mat.glass < .5f && i.mat.opacity > .4f; };
  for (size_t li = 0; li < w.lights.size() && out.size() < 4; li++) {
    const Light& L = w.lights[li];
    if (!L.shadow || L.kind == Light::Point || L.intensity <= 0) continue;
    ShadowMap m;
    m.light = int(li); m.res = fast ? 1024 : 2048; m.f = normalize(L.dir); m.persp = L.kind == Light::Spot;
    m.r = normalize(cross(std::fabs(m.f.y) < .95f ? vec3(0, 1, 0) : vec3(0, 0, 1), m.f)); m.u = cross(m.f, m.r);
    if (m.persp) { m.o = L.pos; m.k = m.res * .5f / std::tan(rad(std::min(80.f, L.angle + 2))); m.extent = 1; }
    else {
      vec3 a(1e30f), b(-1e30f);
      bool any = false;
      for (auto& i : w.items) if (casts(i)) {
        vec3 p = i.xf.point(i.mesh.d->center);
        float r = i.mesh.d->radius * i.xf.maxScale();
        if (cam.depth(p) < -8 * r - 20) continue;
        vec3 q(dot(m.r, p), dot(m.u, p), dot(m.f, p));
        a = vmin(a, q - vec3(r)); b = vmax(b, q + vec3(r)); any = true;
      }
      if (!any) continue;
      vec3 ctr = (a + b) * .5f;
      float ex = std::max(b.x - a.x, b.y - a.y) * .5f * 1.02f;
      if (L.range > 0 && ex > L.range) { ex = L.range; vec3 t = w.cam.target; ctr.x = dot(m.r, t); ctr.y = dot(m.u, t); }
      m.extent = std::max(ex, 1e-4f);
      m.o = m.r * ctr.x + m.u * ctr.y;
      m.k = m.res * .5f / m.extent;
    }
    const int R = m.res, bh = 32;
    struct T { float x[3], y[3], v[3]; };
    int n = int(w.items.size());
    std::vector<std::vector<T>> parts(n);
    parallelFor(n, 4, [&](int s, int e) {
      std::vector<vec3> q;
      for (int i = s; i < e; i++) {
        const Instance& it = w.items[i];
        if (!casts(it)) continue;
        const MeshData& md = *it.mesh.d;
        q.resize(md.pos.size());
        for (size_t j = 0; j < q.size(); j++) {
          vec3 p = it.xf.point(md.pos[j]) - m.o;
          float d = dot(m.f, p), kk = m.persp ? m.k / std::max(d, 1e-4f) : m.k;
          q[j] = {R * .5f + dot(m.r, p) * kk, R * .5f + dot(m.u, p) * kk, m.persp ? (d > .02f ? 1 / d : -1) : -d};
        }
        auto& o = parts[i];
        o.reserve(md.idx.size() / 3);
        for (size_t j = 0; j + 2 < md.idx.size(); j += 3) {
          vec3 a = q[md.idx[j]], b = q[md.idx[j + 1]], c = q[md.idx[j + 2]];
          if (m.persp && (a.z < 0 || b.z < 0 || c.z < 0)) continue;
          if (std::max({a.x, b.x, c.x}) < 0 || std::min({a.x, b.x, c.x}) > R || std::max({a.y, b.y, c.y}) < 0 || std::min({a.y, b.y, c.y}) > R) continue;
          if ((b.x - a.x) * (c.y - a.y) == (b.y - a.y) * (c.x - a.x)) continue;
          o.push_back({{a.x, b.x, c.x}, {a.y, b.y, c.y}, {a.z, b.z, c.z}});
        }
      }
    });
    std::vector<T> tri;
    for (auto& p : parts) tri.insert(tri.end(), p.begin(), p.end());
    std::vector<uint32_t> st, ls;
    binBands(tri.size(), R, bh, [&](size_t i, float& lo, float& hi) { auto& y = tri[i].y; lo = std::min({y[0], y[1], y[2]}); hi = std::max({y[0], y[1], y[2]}); }, st, ls);
    m.d.assign(size_t(R) * R, -FAR_D);
    parallelFor((R + bh - 1) / bh, 1, [&](int ba, int be) {
      for (int k = ba; k < be; k++) {
        int y0 = k * bh, y1 = std::min(R, y0 + bh);
        for (uint32_t li2 = st[k]; li2 < st[k + 1]; li2++) {
          const T& t = tri[ls[li2]];
          Plane p = planeOf(t.x[0], t.y[0], t.v[0], t.x[1], t.y[1], t.v[1], t.x[2], t.y[2], t.v[2]);
          scan(t.x[0], t.y[0], t.x[1], t.y[1], t.x[2], t.y[2], .5f, .5f, R, y0, y1, [&](int y, int xa, int xb) {
            float base = p.o + p.gy * (y + .5f) + p.gx * .5f;
            float* __restrict d = &m.d[size_t(y) * R];
            for (int x = xa; x < xb; x++) { float z = base + p.gx * x; z = z < p.lo ? p.lo : (z > p.hi ? p.hi : z); d[x] = z > d[x] ? z : d[x]; }
          });
        }
        float* d = &m.d[size_t(y0) * R];
        size_t cnt = size_t(y1 - y0) * R;
        if (m.persp) for (size_t i = 0; i < cnt; i++) d[i] = d[i] <= 0 ? FAR_D : 1 / d[i];
        else for (size_t i = 0; i < cnt; i++) d[i] = -d[i];
      }
    });
    out.push_back(std::move(m));
  }
}

// Percentage-closer soft shadows: contact stays sharp, the shadow softens with distance.
float shadowAt(const ShadowMap& m, const Light& L, vec3 p, vec3 n, float rot, int taps) {
  float nf = -dot(n, m.f);
  if (m.persp) { vec3 q = normalize(m.o - p); nf = dot(n, q); }
  if (nf <= 0) return 0;
  vec3 q = p - m.o;
  float d = dot(m.f, q), texel = m.persp ? std::max(d, .01f) / m.k : 1 / m.k;
  q += n * (texel * 1.5f);
  d = dot(m.f, q);
  if (m.persp && d <= .02f) return 1;
  float inv = m.persp ? 1 / d : 1, cx = dot(m.r, q) * inv, cy = dot(m.u, q) * inv;
  float x = m.res * .5f + cx * m.k, y = m.res * .5f + cy * m.k;
  if (x < 1 || y < 1 || x > m.res - 2 || y > m.res - 2) return 1;
  // Receiver depth at a tap follows the receiver's own plane: wide filters without acne.
  float nr = dot(n, m.r), nu = dot(n, m.u), nd = dot(n, m.f);
  float gx = clamp(-nr / std::min(nd, -.12f), -5, 5), gy = clamp(-nu / std::min(nd, -.12f), -5, 5), pn = dot(n, q);
  auto want = [&](float dx, float dy) {
    if (!m.persp) return d + (dx * gx + dy * gy) / m.k;
    float den = nd + nr * (cx + dx / m.k) + nu * (cy + dy / m.k);
    return std::fabs(den) > .05f * std::fabs(nd) + 1e-4f ? clamp(pn / den, d * .7f, d * 1.4f) : d;
  };
  float size = .045f * L.softness, bias = texel * .8f;
  float searchW = m.persp ? size * d * .5f : size * m.extent * .8f, sr = clamp(searchW / texel, 1.5f, 48);
  float bs = 0;
  int bc = 0, bt = std::max(6, taps / 2);
  float ca = std::cos(rot), sa = std::sin(rot);
  auto tap = [&](int i, int cnt, float rad_, float& dx, float& dy) {
    static const auto tab = [] { std::vector<vec2> t; for (int k = 0; k < 64; k++) t.push_back(polar(k * 2.399963f, 1)); return t; }();
    float r = std::sqrt((i + .5f) / cnt) * rad_;
    dx = (tab[i].x * ca - tab[i].y * sa) * r; dy = (tab[i].x * sa + tab[i].y * ca) * r;
  };
  auto look = [&](float dx, float dy) {
    int X = std::max(0, std::min(m.res - 1, int(x + dx))), Y = std::max(0, std::min(m.res - 1, int(y + dy)));
    return m.d[size_t(Y) * m.res + X];
  };
  for (int i = 0; i < bt; i++) { float dx, dy; tap(i, bt, sr, dx, dy); float s = look(dx, dy); if (s < want(dx, dy) - bias) { bs += s; bc++; } }
  if (!bc) return 1;
  float gap = std::max(0.f, d - bs / bc), pen = m.persp ? gap / std::max(bs / bc, .01f) * size * d * .5f : gap * size;
  float r = clamp(pen / texel, 1.3f, 48), lit = 0;
  for (int i = 0; i < taps; i++) { float dx, dy; tap(i, taps, r, dx, dy); lit += look(dx, dy) >= want(dx, dy) - bias; }
  return lit / taps;
}

// ---- shading ------------------------------------------------------------------------------
struct Frag { vec3 p, n; vec2 uv; float iw, vx, vy; };
inline void interp(const Buffers& b, const Tri& t, float x, float y, Frag& f) {
  const V &A = b.v[t.a], &B = b.v[t.b], &C = b.v[t.c];
  float i = 1 / ((B.x - A.x) * (C.y - A.y) - (B.y - A.y) * (C.x - A.x));
  float l1 = ((x - A.x) * (C.y - A.y) - (y - A.y) * (C.x - A.x)) * i, l2 = ((B.x - A.x) * (y - A.y) - (B.y - A.y) * (x - A.x)) * i;
  l1 = clamp01(l1); l2 = clamp(l2, 0, 1 - l1);
  float l0 = 1 - l1 - l2;
  f.vx = A.vx * l0 + B.vx * l1 + C.vx * l2; f.vy = A.vy * l0 + B.vy * l1 + C.vy * l2;
  l0 *= A.iw; l1 *= B.iw; l2 *= C.iw;
  f.iw = l0 + l1 + l2;
  float w = 1 / f.iw;
  l0 *= w; l1 *= w; l2 *= w;
  f.p = A.p * l0 + B.p * l1 + C.p * l2; f.n = A.n * l0 + B.n * l1 + C.n * l2; f.uv = A.uv * l0 + B.uv * l1 + C.uv * l2;
}
inline float pow5(float x) { float y = x * x; return y * y * x; }

vec3 background(const Ctx& c, const std::vector<vec3>& lut, float x, float y) {
  if (c.w->showEnv) {
    vec3 d = normalize(c.cam.ray(x, y));
    if (c.mirror) d.y = -d.y;
    return c.env->specular(c.envDir(d), 0) * c.w->env.intensity;
  }
  const Paint& p = c.w->background;
  if (lut.empty()) return p.color.linear();
  vec2 q(x / c.W, y / c.H);
  float t;
  if (p.kind == Paint::Linear) { vec2 d = p.p1 - p.p0; t = dot(q - p.p0, d) / std::max(1e-9f, dot(d, d)); }
  else { vec2 d = q - p.p0; d.x *= float(c.W) / c.H; t = length(d) / std::max(1e-6f, p.radius); if (p.kind == Paint::Conic) t = fract((std::atan2(d.y, d.x) - p.angle) / TAU); }
  t = clamp01(t) * (lut.size() - 1);
  size_t i = std::min(size_t(t), lut.size() - 2);
  return mix(lut[i], lut[i + 1], t - i);
}

vec3 shade(const Ctx& c, const Tri& t, const Frag& f, float x, float y, float& alpha, vec3 bg) {
  const Instance& it = c.w->items[t.inst];
  const Material& m = it.mat;
  Surface s;
  s.world = f.p; s.uv = f.uv; s.t = c.w->time;
  s.view = normalize(c.eye - f.p);
  s.normal = normalize(f.n);
  if (m.doubleSided) {
    const V &A = c.b->v[t.a], &B = c.b->v[t.b], &C = c.b->v[t.c];
    vec3 g = cross(B.p - A.p, C.p - A.p);
    if (it.xf.det3() < 0) g = -g;
    if (dot(g, s.view) < 0) s.normal = -s.normal;
  }
  s.color = m.color.linear(); s.emissive = m.emissive.linear() * m.glow;
  s.metallic = m.metallic; s.roughness = m.roughness; s.alpha = m.opacity;
  if (m.map) {
    Frag dx, dy;
    interp(*c.b, t, x + 1, y, dx); interp(*c.b, t, x, y + 1, dy);
    vec2 sz(m.map.width() * m.mapScale.x, m.map.height() * m.mapScale.y), a = (dx.uv - f.uv) * sz, b = (dy.uv - f.uv) * sz;
    float lod = .5f * std::log2(std::max(1e-8f, std::max(dot(a, a), dot(b, b)))) - .4f;
    vec4 q = m.map.sample(f.uv.x * m.mapScale.x, f.uv.y * m.mapScale.y, std::max(0.f, lod));
    vec3 k = q.w > 1e-4f ? Color(q.x / q.w, q.y / q.w, q.z / q.w).linear() : vec3();
    if (m.mapEmissive) s.emissive *= k; else s.color *= k;
    s.alpha *= q.w;
  }
  if (m.shader) { s.local = c.inv[t.inst].point(f.p); m.shader(s); s.normal = normalize(s.normal); }
  alpha = clamp01(s.alpha);
  float dist = 1 / f.iw;
  vec3 out;
  if (m.unlit) out = s.color + s.emissive;
  else {
    vec3 N = s.normal, Vv = s.view;
    float nv = dot(N, Vv);
    if (nv < .02f) { N = normalize(N + Vv * (.02f - nv)); nv = .02f; }
    float rough = clamp(s.roughness, .02f, 1), a = std::max(rough * rough, .002f), a2 = a * a;
    vec3 f0 = mix(vec3(.04f * m.specular), s.color, s.metallic), diff = s.color * (1 - s.metallic);
    int px = std::min(c.W - 1, int(x)), py = std::min(c.H - 1, int(y));
    float ao = 1;
    if (!c.b->ao.empty() && !c.mirror) ao = c.b->ao[size_t(py) * c.W + px];
    float ei = c.w->env.intensity;
    vec3 R = reflect(-Vv, N);
    float r0 = 1 - rough, r1 = .0425f - .0275f * rough, r2 = 1.04f - .572f * rough, r3 = .022f * rough - .04f;
    float a4 = std::min(r0 * r0, std::exp2(-9.28f * nv)) * r0 + r1, A = -1.04f * a4 + r2, B = 1.04f * a4 + r3;
    float sao = mix(1.f, ao, .75f);
    vec3 irr = c.env->irradiance(c.envDir(N)) * ei;
    out = irr * diff * ao;
    out += c.env->specular(c.envDir(R), rough) * (f0 * A + vec3(B * mix(m.specular, 1.f, s.metallic))) * (ei * sao);
    if (m.sheen > 0) out += (irr * (diff + vec3(.04f))) * (m.sheen * 2 * std::pow(1 - nv, 3.f));
    float cc = 0;
    vec3 coat;
    if (m.clearcoat > 0) { cc = m.clearcoat * (.04f + .96f * pow5(1 - nv)); coat = c.env->specular(c.envDir(R), .03f) * (cc * ei * sao); }
    for (size_t li = 0; li < c.w->lights.size(); li++) {
      const Light& l = c.w->lights[li];
      vec3 Ld;
      float att = l.intensity;
      if (l.kind == Light::Sun) Ld = -l.dir;
      else {
        vec3 d = l.pos - f.p;
        float d2 = std::max(dot(d, d), 1e-4f), dl = std::sqrt(d2);
        Ld = d / dl;
        att /= d2;
        if (l.range > 0) { float w = clamp01(1 - d2 * d2 / (l.range * l.range * l.range * l.range)); att *= w * w; }
        if (l.kind == Light::Spot) att *= smoothstep(std::cos(rad(l.angle)), std::cos(rad(l.angle * (1 - clamp(l.blend, .01f, 1)))), -dot(Ld, l.dir));
      }
      float nl = dot(N, Ld);
      if (nl <= 0 || att <= 1e-5f) continue;
      if (l.shadow && it.receiveShadow) for (size_t k = 0; k < c.sm->size(); k++) if ((*c.sm)[k].light == int(li)) {
        if (!c.mirror && k < c.b->shadow.size() && m.glass <= 0) att *= c.b->shadow[k][size_t(py) * c.W + px];
        else att *= shadowAt((*c.sm)[k], l, f.p, s.normal, hash1(px, py) * TAU, 8);
      }
      if (att <= 1e-5f) continue;
      vec3 Hh = normalize(Ld + Vv), E = l.color.linear() * (att * nl);
      float nh = clamp01(dot(N, Hh)), vh = clamp01(dot(Vv, Hh)), dd = nh * nh * (a2 - 1) + 1, D = a2 / (PI * dd * dd);
      float k = a * .5f, G = .25f / ((nl * (1 - k) + k) * (nv * (1 - k) + k)), F5 = pow5(1 - vh);
      vec3 F = f0 * (1 - F5) + vec3(F5);
      vec3 sp = F * std::min(D * G, 60.f);
      out += (diff * ((1 - F5) / PI) + sp) * E;
      if (m.clearcoat > 0) { float c2 = .0025f * .0025f * 4, q = nh * nh * (c2 - 1) + 1; coat += E * (m.clearcoat * (.04f + .96f * F5) * std::min(c2 / (PI * q * q) * .25f, 40.f)); }
    }
    out = out * (1 - cc) + coat;
    if (m.mirror > 0 && c.reflection) {
      float k = clamp01(m.mirror * mix(.45f, 1.f, std::pow(1 - nv, 2.5f)));
      vec4 r = c.reflection->at(x / c.W, y / c.H, 0);
      out = out * (1 - k * r.w) + r.xyz() * (mix(vec3(1), s.color, .35f * (1 - s.metallic) + .65f * s.metallic) * k);
    }
    if (m.glass > 0 && c.behind) {
      vec3 nvw(dot(N, c.cam.r), dot(N, c.cam.u), 0);
      float str = .09f * std::min(c.W, c.H) * (1 - .6f * nv), rx = x - nvw.x * str, ry = y + nvw.y * str;
      vec4 q = c.behind->at(clamp01(rx / c.W), clamp01(ry / c.H), rough * 7);
      float F = .04f + .96f * pow5(1 - nv);
      vec3 tint = mix(vec3(1), s.color, clamp01(.55f + .45f * (1 - nv)));
      vec3 g = q.xyz() * tint * (1 - F) + c.env->specular(c.envDir(R), rough) * (F * ei) + coat;
      vec3 hi;
      for (auto& l : c.w->lights) {  // light glints
        vec3 d = l.kind == Light::Sun ? -l.dir : normalize(l.pos - f.p), Hh = normalize(d + Vv);
        float nh = clamp01(dot(N, Hh)), dd = nh * nh * (a2 - 1) + 1;
        float at = l.kind == Light::Sun ? l.intensity : l.intensity / std::max(.01f, dot(l.pos - f.p, l.pos - f.p));
        hi += l.color.linear() * (at * std::min(a2 / (PI * dd * dd) * .05f, 20.f) * clamp01(dot(N, d)));
      }
      out = mix(out, g + hi, m.glass);
    }
    out += s.emissive;
  }
  if (c.w->fogDensity > 0) {
    float k = 1 - std::exp(-std::max(0.f, dist - c.w->fogStart) * c.w->fogDensity);
    out = mix(out, c.w->fog.a > 0 ? c.w->fog.linear() : bg, k);
  }
  return out;
}

const int ORDER[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};

// 4x4 depth-aware box: exactly cancels the 4x4 rotation pattern of the soft shadow and AO taps.
void denoise(std::vector<float>& img, std::vector<float>& tmp, const std::vector<float>& depth, const std::vector<float>& nrm, int W, int H) {
  tmp.resize(img.size());
  parallelFor(H, 16, [&](int a, int b) {
    for (int y = a; y < b; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      float d = depth[i];
      if (d >= FAR_D) { tmp[i] = 1; continue; }
      float s = 0, w = 0, lim = d * .015f + 1e-4f;
      for (int j = -2; j < 2; j++) { int yy = y + j; if (yy < 0 || yy >= H) continue;
        for (int k = -2; k < 2; k++) { int xx = x + k; if (xx < 0 || xx >= W) continue;
          size_t q = size_t(yy) * W + xx;
          if (std::fabs(depth[q] - d) > lim * (1 + std::abs(j) + std::abs(k))) continue;
          if (nrm[q * 3] * nrm[i * 3] + nrm[q * 3 + 1] * nrm[i * 3 + 1] + nrm[q * 3 + 2] * nrm[i * 3 + 2] < .8f) continue;
          s += img[q]; w++; } }
      tmp[i] = w > 0 ? s / w : img[i];
    }
  });
  img.swap(tmp);
}

void gbuffer(Ctx& c, bool wantVel) {
  Buffers& b = *c.b;
  const int W = c.W, H = c.H;
  size_t n = size_t(W) * H;
  b.depth.resize(n); b.nrm.resize(n * 3);
  if (wantVel) b.vel.resize(n * 2); else b.vel.clear();
  parallelFor(H, 16, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      uint32_t id = 0;
      float best = 0;
      for (int s = 0; s < c.S; s++) if (b.id[s][i] && b.z[s][i] > best) { best = b.z[s][i]; id = b.id[s][i]; }
      if (!id) {
        b.depth[i] = FAR_D; b.nrm[i * 3] = b.nrm[i * 3 + 1] = b.nrm[i * 3 + 2] = 0;
        if (wantVel) {
          float vx = 0, vy = 0;
          if (c.w->showEnv) { float px, py, d; if (c.prevCam.project(c.prevCam.pos + c.cam.ray(x + .5f, y + .5f) * 1000, px, py, d)) { vx = x + .5f - px; vy = y + .5f - py; } }
          b.vel[i * 2] = vx; b.vel[i * 2 + 1] = vy;
        }
        continue;
      }
      Frag f;
      interp(b, b.op[id - 1], x + .5f, y + .5f, f);
      vec3 nn = normalize(f.n);
      b.depth[i] = 1 / f.iw; b.nrm[i * 3] = nn.x; b.nrm[i * 3 + 1] = nn.y; b.nrm[i * 3 + 2] = nn.z;
      if (wantVel) { b.vel[i * 2] = f.vx; b.vel[i * 2 + 1] = f.vy; }
    }
  });
}

void screenMasks(Ctx& c) {
  Buffers& b = *c.b;
  const int W = c.W, H = c.H;
  size_t n = size_t(W) * H;
  const World& w = *c.w;
  auto pos = [&](int x, int y, float d) { return c.cam.pos + c.cam.ray(x + .5f, y + .5f) * d; };
  b.shadow.resize(c.sm->size());
  for (size_t k = 0; k < c.sm->size(); k++) {
    const ShadowMap& m = (*c.sm)[k];
    const Light& L = w.lights[m.light];
    auto& o = b.shadow[k];
    o.resize(n);
    int taps = c.fast ? 8 : 12;
    parallelFor(H, 8, [&](int a, int e) {
      for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
        size_t i = size_t(y) * W + x;
        float d = b.depth[i];
        o[i] = d >= FAR_D ? 1 : shadowAt(m, L, pos(x, y, d), {b.nrm[i * 3], b.nrm[i * 3 + 1], b.nrm[i * 3 + 2]}, ORDER[(y & 3) * 4 + (x & 3)] * (TAU / 16), taps);
      }
    });
    denoise(o, b.tmp, b.depth, b.nrm, W, H);
  }
  if (w.look.occlusion <= 0) { b.ao.clear(); return; }
  // Half resolution, then brought up with depth-aware weights.
  const int hw = (W + 1) / 2, hh = (H + 1) / 2;
  std::vector<float> hd(size_t(hw) * hh), hn(size_t(hw) * hh * 3), ha(size_t(hw) * hh);
  parallelFor(hh, 32, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < hw; x++) {
      size_t i = size_t(std::min(H - 1, y * 2)) * W + std::min(W - 1, x * 2), o = size_t(y) * hw + x;
      hd[o] = b.depth[i];
      for (int q = 0; q < 3; q++) hn[o * 3 + q] = b.nrm[i * 3 + q];
    }
  });
  const float R = w.look.occlusionRadius, maxPx = std::min(W, H) * .06f, k2 = c.cam.k * .5f;
  const int T = c.fast ? 6 : 9;
  auto hpos = [&](int x, int y, float d) { return c.cam.pos + c.cam.ray(x * 2 + .5f, y * 2 + .5f) * d; };
  parallelFor(hh, 8, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < hw; x++) {
      size_t i = size_t(y) * hw + x;
      float d = hd[i];
      if (d >= FAR_D) { ha[i] = 1; continue; }
      vec3 P = hpos(x, y, d), N(hn[i * 3], hn[i * 3 + 1], hn[i * 3 + 2]);
      float rp = std::min(R * k2 / d, maxPx), sum = 0, r = rp * d / k2;
      if (rp < 1) { ha[i] = 1; continue; }
      int pat = ORDER[(y & 3) * 4 + (x & 3)];
      for (int s = 0; s < T; s++) {
        float q = (s + (pat + .5f) / 16) / T, an = (s * 2.399963f) + pat * (TAU / 16);
        int sx = x + int(std::lround(std::cos(an) * q * rp)), sy = y + int(std::lround(std::sin(an) * q * rp));
        if (sx < 0 || sy < 0 || sx >= hw || sy >= hh) continue;
        float sd = hd[size_t(sy) * hw + sx];
        if (sd >= FAR_D) continue;
        vec3 v = hpos(sx, sy, sd) - P;
        float vv = dot(v, v), vn = dot(v, N) - .004f * d;
        if (vn > 0 && vv < r * r) sum += vn / std::sqrt(vv + 1e-6f) * (1 - vv / (r * r));
      }
      ha[i] = std::max(0.f, 1 - w.look.occlusion * 1.7f * sum / T);
    }
  });
  denoise(ha, b.tmp, hd, hn, hw, hh);
  b.ao.resize(n);
  parallelFor(H, 16, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      float d = b.depth[i];
      if (d >= FAR_D) { b.ao[i] = 1; continue; }
      int x0 = x / 2, y0 = y / 2, x1 = std::min(hw - 1, x0 + (x & 1)), y1 = std::min(hh - 1, y0 + (y & 1));
      float s = 0, ws = 1e-6f;
      for (size_t q : {size_t(y0) * hw + x0, size_t(y0) * hw + x1, size_t(y1) * hw + x0, size_t(y1) * hw + x1}) {
        float wt = 1 / (.002f + std::fabs(hd[q] - d) / d);
        s += ha[q] * wt; ws += wt;
      }
      b.ao[i] = s / ws;
    }
  });
}

void shadeAll(Ctx& c) {
  Buffers& b = *c.b;
  const int W = c.W, H = c.H;
  b.hdr.resize(size_t(W) * H * 4);
  std::vector<vec3> lut;
  const Paint& bgp = c.w->background;
  if (bgp.kind != Paint::Solid && !bgp.stops.empty()) {
    for (int i = 0; i <= 256; i++) {
      float t = i / 256.f;
      size_t j = 0;
      while (j + 1 < bgp.stops.size() && bgp.stops[j + 1].t < t) j++;
      const Stop &p = bgp.stops[j], &q = bgp.stops[std::min(j + 1, bgp.stops.size() - 1)];
      lut.push_back(mix(p.c, q.c, q.t > p.t ? (t - p.t) / (q.t - p.t) : 1.f).linear());
    }
  }
  // The background is given as it should look on screen, so undo exposure and most of the tone curve's darkening.
  float bgGain = 1 / std::max(1e-3f, c.w->look.exposure), bgA = c.transparentBg ? 0.f : 1.f;
  auto bgAt = [&](float x, float y) { vec3 v = background(c, lut, x, y); return c.w->showEnv ? v : v * bgGain; };
  parallelFor(H, 8, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      float* o = &b.hdr[i * 4];
      uint32_t ids[4];
      bool same = true, any = false;
      for (int s = 0; s < c.S; s++) { ids[s] = b.id[s][i]; same = same && ids[s] == ids[0]; any = any || ids[s]; }
      bool needBg = !same || !any || (c.w->fogDensity > 0 && c.w->fog.a <= 0);
      vec3 bg = needBg ? bgAt(x + .5f, y + .5f) : vec3();
      if (!any) { o[0] = bg.x * bgA; o[1] = bg.y * bgA; o[2] = bg.z * bgA; o[3] = bgA; continue; }
      float al;
      Frag f;
      if (same) {
        interp(b, b.op[ids[0] - 1], x + .5f, y + .5f, f);
        vec3 col = shade(c, b.op[ids[0] - 1], f, x + .5f, y + .5f, al, bg);
        o[0] = col.x; o[1] = col.y; o[2] = col.z; o[3] = 1;
        continue;
      }
      vec3 sum;
      float ws = 0, cov = 0;
      unsigned done = 0;
      vec3 lastC;
      uint32_t lastInst = ~0u;
      vec3 lastN;
      for (int s = 0; s < c.S; s++) {
        if (done >> s & 1) continue;
        float cx = 0, cy = 0;
        int cnt = 0;
        for (int q = s; q < c.S; q++) if (ids[q] == ids[s]) { done |= 1u << q; cx += SX[q]; cy += SY[q]; cnt++; }
        vec3 col = bg;
        float k = float(cnt) / c.S;
        if (ids[s]) {
          const Tri& t = b.op[ids[s] - 1];
          interp(b, t, x + cx / cnt, y + cy / cnt, f);
          // Neighbouring triangles of one smooth surface share a colour: skip the repeat work.
          if (t.inst == lastInst && dot(f.n, lastN) > .995f) col = lastC;
          else { col = shade(c, t, f, x + .5f, y + .5f, al, bg); lastC = col; lastInst = t.inst; lastN = f.n; }
          cov += k;
        } else if (c.transparentBg) continue;
        float w = k / (1 + luma(col) * c.w->look.exposure);
        sum += col * w; ws += w;
      }
      if (c.transparentBg) { sum = sum * (cov / std::max(ws, 1e-6f)); o[3] = cov; } else { sum = sum / std::max(ws, 1e-6f); o[3] = 1; }
      o[0] = sum.x; o[1] = sum.y; o[2] = sum.z;
    }
  });
}

void shadeTransparent(Ctx& c) {
  Buffers& b = *c.b;
  if (b.tr.empty()) return;
  const int W = c.W, H = c.H, bh = 16;
  std::vector<float> key(b.tr.size());
  std::vector<uint32_t> ord(b.tr.size());
  std::vector<float> instKey(c.w->items.size(), -1);
  for (size_t i = 0; i < b.tr.size(); i++) {
    const Tri& t = b.tr[i];
    ord[i] = uint32_t(i);
    key[i] = b.v[t.a].iw + b.v[t.b].iw + b.v[t.c].iw;
    if (instKey[t.inst] < 0) { const Instance& it = c.w->items[t.inst]; vec3 p = it.xf.point(it.mesh.d->center); if (c.mirror) p.y = 2 * c.planeY - p.y; instKey[t.inst] = 1 / std::max(1e-3f, c.cam.depth(p)); }
  }
  std::stable_sort(ord.begin(), ord.end(), [&](uint32_t x, uint32_t y) {
    uint32_t a = b.tr[x].inst, e = b.tr[y].inst;
    if (a != e) return instKey[a] != instKey[e] ? instKey[a] < instKey[e] : a < e;
    return key[x] < key[y];
  });
  std::vector<uint32_t> st, ls;
  binBands(ord.size(), H, bh, [&](size_t i, float& lo, float& hi) { const Tri& t = b.tr[ord[i]]; float p = b.v[t.a].y, q = b.v[t.b].y, r = b.v[t.c].y; lo = std::min({p, q, r}); hi = std::max({p, q, r}); }, st, ls);
  parallelFor((H + bh - 1) / bh, 1, [&](int ba, int be) {
    std::vector<uint8_t> cov(size_t(W) * bh, 0);
    // Triangles of one surface share edge pixels: blend each against what was there before the surface began.
    std::vector<vec4> under(size_t(W) * bh);
    std::vector<float> filled(size_t(W) * bh, 0.f);
    std::vector<uint32_t> owner(size_t(W) * bh, 0);
    for (int k = ba; k < be; k++) {
      int y0 = k * bh, y1 = std::min(H, y0 + bh);
      std::fill(owner.begin(), owner.end(), 0u);
      for (uint32_t li = st[k]; li < st[k + 1]; li++) {
        const Tri& t = b.tr[ord[ls[li]]];
        const V &p = b.v[t.a], &q = b.v[t.b], &r = b.v[t.c];
        Plane pl = planeOf(p.x, p.y, p.iw, q.x, q.y, q.iw, r.x, r.y, r.iw);
        int mx0 = W, mx1 = 0, my0 = y1, my1 = y0;
        for (int s = 0; s < c.S; s++) {
          float ox = c.S == 1 ? .5f : SX[s], oy = c.S == 1 ? .5f : SY[s];
          scan(p.x, p.y, q.x, q.y, r.x, r.y, ox, oy, W, y0, y1, [&](int y, int xa, int xb) {
            const float* zr = &b.z[s][size_t(y) * W];
            uint8_t* cv = &cov[size_t(y - y0) * W];
            for (int x = xa; x < xb; x++) cv[x] += clamp(pl.o + pl.gx * (x + ox) + pl.gy * (y + oy), pl.lo, pl.hi) >= zr[x];
            mx0 = std::min(mx0, xa); mx1 = std::max(mx1, xb); my0 = std::min(my0, y); my1 = std::max(my1, y + 1);
          });
        }
        for (int y = my0; y < my1; y++) for (int x = mx0; x < mx1; x++) {
          uint8_t& cv = cov[size_t(y - y0) * W + x];
          if (!cv) continue;
          float k2 = float(cv) / c.S, al;
          cv = 0;
          Frag f;
          interp(b, t, x + .5f, y + .5f, f);
          float* o = &b.hdr[(size_t(y) * W + x) * 4];
          size_t bi = size_t(y - y0) * W + x;
          if (owner[bi] != t.inst + 1 || filled[bi] + k2 > 1.001f) { owner[bi] = t.inst + 1; filled[bi] = 0; under[bi] = {o[0], o[1], o[2], o[3]}; }
          filled[bi] += k2;
          vec4 u = under[bi];
          vec3 col = shade(c, t, f, x + .5f, y + .5f, al, u.xyz());
          float A = al * k2;
          o[0] += (col.x - u.x) * A; o[1] += (col.y - u.y) * A; o[2] += (col.z - u.z) * A; o[3] += (1 - u.w) * A;
        }
      }
    }
  });
}

// ---- lens ---------------------------------------------------------------------------------
float cocPx(const Camera& cam, const CamBasis& cb, float d, int H) {
  float foc = cam.focus > 0 ? cam.focus : std::max(.01f, cb.depth(cam.target));
  if (d >= FAR_D) d = 1e6f;
  return clamp(cam.aperture * .008f * H * (1 - foc / d), -.04f * H, .04f * H);
}
void depthOfField(Ctx& c) {
  Buffers& b = *c.b;
  const int W = c.W, H = c.H, w = (W + 1) / 2, h = (H + 1) / 2, TS = 16, tw = (w + TS - 1) / TS, th = (h + TS - 1) / TS;
  std::vector<float> half(size_t(w) * h * 4), coc(size_t(w) * h), out(size_t(w) * h * 6), tile(size_t(tw) * th, 0.f), til2;
  parallelFor(h, 16, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < w; x++) {
      float s[4] = {}, k = 0, best = 1e9f;
      for (int j = 0; j < 4; j++) {
        size_t i = size_t(std::min(H - 1, y * 2 + (j >> 1))) * W + std::min(W - 1, x * 2 + (j & 1));
        const float* p = &b.hdr[i * 4];
        float wt = 1 / (1 + luma({p[0], p[1], p[2]}));
        for (int q = 0; q < 4; q++) s[q] += p[q] * wt;
        k += wt;
        best = std::min(best, cocPx(c.w->cam, c.cam, b.depth[i], H));
      }
      size_t o = size_t(y) * w + x;
      for (int q = 0; q < 4; q++) half[o * 4 + q] = s[q] / k;
      coc[o] = best * .5f;
    }
  });
  for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) { float& t = tile[size_t(y / TS) * tw + x / TS]; t = std::max(t, std::fabs(coc[size_t(y) * w + x])); }
  for (int pass = 0; pass < 2; pass++) {
    til2 = tile;
    for (int y = 0; y < th; y++) for (int x = 0; x < tw; x++) for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++) if (y + j >= 0 && y + j < th && x + i >= 0 && x + i < tw) tile[size_t(y) * tw + x] = std::max(tile[size_t(y) * tw + x], til2[size_t(y + j) * tw + x + i]);
  }
  static const auto dir = [] { std::vector<vec2> t; for (int k = 0; k < 96; k++) t.push_back(polar(k * 2.399963f, 1)); return t; }();
  parallelFor(h, 8, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < w; x++) {
      size_t o = size_t(y) * w + x;
      float mr = tile[size_t(y / TS) * tw + x / TS], cc = coc[o], acc[4], tot = 1, nearA = 0;
      for (int q = 0; q < 4; q++) acc[q] = half[o * 4 + q];
      int T = mr < .5f ? 0 : mr < 4 ? 20 : mr < 10 ? 44 : 80;
      for (int k = 0; k < T; k++) {
        float r = std::sqrt((k + .6f) / T) * (mr + .5f);
        int sx = int(x + .5f + dir[k].x * r), sy = int(y + .5f + dir[k].y * r);
        if (sx < 0 || sy < 0 || sx >= w || sy >= h) continue;
        size_t i = size_t(sy) * w + sx;
        float sc = coc[i], sz = std::fabs(sc);
        if (sc > cc) sz = std::min(sz, std::fabs(cc) * 2);
        float m = smoothstep(r - .7f, r + .7f, sz), it = 1 / tot;
        for (int q = 0; q < 4; q++) acc[q] += acc[q] * it * (1 - m) + half[i * 4 + q] * m;
        tot += 1;
        if (sc < cc - .5f && sc < -.5f) nearA += m;
      }
      for (int q = 0; q < 4; q++) out[o * 6 + q] = acc[q] / tot;
      out[o * 6 + 4] = T ? clamp01(nearA / T * 2.2f) : 0;
      out[o * 6 + 5] = std::fabs(cc) * 2;
    }
  });
  parallelFor(H, 16, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      float u = clamp((x + .5f) * .5f - .5f, 0, w - 1.001f), v = clamp((y + .5f) * .5f - .5f, 0, h - 1.001f);
      int xi = int(u), yi = int(v), x1 = std::min(w - 1, xi + 1), y1 = std::min(h - 1, yi + 1);
      float fx = u - xi, fy = v - yi, s[6];
      const float *A = &out[(size_t(yi) * w + xi) * 6], *B = &out[(size_t(yi) * w + x1) * 6], *C = &out[(size_t(y1) * w + xi) * 6], *D = &out[(size_t(y1) * w + x1) * 6];
      for (int q = 0; q < 6; q++) s[q] = (A[q] * (1 - fx) + B[q] * fx) * (1 - fy) + (C[q] * (1 - fx) + D[q] * fx) * fy;
      float k = std::max(smoothstep(.7f, 2.2f, s[5]), s[4]);
      float* p = &b.hdr[i * 4];
      for (int q = 0; q < 4; q++) p[q] += (s[q] - p[q]) * k;
    }
  });
}

void motionBlur(Ctx& c) {
  Buffers& b = *c.b;
  const int W = c.W, H = c.H, TS = 40, tw = (W + TS - 1) / TS, th = (H + TS - 1) / TS;
  const float maxV = std::min(76.f, .06f * W);
  std::vector<vec2> tile(size_t(tw) * th), nb(size_t(tw) * th);
  parallelFor(H, 32, [&](int a, int e) {
    for (size_t i = size_t(a) * W; i < size_t(e) * W; i++) { float l = std::sqrt(b.vel[i * 2] * b.vel[i * 2] + b.vel[i * 2 + 1] * b.vel[i * 2 + 1]); if (l > maxV) { b.vel[i * 2] *= maxV / l; b.vel[i * 2 + 1] *= maxV / l; } }
  });
  float top = 0;
  for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { vec2 v(b.vel[(size_t(y) * W + x) * 2], b.vel[(size_t(y) * W + x) * 2 + 1]); vec2& t = tile[size_t(y / TS) * tw + x / TS]; if (dot(v, v) > dot(t, t)) t = v; top = std::max(top, dot(v, v)); }
  if (top < .5f) return;
  for (int y = 0; y < th; y++) for (int x = 0; x < tw; x++) for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++) if (y + j >= 0 && y + j < th && x + i >= 0 && x + i < tw) { vec2 v = tile[size_t(y + j) * tw + x + i]; vec2& t = nb[size_t(y) * tw + x]; if (dot(v, v) > dot(t, t)) t = v; }
  b.tmp.resize(b.hdr.size());
  parallelFor(H, 8, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      const float* p = &b.hdr[i * 4];
      float* o = &b.tmp[i * 4];
      // Dither the tile lookup so tile borders never show.
      float jx = (hash1(x, y, 1) - .5f) * TS * .5f, jy = (hash1(x, y, 2) - .5f) * TS * .5f;
      vec2 v = nb[size_t(std::max(0, std::min(th - 1, int(y + jy) / TS))) * tw + std::max(0, std::min(tw - 1, int(x + jx) / TS))];
      float vl = length(v);
      if (vl < 1) { std::memcpy(o, p, 16); continue; }
      int T = std::min(13, 4 + int(vl * .35f)) | 1;
      float zc = b.depth[i], vc = std::max(.5f, .5f * std::sqrt(b.vel[i * 2] * b.vel[i * 2] + b.vel[i * 2 + 1] * b.vel[i * 2 + 1]));
      float w0 = 1 / vc, sum[4] = {p[0] * w0, p[1] * w0, p[2] * w0, p[3] * w0}, ws = w0;
      float jit = fract(52.9829189f * fract(.06711056f * x + .00583715f * y)) - .5f;
      for (int s = 0; s < T; s++) {
        float t = (s + .5f + jit * .9f) / T - .5f;
        int sx = int(std::floor(x + .5f + v.x * t)), sy = int(std::floor(y + .5f + v.y * t));
        if (sx < 0 || sy < 0 || sx >= W || sy >= H) continue;
        size_t q = size_t(sy) * W + sx;
        float zs = b.depth[q], vs = std::max(.5f, .5f * std::sqrt(b.vel[q * 2] * b.vel[q * 2] + b.vel[q * 2 + 1] * b.vel[q * 2 + 1])), Tt = std::fabs(t) * vl;
        float ext = std::min(zs, zc) * .04f + 1e-4f, f = clamp01(1 - (zs - zc) / ext), g = clamp01(1 - (zc - zs) / ext);
        auto cyl = [&](float vv) { return 1 - smoothstep(.95f * vv, 1.05f * vv, Tt); };
        float w = f * clamp01(1 - Tt / vs) + g * clamp01(1 - Tt / vc) + cyl(vs) * cyl(vc) * 2;
        const float* sp = &b.hdr[q * 4];
        for (int k = 0; k < 4; k++) sum[k] += sp[k] * w;
        ws += w;
      }
      for (int k = 0; k < 4; k++) o[k] = sum[k] / ws;
    }
  });
  // A short second pass along the same direction melts the sampling pattern away.
  parallelFor(H, 8, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      float* o = &b.hdr[i * 4];
      const float* p = &b.tmp[i * 4];
      vec2 v = nb[size_t(y / TS) * tw + x / TS];
      float vl = length(v), step = vl / float(std::min(13, 4 + int(vl * .35f)) | 1) * .3f;
      if (vl < 1) { std::memcpy(o, p, 16); continue; }
      step = std::max(step, .75f);
      vec2 d = v * (step / vl);
      float s[4] = {p[0] * 2, p[1] * 2, p[2] * 2, p[3] * 2}, w = 2;
      for (int k = -2; k <= 2; k++) {
        int sx = int(std::floor(x + .5f + d.x * k)), sy = int(std::floor(y + .5f + d.y * k));
        if (!k || sx < 0 || sy < 0 || sx >= W || sy >= H) continue;
        size_t q = size_t(sy) * W + sx;
        // Only between pixels that are themselves in motion, so still edges stay sharp.
        float m = std::fabs(b.vel[q * 2] - b.vel[i * 2]) + std::fabs(b.vel[q * 2 + 1] - b.vel[i * 2 + 1]);
        float still = b.vel[i * 2] * b.vel[i * 2] + b.vel[i * 2 + 1] * b.vel[i * 2 + 1], wt = m < .5f && still < .25f ? 0.f : 1.f;
        for (int c2 = 0; c2 < 4; c2++) s[c2] += b.tmp[q * 4 + c2] * wt;
        w += wt;
      }
      for (int c2 = 0; c2 < 4; c2++) o[c2] = s[c2] / w;
    }
  });
}

void drawParticles(Ctx& c, std::vector<float>& add) {
  const auto& ps = c.w->particles;
  if (ps.empty()) return;
  Buffers& b = *c.b;
  const int W = c.W, H = c.H, bh = 16;
  struct P { float x, y, dx, dy, r, d, soft; vec3 c; };
  std::vector<P> v;
  v.reserve(ps.size());
  bool hasPrev = c.prev && c.prev->particles.size() == ps.size();
  for (size_t i = 0; i < ps.size(); i++) {
    P p;
    if (!c.cam.project(ps[i].pos, p.x, p.y, p.d)) continue;
    p.dx = p.dy = 0;
    float x, y, d;
    if (hasPrev && c.prevCam.project(c.prev->particles[i].pos, x, y, d)) { p.dx = clamp(x - p.x, -120, 120); p.dy = clamp(y - p.y, -120, 120); }
    float r = ps[i].size * c.cam.k / p.d, k = ps[i].intensity * ps[i].color.a, blur = c.w->cam.aperture > 0 ? std::fabs(cocPx(c.w->cam, c.cam, p.d, H)) : 0;
    float R = std::sqrt(r * r + blur * blur);
    if (R < .9f) { k *= r * r / .81f; R = .9f; } else k *= r * r / (R * R);
    p.soft = blur > r ? clamp01((blur / std::max(r, .01f) - 1) * .5f) : 0;
    k *= R / (R + .5f * std::sqrt(p.dx * p.dx + p.dy * p.dy));
    p.r = R; p.c = ps[i].color.linear() * k;
    if (k < 1e-5f || p.x + R + std::fabs(p.dx) < 0 || p.x - R - std::fabs(p.dx) > W || p.y + R + std::fabs(p.dy) < 0 || p.y - R - std::fabs(p.dy) > H) continue;
    v.push_back(p);
  }
  if (!c.w->additive) std::sort(v.begin(), v.end(), [](const P& a, const P& b2) { return a.d > b2.d; });
  std::vector<uint32_t> st, ls;
  binBands(v.size(), H, bh, [&](size_t i, float& lo, float& hi) { lo = std::min(v[i].y, v[i].y + v[i].dy) - v[i].r; hi = std::max(v[i].y, v[i].y + v[i].dy) + v[i].r; }, st, ls);
  parallelFor((H + bh - 1) / bh, 1, [&](int ba, int be) {
    for (int k = ba; k < be; k++) for (uint32_t li = st[k]; li < st[k + 1]; li++) {
      const P& p = v[ls[li]];
      int y0 = std::max(k * bh, int(std::min(p.y, p.y + p.dy) - p.r)), y1 = std::min(std::min(H, k * bh + bh), int(std::max(p.y, p.y + p.dy) + p.r) + 1);
      int x0 = std::max(0, int(std::min(p.x, p.x + p.dx) - p.r)), x1 = std::min(W, int(std::max(p.x, p.x + p.dx) + p.r) + 1);
      float ll = p.dx * p.dx + p.dy * p.dy, il = ll > .01f ? 1 / ll : 0, ir = 1 / (p.r * p.r);
      for (int y = y0; y < y1; y++) for (int x = x0; x < x1; x++) {
        float ax = x + .5f - p.x, ay = y + .5f - p.y, t = clamp01((ax * p.dx + ay * p.dy) * il);
        ax -= p.dx * t; ay -= p.dy * t;
        float q = 1 - (ax * ax + ay * ay) * ir;
        if (q <= 0) continue;
        size_t i = size_t(y) * W + x;
        if (b.depth[i] < p.d) continue;
        float f = q * q * (1 - p.soft) + clamp01(q * 5) * .6f * p.soft;
        if (c.w->additive) { add[i * 3] += p.c.x * f; add[i * 3 + 1] += p.c.y * f; add[i * 3 + 2] += p.c.z * f; }
        else { float* o = &b.hdr[i * 4]; f = clamp01(f); for (int j = 0; j < 3; j++) o[j] = o[j] * (1 - f) + (&p.c.x)[j] * f; o[3] = f + o[3] * (1 - f); }
      }
    }
  });
}

void bloom(Ctx& c, std::vector<float>& add) {
  const Look& lk = c.w->look;
  if (lk.bloom <= 0) return;
  Buffers& b = *c.b;
  const int W = c.W, H = c.H;
  struct L { int w, h; std::vector<float> p; };
  std::vector<L> m;
  m.push_back({(W + 1) / 2, (H + 1) / 2, {}});
  m[0].p.resize(size_t(m[0].w) * m[0].h * 3);
  float ex = lk.exposure, thr = lk.bloomThreshold;
  parallelFor(m[0].h, 16, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < m[0].w; x++) {
      vec3 s;
      float ws = 0;
      for (int j = 0; j < 4; j++) {
        size_t i = size_t(std::min(H - 1, y * 2 + (j >> 1))) * W + std::min(W - 1, x * 2 + (j & 1));
        vec3 v(b.hdr[i * 4] + add[i * 3], b.hdr[i * 4 + 1] + add[i * 3 + 1], b.hdr[i * 4 + 2] + add[i * 3 + 2]);
        float l = std::max({v.x, v.y, v.z}) * ex, k = std::max(0.f, l - thr) / std::max(l, 1e-5f), w = 1 / (1 + l);
        s += v * (k * w); ws += w;
      }
      s = s / ws;
      float* o = &m[0].p[(size_t(y) * m[0].w + x) * 3];
      o[0] = std::min(s.x, 80.f); o[1] = std::min(s.y, 80.f); o[2] = std::min(s.z, 80.f);
    }
  });
  int levels = std::max(3, int(std::log2(float(std::min(W, H)))) - 3);
  for (int l = 1; l < levels; l++) {
    const L& a = m.back();
    L d{std::max(1, a.w / 2), std::max(1, a.h / 2), {}};
    d.p.resize(size_t(d.w) * d.h * 3);
    parallelFor(d.h, 16, [&](int s, int e) {
      for (int y = s; y < e; y++) for (int x = 0; x < d.w; x++) for (int q = 0; q < 3; q++) {
        float t = 0;
        static const float k[4] = {.125f, .375f, .375f, .125f};
        for (int j = 0; j < 4; j++) { const float* r = &a.p[size_t(std::max(0, std::min(a.h - 1, y * 2 + j - 1))) * a.w * 3]; for (int i = 0; i < 4; i++) t += r[std::max(0, std::min(a.w - 1, x * 2 + i - 1)) * 3 + q] * k[i] * k[j]; }
        d.p[(size_t(y) * d.w + x) * 3 + q] = t;
      }
    });
    m.push_back(std::move(d));
  }
  auto up = [&](const L& s, int dw, int dh, const std::function<void(size_t, const float*)>& put) {
    parallelFor(dh, 16, [&](int a, int e) {
      for (int y = a; y < e; y++) {
        float v = clamp((y + .5f) * s.h / dh - .5f, 0, s.h - 1.001f);
        int yi = std::max(0, int(v)), y1 = std::min(s.h - 1, yi + 1);
        float fy = v - yi;
        for (int x = 0; x < dw; x++) {
          float u = clamp((x + .5f) * s.w / dw - .5f, 0, s.w - 1.001f);
          int xi = std::max(0, int(u)), x1 = std::min(s.w - 1, xi + 1);
          float fx = u - xi, o[3];
          for (int q = 0; q < 3; q++) o[q] = (s.p[(size_t(yi) * s.w + xi) * 3 + q] * (1 - fx) + s.p[(size_t(yi) * s.w + x1) * 3 + q] * fx) * (1 - fy) + (s.p[(size_t(y1) * s.w + xi) * 3 + q] * (1 - fx) + s.p[(size_t(y1) * s.w + x1) * 3 + q] * fx) * fy;
          put(size_t(y) * dw + x, o);
        }
      }
    });
  };
  for (int l = int(m.size()) - 1; l > 0; l--) up(m[l], m[l - 1].w, m[l - 1].h, [&](size_t i, const float* o) { for (int q = 0; q < 3; q++) m[l - 1].p[i * 3 + q] = m[l - 1].p[i * 3 + q] * .6f + o[q] * .85f; });
  float k = lk.bloom * .55f;
  up(m[0], W, H, [&](size_t i, const float* o) { add[i * 3] += o[0] * k; add[i * 3 + 1] += o[1] * k; add[i * 3 + 2] += o[2] * k; });
}

// ---- develop ------------------------------------------------------------------------------
struct SrgbLut { float t[4098]; SrgbLut() { for (int i = 0; i < 4098; i++) t[i] = toSrgb(float(i) / 4096); } float operator()(float v) const { v = clamp01(v) * 4096; int i = int(v); return t[i] + (t[i + 1] - t[i]) * (v - i); } };
inline vec3 aces(vec3 v) {
  vec3 a(.59719f * v.x + .35458f * v.y + .04823f * v.z, .07600f * v.x + .90834f * v.y + .01566f * v.z, .02840f * v.x + .13383f * v.y + .83777f * v.z);
  auto f = [](float x) { return (x * (x + .0245786f) - .000090537f) / (x * (.983729f * x + .4329510f) + .238081f); };
  a = {f(a.x), f(a.y), f(a.z)};
  return {1.60475f * a.x - .53108f * a.y - .07367f * a.z, -.10208f * a.x + 1.10813f * a.y - .00605f * a.z, -.00327f * a.x - .07276f * a.y + 1.07602f * a.z};
}
inline vec3 neutral(vec3 c) {
  float x = std::min({c.x, c.y, c.z}), off = x < .08f ? x - 6.25f * x * x : .04f;
  c = c - vec3(off);
  float p = std::max({c.x, c.y, c.z}), start = .76f;
  if (p < start) return c;
  float d = 1 - start, np = 1 - d * d / (p + d - start);
  c = c * (np / p);
  float g = 1 - 1 / (.15f * (p - np) + 1);
  return mix(c, vec3(np), g);
}

void develop(Ctx& c, const std::vector<float>& add, std::vector<float>& out) {
  static const SrgbLut lut;
  const Look& k = c.w->look;
  const int W = c.W, H = c.H;
  const std::vector<float>& hdr = c.b->hdr;
  out.resize(size_t(W) * H * 4);
  vec3 wb(1 + .18f * k.temperature, 1, 1 - .18f * k.temperature);
  auto grade = [&](vec3 v) {
    v = v * k.exposure * wb;
    v = k.tone == Tone::Aces ? aces(v * 1.6f) : k.tone == Tone::Neutral ? neutral(v) : v;
    if (k.saturation != 1) { float l = luma(v); v = vec3(l) + (v - vec3(l)) * k.saturation; }
    vec3 s(lut(v.x), lut(v.y), lut(v.z));
    if (k.contrast != 1) s = vec3(clamp01((s.x - .5f) * k.contrast + .5f), clamp01((s.y - .5f) * k.contrast + .5f), clamp01((s.z - .5f) * k.contrast + .5f));
    return s;
  };
  parallelFor(H, 16, [&](int a, int e) {
    for (int y = a; y < e; y++) for (int x = 0; x < W; x++) {
      size_t i = size_t(y) * W + x;
      vec3 s(hdr[i * 4], hdr[i * 4 + 1], hdr[i * 4 + 2]), l(add[i * 3], add[i * 3 + 1], add[i * 3 + 2]);
      float al = hdr[i * 4 + 3];
      if (k.aberration > 0) {
        float u = (x + .5f) / W - .5f, v = (y + .5f) / H - .5f, q = k.aberration * .012f * (u * u + v * v) * 4;
        auto at = [&](float sg) { int X = std::max(0, std::min(W - 1, int(x + .5f + u * q * sg * W))), Y = std::max(0, std::min(H - 1, int(y + .5f + v * q * sg * H))); return size_t(Y) * W + X; };
        size_t r = at(1), g = at(-1);
        s.x = hdr[r * 4]; l.x = add[r * 3]; s.z = hdr[g * 4 + 2]; l.z = add[g * 3 + 2];
      }
      vec3 o;
      if (al >= .999f) o = grade(s + l);
      else o = al > .001f ? grade(s / al + l) * al + grade(l) * (1 - al) : grade(l);
      if (k.vignette > 0) { float u = (x + .5f) / W * 2 - 1, v = (y + .5f) / H * 2 - 1; o *= 1 - k.vignette * smoothstep(.3f, 1.2f, std::sqrt((u * u + v * v) * .5f)); }
      float* p = &out[i * 4];
      p[0] = o.x; p[1] = o.y; p[2] = o.z; p[3] = al;
    }
  });
}

// Finds the scene-linear value that develops into a given screen colour, so authored backgrounds stay exact.
vec3 undevelop(Tone t, vec3 want) {
  if (t == Tone::None) return want;
  vec3 x = want;
  for (int i = 0; i < 40; i++) {
    vec3 y = t == Tone::Aces ? aces(x * 1.6f) : neutral(x), e = want - y;
    x = vmax(x + e * .8f, vec3(0));
  }
  return x;
}

}  // namespace

void renderWorld(const World& now, const World* before, int W, int H, const RenderOptions& opt, std::vector<float>& out) {
  std::lock_guard<std::mutex> lock(g_renderM);
  World w = now;  // shallow: meshes and textures are shared
  if (w.look.tone != Tone::None) {
    // Authored screen colours go backwards through the tone curve.
    auto fix = [&](Color c) { vec3 v = undevelop(w.look.tone, c.linear()); float m = std::max({v.x, v.y, v.z, 1.f}); return Color::fromLinear(v / m, c.a); };
    if (w.background.kind == Paint::Solid) w.background.color = fix(w.background.color);
    else for (auto& s : w.background.stops) s.c = fix(s.c);
    if (w.fog.a > 0) w.fog = fix(w.fog);
  }
  Ctx c;
  c.w = &w; c.prev = before; c.W = W; c.H = H; c.S = opt.samples >= 4 ? 4 : 1; c.fast = opt.detail < 1;
  c.cam = CamBasis(w.cam, W, H);
  if (before) c.prevCam = CamBasis(before->cam, W, H);
  c.eye = c.cam.pos;
  c.env = bakeEnv(w.env);
  c.rotC = std::cos(rad(w.env.rotation)); c.rotS = std::sin(rad(w.env.rotation));
  c.transparentBg = !w.showEnv && w.background.kind == Paint::Solid && w.background.color.a <= 0;
  c.inv.resize(w.items.size());
  for (size_t i = 0; i < w.items.size(); i++) if (w.items[i].mat.shader) c.inv[i] = inverseAffine(w.items[i].xf);
  c.b = &g_buf[0];
  std::vector<ShadowMap> sm;
  buildShadows(w, c.cam, c.fast, sm);
  c.sm = &sm;

  Pyramid refl, behind;
  for (auto& it : w.items) {
    if (it.mat.mirror <= 0 || !it.visible || !it.mesh.d) continue;
    Ctx r = c;
    r.mirror = true; r.planeY = it.xf.point(it.mesh.d->center).y; r.prev = nullptr;
    if (c.cam.pos.y <= r.planeY) break;
    r.W = std::max(1, W / 2); r.H = std::max(1, H / 2); r.cam = CamBasis(w.cam, r.W, r.H);
    r.eye = c.cam.pos; r.eye.y = 2 * r.planeY - r.eye.y;
    r.b = &g_buf[1];
    r.b->ao.clear(); r.b->shadow.clear();
    buildGeometry(r); rasterVisibility(r); shadeAll(r);
    if (!r.b->tr.empty()) { Pyramid q; q.build(std::vector<float>(r.b->hdr.begin(), r.b->hdr.begin() + size_t(r.W) * r.H * 4), r.W, r.H, 5); r.behind = &q; shadeTransparent(r); }
    std::vector<float> img(r.b->hdr.begin(), r.b->hdr.begin() + size_t(r.W) * r.H * 4);
    blurImage(img, r.W, r.H, 4, it.mat.roughness * it.mat.roughness * .13f * std::min(r.W, r.H));
    if (!c.transparentBg) for (size_t i = 0; i < img.size(); i += 4) { float k = 1 / std::max(1e-4f, img[i + 3]); for (int q = 0; q < 4; q++) img[i + q] *= k; }  // full strength up to the frame's edge
    refl.build(img, r.W, r.H, 1);
    c.reflection = &refl;
    break;
  }
  buildGeometry(c);
  rasterVisibility(c);
  gbuffer(c, before != nullptr);
  screenMasks(c);
  shadeAll(c);
  if (!c.b->tr.empty()) {
    bool glass = false;
    for (auto& it : w.items) glass = glass || it.mat.glass > 0;
    if (glass) { behind.build(c.b->hdr, W, H, 7); c.behind = &behind; }
    shadeTransparent(c);
  }
  if (w.cam.aperture > 0) depthOfField(c);
  if (before) motionBlur(c);
  std::vector<float> add(size_t(W) * H * 3, 0.f);
  drawParticles(c, add);
  bloom(c, add);
  develop(c, add, out);
}

}  // namespace kinora
