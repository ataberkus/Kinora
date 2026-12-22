#include <cstdio>
#include <cstring>
#include <map>
#include <stdexcept>
#include "kinora/scene3d.h"

namespace kinora {

void MeshData::finish() {
  if (uv.size() != pos.size()) uv.assign(pos.size(), vec2());
  if (nrm.size() != pos.size()) {
    nrm.assign(pos.size(), vec3());
    for (size_t i = 0; i + 2 < idx.size(); i += 3) {
      vec3 n = cross(pos[idx[i + 1]] - pos[idx[i]], pos[idx[i + 2]] - pos[idx[i]]);
      for (int k = 0; k < 3; k++) nrm[idx[i + k]] += n;
    }
    for (auto& n : nrm) n = normalize(n);
  }
  vec3 a(1e30f), b(-1e30f);
  for (auto& p : pos) { a = vmin(a, p); b = vmax(b, p); }
  center = pos.empty() ? vec3() : (a + b) * .5f;
  radius = 0;
  for (auto& p : pos) radius = std::max(radius, length(p - center));
}
Mesh::Mesh(MeshData m) { m.finish(); d = std::make_shared<const MeshData>(std::move(m)); }

// Grid helper: (nu+1) x (nv+1) vertices from a surface function returning position and normal.
template <class F> static void grid(MeshData& m, int nu, int nv, const F& f, bool flip = false) {
  uint32_t base = uint32_t(m.pos.size());
  for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) {
    vec3 p, n;
    float u = float(i) / nu, v = float(j) / nv;
    f(u, v, p, n);
    m.pos.push_back(p); m.nrm.push_back(n); m.uv.push_back({u, v});
  }
  for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
    uint32_t a = base + j * (nu + 1) + i, b = a + 1, c = a + nu + 1, d = c + 1;
    if (flip) m.idx.insert(m.idx.end(), {a, c, b, b, c, d}); else m.idx.insert(m.idx.end(), {a, b, c, b, d, c});
  }
}

Mesh Mesh::plane(float w, float h, int s) {
  MeshData m;
  grid(m, s, s, [&](float u, float v, vec3& p, vec3& n) { p = {(u - .5f) * w, 0, (v - .5f) * h}; n = {0, 1, 0}; }, true);
  return Mesh(std::move(m));
}
Mesh Mesh::quad(float w, float h) {
  MeshData m;
  grid(m, 1, 1, [&](float u, float v, vec3& p, vec3& n) { p = {(u - .5f) * w, (.5f - v) * h, 0}; n = {0, 0, 1}; }, true);
  return Mesh(std::move(m));
}
Mesh Mesh::terrain(float w, float dd, int s, const std::function<float(float, float)>& f) {
  MeshData m;
  float e = w / s * .5f;
  grid(m, s, s, [&](float u, float v, vec3& p, vec3& n) {
    float x = (u - .5f) * w, z = (v - .5f) * dd;
    p = {x, f(x, z), z};
    n = normalize(vec3(f(x - e, z) - f(x + e, z), 2 * e, f(x, z - e) - f(x, z + e)));
  }, true);
  return Mesh(std::move(m));
}
Mesh Mesh::box(float w, float h, float dd, float r, int s) {
  MeshData m;
  vec3 H(w / 2, h / 2, dd / 2);
  r = std::min({r, H.x, H.y, H.z});
  const vec3 N[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
  for (auto n : N) {
    vec3 up = std::fabs(n.y) > .5f ? vec3(0, 0, -n.y) : vec3(0, 1, 0), right = cross(up, n);
    float hu = std::fabs(dot(right, H)), hv = std::fabs(dot(up, H)), hn = std::fabs(dot(n, H));
    if (r <= 0) {
      uint32_t b = uint32_t(m.pos.size());
      for (int i = 0; i < 4; i++) {
        float u = i & 1 ? 1.f : -1.f, v = i & 2 ? 1.f : -1.f;
        m.pos.push_back(n * hn + right * (u * hu) + up * (v * hv)); m.nrm.push_back(n); m.uv.push_back({u * .5f + .5f, .5f - v * .5f});
      }
      m.idx.insert(m.idx.end(), {b, b + 1, b + 2, b + 1, b + 3, b + 2});
      continue;
    }
    // Rounded box: every face is a grid whose rim follows the edge cylinders and corner spheres.
    std::vector<float> a;
    for (int i = 0; i <= s; i++) a.push_back(-1 + float(i) / s);   // -1..0: rim
    int half = int(a.size());
    auto coord = [&](int i, float half_, float& ang) {
      if (i < half) { ang = a[i] * PI / 4; return -(half_ - r); }
      ang = -a[2 * half - 1 - i] * PI / 4; return half_ - r;
    };
    uint32_t b = uint32_t(m.pos.size());
    int k = 2 * half;
    for (int j = 0; j < k; j++) for (int i = 0; i < k; i++) {
      float au, av, cu = coord(i, hu, au), cv = coord(j, hv, av);
      vec3 q = normalize(n + right * std::tan(au) + up * std::tan(av));
      vec3 p = n * (hn - r) + right * cu + up * cv + q * r;
      m.pos.push_back(p); m.nrm.push_back(q);
      m.uv.push_back({dot(p, right) / (2 * hu) + .5f, .5f - dot(p, up) / (2 * hv)});
    }
    for (int j = 0; j + 1 < k; j++) for (int i = 0; i + 1 < k; i++) {
      uint32_t v = b + j * k + i, x = v + 1, y = v + k, z = y + 1;
      m.idx.insert(m.idx.end(), {v, x, y, x, z, y});
    }
  }
  return Mesh(std::move(m));
}
Mesh Mesh::sphere(float r, int s) {
  MeshData m;
  grid(m, s, s / 2, [&](float u, float v, vec3& p, vec3& n) { float a = u * TAU, b = v * PI; n = {std::sin(b) * std::cos(a), std::cos(b), -std::sin(b) * std::sin(a)}; p = n * r; }, true);
  return Mesh(std::move(m));
}
Mesh Mesh::icosphere(float r, int level, bool flat) {
  const float t = 1.618034f;
  std::vector<vec3> v{{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
  std::vector<uint32_t> f{0, 11, 5, 0, 5, 1, 0, 1, 7, 0, 7, 10, 0, 10, 11, 1, 5, 9, 5, 11, 4, 11, 10, 2, 10, 7, 6, 7, 1, 8, 3, 9, 4, 3, 4, 2, 3, 2, 6, 3, 6, 8, 3, 8, 9, 4, 9, 5, 2, 4, 11, 6, 2, 10, 8, 6, 7, 9, 8, 1};
  for (auto& p : v) p = normalize(p);
  for (int l = 0; l < level; l++) {
    std::map<std::pair<uint32_t, uint32_t>, uint32_t> mid;
    auto M = [&](uint32_t a, uint32_t b) {
      auto k = std::minmax(a, b);
      auto it = mid.find(k);
      if (it != mid.end()) return it->second;
      v.push_back(normalize(v[a] + v[b]));
      return mid[k] = uint32_t(v.size() - 1);
    };
    std::vector<uint32_t> g;
    for (size_t i = 0; i < f.size(); i += 3) {
      uint32_t a = f[i], b = f[i + 1], c = f[i + 2], x = M(a, b), y = M(b, c), z = M(c, a);
      g.insert(g.end(), {a, x, z, b, y, x, c, z, y, x, y, z});
    }
    f = g;
  }
  MeshData m;
  auto uv = [](vec3 n) { return vec2(std::atan2(n.z, n.x) / TAU + .5f, std::acos(clamp(n.y, -1, 1)) / PI); };
  if (flat) for (size_t i = 0; i < f.size(); i += 3) {
    vec3 a = v[f[i]], b = v[f[i + 1]], c = v[f[i + 2]], n = normalize(cross(b - a, c - a));
    for (vec3 p : {a, b, c}) { m.idx.push_back(uint32_t(m.pos.size())); m.pos.push_back(p * r); m.nrm.push_back(n); m.uv.push_back(uv(p)); }
  } else { for (auto p : v) { m.pos.push_back(p * r); m.nrm.push_back(p); m.uv.push_back(uv(p)); } m.idx = f; }
  return Mesh(std::move(m));
}
Mesh Mesh::lathe(const std::vector<vec2>& pr, int segs) {
  MeshData m;
  // Split the profile at hard corners so they stay crisp.
  size_t a = 0;
  while (a + 1 < pr.size()) {
    size_t b = a + 1;
    while (b + 1 < pr.size() && dot(normalize(pr[b] - pr[b - 1]), normalize(pr[b + 1] - pr[b])) > .8f) b++;
    int nv = int(b - a);
    grid(m, segs, nv, [&](float u, float v, vec3& p, vec3& n) {
      size_t i = a + size_t(std::lround(v * nv));
      vec2 q = pr[i], t = normalize((i < b ? pr[i + 1] : pr[i]) - (i > a ? pr[i - 1] : pr[i]));
      float th = u * TAU, c = std::cos(th), s = -std::sin(th);
      p = {q.x * c, q.y, q.x * s}; n = normalize(vec3(t.y * c, -t.x, t.y * s));
    });
    a = b;
  }
  return Mesh(std::move(m));
}
Mesh Mesh::cylinder(float r, float h, int segs, float bv) {
  bv = std::min({bv, r, h / 2});
  std::vector<vec2> p{{0, -h / 2}};
  if (bv <= 0) p.insert(p.end(), {{r, -h / 2}, {r, h / 2}});
  else {
    for (int i = 0; i <= 5; i++) p.push_back(vec2(r - bv, -h / 2 + bv) + polar(-PI / 2 + PI / 2 * i / 5, bv));
    for (int i = 0; i <= 5; i++) p.push_back(vec2(r - bv, h / 2 - bv) + polar(PI / 2 * i / 5, bv));
  }
  p.push_back({0, h / 2});
  return lathe(p, segs);
}
Mesh Mesh::cone(float r, float h, int segs) { return lathe({{0, -h / 2}, {r, -h / 2}, {0, h / 2}}, segs); }
Mesh Mesh::capsule(float r, float h, int segs) {
  std::vector<vec2> p;
  float c = std::max(0.f, h / 2 - r);
  for (int i = 0; i <= 12; i++) p.push_back(vec2(0, -c) + polar(-PI / 2 + PI / 2 * i / 12, r));
  for (int i = 0; i <= 12; i++) p.push_back(vec2(0, c) + polar(PI / 2 * i / 12, r));
  return lathe(p, segs);
}
static Mesh sweep(const std::vector<vec3>& c, float r, int sides, bool closed) {
  MeshData m;
  int n = int(c.size());
  if (n < 2) return Mesh(std::move(m));
  auto at = [&](int i) { return closed ? c[(i % n + n) % n] : c[std::max(0, std::min(n - 1, i))]; };
  std::vector<vec3> T, N;
  int rings = closed ? n + 1 : n;
  for (int i = 0; i < rings; i++) T.push_back(normalize(at(i + 1) - at(i - 1)));
  vec3 nn = cross(T[0], std::fabs(T[0].y) < .9f ? vec3(0, 1, 0) : vec3(1, 0, 0));
  for (int i = 0; i < rings; i++) { nn = normalize(nn - T[i] * dot(nn, T[i])); N.push_back(nn); }
  // Spread the leftover twist of a closed curve over its length.
  float twist = 0;
  if (closed) { vec3 b = cross(T[0], N[0]); twist = std::atan2(dot(N.back(), b), dot(N.back(), N[0])); }
  for (int i = 0; i < rings; i++) for (int j = 0; j <= sides; j++) {
    float a = TAU * j / sides - twist * i / std::max(1, rings - 1);
    vec3 d = N[i] * std::cos(a) + cross(T[i], N[i]) * std::sin(a);
    m.pos.push_back(at(i) + d * r); m.nrm.push_back(d); m.uv.push_back({float(i) / (rings - 1), float(j) / sides});
  }
  for (int i = 0; i + 1 < rings; i++) for (int j = 0; j < sides; j++) {
    uint32_t a = i * (sides + 1) + j, b = a + 1, e = a + sides + 1, f = e + 1;
    m.idx.insert(m.idx.end(), {a, b, e, b, f, e});
  }
  if (!closed) for (int end = 0; end < 2; end++) {
    int i = end ? rings - 1 : 0;
    vec3 nrm = end ? T[i] : -T[i];
    uint32_t c0 = uint32_t(m.pos.size());
    m.pos.push_back(at(i)); m.nrm.push_back(nrm); m.uv.push_back({float(end), .5f});
    for (int j = 0; j <= sides; j++) { m.pos.push_back(m.pos[size_t(i) * (sides + 1) + j]); m.nrm.push_back(nrm); m.uv.push_back({float(end), .5f}); }
    for (int j = 0; j < sides; j++) { uint32_t x = c0 + 1 + j; if (end) m.idx.insert(m.idx.end(), {c0, x, x + 1}); else m.idx.insert(m.idx.end(), {c0, x + 1, x}); }
  }
  return Mesh(std::move(m));
}
Mesh Mesh::tube(const std::vector<vec3>& p, float r, int sides, bool closed) {
  std::vector<vec3> c;
  int n = int(p.size());
  if (n < 2) return Mesh(MeshData{});
  auto at = [&](int i) { return closed ? p[(i % n + n) % n] : p[std::max(0, std::min(n - 1, i))]; };
  int sub = std::max(1, std::min(12, 600 / n)), spans = closed ? n : n - 1;
  for (int i = 0; i < spans; i++) for (int k = 0; k < sub; k++) {
    float t = float(k) / sub;
    vec3 a = at(i - 1), b = at(i), d = at(i + 1), e = at(i + 2);
    c.push_back((b * 2 + (d - a) * t + (a * 2 - b * 5 + d * 4 - e) * (t * t) + (b * 3 - a - d * 3 + e) * (t * t * t)) * .5f);
  }
  if (!closed) c.push_back(p.back());
  return sweep(c, r, sides, closed);
}
Mesh Mesh::torus(float r, float t, int segs, int sides) {
  std::vector<vec3> c;
  for (int i = 0; i < segs; i++) { float a = TAU * i / segs; c.push_back({std::cos(a) * r, std::sin(a) * r, 0}); }
  return sweep(c, t, sides, true);
}
Mesh Mesh::knot(float r, float t, int p, int q, int segs, int sides) {
  std::vector<vec3> c;
  for (int i = 0; i < segs; i++) { float a = TAU * i / segs, k = r * (2 + std::cos(q * a)) / 3; c.push_back({k * std::cos(p * a), k * std::sin(p * a), -r * std::sin(q * a) / 3 * 1.2f}); }
  return sweep(c, t, sides, true);
}

// ---- extrusion ----------------------------------------------------------------------------
static float area(const std::vector<vec2>& p) { float a = 0; for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) a += cross(p[j], p[i]); return a / 2; }
static bool inside(const std::vector<vec2>& p, vec2 q) {
  bool in = false;
  for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
    if ((p[i].y > q.y) != (p[j].y > q.y) && q.x < (p[j].x - p[i].x) * (q.y - p[i].y) / (p[j].y - p[i].y) + p[i].x) in = !in;
  return in;
}
// Ear clipping with holes bridged in. Outer ring counter-clockwise, holes clockwise.
static void triangulate(const std::vector<vec2>& P, std::vector<uint32_t> ring, std::vector<std::vector<uint32_t>> holes, std::vector<uint32_t>& out) {
  auto maxX = [&](const std::vector<uint32_t>& h) { float x = -1e30f; for (auto i : h) x = std::max(x, P[i].x); return x; };
  std::sort(holes.begin(), holes.end(), [&](auto& a, auto& b) { return maxX(a) > maxX(b); });
  for (auto& h : holes) {
    size_t hi = 0;
    for (size_t i = 0; i < h.size(); i++) if (P[h[i]].x > P[h[hi]].x) hi = i;
    vec2 q = P[h[hi]];
    size_t best = 0;
    float bd = 1e30f;
    for (size_t i = 0; i < ring.size(); i++) {  // nearest ring vertex with a free line of sight
      vec2 c = P[ring[i]];
      float d = dot(c - q, c - q);
      if (d >= bd) continue;
      bool ok = true;
      for (size_t j = 0; j < ring.size() && ok; j++) {
        vec2 a = P[ring[j]], b = P[ring[(j + 1) % ring.size()]];
        auto same = [](vec2 u, vec2 v) { return u.x == v.x && u.y == v.y; };
        if (same(a, c) || same(b, c)) continue;
        float o1 = cross(c - q, a - q), o2 = cross(c - q, b - q), o3 = cross(b - a, q - a), o4 = cross(b - a, c - a);
        if ((o1 > 0) != (o2 > 0) && (o3 > 0) != (o4 > 0)) ok = false;
      }
      // The bridge must leave the ring vertex on its inner side.
      vec2 pr = P[ring[(i + ring.size() - 1) % ring.size()]], nx = P[ring[(i + 1) % ring.size()]], v = q - c;
      bool convex = cross(c - pr, nx - c) >= 0;
      bool in = convex ? cross(c - pr, v) >= 0 && cross(nx - c, v) >= 0 : cross(c - pr, v) >= 0 || cross(nx - c, v) >= 0;
      if (ok && in) { bd = d; best = i; }
    }
    std::vector<uint32_t> ins;
    for (size_t i = 0; i <= h.size(); i++) ins.push_back(h[(hi + i) % h.size()]);
    ins.push_back(ring[best]);
    ring.insert(ring.begin() + best + 1, ins.begin(), ins.end());
  }
  std::vector<int> prev(ring.size()), next(ring.size());
  int n = int(ring.size());
  for (int i = 0; i < n; i++) { prev[i] = (i + n - 1) % n; next[i] = (i + 1) % n; }
  auto at = [&](int i) { return P[ring[i]]; };
  int left = n, i = 0, fails = 0;
  while (left > 3 && fails < left * 2) {
    vec2 a = at(prev[i]), b = at(i), c = at(next[i]);
    float ar = cross(b - a, c - b);
    bool ear = ar > 0;
    if (ear) for (int k = next[next[i]]; k != prev[i]; k = next[k]) {
      vec2 p = at(k);
      if ((p.x == a.x && p.y == a.y) || (p.x == b.x && p.y == b.y) || (p.x == c.x && p.y == c.y)) continue;
      if (cross(b - a, p - a) >= 0 && cross(c - b, p - b) >= 0 && cross(a - c, p - c) >= 0) { ear = false; break; }
    }
    if (ear || std::fabs(ar) < 1e-12f || fails >= left) {
      if (ar > 0) out.insert(out.end(), {ring[prev[i]], ring[i], ring[next[i]]});
      next[prev[i]] = next[i]; prev[next[i]] = prev[i];
      left--; i = next[i]; fails = 0;
    } else { i = next[i]; fails++; }
  }
  if (left == 3 && cross(at(i) - at(prev[i]), at(next[i]) - at(i)) > 0) out.insert(out.end(), {ring[prev[i]], ring[i], ring[next[i]]});
}

Mesh Mesh::extrude(const Path& shape, float depth, float bevel, int bs) {
  Rect bb = shape.bounds();
  float size = std::max(bb.w, bb.h);
  std::vector<std::vector<vec2>> rings;
  for (auto& c : shape.flatten({1, 0, 0, -1, 0, 0}, std::max(size, 1e-6f) * .0006f)) {
    std::vector<vec2> r;
    for (auto p : c.p) if (r.empty() || length(p - r.back()) > size * 1e-5f) r.push_back(p);
    while (r.size() > 1 && length(r.front() - r.back()) <= size * 1e-5f) r.pop_back();
    if (r.size() >= 3 && std::fabs(area(r)) > size * size * 1e-9f) rings.push_back(r);
  }
  // Nesting depth decides what is solid and what is a hole.
  size_t n = rings.size();
  std::vector<int> depthOf(n, 0), parent(n, -1);
  for (size_t i = 0; i < n; i++) for (size_t j = 0; j < n; j++)
    if (i != j && std::fabs(area(rings[j])) > std::fabs(area(rings[i])) && inside(rings[j], rings[i][0])) {
      depthOf[i]++;
      if (parent[i] < 0 || std::fabs(area(rings[j])) < std::fabs(area(rings[parent[i]]))) parent[i] = int(j);
    }
  for (size_t i = 0; i < n; i++) if ((area(rings[i]) < 0) != (depthOf[i] % 2 == 1)) std::reverse(rings[i].begin(), rings[i].end());

  MeshData m;
  bevel = std::min(bevel, depth * .49f);
  if (bevel <= 0) bs = 0;
  float hz = depth / 2;
  std::vector<uint32_t> base(n);
  std::vector<vec2> face;                    // inset outline of the caps
  for (size_t r = 0; r < n; r++) {
    auto& p = rings[r];
    int k = int(p.size());
    std::vector<vec2> miter(k);
    for (int i = 0; i < k; i++) {
      vec2 a = normalize(p[i] - p[(i + k - 1) % k]), b = normalize(p[(i + 1) % k] - p[i]), na(a.y, -a.x), nb(b.y, -b.x), s = normalize(na + nb);
      miter[i] = s * (1 / std::max(.4f, dot(s, na)));
    }
    base[r] = uint32_t(face.size());
    for (int i = 0; i < k; i++) face.push_back(p[i] - miter[i] * bevel);
    // Side wall, bevel arcs included: a strip of levels from back to front.
    struct Lv { float in, z, nz, no; };
    std::vector<Lv> lv;
    for (int s = 0; s <= bs; s++) { float a = bs ? PI / 2 * s / bs : PI / 2; lv.push_back({bevel * (1 - std::sin(a)), -hz + bevel * (1 - std::cos(a)), -std::cos(a), std::sin(a)}); }
    for (int s = bs; s >= 0; s--) { float a = bs ? PI / 2 * s / bs : PI / 2; lv.push_back({bevel * (1 - std::sin(a)), hz - bevel * (1 - std::cos(a)), std::cos(a), std::sin(a)}); }
    for (int i = 0; i < k; i++) {
      int j = (i + 1) % k;
      vec2 e = normalize(p[j] - p[i]), ne(e.y, -e.x);
      auto smooth = [&](vec2 other) { vec2 no(other.y, -other.x); return dot(no, ne) > .7f ? normalize(no + ne) : ne; };
      vec2 nA = smooth(normalize(p[i] - p[(i + k - 1) % k])), nB = smooth(normalize(p[(j + 1) % k] - p[j]));
      uint32_t b = uint32_t(m.pos.size());
      for (auto& l : lv) {
        vec2 A = p[i] - miter[i] * l.in, B = p[j] - miter[j] * l.in;
        m.pos.push_back({A.x, A.y, l.z}); m.nrm.push_back(normalize(vec3(nA.x * l.no, nA.y * l.no, l.nz)));
        m.pos.push_back({B.x, B.y, l.z}); m.nrm.push_back(normalize(vec3(nB.x * l.no, nB.y * l.no, l.nz)));
        m.uv.push_back({float(i) / k, l.z / depth + .5f}); m.uv.push_back({float(i + 1) / k, l.z / depth + .5f});
      }
      for (uint32_t s = 0; s + 1 < lv.size(); s++) { uint32_t q = b + s * 2; m.idx.insert(m.idx.end(), {q, q + 1, q + 2, q + 1, q + 3, q + 2}); }
    }
  }
  std::vector<uint32_t> tri;
  for (size_t r = 0; r < n; r++) {
    if (depthOf[r] % 2) continue;
    auto ids = [&](size_t q) { std::vector<uint32_t> v; for (size_t i = 0; i < rings[q].size(); i++) v.push_back(base[q] + uint32_t(i)); return v; };
    std::vector<std::vector<uint32_t>> holes;
    for (size_t q = 0; q < n; q++) if (parent[q] == int(r) && depthOf[q] == depthOf[r] + 1) holes.push_back(ids(q));
    triangulate(face, ids(r), holes, tri);
  }
  for (int side = 0; side < 2; side++) {
    uint32_t b = uint32_t(m.pos.size());
    for (auto p : face) { m.pos.push_back({p.x, p.y, side ? hz : -hz}); m.nrm.push_back({0, 0, side ? 1.f : -1.f}); m.uv.push_back({(p.x - bb.x) / std::max(1e-6f, bb.w), (-p.y - bb.y) / std::max(1e-6f, bb.h)}); }
    for (size_t i = 0; i + 2 < tri.size(); i += 3) { if (side) m.idx.insert(m.idx.end(), {b + tri[i], b + tri[i + 1], b + tri[i + 2]}); else m.idx.insert(m.idx.end(), {b + tri[i], b + tri[i + 2], b + tri[i + 1]}); }
  }
  return Mesh(std::move(m));
}
Mesh Mesh::text(const std::string& s, const Font& f, float size, float depth, float bevel, float tracking) {
  std::vector<Mesh> parts;
  auto cps = decodeUtf8(s);
  float x = 0;
  for (size_t i = 0; i < cps.size(); i++) {
    const Path& g = f.glyph(cps[i]);
    if (!g.empty()) parts.push_back(extrude(g.transformed({size, 0, 0, size, x, 0}), depth, bevel));
    x += (f.advance(cps[i], i + 1 < cps.size() ? cps[i + 1] : 0) + tracking) * size;
  }
  return merge(parts).transformed(translate(-(x - tracking * size) / 2, -f.capHeight() * size / 2, 0));
}
Mesh Mesh::merge(const std::vector<Mesh>& parts) {
  MeshData m;
  for (auto& p : parts) {
    if (!p.d) continue;
    uint32_t b = uint32_t(m.pos.size());
    m.pos.insert(m.pos.end(), p.d->pos.begin(), p.d->pos.end()); m.nrm.insert(m.nrm.end(), p.d->nrm.begin(), p.d->nrm.end()); m.uv.insert(m.uv.end(), p.d->uv.begin(), p.d->uv.end());
    for (auto i : p.d->idx) m.idx.push_back(b + i);
  }
  return Mesh(std::move(m));
}
Mesh Mesh::transformed(const mat4& x) const {
  MeshData m = *d;
  for (auto& p : m.pos) p = x.point(p);
  for (auto& n : m.nrm) n = normalize(x.normal(n));
  if (x.det3() < 0) for (size_t i = 0; i + 2 < m.idx.size(); i += 3) std::swap(m.idx[i + 1], m.idx[i + 2]);
  return Mesh(std::move(m));
}
Mesh Mesh::deform(const std::function<vec3(vec3, vec3)>& fn) const {
  MeshData m = *d;
  for (size_t i = 0; i < m.pos.size(); i++) m.pos[i] = fn(d->pos[i], d->nrm[i]);
  m.nrm.assign(m.pos.size(), vec3());
  for (size_t i = 0; i + 2 < m.idx.size(); i += 3) {
    vec3 n = cross(m.pos[m.idx[i + 1]] - m.pos[m.idx[i]], m.pos[m.idx[i + 2]] - m.pos[m.idx[i]]);
    for (int k = 0; k < 3; k++) m.nrm[m.idx[i + k]] += n;
  }
  // Seam vertices share a place and an original normal: weld their new normals too.
  struct K { float v[6]; bool operator<(const K& o) const { return std::memcmp(v, o.v, sizeof v) < 0; } };
  std::map<K, vec3> weld;
  auto key = [&](size_t i) { vec3 p = d->pos[i], n = d->nrm[i]; auto q = [](float f) { return std::round(f * 4096.f) / 4096.f + 0.f; }; return K{{q(p.x), q(p.y), q(p.z), q(n.x), q(n.y), q(n.z)}}; };
  for (size_t i = 0; i < m.pos.size(); i++) weld[key(i)] += m.nrm[i];
  for (size_t i = 0; i < m.pos.size(); i++) m.nrm[i] = normalize(weld[key(i)]);
  return Mesh(std::move(m));
}
Mesh Mesh::loadObj(const std::string& path) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) throw std::runtime_error("cannot read model: " + path);
  std::vector<vec3> P, N;
  std::vector<vec2> T;
  MeshData m;
  std::map<std::string, uint32_t> seen;
  bool allN = true;
  char line[4096];
  while (std::fgets(line, sizeof line, f)) {
    float a, b, c;
    if (std::sscanf(line, "v %f %f %f", &a, &b, &c) == 3) P.push_back({a, b, c});
    else if (std::sscanf(line, "vn %f %f %f", &a, &b, &c) == 3) N.push_back({a, b, c});
    else if (std::sscanf(line, "vt %f %f", &a, &b) == 2) T.push_back({a, 1 - b});
    else if (line[0] == 'f' && line[1] == ' ') {
      std::vector<uint32_t> poly;
      for (char* tok = std::strtok(line + 2, " \t\r\n"); tok; tok = std::strtok(nullptr, " \t\r\n")) {
        auto it = seen.find(tok);
        if (it == seen.end()) {
          int v = 0, t = 0, n = 0;
          if (std::sscanf(tok, "%d/%d/%d", &v, &t, &n) < 3 && std::sscanf(tok, "%d//%d", &v, &n) < 2) std::sscanf(tok, "%d/%d", &v, &t);
          auto fix = [](int i, size_t s) { return i > 0 ? i - 1 : i < 0 ? int(s) + i : -1; };
          v = fix(v, P.size()); t = fix(t, T.size()); n = fix(n, N.size());
          if (v < 0 || v >= int(P.size())) { std::fclose(f); throw std::runtime_error("broken face in " + path); }
          m.pos.push_back(P[v]); m.uv.push_back(t >= 0 && t < int(T.size()) ? T[t] : vec2());
          bool hasN = n >= 0 && n < int(N.size());
          allN = allN && hasN;
          m.nrm.push_back(hasN ? N[n] : vec3());
          it = seen.emplace(tok, uint32_t(m.pos.size() - 1)).first;
        }
        poly.push_back(it->second);
      }
      for (size_t i = 2; i < poly.size(); i++) m.idx.insert(m.idx.end(), {poly[0], poly[i - 1], poly[i]});
    }
  }
  std::fclose(f);
  if (!allN) m.nrm.clear();
  return Mesh(std::move(m));
}

}  // namespace kinora
