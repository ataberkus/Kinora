#include <cctype>
#include <cstdlib>
#include "kinora/canvas.h"

namespace kinora {

Path& Path::moveTo(vec2 p) { cmds_.push_back({'M', p, {}, {}}); cur_ = start_ = p; return *this; }
Path& Path::lineTo(vec2 p) { if (cmds_.empty()) return moveTo(p); cmds_.push_back({'L', p, {}, {}}); cur_ = p; return *this; }
Path& Path::quadTo(vec2 c, vec2 p) { return cubicTo(cur_ + (c - cur_) * (2 / 3.f), p + (c - p) * (2 / 3.f), p); }
Path& Path::cubicTo(vec2 a, vec2 b, vec2 p) { cmds_.push_back({'C', a, b, p}); cur_ = p; return *this; }
Path& Path::close() { cmds_.push_back({'Z', {}, {}, {}}); cur_ = start_; return *this; }
Path& Path::arc(vec2 c, float r, float a0, float a1) {
  int n = std::max(1, int(std::ceil(std::fabs(a1 - a0) / (PI / 2) - 1e-4f)));
  float d = (a1 - a0) / n, k = 4 / 3.f * std::tan(d / 4);
  vec2 p = c + polar(a0, r);
  if (cmds_.empty() || cmds_.back().op == 'Z') moveTo(p); else lineTo(p);
  for (int i = 0; i < n; i++) {
    float a = a0 + d * i, b = a + d;
    vec2 q = c + polar(b, r);
    cubicTo(p + vec2(-std::sin(a), std::cos(a)) * (k * r), q - vec2(-std::sin(b), std::cos(b)) * (k * r), q);
    p = q;
  }
  return *this;
}
Path& Path::add(const Path& p, const mat3x2& m) {
  cmds_.reserve(cmds_.size() + p.cmds_.size());
  for (auto c : p.cmds_) { c.a = m * c.a; c.b = m * c.b; c.c = m * c.c; cmds_.push_back(c); }
  cur_ = m * p.cur_; start_ = m * p.start_;
  return *this;
}

std::vector<Path::Contour> Path::flatten(const mat3x2& m, float tol) const {
  std::vector<Contour> out;
  vec2 cur, start;
  auto ensure = [&] { if (out.empty() || out.back().closed) { out.push_back({}); out.back().p.push_back(cur); } };
  for (auto& c : cmds_) {
    if (c.op == 'M') { cur = start = m * c.a; out.push_back({}); out.back().p.push_back(cur); }
    else if (c.op == 'L') { ensure(); cur = m * c.a; out.back().p.push_back(cur); }
    else if (c.op == 'C') {
      ensure();
      vec2 a = m * c.a, b = m * c.b, d = m * c.c;
      float dev = std::max(kinora::length(cur - a * 2.f + b), kinora::length(a - b * 2.f + d));
      int n = std::min(200, std::max(1, int(std::ceil(std::sqrt(dev * .75f / tol)))));
      for (int i = 1; i <= n; i++) {
        float t = float(i) / n, u = 1 - t;
        out.back().p.push_back(cur * (u * u * u) + a * (3 * u * u * t) + b * (3 * u * t * t) + d * (t * t * t));
      }
      cur = d;
    } else if (!out.empty()) { out.back().closed = true; cur = start; }
  }
  return out;
}
float Path::length() const {
  float s = 0;
  for (auto& c : flatten()) {
    for (size_t i = 1; i < c.p.size(); i++) s += kinora::length(c.p[i] - c.p[i - 1]);
    if (c.closed && c.p.size() > 1) s += kinora::length(c.p[0] - c.p.back());
  }
  return s;
}
vec2 Path::pointAt(float u, vec2* tan) const {
  float want = clamp01(u) * length();
  vec2 last;
  for (auto& c : flatten()) {
    size_t n = c.p.size() + (c.closed ? 1 : 0);
    for (size_t i = 1; i < n; i++) {
      vec2 a = c.p[i - 1], b = c.p[i % c.p.size()];
      float l = kinora::length(b - a);
      if (l <= 0) continue;
      if (tan) *tan = (b - a) / l;
      if (want <= l) return a + (b - a) * (want / l);
      want -= l;
      last = b;
    }
  }
  return last;
}
Rect Path::bounds() const {
  vec2 a(1e30f, 1e30f), b(-1e30f, -1e30f);
  for (auto& c : flatten()) for (auto p : c.p) { a = {std::min(a.x, p.x), std::min(a.y, p.y)}; b = {std::max(b.x, p.x), std::max(b.y, p.y)}; }
  return a.x > b.x ? Rect{} : Rect{a.x, a.y, b.x - a.x, b.y - a.y};
}

Path Path::rect(Rect r, float rad) {
  Path p;
  rad = std::min({rad, r.w / 2, r.h / 2});
  if (rad <= 0) return p.moveTo({r.x, r.y}).lineTo({r.x + r.w, r.y}).lineTo({r.x + r.w, r.y + r.h}).lineTo({r.x, r.y + r.h}).close();
  p.moveTo({r.x + rad, r.y});
  p.arc({r.x + r.w - rad, r.y + rad}, rad, -PI / 2, 0).arc({r.x + r.w - rad, r.y + r.h - rad}, rad, 0, PI / 2);
  p.arc({r.x + rad, r.y + r.h - rad}, rad, PI / 2, PI).arc({r.x + rad, r.y + rad}, rad, PI, PI * 1.5f);
  return p.close();
}
Path Path::circle(vec2 c, float r) { Path p; return p.arc(c, r, 0, TAU).close(); }
Path Path::ellipse(vec2 c, float rx, float ry) { return circle({0, 0}, 1).transformed({rx, 0, 0, ry, c.x, c.y}); }
Path Path::line(vec2 a, vec2 b) { Path p; return p.moveTo(a).lineTo(b); }
Path Path::polyline(const std::vector<vec2>& v, bool closed) {
  Path p;
  for (size_t i = 0; i < v.size(); i++) i ? p.lineTo(v[i]) : p.moveTo(v[i]);
  if (closed) p.close();
  return p;
}
Path Path::smooth(const std::vector<vec2>& v, bool closed) {
  Path p;
  int n = int(v.size());
  if (n < 3) return polyline(v, closed);
  auto at = [&](int i) { return closed ? v[(i % n + n) % n] : v[std::max(0, std::min(n - 1, i))]; };
  p.moveTo(v[0]);
  for (int i = 0; i < (closed ? n : n - 1); i++) p.cubicTo(at(i) + (at(i + 1) - at(i - 1)) / 6.f, at(i + 1) - (at(i + 2) - at(i)) / 6.f, at(i + 1));
  if (closed) p.close();
  return p;
}
Path Path::star(vec2 c, int n, float ro, float ri, float rot) {
  std::vector<vec2> v;
  for (int i = 0; i < n * 2; i++) v.push_back(c + polar(rot + PI * i / n, i & 1 ? ri : ro));
  return polyline(v, true);
}

// ---- morphing -----------------------------------------------------------------------------
static std::vector<vec2> resample(const Path::Contour& c, int n) {
  std::vector<vec2> p = c.p, o;
  if (c.closed && !p.empty()) p.push_back(p[0]);
  float len = 0;
  for (size_t i = 1; i < p.size(); i++) len += kinora::length(p[i] - p[i - 1]);
  size_t seg = 1;
  float at = 0;
  for (int k = 0; k < n; k++) {
    float want = len * k / (c.closed ? n : n - 1);
    while (seg + 1 < p.size() && at + kinora::length(p[seg] - p[seg - 1]) < want) { at += kinora::length(p[seg] - p[seg - 1]); seg++; }
    if (p.size() < 2) { o.push_back(p.empty() ? vec2() : p[0]); continue; }
    float l = kinora::length(p[seg] - p[seg - 1]);
    o.push_back(p[seg - 1] + (p[seg] - p[seg - 1]) * (l > 0 ? clamp01((want - at) / l) : 0.f));
  }
  return o;
}
Path mix(const Path& a, const Path& b, float t) {
  if (t <= 0) return a;
  if (t >= 1) return b;
  float size = std::max({a.bounds().w, a.bounds().h, b.bounds().w, b.bounds().h, 1e-4f});
  auto A = a.flatten({}, size * .0005f), B = b.flatten({}, size * .0005f);
  Path out;
  auto mid = [](const std::vector<vec2>& p) { vec2 s; for (auto v : p) s += v; return p.empty() ? s : s / float(p.size()); };
  auto area = [](const std::vector<vec2>& p) { float s = 0; for (size_t i = 0; i < p.size(); i++) s += cross(p[i], p[(i + 1) % p.size()]); return s; };
  for (size_t i = 0; i < std::max(A.size(), B.size()); i++) {
    // A contour without a partner grows out of, or shrinks into, a point.
    Path::Contour ca = i < A.size() ? A[i] : Path::Contour{}, cb = i < B.size() ? B[i] : Path::Contour{};
    if (ca.p.empty()) { ca.p.assign(1, mid(cb.p)); ca.closed = cb.closed; }
    if (cb.p.empty()) { cb.p.assign(1, mid(ca.p)); cb.closed = ca.closed; }
    const int n = 240;
    bool closed = ca.closed || cb.closed;
    ca.closed = cb.closed = closed;
    auto p = resample(ca, n), q = resample(cb, n);
    if (closed && ca.p.size() > 2 && cb.p.size() > 2) {
      if ((area(p) < 0) != (area(q) < 0)) std::reverse(q.begin(), q.end());
      vec2 cp = mid(p), cq = mid(q);
      int best = 0;
      float bd = 1e30f;
      for (int s = 0; s < n; s += 2) { float d = 0; for (int k = 0; k < n; k += 8) { vec2 e = (p[k] - cp) - (q[(k + s) % n] - cq); d += dot(e, e); } if (d < bd) { bd = d; best = s; } }
      std::rotate(q.begin(), q.begin() + best, q.end());
    }
    for (int k = 0; k < n; k++) { vec2 v = p[k] * (1 - t) + q[k] * t; k ? out.lineTo(v) : out.moveTo(v); }
    if (closed) out.close();
  }
  return out;
}

Path Path::svg(const std::string& d) {
  Path p;
  const char* s = d.c_str();
  char cmd = 0, prev = 0;
  vec2 cur, start, ctrl;
  auto skip = [&] { while (*s == ' ' || *s == ',' || *s == '\n' || *s == '\t' || *s == '\r') s++; };
  auto num = [&] { skip(); char* e; float v = std::strtof(s, &e); if (e == s) { if (*s) s++; return 0.f; } s = e; return v; };
  auto flag = [&] { skip(); bool f = *s == '1'; if (*s) s++; return f; };
  for (;;) {
    skip();
    if (!*s) break;
    if (std::isalpha((unsigned char)*s)) cmd = *s++;
    else if (!cmd) break;
    bool rel = std::islower((unsigned char)cmd);
    char C = char(std::toupper((unsigned char)cmd));
    vec2 o = rel ? cur : vec2();
    auto pt = [&] { float x = num(), y = num(); return o + vec2(x, y); };
    if (C == 'M') { cur = start = pt(); p.moveTo(cur); cmd = rel ? 'l' : 'L'; }
    else if (C == 'L') { cur = pt(); p.lineTo(cur); }
    else if (C == 'H') { cur.x = o.x + num(); p.lineTo(cur); }
    else if (C == 'V') { cur.y = o.y + num(); p.lineTo(cur); }
    else if (C == 'C') { vec2 a = pt(), b = pt(), e = pt(); p.cubicTo(a, b, e); ctrl = b; cur = e; }
    else if (C == 'S') { vec2 a = prev == 'C' || prev == 'S' ? cur * 2.f - ctrl : cur, b = pt(), e = pt(); p.cubicTo(a, b, e); ctrl = b; cur = e; }
    else if (C == 'Q') { vec2 a = pt(), e = pt(); p.quadTo(a, e); ctrl = a; cur = e; }
    else if (C == 'T') { vec2 a = prev == 'Q' || prev == 'T' ? cur * 2.f - ctrl : cur, e = pt(); p.quadTo(a, e); ctrl = a; cur = e; }
    else if (C == 'A') {
      float rx = std::fabs(num()), ry = std::fabs(num()), phi = rad(num());
      bool large = flag(), sweep = flag();
      vec2 e = pt();
      if (rx < 1e-6f || ry < 1e-6f) { p.lineTo(e); cur = e; }
      else if (kinora::length(e - cur) > 1e-6f) {
        float cs = std::cos(phi), sn = std::sin(phi);
        vec2 h = (cur - e) * .5f, q(cs * h.x + sn * h.y, -sn * h.x + cs * h.y);
        float L = q.x * q.x / (rx * rx) + q.y * q.y / (ry * ry);
        if (L > 1) { rx *= std::sqrt(L); ry *= std::sqrt(L); }
        float a = rx * rx * q.y * q.y + ry * ry * q.x * q.x, k = std::sqrt(std::max(0.f, (rx * rx * ry * ry - a) / a)) * (large == sweep ? -1 : 1);
        vec2 cp(k * rx * q.y / ry, -k * ry * q.x / rx), c(cs * cp.x - sn * cp.y + (cur.x + e.x) / 2, sn * cp.x + cs * cp.y + (cur.y + e.y) / 2);
        float a0 = std::atan2((q.y - cp.y) / ry, (q.x - cp.x) / rx), a1 = std::atan2((-q.y - cp.y) / ry, (-q.x - cp.x) / rx);
        if (sweep && a1 < a0) a1 += TAU;
        if (!sweep && a1 > a0) a1 -= TAU;
        int n = std::max(1, int(std::ceil(std::fabs(a1 - a0) / (PI / 2) - 1e-4f)));
        float da = (a1 - a0) / n, kk = 4 / 3.f * std::tan(da / 4);
        mat3x2 m{cs * rx, sn * rx, -sn * ry, cs * ry, c.x, c.y};
        for (int i = 0; i < n; i++) {
          float u = a0 + da * i, v = u + da;
          p.cubicTo(m * (polar(u, 1) + vec2(-std::sin(u), std::cos(u)) * kk), m * (polar(v, 1) - vec2(-std::sin(v), std::cos(v)) * kk), i == n - 1 ? e : m * polar(v, 1));
        }
        cur = e;
      }
    } else if (C == 'Z') { p.close(); cur = start; cmd = 0; }
    else break;
    prev = C;
  }
  return p;
}

}  // namespace kinora
