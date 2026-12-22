#include "env.h"
#include <map>
#include <mutex>
#include <stdexcept>
#include "kinora/parallel.h"
#include "stb_image.h"

namespace kinora {

static vec2 octEncode(vec3 d) {
  float s = 1 / (std::fabs(d.x) + std::fabs(d.y) + std::fabs(d.z));
  float x = d.x * s, z = d.z * s;
  if (d.y < 0) { float a = (1 - std::fabs(z)) * (x >= 0 ? 1.f : -1.f), b = (1 - std::fabs(x)) * (z >= 0 ? 1.f : -1.f); x = a; z = b; }
  return {x * .5f + .5f, z * .5f + .5f};
}
static vec3 octDecode(float u, float v) {
  float x = u * 2 - 1, z = v * 2 - 1, y = 1 - std::fabs(x) - std::fabs(z);
  if (y < 0) { float a = (1 - std::fabs(z)) * (x >= 0 ? 1.f : -1.f), b = (1 - std::fabs(x)) * (z >= 0 ? 1.f : -1.f); x = a; z = b; }
  return {x, y, z};
}
static vec3 fetch(const std::vector<vec3>& m, int r, vec3 d) {
  vec2 q = octEncode(d);
  float x = clamp(q.x * r - .5f, 0, r - 1.001f), y = clamp(q.y * r - .5f, 0, r - 1.001f);
  int xi = int(x), yi = int(y);
  float fx = x - xi, fy = y - yi;
  const vec3* p = &m[size_t(yi) * r + xi];
  return (p[0] * (1 - fx) + p[1] * fx) * (1 - fy) + (p[r] * (1 - fx) + p[r + 1] * fx) * fy;
}
vec3 BakedEnv::specular(vec3 d, float r) const {
  int i = 0;
  while (i < L - 2 && r > rough[i + 1]) i++;
  float f = clamp01((r - rough[i]) / (rough[i + 1] - rough[i]));
  vec3 a = fetch(lv[i], res[i], d);
  return f <= .001f ? a : a * (1 - f) + fetch(lv[i + 1], res[i + 1], d) * f;
}
vec3 BakedEnv::irradiance(vec3 n) const { return fetch(irr, irrRes, n); }

std::shared_ptr<const BakedEnv> bakeEnv(const Env& e) {
  static std::map<std::vector<float>, std::shared_ptr<const BakedEnv>> cache;
  static std::mutex mu;
  std::vector<float> key{e.top.r, e.top.g, e.top.b, e.horizon.r, e.horizon.g, e.horizon.b, e.bottom.r, e.bottom.g, e.bottom.b, e.sky};
  for (auto& b : e.boxes) key.insert(key.end(), {b.dir.x, b.dir.y, b.dir.z, b.w, b.h, b.color.r, b.color.g, b.color.b, b.intensity, b.edge});
  for (char c : e.hdr) key.push_back(float(c));
  std::lock_guard<std::mutex> l(mu);
  auto& slot = cache[key];
  if (slot) return slot;
  auto out = std::make_shared<BakedEnv>();

  int hw = 0, hh = 0, hn = 0;
  float* hdr = nullptr;
  if (!e.hdr.empty()) {
    hdr = stbi_loadf(e.hdr.c_str(), &hw, &hh, &hn, 3);
    if (!hdr) { cache.erase(key); throw std::runtime_error("cannot read environment: " + e.hdr); }
  }
  vec3 top = e.top.linear() * e.sky, hor = e.horizon.linear() * e.sky, bot = e.bottom.linear() * e.sky;
  struct B { vec3 d, r, u, c; float w, h, e; };
  std::vector<B> boxes;
  for (auto& s : e.boxes) {
    vec3 d = normalize(s.dir), r = normalize(cross(std::fabs(d.y) > .98f ? vec3(0, 0, 1) : vec3(0, 1, 0), d));
    boxes.push_back({d, r, cross(d, r), s.color.linear() * s.intensity, s.w, s.h, std::max(s.edge, .01f)});
  }
  auto radiance = [&](vec3 d) {
    vec3 c;
    if (hdr) {
      int x = std::min(hw - 1, int((std::atan2(d.z, d.x) / TAU + .5f) * hw)), y = std::min(hh - 1, int(std::acos(clamp(d.y, -1, 1)) / PI * hh));
      const float* p = hdr + (size_t(y) * hw + x) * 3;
      c = vmin(vec3(p[0], p[1], p[2]), vec3(60));
    } else c = d.y > 0 ? mix(hor, top, std::pow(d.y, .6f)) : mix(hor, bot, std::pow(-d.y, .45f));
    for (auto& b : boxes) {
      float z = dot(d, b.d);
      if (z <= .02f) continue;
      float x = std::fabs(dot(d, b.r)) / z, y = std::fabs(dot(d, b.u)) / z;
      c += b.c * ((1 - smoothstep(b.w - b.e, b.w + b.e, x)) * (1 - smoothstep(b.h - b.e, b.h + b.e, y)));
    }
    return c;
  };
  const int R[BakedEnv::L] = {256, 128, 96, 48, 32, 32};
  const float Q[BakedEnv::L] = {0, .12f, .25f, .45f, .7f, 1};
  for (int i = 0; i < BakedEnv::L; i++) { out->res[i] = R[i]; out->rough[i] = Q[i]; out->lv[i].resize(size_t(R[i]) * R[i]); }
  parallelFor(256, 8, [&](int a, int b) {
    for (int y = a; y < b; y++) for (int x = 0; x < 256; x++) {
      vec3 s;  // 2x2 supersampled
      for (int k = 0; k < 4; k++) s += radiance(normalize(octDecode((x + .25f + .5f * (k & 1)) / 256, (y + .25f + .5f * (k >> 1)) / 256)));
      out->lv[0][size_t(y) * 256 + x] = s * .25f;
    }
  });
  if (hdr) stbi_image_free(hdr);

  // Sharp lobes: importance sampling. Wide lobes: full convolution of a small copy.
  for (int i = 1; i <= 2; i++) {
    int r = R[i];
    float al = Q[i] * Q[i];
    parallelFor(r, 4, [&](int a, int b) {
      for (int y = a; y < b; y++) for (int x = 0; x < r; x++) {
        vec3 n = normalize(octDecode((x + .5f) / r, (y + .5f) / r)), t = normalize(cross(std::fabs(n.y) < .9f ? vec3(0, 1, 0) : vec3(1, 0, 0), n)), bt = cross(n, t), s;
        float ws = 0;
        const int K = 96;
        for (int k = 0; k < K; k++) {
          float u = (k + .5f) / K, phi = k * 2.399963f, c = std::sqrt((1 - u) / (1 + (al * al - 1) * u)), sn = std::sqrt(std::max(0.f, 1 - c * c));
          vec3 h = t * (sn * std::cos(phi)) + bt * (sn * std::sin(phi)) + n * c, L = h * (2 * c) - n;
          float nl = dot(n, L);
          if (nl > 0) { s += fetch(out->lv[0], 256, L) * nl; ws += nl; }
        }
        out->lv[i][size_t(y) * r + x] = s / std::max(ws, 1e-6f);
      }
    });
  }
  const int S = 64;
  std::vector<vec3> sc(S * S), sd(S * S);
  std::vector<float> sw(S * S);
  for (int y = 0; y < S; y++) for (int x = 0; x < S; x++) {
    vec3 s, o = octDecode((x + .5f) / S, (y + .5f) / S);
    for (int j = 0; j < 4; j++) for (int k = 0; k < 4; k++) s += out->lv[0][size_t(y * 4 + j) * 256 + x * 4 + k];
    float len = length(o);
    sc[y * S + x] = s / 16.f; sd[y * S + x] = o / len; sw[y * S + x] = 1 / (len * len * len);
  }
  auto convolve = [&](std::vector<vec3>& dst, int r, float al, bool cosine) {
    parallelFor(r, 2, [&](int a, int b) {
      for (int y = a; y < b; y++) for (int x = 0; x < r; x++) {
        vec3 n = normalize(octDecode((x + .5f) / r, (y + .5f) / r)), s;
        float ws = 0, a2 = al * al;
        for (int i = 0; i < S * S; i++) {
          float nl = dot(n, sd[i]);
          if (nl <= 0) continue;
          float w = sw[i] * nl;
          if (!cosine) { float d = (1 + nl) * .5f * (a2 - 1) + 1; w *= a2 / (d * d); }
          s += sc[i] * w; ws += w;
        }
        dst[size_t(y) * r + x] = s / std::max(ws, 1e-9f);
      }
    });
  };
  for (int i = 3; i < BakedEnv::L; i++) convolve(out->lv[i], R[i], Q[i] * Q[i], false);
  out->irr.resize(32 * 32);
  convolve(out->irr, 32, 0, true);
  return slot = out;
}

Env Env::studio() {
  Env e;
  e.top = "#6b7480"; e.horizon = "#8d959e"; e.bottom = "#3c4046"; e.sky = .5f;
  e.boxes = {{{.2f, 1, .25f}, .9f, .55f, "#ffffff", 2.2f, .12f}, {{-1, .45f, .35f}, .32f, .9f, "#eaf2ff", 2.6f, .08f}, {{1, .3f, .5f}, .2f, .95f, "#fff1e0", 2.2f, .06f}, {{.1f, .35f, -1}, 1.1f, .18f, "#ffffff", 2, .06f}};
  return e;
}
Env Env::dark() {
  Env e;
  e.top = "#0b0d12"; e.horizon = "#14171e"; e.bottom = "#07080b"; e.sky = 1;
  e.boxes = {{{-1, .5f, -.25f}, .16f, 1.1f, "#dfe9ff", 9, .05f}, {{1, .35f, -.35f}, .13f, 1.1f, "#ffe9d2", 8, .05f}, {{0, 1, .15f}, .7f, .16f, "#ffffff", 6, .07f}};
  return e;
}
Env Env::sunset() {
  Env e;
  e.top = "#2b3a67"; e.horizon = "#ff9a5a"; e.bottom = "#3a2430"; e.sky = 1.1f;
  e.boxes = {{{.9f, .16f, -.4f}, .16f, .16f, "#ffd9a0", 45, .06f}, {{.9f, .2f, -.4f}, .7f, .3f, "#ff7a3c", 2.5f, .3f}};
  return e;
}
Env Env::daylight() {
  Env e;
  e.top = "#5b93d6"; e.horizon = "#dcecf7"; e.bottom = "#8a8578"; e.sky = 1.2f;
  e.boxes = {{{.5f, .8f, .4f}, .1f, .1f, "#fff4dc", 90, .05f}};
  return e;
}
Env Env::neon(Color a, Color b) {
  Env e;
  e.top = "#0a0914"; e.horizon = "#141024"; e.bottom = "#050409"; e.sky = 1;
  e.boxes = {{{-1, .25f, .1f}, .22f, 1.2f, a, 9, .08f}, {{1, .3f, 0}, .22f, 1.2f, b, 11, .08f}, {{0, 1, -.3f}, .9f, .1f, mix(a, b, .5f), 4, .06f}, {{0, .2f, 1}, .5f, .08f, "#ffffff", 1.2f, .06f}};
  return e;
}
Env Env::flat(Color c, float s) { Env e; e.top = e.horizon = e.bottom = c; e.sky = s; return e; }

}  // namespace kinora
