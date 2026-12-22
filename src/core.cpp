#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include "kinora/anim.h"
#include "kinora/parallel.h"

namespace kinora {

// ---- thread pool --------------------------------------------------------------------------
namespace {
struct Job {
  std::atomic<int> next{0}, left{0};
  int n = 0, chunk = 1;
  const std::function<void(int, int)>* fn = nullptr;
};
struct Pool {
  std::vector<std::thread> th;
  std::mutex m, submit;
  std::condition_variable wake, done;
  std::shared_ptr<Job> job;
  uint64_t gen = 0;
  bool stop = false;
  int count = 1;
  void start(int n) {
    halt();
    count = std::max(1, n);
    stop = false;
    for (int i = 1; i < count; i++) th.emplace_back([this] { loop(); });
  }
  void halt() {
    { std::lock_guard<std::mutex> l(m); stop = true; }
    wake.notify_all();
    for (auto& t : th) t.join();
    th.clear();
  }
  ~Pool() { halt(); }
  void work(Job& j);
  void loop();
};
thread_local bool inWorker = false;
void Pool::work(Job& j) {
  bool was = inWorker;
  inWorker = true;
  for (;;) {
    int b = j.next.fetch_add(j.chunk);
    if (b >= j.n) break;
    int e = std::min(j.n, b + j.chunk);
    (*j.fn)(b, e);
    if (j.left.fetch_sub(e - b) == e - b) { std::lock_guard<std::mutex> l(m); done.notify_all(); }
  }
  inWorker = was;
}
void Pool::loop() {
  uint64_t seen = 0;
  for (;;) {
    std::shared_ptr<Job> j;
    {
      std::unique_lock<std::mutex> l(m);
      wake.wait(l, [&] { return stop || gen != seen; });
      if (stop) return;
      seen = gen;
      j = job;
    }
    if (j) work(*j);
  }
}
Pool& pool() {
  static Pool p;
  static bool init = (p.start(int(std::max(1u, std::thread::hardware_concurrency()))), true);
  (void)init;
  return p;
}
}  // namespace

void setThreads(int n) { pool().start(n); }
int threadCount() { return pool().count; }

void parallelFor(int n, int chunk, const std::function<void(int, int)>& fn) {
  if (n <= 0) return;
  chunk = std::max(1, chunk);
  Pool& p = pool();
  if (inWorker || p.count == 1 || n <= chunk) { fn(0, n); return; }
  std::lock_guard<std::mutex> one(p.submit);
  auto j = std::make_shared<Job>();
  j->n = n; j->chunk = chunk; j->fn = &fn; j->left = n;
  { std::lock_guard<std::mutex> l(p.m); p.job = j; p.gen++; }
  p.wake.notify_all();
  p.work(*j);
  std::unique_lock<std::mutex> l(p.m);
  p.done.wait(l, [&] { return j->left.load() == 0; });
  p.job.reset();
}

float Ease::operator()(float t) const {
  if (kind == Fn) return fn ? fn(t) : t;
  if (kind == Steps) return std::min(1.f, std::floor(t * x1 + 1e-5f) / x1);
  if (t <= 0) return 0;
  if (t >= 1) return 1;
  auto c = [](float a, float b, float u) { float v = 1 - u; return 3 * v * v * u * a + 3 * v * u * u * b + u * u * u; };
  float lo = 0, hi = 1, u = t;
  for (int i = 0; i < 22; i++) { if (c(x1, x2, u) < t) lo = u; else hi = u; u = (lo + hi) * .5f; }
  return c(y1, y2, u);
}

// ---- noise --------------------------------------------------------------------------------
static float grad(int x, int y, int z, float fx, float fy, float fz) {
  uint32_t h = hash32(uint32_t(x) * 73856093U ^ uint32_t(y) * 19349663U ^ uint32_t(z) * 83492791U) & 15;
  float u = h < 8 ? fx : fy, v = h < 4 ? fy : (h == 12 || h == 14 ? fx : fz);
  return ((h & 1) ? -u : u) + ((h & 2) ? -v : v);
}
float noise(float x, float y, float z) {
  int X = int(std::floor(x)), Y = int(std::floor(y)), Z = int(std::floor(z));
  x -= X; y -= Y; z -= Z;
  auto f = [](float t) { return t * t * t * (t * (t * 6 - 15) + 10); };
  float u = f(x), v = f(y), w = f(z);
  auto l = [](float a, float b, float t) { return a + (b - a) * t; };
  return l(l(l(grad(X, Y, Z, x, y, z), grad(X + 1, Y, Z, x - 1, y, z), u), l(grad(X, Y + 1, Z, x, y - 1, z), grad(X + 1, Y + 1, Z, x - 1, y - 1, z), u), v),
           l(l(grad(X, Y, Z + 1, x, y, z - 1), grad(X + 1, Y, Z + 1, x - 1, y, z - 1), u),
             l(grad(X, Y + 1, Z + 1, x, y - 1, z - 1), grad(X + 1, Y + 1, Z + 1, x - 1, y - 1, z - 1), u), v), w);
}
float fbm(vec3 p, int oct, float gain) {
  float s = 0, a = 1, n = 0;
  for (int i = 0; i < oct; i++) { s += a * noise(p); n += a; a *= gain; p = p * 2.03f + vec3(17.1f, 3.7f, 9.2f); }
  return s / n;
}

// ---- colour -------------------------------------------------------------------------------
float toLinear(float s) { return s <= .04045f ? s / 12.92f : std::pow((s + .055f) / 1.055f, 2.4f); }
float toSrgb(float l) { return l <= .0031308f ? std::max(l, 0.f) * 12.92f : 1.055f * std::pow(l, 1 / 2.4f) - .055f; }
Color::Color(const char* s) {
  if (*s == '#') s++;
  auto hx = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : 0; };
  size_t n = std::strlen(s);
  float v[4] = {1, 1, 1, 1};
  if (n == 3 || n == 4) for (size_t i = 0; i < n; i++) v[i] = hx(s[i]) * 17 / 255.f;
  else for (size_t i = 0; i + 1 < n && i < 8; i += 2) v[i / 2] = (hx(s[i]) * 16 + hx(s[i + 1])) / 255.f;
  r = v[0]; g = v[1]; b = v[2]; a = v[3];
}
vec3 Color::linear() const { return {toLinear(r), toLinear(g), toLinear(b)}; }
Color Color::fromLinear(vec3 v, float a) { return {clamp01(toSrgb(v.x)), clamp01(toSrgb(v.y)), clamp01(toSrgb(v.z)), a}; }
static vec3 toLab(vec3 c) {
  float l = std::cbrt(.4122214708f * c.x + .5363325363f * c.y + .0514459929f * c.z), m = std::cbrt(.2119034982f * c.x + .6806995451f * c.y + .1073969566f * c.z),
        s = std::cbrt(.0883024619f * c.x + .2817188376f * c.y + .6299787005f * c.z);
  return {.2104542553f * l + .7936177850f * m - .0040720468f * s, 1.9779984951f * l - 2.4285922050f * m + .4505937099f * s, .0259040371f * l + .7827717662f * m - .8086757660f * s};
}
static vec3 fromLab(vec3 c) {
  float l = c.x + .3963377774f * c.y + .2158037573f * c.z, m = c.x - .1055613458f * c.y - .0638541728f * c.z, s = c.x - .0894841775f * c.y - 1.2914855480f * c.z;
  l = l * l * l; m = m * m * m; s = s * s * s;
  return {4.0767416621f * l - 3.3077115913f * m + .2309699292f * s, -1.2684380046f * l + 2.6097574011f * m - .3413193965f * s, -.0041960863f * l - .7034186147f * m + 1.7076147010f * s};
}
Color Color::lighten(float k) const { vec3 l = toLab(linear()); l.x = clamp01(l.x + k); return fromLinear(fromLab(l), a); }
Color Color::oklch(float L, float C, float h, float a) { h = rad(h); return fromLinear(fromLab({L, C * std::cos(h), C * std::sin(h)}), a); }
Color Color::hsl(float h, float s, float l, float a) {
  auto f = [&](float n) { float k = std::fmod(n + h / 30.f + 120.f, 12.f); return l - s * std::min(l, 1 - l) * std::max(-1.f, std::min({k - 3, 9 - k, 1.f})); };
  return {f(0), f(8), f(4), a};
}
Color mix(Color a, Color b, float t) {
  t = clamp01(t);
  if (t <= 0) return a;
  if (t >= 1) return b;
  if (a.a <= 0) a = {b.r, b.g, b.b, a.a};
  if (b.a <= 0) b = {a.r, a.g, a.b, b.a};
  return Color::fromLinear(fromLab(mix(toLab(a.linear()), toLab(b.linear()), t)), a.a + (b.a - a.a) * t);
}
Color palette(const std::vector<Color>& s, float t) {
  if (s.empty()) return {};
  float x = clamp01(t) * (s.size() - 1);
  size_t i = std::min(size_t(x), s.size() - 1), j = std::min(i + 1, s.size() - 1);
  return mix(s[i], s[j], x - i);
}

// ---- strings ------------------------------------------------------------------------------
std::string number(double v, int dec, char group, char point) {
  bool neg = v < 0;
  double p = std::pow(10.0, dec);
  unsigned long long n = (unsigned long long)(std::fabs(v) * p + .5), ip = n / (unsigned long long)p, fp = n % (unsigned long long)p;
  std::string s = std::to_string(ip), o;
  for (size_t i = 0; i < s.size(); i++) { if (i && group && (s.size() - i) % 3 == 0) o += group; o += s[i]; }
  if (dec > 0) { std::string f = std::to_string(fp); o += point + std::string(dec - f.size(), '0') + f; }
  return (neg && n ? "-" : "") + o;
}
std::vector<uint32_t> decodeUtf8(const std::string& s) {
  std::vector<uint32_t> o;
  for (size_t i = 0; i < s.size();) {
    unsigned char c = s[i];
    int n = c < 0x80 ? 1 : c < 0xE0 ? 2 : c < 0xF0 ? 3 : 4;
    uint32_t v = n == 1 ? c : c & (0xFF >> (n + 1));
    for (int k = 1; k < n && i + k < s.size(); k++) v = v << 6 | (s[i + k] & 0x3F);
    o.push_back(v);
    i += n;
  }
  return o;
}
std::string firstChars(const std::string& s, int n) {
  size_t i = 0;
  while (i < s.size() && n > 0) { i++; while (i < s.size() && (s[i] & 0xC0) == 0x80) i++; n--; }
  return s.substr(0, i);
}

}  // namespace kinora
