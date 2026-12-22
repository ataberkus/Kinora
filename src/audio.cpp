#include "kinora/audio.h"
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include "kinora/math.h"
#include "process.h"

namespace kinora {

// ---- editing ------------------------------------------------------------------------------
Sound& Sound::gain(float k) { for (auto& v : l) v *= k; for (auto& v : r) v *= k; return *this; }
Sound& Sound::pan(float p) { p = clamp(p, -1, 1); float a = std::sqrt(.5f * (1 - p)) * 1.4142f, b = std::sqrt(.5f * (1 + p)) * 1.4142f; for (auto& v : l) v *= a; for (auto& v : r) v *= b; return *this; }
Sound& Sound::fadeIn(double s) { size_t n = std::min(l.size(), size_t(s * RATE)); for (size_t i = 0; i < n; i++) { float k = float(i) / n; l[i] *= k; r[i] *= k; } return *this; }
Sound& Sound::fadeOut(double s) { size_t n = std::min(l.size(), size_t(s * RATE)), b = l.size() - n; for (size_t i = 0; i < n; i++) { float k = 1 - float(i) / n; k *= k; l[b + i] *= k; r[b + i] *= k; } return *this; }
// State-variable filter, stable while its cutoff moves.
struct Svf {
  float a = 0, b = 0, lp = 0, bp = 0, hp = 0;
  void run(float x, float hz, float q) {
    float g = std::tan(PI * clamp(hz, 10, RATE * .45f) / RATE), k = 1 / std::max(.05f, q), d = 1 / (1 + g * (g + k));
    hp = (x - (g + k) * a - b) * d; bp = g * hp + a; a = g * hp + bp; lp = g * bp + b; b = g * bp + lp;
  }
};
Sound& Sound::lowpass(float hz, float q) { Svf a, b; for (size_t i = 0; i < l.size(); i++) { a.run(l[i], hz, q); l[i] = a.lp; b.run(r[i], hz, q); r[i] = b.lp; } return *this; }
Sound& Sound::highpass(float hz, float q) { Svf a, b; for (size_t i = 0; i < l.size(); i++) { a.run(l[i], hz, q); l[i] = a.hp; b.run(r[i], hz, q); r[i] = b.hp; } return *this; }
Sound& Sound::drive(float k) { float n = 1 / std::tanh(1 + k); for (auto& v : l) v = std::tanh(v * (1 + k)) * n; for (auto& v : r) v = std::tanh(v * (1 + k)) * n; return *this; }
Sound& Sound::trim(double from, double len) {
  size_t a = std::min(l.size(), size_t(std::max(0.0, from) * RATE)), b = std::min(l.size(), a + size_t(std::max(0.0, len) * RATE));
  l = std::vector<float>(l.begin() + a, l.begin() + b); r = std::vector<float>(r.begin() + a, r.begin() + b);
  return *this;
}
Sound& Sound::speed(float k) {
  if (k <= 0 || l.empty()) return *this;
  Sound o(duration() / k);
  for (size_t i = 0; i < o.l.size(); i++) {
    double x = i * double(k);
    size_t j = std::min(size_t(x), l.size() - 1), q = std::min(j + 1, l.size() - 1);
    float f = float(x - j);
    o.l[i] = l[j] + (l[q] - l[j]) * f; o.r[i] = r[j] + (r[q] - r[j]) * f;
  }
  return *this = o;
}
Sound& Sound::mix(const Sound& s, double at, float g, float p) {
  if (at < 0) { Sound t = s; t.trim(-at, s.duration()); return mix(t, 0, g, p); }
  size_t o = size_t(at * RATE);
  if (l.size() < o + s.l.size()) { l.resize(o + s.l.size()); r.resize(o + s.l.size()); }
  p = clamp(p, -1, 1);
  float a = g * std::sqrt(.5f * (1 - p)) * 1.4142f, b = g * std::sqrt(.5f * (1 + p)) * 1.4142f;
  for (size_t i = 0; i < s.l.size(); i++) { l[o + i] += s.l[i] * a; r[o + i] += s.r[i] * b; }
  return *this;
}
Sound& Sound::echo(double time, float fb, float mx) {
  size_t d = std::max<size_t>(1, size_t(time * RATE)), tail = d * size_t(std::ceil(std::log(.02f) / std::log(clamp(fb, .05f, .9f))));
  std::vector<float> a(d), b(d);
  l.resize(l.size() + tail); r.resize(r.size() + tail);
  for (size_t i = 0; i < l.size(); i++) {  // ping-pong
    size_t k = i % d;
    float x = a[k], y = b[k];
    a[k] = l[i] + y * fb; b[k] = r[i] * .3f + x * fb;
    l[i] += x * mx; r[i] += y * mx;
  }
  return *this;
}
Sound& Sound::reverb(float mx, float size) {
  static const int C[8] = {1214, 1293, 1390, 1476, 1548, 1623, 1695, 1760}, A[4] = {605, 480, 371, 245};
  size_t n = l.size() + size_t(RATE * (1 + 2.5 * size));
  l.resize(n); r.resize(n);
  float fb = .72f + .24f * clamp01(size);
  auto run = [&](std::vector<float>& out, int spread) {
    std::vector<float> w(n, 0.f);
    for (int c : C) {
      std::vector<float> d(c + spread);
      float lp = 0;
      size_t k = 0;
      for (size_t i = 0; i < n; i++) { float x = d[k]; lp = x * .72f + lp * .28f; d[k] = (l[i] + r[i]) * .5f + lp * fb; k = k + 1 == d.size() ? 0 : k + 1; w[i] += x * .11f; }
    }
    for (int c : A) {
      std::vector<float> d(c + spread);
      size_t k = 0;
      for (size_t i = 0; i < n; i++) { float x = d[k], y = w[i]; d[k] = y + x * .5f; w[i] = x - y * .5f; k = k + 1 == d.size() ? 0 : k + 1; }
    }
    out = std::move(w);
  };
  std::vector<float> wl, wr;
  run(wl, 0); run(wr, 23);
  for (size_t i = 0; i < n; i++) { l[i] = l[i] * (1 - mx * .5f) + wl[i] * mx; r[i] = r[i] * (1 - mx * .5f) + wr[i] * mx; }
  return *this;
}

// ---- pitch --------------------------------------------------------------------------------
static const int SEMI[7] = {9, 11, 0, 2, 4, 5, 7};
float note(const std::string& s) {
  if (s.empty()) return 0;
  int c = std::toupper((unsigned char)s[0]);
  if (c < 'A' || c > 'G') return 0;
  int n = SEMI[c - 'A'];
  size_t i = 1;
  for (; i < s.size() && (s[i] == '#' || s[i] == 'b'); i++) n += s[i] == '#' ? 1 : -1;
  int oct = i < s.size() ? std::atoi(s.c_str() + i) : 4;
  return 440.f * std::pow(2.f, (n - 9) / 12.f + (oct - 4));
}
std::vector<float> chord(const std::string& s, int oct) {
  size_t i = 1;
  while (i < s.size() && (s[i] == '#' || s[i] == 'b')) i++;
  float root = note(s.substr(0, i) + std::to_string(oct));
  std::string q = s.substr(i);
  std::vector<int> v{0, 4, 7};
  bool minor = !q.empty() && q[0] == 'm' && q.substr(0, 3) != "maj";
  if (minor) { v[1] = 3; q = q.substr(1); }
  if (q == "7") v.push_back(10);
  else if (q == "maj7") v.push_back(11);
  else if (q == "9") { v.push_back(10); v.push_back(14); }
  else if (q == "maj9") { v.push_back(11); v.push_back(14); }
  else if (q == "add9") v.push_back(14);
  else if (q == "6") v.push_back(9);
  else if (q == "sus4") v[1] = 5;
  else if (q == "sus2") v[1] = 2;
  else if (q == "dim") { v[1] = 3; v[2] = 6; }
  std::vector<float> o;
  for (int k : v) o.push_back(root * std::pow(2.f, k / 12.f));
  return o;
}

// ---- synthesis ----------------------------------------------------------------------------
static float blep(float t, float dt) {  // softens the jump of saw and square waves
  if (t < dt) { t /= dt; return t + t - t * t - 1; }
  if (t > 1 - dt) { t = (t - 1) / dt; return t * t + t + t + 1; }
  return 0;
}
static float osc(Wave w, float ph, float dt, Rng& g) {
  switch (w) {
    case Wave::Sine: return std::sin(ph * TAU);
    case Wave::Triangle: return 4 * std::fabs(ph - .5f) - 1;
    case Wave::Saw: return 2 * ph - 1 - blep(ph, dt);
    case Wave::Square: return (ph < .5f ? 1.f : -1.f) + blep(ph, dt) - blep(fract(ph + .5f), dt);
    case Wave::Noise: return g.next() * 2 - 1;
  }
  return 0;
}
Sound tone(float hz, double sec, const Patch& p, float vel) {
  Sound s(sec + p.release);
  Rng g(uint32_t(hz * 13) + 7);
  int n = std::max(1, p.voices);
  std::vector<float> ph(n), dt(n), pn(n);
  for (int i = 0; i < n; i++) {
    float o = n > 1 ? float(i) / (n - 1) * 2 - 1 : 0;
    ph[i] = g.next(); dt[i] = hz * std::pow(2.f, o * p.detune / 1200) / RATE; pn[i] = o * .7f;
  }
  Svf fl, fr;
  float sp = 0, k = vel / std::sqrt(float(n));
  for (size_t i = 0; i < s.l.size(); i++) {
    float t = float(i) / RATE, e;
    if (t < p.attack) e = t / std::max(p.attack, 1e-4f);
    else e = p.sustain + (1 - p.sustain) * std::exp(-(t - p.attack) / std::max(p.decay, 1e-3f) * 2.5f);
    if (t > sec) e *= std::exp(-(t - float(sec)) / std::max(p.release, 1e-3f) * 5) * clamp01((float(sec) + p.release - t) * 200);
    float a = 0, b = 0, vib = p.vibrato > 0 ? 1 + p.vibrato * .006f * std::sin(t * 5.3f * TAU) * clamp01(t * 2) : 1;
    for (int v = 0; v < n; v++) {
      float x = osc(p.wave, ph[v], dt[v], g);
      ph[v] = fract(ph[v] + dt[v] * vib);
      a += x * (1 - std::max(0.f, pn[v])); b += x * (1 + std::min(0.f, pn[v]));
    }
    sp = fract(sp + hz * .5f / RATE);
    float su = p.sub * std::sin(sp * TAU) * std::sqrt(float(n)), c = p.cutoff + p.cutoffEnv * e * e;
    fl.run(a + su, c, .8f); fr.run(b + su, c, .8f);
    s.l[i] = fl.lp * e * k; s.r[i] = fr.lp * e * k;
  }
  return s;
}
Sound pluck(float hz, double sec, float bright) {
  Sound s(sec);
  size_t n = std::max<size_t>(2, size_t(RATE / hz));
  std::vector<float> d(n);
  Rng g(uint32_t(hz * 31));
  float lp = 0;
  for (auto& v : d) { lp += ((g.next() * 2 - 1) - lp) * (.25f + .7f * bright); v = lp; }
  float last = 0;
  size_t k = 0;
  for (size_t i = 0; i < s.l.size(); i++) {
    float x = d[k];
    d[k] = (x * (.5f + .3f * bright) + last * (.5f - .3f * bright)) * .9965f;
    last = x; k = k + 1 == n ? 0 : k + 1;
    s.l[i] = x * .7f; s.r[i] = x * .7f;
  }
  return s.fadeOut(std::min(.2, sec * .4));
}
Sound bell(float hz, double sec) {
  Sound s(sec);
  static const float R[5] = {1, 2.76f, 5.4f, 8.93f, 2.0f}, A[5] = {1, .5f, .25f, .12f, .4f};
  for (size_t i = 0; i < s.l.size(); i++) {
    float t = float(i) / RATE, x = 0;
    for (int k = 0; k < 5; k++) if (hz * R[k] < 18000) x += A[k] * std::sin(TAU * hz * R[k] * t) * std::exp(-t * (1.6f + R[k] * 1.1f));
    s.l[i] = s.r[i] = x * .25f * std::min(1.f, t * 800);
  }
  return s.fadeOut(std::min(.3, sec * .3));
}
namespace drum {
Sound kick() {
  Sound s(.42);
  float ph = 0;
  for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE; ph += (46 + 150 * std::exp(-t * 32)) / RATE; s.l[i] = s.r[i] = std::tanh(std::sin(ph * TAU) * std::exp(-t * 8.5f) * 1.6f + (t < .004f ? .3f : 0)) * .9f; }
  return s.fadeOut(.05);
}
static Sound noiseHit(double sec, float hz, float q, float decay, uint32_t seed) {
  Sound s(sec);
  Rng g(seed);
  Svf a, b;
  for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE, e = std::exp(-t * decay); a.run(g.next() * 2 - 1, hz, q); b.run(g.next() * 2 - 1, hz, q); s.l[i] = a.bp * e; s.r[i] = b.bp * e; }
  return s;
}
Sound snare() {
  Sound s = noiseHit(.26, 2600, .6f, 17, 5);
  for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE, x = std::sin(TAU * (185 + 60 * std::exp(-t * 50)) * t) * std::exp(-t * 22) * .55f; s.l[i] = s.l[i] * .8f + x; s.r[i] = s.r[i] * .8f + x; }
  return s.fadeOut(.03);
}
Sound clap() { Sound s(.3), h = noiseHit(.03, 1500, 1.1f, 120, 9), t = noiseHit(.24, 1400, 1, 20, 11); for (double d : {0.0, .011, .023}) s.mix(h, d, 1.1f); s.mix(t, .032, 1); return s.trim(0, .3).fadeOut(.03); }
Sound hat(bool open) { return noiseHit(open ? .3 : .07, 9500, .8f, open ? 13.f : 60.f, 3).highpass(7000).gain(.6f).fadeOut(.01); }
Sound rim() { Sound s(.05); for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE; s.l[i] = s.r[i] = (std::sin(TAU * 1700 * t) + .6f * std::sin(TAU * 2500 * t)) * std::exp(-t * 130) * .4f; } return s; }
}  // namespace drum
namespace sfx {
Sound whoosh(double sec, float bright) {
  Sound s(sec);
  Rng g(77);
  Svf a, b;
  for (size_t i = 0; i < s.l.size(); i++) {
    float u = float(i) / s.l.size(), e = u < .6f ? std::pow(u / .6f, 2.4f) : std::pow((1 - u) / .4f, 1.7f), hz = 250 + (900 + 5200 * bright) * e;
    a.run(g.next() * 2 - 1, hz, 1.3f); b.run(g.next() * 2 - 1, hz * 1.06f, 1.3f);
    s.l[i] = a.bp * e * .8f * (1.25f - u * .5f); s.r[i] = b.bp * e * .8f * (.75f + u * .5f);
  }
  return s;
}
Sound impact(float size) {
  Sound s(1.1 + size * .8);
  Rng g(41);
  Svf f;
  float ph = 0;
  for (size_t i = 0; i < s.l.size(); i++) {
    float t = float(i) / RATE;
    ph += (30 + 75 * std::exp(-t * 9)) / RATE;
    f.run(g.next() * 2 - 1, 220 + 2600 * std::exp(-t * 14), .7f);
    s.l[i] = s.r[i] = std::tanh(std::sin(ph * TAU) * std::exp(-t * (3.4f / size)) * 1.5f + f.lp * std::exp(-t * 7) * .8f) * .85f;
  }
  return s.reverb(.22f, .6f).fadeOut(.5);
}
Sound riser(double sec) {
  Sound s(sec);
  Rng g(19);
  Svf a, b;
  float ph = 0;
  for (size_t i = 0; i < s.l.size(); i++) {
    float u = float(i) / s.l.size(), e = u * u;
    ph = fract(ph + (110 * std::pow(2.f, u * 2.2f)) / RATE);
    a.run((g.next() * 2 - 1) * .8f + (2 * ph - 1) * .22f, 300 + 7000 * e, 1.6f); b.run((g.next() * 2 - 1) * .8f + (2 * ph - 1) * .22f, 320 + 7000 * e, 1.6f);
    s.l[i] = a.bp * e * .6f; s.r[i] = b.bp * e * .6f;
  }
  return s.fadeOut(.03);
}
Sound pop(float k) { Sound s(.12); float ph = 0; for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE; ph += k * (320 + 900 * (1 - std::exp(-t * 45))) / RATE; s.l[i] = s.r[i] = std::sin(ph * TAU) * std::exp(-t * 38) * std::min(1.f, t * 900) * .6f; } return s; }
Sound tick() { Sound s(.03); for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE; s.l[i] = s.r[i] = std::sin(TAU * 3100 * t) * std::exp(-t * 260) * .35f; } return s; }
Sound click() { Sound s(.05); Rng g(3); for (size_t i = 0; i < s.l.size(); i++) { float t = float(i) / RATE; s.l[i] = s.r[i] = ((g.next() * 2 - 1) * std::exp(-t * 700) + std::sin(TAU * 1300 * t) * std::exp(-t * 190) * .5f) * .5f; } return s; }
Sound shimmer(double sec) { static const int ST[8] = {0, 2, 4, 7, 9, 12, 14, 16}; Sound s(sec); Rng g(8); for (int i = 0; i < 16; i++) s.mix(bell(note("C6") * std::pow(2.f, ST[g.pick(8)] / 12.f), 1.2), g.next() * sec * .6, .12f, g.range(-.8f, .8f)); return s.reverb(.5f, .9f).trim(0, sec + 1.2).fadeOut(1); }
Sound glitch(double sec, unsigned seed) {
  Sound s(sec);
  Rng g(seed);
  size_t i = 0;
  while (i < s.l.size()) { size_t n = size_t(RATE * g.range(.008f, .045f)); float hz = g.range(120, 4000), a = g.next() < .3f ? 0 : g.range(.15f, .4f); bool nz = g.next() < .4f; for (size_t k = 0; k < n && i < s.l.size(); k++, i++) s.l[i] = s.r[i] = a * (nz ? g.next() * 2 - 1 : (fract(k * hz / RATE) < .5f ? 1.f : -1.f)); }
  return s.lowpass(7000);
}
Sound typing(int n, double per, unsigned seed) { Sound s(n / per + .1), k = click(); Rng g(seed); for (int i = 0; i < n; i++) { Sound c = k; s.mix(c.speed(g.range(.85f, 1.2f)), i / per, g.range(.35f, .7f), g.range(-.15f, .15f)); } return s; }
}  // namespace sfx

// ---- backing tracks -----------------------------------------------------------------------
Sound music(double sec, Mood mood, double bpm, double lift, unsigned seed) {
  struct Set { std::vector<const char*> prog; const char* scale[5]; bool drums, four; float pad, arp, bass; };
  static const Set S[5] = {
      {{"Cmaj7", "Am9", "Fmaj7", "G6"}, {"C5", "D5", "E5", "G5", "A5"}, false, false, .9f, .5f, .4f},
      {{"C", "G", "Am7", "Fmaj7"}, {"C5", "D5", "E5", "G5", "A5"}, true, true, .7f, .65f, .7f},
      {{"Am", "F", "C", "G"}, {"A4", "C5", "D5", "E5", "G5"}, true, true, .5f, .8f, .95f},
      {{"Am", "Fmaj7", "Dm", "Em"}, {"A4", "C5", "D5", "E5", "G5"}, true, false, .85f, .45f, .9f},
      {{"F", "Dm7", "Bbmaj7", "C"}, {"F5", "G5", "A5", "C6", "D6"}, true, false, .35f, .9f, .7f}};
  const Set& m = S[int(mood)];
  const double beat = 60 / bpm, bar = beat * 4;
  Rng g(seed * 101 + 3);
  Sound pad(sec), arp(sec), low(sec), dr(sec), out(sec);
  int bars = int(std::ceil(sec / bar));
  Patch P;
  P.attack = mood == Mood::Driving ? .15f : .5f; P.decay = 1; P.sustain = .8f; P.release = 1; P.cutoff = mood == Mood::Dark ? 700.f : 1300.f; P.detune = 14; P.voices = 5; P.vibrato = .5f;
  Patch B;
  B.wave = Wave::Saw; B.cutoff = 260; B.cutoffEnv = mood == Mood::Driving ? 900.f : 380.f; B.voices = 2; B.detune = 5; B.sub = .9f; B.attack = .004f; B.decay = .25f; B.sustain = .45f; B.release = .06f;
  int motif[8];
  for (int& k : motif) k = g.pick(5);
  for (int b = 0; b < bars; b++) {
    double t = b * bar;
    const char* name = m.prog[b % m.prog.size()];
    bool full = t >= lift - .01, last = b == bars - 1;
    auto ch = chord(name, 3);
    for (size_t k = 0; k < ch.size(); k++) pad.mix(tone(ch[k] * (k == 0 ? 1.f : (ch[k] > note("G4") ? .5f : 1.f)), std::min(bar * .98, sec - t), P, .16f), t);
    float root = ch[0] / 2;
    while (root > 80) root /= 2;
    for (int s = 0; s < 16; s++) {
      double at = t + s * beat / 4;
      if (at >= sec - .02 || (last && s > 0)) break;
      if (full || mood == Mood::Calm) {
        bool hit = mood == Mood::Driving ? s % 2 == 0 : mood == Mood::Playful ? (s == 0 || s == 6 || s == 10) : mood == Mood::Calm ? s == 0 : (s == 0 || s == 7 || s == 8 || s == 14);
        if (hit) low.mix(tone(root * (mood == Mood::Driving && s % 8 == 6 ? 2.f : 1.f), beat * (mood == Mood::Calm ? 3 : .42), B, .5f), at);
      }
      if (s % 2 == 0 && (full || s % 4 == 0)) {
        int step = motif[(s / 2 + (b % 4 == 3 ? 3 : 0)) % 8];
        float hz = s % 4 == 0 ? ch[(s / 4) % ch.size()] * 2 : note(m.scale[step]);
        if (g.next() < (full ? .86f : .6f)) arp.mix(mood == Mood::Calm || mood == Mood::Dark ? bell(hz, 1.4) : pluck(hz, .9, mood == Mood::Playful ? .75f : .55f), at, full ? .5f : .34f, (s % 4 ? .35f : -.35f));
      }
      if (full && m.drums) {
        static const Sound K = drum::kick(), C = drum::clap(), N = drum::snare(), H = drum::hat(), O = drum::hat(true);
        bool k = m.four ? s % 4 == 0 : (s == 0 || s == 10 || (s == 7 && b % 2));
        if (k) dr.mix(K, at, .85f);
        if (s == 4 || s == 12) dr.mix(mood == Mood::Dark ? N : C, at, .42f);
        if (s % 4 == 2) dr.mix(O, at, .16f, .2f);
        else if (s % 2 == 0 || (mood == Mood::Driving && g.next() < .5f)) dr.mix(H, at, .13f + .07f * g.next(), -.15f);
        if (b % 4 == 3 && s >= 13 && !last) dr.mix(N, at, .15f + .06f * (s - 12));
      }
    }
  }
  pad.trim(0, sec); arp.trim(0, sec);
  pad.reverb(.35f, .85f); arp.echo(beat * .75, .4f, .3f).reverb(.25f, .7f);
  // Pads breathe with the kick.
  if (m.drums && m.four) for (size_t i = 0; i < pad.l.size(); i++) { double t = double(i) / RATE; if (t < lift) continue; double ph = std::fmod(t, beat) / beat; float k = .35f + .65f * smoothstep(0, .6f, float(ph)); pad.l[i] *= k; pad.r[i] *= k; }
  out.mix(pad, 0, m.pad * .55f).mix(arp, 0, m.arp * .55f).mix(low, 0, m.bass * .6f).mix(dr, 0, .8f);
  return out.trim(0, sec).fadeOut(std::min(1.6, sec * .2));
}

// ---- mixing -------------------------------------------------------------------------------
Mix& Mix::add(double at, const Sound& s, float g, float p, const std::string& bus) { bus_[bus].mix(s, at, g, p); return *this; }
Mix& Mix::duck(const std::string& t, const std::string& by, float a) { ducks_.push_back({t, by, a}); return *this; }
Sound Mix::master() const {
  Sound out(length_);
  size_t n = out.l.size();
  auto ducks = ducks_;
  if (bus_.count("voice") && bus_.count("music")) ducks.push_back({"music", "voice", .7f});
  for (auto& [name, s] : bus_) {
    std::vector<float> k(n, 1.f);
    for (auto& d : ducks) {
      auto it = bus_.find(d.by);
      if (d.target != name || it == bus_.end()) continue;
      float e = 0, g = 1, up = std::exp(-1.f / (.01f * RATE)), dn = std::exp(-1.f / (.25f * RATE)), a = std::exp(-1.f / (.06f * RATE)), r = std::exp(-1.f / (.35f * RATE));
      for (size_t i = 0; i < n; i++) {
        float x = i < it->second.l.size() ? std::max(std::fabs(it->second.l[i]), std::fabs(it->second.r[i])) : 0;
        e = x > e ? x + (e - x) * up : x + (e - x) * dn;
        float want = 1 - d.amount * smoothstep(.01f, .06f, e);
        g = want + (g - want) * (want < g ? a : r);
        k[i] *= g;
      }
    }
    for (size_t i = 0; i < std::min(n, s.l.size()); i++) { out.l[i] += s.l[i] * k[i]; out.r[i] += s.r[i] * k[i]; }
  }
  // Bring the programme to a steady level, then catch peaks with a short look-ahead limiter.
  std::vector<double> blocks;
  size_t B = RATE * 4 / 10;
  for (size_t i = 0; i + B <= n; i += B / 2) { double e = 0; for (size_t j = i; j < i + B; j++) e += double(out.l[j]) * out.l[j] + double(out.r[j]) * out.r[j]; blocks.push_back(e / (2.0 * B)); }
  double gate = 0, cnt = 0, avg = 0;
  for (double b : blocks) avg = std::max(avg, b);
  for (double b : blocks) if (b > avg * .01) { gate += b; cnt++; }
  float g = cnt > 0 && gate > 1e-9 ? clamp(float(.145 / std::sqrt(gate / cnt)), .1f, 8) : 1;   // about -16.8 dBFS RMS
  size_t la = RATE * 3 / 1000;
  std::vector<float> need(n + la, 1.f);
  for (size_t i = 0; i < n; i++) { float p = std::max(std::fabs(out.l[i]), std::fabs(out.r[i])) * g; need[i] = p > .891f ? .891f / p : 1; }
  float cur = 1, rel = std::exp(-1.f / (.12f * RATE));
  std::vector<float> lim(n);
  std::vector<size_t> dq;
  size_t head = 0;
  for (size_t i = 0; i < n + la; i++) {
    while (dq.size() > head && need[dq.back()] >= need[i]) dq.pop_back();
    dq.push_back(i);
    while (dq[head] + la < i) head++;
    if (i < la) continue;
    float w = need[dq[head]];
    cur = w < cur ? cur + (w - cur) * .035f : w + (cur - w) * rel;
    lim[i - la] = cur;
  }
  for (size_t i = 0; i < n; i++) { float k = g * lim[i]; out.l[i] = clamp(out.l[i] * k, -.93f, .93f); out.r[i] = clamp(out.r[i] * k, -.93f, .93f); }
  return out.fadeOut(std::min(.05, length_ * .1));
}

// ---- files --------------------------------------------------------------------------------
bool saveWav(const std::string& path, const Sound& s) {
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  uint32_t n = uint32_t(s.l.size()), bytes = n * 4;
  auto u32 = [&](uint32_t v) { uint8_t b[4] = {uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24)}; std::fwrite(b, 1, 4, f); };
  auto u16 = [&](uint16_t v) { uint8_t b[2] = {uint8_t(v), uint8_t(v >> 8)}; std::fwrite(b, 1, 2, f); };
  std::fwrite("RIFF", 1, 4, f); u32(36 + bytes); std::fwrite("WAVEfmt ", 1, 8, f); u32(16); u16(1); u16(2); u32(RATE); u32(RATE * 4); u16(4); u16(16);
  std::fwrite("data", 1, 4, f); u32(bytes);
  std::vector<int16_t> b(size_t(n) * 2);
  for (uint32_t i = 0; i < n; i++) { b[i * 2] = int16_t(clamp(s.l[i], -1, 1) * 32767); b[i * 2 + 1] = int16_t(clamp(s.r[i], -1, 1) * 32767); }
  bool ok = std::fwrite(b.data(), 2, b.size(), f) == b.size();
  return std::fclose(f) == 0 && ok;
}
static bool readWav(const std::string& path, Sound& s) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) throw std::runtime_error("cannot read sound: " + path);
  std::vector<uint8_t> d;
  uint8_t buf[65536];
  for (size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) d.insert(d.end(), buf, buf + n);
  std::fclose(f);
  if (d.size() < 44 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(d.data() + 8, "WAVE", 4)) return false;
  auto u = [&](size_t i, int n) { uint32_t v = 0; for (int k = 0; k < n; k++) v |= uint32_t(d[i + k]) << (8 * k); return v; };
  int fmt = 0, ch = 0, rate = 0, bits = 0;
  for (size_t i = 12; i + 8 <= d.size();) {
    size_t len = u(i + 4, 4), b = i + 8;
    if (!std::memcmp(&d[i], "fmt ", 4) && b + 16 <= d.size()) { fmt = u(b, 2); ch = u(b + 2, 2); rate = u(b + 4, 4); bits = u(b + 14, 2); if (fmt == 0xFFFE && len >= 26 && b + 26 <= d.size()) fmt = u(b + 24, 2); }
    if (!std::memcmp(&d[i], "data", 4)) {
      len = std::min(len, d.size() - b);
      if (!ch || !rate || !((fmt == 1 && (bits == 16 || bits == 24 || bits == 32)) || (fmt == 3 && bits == 32))) return false;
      size_t fr = len / (ch * bits / 8);
      auto at = [&](size_t i2, int c) -> float {
        size_t o = b + (i2 * ch + c) * (bits / 8);
        if (fmt == 3) { float v; std::memcpy(&v, &d[o], 4); return v; }
        return float(int32_t(u(o, bits / 8) << (32 - bits)) / 2147483648.0);
      };
      size_t n = size_t(double(fr) * RATE / rate);
      s.l.resize(n); s.r.resize(n);
      for (size_t k = 0; k < n; k++) {
        double x = double(k) * rate / RATE;
        size_t j = std::min(size_t(x), fr - 1), q = std::min(j + 1, fr - 1);
        float w = float(x - j);
        s.l[k] = at(j, 0) * (1 - w) + at(q, 0) * w;
        s.r[k] = ch > 1 ? at(j, 1) * (1 - w) + at(q, 1) * w : s.l[k];
      }
      return true;
    }
    i = b + len + (len & 1);
  }
  return false;
}
Sound Sound::load(const std::string& path) {
  Sound s;
  if (readWav(path, s)) return s;
  Pipe p({findFfmpeg(), "-v", "error", "-i", path, "-f", "f32le", "-ac", "2", "-ar", std::to_string(RATE), "-"}, false);
  std::vector<float> d, b(16384);
  for (size_t n; (n = p.read(b.data(), b.size() * 4)) > 0;) d.insert(d.end(), b.begin(), b.begin() + n / 4);
  if (p.close() != 0 || d.empty()) throw std::runtime_error("cannot decode sound: " + path + (haveFfmpeg() ? "" : " (needs ffmpeg; 16, 24 and 32-bit WAV work without it)"));
  for (size_t i = 0; i + 1 < d.size(); i += 2) { s.l.push_back(d[i]); s.r.push_back(d[i + 1]); }
  return s;
}

}  // namespace kinora
