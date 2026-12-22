#include "kinora/film.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include "encoder.h"
#include "kinora/parallel.h"
#include "process.h"
#include "workers.h"
#ifdef _WIN32
#include <io.h>
#define KINORA_TTY _isatty(_fileno(stderr))
#else
#include <unistd.h>
#define KINORA_TTY isatty(2)
#endif

namespace fs = std::filesystem;
namespace kinora {

Film::Film(FilmSettings s) : s_(std::move(s)) {}
Film& Film::scene(const std::string& name, double sec, SceneFn fn) {
  if (sec <= 0) throw std::runtime_error("scene \"" + name + "\" needs a length above 0");
  if (index(name) >= 0) throw std::runtime_error("two scenes are called \"" + name + "\"");
  Scene s;
  s.name = name; s.dur = sec; s.fn = std::move(fn);
  if (!scenes_.empty()) {
    const Scene& p = scenes_.back();
    s.cut = next_; s.ease = nextEase_;
    s.cutDur = next_ == Cut::None ? 0 : std::min({nextDur_, sec * .9, p.dur - p.cutDur});
    s.start = p.start + p.dur - s.cutDur;
  }
  next_ = Cut::None; nextDur_ = 0;
  scenes_.push_back(std::move(s));
  return *this;
}
Film& Film::transition(Cut c, double sec, Ease e) { next_ = c; nextDur_ = sec; nextEase_ = e; return *this; }
Film& Film::overlay(std::function<void(Canvas&, double)> f) { overlays_.push_back(std::move(f)); return *this; }
Film& Film::audio(std::function<void(Mix&)> f) { audio_ = std::move(f); return *this; }
Film& Film::caption(double a, double b, const std::string& t) { captions_.push_back({a, b, t}); return *this; }
Film& Film::caption(const std::string& s, double a, double b, const std::string& t) { double o = at(s); return caption(o + a, o + b, t); }
int Film::index(const std::string& n) const { for (size_t i = 0; i < scenes_.size(); i++) if (scenes_[i].name == n) return int(i); return -1; }
double Film::at(const std::string& n, double o) const {
  int i = index(n);
  if (i < 0) throw std::runtime_error("no scene called \"" + n + "\"");
  return scenes_[i].start + o;
}
double Film::duration() const { return scenes_.empty() ? 0 : scenes_.back().start + scenes_.back().dur; }

void Film::drawScene(Canvas& c, const Scene& s, double film) {
  if (!s_.transparent) c.clear(s_.background);
  size_t depth = c.depth();
  c.save();
  Clock k{std::max(0.0, film - s.start), s.dur, film, int(film * s_.fps + .5)};
  try { s.fn(c, k); } catch (const std::exception& e) { throw std::runtime_error("scene \"" + s.name + "\" at " + std::to_string(k.t) + " s: " + e.what()); }
  c.restoreTo(depth);
}
void Film::draw(Canvas& c, double T) {
  c.options.fps = s_.fps;
  int i = int(scenes_.size()) - 1;
  while (i > 0 && T < scenes_[i].start - 1e-9) i--;
  if (i < 0) return;
  const Scene& b = scenes_[i];
  double into = T - b.start;
  if (i == 0 || b.cut == Cut::None || into >= b.cutDur) drawScene(c, b, T);
  else {
    const Scene& a = scenes_[i - 1];
    Canvas A(c.w, c.h, c.ps), B(c.w, c.h, c.ps);
    A.options = B.options = c.options;
    drawScene(A, a, T); drawScene(B, b, T);
    auto P = [&](double t) { return b.ease(clamp01(float((t - b.start) / b.cutDur))); };
    float p = P(T), w = c.w, h = c.h;
    if (!s_.transparent) c.clear(s_.background);
    auto slide = [&](float x, float y) {
      c.motionBlur(T, [&](Canvas& q, double t) {
        float u = P(t);
        q.save(); q.translate(-x * u * w, -y * u * h); q.place(A); q.restore();
        q.save(); q.translate(x * (1 - u) * w, y * (1 - u) * h); q.place(B); q.restore();
      }, std::max(2, std::min(24, int(std::fabs(P(T) - P(T - .5 / s_.fps)) * w * c.ps / 7))));
    };
    switch (b.cut) {
      case Cut::SlideLeft: slide(1, 0); break;
      case Cut::SlideRight: slide(-1, 0); break;
      case Cut::SlideUp: slide(0, 1); break;
      case Cut::SlideDown: slide(0, -1); break;
      case Cut::Black: case Cut::White: {
        c.composite(p < .5f ? A : B);
        float k = 1 - std::fabs(p * 2 - 1);
        c.rect(c.bounds(), (b.cut == Cut::Black ? Color(0, 0, 0) : Color(1, 1, 1)).alpha(k));
        break;
      }
      case Cut::Wipe: {
        c.composite(A);
        c.save(); c.clip(Path::polyline({{0, 0}, {p * (w + h * .25f), 0}, {p * (w + h * .25f) - h * .25f, h}, {0, h}}, true)); c.composite(B); c.restore();
        break;
      }
      case Cut::Iris: {
        c.composite(A);
        c.save(); c.clip(Path::circle(c.center(), std::max(.01f, p * .5f * std::sqrt(w * w + h * h) + 1))); c.composite(B); c.restore();
        break;
      }
      case Cut::Zoom: {
        float k = smoothstep(.25f, .75f, p);
        c.save(); c.scaleAround(c.center(), 1 + p * .5f); c.place(A); c.restore();
        c.save(); c.alpha(k); c.scaleAround(c.center(), 1.3f - .3f * p); c.place(B); c.restore();
        break;
      }
      case Cut::Blur: {
        float k = 1 - std::fabs(p * 2 - 1);
        A.blur(60 * k * (h / 1080)); B.blur(60 * k * (h / 1080));
        c.composite(A); c.composite(B, smoothstep(.3f, .7f, p));
        break;
      }
      default: c.composite(A); c.composite(B, p);
    }
  }
  for (auto& o : overlays_) { size_t n = c.depth(); c.save(); o(c, T); c.restoreTo(n); }
  drawCaptions(c, T);
}
void Film::drawCaptions(Canvas& c, double T) {
  for (auto& k : captions_) {
    if (T < k.a || T >= k.b) continue;
    TextStyle st;
    st.size = std::min(c.w, c.h) * .042f; st.font = Font::sans(600); st.leading = 1.3f; st.align = Align::Center; st.maxWidth = c.w * (c.portrait() ? .84f : .7f);
    TextBox b = c.measure(k.text, st);
    float cy = c.portrait() ? c.h * .76f : c.h * .9f - (b.lines - 1) * st.size * .65f, a = std::min(ramp(T, k.a, k.a + .15), 1 - ramp(T, k.b - .15, k.b));
    c.save(); c.alpha(a);
    c.rect(Rect::centered(c.w / 2, cy, b.width + st.size * 1.3f, b.height + st.size * 1.1f), Color(.04f, .04f, .06f, .72f), st.size * .4f);
    c.textCentered(k.text, {0, cy - b.height, c.w, b.height * 2}, st);
    c.restore();
  }
}

// ---- command line -------------------------------------------------------------------------
namespace {
const char* HELP = R"(Renders this film.

  film [-o film.mp4] [options]

What to make
  -o FILE            .mp4 .mov .webm .gif .avi, .png (numbered frames), .wav (sound only)
  --still T[,T...]   PNG stills. T is seconds, scene, scene@1.5 or scene@50%
  --sheet [N]        one image with N frames spread over the film (default 12)
  --list             scenes with their times
  --srt              also write the captions as .srt

How big, how fast
  --draft            half size, quick look
  --scale K          output size relative to the film (2 = 4K from 1080p)
  --size WxH         another frame format; scenes lay out from c.w and c.h
  --fps N
  --from S --to S    only this part (same forms as T)
  --scene NAME       only this scene
  --redo A,B         render only these scenes again and keep the rest
  --resume           continue a render that was interrupted

Quality
  --crf N            lower is better and bigger (h264: 17)
  --codec C          h264 h265 vp9 prores
  --preset P         x264/x265 preset (fast)
  --no-motion-blur   --no-audio   --threads N   --quiet
)";
std::string clockText(double t) { char b[32]; std::snprintf(b, sizeof b, "%d:%05.2f", int(t) / 60, std::fmod(t, 60)); return b; }
std::string safeName(const std::string& s) { std::string o; for (unsigned char c : s) o += std::isalnum(c) ? char(c) : '-'; return o; }
std::vector<std::string> split(const std::string& s) { std::vector<std::string> o; size_t a = 0; while (a <= s.size()) { size_t b = s.find(',', a); if (b == std::string::npos) b = s.size(); if (b > a) o.push_back(s.substr(a, b - a)); a = b + 1; } return o; }
}  // namespace

int Film::run(int argc, char** argv) try {
  std::string out, sizeArg, still, only, redo;
  EncodeSettings enc;
  double scaleK = 1, fpsArg = 0;
  std::string fromS, toS;
  bool draft = false, sheet = false, list = false, srt = false, resume = false, noAudio = false, noBlur = false, quiet = false;
  int sheetN = 12, threads = 0;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    auto val = [&]() -> std::string { if (i + 1 >= argc) throw std::runtime_error(a + " needs a value"); return argv[++i]; };
    auto num = [&]() { std::string v = val(); char* e; double d = std::strtod(v.c_str(), &e); if (e == v.c_str() || *e) throw std::runtime_error(a + ": not a number: " + v); return d; };
    if (a == "-h" || a == "--help") { std::fputs(HELP, stdout); return 0; }
    else if (a == "-o") out = val();
    else if (a == "--draft") draft = true;
    else if (a == "--scale") scaleK = num();
    else if (a == "--size") sizeArg = val();
    else if (a == "--fps") fpsArg = num();
    else if (a == "--from") fromS = val();
    else if (a == "--to") toS = val();
    else if (a == "--scene") only = val();
    else if (a == "--redo") redo = val();
    else if (a == "--resume") resume = true;
    else if (a == "--still") still = val();
    else if (a == "--sheet") { sheet = true; if (i + 1 < argc && std::isdigit((unsigned char)argv[i + 1][0])) sheetN = std::max(1, std::atoi(argv[++i])); }
    else if (a == "--list") list = true;
    else if (a == "--srt") srt = true;
    else if (a == "--crf") enc.crf = int(num());
    else if (a == "--codec") enc.codec = val();
    else if (a == "--preset") enc.preset = val();
    else if (a == "--no-motion-blur") noBlur = true;
    else if (a == "--no-audio") noAudio = true;
    else if (a == "--threads") threads = int(num());
    else if (a == "--quiet") quiet = true;
    else if (a[0] != '-' && out.empty()) out = a;
    else throw std::runtime_error("unknown option: " + a + " (try --help)");
  }
  if (scenes_.empty()) throw std::runtime_error("the film has no scenes");
  if (threads > 0) setThreads(threads);
  if (!sizeArg.empty()) { int w = 0, h = 0; if (std::sscanf(sizeArg.c_str(), "%dx%d", &w, &h) != 2 || w < 16 || h < 16) throw std::runtime_error("--size wants WxH, like 1080x1920"); s_.width = w; s_.height = h; }
  if (fpsArg != 0) { if (fpsArg < 1 || fpsArg > 240) throw std::runtime_error("--fps wants 1 to 240"); s_.fps = fpsArg; }
  if (scaleK <= 0 || scaleK > 8) throw std::runtime_error("--scale wants 0 to 8");
  if (draft) scaleK *= .5;
  const double total = duration(), fps = s_.fps;
  auto moment = [&](const std::string& s) {
    size_t k = s.rfind('@');
    if (k == std::string::npos && index(s) >= 0) return at(s);   // a bare scene name is its beginning
    if (k == std::string::npos) { char* e; double d = std::strtod(s.c_str(), &e); if (e == s.c_str() || *e) throw std::runtime_error("not a time: " + s); return d; }
    int i = index(s.substr(0, k));
    if (i < 0) throw std::runtime_error("no scene called \"" + s.substr(0, k) + "\"");
    std::string r = s.substr(k + 1);
    double v = std::strtod(r.c_str(), nullptr);
    return scenes_[i].start + (!r.empty() && r.back() == '%' ? scenes_[i].dur * v / 100 : v);
  };
  auto setup = [&](Canvas& c) { c.options.fps = fps; c.options.motionBlur = !noBlur; c.options.detail = draft ? .5f : 1; };

  if (list) {
    for (auto& s : scenes_) std::printf("%-18s %s - %s  (%.2f s)%s\n", s.name.c_str(), clockText(s.start).c_str(), clockText(s.start + s.dur).c_str(), s.dur, s.cutDur > 0 ? "  overlaps the scene before" : "");
    std::printf("total %s, %d x %d, %g fps, %d frames\n", clockText(total).c_str(), s_.width, s_.height, fps, int(std::lround(total * fps)));
    return 0;
  }
  auto writeSrt = [&](const std::string& p) {
    std::ofstream f(p);
    auto ts = [](double t) { char b[32]; int ms = int(t * 1000 + .5); std::snprintf(b, sizeof b, "%02d:%02d:%02d,%03d", ms / 3600000, ms / 60000 % 60, ms / 1000 % 60, ms % 1000); return std::string(b); };
    int n = 1;
    for (auto& c : captions_) f << n++ << "\n" << ts(c.a) << " --> " << ts(c.b) << "\n" << c.text << "\n\n";
  };
  auto parent = [](const std::string& p) { fs::path d = fs::path(p).parent_path(); if (!d.empty()) fs::create_directories(d); };

  if (!still.empty()) {
    auto ts = split(still);
    for (size_t i = 0; i < ts.size(); i++) {
      Canvas c(float(s_.width), float(s_.height), float(scaleK));
      setup(c);
      draw(c, clamp(float(moment(ts[i])), 0, float(total - .5 / fps)));
      fs::path p = out.empty() ? fs::path(safeName(s_.title) + ".png") : fs::path(out);
      if (ts.size() > 1) p = p.parent_path() / (p.stem().string() + "-" + std::to_string(i + 1) + ".png");
      parent(p.string());
      if (!c.savePng(p.string())) throw std::runtime_error("cannot write " + p.string());
      if (!quiet) std::printf("%s\n", p.string().c_str());
    }
    return 0;
  }
  if (sheet) {
    int cols = s_.height > s_.width ? 6 : 4;
    cols = std::min(cols, sheetN);
    int rows = (sheetN + cols - 1) / cols;
    float tw = s_.height > s_.width ? 300.f : 480.f, th = tw * s_.height / s_.width, pad = 10, lab = 24;
    double a = 0, b = total;
    if (!only.empty()) { int i = index(only); if (i < 0) throw std::runtime_error("no scene called \"" + only + "\""); a = scenes_[i].start; b = a + scenes_[i].dur; }
    if (!fromS.empty()) a = moment(fromS);
    if (!toS.empty()) b = moment(toS);
    Canvas S(cols * (tw + pad) + pad, rows * (th + pad + lab) + pad);
    S.clear("#15161a");
    TextStyle st;
    st.size = 15; st.font = Font::mono(400); st.paint = Color("#a9adb8");
    for (int i = 0; i < sheetN; i++) {
      double t = a + (b - a) * (i + .5) / sheetN;
      Canvas c(float(s_.width), float(s_.height), tw / s_.width);
      setup(c); c.options.detail = .5f;
      draw(c, t);
      std::string name;
      for (auto& s : scenes_) if (t >= s.start) name = s.name;
      Texture x = Texture::fromPixels(c.pw, c.ph, c.rgba8(true));
      Rect r{pad + (i % cols) * (tw + pad), pad + (i / cols) * (th + pad + lab), tw, th};
      S.image(x, r, Fit::Stretch);
      S.text(clockText(t) + "  " + name, {r.x + 2, r.y + th + 17}, st);
    }
    std::string p = out.empty() ? safeName(s_.title) + "-sheet.png" : out;
    parent(p);
    if (!S.savePng(p)) throw std::runtime_error("cannot write " + p);
    if (!quiet) std::printf("%s\n", p.c_str());
    return 0;
  }

  // ---- full render ----
  if (out.empty()) out = safeName(s_.title) + (s_.transparent ? ".mov" : ".mp4");
  std::string e = fs::path(out).extension().string();
  for (char& c : e) c = char(std::tolower((unsigned char)c));
  parent(out);
  double a = 0, b = total;
  if (!only.empty()) { int i = index(only); if (i < 0) throw std::runtime_error("no scene called \"" + only + "\""); a = scenes_[i].start; b = a + scenes_[i].dur; }
  if (!fromS.empty()) a = std::max(0.0, moment(fromS));
  if (!toS.empty()) b = std::min(total, moment(toS));
  int f0 = int(std::lround(a * fps)), f1 = int(std::lround(b * fps));
  if (f1 <= f0) throw std::runtime_error("nothing to render between --from and --to");
  bool part = f0 > 0 || f1 < int(std::lround(total * fps));

  Sound sound;
  bool hasSound = false;
  if (audio_ && !noAudio && e != ".gif" && e != ".png") {
    Mix m(total);
    audio_(m);
    if (!m.empty()) { sound = m.master(); hasSound = true; if (part) { sound.trim(f0 / fps, (f1 - f0) / fps); sound.fadeIn(.01).fadeOut(.03); } }
  }
  if (srt) writeSrt((fs::path(out).parent_path() / (fs::path(out).stem().string() + ".srt")).string());
  if (e == ".wav") { if (!hasSound) throw std::runtime_error("the film has no sound"); if (!saveWav(out, sound)) throw std::runtime_error("cannot write " + out); if (!quiet) std::printf("%s\n", out.c_str()); return 0; }
  if (e != ".avi" && e != ".png" && !haveFfmpeg()) {
    out = (fs::path(out).parent_path() / (fs::path(out).stem().string() + ".avi")).string(); e = ".avi";
    std::fprintf(stderr, "ffmpeg was not found, so this writes %s instead. Install ffmpeg (or set KINORA_FFMPEG) for .mp4.\n", out.c_str());
  }
  if (e != ".mp4" && e != ".mov" && e != ".webm" && e != ".gif" && e != ".avi" && e != ".png") throw std::runtime_error("cannot write \"" + e + "\" files (mp4, mov, webm, gif, avi, png, wav)");
  enc.fps = fps;
  enc.alpha = s_.transparent && (e == ".mov" || e == ".webm");

  auto begun = std::chrono::steady_clock::now();
  int drawn = 0, todo = f1 - f0, lastPct = -1;
  bool tty = KINORA_TTY;
  auto progress = [&](int f, const std::string& name) {
    drawn++;
    if (quiet) return;
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count(), left = el / drawn * (todo - drawn);
    int pct = drawn * 100 / std::max(1, todo);
    if (!tty && pct / 10 == lastPct / 10 && lastPct >= 0) return;
    lastPct = pct;
    std::fprintf(stderr, tty ? "\r%3d%%  %-16s frame %d  %.2f s/frame  %s left   " : "%3d%%  %-16s frame %d  %.2f s/frame  %s left\n", pct, name.c_str(), f, el / drawn, clockText(left).c_str());
  };
  auto nameAt = [&](double t) { std::string n; for (auto& s : scenes_) if (t >= s.start - 1e-9) n = s.name; return n; };
  auto renderTo = [&](int s, int n, const std::function<void(const Canvas&, int)>& put) {
    for (int f = s; f < n; f++) {
      Canvas c(float(s_.width), float(s_.height), float(scaleK));
      setup(c);
      draw(c, (f + 1e-4) / fps);
      put(c, f);
      progress(f, nameAt(f / fps));
    }
  };
  int pw = int(std::lround(s_.width * scaleK)), ph = int(std::lround(s_.height * scaleK));

  if (e == ".png") {
    fs::path base = fs::path(out).parent_path() / fs::path(out).stem();
    renderTo(f0, f1, [&](const Canvas& c, int f) { char n[16]; std::snprintf(n, sizeof n, "-%05d.png", f); if (!c.savePng(base.string() + n)) throw std::runtime_error("cannot write " + base.string() + n); });
  } else if (e == ".gif" || e == ".avi") {
    std::string tmp = (fs::path(out).parent_path() / (fs::path(out).stem().string() + ".tmp" + e)).string();
    auto w = e == ".gif" ? openVideo(tmp, pw, ph, enc) : openAvi(tmp, pw, ph, fps, hasSound ? &sound : nullptr);
    renderTo(f0, f1, [&](const Canvas& c, int) { w->frame(c); });
    w->finish();
    fs::rename(tmp, out);
  } else {
    // One finished file per scene; the film is joined from them, so a fix touches only its own scene.
    fs::path dir = fs::path(out).parent_path() / ".kinora" / fs::path(out).stem();
    fs::create_directories(dir);
    std::vector<std::string> again = split(redo);
    for (auto& r : again) if (index(r) < 0) throw std::runtime_error("no scene called \"" + r + "\"");
    struct Seg { int a, b; std::string file, name; bool need; };
    std::vector<Seg> segs;
    for (size_t i = 0; i < scenes_.size(); i++) {
      int s = int(std::ceil(scenes_[i].start * fps - 1e-6)), n = i + 1 < scenes_.size() ? int(std::ceil(scenes_[i + 1].start * fps - 1e-6)) : int(std::lround(total * fps));
      s = std::max(s, f0); n = std::min(n, f1);
      if (n <= s) continue;
      char q[96];
      std::snprintf(q, sizeof q, "%02d-%s-%dx%d-%g-%d-%d-%s%d", int(i), safeName(scenes_[i].name).c_str(), pw, ph, fps, s, n, enc.codec.c_str(), enc.crf);
      Seg g{s, n, (dir / (std::string(q) + e)).string(), scenes_[i].name, true};
      bool listed = false;
      for (auto& r : again) { int k = index(r); listed = listed || k == int(i) || (k + 1 == int(i) && scenes_[i].cutDur > 0); }
      if ((resume || !again.empty()) && fs::exists(g.file) && !listed) g.need = false;
      segs.push_back(g);
    }
    todo = 0;
    for (auto& g : segs) if (g.need) todo += g.b - g.a;
    std::vector<int> frames;
    for (auto& g : segs) if (g.need) for (int f = g.a; f < g.b; f++) frames.push_back(f);
    // Started before any ffmpeg, whose pipe the copies would otherwise hold open.
    auto crew = FrameWorkers::start(frames, packedSize(pw, ph, enc), [&](int f, uint8_t* px) {
      Canvas c(float(s_.width), float(s_.height), float(scaleK));
      setup(c);
      draw(c, (f + 1e-4) / fps);
      packFrame(c, enc, px);
    });
    for (auto& g : segs) {
      if (!g.need) continue;
      std::string tmp = g.file.substr(0, g.file.size() - e.size()) + ".tmp" + e;
      auto w = openVideo(tmp, pw, ph, enc);
      for (int f = g.a; f < g.b; f++) {
        const uint8_t* px = crew ? crew->next() : nullptr;
        if (!px) { crew.reset(); renderTo(f, f + 1, [&](const Canvas& c, int) { w->frame(c); }); continue; }
        w->packed(px, packedSize(pw, ph, enc));
        progress(f, nameAt(f / fps));
      }
      w->finish();
      fs::rename(tmp, g.file);
    }
    std::vector<std::string> files;
    for (auto& g : segs) files.push_back(g.file);
    std::string wav;
    if (hasSound) { wav = (dir / "sound.wav").string(); if (!saveWav(wav, sound)) throw std::runtime_error("cannot write " + wav); }
    joinParts(files, wav, out);
    // Parts of other versions of this film are no longer useful.
    for (auto& f : fs::directory_iterator(dir)) { bool keep = f.path().string() == wav; for (auto& s : files) keep = keep || fs::path(s).filename() == f.path().filename(); std::error_code ec; if (!keep) fs::remove(f.path(), ec); }
  }
  if (!quiet) {
    double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count();
    std::fprintf(stderr, "%s%s  %dx%d  %g fps  %s  rendered in %s\n", tty ? "\n" : "", out.c_str(), pw & ~1, ph & ~1, fps, clockText((f1 - f0) / fps).c_str(), clockText(el).c_str());
  }
  return 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "\nerror: %s\n", e.what());
  return 1;
}

}  // namespace kinora
