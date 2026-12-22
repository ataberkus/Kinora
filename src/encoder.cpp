#include "encoder.h"
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include "kinora/parallel.h"
#include "process.h"
#include "stb_image_write.h"

namespace fs = std::filesystem;
namespace kinora {

static std::string ext(const std::string& p) { std::string e = fs::path(p).extension().string(); for (char& c : e) c = char(std::tolower((unsigned char)c)); return e; }
static float dither(int x, int y) { return fract(52.9829189f * fract(.06711056f * x + .00583715f * y)); }

class FfmpegWriter : public VideoWriter {
 public:
  FfmpegWriter(const std::string& path, int w, int h, const EncodeSettings& s) : w_(w & ~1), h_(h & ~1), path_(path), rgba_(s.alpha), gif_(ext(path) == ".gif") {
    std::string c = s.codec, e = ext(path);
    if (c.empty()) c = e == ".webm" ? "vp9" : e == ".mov" && s.alpha ? "prores" : "h264";
    char fps[32];
    std::snprintf(fps, sizeof fps, "%.6g", s.fps);
    std::vector<std::string> a{findFfmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", rgba_ ? "rgba" : gif_ ? "rgb24" : "yuv420p",
                               "-s", std::to_string(w_) + "x" + std::to_string(h_), "-r", fps};
    if (!rgba_ && !gif_) a.insert(a.end(), {"-color_range", "tv", "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709"});
    a.insert(a.end(), {"-i", "-", "-an"});
    auto crf = [&](int d) { return std::to_string(s.crf >= 0 ? s.crf : d); };
    if (gif_) a.insert(a.end(), {"-filter_complex", "split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=sierra2_4a:diff_mode=rectangle", "-loop", "0"});
    else if (c == "h264") a.insert(a.end(), {"-c:v", "libx264", "-preset", s.preset, "-crf", crf(17), "-pix_fmt", "yuv420p", "-profile:v", "high"});
    else if (c == "h265") a.insert(a.end(), {"-c:v", "libx265", "-preset", s.preset, "-crf", crf(20), "-pix_fmt", "yuv420p", "-tag:v", "hvc1", "-x265-params", "log-level=error"});
    else if (c == "vp9") a.insert(a.end(), {"-c:v", "libvpx-vp9", "-crf", crf(24), "-b:v", "0", "-row-mt", "1", "-cpu-used", "4", "-pix_fmt", rgba_ ? "yuva420p" : "yuv420p"});
    else if (c == "prores") a.insert(a.end(), {"-c:v", "prores_ks", "-profile:v", rgba_ ? "4444" : "3", "-pix_fmt", rgba_ ? "yuva444p10le" : "yuv422p10le"});
    else throw std::runtime_error("unknown codec: " + c + " (h264, h265, vp9, prores)");
    if (!gif_) a.insert(a.end(), {"-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709"});
    if (rgba_ && !gif_) a.insert(a.end(), {"-vf", "scale=out_color_matrix=bt709"});
    if (e == ".mp4" || e == ".mov") a.insert(a.end(), {"-movflags", "+faststart", "-video_track_timescale", "90000"});
    a.push_back(path);
    pipe_ = std::make_unique<Pipe>(a, true);
  }
  void frame(const Canvas& c) override {
    buf_.resize(gif_ ? size_t(w_) * h_ * 3 : bytes(w_, h_, rgba_));
    pack(c, w_, h_, rgba_, gif_, buf_.data());
    packed(buf_.data(), buf_.size());
  }
  void packed(const uint8_t* p, size_t n) override { if (!pipe_->write(p, n)) throw std::runtime_error("ffmpeg stopped while writing " + path_); }
  void finish() override { if (pipe_->close() != 0) throw std::runtime_error("ffmpeg could not write " + path_); }
  static size_t bytes(int w, int h, bool rgba) { return rgba ? size_t(w) * h * 4 : size_t(w) * h * 3 / 2; }
  static void pack(const Canvas& c, int w, int h, bool rgba, bool gif, uint8_t* out) {
    const float* p = c.px.data();
    const int W = c.pw;
    if (rgba || gif) {
      int n = rgba ? 4 : 3;
      parallelFor(h, 32, [&](int a, int b) {
        for (int y = a; y < b; y++) for (int x = 0; x < w; x++) {
          const float* s = p + (size_t(y) * W + x) * 4;
          float k = rgba ? 1 / std::max(1e-4f, std::min(1.f, s[3])) : 1, d = gif ? .5f : dither(x, y);
          uint8_t* o = out + (size_t(y) * w + x) * n;
          for (int q = 0; q < 3; q++) o[q] = uint8_t(clamp(s[q] * k, 0, 1) * 254.99f + d);
          if (rgba) o[3] = uint8_t(clamp01(s[3]) * 255 + .5f);
        }
      });
      return;
    }
    size_t n = size_t(w) * h;
    uint8_t *Y = out, *U = Y + n, *V = U + n / 4;
    parallelFor(h / 2, 16, [&](int a, int b) {
      for (int j = a; j < b; j++) for (int i = 0; i < w / 2; i++) {
        float r = 0, g = 0, bl = 0;
        for (int q = 0; q < 4; q++) {
          int x = i * 2 + (q & 1), y = j * 2 + (q >> 1);
          const float* s = p + (size_t(y) * W + x) * 4;
          float R = clamp01(s[0]), G = clamp01(s[1]), B = clamp01(s[2]);
          r += R; g += G; bl += B;
          Y[size_t(y) * w + x] = uint8_t(16 + 219 * (.2126f * R + .7152f * G + .0722f * B) + dither(x, y));
        }
        r *= .25f; g *= .25f; bl *= .25f;
        float l = .2126f * r + .7152f * g + .0722f * bl, d = dither(i + 37, j + 11);
        U[size_t(j) * (w / 2) + i] = uint8_t(128 + 224 * (bl - l) / 1.8556f + d);
        V[size_t(j) * (w / 2) + i] = uint8_t(128 + 224 * (r - l) / 1.5748f + d);
      }
    });
  }
 private:
  int w_, h_;
  std::string path_;
  bool rgba_, gif_;
  std::unique_ptr<Pipe> pipe_;
  std::vector<uint8_t> buf_;
};

size_t packedSize(int w, int h, const EncodeSettings& s) { return FfmpegWriter::bytes(w & ~1, h & ~1, s.alpha); }
void packFrame(const Canvas& c, const EncodeSettings& s, uint8_t* out) { FfmpegWriter::pack(c, c.pw & ~1, c.ph & ~1, s.alpha, false, out); }

// Motion-JPEG AVI with PCM sound: plays everywhere on a desktop and needs no other program.
class AviWriter : public VideoWriter {
 public:
  AviWriter(const std::string& path, int w, int h, double fps, const Sound* a) : w_(w), h_(h), fps_(fps), path_(path) {
    if (a) { pcm_.resize(a->l.size() * 2); for (size_t i = 0; i < a->l.size(); i++) { pcm_[i * 2] = int16_t(clamp(a->l[i], -1, 1) * 32767); pcm_[i * 2 + 1] = int16_t(clamp(a->r[i], -1, 1) * 32767); } }
    f_ = std::fopen(path.c_str(), "wb");
    if (!f_) throw std::runtime_error("cannot write " + path);
    header();
  }
  ~AviWriter() override { if (f_) std::fclose(f_); }
  void packed(const uint8_t*, size_t) override { throw std::runtime_error("the AVI writer takes canvases"); }
  void frame(const Canvas& c) override {
    std::vector<uint8_t> rgb(size_t(w_) * h_ * 3), jpg;
    for (int y = 0; y < h_; y++) for (int x = 0; x < w_; x++) for (int q = 0; q < 3; q++) rgb[(size_t(y) * w_ + x) * 3 + q] = uint8_t(clamp01(c.px[(size_t(y) * c.pw + x) * 4 + q]) * 254.99f + dither(x, y));
    stbi_write_jpg_to_func([](void* u, void* d, int n) { auto* v = static_cast<std::vector<uint8_t>*>(u); v->insert(v->end(), static_cast<uint8_t*>(d), static_cast<uint8_t*>(d) + n); }, &jpg, w_, h_, 3, rgb.data(), 93);
    chunk("00dc", jpg.data(), jpg.size());
    n_++;
    if (!pcm_.empty()) {
      size_t to = std::min(pcm_.size(), size_t(n_ / fps_ * RATE) * 2);
      if (to > sent_) { chunk("01wb", &pcm_[sent_], (to - sent_) * 2); sent_ = to; }
    }
    if (std::ftell(f_) > 1900000000L) throw std::runtime_error("the AVI reached its 2 GB limit; install ffmpeg for long films");
  }
  void finish() override {
    uint32_t moviEnd = uint32_t(std::ftell(f_));
    std::fwrite("idx1", 1, 4, f_); u32(uint32_t(idx_.size() * 16));
    for (auto& i : idx_) { std::fwrite(i.id, 1, 4, f_); u32(0x10); u32(i.off); u32(i.len); }
    uint32_t end = uint32_t(std::ftell(f_));
    std::fseek(f_, 0, SEEK_SET); header();
    std::fseek(f_, 4, SEEK_SET); u32(end - 8);
    std::fseek(f_, long(movi_ - 4), SEEK_SET); u32(moviEnd - movi_);
    bool ok = !std::ferror(f_);
    ok = std::fclose(f_) == 0 && ok;
    f_ = nullptr;
    if (!ok) throw std::runtime_error("could not finish " + path_);
  }
 private:
  struct I { char id[4]; uint32_t off, len; };
  void u32(uint32_t v) { uint8_t b[4] = {uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24)}; std::fwrite(b, 1, 4, f_); }
  void u16(uint16_t v) { uint8_t b[2] = {uint8_t(v), uint8_t(v >> 8)}; std::fwrite(b, 1, 2, f_); }
  void tag(const char* t) { std::fwrite(t, 1, 4, f_); }
  void chunk(const char* id, const void* d, size_t n) {
    I i; std::memcpy(i.id, id, 4); i.off = uint32_t(std::ftell(f_)) - movi_; i.len = uint32_t(n); idx_.push_back(i);
    maxLen_ = std::max(maxLen_, uint32_t(n));
    tag(id); u32(uint32_t(n)); std::fwrite(d, 1, n, f_);
    if (n & 1) std::fputc(0, f_);
  }
  void header() {
    bool a = !pcm_.empty();
    uint32_t strl1 = 4 + 8 + 56 + 8 + 40, strl2 = 4 + 8 + 56 + 8 + 16, hdrl = 4 + 8 + 56 + 8 + strl1 + (a ? 8 + strl2 : 0);
    tag("RIFF"); u32(0); tag("AVI "); tag("LIST"); u32(hdrl); tag("hdrl");
    tag("avih"); u32(56); u32(uint32_t(1e6 / fps_)); u32(0); u32(0); u32(0x110); u32(n_); u32(0); u32(a ? 2 : 1); u32(maxLen_); u32(w_); u32(h_); for (int i = 0; i < 4; i++) u32(0);
    tag("LIST"); u32(strl1); tag("strl"); tag("strh"); u32(56); tag("vids"); tag("MJPG"); u32(0); u32(0); u32(0); u32(1000); u32(uint32_t(fps_ * 1000 + .5)); u32(0); u32(n_); u32(maxLen_); u32(uint32_t(-1)); u32(0); u16(0); u16(0); u16(uint16_t(w_)); u16(uint16_t(h_));
    tag("strf"); u32(40); u32(40); u32(w_); u32(h_); u16(1); u16(24); tag("MJPG"); u32(w_ * h_ * 3); u32(0); u32(0); u32(0); u32(0);
    if (a) {
      tag("LIST"); u32(strl2); tag("strl"); tag("strh"); u32(56); tag("auds"); u32(0); u32(0); u32(0); u32(0); u32(4); u32(RATE * 4); u32(0); u32(uint32_t(pcm_.size() / 2)); u32(maxLen_); u32(uint32_t(-1)); u32(4); u32(0); u32(0);
      tag("strf"); u32(16); u16(1); u16(2); u32(RATE); u32(RATE * 4); u16(4); u16(16);
    }
    tag("LIST"); u32(0); movi_ = uint32_t(std::ftell(f_)); tag("movi");
  }
  int w_, h_;
  double fps_;
  std::string path_;
  FILE* f_ = nullptr;
  uint32_t movi_ = 0, maxLen_ = 0, n_ = 0;
  size_t sent_ = 0;
  std::vector<int16_t> pcm_;
  std::vector<I> idx_;
};

std::unique_ptr<VideoWriter> openVideo(const std::string& p, int w, int h, const EncodeSettings& s) { return std::make_unique<FfmpegWriter>(p, w, h, s); }
std::unique_ptr<VideoWriter> openAvi(const std::string& p, int w, int h, double fps, const Sound* a) { return std::make_unique<AviWriter>(p, w, h, fps, a); }

void joinParts(const std::vector<std::string>& parts, const std::string& wav, const std::string& out) {
  std::string e = ext(out), list = out + ".parts.txt", tmp = (fs::path(out).parent_path() / (fs::path(out).stem().string() + ".tmp" + e)).string();
  {
    std::ofstream f(list);
    for (auto& p : parts) { std::string q; for (char c : fs::absolute(p).generic_string()) { if (c == '\'') q += "'\\''"; else q += c; } f << "file '" << q << "'\n"; }
  }
  std::vector<std::string> a{findFfmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", list};
  if (!wav.empty()) a.insert(a.end(), {"-i", wav, "-map", "0:v", "-map", "1:a", "-c:a", e == ".webm" ? "libopus" : "aac", "-b:a", "256k"});
  a.insert(a.end(), {"-c:v", "copy"});
  if (e == ".mp4" || e == ".mov") a.insert(a.end(), {"-movflags", "+faststart", "-video_track_timescale", "90000"});
  a.push_back(tmp);
  int r = runProcess(a);
  std::error_code ec;
  fs::remove(list, ec);
  if (r != 0) { fs::remove(tmp, ec); throw std::runtime_error("ffmpeg could not join the film into " + out); }
  fs::rename(tmp, out);
}

}  // namespace kinora
