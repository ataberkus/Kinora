#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <stdexcept>
#include <unordered_map>
#include "kinora/canvas.h"
#include "stb_truetype.h"

#ifndef KINORA_ASSET_DIR
#define KINORA_ASSET_DIR "assets"
#endif

namespace kinora {

struct Font::Data {
  std::vector<uint8_t> ttf;
  stbtt_fontinfo info;
  float k = 1, asc = 1, desc = -.2f, cap = .7f;
  std::unordered_map<uint32_t, Path> cache;
  std::mutex m;
};

static std::string assetDir() {
  const char* e = std::getenv("KINORA_ASSETS");
  return e && *e ? e : KINORA_ASSET_DIR;
}
// Made on first use and never destroyed: a film may keep fonts and text meshes in globals, which are built before
// this file's own globals would be.
static std::map<std::string, std::shared_ptr<Font::Data>>& fonts() { static auto* f = new std::map<std::string, std::shared_ptr<Font::Data>>; return *f; }
static std::mutex g_fontsM;

static std::shared_ptr<Font::Data> openFont(const std::string& path, int index) {
  std::lock_guard<std::mutex> l(g_fontsM);
  auto& slot = fonts()[path + "#" + std::to_string(index)];
  if (slot) return slot;
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) throw std::runtime_error("font not found: " + path + " (set KINORA_ASSETS to the engine's assets folder)");
  auto d = std::make_shared<Font::Data>();
  uint8_t buf[65536];
  for (size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) d->ttf.insert(d->ttf.end(), buf, buf + n);
  std::fclose(f);
  int off = stbtt_GetFontOffsetForIndex(d->ttf.data(), index);
  if (off < 0 || !stbtt_InitFont(&d->info, d->ttf.data(), off)) throw std::runtime_error("not a usable TTF/OTF font: " + path);
  d->k = stbtt_ScaleForMappingEmToPixels(&d->info, 1);
  int a, b, g, x0, y0, x1, y1;
  stbtt_GetFontVMetrics(&d->info, &a, &b, &g);
  d->asc = a * d->k; d->desc = b * d->k;
  if (stbtt_GetCodepointBox(&d->info, 'H', &x0, &y0, &x1, &y1)) d->cap = y1 * d->k;
  return slot = d;
}
static Font::Data& fallbackFont() {
  static std::shared_ptr<Font::Data> f = openFont(assetDir() + "/fonts/InterFallback-600.ttf", 0);
  return *f;
}
static Font::Data& pick(Font::Data& d, uint32_t cp) {
  if (stbtt_FindGlyphIndex(&d.info, int(cp))) return d;
  Font::Data& f = fallbackFont();
  return stbtt_FindGlyphIndex(&f.info, int(cp)) ? f : d;
}

Font::Font() : Font(sans(600)) {}
Font Font::load(const std::string& path, int index) {
  return Font(openFont(path, index));
}
Font Font::sans(int w) { return load(assetDir() + "/fonts/Sora-" + (w < 500 ? "400" : w < 700 ? "600" : "800") + ".ttf"); }
Font Font::mono(int w) { return load(assetDir() + "/fonts/JetBrainsMono-" + (w < 550 ? "400" : "700") + ".ttf"); }
float Font::ascent() const { return d_->asc; }
float Font::descent() const { return d_->desc; }
float Font::capHeight() const { return d_->cap; }
bool Font::has(uint32_t cp) const { return stbtt_FindGlyphIndex(&pick(*d_, cp).info, int(cp)) != 0; }
float Font::advance(uint32_t cp, uint32_t next) const {
  Data& d = pick(*d_, cp);
  int a, b, g = stbtt_FindGlyphIndex(&d.info, int(cp));
  stbtt_GetGlyphHMetrics(&d.info, g, &a, &b);
  if (next && &pick(*d_, next) == &d) a += stbtt_GetGlyphKernAdvance(&d.info, g, stbtt_FindGlyphIndex(&d.info, int(next)));
  return a * d.k;
}
const Path& Font::glyph(uint32_t cp) const {
  Data& d = pick(*d_, cp);
  std::lock_guard<std::mutex> l(d.m);
  auto it = d.cache.find(cp);
  if (it != d.cache.end()) return it->second;
  Path p;
  stbtt_vertex* v = nullptr;
  int n = stbtt_GetCodepointShape(&d.info, int(cp), &v);
  auto P = [&](int x, int y) { return vec2(x * d.k, -y * d.k); };
  for (int i = 0; i < n; i++) {
    if (v[i].type == STBTT_vmove) { if (i) p.close(); p.moveTo(P(v[i].x, v[i].y)); }
    else if (v[i].type == STBTT_vline) p.lineTo(P(v[i].x, v[i].y));
    else if (v[i].type == STBTT_vcurve) p.quadTo(P(v[i].cx, v[i].cy), P(v[i].x, v[i].y));
    else p.cubicTo(P(v[i].cx, v[i].cy), P(v[i].cx1, v[i].cy1), P(v[i].x, v[i].y));
  }
  if (n) p.close();
  stbtt_FreeShape(&d.info, v);
  return d.cache.emplace(cp, std::move(p)).first->second;
}

}  // namespace kinora
