// Kinora — the film: scenes on a timeline, transitions, sound, captions, and the command line that renders it.
#pragma once
#include <functional>
#include <string>
#include <vector>
#include "audio.h"
#include "canvas.h"

namespace kinora {

struct Clock {
  double t;                    // seconds since the scene began
  double dur;                  // scene length
  double film;                 // seconds since the film began
  int frame;                   // film frame number
  float p() const { return float(t / dur); }
  double left() const { return dur - t; }
};
using SceneFn = std::function<void(Canvas&, Clock)>;

enum class Cut { None, Fade, Black, White, SlideLeft, SlideRight, SlideUp, SlideDown, Wipe, Iris, Zoom, Blur };

struct FilmSettings {
  int width = 1920, height = 1080;
  double fps = 30;
  std::string title = "film";
  Color background = Color(0, 0, 0);
  bool transparent = false;    // keeps alpha: write .mov (ProRes 4444) or .webm
};

class Film {
 public:
  explicit Film(FilmSettings s = {});
  // Scenes play in order. A transition placed between two scenes overlaps them for its length.
  Film& scene(const std::string& name, double seconds, SceneFn draw);
  Film& transition(Cut cut, double seconds = .6, Ease e = ease::inOutCubic);
  Film& overlay(std::function<void(Canvas&, double film)> draw);        // on top of everything: logo, progress
  Film& audio(std::function<void(Mix&)> build);                         // use at() to hit scene moments
  Film& caption(double from, double to, const std::string& text);       // film seconds; burnt in, and in the .srt
  Film& caption(const std::string& scene, double from, double to, const std::string& text);

  double at(const std::string& scene, double offset = 0) const;         // film time of a moment in a scene
  double duration() const;
  int width() const { return s_.width; }
  int height() const { return s_.height; }

  void draw(Canvas& c, double filmTime);                                // one finished frame
  int run(int argc, char** argv);                                       // the command line; see --help

 private:
  struct Scene { std::string name; double dur, start = 0; SceneFn fn; Cut cut = Cut::None; double cutDur = 0; Ease ease; };
  struct Caption { double a, b; std::string text; };
  void drawScene(Canvas& c, const Scene& s, double film);
  void drawCaptions(Canvas& c, double film);
  int index(const std::string& name) const;
  FilmSettings s_;
  std::vector<Scene> scenes_;
  std::vector<Caption> captions_;
  std::vector<std::function<void(Canvas&, double)>> overlays_;
  std::function<void(Mix&)> audio_;
  Cut next_ = Cut::None;
  double nextDur_ = 0;
  Ease nextEase_ = ease::inOutCubic;
};

}  // namespace kinora
