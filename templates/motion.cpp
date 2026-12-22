#include <kinora/kinora.h>
using namespace kinora;

int main(int argc, char** argv) {
  Film film({.title = "film-motion"});
  const Color BG = "#1b1f3b", A = "#ff6b6b", B = "#ffe66d", W = "#ffffff";

  film.scene("intro", 4, [&](Canvas& c, Clock k) {
    c.clear(BG);
    Comp m;                                              // layers, back to front
    m.add("rig").pos = Track<vec2>{{0, {c.w / 2, c.h * .42f}}};          // a null: moves its children
    auto& disc = m.add("disc", [&](Canvas& q, double) { q.circle({0, 0}, 150, A); });
    disc.parent = "rig";
    disc.scale = Track<vec2>{{0, {0, 0}}, {.6, {1, 1}, ease::punch}, {3.2, {1, 1}}, {3.7, {0, 0}, ease::anticipate}};
    auto& tri = m.add("shape", [&](Canvas& q, double t) {
      Track<Path> shape{{.6, Path::circle({0, 0}, 60)}, {1.2, Path::star({0, 0}, 5, 95, 45), ease::swift}, {2, Path::rect({-65, -65, 130, 130}, 14), ease::swift}};
      q.fill(shape.at(t), B);
    });
    tri.parent = "disc";                                 // inherits the disc's scale
    tri.rig = [](double t, Pose p) { p.rotate = float(t) * .8f; p.pos = wiggle(t, 1.5f, 10); return p; };
    m.render(c, k.t);
    ring(c, {c.w / 2, c.h * .42f}, k.t - .45, B, 330);
    TextStyle st{.size = 96, .paint = W, .font = Font::sans(800), .align = Align::Center};
    maskedText(c, "Hareket tasarımı", {c.w / 2, c.h * .8f}, st, k.t - .8, .1, .8, 2.4);
  });

  film.audio([&](Mix& m) {
    m.music(music(film.duration(), Mood::Playful, 120));
    m.add(.05, sfx::whoosh(.5), .4f);
    m.add(.45, sfx::pop(), .6f);
  });
  return film.run(argc, argv);
}
