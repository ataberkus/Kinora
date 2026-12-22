#include <kinora/kinora.h>
using namespace kinora;

int main(int argc, char** argv) {
  Film film({.title = "film-3d"});
  // Geometry is built once and placed as often as needed.
  const Mesh title = Mesh::text("KINORA"), knot = Mesh::knot(), ground = Mesh::plane(80, 80);

  film.scene("hero", 5, [&](Canvas& c, Clock k) {
    // The builder must depend only on `t`: the engine calls it twice per frame to get motion blur.
    c.scene3d(k.t, [&](World& w, double t) {
      w.background = "#e8ecf1";
      w.fogDensity = .08f; w.fogStart = 8;
      w.add(ground, Material::floor("#dfe4ea", .4f));
      w.add(title, Material::paint("#ff5a36"), translate(0, .75f, 0) * rotateX(-PI / 2 * (1 - spring(t - .3, 9, .4f))));
      w.add(knot, Material::gold(), translate(3.f, .7f, .5f) * rotateY(float(t) * 1.5f));
      w.sun({3, 6, 4}, 2.3f);
      w.look.tone = Tone::Neutral;                       // keeps the colours you picked
      w.cam.orbit({.9f, .6f, 0}, 9.6f - float(t) * .3f, mix(-18.f, 14.f, ramp(t, 0, 5, ease::inOutSine)), 12);
      w.cam.aperture = 1;
    });
  });

  film.audio([&](Mix& m) {
    m.music(music(film.duration(), Mood::Calm, 96));
    m.add(.5, sfx::impact(.7f), .6f);
  });
  return film.run(argc, argv);
}
