#include <kinora/kinora.h>
using namespace kinora;

int main(int argc, char** argv) {
  Film film({.title = "film"});                          // 1920x1080, 30 fps unless set here

  film.scene("open", 3, [](Canvas& c, Clock k) {
    c.clear(Paint::linear({0, 0}, {0, c.h}, {{0, "#14213d"}, {1, "#0b1020"}}));
    TextStyle st{.size = 160, .paint = "#ffffff", .font = Font::sans(800), .align = Align::Center, .tracking = -.02f};
    st.fx = reveal::rise(k.t - .3);
    c.textCentered("Merhaba", c.bounds(), st);
  });

  film.transition(Cut::Fade, .5);
  film.scene("close", 3, [](Canvas& c, Clock k) {
    c.clear("#fca311");
    c.scaleAround(c.center(), spring(k.t - .4, 12, .4f));
    c.circle(c.center(), c.h * .2f, "#14213d");
  });

  film.audio([&](Mix& m) {
    m.music(music(film.duration(), Mood::Uplifting, 120));
    m.add(film.at("close", .4), sfx::pop(), .6f);
  });
  return film.run(argc, argv);
}
