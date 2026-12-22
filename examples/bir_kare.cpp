// "Bir Kare" — a motion design film. In Turkish "kare" means both a square and a film frame.
// 120 bpm, so every half second is a beat and every cut lands on one.
#include <kinora/kinora.h>
using namespace kinora;

const Color PINK = "#ffc9d6", RED = "#ff4124", GREEN = "#0d3b2e", YELLOW = "#ffd23f", INK = "#1d0f12", WHITE = "#fff8f4";

// The little hero: a ball that jumps once per second, with squash on landing.
void jumper(Canvas& c, Rect r, double t, Color ball, Color ground) {
  float u = fract(float(t)), h = 4 * u * (1 - u), s = std::min(r.w, r.h);
  float hit = std::exp(-14 * u) + std::exp(-14 * (1 - u)) * .6f;
  vec2 k(1 + .32f * hit, 1 - .3f * hit);
  float rad = s * .15f, floor = r.y + r.h * .8f;
  c.save();
  c.clip(Path::rect(r, s * .06f));
  c.rect({r.x, floor, r.w, r.h}, ground);
  c.fill(Path::ellipse({r.x + r.w / 2, floor + s * .035f}, rad * (1.1f - .55f * h), s * .022f), Color(0, 0, 0, .22f));
  c.fill(Path::ellipse({r.x + r.w / 2, floor - rad * k.y - h * s * .42f}, rad * k.x, rad * k.y), ball);
  c.restore();
}

int main(int argc, char** argv) {
  Film film({.title = "bir-kare"});
  const TextStyle big{.size = 150, .paint = INK, .font = Font::sans(800), .align = Align::Center, .tracking = -.03f};

  // 1 — one square lands and introduces itself.
  film.scene("bir", 3, [&](Canvas& c, Clock k) {
    c.clear(PINK);
    Comp m;
    m.add("shadow", [](Canvas& c, double) { c.fill(Path::ellipse({0, 0}, 150, 16), Color(.5f, .05f, .1f, .22f)); });
    m.find("shadow")->rig = [&](double t, Pose p) { float g = ramp(t, .12, .5, ease::inQuad); p.pos = {960, 612}; p.scale = {mix(.3f, 1.f, g), 1}; p.opacity = g; return p; };
    auto& sq = m.add("square", [](Canvas& c, double) { c.rect({-140, -280, 280, 280}, RED, 26); });
    sq.pos = Track<vec2>{{0, {960, -60}}, {.5, {960, 600}, ease::inQuad}};
    sq.rig = [](double t, Pose p) {
      float d = float(t - .5);
      float wob = d < 0 ? -.16f * ramp(t, .1, .5) : .38f * std::exp(-6 * d) * std::cos(d * 21);
      p.scale = squash(wob);
      p.rotate = .07f * std::exp(-4 * std::max(0.f, d)) * std::sin(std::max(0.f, d) * 17);
      float leave = ramp(t, 2.44, 2.92, ease::inBack);
      p.scale = p.scale * (1 + leave * 6.4f); p.pos.y += leave * 740;
      return p;
    };
    m.render(c, k.t);
    burst(c, {960, 460}, k.t - .5, INK, 12, 250, 390, 10);
    TextStyle st = big;
    maskedText(c, "Bu bir kare.", {960, 850}, st, k.t - .75, .1, .7, 1.55);
  });

  // 2 — it multiplies: 24 frames, one jump cut into pieces.
  film.scene("yirmidort", 5, [&](Canvas& c, Clock k) {
    c.clear(RED);
    float play = ramp(k.t, 2.9, 3.6, ease::swift);
    int shown = 0;
    repeatGrid(c, 8, 3, {960, 420}, {206, 206}, [&](Canvas& q, Rep r) {
      double at = .1 + r.i * .075;
      float in = spring(k.t - at, 13, .38f);
      if (in <= 0) return;
      shown++;
      // Later every frame flies into the middle one, in order: the stack becomes a flip book.
      float go = ramp(k.t, 2.9 + r.i * .012, 3.5 + r.i * .012, ease::swift);
      vec2 home((r.col - 3.5f) * 206, (r.row - 1) * 206);
      q.translate(-home.x * go, -home.y * go);
      q.rotate((1 - in) * -.5f + std::sin(go * PI) * (hash1(r.i) - .5f) * .9f);
      q.scale(in * (1 + go * 1.9f));
      q.rect({-93, -93, 186, 186}, RED, 14);          // a thin rim keeps stacked cards apart
      q.rect({-90, -90, 180, 180}, WHITE, 12);
      jumper(q, {-82, -82, 164, 164}, r.i / 24.0, RED, YELLOW);
    });
    if (k.t > 3.72) {
      c.save(); c.translate(960, 420); c.scale(2.9f);
      c.rect({-90, -90, 180, 180}, WHITE, 12);
      jumper(c, {-82, -82, 164, 164}, std::floor((k.t - 3.72) * 24) / 24, RED, YELLOW);
      c.restore();
    }
    TextStyle st = big;
    st.paint = WHITE; st.size = 112;
    if (play < .5f) {
      float a = window(k.t, .15, 3.1, .3);
      c.save(); c.alpha(a);
      TextStyle n = st; n.align = Align::Right;
      odometer(c, std::min(24.0, 1 + std::max(0.0, k.t - .1) / .075), {905, 900}, n);
      st.align = Align::Left;
      c.text("kare", {945, 900}, st);
      c.restore();
    }
    maskedText(c, "eder bir saniye.", {960, 900}, st, k.t - 3.35, .1, .6);
  });

  // 3 — three verbs of the craft, two beats each.
  film.transition(Cut::None);
  film.scene("fiil", 5, [&](Canvas& c, Clock k) {
    const double B = 1.5;
    int v = std::min(2, int(k.t / B));
    double t = k.t - v * B;
    const Color bg[3] = {GREEN, YELLOW, PINK}, fg[3] = {YELLOW, INK, INK};
    c.clear(bg[v]);
    TextStyle st = big;
    st.size = 230; st.align = Align::Left; st.paint = fg[v];
    if (v == 0) {          // draw: the word's own outline, then its fill
      Path word = c.textPath("Çiz.", {200, 640}, st);
      Stroke s; s.width = 7; s.to = ramp(t, 0, .8, ease::inOutQuad);
      float solid = ramp(t, .72, .95);
      c.save(); c.alpha(1 - solid); c.stroke(word, YELLOW, s); c.restore();
      c.save(); c.alpha(solid); c.fill(word, YELLOW); c.restore();
      Path hill = Path::smooth({{960, 700}, {1110, 420}, {1290, 640}, {1430, 300}, {1590, 560}, {1760, 380}});
      Stroke h; h.width = 26; h.to = ramp(t, .1, 1.1, ease::swift);
      c.stroke(hill, PINK, h);
      vec2 pen = hill.pointAt(h.to);
      c.circle(pen, 34 * spring(t - .05, 14, .4f), RED);
    } else if (v == 1) {   // stretch: bars that overshoot on staggered springs
      maskedText(c, "Uzat.", {200, 640}, st, t, .1, .5);
      repeatLine(c, 7, {118, 0}, [&](Canvas& q, Rep r) {
        float p = spring(t - .05 - delayOf(r, Order::Center) * .28, 11, .5f), H = (190 + 380 * hash1(r.i * 5 + 2)) * p;
        q.translate(1390, 0);
        q.rect({-42, 720 - H, 84, std::max(0.f, H)}, r.i % 3 == 1 ? RED : r.i % 3 == 2 ? GREEN : INK, 42);
      });
    } else {               // morph: one outline, four shapes
      st.size = 196;
      maskedText(c, "Dönüştür.", {150, 620}, st, t, .1, .5);
      vec2 o(1530, 545);
      Track<Path> shape{{0, Path::rect(Rect::centered(o.x, o.y, 330, 330), 24)}, {.55, Path::circle(o, 200), ease::swift}, {1.05, Path::star(o, 8, 235, 150), ease::swift}, {1.55, Path::star(o, 3, 270, 135, -PI / 2), ease::swift},
                        {2, Path::rect(Rect::centered(o.x, o.y, 330, 330), 24), ease::swift}};
      Track<Color> tint{{0, RED}, {.55, YELLOW}, {1.05, GREEN}, {1.55, INK}, {2, RED}};
      c.save();
      c.rotateAround(o, ramp(t, 0, 2, ease::inOutSine) * PI * .5f);
      c.scaleAround(o, 1 + .1f * beat(t, 120, 7));
      c.fill(shape.at(t), tint.at(t));
      c.restore();
    }
    bandWipe(c, float((t + (v ? .25 : 9)) / .5), {RED, INK, bg[v]}, v == 1 ? 0 : PI / 2);
    if (v < 2) bandWipe(c, float((t - B + .25) / .5), {RED, INK, bg[v + 1]}, v == 0 ? 0 : PI / 2);
  });

  // 4 — drops of ink run together and settle into the mark.
  film.transition(Cut::Iris, .5, ease::swift);
  film.scene("imza", 5, [&](Canvas& c, Clock k) {
    c.clear(GREEN);
    float gather = ramp(k.t, .3, 1.5, ease::swift), form = ramp(k.t, 1.25, 1.75, ease::swift), side = ramp(k.t, 2, 2.6, ease::swift);
    TextStyle name{.size = 250, .paint = WHITE, .font = Font::sans(800), .tracking = -.03f};
    const float wide = c.measure("Kinora", name).width, left = 960 - (300 + 70 + wide) / 2;   // mark + name, centred
    vec2 o(mix(960.f, left + 150, side), 500);
    Comp m;
    auto& ink = m.add("ink", [&](Canvas& q, double t) {
      for (int i = 0; i < 9; i++) {
        float a = TAU * i / 9 + float(t) * 1.3f, r = 430 * (1 - gather) * (1 + .25f * std::sin(i * 2.4f));
        q.circle(o + polar(a, r), 46 + 26 * hash1(i * 3 + 1), RED);
      }
      if (form > 0) q.fill(mix(Path::circle(o, 90), Path::rect(Rect::centered(o.x, o.y, 300, 300), 34), form), RED);
    });
    ink.goo = 46 * (1 - form) + .01f;
    ink.motionBlur = false;
    auto& frame = m.add("ball", [&](Canvas& q, double) { jumper(q, Rect::centered(0, 0, 236, 236), k.t - 2, WHITE, YELLOW); });
    frame.in = 1.75;
    frame.rig = [&](double t, Pose p) { p.pos = o; float s = spring(t, 12, .4f); p.scale = {s, s}; return p; };
    confetti(c, {960, 640}, k.t - 2.3, {YELLOW, PINK, RED, WHITE}, 170, 2300, 4);
    m.render(c, k.t);
    ring(c, {960, 500}, k.t - 1.5, YELLOW, 420, 26, .7);
    name.fx = reveal::pop(k.t - 2.3, .06);
    c.text("Kinora", {left + 370, 590}, name);
    TextStyle sub{.size = 38, .paint = PINK, .font = Font::mono(400), .align = Align::Center};
    maskedText(c, "C++ ile çizildi, kare kare.", {960, 850}, sub, k.t - 3, 0, .7);
  });

  film.audio([&](Mix& m) {
    m.music(music(film.duration(), Mood::Playful, 120, 3), .85f);
    m.add(.05, sfx::whoosh(.5, .3f), .35f);
    m.add(.5, sfx::impact(.6f), .5f);
    double y = film.at("yirmidort");
    for (int i = 0; i < 24; i++) m.add(y + .1 + i * .075, sfx::pop(.8f + i * .05f), .22f, (i % 8 - 3.5f) / 6);
    m.add(y + 2.85, sfx::whoosh(.8, .7f), .5f);
    for (int i = 0; i < 2; i++) m.add(y + 3.72 + i, sfx::pop(.6f), .4f);
    double f = film.at("fiil");
    m.add(f, sfx::shimmer(.8), .2f);
    m.add(f + 1.2, sfx::whoosh(.5, .8f), .45f); m.add(f + 2.7, sfx::whoosh(.5, .8f), .45f);
    for (int i = 0; i < 4; i++) m.add(f + 1.55 + i * .1, sfx::pop(1 + .15f * i), .25f);
    for (int i = 0; i < 3; i++) m.add(f + 3.3 + i * .5, sfx::click(), .4f);
    double s = film.at("imza");
    m.add(s + .55, sfx::riser(.95), .3f);
    m.add(s + 1.5, sfx::impact(.8f), .55f);
    for (int i = 0; i < 6; i++) m.add(s + 2.3 + i * .06, sfx::pop(1.1f + i * .12f), .35f);
    m.add(s + 2.35, sfx::shimmer(1.6), .3f);
  });
  return film.run(argc, argv);
}
