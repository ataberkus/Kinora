// "Domino" — a 3D film. One gold ball turns the lights on, topples a line of dominoes, and the last one
// wakes a field of cubes that spells KINORA. Every motion is a formula of time, so any frame can be drawn alone.
#include <kinora/kinora.h>
using namespace kinora;

const Color COBALT = "#2540ff", NIGHT = "#04050d", WHITE = "#fff6ea", YELLOW = "#ffc93c", CORAL = "#ff5c5c";
const float R = .36f;                                    // ball
const float DH = 1, DD = .14f, GAP = .42f;               // domino height, depth, spacing
const double STEP = .078, HIT = .85;                     // seconds per domino; when the ball touches the first

const char* LETTERS[7] = {"#...#.###.#...#..###..####...###.",
                          "#..#...#..##..#.#...#.#...#.#...#",
                          "#.#....#..##..#.#...#.#...#.#...#",
                          "##.....#..#.#.#.#...#.####..#####",
                          "#.#....#..#..##.#...#.#.#...#...#",
                          "#..#...#..#..##.#...#.#..#..#...#",
                          "#...#.###.#...#..###..#...#.#...#"};
const int COLS = 43, ROWS = 13, WORD = 33;
const float CELL = .5f;
const float LIGHT[3] = {.1f, .3f, .6f}, HOP[3] = {1.25f, .5f, .12f}, LOUD[3] = {1, .6f, .35f};   // per bounce
const char* PITCH[3] = {"C5", "G5", "C6"};

int main(int argc, char** argv) {
  Film film({.title = "domino"});
  const Mesh ball = Mesh::sphere(R, 72), floor = Mesh::plane(160, 160), halo = Mesh::torus(1, .012f, 160, 10),
             domino = Mesh::box(.52f, DH, DD, .035f, 3), cube = Mesh::box(CELL * .94f, 1.6f, CELL * .94f, .045f, 2);

  Material gold = Material::gold(.16f);
  gold.shader = [](Surface& s) {                         // two grooves, so the eye can see it roll
    float d = std::fabs(s.local.y) / R, g = 1 - smoothstep(.02f, .035f, std::fabs(d - .22f));
    s.color = mix(s.color, vec3(.06f, .03f, .01f), g); s.roughness += .3f * g;
  };
  auto stage = [&](World& w, float lit) {                // the cobalt studio, from dark to fully lit
    w.env = Env::studio();
    w.env.intensity = .05f + .62f * lit;
    w.background = mix(NIGHT, COBALT, lit);
    w.fogDensity = .055f; w.fogStart = 9;
    w.look.tone = Tone::Neutral; w.look.bloom = .5f; w.look.vignette = .22f;
    Material ground = Material::floor("#1c31e0", .26f, .34f);
    ground.specular = .25f;
    w.add(floor, ground);
  };

  // ---- the domino line: exact contact geometry ----
  const Path line = Path::smooth({{-24.5f, -2}, {-20.5f, 2.6f}, {-16, -2.4f}, {-12.3f, .9f}, {-9.25f, 0}});
  const int N = int(line.length() / GAP);
  std::vector<vec3> at(N), dir(N);
  for (int i = 0; i < N; i++) { vec2 t, p = line.pointAt(float(i) / (N - 1), &t); at[i] = {p.x, 0, p.y}; dir[i] = {t.x, 0, t.y}; }
  const double SLAM = HIT + (N - 1) * STEP + .3;         // the last domino hits the floor
  auto dominoes = [&](World& w, double t, int first = 0) {
    double x = (t - HIT) / STEP;
    int front = std::min(N - 1, int(std::floor(x)));
    const float touch = std::asin((GAP - DD) / DH);
    float next = 0;
    for (int i = N - 1; i >= first; i--) {
      float a = 0;
      if (x >= 0 && i == front) {
        float u = float(x - front);
        a = i < N - 1 ? touch * (.5f * u + .5f * u * u) : std::min(PI / 2, touch * (.5f * u + .5f * u * u));
      } else if (x >= 0 && i < front) a = next + std::asin(clamp((GAP * std::cos(next) - DD) / DH, -1, 1));
      next = a;
      // Tips over its front bottom edge.
      mat4 m = translate(at[i]) * facing(dir[i]) * translate(0, 0, DD / 2) * rotateX(a) * translate(0, DH / 2, -DD / 2);
      w.add(domino, Material::paint(palette({WHITE, YELLOW, CORAL}, float(i) / (N - 1))), m);
    }
  };

  // ---- the cube field: flush with the floor until the hit at t = 0.32 ----
  const vec3 src(-8.25f, 0, 0);                          // left edge of the field, where the last domino lands
  auto field = [&](World& w, double t) {
    for (int r = 0; r < ROWS; r++) for (int q = 0; q < COLS; q++) {
      vec3 p(src.x + (q + .5f) * CELL, 0, (r - (ROWS - 1) * .5f) * CELL);
      float d = length(p - src), u = float(t) - .32f - d / 12;
      int lx = q - 5, ly = r - 3;
      bool on = lx >= 0 && lx < WORD && ly >= 0 && ly < 7 && LETTERS[ly][lx] == '#';
      float h = .004f, tint = 0;
      if (u > 0) {
        h += 1.15f * std::exp(-3.4f * u) * std::fabs(std::sin(u * 7.5f)) * clamp01(u * 8);   // the wave
        if (on) { float s = spring(u - .55f, 9, .45f); h += .78f * s; tint = clamp01((u - .5f) * 3.5f); }
      }
      Material m = Material::paint(mix(Color("#1c31e0"), on ? WHITE : Color("#1c31e0"), tint));
      m.specular = mix(.25f, 1.f, tint); m.clearcoat = mix(.35f, 1.f, tint);
      w.add(cube, m, translate(p.x, h - .8f, p.z));
    }
  };

  // 1 — the drop. Each bounce switches on more light.
  const double B[4] = {.75, 1.45, 1.93, 2.25};           // moments of contact
  film.scene("dusus", 3.2, [&](Canvas& c, Clock k) {
    c.scene3d(k.t, [&](World& w, double t) {
      float lit = 0;
      for (int i = 0; i < 3; i++) lit += LIGHT[i] * ramp(t, B[i], B[i] + .22, ease::outCubic);
      stage(w, lit);
      float y = 0;
      if (t < B[0]) y = 4.9f * (1 - float(t / B[0]) * float(t / B[0]));
      else for (int i = 0; i < 3; i++) if (t >= B[i] && t < B[i + 1]) { float u = float((t - B[i]) / (B[i + 1] - B[i])); y = HOP[i] * 4 * u * (1 - u); }
      float roll = float(std::max(0.0, t - 2.4)), x = -.35f * std::sin(clamp01(roll / .45f) * PI) * .5f + 7.5f * roll * roll * roll;
      w.add(ball, gold, translate(x, R + y, 0) * rotateZ(-x / R) * rotateX(.5f));
      for (int i = 0; i < 3; i++) {
        float u = float(t - B[i]);
        if (u <= 0 || u > 1.1f) continue;
        float s = .3f + 5.2f * ease::outCubic(u / 1.1f), g = std::pow(1 - u / 1.1f, 2.f) * (3.2f - i * .8f);
        Material glow = Material::light(YELLOW, g);
        glow.color = "#1c31e0";                             // fades into the floor, not to black
        w.add(halo, glow, translate(0, .012f, 0) * rotateX(PI / 2) * scale(s)).castShadow = false;
      }
      w.sun({2.5f, 5, 3}, .25f + 2.25f * lit).softness = 1.3f;
      w.spot({0, 6, .01f}, {0, 0, 0}, 26 * (1 - .8f * lit), WHITE, 20).softness = 1.2f;
      w.cam.fov = 32;
      w.cam.pos = mix(vec3(.4f, .75f, 5.4f), vec3(-1.3f, 1.25f, 5.9f), ramp(t, .4, 3.4, ease::inOutSine));
      w.cam.target = vec3(ramp(t, 2.5, 3.4, ease::inQuad) * .9f, .62f, 0) + shake(t, .05f * std::exp(-9 * float(std::max(0.0, t - B[0]))) * float(t > B[0]), 14);
      w.cam.focus = length(w.cam.pos - vec3(0, .4f, 0)); w.cam.aperture = 1.2f;
    });
  });

  // 2 — the chain, followed at its front.
  film.scene("zincir", SLAM - .3, [&](Canvas& c, Clock k) {
    c.scene3d(k.t, [&](World& w, double t) {
      stage(w, 1);
      dominoes(w, t);
      field(w, t - (SLAM - .32));
      vec3 d0 = dir[0], home = at[0] - d0 * (R + .02f);
      float go = float(t < HIT ? (HIT - t) * -6.2 : (1 - std::exp(-3 * (t - HIT))) * -.5);
      w.add(ball, gold, translate(home + d0 * go + vec3(0, R, 0)) * facing(d0) * rotateX(go / R) * rotateZ(.5f));
      w.sun({2.5f, 5, 3}, 2.5f).softness = 1.1f;
      float f = smoothstep(0, 1, clamp01(float((t - .35) / (SLAM - .5)))) * .4f + clamp01(float((t - HIT) / STEP / N)) * .6f;
      vec2 p = line.pointAt(std::min(1.f, f + .05f));
      float a = mix(-.55f, .75f, ease::inOutSine(clamp01(float(t / SLAM))));
      w.cam.target = {p.x, .42f, p.y};
      w.cam.pos = w.cam.target + vec3(std::sin(a) * 5.2f, 1.75f + .5f * std::sin(float(t) * .9f), std::cos(a) * 5.2f);
      w.cam.fov = 34; w.cam.aperture = 1.5f;
    });
  });

  // 3 — the last domino falls; the floor answers.
  film.scene("kareler", 6.6, [&](Canvas& c, Clock k) {
    c.scene3d(k.t, [&](World& w, double t) {
      stage(w, 1);
      w.fogStart = 45;
      dominoes(w, SLAM - .32 + t, N - 16);
      field(w, t);
      // The ball comes back and sits down as the full stop.
      vec3 seat(src.x + (5 + WORD + 1.9f) * CELL, R, 3 * CELL);
      double L = 3.35;
      if (t > L - .75) {
        float y = t < L ? 6.f * (1 - float((t - L + .75) / .75) * float((t - L + .75) / .75)) : 0;
        if (t >= L && t < L + .42) { float v = float((t - L) / .42); y = .9f * 4 * v * (1 - v); }
        if (t >= L + .42 && t < L + .66) { float v = float((t - L - .42) / .24); y = .22f * 4 * v * (1 - v); }
        w.add(ball, gold, translate(seat + vec3(0, y, 0)) * rotateX(.6f) * rotateZ(.35f));
      }
      w.sun({2.5f, 5.5f, 3}, 2.5f).softness = 1.1f;
      float m = ramp(t, .25, 3.0, ease::swift), late = ramp(t, 2.6, 6.6, ease::outCubic);
      vec3 a = src + vec3(-.6f, .4f, 0);
      w.cam.target = mix(a, vec3(2.95f, 0, .15f), m);
      w.cam.pos = mix(a + vec3(3.4f, 1.3f, 4.6f), vec3(2.95f + 1.8f * (1 - late), 18.4f - 2.0f * late, 15.8f - 1.6f * late), m) + shake(t, .09f * std::exp(-6 * float(std::max(0.0, t - .3))) * float(t > .3), 13);
      w.cam.fov = 34;
      w.cam.aperture = 1.3f * (1 - m);
    });
  });

  film.audio([&](Mix& m) {
    m.music(music(film.duration(), Mood::Calm, 92, 0, 5), .8f);
    for (int i = 0; i < 3; i++) {
      float g = LOUD[i];
      m.add(B[i], sfx::impact(.7f), .6f * g);
      m.add(B[i], bell(note(PITCH[i]), 2.2), .5f * g);
    }
    m.add(2.55, sfx::whoosh(.95, .35f), .5f, .4f);
    double z = film.at("zincir");
    m.add(z + HIT - .55, sfx::whoosh(.6, .2f), .3f, -.4f);
    m.add(z + HIT, drum::rim(), 1);
    const char* scale[5] = {"C", "D", "E", "G", "A"};
    for (int i = 0; i < N; i++) {                        // the line plays itself: a climbing marimba
      int s = i / 3 + (i % 3) * 2;
      Sound n = tone(note(std::string(scale[s % 5]) + std::to_string(4 + s / 5)), .05, {.wave = Wave::Sine, .attack = .002f, .decay = .12f, .sustain = .1f, .release = .35f, .cutoff = 9000, .voices = 1}, .5f);
      m.add(z + HIT + i * STEP, n, .42f, std::sin(i * .4f) * .6f);
      m.add(z + HIT + i * STEP, sfx::click(), .3f, std::sin(i * .4f) * .6f);
    }
    double q = film.at("kareler");
    m.add(q + .3, sfx::impact(1.3f), .75f);
    m.add(q + .3, sfx::whoosh(2.0, .6f), .5f);
    for (int i = 0; i < 26; i++) m.add(q + .85 + i * .07, sfx::pop(.55f + i * .035f), .16f, -.8f + i * .062f);
    m.add(q + 1.2, sfx::shimmer(2.2), .3f);
    m.add(q + 3.35, sfx::impact(.8f), .6f, .3f);
    for (const char* n : {"C4", "G4", "C5", "E5", "G5"}) m.add(q + 3.35, bell(note(n), 3), .3f);
    m.add(q + 3.77, sfx::pop(.7f), .35f, .3f);
  });
  return film.run(argc, argv);
}
