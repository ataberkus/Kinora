---
name: cpp-video-engine
description: Makes videos with Kinora, a C++ video engine, in place of Three.js, WebGL or browser capture. Use whenever the user wants a new video, animation, motion design or motion graphics piece, 3D clip, logo or title animation, explainer, intro, reel or GIF, in any language (video yap, animasyon, 3D video, motion design). Also use to change a film made with it. Not for cutting or converting a video file the user supplied.
---

# Films in C++ with Kinora

The user chose this engine over Three.js. Make every new film with it: write one `.cpp`, render it to MP4, send the MP4. Do not fall back to Three.js, a browser recording or another film tool unless the user asks for one, or for something editable in the browser.

The engine is the `engine/` folder next to this file. `KINORA` below means `python3 <this folder>/engine/tools/kinora.py`.

## Steps

1. `KINORA doctor`. Without ffmpeg films come out as `.avi`.
2. Decide the film first: one idea, a beginning that hooks in the first second, an end that lands. Pick a palette of 3 to 5 colours and one type treatment for the whole film. Fix the bpm and put cuts on beats.
3. Start from the closest template or example, in the working directory: `KINORA new film.cpp --3d` or `--motion`. Read `engine/examples/domino.cpp` (3D) or `engine/examples/bir_kare.cpp` (motion design) before a first film of that kind.
4. `KINORA film.cpp --sheet 20 -o sheet.png` and look at it. It takes seconds, so do this after every change.
5. `KINORA film.cpp --still 1.2,scene@50% -o still.png` at the busiest moments, full size, and look closely: overlaps, text fit, clipped shapes, exposure.
6. One full render: `KINORA film.cpp -o film.mp4`. About 0.05 s per frame for 2D and 0.4 to 0.9 s per 3D frame at 1080p on two cores; run it in the background when it will pass a few minutes, and wait for it.
7. Later changes: edit the scene, then `--redo scene_name`. Unchanged scenes are reused. `--redo` with a changed soundtrack only: name the shortest scene.

`KINORA film.cpp --help` lists the rest: `--draft`, `--size 1080x1920`, `--scale 2`, `--fps`, `--from`, `--to`, `--srt`, `--resume`, and `.webm`, `.mov`, `.gif`, `.png`, `.wav` outputs.

## Shape of a film

```cpp
#include <kinora/kinora.h>
using namespace kinora;
int main(int argc, char** argv) {
  Film film({.width = 1920, .height = 1080, .fps = 30, .title = "ad"});
  const Mesh logo = Mesh::text("AD");                     // geometry and textures: once, out here
  film.scene("open", 4, [&](Canvas& c, Clock k) { ... });  // k.t seconds in the scene, k.p() 0..1
  film.transition(Cut::SlideLeft, .6);                    // between two scenes; overlaps them
  film.scene("end", 3, ...);
  film.caption("open", .5, 2, "Altyazı");
  film.audio([&](Mix& m) { m.music(music(film.duration(), Mood::Uplifting, 120)); m.add(film.at("end"), sfx::impact(), .6f); });
  return film.run(argc, argv);
}
```

Every frame is a pure function of time. Never keep state between frames, and never use rand(): use `hash1(i)`, `Rng(seed)`, `noise`, `fbm`.

## API in short

The headers in `engine/include/kinora/` are the full, commented reference. Look there before guessing a name.

- **Time** (`anim.h`): `ramp(t, from, to, ease::swift)`, `window(t, in, out)`, `stagger(t, i, gap, dur)`, `spring(t, speed, bounce)`, `beat(t, bpm)`, `Ease::bezier(x1,y1,x2,y2)`, `Ease::influence(out%, in%)`, `Track<T>{{0, a}, {1.2, b, ease::snappy}}.at(t)` for float, vec2, vec3, Color, Pose, Path.
- **2D** (`canvas.h`): `clear fill stroke rect circle line shadow glow image text textCentered textOnPath textPath layer matte motionBlur shade backdropBlur vignette grain`; `Path::rect circle star smooth svg polyline`; `mix(pathA, pathB, t)` morphs; `Stroke{.to = p}` draws a line on; `Paint::linear radial conic`; `reveal::rise words pop type scatter sink` go in `TextStyle::fx`. Coordinates are logical pixels (`c.w`, `c.h`), text sits on its baseline.
- **Motion design** (`motion.h`): `Comp m; auto& l = m.add("name", draw); l.pos / l.scale / l.rotate / l.opacity / l.pose = Track...; l.parent; l.matte; l.goo; l.rig = expression; l.z` with `m.cam()` for 2.5D; `m.render(c, k.t)`. Moving layers get motion blur by themselves. Helpers: `repeatLine repeatRadial repeatGrid delayOf maskedText odometer burst ring confetti bandWipe wiggle squash arcMove`.
- **3D** (`scene3d.h`): `c.scene3d(k.t, [&](World& w, double t) { ... })`. `Mesh::box sphere cylinder torus knot tube lathe extrude text terrain loadObj`, `.deform(fn)`. `Material::plastic matte metal gold chrome paint light clear screen floor`, or a `shader` lambda per pixel. `w.sun w.spot w.point`, `Env::studio dark sunset daylight neon flat`, `w.cam.orbit(...)`, `w.cam.aperture`, `w.look`, `w.particles`, `w.fogDensity`.
- **Sound** (`audio.h`): `music(seconds, Mood, bpm, lift)`, `sfx::whoosh impact riser pop tick click shimmer glitch typing`, `drum::`, `tone pluck bell`, `Sound::load(file)`, `m.voice(at, sound)` ducks the music.

## What goes wrong

- In a 3D builder use its own `t`, not `k.t`: it is called twice for motion blur.
- Blur only what moves: `c.motionBlur(...)` around a whole frame redraws still backgrounds and text 3 to 18 times per frame. Put moving things in a `Comp`, whose layers take the samples their own movement needs, or draw everything still outside `motionBlur`. The whole frame goes inside only while the camera itself moves.
- Watch a `--draft` (half size, about a third of the time) and fix what you see before the full render.
- `Material::map` images and canvases: make them outside the frame function when they do not change.
- Colours that must stay exact: `w.look.tone = Tone::Neutral`. Deep saturated floors: `specular = .25f`.
- Fog and `background`: with a far camera raise `fogStart` past the subject, or it takes the background's tint.
- Only `sun` and `spot` cast shadows, `mirror` works on one flat horizontal floor, glass does not show other glass behind it.
- Emissive `glow` above about 3 turns white. `aperture` 1 is gentle, 4 is a lot.
- Designated initialisers must follow the order in the header.
- Portrait: lay out from `c.w` and `c.h`, and check with `--size 1080x1920 --sheet`.
- Bundled fonts: `Font::sans(400|600|800)`, `Font::mono(400|700)`, Turkish, Greek and Cyrillic included. Others: `Font::load("x.ttf")`.
