// Kinora — sound: synthesised instruments and effects, file input, buses, ducking and a mastered mix.
#pragma once
#include <map>
#include <string>
#include <vector>

namespace kinora {

constexpr int RATE = 48000;

struct Sound {                 // stereo, 48 kHz
  std::vector<float> l, r;
  Sound() = default;
  explicit Sound(double seconds) : l(size_t(seconds * RATE)), r(size_t(seconds * RATE)) {}
  double duration() const { return double(l.size()) / RATE; }
  static Sound load(const std::string& path);      // WAV directly; MP3, AAC, OGG... through ffmpeg
  // Each returns *this so they chain.
  Sound& gain(float k);
  Sound& pan(float p);                             // -1 left .. 1 right
  Sound& fadeIn(double s);
  Sound& fadeOut(double s);
  Sound& lowpass(float hz, float resonance = .7f);
  Sound& highpass(float hz, float resonance = .7f);
  Sound& echo(double time, float feedback = .35f, float mix = .3f);
  Sound& reverb(float mix = .25f, float size = .7f);
  Sound& drive(float amount);
  Sound& trim(double from, double length);
  Sound& speed(float k);                           // also shifts the pitch
  Sound& mix(const Sound& s, double at, float gain = 1, float pan = 0);
};

float note(const std::string& name);                              // "A4" -> 440
std::vector<float> chord(const std::string& name, int octave = 3);  // "Am", "F", "Cmaj7", "Dm9", "Gsus4"

enum class Wave { Sine, Triangle, Saw, Square, Noise };
struct Patch {
  Wave wave = Wave::Saw;
  float attack = .01f, decay = .2f, sustain = .6f, release = .2f;
  float cutoff = 4000, cutoffEnv = 0;              // Hz, and how much the envelope opens it
  float detune = 8;                                // cents between the stacked voices
  int voices = 3;
  float sub = 0;                                   // sine one octave below
  float vibrato = 0;
};
Sound tone(float hz, double seconds, const Patch& p = {}, float velocity = .5f);
Sound pluck(float hz, double seconds = 1.2, float bright = .5f);
Sound bell(float hz, double seconds = 2);

namespace drum { Sound kick(); Sound snare(); Sound clap(); Sound hat(bool open = false); Sound rim(); }
namespace sfx {
Sound whoosh(double seconds = .6, float bright = .5f);   // peak at 60% of its length
Sound impact(float size = 1);
Sound riser(double seconds = 2);
Sound pop(float pitch = 1);
Sound tick();
Sound click();
Sound shimmer(double seconds = 2);
Sound glitch(double seconds = .3, unsigned seed = 1);
Sound typing(int letters, double perSecond, unsigned seed = 1);
}  // namespace sfx

enum class Mood { Calm, Uplifting, Driving, Dark, Playful };
// A complete backing track. `lift` is the time the drums and melody come in; it ends on its own.
Sound music(double seconds, Mood mood = Mood::Uplifting, double bpm = 110, double lift = 0, unsigned seed = 1);

class Mix {
 public:
  explicit Mix(double seconds) : length_(seconds) {}
  Mix& add(double at, const Sound& s, float gain = 1, float pan = 0, const std::string& bus = "fx");
  Mix& music(const Sound& s, float gain = .6f, double at = 0) { return add(at, s, gain, 0, "music"); }
  Mix& voice(double at, const Sound& s, float gain = 1) { return add(at, s, gain, 0, "voice"); }   // music ducks under it
  Mix& duck(const std::string& target, const std::string& by, float amount = .65f);
  double length() const { return length_; }
  bool empty() const { return bus_.empty(); }
  Sound master() const;                            // ducking, glue, limiter; peaks just under 0 dB
 private:
  double length_;
  std::map<std::string, Sound> bus_;
  struct Duck { std::string target, by; float amount; };
  std::vector<Duck> ducks_;
};

bool saveWav(const std::string& path, const Sound& s);

}  // namespace kinora
