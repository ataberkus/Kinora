// Kinora — 3D: meshes, materials, light, camera and look.
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "canvas.h"
#include "math.h"

namespace kinora {

struct MeshData {
  std::vector<vec3> pos, nrm;
  std::vector<vec2> uv;
  std::vector<uint32_t> idx;
  vec3 center;
  float radius = 0;
  void finish();               // call after filling the arrays by hand; computes missing normals and bounds
};

// Cheap to copy: the geometry is shared. Build once (outside the frame function), place many times.
class Mesh {
 public:
  std::shared_ptr<const MeshData> d;
  Mesh() = default;
  explicit Mesh(MeshData m);
  static Mesh plane(float w = 1, float h = 1, int segs = 1);                                   // on the ground, facing +Y
  static Mesh quad(float w = 1, float h = 1);                                                  // upright, facing +Z; for screens and images
  static Mesh box(float w = 1, float h = 1, float d = 1, float bevel = 0, int segs = 3);
  static Mesh sphere(float r = .5f, int segs = 48);
  static Mesh icosphere(float r = .5f, int level = 3, bool flat = false);
  static Mesh cylinder(float r = .5f, float h = 1, int segs = 48, float bevel = 0);
  static Mesh cone(float r = .5f, float h = 1, int segs = 48);
  static Mesh capsule(float r = .25f, float h = 1, int segs = 32);
  static Mesh torus(float r = .5f, float tube = .18f, int segs = 96, int sides = 32);
  static Mesh knot(float r = .5f, float tube = .13f, int p = 2, int q = 3, int segs = 320, int sides = 24);
  static Mesh tube(const std::vector<vec3>& path, float r, int sides = 12, bool closed = false);  // smooth through the points
  static Mesh lathe(const std::vector<vec2>& profile, int segs = 64);                          // profile (radius, y), bottom to top
  static Mesh extrude(const Path& shape, float depth, float bevel = 0, int bevelSegs = 3);     // 2D path (y down) to a solid, centred in depth
  static Mesh text(const std::string& s, const Font& font = Font::sans(800), float size = 1, float depth = .25f, float bevel = .02f, float tracking = 0);  // centred
  static Mesh terrain(float w, float d, int segs, const std::function<float(float x, float z)>& height);
  static Mesh loadObj(const std::string& path);
  Mesh deform(const std::function<vec3(vec3 p, vec3 n)>& fn) const;                            // moves vertices, recomputes smooth normals
  Mesh transformed(const mat4& m) const;
  static Mesh merge(const std::vector<Mesh>& parts);
};

// What a material's `shader` can read and change for every pixel. Colours here are linear.
struct Surface {
  vec3 world, local, normal, view;
  vec2 uv;
  vec3 color, emissive;
  float metallic, roughness, alpha;
  double t;
};

struct Material {
  Color color = Color(.8f, .8f, .8f);
  float metallic = 0, roughness = .5f;
  float specular = 1;                // reflectivity of non-metals; lower keeps deep colours deep
  Color emissive = Color(0, 0, 0);
  float glow = 1;                    // strength of emissive; above 1 it blooms
  float opacity = 1;
  float clearcoat = 0;               // glossy varnish on top
  float glass = 0;                   // 0..1, refracts what is behind it; roughness frosts it
  float mirror = 0;                  // flat horizontal floors only: real reflections of the scene
  float sheen = 0;                   // soft light edge: fabric, dust
  bool doubleSided = false, unlit = false;
  Texture map;
  vec2 mapScale = {1, 1};
  bool mapEmissive = false;          // the map lights itself: phone and TV screens
  std::function<void(Surface&)> shader;

  static Material plastic(Color c, float rough = .35f) { Material m; m.color = c; m.roughness = rough; return m; }
  static Material matte(Color c) { return plastic(c, .85f); }
  static Material metal(Color c, float rough = .25f) { Material m; m.color = c; m.metallic = 1; m.roughness = rough; return m; }
  static Material gold(float rough = .2f) { return metal(Color(1.f, .78f, .34f), rough); }
  static Material chrome(float rough = .04f) { return metal(Color(.95f, .96f, .97f), rough); }
  static Material paint(Color c) { Material m = plastic(c, .45f); m.clearcoat = 1; return m; }
  static Material light(Color c, float strength = 2.5f) { Material m; m.color = Color(0, 0, 0); m.emissive = c; m.glow = strength; return m; }
  static Material clear(Color tint = Color(1, 1, 1), float rough = 0) { Material m; m.color = tint; m.glass = 1; m.roughness = rough; return m; }
  static Material screen(const Texture& t, float brightness = 1) { Material m; m.color = Color(0, 0, 0); m.map = t; m.mapEmissive = true; m.emissive = Color(1, 1, 1); m.glow = brightness; m.roughness = .15f; return m; }
  static Material floor(Color c, float mirror = .5f, float rough = .2f) { Material m = plastic(c, rough); m.mirror = mirror; return m; }
};

struct Instance {
  Mesh mesh;
  Material mat;
  mat4 xf;
  bool castShadow = true, receiveShadow = true, visible = true;
};

struct Light {
  enum Kind { Sun, Point, Spot } kind = Sun;
  vec3 pos{0, 5, 0}, dir{0, -1, 0};
  Color color = Color(1, 1, 1);
  float intensity = 1, range = 0;    // range 0 = unlimited
  float angle = 35, blend = .4f;     // spot: half angle in degrees, softness of the rim
  float softness = 1;                // shadow softness
  bool shadow = false;
};

struct Camera {
  vec3 pos{0, 1, 5}, target{0, 0, 0}, up{0, 1, 0};
  float fov = 35, roll = 0;          // vertical degrees; in portrait frames the fov is the horizontal one
  float nearPlane = .05f;
  float focus = 0;                   // distance in focus; 0 = distance to the target
  float aperture = 0;                // depth of field: 0 off, 1 gentle, 4 strong
  Camera& orbit(vec3 center, float distance, float yawDeg, float pitchDeg) {
    float y = rad(yawDeg), p = rad(pitchDeg);
    target = center; pos = center + vec3(std::sin(y) * std::cos(p), std::sin(p), std::cos(y) * std::cos(p)) * distance;
    return *this;
  }
};

struct Softbox { vec3 dir; float w, h; Color color; float intensity; float edge = .08f; };  // w, h: half size as seen from the centre

// Light and reflections from all around.
struct Env {
  Color top = "#8fa3b8", horizon = "#c9d3dd", bottom = "#5a5f66";
  float sky = 1;                     // strength of the gradient
  std::vector<Softbox> boxes;
  std::string hdr;                   // path of an equirectangular .hdr, replaces the gradient
  float intensity = 1;
  float rotation = 0;                // degrees around Y, free to animate
  static Env studio();               // neutral, big softboxes: products, logos
  static Env dark();                 // black room with rim lights: dramatic
  static Env sunset();
  static Env daylight();
  static Env neon(Color a = "#ff2d78", Color b = "#2d7bff");
  static Env flat(Color c, float strength = 1);
};

struct Particle { vec3 pos; float size; Color color; float intensity = 1; };

enum class Tone { Aces, Neutral, None };   // Neutral keeps brand colours true
struct Look {
  float exposure = 1;
  Tone tone = Tone::Aces;
  float bloom = .35f, bloomThreshold = 1;
  float motionBlur = 1;              // 0 off, 1 natural
  float occlusion = 1;               // soft contact darkening
  float occlusionRadius = .5f;
  float contrast = 1, saturation = 1, temperature = 0;   // temperature -1 cold .. 1 warm
  float vignette = 0, aberration = 0;
};

struct World {
  Camera cam;
  Env env = Env::studio();
  Look look;
  std::vector<Instance> items;
  std::vector<Light> lights;
  std::vector<Particle> particles;
  bool additive = true;                       // particles add light; false = they cover
  Paint background = Color(.05f, .06f, .08f);  // flat or gradient (0..1 space, y down); alpha 0 = see the canvas below
  bool showEnv = false;                       // show the environment instead of the background
  float fogDensity = 0, fogStart = 0;          // distance haze
  Color fog = Color(0, 0, 0, 0);               // alpha 0 = fades into the background: endless studio floor
  Rect viewport;                              // empty = whole canvas
  double time = 0;                            // set by the engine

  Instance& add(const Mesh& m, const Material& mat, const mat4& xf = {}) { items.push_back({m, mat, xf}); return items.back(); }
  Light& sun(vec3 from, float intensity = 3, Color c = Color(1, 1, 1), bool shadow = true) {
    Light l; l.kind = Light::Sun; l.dir = normalize(-from); l.intensity = intensity; l.color = c; l.shadow = shadow; lights.push_back(l); return lights.back();
  }
  Light& point(vec3 pos, float intensity = 10, Color c = Color(1, 1, 1)) {
    Light l; l.kind = Light::Point; l.pos = pos; l.intensity = intensity; l.color = c; lights.push_back(l); return lights.back();
  }
  Light& spot(vec3 pos, vec3 target, float intensity = 40, Color c = Color(1, 1, 1), float angle = 30) {
    Light l; l.kind = Light::Spot; l.pos = pos; l.dir = normalize(target - pos); l.intensity = intensity; l.color = c; l.angle = angle; l.shadow = true; lights.push_back(l); return lights.back();
  }
};

// Renders to premultiplied sRGB floats. `before` is the same scene a moment earlier, for motion blur.
void renderWorld(const World& now, const World* before, int w, int h, const RenderOptions& opt, std::vector<float>& out);

}  // namespace kinora
