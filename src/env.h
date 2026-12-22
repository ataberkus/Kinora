#pragma once
#include <memory>
#include <vector>
#include "kinora/scene3d.h"
namespace kinora {
// An environment prefiltered for every roughness, stored in octahedral maps.
struct BakedEnv {
  static constexpr int L = 6;
  int res[L];
  float rough[L];
  std::vector<vec3> lv[L], irr;
  int irrRes = 32;
  vec3 specular(vec3 dir, float roughness) const;
  vec3 irradiance(vec3 n) const;
};
std::shared_ptr<const BakedEnv> bakeEnv(const Env& e);
}  // namespace kinora
