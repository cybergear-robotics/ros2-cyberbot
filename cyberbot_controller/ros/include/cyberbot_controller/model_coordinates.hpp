#pragma once

#include <array>
#include <cstddef>
#include <body_kinematics.h>

namespace cyberbot_controller
{
// Linkages invert body_kinematics_model_joints. SDF wheel axes are +Y/-Y;
// rolling toward the core's physical forward (-X) requires -Y angular velocity.
inline constexpr std::array<float, 6> model_direction{1, -1, -1, 1, -1, 1};
inline constexpr std::array<float, 6> model_zero{
  0.00691612f, -0.00130149f, -0.00294486f, -0.00176296f, 0, 0};

inline float model_to_logical_position(size_t index, double position)
{
  return model_direction[index] * (position - model_zero[index]);
}

inline bool logical_to_model_linkage(const float logical[4], std::array<double, 4> & model)
{
  body_model_joints_t left{}, right{};
  if (!body_kinematics_model_joints(logical[0], logical[1], false, &left) ||
    !body_kinematics_model_joints(logical[2], logical[3], true, &right)) {return false;}
  model = {left.front_rad, left.back_rad, right.front_rad, right.back_rad};
  return true;
}
}  // namespace cyberbot_controller
