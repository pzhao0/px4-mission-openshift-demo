#pragma once

#include <array>
#include <optional>

#include <gz/math/Pose3.hh>

// Gazebo cameras look along +X. Project each image corner onto world Z = 0.
inline std::optional<std::array<gz::math::Vector3d, 4>> groundFootprint(
    const gz::math::Pose3d &camera, double halfWidth, double halfHeight)
{
  const auto &origin = camera.Pos();
  if (origin.Z() <= 0)
    return std::nullopt;

  std::array<gz::math::Vector3d, 4> corners{{
      {1, halfWidth, halfHeight}, {1, -halfWidth, halfHeight},
      {1, -halfWidth, -halfHeight}, {1, halfWidth, -halfHeight}}};
  for (auto &corner : corners)
  {
    const auto ray = camera.Rot().RotateVector(corner);
    if (ray.Z() >= -1e-9)
      return std::nullopt;
    corner = origin - ray * (origin.Z() / ray.Z());
  }
  return corners;
}
