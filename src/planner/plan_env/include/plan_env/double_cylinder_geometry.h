#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace plan_env_geometry
{
inline constexpr double kPi = 3.141592653589793238462643383279502884;

struct DoubleCylinderSweepMargins
{
  bool valid{false};
  double horizontal{0.0};
  double vertical{0.0};
  double rotation{0.0};
};

// 前后对称的双圆柱在 yaw 和 yaw+pi 时完全等价，因此机身轴向
// 的差值周期是 pi，而不是 2*pi。
inline double symmetricAxisDifference(const double first,
                                      const double second)
{
  if (!std::isfinite(first) || !std::isfinite(second))
    return std::numeric_limits<double>::quiet_NaN();
  return std::abs(std::remainder(first - second, kPi));
}

inline std::array<Eigen::Vector3d, 2> doubleCylinderCenters(
    const Eigen::Vector3d& center,
    const double yaw,
    const double offset)
{
  const Eigen::Vector3d heading(std::cos(yaw), std::sin(yaw), 0.0);
  return {center + offset * heading, center - offset * heading};
}

// 比较两组“无名字”的前/后圆柱中心；圆柱交换名字不应被视为运动。
inline double unorderedCenterPairMotion(
    const std::array<Eigen::Vector3d, 2>& first,
    const std::array<Eigen::Vector3d, 2>& second)
{
  const double same =
      std::max((first[0] - second[0]).norm(),
               (first[1] - second[1]).norm());
  const double swapped =
      std::max((first[0] - second[1]).norm(),
               (first[1] - second[0]).norm());
  return std::min(same, swapped);
}

// 水平平移、垂直平移和圆柱旋转分别计算。这样旋转不会被端点
// 平移抵消，水平转向余量也不会误扩张到地面以下。
inline DoubleCylinderSweepMargins composeSweepMargins(
    const double half_horizontal_translation,
    const double half_vertical_translation,
    const double axis_change,
    const double cylinder_offset,
    const double epsilon = 1e-9)
{
  DoubleCylinderSweepMargins result;
  if (!std::isfinite(half_horizontal_translation) ||
      !std::isfinite(half_vertical_translation) ||
      !std::isfinite(axis_change) ||
      !std::isfinite(cylinder_offset) ||
      !std::isfinite(epsilon) ||
      half_horizontal_translation < 0.0 ||
      half_vertical_translation < 0.0 || axis_change < 0.0 ||
      cylinder_offset < 0.0 || epsilon < 0.0)
  {
    return result;
  }

  result.rotation =
      2.0 * cylinder_offset *
      std::sin(0.5 * std::min(axis_change, kPi));
  result.horizontal =
      half_horizontal_translation + result.rotation + epsilon;
  result.vertical = half_vertical_translation + epsilon;
  result.valid = std::isfinite(result.rotation) &&
                 std::isfinite(result.horizontal) &&
                 std::isfinite(result.vertical);
  return result;
}

// 对平面速度 v 有 |yaw_rate| <= |a| / |v|。利用加速度上界先
// 估计半个采样区间内的速度下界，再得到该半区间的轴向转角上界。
// 低速时无法稳定定义切向，便只对当前小段回退到对称轴的最坏 pi/2。
inline double conservativeAxisChangeBound(
    const double horizontal_speed,
    const double horizontal_acceleration_bound,
    const double half_interval_duration,
    const double heading_speed_threshold)
{
  if (!std::isfinite(horizontal_speed) ||
      !std::isfinite(horizontal_acceleration_bound) ||
      !std::isfinite(half_interval_duration) ||
      !std::isfinite(heading_speed_threshold) ||
      horizontal_speed < 0.0 || horizontal_acceleration_bound < 0.0 ||
      half_interval_duration < 0.0 || heading_speed_threshold < 0.0)
  {
    return std::numeric_limits<double>::quiet_NaN();
  }

  const double minimum_speed =
      horizontal_speed -
      horizontal_acceleration_bound * half_interval_duration;
  if (minimum_speed <= heading_speed_threshold)
    return 0.5 * kPi;
  if (horizontal_acceleration_bound == 0.0 ||
      half_interval_duration == 0.0)
  {
    return 0.0;
  }
  return std::min(
      0.5 * kPi,
      horizontal_acceleration_bound / minimum_speed *
          half_interval_duration);
}
}  // namespace plan_env_geometry
