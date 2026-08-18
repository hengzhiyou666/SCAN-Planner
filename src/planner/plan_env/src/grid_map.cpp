#include "plan_env/grid_map.h"
#include "plan_env/double_cylinder_geometry.h"
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace
{
struct EnvelopeOffsetKey
{
  std::array<std::int64_t, 7> values{};

  bool operator==(const EnvelopeOffsetKey& other) const
  {
    return values == other.values;
  }
};

struct EnvelopeOffsetKeyHash
{
  std::size_t operator()(const EnvelopeOffsetKey& key) const
  {
    std::size_t seed = 0;
    for (const auto value : key.values)
    {
      seed ^= std::hash<std::int64_t>{}(value) + 0x9e3779b9U +
              (seed << 6U) + (seed >> 2U);
    }
    return seed;
  }
};

struct CachedEnvelopeOffsets
{
  bool valid{false};
  std::vector<Eigen::Vector3i> offsets;
};

bool voxelIndexLess(const Eigen::Vector3i& lhs, const Eigen::Vector3i& rhs)
{
  if (lhs.x() != rhs.x())
    return lhs.x() < rhs.x();
  if (lhs.y() != rhs.y())
    return lhs.y() < rhs.y();
  return lhs.z() < rhs.z();
}

bool voxelIndexEqual(const Eigen::Vector3i& lhs, const Eigen::Vector3i& rhs)
{
  return lhs.x() == rhs.x() && lhs.y() == rhs.y() && lhs.z() == rhs.z();
}

void sortAndUniqueVoxelIndices(std::vector<Eigen::Vector3i>* indices)
{
  if (!indices)
    return;
  std::sort(indices->begin(), indices->end(), voxelIndexLess);
  indices->erase(
      std::unique(indices->begin(), indices->end(), voxelIndexEqual),
      indices->end());
}

const CachedEnvelopeOffsets& getCachedEnvelopeOffsets(
    const Eigen::Vector3d& center,
    const double horizontal_radius,
    const double down_height,
    const double up_height,
    const double voxel_resolution)
{
  constexpr double kKeyScale = 1e9;
  constexpr long long kMaximumCandidateVoxelCount = 5000000;
  constexpr std::size_t kMaximumCacheEntries = 64;
  static thread_local std::unordered_map<
      EnvelopeOffsetKey, CachedEnvelopeOffsets, EnvelopeOffsetKeyHash> cache;

  const Eigen::Array3d base_index =
      (center.array() / voxel_resolution).floor();
  const Eigen::Array3d phase =
      center.array() - base_index * voxel_resolution;
  const double maximum_key_value =
      static_cast<double>(std::numeric_limits<std::int64_t>::max()) /
      kKeyScale;
  const std::array<double, 7> key_inputs{
      voxel_resolution, horizontal_radius, down_height, up_height,
      phase.x(), phase.y(), phase.z()};
  static thread_local const CachedEnvelopeOffsets invalid_offsets;
  for (const double value : key_inputs)
  {
    if (!std::isfinite(value) || std::abs(value) > maximum_key_value)
      return invalid_offsets;
  }
  const auto quantize = [](const double value) {
    return static_cast<std::int64_t>(std::llround(value * kKeyScale));
  };
  EnvelopeOffsetKey key;
  key.values = {quantize(voxel_resolution), quantize(horizontal_radius),
                quantize(down_height), quantize(up_height),
                quantize(phase.x()), quantize(phase.y()),
                quantize(phase.z())};
  const auto existing = cache.find(key);
  if (existing != cache.end())
    return existing->second;

  if (cache.size() >= kMaximumCacheEntries)
    cache.clear();

  CachedEnvelopeOffsets generated;
  const Eigen::Vector3d minimum(
      center.x() - horizontal_radius,
      center.y() - horizontal_radius,
      center.z() - down_height);
  const Eigen::Vector3d maximum(
      center.x() + horizontal_radius,
      center.y() + horizontal_radius,
      center.z() + up_height);
  Eigen::Vector3i first_offset;
  Eigen::Vector3i last_offset;
  long long candidate_count = 1;
  for (int axis = 0; axis < 3; ++axis)
  {
    const double first = std::floor(minimum(axis) / voxel_resolution) -
                         base_index(axis);
    const double last = std::floor(maximum(axis) / voxel_resolution) -
                        base_index(axis);
    if (!std::isfinite(first) || !std::isfinite(last) ||
        first < static_cast<double>(std::numeric_limits<int>::min()) ||
        last > static_cast<double>(std::numeric_limits<int>::max()) ||
        last < first)
    {
      return cache.emplace(key, std::move(generated)).first->second;
    }
    first_offset(axis) = static_cast<int>(first);
    last_offset(axis) = static_cast<int>(last);
    const long long span = static_cast<long long>(last_offset(axis)) -
                           static_cast<long long>(first_offset(axis)) + 1;
    if (span <= 0 || candidate_count > kMaximumCandidateVoxelCount / span)
      return cache.emplace(key, std::move(generated)).first->second;
    candidate_count *= span;
  }

  generated.offsets.reserve(static_cast<std::size_t>(candidate_count));
  const double radius_squared = horizontal_radius * horizontal_radius;
  for (long long dx = first_offset.x(); dx <= last_offset.x(); ++dx)
  {
    const double voxel_min_x =
        (base_index.x() + static_cast<double>(dx)) * voxel_resolution;
    const double closest_x =
        std::clamp(center.x(), voxel_min_x, voxel_min_x + voxel_resolution);
    const double delta_x = closest_x - center.x();
    for (long long dy = first_offset.y(); dy <= last_offset.y(); ++dy)
    {
      const double voxel_min_y =
          (base_index.y() + static_cast<double>(dy)) * voxel_resolution;
      const double closest_y = std::clamp(
          center.y(), voxel_min_y, voxel_min_y + voxel_resolution);
      const double delta_y = closest_y - center.y();
      if (delta_x * delta_x + delta_y * delta_y > radius_squared)
        continue;
      for (long long dz = first_offset.z(); dz <= last_offset.z(); ++dz)
      {
        const double voxel_min_z =
            (base_index.z() + static_cast<double>(dz)) * voxel_resolution;
        const double voxel_max_z = voxel_min_z + voxel_resolution;
        if (voxel_max_z < minimum.z() || voxel_min_z > maximum.z())
          continue;
        generated.offsets.emplace_back(static_cast<int>(dx),
                                       static_cast<int>(dy),
                                       static_cast<int>(dz));
      }
    }
  }
  generated.valid = true;
  return cache.emplace(key, std::move(generated)).first->second;
}

template <typename T>
void load_parameter(rclcpp::Node *node, const std::string &name, T &value, const T &default_value)
{
  if (!node->has_parameter(name))
    node->declare_parameter<T>(name, default_value);
  node->get_parameter(name, value);
}

std::chrono::nanoseconds periodFromFrequency(double frequency)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / frequency));
}

bool buildCorridorOffsets(double negative_extent, double positive_extent, double resolution,
                          std::vector<double>& offsets)
{
  constexpr double kMaxOffsetCount = 1000000.0;
  offsets.clear();

  const double negative_count = std::ceil(negative_extent / resolution);
  const double positive_count = std::ceil(positive_extent / resolution);
  if (!std::isfinite(negative_count) || !std::isfinite(positive_count) ||
      negative_count > kMaxOffsetCount || positive_count > kMaxOffsetCount)
    return false;

  const std::size_t negative_steps = static_cast<std::size_t>(negative_count);
  const std::size_t positive_steps = static_cast<std::size_t>(positive_count);
  offsets.reserve(negative_steps + positive_steps + 1);

  for (std::size_t step = negative_steps; step > 0; --step)
    offsets.push_back(-negative_extent * static_cast<double>(step) /
                      static_cast<double>(negative_steps));

  offsets.push_back(0.0);

  for (std::size_t step = 1; step <= positive_steps; ++step)
    offsets.push_back(positive_extent * static_cast<double>(step) /
                      static_cast<double>(positive_steps));

  return true;
}

const char* rawVoxelStateName(class4_GridMap3D::RawVoxelState state)
{
  switch (state)
  {
    case class4_GridMap3D::RawVoxelState::FREE:
      return "free";
    case class4_GridMap3D::RawVoxelState::OCCUPIED:
      return "occupied";
    case class4_GridMap3D::RawVoxelState::UNKNOWN:
      return "unknown";
    case class4_GridMap3D::RawVoxelState::OUTSIDE:
      return "outside";
  }
  return "invalid";
}
}  // namespace

class4_GridMap3D::DirectCorridorCrossSectionResult
class4_GridMap3D::checkRawOccupiedSphere(
    const Eigen::Vector3d& center, const double radius) const
{
  DirectCorridorCrossSectionResult result;
  if (!center.allFinite() || !std::isfinite(radius) || radius < 0.0 ||
      !std::isfinite(mp_.resolution_) || mp_.resolution_ <= 0.0)
    return result;

  const Eigen::Vector3d minimum = center - Eigen::Vector3d::Constant(radius);
  const Eigen::Vector3d maximum = center + Eigen::Vector3d::Constant(radius);

  // 近障保护只回答“已知地图中，球内是否存在实际占据体素”。球心位于
  // ground_height以下、球体部分越出地图、UNKNOWN或地图外空间都不等价于
  // 障碍物；仅检查球体与当前有效地图、地面以上空间的交集。
  Eigen::Vector3d clipped_minimum = minimum.cwiseMax(mp_.map_min_boundary_);
  clipped_minimum.z() = std::max(clipped_minimum.z(), mp_.ground_height_);
  Eigen::Vector3d clipped_maximum = maximum.cwiseMin(mp_.map_max_boundary_);
  constexpr double kUpperBoundaryEpsilon = 1e-9;
  clipped_maximum.array() -= kUpperBoundaryEpsilon;
  if ((clipped_minimum.array() > clipped_maximum.array()).any())
  {
    result.valid = true;
    result.clear = true;
    result.blocked_state = RawVoxelState::FREE;
    return result;
  }

  Eigen::Vector3i first_index;
  Eigen::Vector3i last_index;
  for (int axis = 0; axis < 3; ++axis)
  {
    first_index(axis) =
        static_cast<int>(std::floor(clipped_minimum(axis) / mp_.resolution_));
    last_index(axis) =
        static_cast<int>(std::floor(clipped_maximum(axis) / mp_.resolution_));
    first_index(axis) = std::max(first_index(axis), mp_.map_bound_min_idx_(axis));
    last_index(axis) = std::min(last_index(axis), mp_.map_bound_max_idx_(axis));
  }

  const double radius_squared = radius * radius;
  for (int x = first_index.x(); x <= last_index.x(); ++x)
  {
    for (int y = first_index.y(); y <= last_index.y(); ++y)
    {
      for (int z = first_index.z(); z <= last_index.z(); ++z)
      {
        const Eigen::Vector3i index(x, y, z);
        const Eigen::Vector3d voxel_minimum =
            index.cast<double>() * mp_.resolution_;
        const Eigen::Vector3d voxel_maximum =
            voxel_minimum + Eigen::Vector3d::Constant(mp_.resolution_);
        if (voxel_maximum.z() <= mp_.ground_height_)
          continue;
        const Eigen::Vector3d closest = center.cwiseMax(voxel_minimum)
                                             .cwiseMin(voxel_maximum);
        if ((closest - center).squaredNorm() > radius_squared + 1e-12)
          continue;

        const Eigen::Vector3d voxel_center =
            voxel_minimum + Eigen::Vector3d::Constant(0.5 * mp_.resolution_);
        const RawVoxelState state = queryRawVoxel(voxel_center);
        if (state != RawVoxelState::OCCUPIED)
          continue;

        result.valid = true;
        result.clear = false;
        result.blocked_position = closest;
        result.blocked_state = state;
        return result;
      }
    }
  }

  result.valid = true;
  result.clear = true;
  result.blocked_state = RawVoxelState::FREE;
  return result;
}

class4_GridMap3D::RawVoxelState class4_GridMap3D::queryRawVoxel(
    const Eigen::Vector3d& position) const
{
  if (md_.occupancy_buffer_.empty() || !position.allFinite())
    return RawVoxelState::OUTSIDE;

  for (int dimension = 0; dimension < 3; ++dimension)
  {
    if (position(dimension) < mp_.map_min_boundary_(dimension) ||
        position(dimension) >= mp_.map_max_boundary_(dimension))
      return RawVoxelState::OUTSIDE;
  }

  Eigen::Vector3i index;
  for (int dimension = 0; dimension < 3; ++dimension)
    index(dimension) = static_cast<int>(std::floor(position(dimension) * mp_.resolution_inv_));

  if ((index.array() < mp_.map_bound_min_idx_.array()).any() ||
      (index.array() > mp_.map_bound_max_idx_.array()).any())
    return RawVoxelState::OUTSIDE;

  Eigen::Vector3i local_index;
  for (int dimension = 0; dimension < 3; ++dimension)
  {
    local_index(dimension) = index(dimension) % mp_.map_voxel_num_(dimension);
    if (local_index(dimension) < 0)
      local_index(dimension) += mp_.map_voxel_num_(dimension);
  }

  const int address = local_index(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
                      local_index(1) * mp_.map_voxel_num_(2) + local_index(2);
  const double occupancy = md_.occupancy_buffer_[address];
  if (!std::isfinite(occupancy))
    return RawVoxelState::UNKNOWN;
  if (occupancy < mp_.clamp_min_log_ - 1e-3)
    return RawVoxelState::UNKNOWN;
  if (occupancy > mp_.min_occupancy_log_)
    return RawVoxelState::OCCUPIED;
  return RawVoxelState::FREE;
}

class4_GridMap3D::DirectCorridorCrossSectionResult
class4_GridMap3D::checkDirectCorridorCrossSection(
    const Eigen::Vector3d& center,
    const double yaw,
    const DirectCorridorParams& params) const
{
  DirectCorridorCrossSectionResult result;
  const bool finite_params = std::isfinite(params.left_width) &&
                             std::isfinite(params.right_width) &&
                             std::isfinite(params.up_height) &&
                             std::isfinite(params.down_height) &&
                             std::isfinite(params.resolution);
  if (md_.occupancy_buffer_.empty() || !center.allFinite() ||
      !std::isfinite(yaw) || !finite_params || params.left_width < 0.0 ||
      params.right_width < 0.0 || params.up_height < 0.0 ||
      params.down_height < 0.0 || params.resolution <= 0.0)
  {
    return result;
  }

  // 机器人中心本身低于地图地面时，最终getInflateOccupancy会把它视为
  // 地图外。A*规划期必须采用同样语义；仅“机体包络伸到地面以下”的部分
  // 才允许裁剪，不能放行一个位于地下的中心点。
  if (center.z() < mp_.ground_height_ - 1e-9)
  {
    result.valid = true;
    result.clear = false;
    result.blocked_position = center;
    result.blocked_state = RawVoxelState::OUTSIDE;
    return result;
  }

  std::vector<double> lateral_offsets;
  std::vector<double> vertical_offsets;
  if (!buildCorridorOffsets(params.right_width, params.left_width,
                            params.resolution, lateral_offsets) ||
      !buildCorridorOffsets(params.down_height, params.up_height,
                            params.resolution, vertical_offsets))
  {
    return result;
  }

  const Eigen::Vector3d lateral_axis(-std::sin(yaw), std::cos(yaw), 0.0);
  for (const double lateral_offset : lateral_offsets)
  {
    for (const double vertical_offset : vertical_offsets)
    {
      Eigen::Vector3d sample = center + lateral_offset * lateral_axis;
      sample.z() += vertical_offset;

      // Match checkDirectCorridor exactly: volume below physical ground is
      // ignored; occupied and outside voxels are always unsafe; unknown is
      // controlled explicitly by the same parameter.
      if (sample.z() < mp_.ground_height_)
        continue;

      const RawVoxelState state = queryRawVoxel(sample);
      const bool blocked = state == RawVoxelState::OCCUPIED ||
                           state == RawVoxelState::OUTSIDE ||
                           (state == RawVoxelState::UNKNOWN &&
                            params.unknown_is_obstacle);
      if (!blocked)
        continue;

      result.valid = true;
      result.clear = false;
      result.blocked_position = sample;
      result.blocked_state = state;
      return result;
    }
  }

  result.valid = true;
  result.clear = true;
  return result;
}

class4_GridMap3D::DirectCorridorCrossSectionResult
class4_GridMap3D::checkDirectCorridorSafetyEnvelope(
    const Eigen::Vector3d& center,
    const DirectCorridorParams& params,
    const double centerline_deviation_margin,
    const double discretization_epsilon) const
{
  DirectCorridorCrossSectionResult result;
  const bool finite_params = std::isfinite(params.left_width) &&
                             std::isfinite(params.right_width) &&
                             std::isfinite(params.up_height) &&
                             std::isfinite(params.down_height) &&
                             std::isfinite(params.resolution) &&
                             std::isfinite(centerline_deviation_margin) &&
                             std::isfinite(discretization_epsilon);
  if (md_.occupancy_buffer_.empty() || !center.allFinite() ||
      !finite_params || params.left_width < 0.0 ||
      params.right_width < 0.0 || params.up_height < 0.0 ||
      params.down_height < 0.0 || params.resolution <= 0.0 ||
      centerline_deviation_margin < 0.0 || discretization_epsilon < 0.0)
  {
    return result;
  }

  // The final inflated-body collision query treats a robot center below the
  // physical ground as outside the map.  Keep the A* safety envelope
  // consistent: only the part of a body envelope extending below ground may
  // be clipped; the center itself may not be underground.
  if (center.z() < mp_.ground_height_ - 1e-9)
  {
    result.valid = true;
    result.clear = false;
    result.blocked_position = center;
    result.blocked_state = RawVoxelState::OUTSIDE;
    return result;
  }

  const double horizontal_radius =
      std::max(params.left_width, params.right_width) +
      centerline_deviation_margin + discretization_epsilon;
  const double down_height = params.down_height +
                             centerline_deviation_margin +
                             discretization_epsilon;
  const double up_height = params.up_height +
                           centerline_deviation_margin +
                           discretization_epsilon;
  if (!std::isfinite(horizontal_radius) || !std::isfinite(down_height) ||
      !std::isfinite(up_height))
  {
    return result;
  }

  const double envelope_lower_z =
      std::max(center.z() - down_height, mp_.ground_height_);
  const double envelope_upper_z = center.z() + up_height;
  // The entire requested volume is below physical ground and is deliberately
  // ignored, matching checkDirectCorridor and checkDirectCorridorCrossSection.
  if (envelope_upper_z < mp_.ground_height_ - discretization_epsilon)
  {
    result.valid = true;
    result.clear = true;
    return result;
  }

  const double voxel_resolution = mp_.resolution_;
  if (!std::isfinite(voxel_resolution) || voxel_resolution <= 0.0)
    return result;

  constexpr double kMaximumIndexMagnitude = 1e9;
  Eigen::Matrix<long long, 3, 1> base_index;
  for (int axis = 0; axis < 3; ++axis)
  {
    const double index_value = std::floor(center(axis) / voxel_resolution);
    if (!std::isfinite(index_value) ||
        std::abs(index_value) > kMaximumIndexMagnitude)
      return result;
    base_index(axis) = static_cast<long long>(index_value);
  }

  const double clipped_down_height = center.z() - envelope_lower_z;
  if (params.enabled)
  {
    const auto& raw_offsets = getCachedEnvelopeOffsets(
        center, horizontal_radius, clipped_down_height, up_height,
        voxel_resolution);
    if (!raw_offsets.valid)
      return result;
    for (const auto& offset : raw_offsets.offsets)
    {
      const long long x_index = base_index.x() + offset.x();
      const long long y_index = base_index.y() + offset.y();
      const long long z_index = base_index.z() + offset.z();
      const double voxel_min_x =
          static_cast<double>(x_index) * voxel_resolution;
      const double voxel_max_x = voxel_min_x + voxel_resolution;
      const double closest_x =
          std::clamp(center.x(), voxel_min_x, voxel_max_x);
      const double voxel_min_y =
          static_cast<double>(y_index) * voxel_resolution;
      const double voxel_max_y = voxel_min_y + voxel_resolution;
      const double closest_y =
          std::clamp(center.y(), voxel_min_y, voxel_max_y);
      const double voxel_min_z =
          static_cast<double>(z_index) * voxel_resolution;
      const double voxel_max_z = voxel_min_z + voxel_resolution;
      if (voxel_max_z <= mp_.ground_height_)
        continue;

      // Occupancy is constant inside one raw voxel. Query its center while the
      // cached membership list was built with exact voxel-AABB/cylinder
      // intersection, so no voxel can hide between sampling lattices.
      const Eigen::Vector3d voxel_center(
          voxel_min_x + 0.5 * voxel_resolution,
          voxel_min_y + 0.5 * voxel_resolution,
          voxel_min_z + 0.5 * voxel_resolution);
      const RawVoxelState state = queryRawVoxel(voxel_center);
      const bool blocked = state == RawVoxelState::OCCUPIED ||
                           state == RawVoxelState::OUTSIDE ||
                           (state == RawVoxelState::UNKNOWN &&
                            params.unknown_is_obstacle);
      if (!blocked)
        continue;

      result.valid = true;
      result.clear = false;
      result.blocked_position = Eigen::Vector3d(
          closest_x, closest_y,
          std::clamp(voxel_center.z(), envelope_lower_z, envelope_upper_z));
      result.blocked_state = state;
      return result;
    }
  }

  const double cylinder_offset = std::abs(mp_.double_cylinder_offset_);
  const double inflate_radius = cylinder_offset +
                                centerline_deviation_margin +
                                discretization_epsilon;
  if (!std::isfinite(inflate_radius))
    return result;

  const double inflate_vertical_margin =
      centerline_deviation_margin + discretization_epsilon;
  const double inflate_lower_z =
      std::max(center.z() - inflate_vertical_margin, mp_.ground_height_);
  const double inflate_upper_z = center.z() + inflate_vertical_margin;
  if (inflate_upper_z < mp_.ground_height_)
  {
    result.valid = true;
    result.clear = true;
    return result;
  }
  const auto& inflate_offsets = getCachedEnvelopeOffsets(
      center, inflate_radius, center.z() - inflate_lower_z,
      inflate_vertical_margin, voxel_resolution);
  if (!inflate_offsets.valid)
    return result;
  for (const auto& offset : inflate_offsets.offsets)
  {
    const long long x_index = base_index.x() + offset.x();
    const long long y_index = base_index.y() + offset.y();
    const long long z_index = base_index.z() + offset.z();
    const double voxel_min_x =
        static_cast<double>(x_index) * voxel_resolution;
    const double voxel_max_x = voxel_min_x + voxel_resolution;
    const double closest_x =
        std::clamp(center.x(), voxel_min_x, voxel_max_x);
    const double voxel_min_y =
        static_cast<double>(y_index) * voxel_resolution;
    const double voxel_max_y = voxel_min_y + voxel_resolution;
    const double closest_y = std::clamp(center.y(), voxel_min_y, voxel_max_y);
    const double voxel_min_z =
        static_cast<double>(z_index) * voxel_resolution;
    const double voxel_max_z = voxel_min_z + voxel_resolution;
    if (voxel_max_z <= mp_.ground_height_)
      continue;
    const Eigen::Vector3d voxel_center(
        voxel_min_x + 0.5 * voxel_resolution,
        voxel_min_y + 0.5 * voxel_resolution,
        voxel_min_z + 0.5 * voxel_resolution);
    const Eigen::Matrix<long long, 3, 1> global_index(
        x_index, y_index, z_index);
    int inflated_occupancy = 0;
    for (int axis = 0; axis < 3; ++axis)
    {
      if (global_index(axis) < mp_.map_bound_min_idx_(axis) ||
          global_index(axis) > mp_.map_bound_max_idx_(axis))
      {
        inflated_occupancy = -1;
        break;
      }
    }
    if (inflated_occupancy == 0)
    {
      Eigen::Vector3i local_index;
      for (int axis = 0; axis < 3; ++axis)
      {
        const int voxel_count_axis = mp_.map_voxel_num_(axis);
        int wrapped = static_cast<int>(global_index(axis) % voxel_count_axis);
        if (wrapped < 0)
          wrapped += voxel_count_axis;
        local_index(axis) = wrapped;
      }
      const int address = local_index.x() * mp_.map_voxel_num_.y() *
                              mp_.map_voxel_num_.z() +
                          local_index.y() * mp_.map_voxel_num_.z() +
                          local_index.z();
      inflated_occupancy =
          md_.occupancy_buffer_inflate_[address] == 0 ? 0 : 1;
    }
    if (inflated_occupancy == 0)
      continue;

    result.valid = true;
    result.clear = false;
    result.inflated_collision = true;
    result.blocked_position = Eigen::Vector3d(
        closest_x, closest_y,
        std::clamp(center.z(), inflate_lower_z, inflate_upper_z));
    result.blocked_state = inflated_occupancy < 0
                               ? RawVoxelState::OUTSIDE
                               : queryRawVoxel(voxel_center);
    return result;
  }

  result.valid = true;
  result.clear = true;
  return result;
}

class4_GridMap3D::DirectCorridorCrossSectionResult
class4_GridMap3D::checkOrientedInflatedBodySafetyEnvelope(
    const Eigen::Vector3d& center,
    const double yaw,
    const double extra_margin) const
{
  return checkOrientedInflatedBodySafetyEnvelope(
      center, yaw, extra_margin, extra_margin);
}

class4_GridMap3D::DirectCorridorCrossSectionResult
class4_GridMap3D::checkOrientedInflatedBodySafetyEnvelope(
    const Eigen::Vector3d& center,
    const double yaw,
    const double horizontal_margin,
    const double vertical_margin) const
{
  DirectCorridorCrossSectionResult result;
  const double voxel_resolution = mp_.resolution_;
  const double cylinder_offset = std::abs(mp_.double_cylinder_offset_);
  if (md_.occupancy_buffer_inflate_.empty() || !center.allFinite() ||
      !std::isfinite(yaw) || !std::isfinite(horizontal_margin) ||
      !std::isfinite(vertical_margin) || horizontal_margin < 0.0 ||
      vertical_margin < 0.0 || !std::isfinite(voxel_resolution) ||
      voxel_resolution <= 0.0 || !std::isfinite(cylinder_offset))
  {
    return result;
  }

  const auto cylinder_centers =
      plan_env_geometry::doubleCylinderCenters(center, yaw, cylinder_offset);
  constexpr double kMapBoundaryTolerance = 1e-4;
  constexpr double kMaximumIndexMagnitude = 1e9;

  for (const auto& cylinder_center : cylinder_centers)
  {
    if (!cylinder_center.allFinite())
      return result;

    // getInflateOccupancyFromBuffer uses isInMap's continuous boundary, not
    // merely the global voxel-index bounds. Check the complete possible set of
    // cylinder centers against that same half-open safety margin before
    // looking up voxels, including the portion below physical ground.
    const Eigen::Vector3d envelope_min(
        cylinder_center.x() - horizontal_margin,
        cylinder_center.y() - horizontal_margin,
        cylinder_center.z() - vertical_margin);
    const Eigen::Vector3d envelope_max(
        cylinder_center.x() + horizontal_margin,
        cylinder_center.y() + horizontal_margin,
        cylinder_center.z() + vertical_margin);
    for (int axis = 0; axis < 3; ++axis)
    {
      if (!std::isfinite(envelope_min(axis)) ||
          !std::isfinite(envelope_max(axis)))
      {
        return result;
      }
      if (envelope_min(axis) <
              mp_.map_min_boundary_(axis) + kMapBoundaryTolerance ||
          envelope_max(axis) >
              mp_.map_max_boundary_(axis) - kMapBoundaryTolerance)
      {
        result.valid = true;
        result.clear = false;
        result.inflated_collision = true;
        result.blocked_position = cylinder_center;
        result.blocked_state = RawVoxelState::OUTSIDE;
        return result;
      }
    }

    Eigen::Matrix<long long, 3, 1> base_index;
    for (int axis = 0; axis < 3; ++axis)
    {
      const double index_value =
          std::floor(cylinder_center(axis) / voxel_resolution);
      if (!std::isfinite(index_value) ||
          std::abs(index_value) > kMaximumIndexMagnitude)
      {
        return result;
      }
      base_index(axis) = static_cast<long long>(index_value);
    }

    const auto& offsets = getCachedEnvelopeOffsets(
        cylinder_center, horizontal_margin, vertical_margin, vertical_margin,
        voxel_resolution);
    if (!offsets.valid)
      return result;

    for (const auto& offset : offsets.offsets)
    {
      const Eigen::Matrix<long long, 3, 1> global_index(
          base_index.x() + offset.x(),
          base_index.y() + offset.y(),
          base_index.z() + offset.z());
      for (int axis = 0; axis < 3; ++axis)
      {
        if (global_index(axis) < mp_.map_bound_min_idx_(axis) ||
            global_index(axis) > mp_.map_bound_max_idx_(axis))
        {
          result.valid = true;
          result.clear = false;
          result.inflated_collision = true;
          result.blocked_position = cylinder_center;
          result.blocked_state = RawVoxelState::OUTSIDE;
          return result;
        }
      }

      Eigen::Vector3i local_index;
      for (int axis = 0; axis < 3; ++axis)
      {
        const int voxel_count_axis = mp_.map_voxel_num_(axis);
        if (voxel_count_axis <= 0)
          return result;
        int wrapped = static_cast<int>(global_index(axis) % voxel_count_axis);
        if (wrapped < 0)
          wrapped += voxel_count_axis;
        local_index(axis) = wrapped;
      }
      const int address = local_index.x() * mp_.map_voxel_num_.y() *
                              mp_.map_voxel_num_.z() +
                          local_index.y() * mp_.map_voxel_num_.z() +
                          local_index.z();
      if (address < 0 ||
          static_cast<std::size_t>(address) >=
              md_.occupancy_buffer_inflate_.size())
      {
        return result;
      }
      if (md_.occupancy_buffer_inflate_[address] == 0)
        continue;

      const Eigen::Vector3d voxel_min =
          global_index.cast<double>() * voxel_resolution;
      result.valid = true;
      result.clear = false;
      result.inflated_collision = true;
      result.blocked_position = Eigen::Vector3d(
          std::clamp(cylinder_center.x(), voxel_min.x(),
                     voxel_min.x() + voxel_resolution),
          std::clamp(cylinder_center.y(), voxel_min.y(),
                     voxel_min.y() + voxel_resolution),
          std::clamp(cylinder_center.z(), voxel_min.z(),
                     voxel_min.z() + voxel_resolution));
      result.blocked_state = RawVoxelState::OCCUPIED;
      return result;
    }
  }

  result.valid = true;
  result.clear = true;
  return result;
}

class4_GridMap3D::DirectCorridorResult class4_GridMap3D::checkDirectCorridor(
    const std::vector<Eigen::Vector3d>& path,
    const DirectCorridorParams& params) const
{
  DirectCorridorResult result;
  if (md_.occupancy_buffer_.empty())
  {
    result.message = "grid map is not initialized";
    return result;
  }

  const bool finite_params = std::isfinite(params.left_width) &&
                             std::isfinite(params.right_width) &&
                             std::isfinite(params.up_height) &&
                             std::isfinite(params.down_height) &&
                             std::isfinite(params.resolution);
  if (!finite_params || params.left_width < 0.0 || params.right_width < 0.0 ||
      params.up_height < 0.0 || params.down_height < 0.0 || params.resolution <= 0.0)
  {
    result.message = "direct corridor parameters must be finite and non-negative, with positive resolution";
    return result;
  }

  if (path.size() < 2)
  {
    result.message = "direct corridor path requires at least two points";
    return result;
  }
  for (const Eigen::Vector3d& point : path)
  {
    if (!point.allFinite())
    {
      result.message = "direct corridor path contains a non-finite point";
      return result;
    }
  }

  std::vector<double> lateral_offsets;
  std::vector<double> vertical_offsets;
  if (!buildCorridorOffsets(params.right_width, params.left_width, params.resolution,
                            lateral_offsets) ||
      !buildCorridorOffsets(params.down_height, params.up_height, params.resolution,
                            vertical_offsets))
  {
    result.message = "direct corridor cross-section requires too many samples";
    return result;
  }

  bool sampled_segment = false;
  std::size_t path_sample_index = 0;
  double accumulated_path_s = 0.0;
  bool have_previous_center = false;
  double previous_path_s = 0.0;
  Eigen::Vector3d previous_center = Eigen::Vector3d::Zero();
  bool interval_open = false;
  DirectCorridorBlockedInterval current_interval;

  const auto close_interval = [&](double exit_path_s,
                                  const Eigen::Vector3d& exit_anchor,
                                  bool have_exit_anchor) {
    if (!interval_open)
      return;
    current_interval.exit_path_s = exit_path_s;
    current_interval.exit_anchor = exit_anchor;
    current_interval.has_exit_anchor = have_exit_anchor;
    result.blocked_intervals.push_back(current_interval);
    current_interval = DirectCorridorBlockedInterval{};
    interval_open = false;
  };

  for (std::size_t segment_index = 0; segment_index + 1 < path.size(); ++segment_index)
  {
    const Eigen::Vector3d delta = path[segment_index + 1] - path[segment_index];
    const double segment_length = delta.norm();
    if (segment_length <= 1e-9)
      continue;

    const double horizontal_length = delta.head<2>().norm();
    sampled_segment = true;
    // A vertical segment has no unique left direction; UnitY is a deterministic
    // horizontal vector perpendicular to that tangent.
    const Eigen::Vector3d lateral_axis = horizontal_length > 1e-9
        ? Eigen::Vector3d(-delta.y() / horizontal_length, delta.x() / horizontal_length, 0.0)
        : Eigen::Vector3d::UnitY();

    const double interval_count_value = std::ceil(segment_length / params.resolution);
    if (!std::isfinite(interval_count_value) || interval_count_value > 100000000.0)
    {
      result.message = "direct corridor path requires too many samples";
      return result;
    }
    const std::size_t interval_count =
        std::max<std::size_t>(1, static_cast<std::size_t>(interval_count_value));

    for (std::size_t interval = 0; interval <= interval_count; ++interval)
    {
      const double alpha = static_cast<double>(interval) / static_cast<double>(interval_count);
      const Eigen::Vector3d center = path[segment_index] + alpha * delta;

      // 相邻折线段会重复采样同一个公共端点。跳过重复点，避免把一个连续
      // 阻塞区间错误地切成两段，也避免path_sample_index重复增加。
      const double center_path_s = accumulated_path_s + alpha * segment_length;
      if (have_previous_center &&
          std::abs(center_path_s - previous_path_s) <= 1e-9 &&
          (center - previous_center).norm() <= 1e-9)
      {
        continue;
      }

      bool center_blocked = false;
      Eigen::Vector3d first_blocked_position = Eigen::Vector3d::Zero();
      RawVoxelState first_blocked_state = RawVoxelState::FREE;

      for (double lateral_offset : lateral_offsets)
      {
        for (double vertical_offset : vertical_offsets)
        {
          Eigen::Vector3d sample = center + lateral_offset * lateral_axis;
          sample.z() += vertical_offset;

          // The occupancy map starts at ground height. Corridor volume below the
          // physical ground is irrelevant, while every other map exit is unsafe.
          if (sample.z() < mp_.ground_height_)
            continue;

          const RawVoxelState state = queryRawVoxel(sample);
          const bool blocked = state == RawVoxelState::OCCUPIED ||
                               state == RawVoxelState::OUTSIDE ||
                               (state == RawVoxelState::UNKNOWN && params.unknown_is_obstacle);
          if (!blocked)
            continue;

          center_blocked = true;
          first_blocked_position = sample;
          first_blocked_state = state;
          break;
        }
        if (center_blocked)
          break;
      }

      if (center_blocked)
      {
        DirectCorridorBlockedSample blocked_sample;
        blocked_sample.path_s = center_path_s;
        blocked_sample.path_sample_index = path_sample_index;
        blocked_sample.center_position = center;
        blocked_sample.blocked_position = first_blocked_position;
        blocked_sample.blocked_state = first_blocked_state;

        if (!interval_open)
        {
          interval_open = true;
          current_interval = DirectCorridorBlockedInterval{};
          current_interval.entry_path_s =
              have_previous_center ? previous_path_s : center_path_s;
          current_interval.entry_anchor =
              have_previous_center ? previous_center : center;
          current_interval.has_entry_anchor = have_previous_center;
        }
        current_interval.blocked_samples.push_back(blocked_sample);

        if (result.path_sample_index ==
            std::numeric_limits<std::size_t>::max())
        {
          result.blocked_position = first_blocked_position;
          result.blocked_state = first_blocked_state;
          result.path_sample_index = path_sample_index;
        }
      }
      else if (interval_open)
      {
        close_interval(center_path_s, center, true);
      }

      have_previous_center = true;
      previous_path_s = center_path_s;
      previous_center = center;
      ++path_sample_index;
    }
    accumulated_path_s += segment_length;
  }

  if (!sampled_segment)
  {
    result.message = "direct corridor path has no non-zero-length segment";
    return result;
  }

  if (interval_open)
    close_interval(previous_path_s, previous_center, false);

  result.valid = true;
  result.clear = result.blocked_intervals.empty();
  if (result.clear)
  {
    result.message = "direct corridor is clear";
  }
  else
  {
    const auto& first = result.blocked_intervals.front().blocked_samples.front();
    result.message = std::string("direct corridor has ") +
                     std::to_string(result.blocked_intervals.size()) +
                     " blocked interval(s); first is " +
                     rawVoxelStateName(first.blocked_state);
  }
  return result;
}

void class4_GridMap3D::initMap(rclcpp::Node *node)
{
  node_ = node;

  load_parameter(node_, "topics.body_odom", body_pose_topic_, std::string("body_pose"));
  load_parameter(node_, "topics.sensor_odom", sensor_pose_topic_, std::string("sensor_pose"));
  load_parameter(node_, "topics.point_cloud", cloud_topic_, std::string("cloud"));
  load_parameter(node_, "topics.depth_image", depth_topic_, std::string("depth"));
  load_parameter(node_, "topics.occupancy", occupancy_topic_, std::string("grid_map/occupancy"));
  load_parameter(node_, "topics.occupancy_inflate", occupancy_inflate_topic_,
                 std::string("grid_map/occupancy_3d_ex"));
  load_parameter(node_, "topics.sliding_map_bbox", sliding_map_bbox_topic_,
                 std::string("grid_map/sliding_map_bbox"));
  load_parameter(node_, "topics.unknown", unknown_topic_, std::string("grid_map/unknown"));
  load_parameter(node_, "topics.depth_cloud", depth_cloud_topic_,
                 std::string("grid_map/depth_cloud"));
  load_parameter(node_, "topics.sensor_pose_extrinsic", sensor_pose_extrinsic_topic_,
                 std::string("grid_map/sensor_pose_extrinsic"));

  load_parameter(node_, "frames.body_odom", expected_body_odom_frame_, std::string(""));
  load_parameter(node_, "frames.sensor_odom", expected_sensor_odom_frame_, std::string(""));
  load_parameter(node_, "frames.point_cloud", expected_point_cloud_frame_, std::string(""));
  load_parameter(node_, "frames.depth_image", expected_depth_frame_, std::string(""));
  load_parameter(node_, "frames.strict_check", strict_frame_check_, false);

  /* get parameter */
  double x_size, y_size, z_size;
  load_parameter(node_, "grid_map.resolution", mp_.resolution_, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_x", x_size, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_y", y_size, -1.0);
  load_parameter(node_, "grid_map.sliding_map_size_z", z_size, -1.0);
  load_parameter(node_, "grid_map.local_update_range_x", mp_.local_update_range_(0), x_size / 2.0);
  load_parameter(node_, "grid_map.local_update_range_y", mp_.local_update_range_(1), y_size / 2.0);
  load_parameter(node_, "grid_map.local_update_range_z", mp_.local_update_range_(2), z_size / 2.0);
  
  load_parameter(node_, "grid_map.obstacles_inflation_z_up", mp_.obstacles_inflation_z_up, -1.0);
  load_parameter(node_, "grid_map.obstacles_inflation_z_down", mp_.obstacles_inflation_z_down, -1.0);
  load_parameter(node_, "grid_map.double_cylinder_radius", mp_.double_cylinder_radius_, -1.0);
  load_parameter(node_, "grid_map.double_cylinder_offset", mp_.double_cylinder_offset_, 0.0);
  load_parameter(node_, "grid_map.map_sliding_en", mp_.map_sliding_en_, true);
  load_parameter(node_, "grid_map.map_sliding_thresh", mp_.map_sliding_thresh_, mp_.resolution_);

  load_parameter(node_, "grid_map.fx", mp_.fx_, -1.0);
  load_parameter(node_, "grid_map.fy", mp_.fy_, -1.0);
  load_parameter(node_, "grid_map.cx", mp_.cx_, -1.0);
  load_parameter(node_, "grid_map.cy", mp_.cy_, -1.0);

  load_parameter(node_, "grid_map.depth_filter_maxdist", mp_.depth_filter_maxdist_, -1.0);
  load_parameter(node_, "grid_map.depth_filter_mindist", mp_.depth_filter_mindist_, -1.0);
  load_parameter(node_, "grid_map.depth_filter_margin", mp_.depth_filter_margin_, -1);
  load_parameter(node_, "grid_map.k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
  load_parameter(node_, "grid_map.skip_pixel", mp_.skip_pixel_, -1);

  load_parameter(node_, "grid_map.p_hit", mp_.p_hit_, -1.0);
  load_parameter(node_, "grid_map.p_miss", mp_.p_miss_, -1.0);
  load_parameter(node_, "grid_map.p_min", mp_.p_min_, -1.0);
  load_parameter(node_, "grid_map.p_max", mp_.p_max_, -1.0);
  load_parameter(node_, "grid_map.p_occ", mp_.p_occ_, -1.0);
  load_parameter(node_, "grid_map.max_ray_length", mp_.max_ray_length_, -0.1);
  load_parameter(node_, "grid_map.occupancy_frame_history_count",
                 mp_.occupancy_frame_history_count_, 2);
  if (mp_.occupancy_frame_history_count_ < 1)
  {
    RCLCPP_WARN(node_->get_logger(),
                "[GridMap] grid_map.occupancy_frame_history_count must be >= 1; falling back to 1");
    mp_.occupancy_frame_history_count_ = 1;
  }
  constexpr int kMaximumOccupancyFrameHistoryCount = 10;
  if (mp_.occupancy_frame_history_count_ >
      kMaximumOccupancyFrameHistoryCount)
  {
    RCLCPP_WARN(
        node_->get_logger(),
        "[GridMap] grid_map.occupancy_frame_history_count=%d is too large; clamping to %d",
        mp_.occupancy_frame_history_count_,
        kMaximumOccupancyFrameHistoryCount);
    mp_.occupancy_frame_history_count_ =
        kMaximumOccupancyFrameHistoryCount;
  }

  load_parameter(node_, "grid_map.vis_height", mp_.vis_height_, 0.3);
  load_parameter(node_, "grid_map.show_occ_time", mp_.show_occ_time_, false);
  double update_frequency = 20.0;
  double visualization_frequency = 5.0;
  load_parameter(node_, "grid_map.update_frequency", update_frequency, 20.0);
  load_parameter(node_, "visualization.grid_map_frequency", visualization_frequency, 5.0);
  if (!std::isfinite(update_frequency) || update_frequency <= 0.0)
  {
    RCLCPP_WARN(node_->get_logger(),
                "[GridMap] invalid grid_map.update_frequency; falling back to 20.0 Hz");
    update_frequency = 20.0;
  }
  if (!std::isfinite(visualization_frequency) || visualization_frequency <= 0.0)
  {
    RCLCPP_WARN(node_->get_logger(),
                "[GridMap] invalid visualization.grid_map_frequency; falling back to 5.0 Hz");
    visualization_frequency = 5.0;
  }

  load_parameter(node_, "grid_map.frame_id", mp_.frame_id_, string("world"));
  load_parameter(node_, "grid_map.sliding_map_frame_id", mp_.sliding_map_frame_id_, string("sliding_map"));
  load_parameter(node_, "grid_map.ground_height", mp_.ground_height_, 0.0);

  load_parameter(node_, "grid_map.sensor_type", mp_.sensor_type_, string("lidar"));
  load_parameter(node_, "grid_map.cloud_is_world", mp_.cloud_is_world_, true);
  load_parameter(node_, "grid_map.need_extrinsic", mp_.need_extrinsic_, true);

  mp_.lidar_extrinsic_ <<
      1.0, 0.0, 0.0, -0.01100,
      0.0, 1.0, 0.0, -0.02329,
      0.0, 0.0, 1.0,  0.04412,
      0.0, 0.0, 0.0,  1.00000;

  mp_.depth_extrinsic_ <<
      0.0,  0.707107, 0.707107, -0.15170,
     -1.0,  0.000000, 0.000000,  0.00000,
      0.0, -0.707107, 0.707107,  0.07510,
      0.0,  0.000000, 0.000000,  1.00000;
      
  if (mp_.sensor_type_ != "lidar" && mp_.sensor_type_ != "depth")
  {
    RCLCPP_ERROR(node_->get_logger(), "[GridMap] invalid grid_map.sensor_type: %s; falling back to lidar",
                 mp_.sensor_type_.c_str());
    mp_.sensor_type_ = "lidar";
  }

  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
  mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);
  mp_.unknown_flag_ = 0.01;
  mp_.map_sliding_thresh_vox_ = std::max(1, static_cast<int>(std::ceil(mp_.map_sliding_thresh_ * mp_.resolution_inv_)));

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

  for (int i = 0; i < 3; ++i)
    mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

  mp_.map_min_boundary_ = mp_.map_origin_;
  mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;
  posToIndex(mp_.map_origin_, mp_.map_bound_min_idx_);
  mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
  mp_.map_origin_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ / 2;
  updateMapBoundaryFromIndex();

  // initialize data buffers

  int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

  md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
  md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);
  md_.occupancy_buffer_inflate_cnt_ = vector<int>(buffer_size, 0);
  rebuildInflationOffsets();

  md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
  md_.count_hit_ = vector<short>(buffer_size, 0);
  md_.flag_rayend_ = vector<char>(buffer_size, -1);
  md_.flag_traverse_ = vector<char>(buffer_size, -1);

  md_.raycast_num_ = 0;

  md_.proj_points_.resize(640 * 480 / mp_.skip_pixel_ / mp_.skip_pixel_);
  md_.proj_points_cnt = 0;

  /* init callback */
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*node_);

  if (mp_.sensor_type_ == "depth")
  {
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>();
    depth_pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
    depth_sub_->subscribe(node_, depth_topic_, rmw_qos_profile_sensor_data);
    depth_pose_sub_->subscribe(node_, sensor_pose_topic_, rmw_qos_profile_sensor_data);

    sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
        SyncPolicyImagePose(100), *depth_sub_, *depth_pose_sub_));
    sync_image_pose_->registerCallback(
        std::bind(&class4_GridMap3D::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  }
  else if (mp_.sensor_type_ == "lidar")
  {
    lidar_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        sensor_pose_topic_, rclcpp::SensorDataQoS(),
        std::bind(&class4_GridMap3D::sensorPoseCallback, this, std::placeholders::_1));
    cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, rclcpp::SensorDataQoS(),
        std::bind(&class4_GridMap3D::cloudCallback, this, std::placeholders::_1));
  }

  sliding_map_frame_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      body_pose_topic_, rclcpp::SensorDataQoS(),
      std::bind(&class4_GridMap3D::slidingMapFrameCallback, this, std::placeholders::_1));

  occ_timer_ = node_->create_wall_timer(periodFromFrequency(update_frequency),
                                        std::bind(&class4_GridMap3D::updateOccupancyCallback, this));
  vis_timer_ = node_->create_wall_timer(periodFromFrequency(visualization_frequency),
                                        std::bind(&class4_GridMap3D::visCallback, this));
  RCLCPP_INFO(node_->get_logger(), "[GridMap] timing: update=%.2f Hz, visualization=%.2f Hz",
              update_frequency, visualization_frequency);
  RCLCPP_INFO(node_->get_logger(),
              "[GridMap] occupancy source: union of the most recent %d point-cloud frame(s)",
              mp_.occupancy_frame_history_count_);

  const auto visualization_cloud_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile();
  map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(occupancy_topic_, visualization_cloud_qos);
  map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(occupancy_inflate_topic_, visualization_cloud_qos);
  sliding_map_bbox_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(sliding_map_bbox_topic_, 10);

  unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(unknown_topic_, rclcpp::SensorDataQoS());
  depth_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(depth_cloud_topic_, rclcpp::SensorDataQoS());
  extrinsic_pose_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(sensor_pose_extrinsic_topic_, 10);

  RCLCPP_INFO(node_->get_logger(), "GridMap inputs: body_odom=%s, sensor_odom=%s, sensor=%s, planning_frame=%s",
              body_pose_topic_.c_str(), sensor_pose_topic_.c_str(),
              (mp_.sensor_type_ == "lidar" ? cloud_topic_ : depth_topic_).c_str(),
              mp_.frame_id_.c_str());

  md_.occ_need_update_ = false;
  md_.use_cloud_update_ = false;
  md_.has_first_depth_ = false;
  md_.has_ray_pose_ = false;
  md_.has_cloud_ = false;
  md_.has_first_occupancy_update_ = false;
  md_.image_cnt_ = 0;
  md_.ray_pos_.setZero();
  md_.sliding_map_frame_pos_.setZero();
  md_.ray_q_ = Eigen::Quaterniond::Identity();

  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_fuse_time_ = 0.0;
  md_.local_bound_min_ = mp_.map_bound_min_idx_;
  md_.local_bound_max_ = mp_.map_bound_max_idx_;

  // rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
  // rand_noise2_ = normal_distribution<double>(0, 0.2);
  // random_device rd;
  // eng_ = default_random_engine(rd());
}

bool class4_GridMap3D::validateFrame(const std::string &actual_frame, const std::string &expected_frame,
                            const char *input_name) const
{
  if (expected_frame.empty() || actual_frame == expected_frame)
    return true;

  RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                       "[GridMap] %s frame mismatch: expected '%s', received '%s'",
                       input_name, expected_frame.c_str(), actual_frame.c_str());
  return !strict_frame_check_;
}

void class4_GridMap3D::updateMapBoundaryFromIndex()
{
  mp_.map_bound_min_idx_ = mp_.map_origin_idx_ - mp_.map_voxel_num_ / 2;
  mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();

  mp_.map_min_boundary_ = mp_.map_bound_min_idx_.cast<double>() * mp_.resolution_;
  mp_.map_max_boundary_ = (mp_.map_bound_max_idx_.cast<double>() + Eigen::Vector3d::Ones()) * mp_.resolution_;
  mp_.map_origin_ = mp_.map_min_boundary_;
}

void class4_GridMap3D::rebuildInflationOffsets()
{
  const double double_radius = std::max(0.0, mp_.double_cylinder_radius_);
  const int inf_step_xy = ceil(double_radius / mp_.resolution_);
  const int inf_step_z_up = ceil(mp_.obstacles_inflation_z_up / mp_.resolution_);
  const int inf_step_z_down = ceil(mp_.obstacles_inflation_z_down / mp_.resolution_);

  md_.inflate_offsets_.clear();
  for (int x = -inf_step_xy; x <= inf_step_xy; ++x)
    for (int y = -inf_step_xy; y <= inf_step_xy; ++y)
    {
      Eigen::Vector2d offset_xy(x * mp_.resolution_, y * mp_.resolution_);
      if (offset_xy.norm() >= double_radius)
        continue;

      for (int z = -inf_step_z_down; z <= inf_step_z_up; ++z)
        md_.inflate_offsets_.push_back(Eigen::Vector3i(x, y, z));
    }
}

void class4_GridMap3D::resetAllMapData()
{
  std::fill(md_.occupancy_buffer_.begin(), md_.occupancy_buffer_.end(), mp_.clamp_min_log_ - mp_.unknown_flag_);
  std::fill(md_.occupancy_buffer_inflate_.begin(), md_.occupancy_buffer_inflate_.end(), 0);
  std::fill(md_.occupancy_buffer_inflate_cnt_.begin(), md_.occupancy_buffer_inflate_cnt_.end(), 0);
  std::fill(md_.count_hit_and_miss_.begin(), md_.count_hit_and_miss_.end(), 0);
  std::fill(md_.count_hit_.begin(), md_.count_hit_.end(), 0);
  std::fill(md_.flag_rayend_.begin(), md_.flag_rayend_.end(), -1);
  std::fill(md_.flag_traverse_.begin(), md_.flag_traverse_.end(), -1);
  std::queue<Eigen::Vector3i> empty;
  std::swap(md_.cache_voxel_, empty);
}

void class4_GridMap3D::clearRecentOccupancyHistory()
{
  md_.recent_occupied_frames_.clear();
  md_.recent_occupied_union_.clear();
}

void class4_GridMap3D::updateRecentOccupancyFrame(
    const std::vector<Eigen::Vector3d>& occupied_points)
{
  std::vector<Eigen::Vector3i> frame_voxels;
  frame_voxels.reserve(occupied_points.size());
  for (const auto& point : occupied_points)
  {
    if (!point.allFinite() || !isInMap(point))
      continue;
    Eigen::Vector3i index;
    posToIndex(point, index);
    frame_voxels.push_back(index);
  }
  sortAndUniqueVoxelIndices(&frame_voxels);

  md_.recent_occupied_frames_.push_back(std::move(frame_voxels));
  while (md_.recent_occupied_frames_.size() >
         static_cast<std::size_t>(mp_.occupancy_frame_history_count_))
  {
    md_.recent_occupied_frames_.pop_front();
  }

  std::vector<Eigen::Vector3i> next_union;
  std::size_t union_capacity = 0;
  for (const auto& frame : md_.recent_occupied_frames_)
    union_capacity += frame.size();
  next_union.reserve(union_capacity);
  for (const auto& frame : md_.recent_occupied_frames_)
    next_union.insert(next_union.end(), frame.begin(), frame.end());
  sortAndUniqueVoxelIndices(&next_union);

  // 只处理新旧并集的差集，避免每帧重复撤销并重新膨胀所有静态点。
  // applyOccupancyUpdate负责同步维护膨胀层引用计数，因此相邻障碍共享的
  // 膨胀体素不会残留或被误删。
  std::vector<Eigen::Vector3i> removed_voxels;
  std::vector<Eigen::Vector3i> added_voxels;
  std::set_difference(
      md_.recent_occupied_union_.begin(), md_.recent_occupied_union_.end(),
      next_union.begin(), next_union.end(),
      std::back_inserter(removed_voxels), voxelIndexLess);
  std::set_difference(
      next_union.begin(), next_union.end(),
      md_.recent_occupied_union_.begin(), md_.recent_occupied_union_.end(),
      std::back_inserter(added_voxels), voxelIndexLess);
  for (const auto& index : removed_voxels)
  {
    if (isInMap(index))
      applyOccupancyUpdate(index, mp_.clamp_min_log_);
  }
  for (const auto& index : added_voxels)
  {
    if (isInMap(index))
      applyOccupancyUpdate(index, mp_.clamp_max_log_);
  }
  md_.recent_occupied_union_ = std::move(next_union);
}

int class4_GridMap3D::getOccupancyFrameHistoryCount() const
{
  return mp_.occupancy_frame_history_count_;
}

void class4_GridMap3D::hashIdToGlobalIndex(int addr, Eigen::Vector3i& id_g) const
{
  Eigen::Vector3i id_l;
  id_l(0) = addr / (mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2));
  id_l(1) = (addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2)) / mp_.map_voxel_num_(2);
  id_l(2) = addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) -
            id_l(1) * mp_.map_voxel_num_(2);

  for (int i = 0; i < 3; ++i)
  {
    const int min_l = getLocalIndex(mp_.map_bound_min_idx_(i), i);
    int dist = id_l(i) - min_l;
    if (dist < 0)
      dist += mp_.map_voxel_num_(i);
    id_g(i) = mp_.map_bound_min_idx_(i) + dist;
  }
}

void class4_GridMap3D::updateInflationLayer(const Eigen::Vector3i& id, int delta,
                                   const vector<Eigen::Vector3i>& offsets,
                                   std::vector<int>& cnt_buffer,
                                   std::vector<char>& flag_buffer,
                                   const std::vector<char>* ignore_mask)
{
  for (const auto& offset : offsets)
  {
    const Eigen::Vector3i inf_id = id + offset;
    if (!isInMap(inf_id))
      continue;

    const int addr = toAddress(inf_id);
    if (ignore_mask && (*ignore_mask)[addr])
      continue;

    cnt_buffer[addr] += delta;
    if (cnt_buffer[addr] < 0)
      cnt_buffer[addr] = 0;
    flag_buffer[addr] = cnt_buffer[addr] > 0 ? 1 : 0;
  }
}

void class4_GridMap3D::updateInflation(const Eigen::Vector3i& id, int delta, const std::vector<char>* ignore_mask)
{
  updateInflationLayer(id, delta, md_.inflate_offsets_, md_.occupancy_buffer_inflate_cnt_,
                       md_.occupancy_buffer_inflate_, ignore_mask);
}

void class4_GridMap3D::applyOccupancyUpdate(const Eigen::Vector3i& id, double new_log_odds)
{
  if (!isInMap(id))
    return;

  const int addr = toAddress(id);
  const bool was_occ = md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_;
  const bool now_occ = new_log_odds > mp_.min_occupancy_log_;

  md_.occupancy_buffer_[addr] = new_log_odds;
  if (was_occ != now_occ)
    updateInflation(id, now_occ ? 1 : -1);
}

void class4_GridMap3D::resetCellByAddress(int addr)
{
  Eigen::Vector3i id_g;
  hashIdToGlobalIndex(addr, id_g);
  if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
    updateInflation(id_g, -1);

  md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
  md_.count_hit_[addr] = 0;
  md_.count_hit_and_miss_[addr] = 0;
  md_.flag_rayend_[addr] = -1;
  md_.flag_traverse_[addr] = -1;
}

void class4_GridMap3D::resetCellByAddressForSliding(int addr, const std::vector<char>& clear_mask)
{
  Eigen::Vector3i id_g;
  hashIdToGlobalIndex(addr, id_g);
  if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
    updateInflation(id_g, -1, &clear_mask);
}

void class4_GridMap3D::updateSlidingMap(const Eigen::Vector3d& center)
{
  if (!mp_.map_sliding_en_)
    return;

  Eigen::Vector3i new_origin_idx;
  posToIndex(center, new_origin_idx);
  const Eigen::Vector3i shift_num = new_origin_idx - mp_.map_origin_idx_;
  if (shift_num.cwiseAbs().maxCoeff() < mp_.map_sliding_thresh_vox_)
    return;

  if ((shift_num.cwiseAbs().array() >= mp_.map_voxel_num_.array()).any())
  {
    resetAllMapData();
    clearRecentOccupancyHistory();
    mp_.map_origin_idx_ = new_origin_idx;
    updateMapBoundaryFromIndex();
    md_.local_bound_min_ = mp_.map_bound_min_idx_;
    md_.local_bound_max_ = mp_.map_bound_max_idx_;
    return;
  }

  const int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);
  std::vector<char> clear_mask(buffer_size, 0);
  std::vector<int> clear_addrs;
  clear_addrs.reserve(buffer_size / 8);

  auto add_clear_addr = [&](const Eigen::Vector3i& id_l) {
    const int addr = toAddressLocal(id_l);
    if (!clear_mask[addr])
    {
      clear_mask[addr] = 1;
      clear_addrs.push_back(addr);
    }
  };

  for (int dim = 0; dim < 3; ++dim)
  {
    const int shift = shift_num(dim);
    if (shift == 0)
      continue;

    if (shift > 0)
    {
      for (int k = 0; k < shift; ++k)
      {
        const int clear_g = mp_.map_bound_min_idx_(dim) + k;
        const int clear_l = getLocalIndex(clear_g, dim);

        for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
          for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
          {
            Eigen::Vector3i id_l;
            id_l(dim) = clear_l;
            id_l((dim + 1) % 3) = a;
            id_l((dim + 2) % 3) = b;
            add_clear_addr(id_l);
          }
      }
    }
    else
    {
      for (int k = 0; k < -shift; ++k)
      {
        const int clear_g = mp_.map_bound_max_idx_(dim) - k;
        const int clear_l = getLocalIndex(clear_g, dim);

        for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
          for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
          {
            Eigen::Vector3i id_l;
            id_l(dim) = clear_l;
            id_l((dim + 1) % 3) = a;
            id_l((dim + 2) % 3) = b;
            add_clear_addr(id_l);
          }
      }
    }
  }

  for (int addr : clear_addrs)
    resetCellByAddressForSliding(addr, clear_mask);

  for (int addr : clear_addrs)
  {
    md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    md_.occupancy_buffer_inflate_cnt_[addr] = 0;
    md_.occupancy_buffer_inflate_[addr] = 0;
    md_.count_hit_[addr] = 0;
    md_.count_hit_and_miss_[addr] = 0;
    md_.flag_rayend_[addr] = -1;
    md_.flag_traverse_[addr] = -1;
  }

  mp_.map_origin_idx_ = new_origin_idx;
  updateMapBoundaryFromIndex();
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);
}

void class4_GridMap3D::resetBuffer()
{
  resetAllMapData();
  clearRecentOccupancyHistory();
  md_.local_bound_min_ = mp_.map_bound_min_idx_;
  md_.local_bound_max_ = mp_.map_bound_max_idx_;
}

void class4_GridMap3D::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{
  Eigen::Vector3i min_id, max_id;
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
    {
      for (int z = min_id(2); z <= max_id(2); ++z)
      {
        resetCellByAddress(toAddress(x, y, z));
      }
    }
}

int class4_GridMap3D::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
  if (occ != 1 && occ != 0)
    return INVALID_IDX;

  Eigen::Vector3i id;
  posToIndex(pos, id);
  if (!isInMap(id))
    return INVALID_IDX;

  int idx_ctns = toAddress(id);

  md_.count_hit_and_miss_[idx_ctns] += 1;

  if (md_.count_hit_and_miss_[idx_ctns] == 1)
  {
    md_.cache_voxel_.push(id);
  }

  if (occ == 1)
    md_.count_hit_[idx_ctns] += 1;

  return idx_ctns;
}

void class4_GridMap3D::projectDepthImage()
{
  // md_.proj_points_.clear();
  md_.proj_points_cnt = 0;

  uint16_t *row_ptr;
  // int cols = current_img_.cols, rows = current_img_.rows;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;

  double depth;

  Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();

  // cout << "rotate: " << md_.ray_q_.toRotationMatrix() << endl;
  // std::cout << "pos in proj: " << md_.ray_pos_ << std::endl;

  if (!md_.has_first_depth_)
  {
    md_.has_first_depth_ = true;
    return;
  }

  Eigen::Vector3d pt_cur, pt_world;
  const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

  for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
  {
    row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

    for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_; u += mp_.skip_pixel_)
    {
      const uint16_t raw_depth = *row_ptr;
      depth = raw_depth * inv_factor;
      row_ptr = row_ptr + mp_.skip_pixel_;

      // filter depth
      // depth += rand_noise_(eng_);
      // if (depth > 0.01) depth += rand_noise2_(eng_);

      if (raw_depth == 0)
      {
        depth = mp_.max_ray_length_ + 0.1;
      }
      else if (depth < mp_.depth_filter_mindist_)
      {
        continue;
      }
      else if (depth > mp_.depth_filter_maxdist_)
      {
        depth = mp_.max_ray_length_ + 0.1;
      }

      // project to world frame
      pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
      pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
      pt_cur(2) = depth;

      pt_world = sensor_r * pt_cur + md_.ray_pos_;
      // if (!isInMap(pt_world)) {
      //   pt_world = closetPointInMap(pt_world, md_.ray_pos_);
      // }

      md_.proj_points_[md_.proj_points_cnt++] = pt_world;
    }
  }
}

void class4_GridMap3D::raycastProcess()
{
  // if (md_.proj_points_.size() == 0)
  if (md_.proj_points_cnt == 0)
    return;

  updateSlidingMap(md_.ray_pos_);

  if (mp_.occupancy_frame_history_count_ > 0)
  {
    // 5b局部避障只保留最近N帧点云的占据体素并集。每一帧都会生成新的
    // 原始占据集合，历史超过N帧后立即删除，不再使用长期概率累计。
    std::vector<Eigen::Vector3d> frame_occupied_points;
    frame_occupied_points.reserve(md_.proj_points_cnt);
    for (int i = 0; i < md_.proj_points_cnt; ++i)
    {
      const Eigen::Vector3d& point = md_.proj_points_[i];
      if (!point.allFinite() || !isInMap(point))
        continue;
      const double ray_length = (point - md_.ray_pos_).norm();
      if (!std::isfinite(ray_length) || ray_length > mp_.max_ray_length_)
        continue;
      frame_occupied_points.push_back(point);
    }
    updateRecentOccupancyFrame(frame_occupied_points);
    return;
  }

  md_.raycast_num_ += 1;

  int vox_idx;
  double length;

  // bounding box of updated region
  double min_x = mp_.map_max_boundary_(0);
  double min_y = mp_.map_max_boundary_(1);
  double min_z = mp_.map_max_boundary_(2);

  double max_x = mp_.map_min_boundary_(0);
  double max_y = mp_.map_min_boundary_(1);
  double max_z = mp_.map_min_boundary_(2);

  RayCaster raycaster;
  Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt, pt_w;

  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    if (!isInMap(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.ray_pos_);

      length = (pt_w - md_.ray_pos_).norm();
      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
      }
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      length = (pt_w - md_.ray_pos_).norm();

      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
        vox_idx = setCacheOccupancy(pt_w, 0);
      }
      else
      {
        vox_idx = setCacheOccupancy(pt_w, 1);
      }
    }

    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    // raycasting between ray origin and point

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
      {
        continue;
      }
      else
      {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.ray_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      length = (tmp - md_.ray_pos_).norm();

      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
        {
          break;
        }
        else
        {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
      }
    }
  }

  min_x = min(min_x, md_.ray_pos_(0));
  min_y = min(min_y, md_.ray_pos_(1));
  min_z = min(min_z, md_.ray_pos_(2));

  max_x = max(max_x, md_.ray_pos_(0));
  max_y = max(max_y, md_.ray_pos_(1));
  max_z = max(max_z, md_.ray_pos_(2));
  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  // update occupancy cached in queue
  Eigen::Vector3d local_range_min = md_.ray_pos_ - mp_.local_update_range_;
  Eigen::Vector3d local_range_max = md_.ray_pos_ + mp_.local_update_range_;

  Eigen::Vector3i min_id, max_id;
  posToIndex(local_range_min, min_id);
  posToIndex(local_range_max, max_id);
  boundIndex(min_id);
  boundIndex(max_id);

  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  while (!md_.cache_voxel_.empty())
  {

    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
    {
      continue;
    }
    else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
    {
      applyOccupancyUpdate(idx, mp_.clamp_min_log_);
      continue;
    }

    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
                    idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
    if (!in_local)
    {
      applyOccupancyUpdate(idx, mp_.clamp_min_log_);
    }

    const double new_log_odds =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
    applyOccupancyUpdate(idx, new_log_odds);
  }
}

Eigen::Vector3d class4_GridMap3D::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &ray_pos)
{
  Eigen::Vector3d diff = pt - ray_pos;
  Eigen::Vector3d max_tc = mp_.map_max_boundary_ - ray_pos;
  Eigen::Vector3d min_tc = mp_.map_min_boundary_ - ray_pos;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i)
  {
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return ray_pos + (min_t - 1e-3) * diff;
}

void class4_GridMap3D::visCallback()
{

  publishMap();
  publishMapInflate(true);
  publishSlidingMapFrame();
  publishSlidingMapBBox();
  publishDepthCloud();
}

void class4_GridMap3D::updateOccupancyCallback()
{
  if (!md_.occ_need_update_)
    return;

  /* update occupancy */
  // ros::Time t1, t2, t3, t4;
  // t1 = ros::Time::now();

  if (!md_.use_cloud_update_)
    projectDepthImage();
  // t2 = ros::Time::now();
  raycastProcess();
  md_.has_first_occupancy_update_ = true;
  // t3 = ros::Time::now();

  // t4 = ros::Time::now();

  // cout << setprecision(7);
  // cout << "t2=" << (t2-t1).toSec() << " t3=" << (t3-t2).toSec() << " t4=" << (t4-t3).toSec() << endl;;

  // md_.fuse_time_ += (t2 - t1).toSec();
  // md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

  // if (mp_.show_occ_time_)
  //   ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
  //            md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

  md_.occ_need_update_ = false;
  md_.use_cloud_update_ = false;
}

void class4_GridMap3D::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const nav_msgs::msg::Odometry::ConstSharedPtr &pose)
{
  if (mp_.sensor_type_ != "depth")
    return;
  if (!validateFrame(img->header.frame_id, expected_depth_frame_, "depth_image") ||
      !validateFrame(pose->header.frame_id, expected_sensor_odom_frame_, "sensor_odom"))
    return;

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  const geometry_msgs::msg::Pose &sensor_pose = pose->pose.pose;
  Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
                           sensor_pose.orientation.y, sensor_pose.orientation.z);
  if (ray_q.norm() < 1e-6)
    return;
  ray_q.normalize();

  Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
  if (mp_.need_extrinsic_)
  {
    const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
    ray_pos += pose_r * mp_.depth_extrinsic_.block<3, 1>(0, 3);
    ray_q = Eigen::Quaterniond(pose_r * mp_.depth_extrinsic_.block<3, 3>(0, 0));
    ray_q.normalize();
  }

  nav_msgs::msg::Odometry extrinsic_pose = *pose;
  extrinsic_pose.pose.pose.position.x = ray_pos.x();
  extrinsic_pose.pose.pose.position.y = ray_pos.y();
  extrinsic_pose.pose.pose.position.z = ray_pos.z();
  extrinsic_pose.pose.pose.orientation.x = ray_q.x();
  extrinsic_pose.pose.pose.orientation.y = ray_q.y();
  extrinsic_pose.pose.pose.orientation.z = ray_q.z();
  extrinsic_pose.pose.pose.orientation.w = ray_q.w();
  extrinsic_pose.child_frame_id =
      pose->child_frame_id.empty() ? "sensor_extrinsic" : pose->child_frame_id + "_extrinsic";
  extrinsic_pose_pub_->publish(extrinsic_pose);

  md_.ray_pos_ = ray_pos;
  md_.ray_q_ = ray_q;
  md_.use_cloud_update_ = false;
  updateSlidingMap(md_.ray_pos_);
  if (isInMap(md_.ray_pos_))
  {
    md_.has_ray_pose_ = true;
    md_.update_num_ += 1;
    md_.occ_need_update_ = true;
  }
  else
  {
    md_.occ_need_update_ = false;
  }
}

void class4_GridMap3D::sensorPoseCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &pose_msg)
{
  if (mp_.sensor_type_ != "lidar")
    return;
  if (!validateFrame(pose_msg->header.frame_id, expected_sensor_odom_frame_, "sensor_odom"))
    return;

  const geometry_msgs::msg::Pose &sensor_pose = pose_msg->pose.pose;
  Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
                           sensor_pose.orientation.y, sensor_pose.orientation.z);
  if (ray_q.norm() < 1e-6)
    return;
  ray_q.normalize();

  Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
  if (mp_.need_extrinsic_)
  {
    const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
    ray_pos += pose_r * mp_.lidar_extrinsic_.block<3, 1>(0, 3);
    ray_q = Eigen::Quaterniond(pose_r * mp_.lidar_extrinsic_.block<3, 3>(0, 0));
    ray_q.normalize();
  }
  if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
    return;

  md_.ray_pos_ = ray_pos;
  md_.ray_q_ = ray_q;
  md_.has_ray_pose_ = true;
  updateSlidingMap(md_.ray_pos_);
}

void class4_GridMap3D::slidingMapFrameCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &pose)
{
  if (!validateFrame(pose->header.frame_id, expected_body_odom_frame_, "body_odom"))
    return;

  const geometry_msgs::msg::Point &pos = pose->pose.pose.position;
  md_.sliding_map_frame_pos_ = Eigen::Vector3d(pos.x, pos.y, pos.z);
}

void class4_GridMap3D::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &img)
{
  if (mp_.sensor_type_ != "lidar")
    return;
  if (!validateFrame(img->header.frame_id, expected_point_cloud_frame_, "point_cloud"))
    return;

  if (!md_.has_ray_pose_)
  {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "[GridMap] no sensor_pose received for lidar cloud update");
    return;
  }

  pcl::PointCloud<pcl::PointXYZ> latest_cloud;
  pcl::fromROSMsg(*img, latest_cloud);

  if (latest_cloud.points.size() == 0)
    return;

  const Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();
  const Eigen::Vector3d ray_pos = md_.ray_pos_;
  if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
    return;

  updateSlidingMap(ray_pos);

  md_.proj_points_cnt = 0;

  for (size_t i = 0; i < latest_cloud.points.size(); ++i)
  {
    const pcl::PointXYZ &pt = latest_cloud.points[i];
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
      continue;

    Eigen::Vector3d pt_world;
    if (mp_.cloud_is_world_)
    {
      pt_world = Eigen::Vector3d(pt.x, pt.y, pt.z);
    }
    else
    {
      const Eigen::Vector3d pt_sensor(pt.x, pt.y, pt.z);
      pt_world = sensor_r * pt_sensor + ray_pos;
    }
    const Eigen::Vector3d devi = pt_world - ray_pos;
    const double ray_length = devi.norm();
    const bool in_local_range =
        fabs(devi(0)) <= mp_.local_update_range_(0) && fabs(devi(1)) <= mp_.local_update_range_(1) &&
        fabs(devi(2)) <= mp_.local_update_range_(2);
    if (!in_local_range && ray_length <= mp_.max_ray_length_)
      continue;

    if (md_.proj_points_cnt >= static_cast<int>(md_.proj_points_.size()))
      md_.proj_points_.push_back(pt_world);
    else
      md_.proj_points_[md_.proj_points_cnt] = pt_world;

    md_.proj_points_cnt++;
  }

  if (md_.proj_points_cnt == 0)
    return;

  md_.has_cloud_ = true;
  md_.use_cloud_update_ = true;
  md_.occ_need_update_ = true;
}

void class4_GridMap3D::publishMap()
{

  if (map_pub_->get_subscription_count() == 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = mp_.map_bound_min_idx_;
  Eigen::Vector3i max_cut = mp_.map_bound_max_idx_;

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.min_occupancy_log_)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
          continue;
        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  map_pub_->publish(cloud_msg);
}

void class4_GridMap3D::publishMapInflate(bool all_info)
{

  if (map_inf_pub_->get_subscription_count() == 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = mp_.map_bound_min_idx_;
  Eigen::Vector3i max_cut = mp_.map_bound_max_idx_;

  const std::vector<char> &inflate_buffer = md_.occupancy_buffer_inflate_;
  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (inflate_buffer[toAddress(x, y, z)] == 0)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
          continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  map_inf_pub_->publish(cloud_msg);

  // ROS_INFO("pub map");
}

void class4_GridMap3D::publishSlidingMapFrame()
{
  if (mp_.sliding_map_frame_id_.empty())
    return;

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = node_->now();
  transform.header.frame_id = mp_.frame_id_;
  transform.child_frame_id = mp_.sliding_map_frame_id_;
  transform.transform.translation.x = md_.sliding_map_frame_pos_.x();
  transform.transform.translation.y = md_.sliding_map_frame_pos_.y();
  transform.transform.translation.z = md_.sliding_map_frame_pos_.z();
  transform.transform.rotation.w = 1.0;
  tf_broadcaster_->sendTransform(transform);
}

void class4_GridMap3D::publishSlidingMapBBox()
{
  if (sliding_map_bbox_pub_->get_subscription_count() == 0)
    return;

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = mp_.frame_id_;
  marker.header.stamp = node_->now();
  marker.ns = "sliding_map";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.04;
  marker.color.r = 0.0;
  marker.color.g = 0.8;
  marker.color.b = 1.0;
  marker.color.a = 1.0;

  const Eigen::Vector3d& min_pt = mp_.map_min_boundary_;
  const Eigen::Vector3d& max_pt = mp_.map_max_boundary_;
  Eigen::Vector3d corners[8] = {
      {min_pt.x(), min_pt.y(), min_pt.z()},
      {max_pt.x(), min_pt.y(), min_pt.z()},
      {max_pt.x(), max_pt.y(), min_pt.z()},
      {min_pt.x(), max_pt.y(), min_pt.z()},
      {min_pt.x(), min_pt.y(), max_pt.z()},
      {max_pt.x(), min_pt.y(), max_pt.z()},
      {max_pt.x(), max_pt.y(), max_pt.z()},
      {min_pt.x(), max_pt.y(), max_pt.z()},
  };

  auto pushPoint = [&](const Eigen::Vector3d& p) {
    geometry_msgs::msg::Point point;
    point.x = p.x();
    point.y = p.y();
    point.z = p.z();
    marker.points.push_back(point);
  };

  const int edges[12][2] = {
      {0, 1}, {1, 2}, {2, 3}, {3, 0},
      {4, 5}, {5, 6}, {6, 7}, {7, 4},
      {0, 4}, {1, 5}, {2, 6}, {3, 7},
  };

  for (const auto& edge : edges)
  {
    pushPoint(corners[edge[0]]);
    pushPoint(corners[edge[1]]);
  }

  sliding_map_bbox_pub_->publish(marker);
}

void class4_GridMap3D::publishUnknown()
{
  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  boundIndex(max_cut);
  boundIndex(min_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.clamp_min_log_ - 1e-3)
        {
          Eigen::Vector3d pos;
          indexToPos(Eigen::Vector3i(x, y, z), pos);
          if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
            continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  unknown_pub_->publish(cloud_msg);
}

bool class4_GridMap3D::odomValid() { return md_.has_ray_pose_; }

bool class4_GridMap3D::hasDepthObservation() { return md_.has_first_depth_; }

bool class4_GridMap3D::inputReady()
{
  const bool has_sensor_data =
      mp_.sensor_type_ == "lidar" ? md_.has_cloud_ : md_.has_first_depth_;
  return md_.has_ray_pose_ && has_sensor_data && md_.has_first_occupancy_update_;
}

void class4_GridMap3D::resetInputReadiness()
{
  md_.has_ray_pose_ = false;
  md_.has_cloud_ = false;
  md_.has_first_depth_ = false;
  md_.has_first_occupancy_update_ = false;
}

Eigen::Vector3d class4_GridMap3D::getOrigin() { return mp_.map_origin_; }

// int GridMap::getVoxelNum() {
//   return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
// }

void class4_GridMap3D::getRegion(Eigen::Vector3d &ori, Eigen::Vector3d &size)
{
  ori = mp_.map_origin_, size = mp_.map_size_;
}

// GridMap

void class4_GridMap3D::publishDepthCloud()
{
  if (depth_cloud_pub_->get_subscription_count() == 0)
    return;

  if (md_.proj_points_cnt == 0)
    return;

  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::PointXYZ pt;

  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt.x = md_.proj_points_[i](0);
    pt.y = md_.proj_points_[i](1);
    pt.z = md_.proj_points_[i](2);
    cloud.push_back(pt);
  }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;

  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  cloud_msg.header.stamp = node_->now();
  depth_cloud_pub_->publish(cloud_msg);
}
