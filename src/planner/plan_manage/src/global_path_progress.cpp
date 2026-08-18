#include <plan_manage/global_path_progress.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace codegroup_scanplanner
{
namespace
{
constexpr double kEpsilon = 1e-8;
constexpr double kPi = 3.14159265358979323846;
constexpr double kMeaningfulTurnCosine = 0.9998476951563913;  // 1 degree

struct ForwardSeamCrossing
{
  bool crosses{false};
  bool confirmed{false};
};

ForwardSeamCrossing evaluateForwardSeamCrossing(
    double old_unwrapped_s, double candidate_unwrapped_s,
    double total_path_length, double seam_gate_distance,
    double current_odom_displacement)
{
  ForwardSeamCrossing result;
  if (!std::isfinite(old_unwrapped_s) ||
      !std::isfinite(candidate_unwrapped_s) ||
      !std::isfinite(total_path_length) || total_path_length <= kEpsilon ||
      candidate_unwrapped_s <= old_unwrapped_s + kEpsilon)
  {
    return result;
  }

  const auto old_lap = static_cast<long long>(
      std::floor(old_unwrapped_s / total_path_length));
  const auto candidate_lap = static_cast<long long>(
      std::floor(candidate_unwrapped_s / total_path_length));
  result.crosses = candidate_lap > old_lap;
  if (!result.crosses)
    return result;

  // 一次进度更新只能确认一次顺序跨缝，不能凭一个跳变吞掉多圈。
  if (candidate_lap != old_lap + 1)
    return result;

  const double gate_distance = std::clamp(
      seam_gate_distance, 0.0, total_path_length * 0.5);
  const double old_route_s = old_unwrapped_s -
                             static_cast<double>(old_lap) * total_path_length;
  const double candidate_route_s = candidate_unwrapped_s -
                                   static_cast<double>(candidate_lap) * total_path_length;
  const bool old_is_in_end_gate =
      old_route_s >= total_path_length - gate_distance - kEpsilon;
  const bool new_is_in_start_gate =
      candidate_route_s <= gate_distance + kEpsilon;
  const bool have_positive_motion_evidence =
      std::isfinite(current_odom_displacement) &&
      current_odom_displacement > kEpsilon;
  result.confirmed = old_is_in_end_gate && new_is_in_start_gate &&
                     have_positive_motion_evidence;
  return result;
}

double clampUnit(double value)
{
  return std::clamp(value, 0.0, 1.0);
}

double wrapAngle(double angle)
{
  while (angle > kPi)
    angle -= 2.0 * kPi;
  while (angle < -kPi)
    angle += 2.0 * kPi;
  return angle;
}

bool isMeaningfulPolylineVertex(
    const std::vector<Eigen::Vector3d> &points, std::size_t index,
    bool closed_loop)
{
  if (points.size() < 3 || index >= points.size())
    return false;
  if (!closed_loop && (index == 0 || index + 1 == points.size()))
    return false;

  const std::size_t previous = index == 0 ? points.size() - 1 : index - 1;
  const std::size_t next = index + 1 == points.size() ? 0 : index + 1;
  Eigen::Vector3d incoming = points[index] - points[previous];
  Eigen::Vector3d outgoing = points[next] - points[index];
  if (incoming.norm() <= kEpsilon || outgoing.norm() <= kEpsilon)
    return false;
  incoming.normalize();
  outgoing.normalize();
  return incoming.dot(outgoing) < kMeaningfulTurnCosine;
}
}  // namespace

bool resampleGlobalPath(const std::vector<Eigen::Vector3d> &points,
                        double target_spacing,
                        std::vector<Eigen::Vector3d> &resampled_points,
                        GlobalPathResamplingStatistics *statistics,
                        std::vector<double> *resampled_arc_lengths)
{
  resampled_points.clear();
  if (resampled_arc_lengths)
    resampled_arc_lengths->clear();
  if (statistics)
    *statistics = GlobalPathResamplingStatistics{};
  if (points.size() < 2 || !std::isfinite(target_spacing) || target_spacing <= kEpsilon)
    return false;

  std::vector<Eigen::Vector3d> normalized_points;
  normalized_points.reserve(points.size());
  for (const Eigen::Vector3d &point : points)
  {
    if (!point.allFinite())
      return false;
    if (normalized_points.empty() || (point - normalized_points.back()).norm() > kEpsilon)
      normalized_points.push_back(point);
  }
  if (normalized_points.size() < 2)
    return false;

  std::vector<double> accumulated_length(normalized_points.size(), 0.0);
  for (std::size_t index = 1; index < normalized_points.size(); ++index)
  {
    const double segment_length =
        (normalized_points[index] - normalized_points[index - 1]).norm();
    if (!std::isfinite(segment_length) || segment_length <= kEpsilon)
      return false;
    accumulated_length[index] = accumulated_length[index - 1] + segment_length;
  }
  const double total_length = accumulated_length.back();
  if (!std::isfinite(total_length) || total_length <= kEpsilon)
    return false;

  std::vector<double> sample_distances;
  const double exact_multiple_tolerance = std::max(1e-9, target_spacing * 1e-9);
  if (total_length > target_spacing + exact_multiple_tolerance)
  {
    const std::size_t complete_interval_count =
        static_cast<std::size_t>(std::floor(total_length / target_spacing));
    const double remainder =
        total_length - static_cast<double>(complete_interval_count) * target_spacing;
    if (remainder <= exact_multiple_tolerance)
    {
      for (std::size_t index = 1; index < complete_interval_count; ++index)
        sample_distances.push_back(static_cast<double>(index) * target_spacing);
    }
    else
    {
      const std::size_t strict_interval_count = complete_interval_count - 1;
      for (std::size_t index = 1; index <= strict_interval_count; ++index)
        sample_distances.push_back(static_cast<double>(index) * target_spacing);
      const double tail_start = static_cast<double>(strict_interval_count) * target_spacing;
      sample_distances.push_back(tail_start + (total_length - tail_start) * 0.5);
    }
  }

  resampled_points.reserve(sample_distances.size() + 2);
  resampled_points.push_back(normalized_points.front());
  std::size_t segment_index = 0;
  for (double sample_distance : sample_distances)
  {
    while (segment_index + 1 < accumulated_length.size() - 1 &&
           accumulated_length[segment_index + 1] < sample_distance)
    {
      ++segment_index;
    }
    const double segment_start_s = accumulated_length[segment_index];
    const double segment_length =
        accumulated_length[segment_index + 1] - segment_start_s;
    if (segment_length <= kEpsilon)
      return false;
    const double ratio = clampUnit((sample_distance - segment_start_s) / segment_length);
    resampled_points.push_back(
        normalized_points[segment_index] +
        ratio * (normalized_points[segment_index + 1] - normalized_points[segment_index]));
  }
  resampled_points.push_back(normalized_points.back());

  if (resampled_arc_lengths)
  {
    resampled_arc_lengths->reserve(sample_distances.size() + 2);
    resampled_arc_lengths->push_back(0.0);
    resampled_arc_lengths->insert(resampled_arc_lengths->end(),
                                  sample_distances.begin(), sample_distances.end());
    resampled_arc_lengths->push_back(total_length);
  }

  if (statistics)
  {
    std::vector<double> boundaries;
    boundaries.reserve(sample_distances.size() + 2);
    boundaries.push_back(0.0);
    boundaries.insert(boundaries.end(), sample_distances.begin(), sample_distances.end());
    boundaries.push_back(total_length);
    statistics->average_spacing =
        total_length / static_cast<double>(boundaries.size() - 1);
    statistics->minimum_spacing = std::numeric_limits<double>::infinity();
    for (std::size_t index = 1; index < boundaries.size(); ++index)
    {
      const double spacing = boundaries[index] - boundaries[index - 1];
      statistics->minimum_spacing = std::min(statistics->minimum_spacing, spacing);
      statistics->maximum_spacing = std::max(statistics->maximum_spacing, spacing);
    }
  }
  return true;
}

std::vector<double> buildAdaptiveLookaheadCandidates(
    double initial_lookahead, bool enabled, double backoff_step,
    double minimum_lookahead)
{
  std::vector<double> candidates;
  if (!std::isfinite(initial_lookahead) || initial_lookahead <= kEpsilon)
    return candidates;

  candidates.push_back(initial_lookahead);
  if (!enabled || !std::isfinite(backoff_step) || backoff_step <= kEpsilon ||
      !std::isfinite(minimum_lookahead) || minimum_lookahead <= kEpsilon ||
      initial_lookahead <= minimum_lookahead + kEpsilon)
  {
    return candidates;
  }

  for (double candidate = initial_lookahead - backoff_step;
       candidate > minimum_lookahead + kEpsilon;
       candidate -= backoff_step)
  {
    candidates.push_back(candidate);
  }
  candidates.push_back(minimum_lookahead);
  return candidates;
}

void GlobalPathProgressData::clear()
{
  complete_global_path_points.clear();
  cumulative_path_distances.clear();
  resampled_global_path_points.clear();
  resampled_point_distances.clear();
  globalpath_unfinished.clear();
  total_path_length = 0.0;
  progress_s = 0.0;
  unwrapped_progress_s = 0.0;
  current_segment_index = 0;
  next_unfinished_point_index = 0;
  confirmed_seam_crossings = 0;
  lap_count = 0;
  closed_loop = false;
  initialized = false;
  have_confirmed_progress = false;
  unconsumed_odom_distance = 0.0;
  remaining_displacement_slack = 0.0;
  displacement_budget_initialized = false;
}

bool GlobalPathProgressData::initialize(const std::vector<Eigen::Vector3d> &points,
                                        bool route_is_closed_loop)
{
  clear();
  closed_loop = route_is_closed_loop;
  if (points.size() < 2)
    return false;

  complete_global_path_points.reserve(points.size());
  for (const Eigen::Vector3d &point : points)
  {
    if (!point.allFinite())
      return false;
    if (complete_global_path_points.empty() ||
        (point - complete_global_path_points.back()).norm() > kEpsilon)
    {
      complete_global_path_points.push_back(point);
    }
  }

  if (complete_global_path_points.size() < 2)
    return false;

  if (closed_loop &&
      (complete_global_path_points.front() - complete_global_path_points.back()).norm() <= kEpsilon)
  {
    complete_global_path_points.pop_back();
  }
  if (complete_global_path_points.size() < 2)
    return false;

  cumulative_path_distances.assign(complete_global_path_points.size(), 0.0);
  for (std::size_t index = 1; index < complete_global_path_points.size(); ++index)
  {
    const double length =
        (complete_global_path_points[index] - complete_global_path_points[index - 1]).norm();
    if (!std::isfinite(length) || length <= kEpsilon)
      return false;
    cumulative_path_distances[index] = cumulative_path_distances[index - 1] + length;
  }

  total_path_length = cumulative_path_distances.back();
  if (closed_loop)
  {
    const double seam_length =
        (complete_global_path_points.front() - complete_global_path_points.back()).norm();
    if (!std::isfinite(seam_length) || seam_length <= kEpsilon)
      return false;
    total_path_length += seam_length;
  }

  if (!std::isfinite(total_path_length) || total_path_length <= kEpsilon)
    return false;

  initialized = true;
  resampled_global_path_points = complete_global_path_points;
  resampled_point_distances = cumulative_path_distances;
  rebuildUnfinishedPath();
  return true;
}

bool GlobalPathProgressData::setProgressCheckpoints(
    const std::vector<Eigen::Vector3d> &points,
    const std::vector<double> &arc_lengths)
{
  if (!initialized || points.empty() || points.size() != arc_lengths.size())
    return false;
  for (std::size_t index = 0; index < points.size(); ++index)
  {
    if (!points[index].allFinite() || !std::isfinite(arc_lengths[index]) ||
        arc_lengths[index] < -kEpsilon ||
        arc_lengths[index] > total_path_length + kEpsilon ||
        (index > 0 && arc_lengths[index] <= arc_lengths[index - 1] + kEpsilon))
    {
      return false;
    }
  }
  resampled_global_path_points = points;
  resampled_point_distances = arc_lengths;
  next_unfinished_point_index = 0;
  rebuildUnfinishedPath();
  return true;
}

std::size_t GlobalPathProgressData::segmentCount() const
{
  if (!initialized || complete_global_path_points.size() < 2)
    return 0;
  return closed_loop ? complete_global_path_points.size()
                     : complete_global_path_points.size() - 1;
}

double GlobalPathProgressData::segmentStartS(std::size_t segment_index) const
{
  if (segment_index >= segmentCount())
    return total_path_length;
  if (segment_index < cumulative_path_distances.size())
    return cumulative_path_distances[segment_index];
  return total_path_length;
}

double GlobalPathProgressData::segmentLength(std::size_t segment_index) const
{
  if (segment_index >= segmentCount())
    return 0.0;
  return (segmentEnd(segment_index) - segmentStart(segment_index)).norm();
}

Eigen::Vector3d GlobalPathProgressData::segmentStart(std::size_t segment_index) const
{
  return complete_global_path_points.at(segment_index);
}

Eigen::Vector3d GlobalPathProgressData::segmentEnd(std::size_t segment_index) const
{
  if (segment_index + 1 < complete_global_path_points.size())
    return complete_global_path_points[segment_index + 1];
  return complete_global_path_points.front();
}

Eigen::Vector3d GlobalPathProgressData::pointAtS(double route_s) const
{
  if (!initialized)
    return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

  if (closed_loop)
  {
    route_s = std::fmod(route_s, total_path_length);
    if (route_s < 0.0)
      route_s += total_path_length;
  }
  else
  {
    route_s = std::clamp(route_s, 0.0, total_path_length);
  }

  for (std::size_t index = 0; index < segmentCount(); ++index)
  {
    const double start_s = segmentStartS(index);
    const double length = segmentLength(index);
    if (route_s < start_s + length - kEpsilon || index + 1 == segmentCount())
    {
      const double ratio = length > kEpsilon ? clampUnit((route_s - start_s) / length) : 0.0;
      return segmentStart(index) + ratio * (segmentEnd(index) - segmentStart(index));
    }
  }
  return complete_global_path_points.back();
}

Eigen::Vector3d GlobalPathProgressData::tangentAtS(double route_s) const
{
  if (!initialized)
    return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());

  if (closed_loop)
  {
    route_s = std::fmod(route_s, total_path_length);
    if (route_s < 0.0)
      route_s += total_path_length;
  }
  else
  {
    route_s = std::clamp(route_s, 0.0, std::max(0.0, total_path_length - kEpsilon));
  }

  for (std::size_t index = 0; index < segmentCount(); ++index)
  {
    const double start_s = segmentStartS(index);
    const double length = segmentLength(index);
    // 目标恰好落在内部拐点时采用“离开拐点后的下一段”方向，而不是仍沿用
    // 入弯前一段方向。这样局部目标速度会顺着接下来要走的路径，而不会在
    // 直角/U形顶点处继续指向旧方向。开放路径末端仍使用最后一段切向。
    if (route_s < start_s + length - kEpsilon || index + 1 == segmentCount())
    {
      Eigen::Vector3d tangent = segmentEnd(index) - segmentStart(index);
      const double norm = tangent.norm();
      if (norm > kEpsilon)
        return tangent / norm;
      break;
    }
  }
  return Eigen::Vector3d::Zero();
}

std::vector<Eigen::Vector3d> GlobalPathProgressData::sampleRange(
    double start_s, double end_s, double spacing) const
{
  std::vector<Eigen::Vector3d> samples;
  const auto arc_samples = sampleRangeWithS(start_s, end_s, spacing);
  samples.reserve(arc_samples.size());
  for (const auto &sample : arc_samples)
    samples.push_back(sample.position);
  return samples;
}

std::vector<GlobalPathArcSample> GlobalPathProgressData::sampleRangeWithS(
    double start_s, double end_s, double spacing) const
{
  std::vector<GlobalPathArcSample> samples;
  if (!initialized || !std::isfinite(start_s) || !std::isfinite(end_s) ||
      !std::isfinite(spacing) || spacing <= kEpsilon || end_s < start_s)
  {
    return samples;
  }

  const double maximum_end = closed_loop ? start_s + total_path_length : total_path_length;
  end_s = std::min(end_s, maximum_end);

  // 规则距离采样之外，强制保留区间内原始折线的全部拐点。否则当采样起点
  // 不是20cm整数倍时，直角或U形顶点可能被跨过，后续B样条仍可能圆角抄近路。
  std::vector<double> ordered_sample_s;
  ordered_sample_s.push_back(start_s);
  for (double route_s = start_s + spacing; route_s < end_s - kEpsilon; route_s += spacing)
    ordered_sample_s.push_back(route_s);

  const long long first_lap = closed_loop
                                  ? static_cast<long long>(std::floor(start_s / total_path_length))
                                  : 0;
  const long long last_lap = closed_loop
                                 ? static_cast<long long>(std::floor(end_s / total_path_length))
                                 : 0;
  for (long long lap = first_lap; lap <= last_lap; ++lap)
  {
    const double lap_offset = static_cast<double>(lap) * total_path_length;
    for (std::size_t vertex_index = 0;
         vertex_index < cumulative_path_distances.size(); ++vertex_index)
    {
      if (!isMeaningfulPolylineVertex(complete_global_path_points,
                                      vertex_index, closed_loop))
        continue;
      const double vertex_s = cumulative_path_distances[vertex_index];
      const double unwrapped_vertex_s = vertex_s + lap_offset;
      if (unwrapped_vertex_s > start_s + kEpsilon &&
          unwrapped_vertex_s < end_s - kEpsilon)
      {
        ordered_sample_s.push_back(unwrapped_vertex_s);
      }
    }
  }
  if (end_s > start_s + kEpsilon)
    ordered_sample_s.push_back(end_s);

  std::sort(ordered_sample_s.begin(), ordered_sample_s.end());
  ordered_sample_s.erase(
      std::unique(ordered_sample_s.begin(), ordered_sample_s.end(),
                  [](double lhs, double rhs) { return std::abs(lhs - rhs) <= kEpsilon; }),
      ordered_sample_s.end());
  samples.reserve(ordered_sample_s.size());
  for (double route_s : ordered_sample_s)
  {
    GlobalPathArcSample sample;
    sample.position = pointAtS(route_s);
    sample.tangent = tangentAtS(route_s);
    sample.unwrapped_s = route_s;
    samples.push_back(sample);
  }
  return samples;
}

bool GlobalPathProgressData::update(
    const Eigen::Vector3d &position,
    const Eigen::Vector3d &forward_direction,
    double odom_displacement,
    const GlobalPathProgressParameters &parameters,
    GlobalPathProjection *accepted_projection)
{
  if (!initialized || !position.allFinite() || segmentCount() == 0)
    return false;

  if (accepted_projection)
    *accepted_projection = GlobalPathProjection{};

  accrueDisplacementBudget(odom_displacement, parameters);

  Eigen::Vector2d forward_xy = forward_direction.head<2>();
  const bool have_heading = forward_xy.allFinite() && forward_xy.norm() > kEpsilon;
  if (have_heading)
    forward_xy.normalize();

  const double lower_unwrapped = std::max(0.0, unwrapped_progress_s - parameters.search_backward_distance);
  const double upper_unwrapped = unwrapped_progress_s + parameters.search_forward_distance;
  // displacement_slack是整条全局路径预算中的一次性固定余量，不随更新帧数
  // 重新发放。路线初始化后累计可接受进度始终不超过
  // displacement_scale * 累计真实运动 + 一次性slack。
  const double allowed_jump = std::min(
      parameters.max_jump_distance, availableProgressAdvance(parameters));

  GlobalPathProjection best;
  double best_score = std::numeric_limits<double>::infinity();

  for (std::size_t index = 0; index < segmentCount(); ++index)
  {
    const Eigen::Vector3d start = segmentStart(index);
    const Eigen::Vector3d delta = segmentEnd(index) - start;
    const double length_squared = delta.squaredNorm();
    if (length_squared <= kEpsilon)
      continue;

    const double ratio = clampUnit((position - start).dot(delta) / length_squared);
    const Eigen::Vector3d projection = start + ratio * delta;
    const double lateral_distance = (position - projection).norm();
    if (!std::isfinite(lateral_distance) ||
        lateral_distance > parameters.max_lateral_distance)
      continue;

    Eigen::Vector3d tangent = delta.normalized();
    double heading_error = 0.0;
    if (have_heading)
    {
      const double tangent_yaw = std::atan2(tangent.y(), tangent.x());
      const double forward_yaw = std::atan2(forward_xy.y(), forward_xy.x());
      heading_error = std::abs(wrapAngle(tangent_yaw - forward_yaw));
      if (heading_error > parameters.max_heading_error_rad)
        continue;
    }

    const double route_s = segmentStartS(index) + ratio * std::sqrt(length_squared);
    if (!have_confirmed_progress && closed_loop &&
        route_s > total_path_length - parameters.loop_seam_distance)
    {
      continue;
    }
    const long long current_lap =
        total_path_length > kEpsilon
            ? static_cast<long long>(std::floor(unwrapped_progress_s / total_path_length))
            : 0;

    std::vector<double> candidate_unwrapped_values;
    if (closed_loop)
    {
      for (long long lap = std::max<long long>(0, current_lap - 1); lap <= current_lap + 1; ++lap)
        candidate_unwrapped_values.push_back(route_s + static_cast<double>(lap) * total_path_length);
    }
    else
    {
      candidate_unwrapped_values.push_back(route_s);
    }

    for (const double candidate_unwrapped : candidate_unwrapped_values)
    {
      if (candidate_unwrapped < lower_unwrapped - kEpsilon ||
          candidate_unwrapped > upper_unwrapped + kEpsilon)
        continue;

      const double progress_delta = candidate_unwrapped - unwrapped_progress_s;
      if (progress_delta < -parameters.backward_tolerance - kEpsilon)
        continue;

      if (closed_loop)
      {
        const ForwardSeamCrossing seam_crossing = evaluateForwardSeamCrossing(
            unwrapped_progress_s, candidate_unwrapped, total_path_length,
            parameters.loop_seam_distance, odom_displacement);
        if (seam_crossing.crosses && !seam_crossing.confirmed)
          continue;
      }

      const double score = lateral_distance + 0.15 * heading_error +
                           0.05 * std::abs(progress_delta);
      if (score < best_score)
      {
        best_score = score;
        best.valid = true;
        best.segment_index = index;
        best.segment_ratio = ratio;
        best.route_s = route_s;
        best.unwrapped_s = candidate_unwrapped;
        best.lateral_distance = lateral_distance;
        best.heading_error_rad = heading_error;
        best.position = projection;
        best.tangent = tangent;
      }
    }
  }

  if (!best.valid)
    return false;

  // 先确定几何和拓扑上最合理的投影，再单独检查这一步是否允许推进。
  // 若真实投影跳得过远，则整次拒绝，不能退而选择较远的旧线段端点。
  const double accepted_progress_delta = best.unwrapped_s - unwrapped_progress_s;
  const bool have_current_motion = std::isfinite(odom_displacement) &&
                                   odom_displacement > kEpsilon;
  if (accepted_progress_delta > kEpsilon && !have_current_motion)
    return false;
  if (accepted_progress_delta > allowed_jump + kEpsilon)
    return false;

  const double old_unwrapped = unwrapped_progress_s;
  const ForwardSeamCrossing seam_crossing = closed_loop
                                                ? evaluateForwardSeamCrossing(
                                                      old_unwrapped, best.unwrapped_s,
                                                      total_path_length,
                                                      parameters.loop_seam_distance,
                                                      odom_displacement)
                                                : ForwardSeamCrossing{};
  unwrapped_progress_s = std::max(unwrapped_progress_s, best.unwrapped_s);
  if (closed_loop)
  {
    if (seam_crossing.confirmed)
    {
      ++confirmed_seam_crossings;
      lap_count = confirmed_seam_crossings;
    }
    progress_s = std::fmod(unwrapped_progress_s, total_path_length);
    if (progress_s < 0.0)
      progress_s += total_path_length;
  }
  else
  {
    progress_s = std::clamp(unwrapped_progress_s, 0.0, total_path_length);
    lap_count = 0;
  }
  if (best.unwrapped_s + kEpsilon >= old_unwrapped)
    current_segment_index = best.segment_index;
  have_confirmed_progress = true;
  consumeProgressAdvance(accepted_progress_delta, parameters);

  if (!closed_loop)
  {
    while (next_unfinished_point_index < resampled_point_distances.size() &&
           resampled_point_distances[next_unfinished_point_index] <= progress_s + kEpsilon)
    {
      ++next_unfinished_point_index;
    }
  }
  else if (unwrapped_progress_s > old_unwrapped + kEpsilon)
  {
    const auto next = std::upper_bound(resampled_point_distances.begin(),
                                       resampled_point_distances.end(),
                                       progress_s + kEpsilon);
    next_unfinished_point_index =
        next == resampled_point_distances.end()
            ? 0
            : static_cast<std::size_t>(std::distance(resampled_point_distances.begin(), next));
  }
  rebuildUnfinishedPath();

  if (accepted_projection)
    *accepted_projection = best;
  return true;
}

bool GlobalPathProgressData::advanceFromLocalPathMapping(
    double candidate_unwrapped_s, double odom_displacement,
    const GlobalPathProgressParameters &parameters)
{
  if (!initialized || !std::isfinite(candidate_unwrapped_s))
    return false;
  accrueDisplacementBudget(odom_displacement, parameters);

  const double allowed_jump = std::min(
      parameters.max_jump_distance, availableProgressAdvance(parameters));
  const double delta = candidate_unwrapped_s - unwrapped_progress_s;
  const bool have_current_motion = std::isfinite(odom_displacement) &&
                                   odom_displacement > kEpsilon;
  if (delta < -parameters.backward_tolerance - kEpsilon ||
      (delta > kEpsilon && !have_current_motion) ||
      delta > allowed_jump + kEpsilon)
    return false;

  const double old_unwrapped = unwrapped_progress_s;
  const ForwardSeamCrossing seam_crossing = closed_loop
                                                ? evaluateForwardSeamCrossing(
                                                      old_unwrapped,
                                                      candidate_unwrapped_s,
                                                      total_path_length,
                                                      parameters.loop_seam_distance,
                                                      odom_displacement)
                                                : ForwardSeamCrossing{};
  if (seam_crossing.crosses && !seam_crossing.confirmed)
    return false;

  unwrapped_progress_s = std::max(unwrapped_progress_s, candidate_unwrapped_s);
  if (closed_loop)
  {
    if (seam_crossing.confirmed)
    {
      ++confirmed_seam_crossings;
      lap_count = confirmed_seam_crossings;
    }
    progress_s = std::fmod(unwrapped_progress_s, total_path_length);
    if (progress_s < 0.0)
      progress_s += total_path_length;
  }
  else
  {
    unwrapped_progress_s = std::clamp(unwrapped_progress_s, 0.0, total_path_length);
    progress_s = unwrapped_progress_s;
    lap_count = 0;
  }

  const double route_s_for_index = closed_loop ? progress_s : unwrapped_progress_s;
  auto segment_end = std::upper_bound(cumulative_path_distances.begin(),
                                      cumulative_path_distances.end(),
                                      route_s_for_index + kEpsilon);
  current_segment_index = segment_end == cumulative_path_distances.begin()
                              ? 0
                              : std::min<std::size_t>(
                                    segmentCount() - 1,
                                    static_cast<std::size_t>(
                                        std::distance(cumulative_path_distances.begin(),
                                                      segment_end) - 1));

  if (!closed_loop)
  {
    while (next_unfinished_point_index < resampled_point_distances.size() &&
           resampled_point_distances[next_unfinished_point_index] <= progress_s + kEpsilon)
      ++next_unfinished_point_index;
  }
  else if (unwrapped_progress_s > old_unwrapped + kEpsilon)
  {
    const auto next = std::upper_bound(resampled_point_distances.begin(),
                                       resampled_point_distances.end(),
                                       progress_s + kEpsilon);
    next_unfinished_point_index =
        next == resampled_point_distances.end()
            ? 0
            : static_cast<std::size_t>(std::distance(resampled_point_distances.begin(), next));
  }
  have_confirmed_progress = true;
  consumeProgressAdvance(delta, parameters);
  rebuildUnfinishedPath();
  return true;
}

void GlobalPathProgressData::accrueDisplacementBudget(
    double odom_displacement,
    const GlobalPathProgressParameters &parameters)
{
  if (!displacement_budget_initialized)
  {
    remaining_displacement_slack =
        std::isfinite(parameters.displacement_slack)
            ? std::max(0.0, parameters.displacement_slack)
            : 0.0;
    displacement_budget_initialized = true;
  }
  if (std::isfinite(odom_displacement) && odom_displacement > 0.0)
    unconsumed_odom_distance += odom_displacement;
}

double GlobalPathProgressData::availableProgressAdvance(
    const GlobalPathProgressParameters &parameters) const
{
  const double scale = std::isfinite(parameters.displacement_scale)
                           ? std::max(0.0, parameters.displacement_scale)
                           : 0.0;
  return std::max(0.0, unconsumed_odom_distance) * scale +
         std::max(0.0, remaining_displacement_slack);
}

void GlobalPathProgressData::consumeProgressAdvance(
    double progress_advance,
    const GlobalPathProgressParameters &parameters)
{
  if (!std::isfinite(progress_advance) || progress_advance <= kEpsilon)
    return;

  const double scale = std::isfinite(parameters.displacement_scale)
                           ? std::max(0.0, parameters.displacement_scale)
                           : 0.0;
  const double motion_credit = unconsumed_odom_distance * scale;
  const double consumed_motion_credit = std::min(progress_advance, motion_credit);
  if (scale > kEpsilon)
  {
    unconsumed_odom_distance = std::max(
        0.0, unconsumed_odom_distance - consumed_motion_credit / scale);
  }
  const double consumed_slack = progress_advance - consumed_motion_credit;
  remaining_displacement_slack = std::max(
      0.0, remaining_displacement_slack - consumed_slack);
}

double GlobalPathProgressData::remainingDistance() const
{
  if (!initialized)
    return std::numeric_limits<double>::infinity();
  if (closed_loop)
    return total_path_length - progress_s;
  return std::max(0.0, total_path_length - progress_s);
}

void GlobalPathProgressData::rebuildUnfinishedPath()
{
  globalpath_unfinished.clear();
  if (!initialized || resampled_global_path_points.empty())
    return;

  // 未完成路径既要保留严格重采样检查点，也必须保留原始折线拐点。若只连接
  // 20cm检查点，一个采样点恰好位于拐角前、下一个位于拐角后时，显示出来的
  // 折线会从拐角内侧切过去，容易让调试者误以为规划器允许抄近路。
  std::vector<std::pair<double, Eigen::Vector3d>> ordered_points;
  const double start_unwrapped_s = unwrapped_progress_s;
  const double end_unwrapped_s = closed_loop
                                     ? start_unwrapped_s + total_path_length
                                     : total_path_length;
  ordered_points.emplace_back(start_unwrapped_s, pointAtS(start_unwrapped_s));

  const auto append_after_progress = [&](double route_s,
                                         const Eigen::Vector3d &point) {
    double unwrapped_s = route_s;
    if (closed_loop)
    {
      const double lap = std::floor(start_unwrapped_s / total_path_length);
      unwrapped_s += lap * total_path_length;
      while (unwrapped_s <= start_unwrapped_s + kEpsilon)
        unwrapped_s += total_path_length;
    }
    if (unwrapped_s > start_unwrapped_s + kEpsilon &&
        unwrapped_s <= end_unwrapped_s + kEpsilon)
    {
      ordered_points.emplace_back(unwrapped_s, point);
    }
  };

  for (std::size_t index = 0; index < resampled_global_path_points.size(); ++index)
    append_after_progress(resampled_point_distances[index],
                          resampled_global_path_points[index]);
  for (std::size_t index = 0; index < complete_global_path_points.size(); ++index)
  {
    if (isMeaningfulPolylineVertex(complete_global_path_points, index,
                                   closed_loop))
    {
      append_after_progress(cumulative_path_distances[index],
                            complete_global_path_points[index]);
    }
  }

  if (!closed_loop)
    ordered_points.emplace_back(total_path_length,
                                complete_global_path_points.back());
  else
    ordered_points.emplace_back(end_unwrapped_s, pointAtS(end_unwrapped_s));

  std::sort(ordered_points.begin(), ordered_points.end(),
            [](const auto &lhs, const auto &rhs) { return lhs.first < rhs.first; });
  ordered_points.erase(
      std::unique(ordered_points.begin(), ordered_points.end(),
                  [](const auto &lhs, const auto &rhs) {
                    return std::abs(lhs.first - rhs.first) <= kEpsilon;
                  }),
      ordered_points.end());
  globalpath_unfinished.reserve(ordered_points.size());
  for (const auto &entry : ordered_points)
    globalpath_unfinished.push_back(entry.second);
}

}  // namespace codegroup_scanplanner
