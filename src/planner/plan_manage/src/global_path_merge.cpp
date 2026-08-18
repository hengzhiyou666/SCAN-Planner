#include <plan_manage/global_path_merge.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace codegroup_scanplanner
{
namespace
{

double quinticFade(const double u)
{
  const double clamped = std::clamp(u, 0.0, 1.0);
  const double u2 = clamped * clamped;
  const double u3 = u2 * clamped;
  const double u4 = u3 * clamped;
  const double u5 = u4 * clamped;
  return 1.0 - (10.0 * u3 - 15.0 * u4 + 6.0 * u5);
}

double quinticFadeDerivative(const double u)
{
  const double clamped = std::clamp(u, 0.0, 1.0);
  const double u2 = clamped * clamped;
  const double u3 = u2 * clamped;
  const double u4 = u3 * clamped;
  return -(30.0 * u2 - 60.0 * u3 + 30.0 * u4);
}

bool appendArcSamples(const std::vector<GlobalPathArcSample> &source,
                      std::vector<GlobalPathArcSample> *destination)
{
  if (!destination)
    return false;
  for (const auto &sample : source)
  {
    if (!sample.position.allFinite() || !sample.tangent.allFinite() ||
        !std::isfinite(sample.unwrapped_s))
      return false;
    if (!destination->empty() &&
        std::abs(destination->back().unwrapped_s - sample.unwrapped_s) <=
            1e-9)
    {
      destination->back() = sample;
    }
    else
    {
      destination->push_back(sample);
    }
  }
  return true;
}

}  // namespace

double initialGlobalPathMergeForwardDistance(
    const Eigen::Vector3d &current_position,
    const Eigen::Vector3d &progress_position,
    const GlobalPathMergeParameters &parameters)
{
  if (!current_position.allFinite() || !progress_position.allFinite() ||
      !std::isfinite(parameters.minimum_forward_distance) ||
      !std::isfinite(parameters.lateral_distance_scale) ||
      parameters.minimum_forward_distance < 0.0 ||
      parameters.lateral_distance_scale < 0.0)
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double horizontal_distance =
      (current_position - progress_position).head<2>().norm();
  return std::max(parameters.minimum_forward_distance,
                  parameters.lateral_distance_scale * horizontal_distance);
}

bool buildGlobalPathMergeReference(
    const GlobalPathProgressData &route,
    const Eigen::Vector3d &current_position,
    const double local_target_global_s,
    const double requested_forward_distance,
    const double sample_spacing,
    const double reference_speed,
    const GlobalPathMergeParameters &parameters,
    std::vector<LocalReferenceSample> *reference_samples,
    GlobalPathMergeInfo *merge_info)
{
  if (!reference_samples)
    return false;
  reference_samples->clear();
  if (!route.initialized || !current_position.allFinite() ||
      !std::isfinite(local_target_global_s) ||
      !std::isfinite(requested_forward_distance) ||
      !std::isfinite(sample_spacing) || sample_spacing <= 1e-6 ||
      !std::isfinite(reference_speed) || reference_speed <= 1e-6 ||
      local_target_global_s <= route.unwrapped_progress_s + 1e-6)
  {
    return false;
  }

  const double progress_s = route.unwrapped_progress_s;
  const Eigen::Vector3d progress_position = route.pointAtS(progress_s);
  if (!progress_position.allFinite())
    return false;

  GlobalPathMergeInfo info;
  info.horizontal_distance_to_progress =
      (current_position - progress_position).head<2>().norm();
  info.requested_forward_distance = requested_forward_distance;

  const double remaining_reference_distance =
      local_target_global_s - progress_s;
  if (parameters.enabled)
  {
    if (requested_forward_distance <= 1e-6)
      return false;
    info.actual_forward_distance =
        std::min(requested_forward_distance, remaining_reference_distance);
    info.clipped_by_local_target =
        info.actual_forward_distance + 1e-9 < requested_forward_distance;
  }
  else
  {
    info.actual_forward_distance = 0.0;
    info.clipped_by_local_target = false;
  }
  info.merge_end_global_s = progress_s + info.actual_forward_distance;

  std::vector<GlobalPathArcSample> arc_samples;
  if (parameters.enabled)
  {
    if (!appendArcSamples(
            route.sampleRangeWithS(progress_s, info.merge_end_global_s,
                                   sample_spacing),
            &arc_samples) ||
        !appendArcSamples(
            route.sampleRangeWithS(info.merge_end_global_s,
                                   local_target_global_s, sample_spacing),
            &arc_samples))
    {
      return false;
    }
  }
  else if (!appendArcSamples(
               route.sampleRangeWithS(progress_s, local_target_global_s,
                                      sample_spacing),
               &arc_samples))
  {
    return false;
  }
  if (arc_samples.size() < 2)
    return false;

  const Eigen::Vector3d offset = current_position - progress_position;
  reference_samples->reserve(arc_samples.size() + 1);
  double accumulated_reference_length = 0.0;
  Eigen::Vector3d previous_position = current_position;

  if (!parameters.enabled && offset.norm() > 1e-4)
  {
    LocalReferenceSample start_sample;
    start_sample.position = current_position;
    start_sample.tangent = arc_samples.front().tangent;
    start_sample.global_path_s = progress_s;
    start_sample.reference_time = 0.0;
    reference_samples->push_back(start_sample);
  }

  for (std::size_t index = 0; index < arc_samples.size(); ++index)
  {
    const auto &arc_sample = arc_samples[index];
    LocalReferenceSample sample;
    sample.position = arc_sample.position;
    sample.tangent = arc_sample.tangent;
    sample.global_path_s = arc_sample.unwrapped_s;

    if (parameters.enabled &&
        arc_sample.unwrapped_s <= info.merge_end_global_s + 1e-9)
    {
      const double u = std::clamp(
          (arc_sample.unwrapped_s - progress_s) /
              info.actual_forward_distance,
          0.0, 1.0);
      sample.position += quinticFade(u) * offset;
      Eigen::Vector3d blended_derivative =
          arc_sample.tangent +
          (quinticFadeDerivative(u) / info.actual_forward_distance) * offset;
      if (blended_derivative.norm() > 1e-9)
        sample.tangent = blended_derivative.normalized();
    }

    if (index == 0 && parameters.enabled)
      sample.position = current_position;
    if (!sample.position.allFinite() || !sample.tangent.allFinite())
    {
      reference_samples->clear();
      return false;
    }
    if (!reference_samples->empty())
      accumulated_reference_length +=
          (sample.position - previous_position).norm();
    sample.reference_time = accumulated_reference_length / reference_speed;
    previous_position = sample.position;
    reference_samples->push_back(sample);
  }

  if (reference_samples->size() < 2 ||
      (reference_samples->front().position - current_position).norm() > 1e-9)
  {
    reference_samples->clear();
    return false;
  }
  if (merge_info)
    *merge_info = info;
  return true;
}

double maximumPlanarPolylineCurvature(
    const std::vector<Eigen::Vector3d> &points,
    const double minimum_segment_length)
{
  if (!std::isfinite(minimum_segment_length) ||
      minimum_segment_length <= 0.0)
    return std::numeric_limits<double>::quiet_NaN();

  std::vector<Eigen::Vector2d> filtered;
  filtered.reserve(points.size());
  for (const auto &point : points)
  {
    if (!point.allFinite())
      return std::numeric_limits<double>::quiet_NaN();
    const Eigen::Vector2d planar = point.head<2>();
    if (filtered.empty() ||
        (planar - filtered.back()).norm() >= minimum_segment_length)
      filtered.push_back(planar);
  }
  if (filtered.size() < 3)
    return 0.0;

  double maximum_curvature = 0.0;
  for (std::size_t index = 1; index + 1 < filtered.size(); ++index)
  {
    const Eigen::Vector2d first = filtered[index - 1];
    const Eigen::Vector2d middle = filtered[index];
    const Eigen::Vector2d last = filtered[index + 1];
    const double side_a = (middle - first).norm();
    const double side_b = (last - middle).norm();
    const double side_c = (last - first).norm();
    if (side_a < minimum_segment_length ||
        side_b < minimum_segment_length ||
        side_c < minimum_segment_length)
      continue;
    const double twice_area =
        std::abs((middle.x() - first.x()) * (last.y() - first.y()) -
                 (middle.y() - first.y()) * (last.x() - first.x()));
    const double curvature =
        2.0 * twice_area / (side_a * side_b * side_c);
    if (!std::isfinite(curvature))
      return std::numeric_limits<double>::quiet_NaN();
    maximum_curvature = std::max(maximum_curvature, curvature);
  }
  return maximum_curvature;
}

}  // namespace codegroup_scanplanner
