#ifndef GLOBAL_PATH_MERGE_H_
#define GLOBAL_PATH_MERGE_H_

#include <Eigen/Eigen>

#include <plan_manage/global_path_progress.h>
#include <plan_manage/plan_container.hpp>

#include <vector>

namespace codegroup_scanplanner
{

struct GlobalPathMergeParameters
{
  bool enabled{true};
  double minimum_forward_distance{0.50};
  double lateral_distance_scale{1.0};
  double maximum_forward_distance{2.0};
  double maximum_curvature{2.0};
};

struct GlobalPathMergeInfo
{
  double horizontal_distance_to_progress{0.0};
  double requested_forward_distance{0.0};
  double actual_forward_distance{0.0};
  double merge_end_global_s{0.0};
  bool clipped_by_local_target{false};
};

double initialGlobalPathMergeForwardDistance(
    const Eigen::Vector3d &current_position,
    const Eigen::Vector3d &progress_position,
    const GlobalPathMergeParameters &parameters);

bool buildGlobalPathMergeReference(
    const GlobalPathProgressData &route,
    const Eigen::Vector3d &current_position,
    double local_target_global_s,
    double requested_forward_distance,
    double sample_spacing,
    double reference_speed,
    const GlobalPathMergeParameters &parameters,
    std::vector<LocalReferenceSample> *reference_samples,
    GlobalPathMergeInfo *merge_info = nullptr);

double maximumPlanarPolylineCurvature(
    const std::vector<Eigen::Vector3d> &points,
    double minimum_segment_length = 1e-4);

}  // namespace codegroup_scanplanner

#endif  // GLOBAL_PATH_MERGE_H_
