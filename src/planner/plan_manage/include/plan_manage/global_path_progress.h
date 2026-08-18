#ifndef GLOBAL_PATH_PROGRESS_H_
#define GLOBAL_PATH_PROGRESS_H_

#include <Eigen/Eigen>

#include <cstddef>
#include <vector>

namespace codegroup_scanplanner
{

struct GlobalPathResamplingStatistics
{
  double average_spacing{0.0};
  double minimum_spacing{0.0};
  double maximum_spacing{0.0};
};

bool resampleGlobalPath(const std::vector<Eigen::Vector3d> &points,
                        double target_spacing,
                        std::vector<Eigen::Vector3d> &resampled_points,
                        GlobalPathResamplingStatistics *statistics = nullptr,
                        std::vector<double> *resampled_arc_lengths = nullptr);

std::vector<double> buildAdaptiveLookaheadCandidates(
    double initial_lookahead, bool enabled, double backoff_step,
    double minimum_lookahead);

struct GlobalPathArcSample
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tangent{Eigen::Vector3d::Zero()};
  double unwrapped_s{0.0};
};

struct GlobalPathProgressParameters
{
  double search_backward_distance{0.4};
  double search_forward_distance{2.0};
  double max_lateral_distance{1.0};
  double max_heading_error_rad{1.3962634015954636};
  double max_jump_distance{0.8};
  double backward_tolerance{0.1};
  double displacement_scale{2.0};
  double displacement_slack{0.05};
  double loop_seam_distance{0.5};
};

struct GlobalPathProjection
{
  bool valid{false};
  std::size_t segment_index{0};
  double segment_ratio{0.0};
  double route_s{0.0};
  double unwrapped_s{0.0};
  double lateral_distance{0.0};
  double heading_error_rad{0.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tangent{Eigen::Vector3d::Zero()};
};

struct GlobalPathProgressData
{
  std::vector<Eigen::Vector3d> complete_global_path_points;
  std::vector<double> cumulative_path_distances;
  std::vector<Eigen::Vector3d> resampled_global_path_points;
  std::vector<double> resampled_point_distances;
  std::vector<Eigen::Vector3d> globalpath_unfinished;

  double total_path_length{0.0};
  double progress_s{0.0};
  double unwrapped_progress_s{0.0};
  std::size_t current_segment_index{0};
  std::size_t next_unfinished_point_index{0};
  // 只有真实运动证据和跨缝门区同时成立时才增加；不由unwrapped进度取整推算。
  std::size_t confirmed_seam_crossings{0};
  std::size_t lap_count{0};
  bool closed_loop{false};
  bool initialized{false};
  bool have_confirmed_progress{false};
  double unconsumed_odom_distance{0.0};
  double remaining_displacement_slack{0.0};
  bool displacement_budget_initialized{false};

  void clear();
  bool initialize(const std::vector<Eigen::Vector3d> &points, bool route_is_closed_loop);
  bool setProgressCheckpoints(const std::vector<Eigen::Vector3d> &points,
                              const std::vector<double> &arc_lengths);
  std::size_t segmentCount() const;
  double segmentStartS(std::size_t segment_index) const;
  double segmentLength(std::size_t segment_index) const;
  Eigen::Vector3d segmentStart(std::size_t segment_index) const;
  Eigen::Vector3d segmentEnd(std::size_t segment_index) const;
  Eigen::Vector3d pointAtS(double route_s) const;
  Eigen::Vector3d tangentAtS(double route_s) const;
  std::vector<Eigen::Vector3d> sampleRange(double start_s, double end_s,
                                           double spacing) const;
  std::vector<GlobalPathArcSample> sampleRangeWithS(double start_s, double end_s,
                                                     double spacing) const;
  bool update(const Eigen::Vector3d &position,
              const Eigen::Vector3d &forward_direction,
              double odom_displacement,
              const GlobalPathProgressParameters &parameters,
              GlobalPathProjection *accepted_projection = nullptr);
  bool advanceFromLocalPathMapping(
      double candidate_unwrapped_s, double odom_displacement,
      const GlobalPathProgressParameters &parameters);
  double remainingDistance() const;

private:
  void accrueDisplacementBudget(
      double odom_displacement,
      const GlobalPathProgressParameters &parameters);
  double availableProgressAdvance(
      const GlobalPathProgressParameters &parameters) const;
  void consumeProgressAdvance(
      double progress_advance,
      const GlobalPathProgressParameters &parameters);
  void rebuildUnfinishedPath();
};

}  // namespace codegroup_scanplanner

#endif  // GLOBAL_PATH_PROGRESS_H_
