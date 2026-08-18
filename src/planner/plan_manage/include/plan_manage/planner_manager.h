#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <cstddef>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <plan_manage/avoidance_smoothness.h>
#include <plan_manage/global_path_merge.h>
#include <plan_manage/global_path_progress.h>
#include <plan_manage/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>

namespace codegroup_scanplanner
{

  struct PlannerManagerTestAccess;

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class class2_scanplanner_manager
  {
    // SECTION stable
  public:
    class2_scanplanner_manager();
    ~class2_scanplanner_manager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                       Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit,
                       bool flag_randomPolyTraj, bool enforce_exact_start_boundary = false);
    LocalTrajectoryPlanResult planLocalTrajectoryFromReference(
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const Eigen::Vector3d &target_vel,
        const std::vector<LocalReferenceSample> &reference_samples,
        LocalPlanningBranch branch,
        const std::vector<ReferenceCollisionInterval> &collision_intervals,
        const class4_GridMap3D::DirectCorridorParams &corridor_parameters,
        const AvoidanceSmoothnessProfile &smoothness_profile,
        double merge_end_global_s,
        double maximum_merge_curvature,
        bool enforce_exact_start_boundary = false);
    LocalTrajectoryPlanResult planLegacyTwoPointAvoidance(
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const Eigen::Vector3d &target_pt,
        const Eigen::Vector3d &target_vel, double start_global_s,
        double target_global_s, bool unknown_is_obstacle,
        bool enforce_exact_start_boundary = false);
    bool truncateLocalTrajectoryAtTime(double stop_time);
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                        const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    bool planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                 const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel,
                                 const Eigen::Vector3d &end_acc, bool closed_loop = false);

    /**
     * @brief Computes a conservative sample count for continuous spatial checks.
     *
     * The derivative B-spline control-point convex hull provides an upper bound
     * on curve speed.  The returned count therefore guarantees that the arc
     * length between adjacent uniform-time samples is no greater than
     * @p maximum_curve_step.
     */
    static bool conservativeSpatialSampleCount(
        UniformBspline position_traj, double maximum_curve_step,
        std::size_t maximum_sample_count, std::size_t *sample_count,
        double *maximum_speed_bound = nullptr);

    void initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis = nullptr);

    struct1_scanplanner_parameters pp_;
    struct2_LocalTrajData local_data_;
    class3_GlobalTrajData global_data_;
    GlobalPathProgressData global_path_progress_;
    class4_GridMap3D::Ptr grid_map_;

  private:
    friend struct PlannerManagerTestAccess;

    rclcpp::Node *node_{nullptr};
    /* main planning algorithms & modules */
    PlanningVisualization::Ptr visualization_;

    BsplineOptimizer::Ptr bspline_optimizer_rebound_;

    int continuous_failures_count_{0};

    void updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now);
    bool checkDynamicFeasibility(UniformBspline position_traj);
    double requiredDynamicTimeScale(UniformBspline position_traj) const;
    bool validateWholeTrajectory(UniformBspline position_traj,
                                 bool unknown_is_obstacle) const;
    double maximumOrderedReferenceDeviation(
        UniformBspline position_traj,
        const std::vector<LocalReferenceSample> &reference_samples) const;
    static double maximumMergeCurvature(
        const std::vector<LocalPathProgressSample> &progress_mapping,
        double merge_end_global_s);
    static Eigen::Vector3d alignTerminalVelocityWithReference(
        const Eigen::Vector3d &requested_velocity,
        const std::vector<LocalReferenceSample> &reference_samples);
    std::vector<LocalPathProgressSample> buildLocalProgressMapping(
        UniformBspline position_traj,
        const std::vector<LocalReferenceSample> &reference_samples) const;
    std::vector<LocalReferenceSample> buildAvoidanceProgressGuide(
        const std::vector<LocalReferenceSample> &reference_samples,
        const std::vector<ResolvedAvoidanceInterval> &avoidance_intervals) const;
    static bool projectCurveOntoOrderedGuideForTest(
        const std::vector<Eigen::Vector3d> &curve_points,
        const std::vector<LocalReferenceSample> &guide,
        double max_guide_progress_ratio, double forward_slack,
        double max_lateral_distance,
        std::vector<LocalPathProgressSample> *projections);
    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points);

    // !SECTION stable

    // SECTION developing

  public:
    typedef unique_ptr<class2_scanplanner_manager> Ptr;

    // !SECTION
  };
} // namespace codegroup_scanplanner

#endif
