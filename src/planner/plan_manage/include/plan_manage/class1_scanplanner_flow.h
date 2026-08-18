#ifndef CLASS1_SCANPLANNER_FLOW_H_
#define CLASS1_SCANPLANNER_FLOW_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <scan_planner_msgs/msg/data_disp.hpp>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>

using std::vector;

namespace codegroup_scanplanner
{

  class class1_scanplanner_flow
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_PATH,
      REPLAN_PATH,
      EXEC_PATH,
      EMERGENCY_STOP
    };
    enum NAVI_MODE
    {
      USE_MANUAL_TARGET = 1,
      USE_TARGET_LIST = 2,
      USE_GLOBAL_PATH = 3,
    };
    enum MOTION_STATE
    {
      MOTION_UNKNOWN,
      MOTION_STATIONARY,
      MOTION_MOVING
    };

    /* planning utils */
    class2_scanplanner_manager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    scan_planner_msgs::msg::DataDisp data_disp_;

    /* parameters */
    int navi_mode_; // 1 manual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double globalpath_same_tolerance_;
    std::vector<Eigen::Vector3d> preset_waypoints_;
    int waypoint_num_;
    double planning_horizon_;
    GlobalPathProgressParameters global_path_progress_parameters_;
    GlobalPathMergeParameters global_path_merge_parameters_;
    bool global_path_closed_loop_{false};
    int global_path_loop_count_{0};
    double goal_progress_tolerance_{0.2};
    double goal_position_tolerance_{0.2};
    double goal_speed_tolerance_{0.1};
    bool adaptive_target_backoff_enabled_{true};
    double adaptive_target_backoff_step_{1.0};
    double minimum_lookahead_distance_{1.0};
    bool direct_corridor_enabled_{true};
    class4_GridMap3D::DirectCorridorParams direct_corridor_parameters_;
    int direct_corridor_clear_confirm_count_{3};
    AvoidanceSmoothnessProfile avoidance_smoothness_profile_;
    double emergency_time_;
    double exec_frequency_{100.0};
    double safety_check_frequency_{20.0};
    double failure_retry_wait_time_{0.2};
    double min_time_between_replans_{0.2};
    double max_time_between_replans_{2.0};
    bool use_odom_velocity_{true};
    bool use_position_velocity_fallback_{true};
    double motion_start_speed_threshold_{0.08};
    double motion_stop_speed_threshold_{0.04};
    double motion_start_confirm_time_{0.2};
    double motion_stop_confirm_time_{0.5};
    double velocity_filter_alpha_{0.35};
    double acceleration_filter_alpha_{0.25};
    double max_valid_speed_{2.0};
    double max_valid_acceleration_{3.0};
    double velocity_disagreement_threshold_{0.5};
    double odom_timeout_{0.5};
    double rviz_goal_height_;
    double self_inflation_z_up_, self_inflation_z_down_;
    double self_double_cylinder_radius_, self_double_cylinder_offset_;
    double body_height_;
    std::string self_inflation_frame_id_;
    std::string planning_frame_, expected_reference_path_frame_, expected_body_odom_frame_;
    std::string body_odom_topic_, global_path_topic_name_, point_cloud_topic_, manual_goal_topic_;
    std::string bspline_topic_, local_path_topic_;
    std::string data_display_topic_, self_inflation_topic_;
    bool strict_frame_check_, publish_local_path_, global_path_add_body_height_;
    bool force_body_direction_at_start_{true};
    bool start_obstacle_guard_enabled_{true};
    double start_obstacle_guard_radius_{0.30};
    double collision_check_max_spatial_step_{0.20};
    double collision_check_max_temporal_step_{0.20};
    bool final_collision_corridor_enabled_{true};
    class4_GridMap3D::DirectCorridorParams final_collision_corridor_parameters_;
    bool use_sim_time_{false};
    double local_path_sample_dt_;
    int local_path_max_samples_;

    /* planning data */
    bool trigger_, have_target_, have_odom_, have_new_target_;
    bool globalpath_is_ready_{false};
    bool class1_have_original_globalpath_to_sampling_{false};
    bool startup_inputs_ready_logged_{false};
    bool preset_started_{false};
    bool rviz_height_ready_;
    bool enable_fail_safe_, need_hover_stop_;
    MOTION_STATE motion_state_{MOTION_UNKNOWN};
    FSM_EXEC_STATE exec_state_;
    int continuously_called_times_{0};
    int replan_fail_count_{0};
    int max_replan_fail_count_{3};
    std::uint64_t planning_attempt_count_{0};
    bool planning_attempt_active_{false};
    bool have_previous_planning_start_{false};
    double planning_frequency_hz_{0.0};
    std::chrono::steady_clock::time_point planning_attempt_start_time_;
    std::chrono::steady_clock::time_point previous_planning_start_time_;
    rclcpp::Time last_freeze_update_time_;
    rclcpp::Time previous_odom_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_successful_replan_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_ros_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time next_replan_retry_time_{0, 0, RCL_ROS_TIME};
    bool have_last_ros_time_{false};
    bool replan_retry_pending_{false};
    // 连续普通规划失败达到上限后，只发布一次原地停止轨迹，但保留当前
    // 目标和规划状态继续重试；成功规划后解除该锁存。
    bool replan_failure_stop_active_{false};
    // 当前位置近障保护锁存：阻塞期间只发布一次原地停止轨迹，随后持续
    // 检测并重试；障碍清除后自动解除，不清除全局目标和progress_s。
    bool start_obstacle_guard_active_{false};
    bool have_previous_odom_sample_{false};
    bool have_last_successful_replan_state_{false};
    double moving_evidence_time_{0.0};
    double stationary_evidence_time_{0.0};
    std::chrono::steady_clock::time_point startup_wait_start_time_;
    std::chrono::steady_clock::time_point last_startup_wait_log_time_;
    std::chrono::steady_clock::time_point last_odom_receive_steady_time_;

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;
    Eigen::Vector3d previous_odom_pos_;
    Eigen::Vector3d last_replan_odom_pos_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    double local_target_global_s_{0.0};
    double selected_lookahead_distance_{0.0};
    GlobalPathMergeInfo current_merge_info_;
    double current_merge_max_curvature_{0.0};
    int current_merge_retry_count_{0};
    std::vector<LocalReferenceSample> current_local_reference_samples_;
    LocalPlanningBranch current_planning_branch_{LocalPlanningBranch::AVOID_OBSTACLE};
    bool have_current_planning_branch_{false};
    int direct_corridor_clear_count_{0};
    std::size_t current_local_progress_mapping_index_{0};
    double current_local_path_s_{0.0};
    double unconsumed_local_motion_{0.0};
    double remaining_local_displacement_slack_{0.0};
    bool local_displacement_budget_initialized_{false};
    // 一旦全局路径的顺序进度到达任务末端，锁存停车等待状态。
    // 只有接受一条真正不同的新全局路径、初始化或ROS时间回跳时才清除；
    // 相同路径重发不能让FSM恢复对零长度剩余路径的规划。
    bool global_path_terminal_wait_latched_{false};
    std::vector<Eigen::Vector3d> active_waypoints_;
    std::vector<Eigen::Vector3d> last_globalpath_waypoints_;
    std::vector<Eigen::Vector3d> class1_original_global_path_points;
    bool have_last_globalpath_{false};
    int current_wp_;

    bool flag_escape_emergency_;

    /* ROS utils */
    rclcpp::Node *node_{nullptr};
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
    rclcpp::Publisher<scan_planner_msgs::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr self_inflation_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromCurrentTraj();
    bool setStartStateFromMeasuredOdom();
    bool applyLocalPathStartDirectionConstraint();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, class1_scanplanner_flow::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void planGlobalTrajbyGivenWps();
    bool planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints);
    bool planNextWaypoint();
    bool isWaypointSequenceMode() const;
    bool adjustGlobalTargetIfOccupied();
    bool getLocalTarget();
    bool buildLocalReferenceSegment(double merge_forward_distance,
                                    GlobalPathMergeInfo *merge_info);
    bool actualLocalTrajectoryPassesDirectCorridor(
        std::vector<ReferenceCollisionInterval> *collision_intervals,
        bool *corridor_check_valid = nullptr,
        bool check_independent_direct_corridor = true,
        double *safe_prefix_stop_time = nullptr) const;
    bool holdForStartObstacleGuard();
    std::vector<ReferenceCollisionInterval> corridorIntervalsToGlobalProgress(
        const class4_GridMap3D::DirectCorridorResult &corridor_result,
        const std::vector<Eigen::Vector3d> &path_positions,
        const std::vector<double> &path_global_s) const;
    void updateGlobalPathProgress(double odom_displacement);
    bool tryUpdateProgressFromLocalPath(double odom_displacement);
    void resetLocalPathProgressTracking();
    void displayGlobalPathProgressDebug();
    bool globalPathMissionTerminalProgressReached() const;
    bool globalPathMissionEndGeometryReached() const;
    bool globalPathMissionComplete() const;
    bool holdOrFinishGlobalPathMissionAtEnd();
    bool finishGlobalPathMissionIfComplete();
    void finishProcess();
    void publishSelfInflationMarker();
    double getOdomYaw() const;
    double estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    void updateLocalTrajTimeFreeze();
    bool validateFrame(const std::string &actual_frame, const std::string &expected_frame,
                       const char *input_name) const;
    bool isSameGlobalpath(const std::vector<Eigen::Vector3d> &waypoints) const;
    bool all_inputs_are_ready() const;
    bool try_process_original_global_path();
    void logReferenceInputWaitStatus();
    bool resetIfRosTimeJumpedBackward();
    bool shouldDelayReplanRetry();
    bool odomStateIsFresh() const;
    void updateMotionState(double speed, double sample_dt);
    const char *motionStateName() const;
    void beginPlanningAttempt();
    void printPlanningResult(bool success);
    void recordReplanFailure();
    void recordReplanSuccess();
    void publishLocalPath(UniformBspline position_traj);

    /* ROS functions */
    void execFSMCallback();
    void checkCollisionCallback();
    void rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
    void waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
    void globalpathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
    void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);

    bool checkCollision();

  public:
    class1_scanplanner_flow(/* args */)
    {
    }
    ~class1_scanplanner_flow()
    {
    }

    void init(rclcpp::Node *node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace codegroup_scanplanner

#endif
