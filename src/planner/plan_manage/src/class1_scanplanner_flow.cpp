
#include <plan_manage/class1_scanplanner_flow.h>
#include <plan_env/double_cylinder_geometry.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace
{
  constexpr int64_t kRosTimeJumpThresholdNanoseconds = 500000000; // 0.5 s

  std::chrono::nanoseconds periodFromFrequency(double frequency)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / frequency));
  }

  template <typename T>
  T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value)
  {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
  }
} // namespace

namespace codegroup_scanplanner
{

  void class1_scanplanner_flow::init(rclcpp::Node *node)
  {
    node_ = node;
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    have_new_target_ = false;
    have_last_globalpath_ = false;
    globalpath_is_ready_ = false;
    class1_have_original_globalpath_to_sampling_ = false;
    startup_inputs_ready_logged_ = false;
    have_last_ros_time_ = false;
    last_globalpath_waypoints_.clear();
    class1_original_global_path_points.clear();
    rviz_height_ready_ = false;
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    motion_state_ = MOTION_UNKNOWN;
    have_previous_odom_sample_ = false;
    have_last_successful_replan_state_ = false;
    moving_evidence_time_ = 0.0;
    stationary_evidence_time_ = 0.0;
    replan_fail_count_ = 0;
    planning_attempt_count_ = 0;
    planning_attempt_active_ = false;
    have_previous_planning_start_ = false;
    planning_frequency_hz_ = 0.0;
    planning_attempt_start_time_ = std::chrono::steady_clock::now();
    previous_planning_start_time_ = planning_attempt_start_time_;
    replan_retry_pending_ = false;
    replan_failure_stop_active_ = false;
    start_obstacle_guard_active_ = false;
    last_freeze_update_time_ = node_->now();
    next_replan_retry_time_ = node_->now();
    startup_wait_start_time_ = std::chrono::steady_clock::now();
    last_startup_wait_log_time_ = startup_wait_start_time_;
    last_odom_receive_steady_time_ = startup_wait_start_time_;
    odom_pos_.setZero();
    odom_vel_.setZero();
    odom_acc_.setZero();
    previous_odom_pos_.setZero();
    last_replan_odom_pos_.setZero();
    start_pt_.setZero();
    start_vel_.setZero();
    start_acc_.setZero();
    end_pt_.setZero();
    end_vel_.setZero();
    local_target_pt_.setZero();
    local_target_vel_.setZero();
    local_target_global_s_ = 0.0;
    selected_lookahead_distance_ = 0.0;
    current_merge_info_ = GlobalPathMergeInfo{};
    current_merge_max_curvature_ = 0.0;
    current_merge_retry_count_ = 0;
    current_local_reference_samples_.clear();
    current_planning_branch_ = LocalPlanningBranch::AVOID_OBSTACLE;
    have_current_planning_branch_ = false;
    direct_corridor_clear_count_ = 0;
    current_local_progress_mapping_index_ = 0;
    current_local_path_s_ = 0.0;
    unconsumed_local_motion_ = 0.0;
    remaining_local_displacement_slack_ = 0.0;
    local_displacement_budget_initialized_ = false;
    global_path_terminal_wait_latched_ = false;

    /*  fsm param  */
    use_sim_time_ = load_parameter<bool>(node_, "use_sim_time", false);
    navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
    replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
    no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    globalpath_same_tolerance_ =
        load_parameter<double>(node_, "fsm.globalpath_same_tolerance", 0.02);
    if (!std::isfinite(globalpath_same_tolerance_) || globalpath_same_tolerance_ < 0.0)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Invalid fsm.globalpath_same_tolerance; falling back to 0.02 m");
      globalpath_same_tolerance_ = 0.02;
    }
    planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
    global_path_closed_loop_ =
        load_parameter<bool>(node_, "global_path.closed_loop", false);
    global_path_loop_count_ = load_parameter<int>(node_, "global_path.loop_count", 0);
    goal_progress_tolerance_ =
        load_parameter<double>(node_, "global_path.goal_progress_tolerance", 0.2);
    goal_position_tolerance_ =
        load_parameter<double>(node_, "global_path.goal_position_tolerance", 0.2);
    goal_speed_tolerance_ =
        load_parameter<double>(node_, "global_path.goal_speed_tolerance", 0.1);
    global_path_progress_parameters_.search_backward_distance = load_parameter<double>(
        node_, "global_path.progress_search_backward_distance", 0.4);
    global_path_progress_parameters_.search_forward_distance = load_parameter<double>(
        node_, "global_path.progress_search_forward_distance", 2.0);
    global_path_progress_parameters_.max_lateral_distance = load_parameter<double>(
        node_, "global_path.progress_max_lateral_distance", 1.0);
    const double max_heading_error_deg = load_parameter<double>(
        node_, "global_path.progress_max_heading_error_deg", 80.0);
    global_path_progress_parameters_.max_heading_error_rad =
        max_heading_error_deg * M_PI / 180.0;
    global_path_progress_parameters_.max_jump_distance = load_parameter<double>(
        node_, "global_path.progress_max_jump_distance", 0.8);
    global_path_progress_parameters_.backward_tolerance = load_parameter<double>(
        node_, "global_path.progress_backward_tolerance", 0.1);
    global_path_progress_parameters_.displacement_scale = load_parameter<double>(
        node_, "global_path.progress_displacement_scale", 2.0);
    global_path_progress_parameters_.displacement_slack = load_parameter<double>(
        node_, "global_path.progress_displacement_slack", 0.05);
    global_path_progress_parameters_.loop_seam_distance = load_parameter<double>(
        node_, "global_path.loop_seam_distance", 0.5);
    global_path_merge_parameters_.enabled =
        load_parameter<bool>(node_, "global_path.merge_enabled", true);
    global_path_merge_parameters_.minimum_forward_distance =
        load_parameter<double>(node_,
                               "global_path.merge_min_forward_distance", 0.50);
    global_path_merge_parameters_.lateral_distance_scale =
        load_parameter<double>(node_,
                               "global_path.merge_lateral_distance_scale", 1.0);
    global_path_merge_parameters_.maximum_forward_distance =
        load_parameter<double>(node_,
                               "global_path.merge_max_forward_distance", 2.0);
    global_path_merge_parameters_.maximum_curvature =
        load_parameter<double>(node_, "global_path.merge_max_curvature", 2.0);
    adaptive_target_backoff_enabled_ = load_parameter<bool>(
        node_, "local_target.adaptive_backoff_enabled", true);
    adaptive_target_backoff_step_ = load_parameter<double>(
        node_, "local_target.adaptive_backoff_step", 1.0);
    minimum_lookahead_distance_ = load_parameter<double>(
        node_, "local_target.minimum_lookahead_distance", 1.0);
    direct_corridor_enabled_ = load_parameter<bool>(node_, "direct_corridor.enabled", true);
    direct_corridor_parameters_.enabled = direct_corridor_enabled_;
    direct_corridor_parameters_.left_width =
        load_parameter<double>(node_, "direct_corridor.left_width", 0.50);
    direct_corridor_parameters_.right_width =
        load_parameter<double>(node_, "direct_corridor.right_width", 0.50);
    direct_corridor_parameters_.up_height =
        load_parameter<double>(node_, "direct_corridor.up_height", 0.30);
    direct_corridor_parameters_.down_height =
        load_parameter<double>(node_, "direct_corridor.down_height", 0.30);
    direct_corridor_parameters_.resolution =
        load_parameter<double>(node_, "direct_corridor.resolution", 0.05);
    direct_corridor_parameters_.unknown_is_obstacle =
        load_parameter<bool>(node_, "direct_corridor.unknown_is_obstacle", true);
    direct_corridor_clear_confirm_count_ =
        load_parameter<int>(node_, "direct_corridor.clear_confirm_count", 3);
    const int requested_avoidance_smoothness_level = load_parameter<int>(
        node_, "avoidance.smoothness_level_0_to_10", 9);
    avoidance_smoothness_profile_ = avoidanceSmoothnessProfileForLevel(
        requested_avoidance_smoothness_level);
    if (avoidance_smoothness_profile_.requested_level !=
        avoidance_smoothness_profile_.effective_level)
    {
      RCLCPP_WARN(
          node_->get_logger(),
          "avoidance.smoothness_level_0_to_10=%d is outside [0,10]; clamped to %d",
          avoidance_smoothness_profile_.requested_level,
          avoidance_smoothness_profile_.effective_level);
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "Avoidance smoothness: requested=%d effective=%d mode=%s smooth_mult=%.2f reference_mult=%.2f deviation_mult=%.2f transition_extension=%.2f m",
        avoidance_smoothness_profile_.requested_level,
        avoidance_smoothness_profile_.effective_level,
        avoidanceSmoothnessModeName(avoidance_smoothness_profile_),
        avoidance_smoothness_profile_.smoothness_multiplier,
        avoidance_smoothness_profile_.reference_multiplier,
        avoidance_smoothness_profile_.deviation_multiplier,
        avoidance_smoothness_profile_.transition_extension);
    emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
    exec_frequency_ = load_parameter<double>(node_, "fsm.exec_frequency", 100.0);
    safety_check_frequency_ = load_parameter<double>(node_, "fsm.safety_check_frequency", 20.0);
    failure_retry_wait_time_ = load_parameter<double>(node_, "fsm.failure_retry_wait_time", 0.2);
    min_time_between_replans_ = load_parameter<double>(node_, "fsm.min_time_between_replans", 0.2);
    max_time_between_replans_ = load_parameter<double>(node_, "fsm.max_time_between_replans", 2.0);
    use_odom_velocity_ = load_parameter<bool>(node_, "motion.use_odom_velocity", true);
    use_position_velocity_fallback_ =
        load_parameter<bool>(node_, "motion.use_position_velocity_fallback", true);
    motion_start_speed_threshold_ =
        load_parameter<double>(node_, "motion.start_speed_threshold", 0.08);
    motion_stop_speed_threshold_ =
        load_parameter<double>(node_, "motion.stop_speed_threshold", 0.04);
    motion_start_confirm_time_ =
        load_parameter<double>(node_, "motion.start_confirm_time", 0.2);
    motion_stop_confirm_time_ =
        load_parameter<double>(node_, "motion.stop_confirm_time", 0.5);
    velocity_filter_alpha_ = load_parameter<double>(node_, "motion.velocity_filter_alpha", 0.35);
    acceleration_filter_alpha_ =
        load_parameter<double>(node_, "motion.acceleration_filter_alpha", 0.25);
    max_valid_speed_ = load_parameter<double>(node_, "motion.max_valid_speed", 2.0);
    max_valid_acceleration_ =
        load_parameter<double>(node_, "motion.max_valid_acceleration", 3.0);
    velocity_disagreement_threshold_ =
        load_parameter<double>(node_, "motion.velocity_disagreement_threshold", 0.5);
    odom_timeout_ = load_parameter<double>(node_, "motion.odom_timeout", 0.5);

    const auto validate_positive = [this](double &value, const char *name, double fallback)
    {
      if (!std::isfinite(value) || value <= 0.0)
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid %s; falling back to %.3f", name, fallback);
        value = fallback;
      }
    };
    const auto validate_nonnegative = [this](double &value, const char *name, double fallback)
    {
      if (!std::isfinite(value) || value < 0.0)
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid %s; falling back to %.3f", name, fallback);
        value = fallback;
      }
    };
    validate_positive(exec_frequency_, "fsm.exec_frequency", 100.0);
    validate_positive(safety_check_frequency_, "fsm.safety_check_frequency", 20.0);
    validate_nonnegative(failure_retry_wait_time_, "fsm.failure_retry_wait_time", 0.2);
    validate_nonnegative(min_time_between_replans_, "fsm.min_time_between_replans", 0.2);
    validate_positive(max_time_between_replans_, "fsm.max_time_between_replans", 2.0);
    validate_nonnegative(motion_start_speed_threshold_, "motion.start_speed_threshold", 0.08);
    validate_nonnegative(motion_stop_speed_threshold_, "motion.stop_speed_threshold", 0.04);
    validate_nonnegative(motion_start_confirm_time_, "motion.start_confirm_time", 0.2);
    validate_nonnegative(motion_stop_confirm_time_, "motion.stop_confirm_time", 0.5);
    validate_positive(max_valid_speed_, "motion.max_valid_speed", 2.0);
    validate_positive(max_valid_acceleration_, "motion.max_valid_acceleration", 3.0);
    validate_nonnegative(velocity_disagreement_threshold_,
                         "motion.velocity_disagreement_threshold", 0.5);
    validate_positive(odom_timeout_, "motion.odom_timeout", 0.5);
    validate_positive(planning_horizon_, "fsm.planning_horizon", 7.0);
    validate_nonnegative(goal_progress_tolerance_, "global_path.goal_progress_tolerance", 0.2);
    validate_nonnegative(goal_position_tolerance_, "global_path.goal_position_tolerance", 0.2);
    validate_nonnegative(goal_speed_tolerance_, "global_path.goal_speed_tolerance", 0.1);
    validate_positive(global_path_progress_parameters_.search_forward_distance,
                      "global_path.progress_search_forward_distance", 2.0);
    validate_nonnegative(global_path_progress_parameters_.search_backward_distance,
                         "global_path.progress_search_backward_distance", 0.4);
    validate_positive(global_path_progress_parameters_.max_lateral_distance,
                      "global_path.progress_max_lateral_distance", 1.0);
    validate_positive(global_path_progress_parameters_.max_jump_distance,
                      "global_path.progress_max_jump_distance", 0.8);
    validate_nonnegative(global_path_progress_parameters_.backward_tolerance,
                         "global_path.progress_backward_tolerance", 0.1);
    validate_positive(global_path_progress_parameters_.displacement_scale,
                      "global_path.progress_displacement_scale", 2.0);
    validate_nonnegative(global_path_progress_parameters_.displacement_slack,
                         "global_path.progress_displacement_slack", 0.05);
    validate_positive(global_path_progress_parameters_.loop_seam_distance,
                      "global_path.loop_seam_distance", 0.5);
    validate_nonnegative(global_path_merge_parameters_.minimum_forward_distance,
                         "global_path.merge_min_forward_distance", 0.50);
    validate_nonnegative(global_path_merge_parameters_.lateral_distance_scale,
                         "global_path.merge_lateral_distance_scale", 1.0);
    validate_positive(global_path_merge_parameters_.maximum_forward_distance,
                      "global_path.merge_max_forward_distance", 2.0);
    validate_positive(global_path_merge_parameters_.maximum_curvature,
                      "global_path.merge_max_curvature", 2.0);
    if (global_path_merge_parameters_.minimum_forward_distance >
        global_path_merge_parameters_.maximum_forward_distance)
    {
      RCLCPP_WARN(
          node_->get_logger(),
          "global_path.merge_min_forward_distance exceeds merge_max_forward_distance; using the maximum %.3f m for both",
          global_path_merge_parameters_.maximum_forward_distance);
      global_path_merge_parameters_.minimum_forward_distance =
          global_path_merge_parameters_.maximum_forward_distance;
    }
    validate_positive(adaptive_target_backoff_step_, "local_target.adaptive_backoff_step", 1.0);
    validate_positive(minimum_lookahead_distance_, "local_target.minimum_lookahead_distance", 1.0);
    validate_nonnegative(direct_corridor_parameters_.left_width,
                         "direct_corridor.left_width", 0.50);
    validate_nonnegative(direct_corridor_parameters_.right_width,
                         "direct_corridor.right_width", 0.50);
    validate_nonnegative(direct_corridor_parameters_.up_height,
                         "direct_corridor.up_height", 0.30);
    validate_nonnegative(direct_corridor_parameters_.down_height,
                         "direct_corridor.down_height", 0.30);
    validate_positive(direct_corridor_parameters_.resolution,
                      "direct_corridor.resolution", 0.05);
    direct_corridor_clear_confirm_count_ = std::max(1, direct_corridor_clear_confirm_count_);
    global_path_loop_count_ = std::max(0, global_path_loop_count_);
    const auto validate_filter_alpha = [this](double &value, const char *name, double fallback)
    {
      if (!std::isfinite(value))
      {
        RCLCPP_WARN(node_->get_logger(), "Invalid %s; falling back to %.2f", name, fallback);
        value = fallback;
        return;
      }
      if (value < 0.0 || value > 1.0)
      {
        const double clamped = std::clamp(value, 0.0, 1.0);
        RCLCPP_WARN(node_->get_logger(), "%s must be in [0, 1]; using %.2f", name, clamped);
        value = clamped;
      }
    };
    validate_filter_alpha(velocity_filter_alpha_, "motion.velocity_filter_alpha", 0.35);
    validate_filter_alpha(acceleration_filter_alpha_, "motion.acceleration_filter_alpha", 0.25);
    if (motion_stop_speed_threshold_ > motion_start_speed_threshold_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "motion.stop_speed_threshold is greater than start threshold; using %.3f m/s",
                  motion_start_speed_threshold_);
      motion_stop_speed_threshold_ = motion_start_speed_threshold_;
    }
    if (max_time_between_replans_ < min_time_between_replans_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "fsm.max_time_between_replans is smaller than fsm.min_time_between_replans; using %.3f s",
                  min_time_between_replans_);
      max_time_between_replans_ = min_time_between_replans_;
    }
    enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
    max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 3);
    if (max_replan_fail_count_ < 1)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "fsm.max_replan_fail_count must be at least 1; using 1");
      max_replan_fail_count_ = 1;
    }
    global_path_add_body_height_ =
        load_parameter<bool>(node_, "fsm.global_path_add_body_height", true);
    self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ = load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_double_cylinder_offset_ = load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.4);
    self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");

    planning_frame_ = load_parameter<std::string>(node_, "frames.planning", self_inflation_frame_id_);
    expected_reference_path_frame_ =
        load_parameter<std::string>(node_, "frames.reference_path", "");
    expected_body_odom_frame_ = load_parameter<std::string>(node_, "frames.body_odom", "");
    strict_frame_check_ = load_parameter<bool>(node_, "frames.strict_check", false);

    body_odom_topic_ = load_parameter<std::string>(node_, "topics.body_odom", "body_pose");
    global_path_topic_name_ =
        load_parameter<std::string>(node_, "topics.global_path", "/map_frame/global_path");
    point_cloud_topic_ = load_parameter<std::string>(node_, "topics.point_cloud", "cloud");
    manual_goal_topic_ =
        load_parameter<std::string>(node_, "topics.manual_goal", "move_base_simple/goal");
    bspline_topic_ = load_parameter<std::string>(node_, "topics.bspline", "planning/bspline");
    local_path_topic_ =
        load_parameter<std::string>(node_, "topics.local_path", "planning/local_path");
    data_display_topic_ =
        load_parameter<std::string>(node_, "topics.data_display", "planning/data_display");
    self_inflation_topic_ =
        load_parameter<std::string>(node_, "topics.self_inflation", "self_inflation");

    publish_local_path_ = load_parameter<bool>(node_, "local_path.publish", true);
    local_path_sample_dt_ = load_parameter<double>(node_, "local_path.sample_dt", 0.1);
    local_path_max_samples_ = load_parameter<int>(node_, "local_path.max_samples", 10000);
    force_body_direction_at_start_ =
        load_parameter<bool>(node_, "local_path.force_body_direction_at_start", true);
    start_obstacle_guard_enabled_ =
        load_parameter<bool>(node_, "local_path.start_obstacle_guard_enabled", true);
    start_obstacle_guard_radius_ =
        load_parameter<double>(node_, "local_path.start_obstacle_guard_radius", 0.30);
    collision_check_max_spatial_step_ = load_parameter<double>(
        node_, "local_path.collision_check_max_spatial_step", 0.20);
    collision_check_max_temporal_step_ = load_parameter<double>(
        node_, "local_path.collision_check_max_temporal_step", 0.20);
    final_collision_corridor_enabled_ = load_parameter<bool>(
        node_, "local_path.final_collision_corridor_enabled", true);
    final_collision_corridor_parameters_.enabled =
        final_collision_corridor_enabled_;
    final_collision_corridor_parameters_.left_width = load_parameter<double>(
        node_, "local_path.final_collision_corridor_left", 0.20);
    final_collision_corridor_parameters_.right_width = load_parameter<double>(
        node_, "local_path.final_collision_corridor_right", 0.20);
    final_collision_corridor_parameters_.up_height = load_parameter<double>(
        node_, "local_path.final_collision_corridor_up", 0.20);
    final_collision_corridor_parameters_.down_height = load_parameter<double>(
        node_, "local_path.final_collision_corridor_down", 0.20);
    final_collision_corridor_parameters_.resolution = load_parameter<double>(
        node_, "local_path.final_collision_corridor_resolution", 0.05);
    // 最终路径检查只关心最近点云形成的实际占据体素；UNKNOWN保持放行。
    final_collision_corridor_parameters_.unknown_is_obstacle = false;
    if (local_path_sample_dt_ <= 0.0 || !std::isfinite(local_path_sample_dt_))
    {
      RCLCPP_WARN(node_->get_logger(), "Invalid local_path.sample_dt; falling back to 0.1 s");
      local_path_sample_dt_ = 0.1;
    }
    local_path_max_samples_ = std::max(2, local_path_max_samples_);
    if (!std::isfinite(start_obstacle_guard_radius_) ||
        start_obstacle_guard_radius_ <= 0.0)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Invalid local_path.start_obstacle_guard_radius; falling back to 0.30 m");
      start_obstacle_guard_radius_ = 0.30;
    }
    if (!std::isfinite(collision_check_max_spatial_step_) ||
        collision_check_max_spatial_step_ <= 0.0)
    {
      RCLCPP_WARN(
          node_->get_logger(),
          "Invalid local_path.collision_check_max_spatial_step; falling back to 0.20 m");
      collision_check_max_spatial_step_ = 0.20;
    }
    if (!std::isfinite(collision_check_max_temporal_step_) ||
        collision_check_max_temporal_step_ <= 0.0)
    {
      RCLCPP_WARN(
          node_->get_logger(),
          "Invalid local_path.collision_check_max_temporal_step; falling back to 0.20 s");
      collision_check_max_temporal_step_ = 0.20;
    }
    const auto validate_final_corridor_extent =
        [this](double &value, const char *name) {
          if (!std::isfinite(value) || value < 0.0)
          {
            RCLCPP_WARN(node_->get_logger(),
                        "Invalid %s; falling back to 0.20 m", name);
            value = 0.20;
          }
        };
    validate_final_corridor_extent(
        final_collision_corridor_parameters_.left_width,
        "local_path.final_collision_corridor_left");
    validate_final_corridor_extent(
        final_collision_corridor_parameters_.right_width,
        "local_path.final_collision_corridor_right");
    validate_final_corridor_extent(
        final_collision_corridor_parameters_.up_height,
        "local_path.final_collision_corridor_up");
    validate_final_corridor_extent(
        final_collision_corridor_parameters_.down_height,
        "local_path.final_collision_corridor_down");
    if (!std::isfinite(final_collision_corridor_parameters_.resolution) ||
        final_collision_corridor_parameters_.resolution <= 0.0)
    {
      RCLCPP_WARN(
          node_->get_logger(),
          "Invalid local_path.final_collision_corridor_resolution; falling back to 0.05 m");
      final_collision_corridor_parameters_.resolution = 0.05;
    }

    if (navi_mode_ == NAVI_MODE::USE_TARGET_LIST)
    {
      const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
      if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
        throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
      waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                               flat_waypoints[3 * i + 2]);
      }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));
    planner_manager_.reset(new class2_scanplanner_manager);
    planner_manager_->initPlanModules(node_, visualization_);

    /* callback */
    exec_timer_ = node_->create_wall_timer(periodFromFrequency(exec_frequency_),
                                           std::bind(&class1_scanplanner_flow::execFSMCallback, this));
    safety_timer_ = node_->create_wall_timer(periodFromFrequency(safety_check_frequency_),
                                             std::bind(&class1_scanplanner_flow::checkCollisionCallback, this));
    RCLCPP_INFO(node_->get_logger(),
                "Planner timing: FSM=%.2f Hz, safety=%.2f Hz, retry wait=%.3f s, time between replans=[%.3f, %.3f] s",
                exec_frequency_, safety_check_frequency_, failure_retry_wait_time_, min_time_between_replans_,
                max_time_between_replans_);
    RCLCPP_INFO(node_->get_logger(),
                "Motion detection: stop/start=%.3f/%.3f m/s, confirm=%.2f/%.2f s, odom timeout=%.2f s",
                motion_stop_speed_threshold_, motion_start_speed_threshold_,
                motion_stop_confirm_time_, motion_start_confirm_time_, odom_timeout_);
    RCLCPP_INFO(node_->get_logger(),
                "Local path start direction constraint: %s (dog3 forward=-lidar_frame X)",
                force_body_direction_at_start_ ? "enabled" : "disabled");
    RCLCPP_INFO(node_->get_logger(),
                "Global path progress: %s, loops=%d, projection window=[-%.2f,+%.2f] m",
                global_path_closed_loop_ ? "closed loop" : "open path",
                global_path_loop_count_,
                global_path_progress_parameters_.search_backward_distance,
                global_path_progress_parameters_.search_forward_distance);
    RCLCPP_INFO(
        node_->get_logger(),
        "Global-path smooth merge: %s, forward distance=[%.2f, %.2f] m, lateral scale=%.2f, max curvature=%.2f rad/m",
        global_path_merge_parameters_.enabled ? "enabled" : "disabled",
        global_path_merge_parameters_.minimum_forward_distance,
        global_path_merge_parameters_.maximum_forward_distance,
        global_path_merge_parameters_.lateral_distance_scale,
        global_path_merge_parameters_.maximum_curvature);
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        body_odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&class1_scanplanner_flow::odometryCallback, this, std::placeholders::_1));

    bspline_pub_ = node_->create_publisher<scan_planner_msgs::msg::Bspline>(bspline_topic_, 10);
    if (publish_local_path_)
      local_path_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
          local_path_topic_, rclcpp::QoS(1).reliable().transient_local());
    data_disp_pub_ = node_->create_publisher<scan_planner_msgs::msg::DataDisp>(data_display_topic_, 100);
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        self_inflation_topic_, rclcpp::QoS(1).reliable().transient_local());

    // 模式1：使用RViz手动指定的单个目标点。
    // 订阅 geometry_msgs/msg/PoseStamped 类型的手动目标话题；收到目标后，
    // ROS 2会自动调用 rvizGoalCallback() 处理这一次目标点输入。
    if (navi_mode_ == NAVI_MODE::USE_MANUAL_TARGET)
    {
      goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          manual_goal_topic_, 1,
          std::bind(&class1_scanplanner_flow::rvizGoalCallback, this, std::placeholders::_1));
    }

    // 模式2：使用YAML参数 fsm.waypoints 中配置的目标点列表。
    // 这些目标点已经在本函数前面读入 preset_waypoints_，不需要创建ROS订阅者；
    // 收到第一帧有效里程计后，规划器会从列表中的第一个目标开始依次执行。
    else if (navi_mode_ == NAVI_MODE::USE_TARGET_LIST)
    {
      RCLCPP_INFO(node_->get_logger(), "Target-list mode will start after the first odometry message");
    }

    // 模式3：使用外部系统发布的完整全局路径。
    // 订阅 nav_msgs/msg/Path 类型的全局路径话题；收到路径后，ROS 2会自动调用
    // globalpathCallback()，将消息中的路径点转换并缓存，供后续路径预处理和局部规划使用。
    else if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH)
    {
      path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
          global_path_topic_name_, rclcpp::QoS(1).reliable().transient_local(),
          std::bind(&class1_scanplanner_flow::globalpathCallback, this, std::placeholders::_1));
    }
    else
    {
      throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
    }

    RCLCPP_INFO(node_->get_logger(),
                "navi_mode=%d, body_odom=%s, reference_path=%s, bspline=%s, local_path=%s, planning_frame=%s",
                navi_mode_, body_odom_topic_.c_str(), global_path_topic_name_.c_str(),
                bspline_topic_.c_str(), publish_local_path_ ? local_path_topic_.c_str() : "disabled",
                planning_frame_.c_str());
  }

  bool class1_scanplanner_flow::validateFrame(const std::string &actual_frame,
                                    const std::string &expected_frame,
                                    const char *input_name) const
  {
    if (expected_frame.empty() || actual_frame == expected_frame)
      return true;

    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "%s frame mismatch: expected '%s', received '%s'",
                         input_name, expected_frame.c_str(), actual_frame.c_str());
    return !strict_frame_check_;
  }

  bool class1_scanplanner_flow::isSameGlobalpath(
      const std::vector<Eigen::Vector3d> &waypoints) const
  {
    if (!have_last_globalpath_ ||
        waypoints.size() != last_globalpath_waypoints_.size())
      return false;

    const double tolerance_squared =
        globalpath_same_tolerance_ * globalpath_same_tolerance_;

    for (size_t i = 0; i < waypoints.size(); ++i)
    {
      if ((waypoints[i] - last_globalpath_waypoints_[i]).squaredNorm() >
          tolerance_squared)
        return false;
    }

    return true;
  }

  /**
   * @brief 判断使用全局路径模式开始规划所需的三类有效输入是否全部准备完成。
   *
   * 显式输入：无。该函数通过类成员和GridMap状态进行判断。
   * 判断条件：
   * - have_odom_：已经收到并通过有效性检查的当前位置/里程计数据；
   * - globalpath_is_ready_：已经收到并通过格式检查的全局路径；
   * - point_cloud_ready：GridMap已经获得传感器位姿、有效点云（或深度图），
   *   并且至少完成过一次占据地图更新。
   *
   * 函数末尾的const表示本函数只检查状态，不允许修改当前
   * class1_scanplanner_flow对象的普通成员变量。
   *
   * @return true  位置、全局路径和点云/地图三类输入均已准备完成。
   * @return false 至少有一类输入尚未准备，规划器应继续等待。
   */
  bool class1_scanplanner_flow::all_inputs_are_ready() const
  {
    // 先确认规划管理器和GridMap对象都已创建，再查询地图输入是否真正准备完成；
    // C++的&&会从左向右短路求值，因此空指针不会被解引用。
    const bool point_cloud_ready = planner_manager_ && planner_manager_->grid_map_ &&
                                   planner_manager_->grid_map_->inputReady();

    // 三项条件缺一不可：有效位置 + 有效全局路径 + 已完成首次更新的传感器地图。
    return have_odom_ && globalpath_is_ready_ && point_cloud_ready;
  }

  void class1_scanplanner_flow::logReferenceInputWaitStatus()
  {
    if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH)
      return;

    const auto now = std::chrono::steady_clock::now();
    const auto waited_seconds =
        std::chrono::duration_cast<std::chrono::seconds>(now - startup_wait_start_time_).count();

    if (all_inputs_are_ready())
    {
      if (trigger_ && !startup_inputs_ready_logged_)
      {
        RCLCPP_INFO(node_->get_logger(),
                    "位置话题%s、全局路径话题%s、点云话题%s均已准备，已等待%lld秒，开始规划",
                    body_odom_topic_.c_str(), global_path_topic_name_.c_str(),
                    point_cloud_topic_.c_str(), static_cast<long long>(waited_seconds));
        startup_inputs_ready_logged_ = true;
      }
      return;
    }

    if (now - last_startup_wait_log_time_ < std::chrono::seconds(1))
      return;
    last_startup_wait_log_time_ = now;

    std::vector<std::string> waiting_items;
    if (!have_odom_)
      waiting_items.push_back("等待位置话题" + body_odom_topic_);
    if (!globalpath_is_ready_)
      waiting_items.push_back("等待全局路径话题" + global_path_topic_name_);
    if (!planner_manager_ || !planner_manager_->grid_map_ ||
        !planner_manager_->grid_map_->inputReady())
      waiting_items.push_back("等待点云话题" + point_cloud_topic_);

    std::string message;
    for (size_t i = 0; i < waiting_items.size(); ++i)
    {
      if (i > 0)
        message += "，";
      message += waiting_items[i];
    }
    message += "，已等待" + std::to_string(waited_seconds) + "秒";
    RCLCPP_WARN(node_->get_logger(), "%s", message.c_str());
  }

  /**
   * @brief 尝试处理从全局路径话题收到、尚未完成预处理的原始全局路径点。
   *
   * 显式输入：无。本函数没有参数。
   *
   * 隐式输入（通过类成员或关联对象读取）：
   * - class1_original_global_path_points：本次收到、尚未预处理的原始全局路径点；
   * - class1_have_original_globalpath_to_sampling_：是否存在等待处理的全局路径；
   * - have_odom_、globalpath_is_ready_和GridMap输入状态：判断三类规划输入是否全部就绪；
   * - last_globalpath_waypoints_、have_last_globalpath_和globalpath_same_tolerance_：判断本次路径是否与上次相同；
   * - trigger_和exec_state_：判断规划器是否已触发以及当前FSM所处状态；
   * - planner_manager_：执行全局路径重采样和平滑全局参考轨迹生成。
   *
   * 显式输出：bool返回值。
   * - true：路径与已接受路径相同且规划器已经被触发，或者新路径预处理成功并已触发规划；
   * - false：没有待处理路径、输入尚未全部准备，或者新路径预处理失败。
   *
   * 隐式输出（通过修改类成员、规划管理器或FSM产生）：
   * - 成功时生成并保存新的平滑全局参考轨迹；
   * - 更新last_globalpath_waypoints_和have_last_globalpath_，作为下一次路径判重依据；
   * - 更新globalpath_is_ready_、class1_have_original_globalpath_to_sampling_和trigger_等路径/规划状态；
   * - 清空已经处理或处理失败的class1_original_global_path_points缓存；
   * - 必要时将FSM切换到GEN_NEW_PATH或REPLAN_PATH；
   * - 输出路径接受、路径未变化或路径预处理失败的ROS日志。
   *
   * 处理流程：
   * 1. 确认存在待处理路径，并且位置、全局路径、点云地图三类输入均已准备；
   * 2. 与上一条成功处理的全局路径逐点比较，相同时跳过重复预处理；
   * 3. 对新路径执行重采样、全局参考轨迹生成等路径预处理；
   * 4. 预处理成功后保存路径判重缓存、允许规划，并根据FSM当前状态触发首次规划或重规划。
   */
  bool class1_scanplanner_flow::try_process_original_global_path()
  {
    // 第一步：检查是否存在等待处理的原始全局路径，并确认位置、全局路径和点云地图均已准备。
    // 任一条件不满足时暂不进行预处理，由FSM后续再次调用本函数。
    if (!class1_have_original_globalpath_to_sampling_ || !all_inputs_are_ready())
      return false;

    // 第二步：将本次原始全局路径与上一条成功处理的路径进行逐点比较。
    // 路径没有发生有效变化时，取消本次待处理标记，并继续使用已有的全局参考轨迹。
    if (isSameGlobalpath(class1_original_global_path_points))
    {
      class1_have_original_globalpath_to_sampling_ = false;
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                           "Reference path is unchanged; skipping global path preprocessing");
      return trigger_;
    }

    // 第三步：确认是新路径后，执行路径重采样和平滑全局参考轨迹生成等完整预处理。
    const bool success = planGlobalTrajByWaypoints(class1_original_global_path_points);
    if (!success)
    {
      // 第四步（失败分支）：预处理失败时清除无效路径及其状态，重新等待下一条有效全局路径。
      globalpath_is_ready_ = false;
      class1_have_original_globalpath_to_sampling_ = false;
      class1_original_global_path_points.clear();
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from reference path");
      return false;
    }

    // 第四步（成功分支）：保存本次成功处理的原始路径，供下一次收到全局路径时进行判重。
    // 只有确认这是一条真正不同且预处理成功的新路径，才解除上一任务的终点等待锁存。
    // 相同路径在上面的判重分支直接返回，因此不会意外重新启动已完成的任务。
    global_path_terminal_wait_latched_ = false;
    planner_manager_->local_data_.progress_mapping_.clear();
    current_local_progress_mapping_index_ = 0;
    current_local_path_s_ = 0.0;
    unconsumed_local_motion_ = 0.0;
    remaining_local_displacement_slack_ = 0.0;
    local_displacement_budget_initialized_ = false;
    current_merge_info_ = GlobalPathMergeInfo{};
    current_merge_max_curvature_ = 0.0;
    current_merge_retry_count_ = 0;
    replan_fail_count_ = 0;
    replan_retry_pending_ = false;
    replan_failure_stop_active_ = false;
    next_replan_retry_time_ = node_->now();
    last_globalpath_waypoints_ = class1_original_global_path_points;
    have_last_globalpath_ = true;
    class1_have_original_globalpath_to_sampling_ = false;
    class1_original_global_path_points.clear();

    // 第五步：设置规划触发标志，允许FSM开始生成局部路径。
    trigger_ = true;

    // 第六步：根据FSM当前状态选择下一状态。
    // 首次接受路径时进入GEN_NEW_PATH；运行中接受变化后的路径时进入REPLAN_PATH。
    // 紧急停车期间收到真正的新路径时仍保持EMERGENCY_STOP，等实际速度降到安全门槛后，
    // 再由紧急停车状态原有的恢复分支进入GEN_NEW_PATH。这样既不会丢掉新任务，
    // 也不会因为新路径到达而绕过停车过程。
    if (exec_state_ == WAIT_TARGET)
      changeFSMExecState(GEN_NEW_PATH, "TRIG");
    else if (exec_state_ == EXEC_PATH)
      changeFSMExecState(REPLAN_PATH, "TRIG");
    else if (exec_state_ == EMERGENCY_STOP)
    {
      replan_fail_count_ = 0;
      replan_retry_pending_ = false;
      next_replan_retry_time_ = node_->now();
      planning_attempt_active_ = false;
      need_hover_stop_ = false;
      RCLCPP_INFO(node_->get_logger(),
                  "New global path accepted during emergency stop; waiting for actual speed to become safe");
    }

    RCLCPP_INFO(node_->get_logger(), "Reference path accepted");
    return true;
  }

  bool class1_scanplanner_flow::resetIfRosTimeJumpedBackward()
  {
    // 真机使用系统时间（use_sim_time=false），不进入rosbag循环回放处理逻辑。
    if (!use_sim_time_ || !node_->get_clock()->ros_time_is_active())
      return false;

    const rclcpp::Time current_ros_time = node_->now();
    if (current_ros_time.nanoseconds() <= 0)
    {
      have_last_ros_time_ = false;
      return false;
    }

    if (!have_last_ros_time_)
    {
      last_ros_time_ = current_ros_time;
      have_last_ros_time_ = true;
      return false;
    }

    const int64_t backward_jump_nanoseconds =
        last_ros_time_.nanoseconds() - current_ros_time.nanoseconds();
    last_ros_time_ = current_ros_time;

    if (backward_jump_nanoseconds <= kRosTimeJumpThresholdNanoseconds)
      return false;

    RCLCPP_WARN(node_->get_logger(),
                "ROS time jumped backward by %.3f s; resetting rosbag playback planning state",
                static_cast<double>(backward_jump_nanoseconds) * 1e-9);

    // rosbag进入新一轮播放：清除上一轮的路径判重缓存和规划状态。
    last_globalpath_waypoints_.clear();
    have_last_globalpath_ = false;
    class1_original_global_path_points.clear();
    globalpath_is_ready_ = false;
    class1_have_original_globalpath_to_sampling_ = false;
    startup_inputs_ready_logged_ = false;
    trigger_ = false;
    have_target_ = false;
    have_new_target_ = false;
    have_odom_ = false;
    have_previous_odom_sample_ = false;
    have_last_successful_replan_state_ = false;
    motion_state_ = MOTION_UNKNOWN;
    moving_evidence_time_ = 0.0;
    stationary_evidence_time_ = 0.0;
    odom_vel_.setZero();
    odom_acc_.setZero();
    preset_started_ = false;
    active_waypoints_.clear();
    current_wp_ = 0;
    continuously_called_times_ = 0;
    replan_fail_count_ = 0;
    replan_retry_pending_ = false;
    replan_failure_stop_active_ = false;
    start_obstacle_guard_active_ = false;
    next_replan_retry_time_ = current_ros_time;
    need_hover_stop_ = false;
    flag_escape_emergency_ = true;
    exec_state_ = FSM_EXEC_STATE::WAIT_TARGET;
    last_freeze_update_time_ = current_ros_time;
    startup_wait_start_time_ = std::chrono::steady_clock::now();
    last_startup_wait_log_time_ = startup_wait_start_time_;
    last_odom_receive_steady_time_ = startup_wait_start_time_;
    if (planner_manager_->grid_map_)
    {
      planner_manager_->grid_map_->resetBuffer();
      planner_manager_->grid_map_->resetInputReadiness();
    }

    // 旧轨迹的时间戳属于上一轮回放，必须失效，防止出现负的轨迹运行时间。
    auto &local_data = planner_manager_->local_data_;
    local_data.start_time_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
    local_data.duration_ = 0.0;
    local_data.progress_mapping_.clear();

    auto &global_data = planner_manager_->global_data_;
    global_data.global_duration_ = 0.0;
    global_data.local_traj_.clear();
    global_data.local_start_time_ = -1.0;
    global_data.local_end_time_ = -1.0;
    global_data.time_increase_ = 0.0;
    global_data.last_time_inc_ = 0.0;
    global_data.last_progress_time_ = 0.0;
    planner_manager_->global_path_progress_.clear();
    current_local_reference_samples_.clear();
    current_planning_branch_ = LocalPlanningBranch::AVOID_OBSTACLE;
    have_current_planning_branch_ = false;
    direct_corridor_clear_count_ = 0;
    current_local_progress_mapping_index_ = 0;
    current_local_path_s_ = 0.0;
    unconsumed_local_motion_ = 0.0;
    remaining_local_displacement_slack_ = 0.0;
    local_displacement_budget_initialized_ = false;
    global_path_terminal_wait_latched_ = false;
    current_merge_info_ = GlobalPathMergeInfo{};
    current_merge_max_curvature_ = 0.0;
    current_merge_retry_count_ = 0;

    return true;
  }

  void class1_scanplanner_flow::publishLocalPath(UniformBspline position_traj)
  {
    if (!publish_local_path_ || !local_path_pub_)
      return;

    const double duration = position_traj.getTimeSum();
    if (!std::isfinite(duration) || duration < 0.0)
    {
      RCLCPP_WARN(node_->get_logger(), "Skip local path publication: invalid trajectory duration");
      return;
    }

    UniformBspline velocity_traj = position_traj.getDerivative();
    nav_msgs::msg::Path path;
    path.header.stamp = node_->now();
    path.header.frame_id = planning_frame_;

    double last_yaw = getOdomYaw();
    if (force_body_direction_at_start_)
    {
      // 当前dog3的机身正前方为lidar_frame的X负方向。轨迹在静止起步时
      // t=0速度为0，因此首个Path点的姿态直接使用机身正前方向。
      Eigen::Vector3d body_forward = -odom_orient_.toRotationMatrix().col(0);
      if (body_forward.head<2>().squaredNorm() > 1e-8)
        last_yaw = std::atan2(body_forward.y(), body_forward.x());
    }
    auto append_sample = [&](double t) {
      const Eigen::Vector3d pos = position_traj.evaluateDeBoorT(t);
      const Eigen::Vector3d vel = velocity_traj.evaluateDeBoorT(t);
      if (!pos.allFinite() || !vel.allFinite())
        return;

      if (vel.head<2>().squaredNorm() > 1e-8)
        last_yaw = std::atan2(vel(1), vel(0));

      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = pos(0);
      pose.pose.position.y = pos(1);
      pose.pose.position.z = pos(2);
      pose.pose.orientation.z = std::sin(last_yaw * 0.5);
      pose.pose.orientation.w = std::cos(last_yaw * 0.5);
      path.poses.push_back(pose);
    };

    int sample_count = 0;
    for (double t = 0.0; t < duration && sample_count < local_path_max_samples_ - 1;
         t += local_path_sample_dt_, ++sample_count)
      append_sample(t);
    append_sample(duration);

    if (!path.poses.empty())
      local_path_pub_->publish(path);
  }

  void class1_scanplanner_flow::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_PATH, "TRIG");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
  }

  void class1_scanplanner_flow::rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg)
  {
    if (!msg)
      return;
    if (!validateFrame(msg->header.frame_id, planning_frame_, "manual_goal"))
      return;

    if (!rviz_height_ready_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
      return;
    }

    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header = msg->header;
    path->poses.push_back(*msg);
    waypointCallback(path);
  }

  void class1_scanplanner_flow::waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Empty waypoint message; ignoring");
      return;
    }

    if (msg->poses[0].pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, rviz_goal_height_;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
      success = adjustGlobalTargetIfOccupied();

    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_PATH, "TRIG");
      else if (exec_state_ == EXEC_PATH)
        changeFSMExecState(REPLAN_PATH, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
  }

  /**
   * @brief 根据接收到的一组全局路径点，生成供局部规划使用的全局参考轨迹。
   *
   * @param waypoints 规划器内部使用的三维路径点数组，每个点依次保存 x、y、z 坐标。
   * @return true  全局参考轨迹生成成功，规划器可以继续进行局部路径规划。
   * @return false 输入路径为空、轨迹生成失败或终点无法调整到无碰撞位置。
   */
  bool class1_scanplanner_flow::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    // 第一步：检查输入，空路径没有可供规划的目标点。
    if (waypoints.empty())
    {
      RCLCPP_WARN(node_->get_logger(), "No waypoint supplied for global trajectory");
      return false;
    }

    // 第二步：把最后一个路径点保存为本次全局规划的终点。
    end_pt_ = waypoints.back();

    // 第三步：在 RViz 中显示接收到的各个全局路径点，便于检查输入路径。
    for (size_t i = 0; i < waypoints.size(); i++)
    {
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    // 第四步：以当前实测位置、速度和加速度为起始状态，经过全部 waypoints
    // 生成平滑的全局参考轨迹；终点速度和终点加速度设置为0。
    const Eigen::Vector3d measured_start_velocity =
        motion_state_ == MOTION_MOVING ? odom_vel_ : Eigen::Vector3d::Zero();
    const Eigen::Vector3d measured_start_acceleration =
        motion_state_ == MOTION_MOVING ? odom_acc_ : Eigen::Vector3d::Zero();
    bool success = planner_manager_->planGlobalTrajWaypoints(
        odom_pos_,
        measured_start_velocity,
        measured_start_acceleration,
        waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        global_path_closed_loop_);

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
      return false;
    }

    // 模式3不能因为终点暂时被占据就截短并暗改完整全局路径。
    // 局部目标安全性由7m、6m……的自适应回退单独处理。
    updateGlobalPathProgress(0.0);

    const auto &route = planner_manager_->global_path_progress_;
    visualization_->displayCompleteGlobalPath(
        route.sampleRange(0.0, route.total_path_length,
                          planner_manager_->pp_.global_path_resample_spacing_),
        planning_frame_);
    displayGlobalPathProgressDebug();

    // 第六步：按照 0.1 秒的时间间隔对连续全局轨迹进行采样，生成用于显示的离散路径点。
    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    // 第七步：更新规划状态，通知 FSM 已经获得有效目标，并需要基于新目标进行规划。
    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;

    // 第八步：在 RViz 中显示生成的全局参考轨迹和最终目标点。
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool class1_scanplanner_flow::planNextWaypoint()
  {
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
      return false;
    }

    end_pt_ = active_waypoints_[current_wp_];
    if (!setStartStateFromMeasuredOdom())
      return false;

    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                   navi_mode_, current_wp_ + 1);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
                navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool class1_scanplanner_flow::isWaypointSequenceMode() const
  {
    return navi_mode_ == NAVI_MODE::USE_TARGET_LIST;
  }

  bool class1_scanplanner_flow::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;
    if (!std::isfinite(duration))
    {
      RCLCPP_ERROR(node_->get_logger(), "Global trajectory duration is not finite");
      return false;
    }

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    if (!final_pt.allFinite() || !final_prev.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Global trajectory contains a non-finite endpoint");
      return false;
    }
    const int final_occ = map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt));
    if (final_occ <= 0)
      return true;

    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (!pt.allFinite() || !prev_pt.allFinite())
      {
        RCLCPP_ERROR(node_->get_logger(), "Global trajectory contains a non-finite sample at t=%.3f", t);
        return false;
      }

      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        RCLCPP_WARN(node_->get_logger(),
                    "Target [%.2f, %.2f, %.2f] is occupied; using [%.2f, %.2f, %.2f]",
                    raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(),
                 "Target is occupied and no collision-free point was found on the global trajectory");
    return false;
  }

  // 全局路径回调：接收 ROS Path，转换为内部全局路径点，过滤重复路径，再生成全局轨迹。
  void class1_scanplanner_flow::globalpathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg)
  {
    // 第一步：检查消息存在并且至少包含一个路径点。
    if (!msg || msg->poses.empty())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Received empty initial_path; ignoring");
      return;
    }

    // 检查全局路径的坐标系是否符合配置要求。
    if (!validateFrame(msg->header.frame_id, expected_reference_path_frame_, "reference_path"))
      return;

    // 第二步：把 ROS 路径点转换为规划器统一使用的 Eigen::Vector3d 全局路径点。
    std::vector<Eigen::Vector3d> temp_original_global_path_points;
    // 按收到的ROS路径点数量预留内存，减少push_back时反复扩容；不会添加路径点、
    // 不会改变temp_original_global_path_points的当前大小，也不会在这里进行0.2米重采样。
    temp_original_global_path_points.reserve(msg->poses.size());

    for (const auto& pose_stamped : msg->poses)
    {
      Eigen::Vector3d wp;
      wp(0) = pose_stamped.pose.position.x;
      wp(1) = pose_stamped.pose.position.y;
      wp(2) = pose_stamped.pose.position.z +
              (global_path_add_body_height_ ? body_height_ : 0.0);

      // 任意坐标包含 NaN 或 Inf 时，拒绝整条路径，避免异常值进入规划算法。
      if (!wp.allFinite())
      {
        RCLCPP_ERROR(node_->get_logger(), "Reference path contains a non-finite waypoint; rejecting path");
        return;
      }
      temp_original_global_path_points.push_back(wp);
    }

    // 第三步：缓存已经通过格式检查的全局路径。即使位置或点云尚未准备，路径也不会丢失。
    class1_original_global_path_points = std::move(temp_original_global_path_points);
    globalpath_is_ready_ = true;
    class1_have_original_globalpath_to_sampling_ = true;

    // 第四步：三项输入均已准备时立即预处理；否则由FSM继续等待并在准备后处理缓存路径。
    if (all_inputs_are_ready())
      try_process_original_global_path();
  }

  void class1_scanplanner_flow::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    if (!msg)
      return;
    if (!validateFrame(msg->header.frame_id, expected_body_odom_frame_, "body_odom"))
      return;

    const Eigen::Vector3d position(msg->pose.pose.position.x,
                                   msg->pose.pose.position.y,
                                   msg->pose.pose.position.z);
    const Eigen::Vector3d velocity_in_child(msg->twist.twist.linear.x,
                                            msg->twist.twist.linear.y,
                                            msg->twist.twist.linear.z);
    Eigen::Quaterniond orientation(msg->pose.pose.orientation.w,
                                   msg->pose.pose.orientation.x,
                                   msg->pose.pose.orientation.y,
                                   msg->pose.pose.orientation.z);
    if (!position.allFinite() || !velocity_in_child.allFinite() || !orientation.coeffs().allFinite() ||
        orientation.norm() < 1e-6)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Ignore invalid odometry from %s", body_odom_topic_.c_str());
      return;
    }
    orientation.normalize();

    const rclcpp::Time receive_time = node_->now();
    rclcpp::Time sample_stamp(msg->header.stamp, node_->get_clock()->get_clock_type());
    if (sample_stamp.nanoseconds() <= 0)
      sample_stamp = receive_time;

    double sample_dt = 0.0;
    Eigen::Vector3d position_velocity = Eigen::Vector3d::Zero();
    bool position_velocity_valid = false;
    if (have_previous_odom_sample_)
    {
      sample_dt = (sample_stamp - previous_odom_stamp_).seconds();
      if (std::isfinite(sample_dt) && sample_dt > 1e-4 && sample_dt <= 1.0)
      {
        position_velocity = (position - previous_odom_pos_) / sample_dt;
        position_velocity_valid = position_velocity.allFinite() &&
                                  position_velocity.norm() <= max_valid_speed_;
      }
      else
      {
        // 时间回跳、重复时间戳或长时间断流后重新建立滤波初值。
        sample_dt = 0.0;
        have_previous_odom_sample_ = false;
        motion_state_ = MOTION_UNKNOWN;
        moving_evidence_time_ = 0.0;
        stationary_evidence_time_ = 0.0;
      }
    }

    // nav_msgs/Odometry约定twist位于child_frame_id坐标系；规划器工作在map_frame，
    // 因此用当前姿态把真实速度旋转到规划坐标系。
    const Eigen::Vector3d velocity_from_odom = orientation * velocity_in_child;
    Eigen::Vector3d measured_velocity =
        use_odom_velocity_ ? velocity_from_odom : position_velocity;

    if (!use_odom_velocity_ && !position_velocity_valid)
      measured_velocity.setZero();

    // 兼容旧rosbag或旧版2a：twist仍为零、但位置连续变化时，用位置差分速度兜底。
    if (use_odom_velocity_ && use_position_velocity_fallback_ && position_velocity_valid &&
        velocity_from_odom.head<2>().norm() <= motion_stop_speed_threshold_ &&
        position_velocity.head<2>().norm() >= motion_start_speed_threshold_)
    {
      measured_velocity = position_velocity;
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "Odometry twist is near zero while position is moving; using position-derived velocity");
    }
    else if (position_velocity_valid && velocity_from_odom.allFinite() &&
             (velocity_from_odom - position_velocity).head<2>().norm() >
                 velocity_disagreement_threshold_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "Odometry twist and position-derived velocity differ by more than %.2f m/s",
                           velocity_disagreement_threshold_);
    }

    if (!measured_velocity.allFinite() || measured_velocity.norm() > max_valid_speed_)
    {
      if (position_velocity_valid)
        measured_velocity = position_velocity;
      else
        measured_velocity.setZero();
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "Rejected invalid odometry velocity; using safe fallback");
    }

    const Eigen::Vector3d old_filtered_velocity = odom_vel_;
    if (!have_previous_odom_sample_)
    {
      odom_vel_ = measured_velocity;
      odom_acc_.setZero();
    }
    else
    {
      odom_vel_ = velocity_filter_alpha_ * measured_velocity +
                  (1.0 - velocity_filter_alpha_) * old_filtered_velocity;

      Eigen::Vector3d measured_acceleration = (odom_vel_ - old_filtered_velocity) / sample_dt;
      if (!measured_acceleration.allFinite())
        measured_acceleration.setZero();
      const double acceleration_norm = measured_acceleration.norm();
      if (acceleration_norm > max_valid_acceleration_)
        measured_acceleration *= max_valid_acceleration_ / acceleration_norm;
      odom_acc_ = acceleration_filter_alpha_ * measured_acceleration +
                  (1.0 - acceleration_filter_alpha_) * odom_acc_;
    }

    // 运动/静止判定使用本帧实测速度并通过确认时间去抖；规划边界仍使用低通后的速度。
    updateMotionState(measured_velocity.head<2>().norm(), sample_dt);
    if (motion_state_ == MOTION_STATIONARY)
    {
      // 静止时主动消除定位微小噪声，禁止其成为下一条路径的虚拟初速度和加速度。
      odom_vel_.setZero();
      odom_acc_.setZero();
    }

    const double odom_displacement = have_previous_odom_sample_
                                         ? (position - previous_odom_pos_).head<2>().norm()
                                         : 0.0;
    odom_pos_ = position;
    odom_orient_ = orientation;
    previous_odom_pos_ = position;
    previous_odom_stamp_ = sample_stamp;
    have_previous_odom_sample_ = true;
    last_odom_receive_steady_time_ = std::chrono::steady_clock::now();

    if (navi_mode_ == NAVI_MODE::USE_MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    have_odom_ = true;
    updateGlobalPathProgress(odom_displacement);
    publishSelfInflationMarker();
    if (navi_mode_ == NAVI_MODE::USE_TARGET_LIST && !preset_started_)
    {
      preset_started_ = true;
      planGlobalTrajbyGivenWps();
    }
  }

  bool class1_scanplanner_flow::odomStateIsFresh() const
  {
    if (!have_odom_)
      return false;
    const double age = std::chrono::duration<double>(
                           std::chrono::steady_clock::now() - last_odom_receive_steady_time_)
                           .count();
    return std::isfinite(age) && age >= 0.0 && age <= odom_timeout_;
  }

  void class1_scanplanner_flow::updateGlobalPathProgress(double odom_displacement)
  {
    if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH || !have_odom_ || !planner_manager_)
      return;

    auto &route = planner_manager_->global_path_progress_;
    if (!route.initialized)
      return;

    // 静止状态下的里程计微小抖动不是真实行走距离，不能为局部路径进度提供
    // 向前推进预算。这样即使静止时周期性重规划，也不会一点点“吃掉”全局路径。
    const double effective_odom_displacement =
        motion_state_ == MOTION_MOVING && std::isfinite(odom_displacement) &&
                odom_displacement > 0.0
            ? odom_displacement
            : 0.0;

    if (tryUpdateProgressFromLocalPath(effective_odom_displacement))
    {
      displayGlobalPathProgressDebug();
      return;
    }

    // 没有有效局部映射时，才回退到永久全局路径的局部拓扑窗口投影。
    // dog3当前约定：lidar_frame/机体X负方向为前方。
    const Eigen::Vector3d body_forward =
        -odom_orient_.toRotationMatrix().col(0);
    GlobalPathProjection projection;
    if (!route.update(odom_pos_, body_forward, effective_odom_displacement,
                      global_path_progress_parameters_, &projection))
    {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "Global-path progress projection rejected: position is outside the local topology/heading/jump window");
      return;
    }

    RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Global path progress: %.2f/%.2f m, segment=%zu, unfinished point=%zu, lap=%zu",
        route.progress_s, route.total_path_length, route.current_segment_index,
        route.next_unfinished_point_index, route.lap_count);
    displayGlobalPathProgressDebug();
  }

  bool class1_scanplanner_flow::tryUpdateProgressFromLocalPath(double odom_displacement)
  {
    auto &route = planner_manager_->global_path_progress_;
    const auto &mapping = planner_manager_->local_data_.progress_mapping_;
    if (!route.initialized || mapping.size() < 2)
      return false;

    // 局部路径映射必须按“局部路径已走弧长”和“全局路径进度”同时单调排列。
    // 映射一旦损坏就放弃使用，交给永久全局路径的拓扑窗口投影兜底。
    for (std::size_t index = 0; index < mapping.size(); ++index)
    {
      if (!mapping[index].position.allFinite() ||
          !std::isfinite(mapping[index].local_path_s) ||
          !std::isfinite(mapping[index].global_path_s) ||
          (index > 0 &&
           (mapping[index].local_path_s + 1e-9 <
                mapping[index - 1].local_path_s ||
            mapping[index].global_path_s + 1e-9 <
                mapping[index - 1].global_path_s)))
      {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000,
            "Local-path progress mapping is invalid or non-monotonic; using global-path projection fallback");
        return false;
      }
    }

    if (!local_displacement_budget_initialized_)
    {
      remaining_local_displacement_slack_ =
          global_path_progress_parameters_.displacement_slack;
      local_displacement_budget_initialized_ = true;
    }
    const bool have_current_motion =
        std::isfinite(odom_displacement) && odom_displacement > 1e-9;
    if (have_current_motion)
      unconsumed_local_motion_ += odom_displacement;

    const double displacement_scale =
        global_path_progress_parameters_.displacement_scale;
    const double movement_allowance = have_current_motion
                                          ? unconsumed_local_motion_ * displacement_scale +
                                                remaining_local_displacement_slack_
                                          : 0.0;
    const double allowed_local_advance = std::min(
        global_path_progress_parameters_.max_jump_distance,
        movement_allowance);
    const double local_window_begin = std::clamp(
        current_local_path_s_, mapping.front().local_path_s,
        mapping.back().local_path_s);
    const double local_window_end = std::min(
        mapping.back().local_path_s,
        local_window_begin + allowed_local_advance);

    Eigen::Vector2d forward_xy =
        (-odom_orient_.toRotationMatrix().col(0)).head<2>();
    if (forward_xy.norm() > 1e-8)
      forward_xy.normalize();

    bool found = false;
    std::size_t best_segment = current_local_progress_mapping_index_;
    double best_local_s = local_window_begin;
    double best_global_s = route.unwrapped_progress_s;
    double best_score = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index + 1 < mapping.size(); ++index)
    {
      const double segment_local_start = mapping[index].local_path_s;
      const double segment_local_end = mapping[index + 1].local_path_s;
      if (segment_local_end + 1e-9 < local_window_begin ||
          segment_local_start - 1e-9 > local_window_end)
        continue;

      const Eigen::Vector3d a = mapping[index].position;
      const Eigen::Vector3d delta = mapping[index + 1].position - a;
      const double length_squared = delta.squaredNorm();
      const double segment_local_length =
          segment_local_end - segment_local_start;
      if (length_squared <= 1e-12 || segment_local_length <= 1e-12)
        continue;

      // 先把当前线段裁剪到米制局部弧长窗口，再在这个有限线段上投影。
      // 因此路径即使在U弯或交叉处空间上很近，也不能跳到尚未获得里程预算的位置。
      const double u_min = std::clamp(
          (local_window_begin - segment_local_start) /
              segment_local_length,
          0.0, 1.0);
      const double u_max = std::clamp(
          (local_window_end - segment_local_start) /
              segment_local_length,
          0.0, 1.0);
      if (u_max + 1e-9 < u_min)
        continue;
      const double u = std::clamp(
          (odom_pos_ - a).dot(delta) / length_squared, u_min, u_max);
      const Eigen::Vector3d projection = a + u * delta;
      const double lateral_distance = (odom_pos_ - projection).norm();
      if (lateral_distance > global_path_progress_parameters_.max_lateral_distance)
        continue;
      Eigen::Vector2d tangent_xy = delta.head<2>();
      double heading_error = 0.0;
      if (forward_xy.norm() > 1e-8 && tangent_xy.norm() > 1e-8)
      {
        tangent_xy.normalize();
        heading_error = std::acos(std::clamp(forward_xy.dot(tangent_xy), -1.0, 1.0));
        if (heading_error > global_path_progress_parameters_.max_heading_error_rad)
          continue;
      }
      const double candidate_global_s =
          mapping[index].global_path_s +
          u * (mapping[index + 1].global_path_s - mapping[index].global_path_s);
      const double candidate_local_s =
          segment_local_start + u * segment_local_length;
      if (candidate_global_s < route.unwrapped_progress_s -
                                   global_path_progress_parameters_.backward_tolerance ||
          candidate_global_s > route.unwrapped_progress_s +
                                   global_path_progress_parameters_.search_forward_distance)
        continue;
      const double score = lateral_distance + 0.15 * heading_error +
                           0.05 * std::abs(candidate_local_s -
                                           current_local_path_s_);
      if (score < best_score)
      {
        found = true;
        best_score = score;
        best_segment = index;
        best_local_s = candidate_local_s;
        best_global_s = allowed_local_advance > 1e-9
                            ? candidate_global_s
                            : route.unwrapped_progress_s;
      }
    }

    if (!found)
    {
      // 映射本身有效时，它仍然拥有本帧进度更新权。只累计真实运动预算并保持
      // 当前进度，不能在局部投影暂时失败时跳回全局路径的另一条空间近邻分支。
      route.advanceFromLocalPathMapping(
          route.unwrapped_progress_s, odom_displacement,
          global_path_progress_parameters_);
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 2000,
          "Unable to project odometry inside the allowed local arc-length window [%.3f, %.3f] m; holding progress",
          local_window_begin, local_window_end);
      return true;
    }
    if (!route.advanceFromLocalPathMapping(best_global_s, odom_displacement,
                                           global_path_progress_parameters_))
    {
      // 本帧真实位移已经分别累计到局部和全局进度预算中。候选进度被拒绝时
      // 保持当前位置，禁止改用全局空间最近点造成U弯/交叉处跳段。
      return true;
    }

    const double accepted_local_s =
        std::max(current_local_path_s_, best_local_s);
    const double local_advance = accepted_local_s - current_local_path_s_;
    current_local_path_s_ = accepted_local_s;
    if (local_advance > 1e-9 && displacement_scale > 1e-9)
    {
      const double motion_credit =
          unconsumed_local_motion_ * displacement_scale;
      const double consumed_motion_credit =
          std::min(local_advance, motion_credit);
      unconsumed_local_motion_ = std::max(
          0.0, unconsumed_local_motion_ -
                   consumed_motion_credit / displacement_scale);
      remaining_local_displacement_slack_ = std::max(
          0.0, remaining_local_displacement_slack_ -
                   (local_advance - consumed_motion_credit));
    }
    current_local_progress_mapping_index_ = best_segment;
    RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Global path progress via local trajectory: %.2f/%.2f m, local_s=%.2f m, mapping segment=%zu, lap=%zu",
        route.progress_s, route.total_path_length, current_local_path_s_,
        best_segment, route.lap_count);
    return true;
  }

  void class1_scanplanner_flow::resetLocalPathProgressTracking()
  {
    current_local_progress_mapping_index_ = 0;
    current_local_path_s_ = 0.0;
    unconsumed_local_motion_ = 0.0;
    remaining_local_displacement_slack_ = 0.0;
    local_displacement_budget_initialized_ = false;

    if (!planner_manager_ ||
        !planner_manager_->global_path_progress_.initialized)
      return;
    const auto &mapping = planner_manager_->local_data_.progress_mapping_;
    if (mapping.size() < 2)
      return;

    const double confirmed_global_s =
        planner_manager_->global_path_progress_.unwrapped_progress_s;
    if (!std::isfinite(confirmed_global_s))
      return;

    if (confirmed_global_s <= mapping.front().global_path_s + 1e-9)
    {
      current_local_path_s_ = mapping.front().local_path_s;
      return;
    }

    for (std::size_t index = 0; index + 1 < mapping.size(); ++index)
    {
      const auto &first = mapping[index];
      const auto &second = mapping[index + 1];
      if (!std::isfinite(first.local_path_s) ||
          !std::isfinite(second.local_path_s) ||
          !std::isfinite(first.global_path_s) ||
          !std::isfinite(second.global_path_s) ||
          second.local_path_s + 1e-9 < first.local_path_s ||
          second.global_path_s + 1e-9 < first.global_path_s)
      {
        current_local_path_s_ = 0.0;
        current_local_progress_mapping_index_ = 0;
        return;
      }
      if (confirmed_global_s > second.global_path_s + 1e-9)
        continue;

      const double global_span = second.global_path_s - first.global_path_s;
      const double ratio = global_span > 1e-9
                               ? std::clamp(
                                     (confirmed_global_s -
                                      first.global_path_s) /
                                         global_span,
                                     0.0, 1.0)
                               : 0.0;
      current_local_path_s_ =
          first.local_path_s +
          ratio * (second.local_path_s - first.local_path_s);
      current_local_progress_mapping_index_ = index;
      return;
    }

    current_local_path_s_ = mapping.back().local_path_s;
    current_local_progress_mapping_index_ = mapping.size() - 2;
  }

  void class1_scanplanner_flow::displayGlobalPathProgressDebug()
  {
    if (!visualization_ || !planner_manager_)
      return;
    const auto &route = planner_manager_->global_path_progress_;
    if (!route.initialized)
      return;

    visualization_->displayUnfinishedGlobalPath(
        route.globalpath_unfinished, planning_frame_);
    const Eigen::Vector3d progress_point =
        route.pointAtS(route.unwrapped_progress_s);
    if (progress_point.allFinite())
      visualization_->displayGlobalPathProgressPoint(progress_point,
                                                     planning_frame_);

    std::ostringstream status;
    status.setf(std::ios::fixed);
    status.precision(2);
    status << "progress " << route.unwrapped_progress_s;
    if (route.closed_loop)
      status << " (lap " << route.lap_count << ", in-lap " << route.progress_s;
    else
      status << " / " << route.total_path_length;
    if (route.closed_loop)
      status << " / " << route.total_path_length << ")";
    status << " m, next point " << route.next_unfinished_point_index;
    if (selected_lookahead_distance_ > 0.0)
      status << ", lookahead " << selected_lookahead_distance_ << " m";
    if (global_path_merge_parameters_.enabled &&
        current_merge_info_.merge_end_global_s > 0.0)
    {
      status << ", merge AB "
             << current_merge_info_.horizontal_distance_to_progress
             << " m, BC " << current_merge_info_.actual_forward_distance
             << " m, C_s " << current_merge_info_.merge_end_global_s
             << ", retry " << current_merge_retry_count_
             << ", kappa " << current_merge_max_curvature_;
    }
    if (have_current_planning_branch_)
      status << ", branch "
             << (current_planning_branch_ ==
                         LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE
                     ? "FOLLOW_GLOBAL_REFERENCE"
                     : "AVOID_OBSTACLE");
    status << ", smoothness "
           << avoidance_smoothness_profile_.effective_level << " "
           << avoidanceSmoothnessModeName(avoidance_smoothness_profile_);
    visualization_->displayPlanningStatusText(
        progress_point + Eigen::Vector3d(0.0, 0.0, 0.8), status.str(),
        planning_frame_);
  }

  bool class1_scanplanner_flow::globalPathMissionTerminalProgressReached() const
  {
    if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH || !planner_manager_)
      return false;
    const auto &route = planner_manager_->global_path_progress_;
    if (!route.initialized || route.complete_global_path_points.empty())
      return false;

    if (!route.closed_loop)
      return route.remainingDistance() <= goal_progress_tolerance_;

    // loop_count=0表示无限巡检，永远不按最终终点结束。
    if (global_path_loop_count_ <= 0)
      return false;
    return route.lap_count >=
           static_cast<std::size_t>(global_path_loop_count_);
  }

  bool class1_scanplanner_flow::globalPathMissionEndGeometryReached() const
  {
    if (!globalPathMissionTerminalProgressReached())
      return false;

    const auto &route = planner_manager_->global_path_progress_;
    const Eigen::Vector3d &terminal_point = route.closed_loop
                                                ? route.complete_global_path_points.front()
                                                : route.complete_global_path_points.back();
    return (odom_pos_ - terminal_point).norm() <= goal_position_tolerance_;
  }

  bool class1_scanplanner_flow::globalPathMissionComplete() const
  {
    // 不能用断流前缓存的低速里程计宣布任务完成；必须有仍然新鲜的实测状态。
    if (!global_path_terminal_wait_latched_ || !odomStateIsFresh() ||
        !globalPathMissionEndGeometryReached())
      return false;
    const double speed = odom_vel_.head<2>().norm();
    return std::isfinite(speed) && speed <= goal_speed_tolerance_;
  }

  bool class1_scanplanner_flow::holdOrFinishGlobalPathMissionAtEnd()
  {
    if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH || !planner_manager_)
      return false;

    // 顺序进度一旦到达开放路径末端或有限闭环指定圈数，就永久锁存本任务的
    // 停车等待状态。即使机器狗因惯性高速越过位置容差，也不能恢复零长度规划。
    if (!global_path_terminal_wait_latched_ &&
        globalPathMissionTerminalProgressReached())
    {
      global_path_terminal_wait_latched_ = true;
      replan_retry_pending_ = false;
      planning_attempt_active_ = false;
      const auto &route = planner_manager_->global_path_progress_;
      RCLCPP_INFO(node_->get_logger(),
                  "Global path terminal progress reached; latching stop wait at progress=%.2f m, laps=%zu",
                  route.unwrapped_progress_s, route.lap_count);
    }

    if (!global_path_terminal_wait_latched_)
      return false;

    const auto &route = planner_manager_->global_path_progress_;
    if (!route.initialized || route.complete_global_path_points.empty())
    {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Global path terminal wait is latched but terminal geometry is unavailable; holding fail-closed");
      return true;
    }

    if (finishGlobalPathMissionIfComplete())
      return true;

    const Eigen::Vector3d &terminal_point = route.closed_loop
                                                ? route.complete_global_path_points.front()
                                                : route.complete_global_path_points.back();
    const double terminal_distance = (odom_pos_ - terminal_point).norm();
    const double speed = odom_vel_.head<2>().norm();
    if (!odomStateIsFresh())
    {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Global path terminal wait is latched; waiting for fresh odometry before completion");
    }
    else if (!std::isfinite(terminal_distance) ||
             terminal_distance > goal_position_tolerance_)
    {
      // 终点进度已经耗尽时没有可安全规划的剩余参考段。偏离过大也必须
      // fail-closed保持等待，由上层停车/人工处置，而不是重新规划零长度路径。
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Global path terminal wait is latched; terminal distance %.3f m exceeds %.3f m, holding fail-closed",
          terminal_distance, goal_position_tolerance_);
    }
    else
    {
      RCLCPP_INFO_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Global path terminal wait is latched; waiting for actual speed %.3f m/s to fall below %.3f m/s",
          speed, goal_speed_tolerance_);
    }
    return true;
  }

  bool class1_scanplanner_flow::finishGlobalPathMissionIfComplete()
  {
    if (!globalPathMissionComplete())
      return false;

    const auto &route = planner_manager_->global_path_progress_;
    RCLCPP_INFO(node_->get_logger(),
                "Global path mission completed: progress=%.2f m, laps=%zu",
                route.unwrapped_progress_s, route.lap_count);
    have_target_ = false;
    have_new_target_ = false;
    trigger_ = false;

    // 完成状态不能把上一任务的失败计数、退避期限或规划计时带到下一任务。
    replan_fail_count_ = 0;
    replan_retry_pending_ = false;
    replan_failure_stop_active_ = false;
    next_replan_retry_time_ = node_->now();
    planning_attempt_active_ = false;
    planning_attempt_count_ = 0;
    have_previous_planning_start_ = false;
    planning_frequency_hz_ = 0.0;
    have_last_successful_replan_state_ = false;
    last_successful_replan_time_ = node_->now();
    last_replan_odom_pos_ = odom_pos_;
    continuously_called_times_ = 0;
    need_hover_stop_ = false;
    flag_escape_emergency_ = true;
    changeFSMExecState(WAIT_TARGET, "FSM");
    return true;
  }

  const char *class1_scanplanner_flow::motionStateName() const
  {
    switch (motion_state_)
    {
    case MOTION_STATIONARY:
      return "STATIONARY";
    case MOTION_MOVING:
      return "MOVING";
    default:
      return "UNKNOWN";
    }
  }

  void class1_scanplanner_flow::updateMotionState(double speed, double sample_dt)
  {
    if (!std::isfinite(speed) || sample_dt <= 0.0)
      return;

    if (speed >= motion_start_speed_threshold_)
    {
      moving_evidence_time_ += sample_dt;
      stationary_evidence_time_ = 0.0;
    }
    else if (speed <= motion_stop_speed_threshold_)
    {
      stationary_evidence_time_ += sample_dt;
      moving_evidence_time_ = 0.0;
    }
    else
    {
      moving_evidence_time_ = 0.0;
      stationary_evidence_time_ = 0.0;
    }

    const MOTION_STATE previous_state = motion_state_;
    if (motion_state_ != MOTION_MOVING &&
        moving_evidence_time_ >= motion_start_confirm_time_)
    {
      motion_state_ = MOTION_MOVING;
      moving_evidence_time_ = 0.0;
      stationary_evidence_time_ = 0.0;
    }
    else if (motion_state_ != MOTION_STATIONARY &&
             stationary_evidence_time_ >= motion_stop_confirm_time_)
    {
      motion_state_ = MOTION_STATIONARY;
      moving_evidence_time_ = 0.0;
      stationary_evidence_time_ = 0.0;
    }

    if (motion_state_ != previous_state)
    {
      RCLCPP_INFO(node_->get_logger(), "Motion state changed to %s (speed=%.3f m/s)",
                  motionStateName(), speed);
    }
  }

  void class1_scanplanner_flow::updateLocalTrajTimeFreeze()
  {
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    struct2_LocalTrajData *info = &planner_manager_->local_data_;
    const bool execution_is_stationary = !odomStateIsFresh() || motion_state_ != MOTION_MOVING;
    if (execution_is_stationary && info->start_time_.seconds() > 1e-5)
      info->start_time_ += rclcpp::Duration::from_seconds(dt);
  }

  double class1_scanplanner_flow::getOdomYaw() const
  {
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double class1_scanplanner_flow::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void class1_scanplanner_flow::publishSelfInflationMarker()
  {
    const double radius = std::max(0.0, self_double_cylinder_radius_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    marker.id = 1;
    marker.pose.position.x = rear(0);
    marker.pose.position.y = rear(1);
    marker.pose.position.z = rear(2);
    self_inflation_pub_->publish(marker);
  }

  void class1_scanplanner_flow::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    // 新目标或新全局路径属于新的规划请求，不受上一次失败重试等待时间限制。
    if (pos_call == "TRIG")
    {
      replan_fail_count_ = 0;
      replan_retry_pending_ = false;
      replan_failure_stop_active_ = false;
    }

    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_PATH", "REPLAN_PATH", "EXEC_PATH", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, class1_scanplanner_flow::FSM_EXEC_STATE> class1_scanplanner_flow::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void class1_scanplanner_flow::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_PATH", "REPLAN_PATH", "EXEC_PATH", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  bool class1_scanplanner_flow::shouldDelayReplanRetry()
  {
    if (!replan_retry_pending_)
      return false;

    if (node_->now() < next_replan_retry_time_)
      return true;

    replan_retry_pending_ = false;
    return false;
  }

  // 一次完整的局部路径规划开始时生成编号并启动计时。
  void class1_scanplanner_flow::beginPlanningAttempt()
  {
    const auto current_start_time = std::chrono::steady_clock::now();
    if (have_previous_planning_start_)
    {
      const double interval_seconds =
          std::chrono::duration<double>(current_start_time - previous_planning_start_time_).count();
      planning_frequency_hz_ = interval_seconds > 1e-9 ? 1.0 / interval_seconds : 0.0;
    }
    else
    {
      planning_frequency_hz_ = 0.0;
      have_previous_planning_start_ = true;
    }
    previous_planning_start_time_ = current_start_time;

    ++planning_attempt_count_;
    planning_attempt_active_ = true;
    planning_attempt_start_time_ = current_start_time;
    RCLCPP_INFO(node_->get_logger(),
                "++++开始第%llu次规划+++++",
                static_cast<unsigned long long>(planning_attempt_count_));
  }

  // 一次完整的局部路径规划结束后，只打印一次最终结果和总耗时。
  // 正常优化和随机轨迹补救属于同一次规划，不分别计数或计时。
  void class1_scanplanner_flow::printPlanningResult(bool success)
  {
    const auto finish_time = std::chrono::steady_clock::now();
    const double elapsed_ms = planning_attempt_active_
                                  ? std::chrono::duration<double, std::milli>(
                                        finish_time - planning_attempt_start_time_)
                                        .count()
                                  : 0.0;
    planning_attempt_active_ = false;

    if (success)
    {
      const char *planning_branch_label = "";
      if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH &&
          have_current_planning_branch_)
      {
        planning_branch_label =
            current_planning_branch_ ==
                    LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE
                ? "《直通走廊》"
                : "《A*避障》";
      }
      if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH && planner_manager_ &&
          planner_manager_->global_path_progress_.initialized)
      {
        const auto &route = planner_manager_->global_path_progress_;
        double remaining_distance = route.remainingDistance();
        bool have_finite_terminal = !route.closed_loop;
        if (route.closed_loop && global_path_loop_count_ > 0 &&
            std::isfinite(route.total_path_length) &&
            route.total_path_length > 0.0)
        {
          remaining_distance = std::max(
              0.0,
              static_cast<double>(global_path_loop_count_) *
                      route.total_path_length -
                  route.unwrapped_progress_s);
          have_finite_terminal = true;
        }

        const bool local_target_reaches_terminal =
            have_finite_terminal && std::isfinite(remaining_distance) &&
            std::isfinite(selected_lookahead_distance_) &&
            selected_lookahead_distance_ + 1e-6 >= remaining_distance;
        RCLCPP_INFO(
            node_->get_logger(),
            "==================规划成功！%s第%llu次，用时%.3fms，频率%.3fhz，引导%.1fm，距离终点%.1fm%s=====================",
            planning_branch_label,
            static_cast<unsigned long long>(planning_attempt_count_),
            elapsed_ms, planning_frequency_hz_, selected_lookahead_distance_,
            remaining_distance,
            local_target_reaches_terminal ? "，到达终点！！！" : "");
      }
      else
      {
        RCLCPP_INFO(
            node_->get_logger(),
            "==================规划成功！%s第%llu次，用时%.3fms，频率%.3fhz=====================",
            planning_branch_label,
            static_cast<unsigned long long>(planning_attempt_count_),
            elapsed_ms, planning_frequency_hz_);
      }
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "xxxxxxxxxxxxxx规划失败~第%llu次xxxxxxxxxxxxxxxx",
                   static_cast<unsigned long long>(planning_attempt_count_));
    }
  }

  void class1_scanplanner_flow::recordReplanFailure()
  {
    // 近障保护是一个外部安全保持条件，不是规划算法失败。阻塞期间停止
    // 轨迹已经覆盖旧路径，只安排下一周期继续检查，不能累计失败次数。
    if (start_obstacle_guard_active_)
    {
      planning_attempt_active_ = false;
      if (failure_retry_wait_time_ > 0.0)
      {
        next_replan_retry_time_ =
            node_->now() + rclcpp::Duration::from_seconds(failure_retry_wait_time_);
        replan_retry_pending_ = true;
      }
      return;
    }
    printPlanningResult(false);
    replan_fail_count_++;
    if (failure_retry_wait_time_ <= 0.0)
    {
      replan_retry_pending_ = false;
      return;
    }

    next_replan_retry_time_ = node_->now() + rclcpp::Duration::from_seconds(failure_retry_wait_time_);
    replan_retry_pending_ = true;
  }

  void class1_scanplanner_flow::recordReplanSuccess()
  {
    printPlanningResult(true);
    if (replan_failure_stop_active_)
    {
      RCLCPP_INFO(node_->get_logger(),
                  "Local planning recovered after the stationary failure stop; "
                  "publishing a valid local path and resuming execution");
    }
    replan_fail_count_ = 0;
    replan_retry_pending_ = false;
    replan_failure_stop_active_ = false;
    last_replan_odom_pos_ = odom_pos_;
    last_successful_replan_time_ = node_->now();
    have_last_successful_replan_state_ = true;
  }

  bool class1_scanplanner_flow::holdForStartObstacleGuard()
  {
    if (!start_obstacle_guard_enabled_ || !planner_manager_ ||
        !planner_manager_->grid_map_ || !have_odom_)
    {
      if (start_obstacle_guard_active_ && !start_obstacle_guard_enabled_)
        start_obstacle_guard_active_ = false;
      return false;
    }

    const auto result = planner_manager_->grid_map_->checkRawOccupiedSphere(
        odom_pos_, start_obstacle_guard_radius_);
    const bool blocked = !result.valid || !result.clear;
    if (!blocked)
    {
      if (start_obstacle_guard_active_)
      {
        RCLCPP_INFO(node_->get_logger(),
                    "Start obstacle guard cleared; resuming local planning");
        start_obstacle_guard_active_ = false;
        replan_fail_count_ = 0;
        replan_retry_pending_ = false;
        replan_failure_stop_active_ = false;
      }
      return false;
    }

    const Eigen::Vector3d blocked_position =
        result.blocked_position.allFinite() ? result.blocked_position : odom_pos_;
    RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Start obstacle guard blocked: radius=%.2fm, obstacle=[%.2f, %.2f, %.2f]",
        start_obstacle_guard_radius_, blocked_position.x(),
        blocked_position.y(), blocked_position.z());

    if (!start_obstacle_guard_active_)
    {
      if (!callEmergencyStop(odom_pos_))
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Unable to publish the start-obstacle stationary path");
      }
      planner_manager_->local_data_.progress_mapping_.clear();
      resetLocalPathProgressTracking();
      have_last_successful_replan_state_ = false;
      start_obstacle_guard_active_ = true;
    }
    return true;
  }

  /**
   * @brief 局部路径规划有限状态机的主循环回调函数。
   *
   * 该函数由 exec_timer_ 按 fsm.exec_frequency 指定的频率周期调用。
   * 例如 fsm.exec_frequency=100.0 时，每10毫秒进入一次本函数。
   * 本函数本身主要负责检查规划条件和切换状态；只有进入
   * GEN_NEW_PATH 或 REPLAN_PATH 状态时，才会真正调用局部轨迹规划算法。
   */
  void class1_scanplanner_flow::execFSMCallback()
  {
    // 第一步：rosbag循环播放造成ROS时间回跳时，清除上一轮的规划状态。
    if (resetIfRosTimeJumpedBackward())
      return;

    // 第二步：根据里程计自主判断机器狗是否静止；静止或里程计超时时冻结轨迹时间。
    updateLocalTrajTimeFreeze();

    // 模式3启动期间，每秒组合打印尚未准备好的有效输入及累计等待时间。
    if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH && !startup_inputs_ready_logged_)
      logReferenceInputWaitStatus();

    // 大约每1秒打印一次当前FSM状态，避免100Hz连续刷屏。
    static int fsm_num = 0;
    fsm_num++;
    const int status_print_interval = std::max(1, static_cast<int>(std::lround(exec_frequency_)));
    if (fsm_num >= status_print_interval)
    {
      const bool reference_mode_waiting =
          navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH && !startup_inputs_ready_logged_;
      if (!reference_mode_waiting)
      {
        printFSMExecState();
        if (!have_odom_)
          cout << "no odom." << endl;
        if (!trigger_)
          cout << "wait for goal." << endl;
      }
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    // 状态1：初始化，等待第一帧里程计和规划触发信号。
    case INIT:
    {
      if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH)
      {
        // 模式3必须等位置、缓存的有效全局路径和首次有效地图更新全部准备完成。
        if (!all_inputs_are_ready())
          return;
        if (!trigger_ && !try_process_original_global_path())
          return;
      }
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    // 状态2：等待目标，收到有效目标或全局路径后准备首次规划。
    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_PATH, "FSM");
      }
      break;
    }

    // 状态3：首次规划，从当前状态生成一条新的局部路径。
    case GEN_NEW_PATH:
    {
      // 任务终点可能恰好在新路径触发与本轮FSM切换之间被确认。先完成
      // 终点状态机，不能再用零长度参考段进入一次必然失败的规划。
      if (holdOrFinishGlobalPathMissionAtEnd())
        return;

      if (holdForStartObstacleGuard())
        break;

      // 上一次规划失败后，需要先满足failure_retry_wait_time设置的等待时间。
      if (shouldDelayReplanRetry())
        break;

      if (!setStartStateFromMeasuredOdom())
        break;

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      beginPlanningAttempt();
      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {
        recordReplanSuccess();
        changeFSMExecState(EXEC_PATH, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        recordReplanFailure();
        changeFSMExecState(GEN_NEW_PATH, "FSM");
      }
      break;
    }

    // 状态4：重新规划，以正在执行的路径为起点生成连续的新局部路径。
    case REPLAN_PATH:
    {
      // 进度可能在上一帧里程计回调中到达终点，而FSM已经先切到了
      // REPLAN_PATH。终点判断必须在规划前执行，否则零长度参考段会让
      // 重规划持续失败，FSM也再没有机会回到EXEC_PATH完成任务。
      if (holdOrFinishGlobalPathMissionAtEnd())
        return;

      if (holdForStartObstacleGuard())
        break;

      if (shouldDelayReplanRetry())
        break;

      beginPlanningAttempt();
      if (planFromCurrentTraj())
      {
        recordReplanSuccess();
        changeFSMExecState(EXEC_PATH, "FSM");
      }
      else
      {
        recordReplanFailure();
        changeFSMExecState(REPLAN_PATH, "FSM");
      }

      break;
    }

    // 状态5：执行路径，监控当前路径并判断是否需要重新规划。
    case EXEC_PATH:
    {
      struct2_LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = std::min(std::max(t_cur, 0.0), info->duration_);
      const double distance_to_goal = (end_pt_ - odom_pos_).norm();

      if (holdOrFinishGlobalPathMissionAtEnd())
        return;

      if (holdForStartObstacleGuard())
      {
        changeFSMExecState(REPLAN_PATH, "START_GUARD");
        return;
      }

      if (isWaypointSequenceMode() &&
          current_wp_ + 1 < (int)active_waypoints_.size() &&
          distance_to_goal < 0.5)
      {
        current_wp_++;
        if (planNextWaypoint())
        {
          changeFSMExecState(GEN_NEW_PATH, "FSM");
          return;
        }
        recordReplanFailure();
        changeFSMExecState(GEN_NEW_PATH, "FSM");
        return;
      }

      // 只有真实里程计位置到达目标，才认为本段路径执行完成。不能因为规划轨迹
      // 的虚拟时间已经走完，就把实际上尚未移动的机器狗误判为到达终点。
      if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH &&
          distance_to_goal < no_replan_thresh_)
      {
        if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size())
        {
          current_wp_++;
          if (planNextWaypoint())
          {
            changeFSMExecState(GEN_NEW_PATH, "FSM");
            return;
          }
          recordReplanFailure();
          changeFSMExecState(GEN_NEW_PATH, "FSM");
          return;
        }

        if (isWaypointSequenceMode())
        {
          active_waypoints_.clear();
          current_wp_ = 0;
        }

        have_target_ = false;

        changeFSMExecState(WAIT_TARGET, "FSM");
        return;
      }

      // 里程计超时时不能使用旧状态重新规划。运动状态只决定下一条路径的
      // 起点速度和加速度，不负责禁止周期性重规划。
      if (!odomStateIsFresh())
      {
        return;
      }

      if (!have_last_successful_replan_state_)
      {
        last_replan_odom_pos_ = odom_pos_;
        last_successful_replan_time_ = time_now;
        have_last_successful_replan_state_ = true;
        return;
      }

      double time_since_replan = (time_now - last_successful_replan_time_).seconds();
      if (!std::isfinite(time_since_replan) || time_since_replan < 0.0)
      {
        last_replan_odom_pos_ = odom_pos_;
        last_successful_replan_time_ = time_now;
        return;
      }
      const double actual_travel_distance =
          (odom_pos_ - last_replan_odom_pos_).head<2>().norm();

      if (time_since_replan < min_time_between_replans_)
      {
        // 距离上一次成功规划时间太短，避免因状态抖动造成过度规划。
        return;
      }

      if (actual_travel_distance < replan_thresh_ &&
          time_since_replan < max_time_between_replans_ &&
          t_cur < info->duration_ - 1e-2)
      {
        // 尚未达到距离、时间或轨迹结束触发条件，继续维持当前局部路径。
        return;
      }

      if (actual_travel_distance >= replan_thresh_)
      {
        RCLCPP_INFO(node_->get_logger(),
                    "Replan trigger: actual travel %.3f m >= %.3f m, motion=%s",
                    actual_travel_distance, replan_thresh_, motionStateName());
      }
      else if (time_since_replan >= max_time_between_replans_)
      {
        RCLCPP_INFO(node_->get_logger(),
                    "Replan trigger: periodic timeout %.3f s >= %.3f s, motion=%s",
                    time_since_replan, max_time_between_replans_, motionStateName());
      }
      else
      {
        RCLCPP_INFO(node_->get_logger(),
                    "Replan trigger: current trajectory reached its duration, motion=%s",
                    motionStateName());
      }

      changeFSMExecState(REPLAN_PATH, "FSM");
      break;
    }

    // 状态6：紧急停止，生成停止路径并在稳定后尝试恢复或等待新目标。
    case EMERGENCY_STOP:
    {
      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_PATH, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
          need_hover_stop_ = false;
          have_target_ = false;
          trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    // 统一处理连续规划失败次数超过上限等收尾逻辑。
    finishProcess();

    // 发布当前规划状态的调试数据。
    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);
  }

  void class1_scanplanner_flow::finishProcess()
  {
    // 真正的近距离碰撞仍由SAFETY分支进入EMERGENCY_STOP。这里仅处理
    // 普通局部规划连续失败：发布一次原地停止轨迹覆盖旧的有效路径，
    // 但保留全局路径、目标、当前FSM状态和下一次重试时间。
    if (exec_state_ == EMERGENCY_STOP ||
        replan_failure_stop_active_ ||
        replan_fail_count_ < max_replan_fail_count_)
      return;

    RCLCPP_WARN(node_->get_logger(),
                "Replan failed %d consecutive times; publishing a stationary stop path "
                "and continuing retries for the current target",
                replan_fail_count_);

    if (callEmergencyStop(odom_pos_))
    {
      // 停止轨迹没有可用于推进全局路径的映射，必须清空上一条有效轨迹
      // 的映射，防止机器狗停车期间继续“吃掉”全局路径点。
      planner_manager_->local_data_.progress_mapping_.clear();
      resetLocalPathProgressTracking();
      replan_failure_stop_active_ = true;
      have_last_successful_replan_state_ = false;
      return;
    }

    RCLCPP_ERROR(node_->get_logger(),
                 "Failed to publish the stationary stop path after repeated planning failures");
  }

  /**
   * @brief 根据当前真实里程计状态重新生成一条局部路径。
   *
   * 新路径的位置、速度和加速度边界统一来自里程计实测状态。模式3继续使用
   * 输入全局路径预处理得到的原始全局参考轨迹，不再在每次局部重规划时用
   * “当前位置到终点”的直连轨迹覆盖它。
   *
   * @return true  局部路径重新规划成功。
   * @return false 里程计失效、目标调整或局部路径优化失败。
   */
  bool class1_scanplanner_flow::planFromCurrentTraj()
  {
    // 第一步：从最新有效里程计中取得统一的真实起点状态。
    if (!setStartStateFromMeasuredOdom())
      return false;

    // 第二步：手动目标和预设目标仍需要刷新点到点全局轨迹；模式3必须保留
    // 接收到的完整全局路径，避免重规划时将道路形状覆盖成当前位置到终点的直线。
    if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH &&
        !planner_manager_->planGlobalTraj(
            start_pt_, start_vel_, start_acc_, end_pt_,
            Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[navi_mode=%d] Unable to refresh global trajectory from odom to current target", navi_mode_);
      return false;
    }

    // 第三步：手动目标和目标列表仍可把被占据的单点终点向前调整。
    // 模式3绝不能调用该旧逻辑：它会截短global_duration_并改写end_pt_，
    // 从而破坏永久20cm路径、闭环圈数和贪吃蛇进度。模式3的本轮局部
    // 目标安全性由getLocalTarget中的7m、6m……自适应回退独立处理。
    if (navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH &&
        !adjustGlobalTargetIfOccupied())
      return false;

    // 第四步：以实测位置、速度和加速度为边界，执行局部 B 样条避障优化。
    bool success = callReboundReplan(true, false);
    if (!success)
    {
      if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH)
        return false;
      // 第五步：点目标模式普通初始化失败时，使用带随机中间点的多项式
      // 再尝试一次。模式3的新完整参考段入口不使用randomPolyTraj参数，
      // 重复调用只会执行完全相同的A*并把一次失败打印两遍，因此不重试。
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  bool class1_scanplanner_flow::setStartStateFromMeasuredOdom()
  {
    if (!odomStateIsFresh())
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Waiting for fresh odometry before planning");
      return false;
    }

    start_pt_ = odom_pos_;
    if (motion_state_ == MOTION_MOVING)
    {
      start_vel_ = odom_vel_;
      start_acc_ = odom_acc_;
    }
    else
    {
      // 尚未确认运动或已经确认静止时，从零速度、零加速度开始规划。
      start_vel_.setZero();
      start_acc_.setZero();
    }

    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }

    if (!start_pt_.allFinite() || !start_vel_.allFinite() || !start_acc_.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Measured odometry produced a non-finite planning start state");
      return false;
    }
    return true;
  }

  bool class1_scanplanner_flow::applyLocalPathStartDirectionConstraint()
  {
    if (!force_body_direction_at_start_)
      return true;

    // 当前dog3的机身正前方与lidar_frame的X正方向相反。odom_orient_描述
    // lidar_frame在map_frame中的姿态，因此将其X轴取反并投影到水平面，得到
    // map_frame中的机身正前方向。
    Eigen::Vector3d body_forward = -odom_orient_.toRotationMatrix().col(0);
    body_forward.z() = 0.0;
    const double horizontal_norm = body_forward.head<2>().norm();
    if (!body_forward.allFinite() || horizontal_norm < 1e-6)
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Unable to apply local path start direction constraint: invalid body direction");
      return false;
    }
    body_forward /= horizontal_norm;

    if (motion_state_ == MOTION_MOVING)
    {
      // 运动时保留实测水平速度大小，但将方向严格旋转到机身正前方。
      const double horizontal_speed = odom_vel_.head<2>().norm();
      start_vel_.x() = body_forward.x() * horizontal_speed;
      start_vel_.y() = body_forward.y() * horizontal_speed;
      start_vel_.z() = odom_vel_.z();

      // 去掉横向加速度分量，防止轨迹刚离开起点就偏离机身方向；保留沿
      // 机身方向的加速或减速分量。
      const double longitudinal_acceleration = odom_acc_.head<2>().dot(body_forward.head<2>());
      start_acc_.x() = body_forward.x() * longitudinal_acceleration;
      start_acc_.y() = body_forward.y() * longitudinal_acceleration;
      start_acc_.z() = odom_acc_.z();
    }
    else
    {
      // 静止时真实起始速度仍为0。利用沿机身正前方的起始加速度约束
      // 轨迹离开起点后的方向，避免伪造非零运动速度。
      const double start_acceleration = planner_manager_->pp_.max_acc_;
      if (!std::isfinite(start_acceleration) || start_acceleration <= 0.0)
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Unable to apply local path start direction constraint: invalid manager.max_acc");
        return false;
      }
      start_vel_.setZero();
      start_acc_ = body_forward * start_acceleration;
    }

    if (!start_vel_.allFinite() || !start_acc_.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Local path start direction constraint produced a non-finite boundary state");
      return false;
    }

    const double body_yaw_deg =
        std::atan2(body_forward.y(), body_forward.x()) * 180.0 / 3.14159265358979323846;
    RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Local path start direction constrained to body forward: yaw=%.2f deg, velocity=(%.3f, %.3f), acceleration=(%.3f, %.3f)",
        body_yaw_deg, start_vel_.x(), start_vel_.y(), start_acc_.x(), start_acc_.y());
    return true;
  }

  void class1_scanplanner_flow::checkCollisionCallback()
  {
    updateLocalTrajTimeFreeze();

    struct2_LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    if (holdForStartObstacleGuard())
    {
      if (exec_state_ != REPLAN_PATH)
        changeFSMExecState(REPLAN_PATH, "START_GUARD");
      return;
    }

    /* ---------- check the complete remaining trajectory ---------- */
    constexpr double time_step = 0.01;
    const double t_cur = std::clamp(
        (node_->now() - info->start_time_).seconds(), 0.0, info->duration_);
    const double remaining_duration = info->duration_ - t_cur;
    const std::size_t sample_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(remaining_duration / time_step)));
    for (std::size_t sample_index = 0; sample_index <= sample_count;
         ++sample_index)
    {
      const double ratio = static_cast<double>(sample_index) /
                           static_cast<double>(sample_count);
      const double t = t_cur + remaining_duration * ratio;
      const Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      const double adjacent_t = sample_index < sample_count
                                    ? std::min(t + time_step, info->duration_)
                                    : std::max(t - time_step, 0.0);
      const Eigen::Vector3d adjacent_pos =
          info->position_traj_.evaluateDeBoorT(adjacent_t);
      const double yaw = sample_index < sample_count
                             ? estimateYawFromSegment(pos, adjacent_pos)
                             : estimateYawFromSegment(adjacent_pos, pos);
      bool unsafe = false;
      if (final_collision_corridor_enabled_)
      {
        auto runtime_corridor = final_collision_corridor_parameters_;
        runtime_corridor.resolution = std::min(
            runtime_corridor.resolution, map->getResolution());
        const auto cross_section = map->checkDirectCorridorCrossSection(
            pos, yaw, runtime_corridor);
        unsafe = !cross_section.valid || !cross_section.clear;
      }
      else
      {
        unsafe = map->getInflateOccupancy(pos, yaw) != 0;
        if (!unsafe && direct_corridor_enabled_ &&
            direct_corridor_parameters_.unknown_is_obstacle)
        {
          const auto raw_state = map->queryRawVoxel(pos);
          unsafe = raw_state == class4_GridMap3D::RawVoxelState::UNKNOWN ||
                   raw_state == class4_GridMap3D::RawVoxelState::OUTSIDE;
        }
      }
      if (unsafe)
      {
        const bool retry_delayed = shouldDelayReplanRetry();
        bool safety_replan_success = false;
        if (!retry_delayed)
        {
          beginPlanningAttempt();
          safety_replan_success = planFromCurrentTraj(); // Make a chance
        }

        if (safety_replan_success)
        {
          recordReplanSuccess();
          changeFSMExecState(EXEC_PATH, "SAFETY");
          return;
        }
        else
        {
          if (!retry_delayed)
            recordReplanFailure();
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            RCLCPP_WARN(node_->get_logger(), "Obstacle discovered; emergency stop in %.3fs", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_PATH, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool class1_scanplanner_flow::buildLocalReferenceSegment(
      const double merge_forward_distance, GlobalPathMergeInfo *merge_info)
  {
    current_local_reference_samples_.clear();
    if (!planner_manager_ || navi_mode_ != NAVI_MODE::USE_GLOBAL_PATH)
      return false;
    const auto &route = planner_manager_->global_path_progress_;
    if (!route.initialized ||
        local_target_global_s_ <= route.unwrapped_progress_s + 1e-6)
      return false;

    const double spacing = std::max(
        0.02, std::min(planner_manager_->pp_.ctrl_pt_dist,
                       planner_manager_->pp_.global_path_resample_spacing_));
    GlobalPathMergeInfo built_merge_info;
    if (!buildGlobalPathMergeReference(
            route, start_pt_, local_target_global_s_, merge_forward_distance,
            spacing, planner_manager_->pp_.max_vel_,
            global_path_merge_parameters_,
            &current_local_reference_samples_, &built_merge_info))
      return false;
    if (merge_info)
      *merge_info = built_merge_info;

    std::vector<Eigen::Vector3d> reference_positions;
    reference_positions.reserve(current_local_reference_samples_.size());
    for (const auto &sample : current_local_reference_samples_)
      reference_positions.push_back(sample.position);
    visualization_->displayLocalReferenceSegment(reference_positions,
                                                 planning_frame_);
    return true;
  }

  std::vector<ReferenceCollisionInterval>
  class1_scanplanner_flow::corridorIntervalsToGlobalProgress(
      const class4_GridMap3D::DirectCorridorResult &corridor_result,
      const std::vector<Eigen::Vector3d> &path_positions,
      const std::vector<double> &path_global_s) const
  {
    std::vector<ReferenceCollisionInterval> converted;
    if (!corridor_result.valid || path_positions.size() < 2 ||
        path_positions.size() != path_global_s.size())
      return converted;

    std::vector<double> path_arc_length(path_positions.size(), 0.0);
    for (std::size_t index = 1; index < path_positions.size(); ++index)
    {
      if (!path_positions[index].allFinite() ||
          !std::isfinite(path_global_s[index]) ||
          path_global_s[index] + 1e-6 < path_global_s[index - 1])
      {
        return {};
      }
      path_arc_length[index] = path_arc_length[index - 1] +
                               (path_positions[index] -
                                path_positions[index - 1]).norm();
    }
    if (!std::isfinite(path_arc_length.back()) ||
        path_arc_length.back() <= 1e-9)
      return converted;

    const auto global_s_at_path_s = [&](double path_s) {
      path_s = std::clamp(path_s, 0.0, path_arc_length.back());
      const auto upper = std::upper_bound(path_arc_length.begin(),
                                          path_arc_length.end(), path_s);
      if (upper == path_arc_length.begin())
        return path_global_s.front();
      if (upper == path_arc_length.end())
        return path_global_s.back();
      const std::size_t upper_index = static_cast<std::size_t>(
          std::distance(path_arc_length.begin(), upper));
      const std::size_t lower_index = upper_index - 1;
      const double length = path_arc_length[upper_index] -
                            path_arc_length[lower_index];
      const double ratio = length > 1e-9
                               ? (path_s - path_arc_length[lower_index]) /
                                     length
                               : 0.0;
      return path_global_s[lower_index] +
             ratio * (path_global_s[upper_index] -
                      path_global_s[lower_index]);
    };

    converted.reserve(corridor_result.blocked_intervals.size());
    for (const auto &source : corridor_result.blocked_intervals)
    {
      ReferenceCollisionInterval interval;
      interval.entry_global_path_s =
          global_s_at_path_s(source.entry_path_s);
      interval.exit_global_path_s =
          global_s_at_path_s(source.exit_path_s);
      interval.entry_anchor = source.entry_anchor;
      interval.exit_anchor = source.exit_anchor;
      interval.has_entry_anchor = source.has_entry_anchor;
      interval.has_exit_anchor = source.has_exit_anchor;
      for (const auto &blocked : source.blocked_samples)
      {
        ReferenceCollisionSample sample;
        sample.center_position = blocked.center_position;
        sample.blocked_position = blocked.blocked_position;
        sample.global_path_s = global_s_at_path_s(blocked.path_s);
        if (sample.center_position.allFinite() &&
            sample.blocked_position.allFinite() &&
            std::isfinite(sample.global_path_s))
          interval.blocked_samples.push_back(sample);
      }
      if (std::isfinite(interval.entry_global_path_s) &&
          std::isfinite(interval.exit_global_path_s) &&
          interval.exit_global_path_s + 1e-6 >=
              interval.entry_global_path_s &&
          !interval.blocked_samples.empty())
      {
        converted.push_back(std::move(interval));
      }
    }
    return converted;
  }

  bool class1_scanplanner_flow::actualLocalTrajectoryPassesDirectCorridor(
      std::vector<ReferenceCollisionInterval> *collision_intervals,
      bool *corridor_check_valid,
      bool check_independent_direct_corridor,
      double *safe_prefix_stop_time) const
  {
    if (collision_intervals)
      collision_intervals->clear();
    if (corridor_check_valid)
      *corridor_check_valid = false;
    if (safe_prefix_stop_time)
      *safe_prefix_stop_time =
          std::numeric_limits<double>::quiet_NaN();
    if (!planner_manager_ || !planner_manager_->grid_map_)
      return false;
    UniformBspline trajectory = planner_manager_->local_data_.position_traj_;
    const double duration = trajectory.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0)
      return false;

    // 新的统一最终路径检查：直接围绕“实际生成的B样条中心线”构造
    // 左/右/上/下矩形走廊。它同时用于直通和避障候选，不再把参考线
    // 是否安全误当成实际执行曲线是否安全。
    if (final_collision_corridor_enabled_)
    {
      const auto &mapping = planner_manager_->local_data_.progress_mapping_;
      if (mapping.size() < 2)
        return false;

      constexpr std::size_t kMaximumFinalCorridorSampleCount = 200000;
      std::size_t sample_count = 0;
      if (!class2_scanplanner_manager::conservativeSpatialSampleCount(
              trajectory,
              final_collision_corridor_parameters_.resolution,
              kMaximumFinalCorridorSampleCount, &sample_count) ||
          sample_count < 1)
      {
        return false;
      }

      const auto global_s_at_local_s = [&](double local_path_s) {
        local_path_s = std::clamp(local_path_s, 0.0,
                                  mapping.back().local_path_s);
        const auto upper = std::upper_bound(
            mapping.begin(), mapping.end(), local_path_s,
            [](double value, const LocalPathProgressSample &sample) {
              return value < sample.local_path_s;
            });
        if (upper == mapping.begin())
          return mapping.front().global_path_s;
        if (upper == mapping.end())
          return mapping.back().global_path_s;
        const auto lower = std::prev(upper);
        const double length = upper->local_path_s - lower->local_path_s;
        const double ratio = length > 1e-9
                                 ? (local_path_s - lower->local_path_s) /
                                       length
                                 : 0.0;
        return lower->global_path_s +
               ratio * (upper->global_path_s - lower->global_path_s);
      };

      std::vector<Eigen::Vector3d> trajectory_samples;
      std::vector<double> trajectory_times;
      std::vector<double> trajectory_path_s;
      std::vector<double> trajectory_global_s;
      trajectory_samples.reserve(sample_count + 1);
      trajectory_times.reserve(sample_count + 1);
      trajectory_path_s.reserve(sample_count + 1);
      trajectory_global_s.reserve(sample_count + 1);

      double local_path_s = 0.0;
      Eigen::Vector3d previous = trajectory.evaluateDeBoorT(0.0);
      if (!previous.allFinite())
        return false;
      for (std::size_t index = 0; index <= sample_count; ++index)
      {
        const double time =
            duration * static_cast<double>(index) /
            static_cast<double>(sample_count);
        const Eigen::Vector3d position = trajectory.evaluateDeBoorT(time);
        if (!position.allFinite())
          return false;
        if (index > 0)
          local_path_s += (position - previous).norm();
        previous = position;
        trajectory_samples.push_back(position);
        trajectory_times.push_back(time);
        trajectory_path_s.push_back(local_path_s);
        trajectory_global_s.push_back(global_s_at_local_s(local_path_s));
      }
      if (!std::isfinite(local_path_s) || local_path_s <= 1e-9)
        return false;

      auto effective_final_corridor =
          final_collision_corridor_parameters_;
      effective_final_corridor.resolution = std::min(
          effective_final_corridor.resolution,
          planner_manager_->grid_map_->getResolution());
      const auto result = planner_manager_->grid_map_->checkDirectCorridor(
          trajectory_samples, effective_final_corridor);
      if (corridor_check_valid)
        *corridor_check_valid = result.valid;
      if (collision_intervals)
      {
        *collision_intervals = corridorIntervalsToGlobalProgress(
            result, trajectory_samples, trajectory_global_s);
      }
      if (!result.valid)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Final local-path corridor check is invalid: %s",
                    result.message.c_str());
        return false;
      }
      if (result.clear)
        return true;

      double safe_path_s = 0.0;
      if (!result.blocked_intervals.empty() &&
          result.blocked_intervals.front().has_entry_anchor)
      {
        safe_path_s = std::max(
            0.0, result.blocked_intervals.front().entry_path_s);
      }
      if (safe_prefix_stop_time)
      {
        const auto upper = std::upper_bound(
            trajectory_path_s.begin(), trajectory_path_s.end(), safe_path_s);
        if (upper == trajectory_path_s.begin())
        {
          *safe_prefix_stop_time = 0.0;
        }
        else if (upper == trajectory_path_s.end())
        {
          *safe_prefix_stop_time = duration;
        }
        else
        {
          const std::size_t upper_index = static_cast<std::size_t>(
              std::distance(trajectory_path_s.begin(), upper));
          const std::size_t lower_index = upper_index - 1;
          const double segment_length =
              trajectory_path_s[upper_index] -
              trajectory_path_s[lower_index];
          const double ratio = segment_length > 1e-9
                                   ? (safe_path_s -
                                      trajectory_path_s[lower_index]) /
                                         segment_length
                                   : 0.0;
          *safe_prefix_stop_time =
              trajectory_times[lower_index] +
              ratio * (trajectory_times[upper_index] -
                       trajectory_times[lower_index]);
        }
      }

      RCLCPP_WARN(
          node_->get_logger(),
          "Final local-path corridor blocked: left/right/up/down=%.2f/%.2f/%.2f/%.2f m, first obstacle=[%.2f, %.2f, %.2f], safe prefix=%.2f m",
          final_collision_corridor_parameters_.left_width,
          final_collision_corridor_parameters_.right_width,
          final_collision_corridor_parameters_.up_height,
          final_collision_corridor_parameters_.down_height,
          result.blocked_position.x(), result.blocked_position.y(),
          result.blocked_position.z(), safe_path_s);
      return false;
    }

    // 最终膨胀机身碰撞检查不能只依赖“配置最大速度×固定时间步”。实际允许
    // 速度还包含tolerance，且B样条局部速度可能更高。B样条导数仍是B样条，
    // 速度始终位于速度控制点的凸包内，
    // 因而最大控制点模长是整条曲线速度的保守上界。按可配置的空间与
    // 时间上限采样；样本间的平移和旋转由下方安全包络余量连续覆盖。
    const double map_resolution = planner_manager_->grid_map_->getResolution();
    const bool evaluate_independent_direct_corridor =
        check_independent_direct_corridor && direct_corridor_enabled_;
    const double maximum_curve_step = collision_check_max_spatial_step_;
    if (!std::isfinite(map_resolution) || map_resolution <= 0.0 ||
        !std::isfinite(maximum_curve_step) || maximum_curve_step <= 0.0)
    {
      return false;
    }
    constexpr std::size_t kMaximumSpatialRecheckSampleCount = 200000;
    std::size_t spatial_sample_count = 0;
    if (!class2_scanplanner_manager::conservativeSpatialSampleCount(
            trajectory, maximum_curve_step,
            kMaximumSpatialRecheckSampleCount, &spatial_sample_count))
    {
      return false;
    }
    const double temporal_sample_count_double =
        std::ceil(duration / collision_check_max_temporal_step_);
    if (!std::isfinite(temporal_sample_count_double) ||
        temporal_sample_count_double >
            static_cast<double>(kMaximumSpatialRecheckSampleCount))
    {
      return false;
    }
    const std::size_t temporal_sample_count =
        std::max<std::size_t>(
            2, static_cast<std::size_t>(temporal_sample_count_double));
    std::size_t sample_count =
        std::max(spatial_sample_count, temporal_sample_count);
    UniformBspline velocity_trajectory = trajectory.getDerivative();
    const Eigen::MatrixXd velocity_control_points =
        velocity_trajectory.getControlPoint();
    if (velocity_control_points.rows() != 3 ||
        velocity_control_points.cols() == 0 ||
        !velocity_control_points.allFinite())
    {
      return false;
    }
    double maximum_horizontal_speed_bound = 0.0;
    double maximum_vertical_speed_bound = 0.0;
    for (Eigen::Index column = 0;
         column < velocity_control_points.cols(); ++column)
    {
      maximum_horizontal_speed_bound = std::max(
          maximum_horizontal_speed_bound,
          velocity_control_points.col(column).head<2>().norm());
      maximum_vertical_speed_bound = std::max(
          maximum_vertical_speed_bound,
          std::abs(velocity_control_points(2, column)));
    }
    UniformBspline acceleration_trajectory = velocity_trajectory.getDerivative();
    const Eigen::MatrixXd acceleration_control_points =
        acceleration_trajectory.getControlPoint();
    if (acceleration_control_points.rows() != 3 ||
        acceleration_control_points.cols() == 0 ||
        !acceleration_control_points.allFinite())
    {
      return false;
    }
    double maximum_horizontal_acceleration_bound = 0.0;
    for (Eigen::Index column = 0;
         column < acceleration_control_points.cols(); ++column)
    {
      maximum_horizontal_acceleration_bound = std::max(
          maximum_horizontal_acceleration_bound,
          acceleration_control_points.col(column).head<2>().norm());
    }
    std::vector<Eigen::Vector3d> trajectory_samples;
    std::vector<double> trajectory_yaws;
    std::vector<double> trajectory_horizontal_speeds;
    std::vector<double> trajectory_global_s;
    std::vector<bool> inflated_occupied;

    const auto &mapping = planner_manager_->local_data_.progress_mapping_;
    if (mapping.size() < 2)
      return false;
    const auto global_s_at_local_s = [&](double local_path_s) {
      local_path_s = std::clamp(local_path_s, 0.0,
                                mapping.back().local_path_s);
      const auto upper = std::upper_bound(
          mapping.begin(), mapping.end(), local_path_s,
          [](double value, const LocalPathProgressSample &sample) {
            return value < sample.local_path_s;
          });
      if (upper == mapping.begin())
        return mapping.front().global_path_s;
      if (upper == mapping.end())
        return mapping.back().global_path_s;
      const auto lower = std::prev(upper);
      const double length = upper->local_path_s - lower->local_path_s;
      const double ratio = length > 1e-9
                               ? (local_path_s - lower->local_path_s) / length
                               : 0.0;
      return lower->global_path_s +
             ratio * (upper->global_path_s - lower->global_path_s);
    };

    // t=0时速度可能严格为0。先用轨迹的第一个非零小段初始化机身
    // 方向；如果该小段也退化，再使用当前机身正前方。之后逐样本使用
    // B样条实际切向更新yaw。每个时间小段同时检查左端、中点和右端的
    // 机身轴向变化，并把该变化换算为前/后圆柱中心的旋转扫掠余量。
    constexpr double kMinimumHeadingSafetyAllowance =
        2.0 * M_PI / 180.0;
    constexpr double kHeadingSpeedThreshold = 0.01;
    constexpr double kHeadingSpeedSquaredThreshold =
        kHeadingSpeedThreshold * kHeadingSpeedThreshold;
    Eigen::Vector3d body_forward =
        -odom_orient_.toRotationMatrix().col(0);
    trajectory_samples.reserve(sample_count + 1);
    trajectory_yaws.reserve(sample_count + 1);
    trajectory_horizontal_speeds.reserve(sample_count + 1);
    std::vector<double> interval_heading_changes(sample_count, 0.0);

    const Eigen::Vector3d initial_position =
        trajectory.evaluateDeBoorT(0.0);
    const Eigen::Vector3d initial_probe = trajectory.evaluateDeBoorT(
        duration / static_cast<double>(sample_count));
    if (!initial_position.allFinite() || !initial_probe.allFinite())
      return false;
    const Eigen::Vector2d initial_direction =
        (initial_probe - initial_position).head<2>();
    double last_yaw = initial_direction.squaredNorm() > 1e-10
                          ? std::atan2(initial_direction.y(),
                                      initial_direction.x())
                          : getOdomYaw();
    if (initial_direction.squaredNorm() <= 1e-10 &&
        body_forward.head<2>().squaredNorm() > 1e-10)
    {
      last_yaw = std::atan2(body_forward.y(), body_forward.x());
    }

    for (std::size_t sample_index = 0; sample_index <= sample_count;
         ++sample_index)
    {
      const double time = duration * static_cast<double>(sample_index) /
                          static_cast<double>(sample_count);
      const Eigen::Vector3d point = trajectory.evaluateDeBoorT(time);
      const Eigen::Vector3d velocity =
          velocity_trajectory.evaluateDeBoorT(time);
      if (!point.allFinite() || !velocity.allFinite())
        return false;
      if (velocity.head<2>().squaredNorm() >
          kHeadingSpeedSquaredThreshold)
        last_yaw = std::atan2(velocity.y(), velocity.x());
      trajectory_samples.push_back(point);
      trajectory_yaws.push_back(last_yaw);
      trajectory_horizontal_speeds.push_back(velocity.head<2>().norm());
    }

    // 对每个配置时间上限以内的区间，同时计算左端、中点、右端的双圆柱
    // 轴向变化。不再因低速附近的窄尖峰无限加密，而是把实际观测到的
    // 转角直接换算成圆柱中心旋转扫掠半径。
    for (std::size_t interval_index = 0;
         interval_index < sample_count; ++interval_index)
    {
      const double midpoint_time =
          duration * (static_cast<double>(interval_index) + 0.5) /
          static_cast<double>(sample_count);
      const Eigen::Vector3d midpoint_velocity =
          velocity_trajectory.evaluateDeBoorT(midpoint_time);
      if (!midpoint_velocity.allFinite())
        return false;
      const double midpoint_yaw =
          midpoint_velocity.head<2>().squaredNorm() >
                  kHeadingSpeedSquaredThreshold
              ? std::atan2(midpoint_velocity.y(), midpoint_velocity.x())
              : trajectory_yaws[interval_index];
      interval_heading_changes[interval_index] = std::max(
          {kMinimumHeadingSafetyAllowance,
           plan_env_geometry::symmetricAxisDifference(
               trajectory_yaws[interval_index],
               trajectory_yaws[interval_index + 1]),
           plan_env_geometry::symmetricAxisDifference(
               midpoint_yaw, trajectory_yaws[interval_index]),
           plan_env_geometry::symmetricAxisDifference(
               midpoint_yaw, trajectory_yaws[interval_index + 1])});
    }

    trajectory_global_s.reserve(sample_count + 1);
    inflated_occupied.reserve(sample_count + 1);
    const double guaranteed_horizontal_arc_step =
        duration * maximum_horizontal_speed_bound /
        static_cast<double>(sample_count);
    const double guaranteed_vertical_arc_step =
        duration * maximum_vertical_speed_bound /
        static_cast<double>(sample_count);
    const double half_sample_interval_duration =
        0.5 * duration / static_cast<double>(sample_count);
    if (!std::isfinite(guaranteed_horizontal_arc_step) ||
        guaranteed_horizontal_arc_step < 0.0 ||
        !std::isfinite(guaranteed_vertical_arc_step) ||
        guaranteed_vertical_arc_step < 0.0)
    {
      return false;
    }
    const double cylinder_offset =
        planner_manager_->grid_map_->getDoubleCylinderOffset();
    if (!std::isfinite(cylinder_offset) || cylinder_offset < 0.0)
      return false;

    double local_path_s = 0.0;
    bool inflated_collision_found = false;
    std::size_t first_inflated_collision_index = 0;
    Eigen::Vector3d first_inflated_collision_center =
        Eigen::Vector3d::Zero();
    Eigen::Vector3d first_inflated_blocked_position =
        Eigen::Vector3d::Zero();
    double first_inflated_collision_yaw = 0.0;
    double first_inflated_horizontal_margin = 0.0;
    double first_inflated_vertical_margin = 0.0;
    double first_inflated_heading_change = 0.0;
    double first_inflated_rotation_sweep = 0.0;
    for (std::size_t sample_index = 0; sample_index <= sample_count;
         ++sample_index)
    {
      double adjacent_heading_change = 0.0;
      const double analytic_heading_change =
          plan_env_geometry::conservativeAxisChangeBound(
              trajectory_horizontal_speeds[sample_index],
              maximum_horizontal_acceleration_bound,
              half_sample_interval_duration,
              kHeadingSpeedThreshold);
      if (!std::isfinite(analytic_heading_change) ||
          analytic_heading_change < 0.0)
      {
        return false;
      }
      adjacent_heading_change = std::max(
          kMinimumHeadingSafetyAllowance, analytic_heading_change);
      if (sample_index > 0)
      {
        adjacent_heading_change = std::max(
            adjacent_heading_change,
            interval_heading_changes[sample_index - 1]);
      }
      if (sample_index < sample_count)
      {
        adjacent_heading_change = std::max(
            adjacent_heading_change,
            interval_heading_changes[sample_index]);
      }
      if (!std::isfinite(adjacent_heading_change) ||
          adjacent_heading_change < 0.0)
      {
        return false;
      }
      // 对称双圆柱的轴向周期是pi。轴向转过delta时，任一前/后
      // 圆柱中心的最大弦长为2*offset*sin(delta/2)。这一项与机体
      // 中心平移分开累加，不会因两者在端点处恰好抵消而漏掉扫掠。
      const auto sweep_margins = plan_env_geometry::composeSweepMargins(
          0.5 * guaranteed_horizontal_arc_step,
          0.5 * guaranteed_vertical_arc_step,
          adjacent_heading_change, cylinder_offset);
      if (!sweep_margins.valid)
        return false;
      const double rotation_sweep = sweep_margins.rotation;

      // 对每个样本使用“当前真实yaw的双圆柱”，而不是任意yaw的最坏
      // 联合包络。extra_margin同时包含：任意曲线点到最近样本的半段弧长，
      // 以及该样本两侧时间小段的圆柱中心旋转弦长。水平和垂直余量
      // 分开计算，避免水平转向余量向下扩张到地面以下造成误拒绝。
      const double horizontal_margin = sweep_margins.horizontal;
      const double vertical_margin = sweep_margins.vertical;
      const auto inflate_result = planner_manager_->grid_map_
                                      ->checkOrientedInflatedBodySafetyEnvelope(
                                          trajectory_samples[sample_index],
                                          trajectory_yaws[sample_index],
                                          horizontal_margin,
                                          vertical_margin);
      if (!inflate_result.valid)
      {
        RCLCPP_WARN(
            node_->get_logger(),
            "Final body-sweep validation became invalid at sample %zu/%zu: center=[%.3f, %.3f, %.3f], yaw=%.2f deg, horizontal_margin=%.4f m, vertical_margin=%.4f m",
            sample_index, sample_count,
            trajectory_samples[sample_index].x(),
            trajectory_samples[sample_index].y(),
            trajectory_samples[sample_index].z(),
            trajectory_yaws[sample_index] * 180.0 / M_PI,
            horizontal_margin, vertical_margin);
        return false;
      }
      const bool sample_is_inflated_occupied = !inflate_result.clear;
      if (sample_is_inflated_occupied)
      {
        if (!inflated_collision_found)
        {
          first_inflated_collision_index = sample_index;
          first_inflated_collision_center =
              trajectory_samples[sample_index];
          first_inflated_blocked_position = inflate_result.blocked_position;
          first_inflated_collision_yaw = trajectory_yaws[sample_index];
          first_inflated_horizontal_margin = horizontal_margin;
          first_inflated_vertical_margin = vertical_margin;
          first_inflated_heading_change = adjacent_heading_change;
          first_inflated_rotation_sweep = rotation_sweep;
        }
        inflated_collision_found = true;
      }
      if (sample_index > 0)
      {
        local_path_s +=
            (trajectory_samples[sample_index] -
             trajectory_samples[sample_index - 1]).norm();
      }
      trajectory_global_s.push_back(global_s_at_local_s(local_path_s));
      inflated_occupied.push_back(sample_is_inflated_occupied);
    }
    // 独立矩形走廊可以由配置关闭，但膨胀双圆柱的连续碰撞检查永远不能
    // 被关闭。关闭时这里只跳过raw-voxel矩形截面，仍保留上面按B样条
    // 实际速度上界和实际切向密采完成的膨胀双圆柱检查；碰撞段仍可
    // 转换为A*锚点区间。
    class4_GridMap3D::DirectCorridorResult result;
    if (evaluate_independent_direct_corridor)
    {
      result = planner_manager_->grid_map_->checkDirectCorridor(
          trajectory_samples, direct_corridor_parameters_);
    }
    else
    {
      result.valid = true;
      result.clear = true;
      result.message = check_independent_direct_corridor
                           ? "independent direct corridor disabled"
                           : "independent direct corridor not applied to avoidance trajectory";
    }
    if (corridor_check_valid)
      *corridor_check_valid = result.valid;
    if (collision_intervals)
    {
      *collision_intervals = corridorIntervalsToGlobalProgress(
          result, trajectory_samples, trajectory_global_s);

      // 独立走廊可能畅通，但现有膨胀双圆柱仍可能因姿态或地图膨胀判定
      // 实际B样条碰撞。把这类连续碰撞段同样转换成有序global_s区间，
      // 以前后第一个安全采样点作为A*锚点，才能安全切换到避障分支。
      std::size_t index = 0;
      while (index < inflated_occupied.size())
      {
        if (!inflated_occupied[index])
        {
          ++index;
          continue;
        }
        const std::size_t first_occupied = index;
        while (index + 1 < inflated_occupied.size() &&
               inflated_occupied[index + 1])
          ++index;
        const std::size_t last_occupied = index;

        ReferenceCollisionInterval interval;
        interval.has_entry_anchor = first_occupied > 0;
        interval.has_exit_anchor =
            last_occupied + 1 < trajectory_samples.size();
        if (interval.has_entry_anchor)
        {
          interval.entry_anchor = trajectory_samples[first_occupied - 1];
          interval.entry_global_path_s =
              trajectory_global_s[first_occupied - 1];
        }
        else
        {
          interval.entry_global_path_s = trajectory_global_s.front();
        }
        if (interval.has_exit_anchor)
        {
          interval.exit_anchor = trajectory_samples[last_occupied + 1];
          interval.exit_global_path_s =
              trajectory_global_s[last_occupied + 1];
        }
        else
        {
          interval.exit_global_path_s = trajectory_global_s.back();
        }
        for (std::size_t blocked_index = first_occupied;
             blocked_index <= last_occupied; ++blocked_index)
        {
          ReferenceCollisionSample blocked;
          blocked.center_position = trajectory_samples[blocked_index];
          blocked.blocked_position = trajectory_samples[blocked_index];
          blocked.global_path_s = trajectory_global_s[blocked_index];
          interval.blocked_samples.push_back(blocked);
        }
        collision_intervals->push_back(std::move(interval));
        ++index;
      }
    }
    if (!result.valid || !result.clear || inflated_collision_found)
    {
      Eigen::Vector3d first_blocked_center = Eigen::Vector3d::Zero();
      if (!result.blocked_intervals.empty() &&
          !result.blocked_intervals.front().blocked_samples.empty())
      {
        first_blocked_center =
            result.blocked_intervals.front().blocked_samples.front().center_position;
      }
      RCLCPP_WARN(node_->get_logger(),
                  "Generated B-spline failed final spatial recheck: corridor=%s, center=[%.2f, %.2f, %.2f], first=[%.2f, %.2f, %.2f], inflated_collision=%s, inflate_sample=%zu/%zu center=[%.2f, %.2f, %.2f] blocked=[%.2f, %.2f, %.2f] yaw=%.1fdeg margin_xy/z=%.3f/%.3fm (arc_xy_half=%.3f, axis_change=%.1fdeg, rotation=%.3f, offset=%.3f)",
                  result.message.c_str(),
                  first_blocked_center.x(),
                  first_blocked_center.y(),
                  first_blocked_center.z(),
                  result.blocked_position.x(),
                  result.blocked_position.y(),
                  result.blocked_position.z(),
                  inflated_collision_found ? "true" : "false",
                  first_inflated_collision_index, sample_count,
                  first_inflated_collision_center.x(),
                  first_inflated_collision_center.y(),
                  first_inflated_collision_center.z(),
                  first_inflated_blocked_position.x(),
                  first_inflated_blocked_position.y(),
                  first_inflated_blocked_position.z(),
                  first_inflated_collision_yaw * 180.0 / M_PI,
                  first_inflated_horizontal_margin,
                  first_inflated_vertical_margin,
                  0.5 * guaranteed_horizontal_arc_step,
                  first_inflated_heading_change * 180.0 / M_PI,
                  first_inflated_rotation_sweep,
                  cylinder_offset);
      return false;
    }
    return true;
  }

  bool class1_scanplanner_flow::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    if (!applyLocalPathStartDirectionConstraint())
      return false;

    if (!getLocalTarget())
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to obtain a finite collision-free local target");
      return false;
    }

    bool plan_success = false;
    // 走廊由“有障碍”恢复为“畅通”时，需要连续多次确认后才切回直通分支。
    // 确认期间若上一条避障轨迹仍安全，就继续执行它，但不把同一条旧轨迹
    // 重新发布成一条“新规划结果”。
    bool reuse_previous_local_trajectory = false;
    if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH)
    {
      const struct2_LocalTrajData previous_local_data = planner_manager_->local_data_;
      const auto &route = planner_manager_->global_path_progress_;
      if (!route.initialized)
        return false;
      const Eigen::Vector3d progress_position =
          route.pointAtS(route.unwrapped_progress_s);
      const double initial_merge_forward_distance =
          global_path_merge_parameters_.enabled
              ? initialGlobalPathMergeForwardDistance(
                    start_pt_, progress_position,
                    global_path_merge_parameters_)
              : 0.0;
      if (!std::isfinite(initial_merge_forward_distance) ||
          (global_path_merge_parameters_.enabled &&
           initial_merge_forward_distance >
               global_path_merge_parameters_.maximum_forward_distance +
                   1e-9))
      {
        RCLCPP_ERROR(
            node_->get_logger(),
            "Initial global-path merge distance %.3f m exceeds the configured maximum %.3f m",
            initial_merge_forward_distance,
            global_path_merge_parameters_.maximum_forward_distance);
        return false;
      }

      double merge_forward_distance = initial_merge_forward_distance;
      current_merge_retry_count_ = 0;
      current_merge_max_curvature_ = 0.0;
      while (true)
      {
        reuse_previous_local_trajectory = false;
        const LocalPlanningBranch saved_planning_branch =
            current_planning_branch_;
        const bool saved_have_planning_branch =
            have_current_planning_branch_;
        const int saved_corridor_clear_count =
            direct_corridor_clear_count_;
        GlobalPathMergeInfo attempt_merge_info;

        const auto execute_candidate = [&]() -> LocalTrajectoryPlanResult {
          double candidate_max_merge_curvature = 0.0;
          if (!buildLocalReferenceSegment(merge_forward_distance,
                                          &attempt_merge_info))
          {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Unable to build the complete ordered local reference segment");
            return false;
          }

      std::vector<Eigen::Vector3d> reference_positions;
      std::vector<double> reference_global_s;
      reference_positions.reserve(current_local_reference_samples_.size());
      reference_global_s.reserve(current_local_reference_samples_.size());
      for (const auto &sample : current_local_reference_samples_)
      {
        reference_positions.push_back(sample.position);
        reference_global_s.push_back(sample.global_path_s);
      }

      visualization_->displayCollisionReferenceIntervals({}, planning_frame_);
      visualization_->displayAStarSearchIntervals({}, planning_frame_);
      if (direct_corridor_enabled_)
      {
        visualization_->displayDirectCorridor(
            reference_positions, direct_corridor_parameters_.left_width,
            direct_corridor_parameters_.right_width,
            direct_corridor_parameters_.up_height,
            direct_corridor_parameters_.down_height, 0.5, planning_frame_);
      }
      else
      {
        visualization_->displayDirectCorridor({}, 0.0, 0.0, 0.0, 0.0,
                                             0.5, planning_frame_);
      }

      bool corridor_is_clear = !direct_corridor_enabled_;
      class4_GridMap3D::DirectCorridorResult corridor_result;
      std::vector<ReferenceCollisionInterval> collision_intervals;
      auto effective_corridor_parameters = direct_corridor_parameters_;
      if (!direct_corridor_enabled_)
        effective_corridor_parameters.unknown_is_obstacle = false;
      if (direct_corridor_enabled_)
      {
        corridor_result = planner_manager_->grid_map_->checkDirectCorridor(
            reference_positions, direct_corridor_parameters_);
        if (!corridor_result.valid)
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Unable to evaluate the direct corridor: %s",
                       corridor_result.message.c_str());
          return false;
        }
        corridor_is_clear = corridor_result.valid && corridor_result.clear;
        collision_intervals = corridorIntervalsToGlobalProgress(
            corridor_result, reference_positions, reference_global_s);
        if (corridor_result.valid && !corridor_result.clear &&
            collision_intervals.empty())
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Direct corridor is blocked but its collision intervals could not be mapped to global progress");
          return false;
        }
      }

      LocalPlanningBranch requested_branch = LocalPlanningBranch::AVOID_OBSTACLE;
      if (corridor_is_clear)
      {
        ++direct_corridor_clear_count_;
        const bool first_selection = !have_current_planning_branch_;
        const bool confirmed_clear =
            direct_corridor_clear_count_ >= direct_corridor_clear_confirm_count_;
        if (first_selection || current_planning_branch_ ==
                                   LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE ||
            confirmed_clear)
        {
          requested_branch = LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE;
        }
        else
        {
          // 当前仍处于避障分支，而直通走廊尚未达到连续确认次数。此时不能
          // 用空碰撞区间再次调用AVOID（那会被误记为规划失败）。上一条轨迹
          // 通过完整矩形走廊和膨胀双圆柱复查后，安全地保持一个周期；若它
          // 已不安全，则立即尝试生成并完整验证直通候选，不再盲目保持。
          bool previous_corridor_check_valid = false;
          if (actualLocalTrajectoryPassesDirectCorridor(
                  nullptr, &previous_corridor_check_valid, false))
          {
            plan_success = true;
            reuse_previous_local_trajectory = true;
            RCLCPP_INFO(
                node_->get_logger(),
                "Direct corridor clear confirmation %d/%d; keeping the previously validated avoidance trajectory",
                direct_corridor_clear_count_,
                direct_corridor_clear_confirm_count_);
          }
          else
          {
            requested_branch =
                LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE;
            RCLCPP_WARN(
                node_->get_logger(),
                "Previous avoidance trajectory is no longer safe during direct-corridor hysteresis; validating a direct candidate immediately");
          }
        }
      }
      else
      {
        direct_corridor_clear_count_ = 0;
        if (direct_corridor_enabled_)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Local planning branch: AVOID_OBSTACLE, direct corridor blocked: %s, intervals=%zu, first=[%.2f, %.2f, %.2f]",
                      corridor_result.message.c_str(),
                      corridor_result.blocked_intervals.size(),
                      corridor_result.blocked_position.x(),
                      corridor_result.blocked_position.y(),
                      corridor_result.blocked_position.z());
        }
      }

      if (!reuse_previous_local_trajectory &&
          requested_branch == LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE)
      {
        RCLCPP_INFO(node_->get_logger(),
                    "Local planning branch: FOLLOW_GLOBAL_REFERENCE, direct corridor clear");
        const LocalTrajectoryPlanResult direct_result =
            planner_manager_->planLocalTrajectoryFromReference(
            start_pt_, start_vel_, start_acc_, local_target_vel_,
            current_local_reference_samples_, requested_branch, {},
            effective_corridor_parameters,
            avoidance_smoothness_profile_,
            attempt_merge_info.merge_end_global_s,
            global_path_merge_parameters_.enabled
                ? global_path_merge_parameters_.maximum_curvature
                : 0.0,
            force_body_direction_at_start_);
        if (direct_result.status ==
            LocalTrajectoryPlanStatus::MERGE_CURVATURE_EXCEEDED)
          return direct_result;
        candidate_max_merge_curvature =
            direct_result.maximum_merge_curvature;
        plan_success = direct_result.succeeded();
        std::vector<ReferenceCollisionInterval> generated_collision_intervals;
        bool generated_corridor_check_valid = false;
        if (plan_success &&
            !actualLocalTrajectoryPassesDirectCorridor(
                &generated_collision_intervals,
                &generated_corridor_check_valid))
        {
          plan_success = false;
          if (!generated_corridor_check_valid ||
              generated_collision_intervals.empty())
          {
            RCLCPP_ERROR(node_->get_logger(),
                         "Generated direct B-spline corridor could not provide a valid, anchored avoidance interval");
            planner_manager_->local_data_ = previous_local_data;
            return false;
          }
          if (!generated_collision_intervals.empty())
          {
            collision_intervals = std::move(generated_collision_intervals);
            if (!direct_corridor_enabled_)
            {
              // 走廊开关关闭时，碰撞区间只来自膨胀双圆柱。A*本身会查询
              // 同一个inflate buffer，不应再用已关闭的矩形宽高把这些中心
              // 样本扩成virtual corridor obstacles。
              for (auto &interval : collision_intervals)
                interval.blocked_samples.clear();
            }
          }
        }
        if (!plan_success)
        {
          // 只有“直通候选已经生成，但对最终实际B样条复查后得到带前后
          // 安全锚点的碰撞区间”时，A*才有合法输入。若候选在动力学、端点
          // 或参考贴合阶段就失败，collision_intervals仍为空，不能伪装成
          // AVOID再必然失败。
          if (collision_intervals.empty())
          {
            RCLCPP_WARN(
                node_->get_logger(),
                "Direct branch failed before producing an anchored collision interval; keeping the previous trajectory and retrying later");
            planner_manager_->local_data_ = previous_local_data;
            return false;
          }
          RCLCPP_WARN(
              node_->get_logger(),
              "Direct B-spline failed final spatial validation; falling back to anchored obstacle avoidance");
          requested_branch = LocalPlanningBranch::AVOID_OBSTACLE;
          direct_corridor_clear_count_ = 0;
        }
      }

      if (!reuse_previous_local_trajectory && !plan_success &&
          requested_branch == LocalPlanningBranch::AVOID_OBSTACLE)
      {
        LocalTrajectoryPlanResult avoidance_result;
        if (avoidance_smoothness_profile_.legacy_two_point_mode)
        {
          avoidance_result = planner_manager_->planLegacyTwoPointAvoidance(
              start_pt_, start_vel_, start_acc_, local_target_pt_,
              local_target_vel_,
              planner_manager_->global_path_progress_.unwrapped_progress_s,
              local_target_global_s_,
              effective_corridor_parameters.unknown_is_obstacle,
              force_body_direction_at_start_);
        }
        else
        {
          avoidance_result =
              planner_manager_->planLocalTrajectoryFromReference(
                  start_pt_, start_vel_, start_acc_, local_target_vel_,
                  current_local_reference_samples_, requested_branch,
                  collision_intervals, effective_corridor_parameters,
                  avoidance_smoothness_profile_,
                  attempt_merge_info.merge_end_global_s,
                  global_path_merge_parameters_.enabled
                      ? global_path_merge_parameters_.maximum_curvature
                      : 0.0,
                  force_body_direction_at_start_);
        }
        if (avoidance_result.status ==
            LocalTrajectoryPlanStatus::MERGE_CURVATURE_EXCEEDED)
          return avoidance_result;
        candidate_max_merge_curvature =
            avoidance_result.maximum_merge_curvature;
        plan_success = avoidance_result.succeeded();
      }

      // 独立矩形“直通走廊”只负责决定参考段能否直通，并验证直通候选。
      // 避障轨迹仍执行不可关闭的双圆柱连续扫掠碰撞检查，但不再重复套用
      // 直通走廊的额外宽高，否则会把原本安全、平滑的绕障曲线强迫成
      // 紧贴A*折线的尖锐轨迹。
      if (plan_success &&
          requested_branch == LocalPlanningBranch::AVOID_OBSTACLE &&
          !avoidance_smoothness_profile_.legacy_two_point_mode)
      {
        std::vector<ReferenceCollisionInterval> final_collision_intervals;
        bool final_corridor_check_valid = false;
        double safe_prefix_stop_time =
            std::numeric_limits<double>::quiet_NaN();
        if (!actualLocalTrajectoryPassesDirectCorridor(
                &final_collision_intervals, &final_corridor_check_valid,
                false, &safe_prefix_stop_time))
        {
          if (final_collision_corridor_enabled_ &&
              final_corridor_check_valid)
          {
            const double original_duration =
                planner_manager_->local_data_.position_traj_.getTimeSum();
            if (std::isfinite(safe_prefix_stop_time) &&
                safe_prefix_stop_time > 1e-3 &&
                safe_prefix_stop_time < original_duration - 1e-6 &&
                planner_manager_->truncateLocalTrajectoryAtTime(
                    safe_prefix_stop_time))
            {
              RCLCPP_WARN(
                  node_->get_logger(),
                  "Obstacle detected on final local path; publishing the already-clear prefix up to t=%.3f/%.3f s and continuing replanning",
                  safe_prefix_stop_time, original_duration);
              plan_success = true;
            }
            else
            {
              // 障碍已贴近轨迹起点，无法形成至少四个节点的有效前缀时，
              // 用当前位置静止B样条覆盖旧前进路径；保留全局目标与progress_s。
              planner_manager_->EmergencyStop(odom_pos_);
              const double progress_s = planner_manager_
                                            ->global_path_progress_
                                            .unwrapped_progress_s;
              planner_manager_->local_data_.progress_mapping_ = {
                  {odom_pos_, 0.0, progress_s},
                  {odom_pos_, 0.0, progress_s}};
              planner_manager_->local_data_.planning_branch_ =
                  LocalPlanningBranch::AVOID_OBSTACLE;
              planner_manager_->local_data_.reference_start_s_ = progress_s;
              planner_manager_->local_data_.reference_end_s_ = progress_s;
              RCLCPP_WARN(
                  node_->get_logger(),
                  "Obstacle begins too close to the local-path start; publishing a stationary local path and continuing replanning");
              plan_success = true;
            }
          }
          else
          {
            RCLCPP_WARN(node_->get_logger(),
                        "Obstacle-avoidance B-spline failed final continuous body-collision validation");
            plan_success = false;
          }
        }
      }
      else if (plan_success &&
               requested_branch == LocalPlanningBranch::AVOID_OBSTACLE &&
               avoidance_smoothness_profile_.legacy_two_point_mode)
      {
        RCLCPP_INFO(
            node_->get_logger(),
            "Smoothness 10 legacy two-point A-star trajectory accepted without additional reference/corridor post-validation");
      }

      // 规划可能持续数百毫秒；提交branch/local_data之前再次检查近障球。
      // 若规划期间突然出现近障，停止轨迹覆盖候选，并由下个周期继续重试。
      if (plan_success && !reuse_previous_local_trajectory &&
          holdForStartObstacleGuard())
      {
        plan_success = false;
      }

      if (plan_success && !reuse_previous_local_trajectory)
      {
        current_planning_branch_ = requested_branch;
        have_current_planning_branch_ = true;
        // 新轨迹映射从已经确认的全局进度对应位置开始，而不是盲目从数组0开始。
        // 同时清空旧轨迹剩余的运动预算，静止周期性重规划不能推动进度。
        resetLocalPathProgressTracking();
      }
      else if (!start_obstacle_guard_active_)
      {
        planner_manager_->local_data_ = previous_local_data;
      }
          LocalTrajectoryPlanResult result(plan_success);
          result.maximum_merge_curvature = candidate_max_merge_curvature;
          return result;
        };

        const LocalTrajectoryPlanResult candidate_result =
            execute_candidate();
        if (candidate_result.status ==
            LocalTrajectoryPlanStatus::MERGE_CURVATURE_EXCEEDED)
        {
          planner_manager_->local_data_ = previous_local_data;
          current_planning_branch_ = saved_planning_branch;
          have_current_planning_branch_ = saved_have_planning_branch;
          direct_corridor_clear_count_ = saved_corridor_clear_count;
          plan_success = false;
          current_merge_max_curvature_ =
              candidate_result.maximum_merge_curvature;

          const double retry_increment = planner_manager_->pp_.ctrl_pt_dist;
          const double next_merge_forward_distance =
              merge_forward_distance + retry_increment;
          const bool merge_already_reaches_target =
              attempt_merge_info.merge_end_global_s >=
              local_target_global_s_ - 1e-6;
          if (!global_path_merge_parameters_.enabled ||
              !std::isfinite(retry_increment) || retry_increment <= 1e-6 ||
              merge_already_reaches_target ||
              next_merge_forward_distance >
                  global_path_merge_parameters_.maximum_forward_distance +
                      1e-9)
          {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Global-path merge failed safely: AB=%.3f m, initial BC=%.3f m, final BC=%.3f m, C global_s=%.3f, retries=%d, max curvature=%.3f rad/m",
                attempt_merge_info.horizontal_distance_to_progress,
                initial_merge_forward_distance,
                attempt_merge_info.actual_forward_distance,
                attempt_merge_info.merge_end_global_s,
                current_merge_retry_count_, current_merge_max_curvature_);
            current_merge_info_ = attempt_merge_info;
            return false;
          }

          ++current_merge_retry_count_;
          RCLCPP_WARN(
              node_->get_logger(),
              "Merge curvature %.3f rad/m exceeds %.3f rad/m; increasing BC from %.3f m to %.3f m (retry %d)",
              current_merge_max_curvature_,
              global_path_merge_parameters_.maximum_curvature,
              merge_forward_distance, next_merge_forward_distance,
              current_merge_retry_count_);
          merge_forward_distance = next_merge_forward_distance;
          continue;
        }

        plan_success = candidate_result.succeeded();
        current_merge_info_ = attempt_merge_info;
        current_merge_max_curvature_ =
            candidate_result.maximum_merge_curvature;
        if (plan_success)
        {
          RCLCPP_INFO(
              node_->get_logger(),
              "Global-path merge accepted: AB=%.3f m, initial BC=%.3f m, final BC=%.3f m, C global_s=%.3f, retries=%d, max curvature=%.3f rad/m",
              current_merge_info_.horizontal_distance_to_progress,
              initial_merge_forward_distance,
              current_merge_info_.actual_forward_distance,
              current_merge_info_.merge_end_global_s,
              current_merge_retry_count_, current_merge_max_curvature_);
          displayGlobalPathProgressDebug();
        }
        break;
      }
    }
    else
    {
      plan_success = planner_manager_->reboundReplan(
          start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
          (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj,
          force_body_direction_at_start_);
    }
    have_new_target_ = false;

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success && !reuse_previous_local_trajectory)
    {

      auto info = &planner_manager_->local_data_;

      /* publish traj */
      scan_planner_msgs::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      bspline_pub_->publish(bspline);
      publishLocalPath(info->position_traj_);

    }

    return plan_success;
  }

  bool class1_scanplanner_flow::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    scan_planner_msgs::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);
    if (publish_local_path_)
    {
      nav_msgs::msg::Path stop_path;
      stop_path.header.stamp = node_->now();
      stop_path.header.frame_id = planning_frame_;
      geometry_msgs::msg::PoseStamped stop_pose;
      stop_pose.header = stop_path.header;
      stop_pose.pose.position.x = stop_pos.x();
      stop_pose.pose.position.y = stop_pos.y();
      stop_pose.pose.position.z = stop_pos.z();
      stop_pose.pose.orientation.w = 1.0;
      stop_path.poses.push_back(stop_pose);
      local_path_pub_->publish(stop_path);
    }

    return true;
  }

  /**
   * @brief 选择本轮局部路径规划的目标点和目标速度。
   *
   * 显式输入：无。该函数没有形参，所需数据均从类成员和规划管理器中读取。
   *
   * 主要隐式输入：
   * - planner_manager_->global_path_progress_：模式3的完整20cm路径、累计弧长和已确认进度；
   * - planning_horizon_：局部目标前视距离，来自 fsm.planning_horizon；
   * - 自适应回退参数：目标被占据时的回退开关、步长和最小前视距离；
   * - manager.max_vel、manager.max_acc 以及三维膨胀占据地图。
   *
   * 手动目标和目标列表模式保留原有连续全局轨迹时间搜索逻辑。
   *
   * 输出（写入类成员）：
   * - local_target_pt_：本轮局部规划选中的目标位置；
   * - local_target_vel_：局部目标位置对应的期望速度；
   * - local_target_global_s_：模式3中目标在完整全局路径上的不取模弧长；
   * - selected_lookahead_distance_：自适应回退后实际采用的前视距离。
   *
   * 模式3从已确认 progress_s 开始，沿完整全局路径的弧长向前
   * 累计 planning_horizon。若目标点被占据，按配置距离逐级缩短，
   * 选择第一个安全目标；路径中途障碍由后续直通走廊/A*分支处理。
   *
   * @return true  成功获得有限、无碰撞的局部目标点和有效目标速度。
   * @return false 参数或轨迹状态无效，或者无法找到无碰撞的局部目标点。
   */
  bool class1_scanplanner_flow::getLocalTarget()
  {
    // 先删除上一轮的RViz目标Marker；本轮选择成功后再发布新目标。
    visualization_->displayLocalTargetPoint(
        Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN()),
        planning_frame_);

    // 模式3以永久20cm全局折线的累计弧长作为唯一拓扑进度真值。
    // 不再用当前位置到候选点的欧氏直线距离，也不再只沿Minimum-Jerk时间搜索。
    if (navi_mode_ == NAVI_MODE::USE_GLOBAL_PATH)
    {
      auto &route = planner_manager_->global_path_progress_;
      const double max_vel = planner_manager_->pp_.max_vel_;
      const double max_acc = planner_manager_->pp_.max_acc_;
      if (!route.initialized || route.total_path_length <= 1e-6 ||
          !std::isfinite(planning_horizon_) || planning_horizon_ <= 0.0 ||
          !std::isfinite(max_vel) || max_vel <= 0.0 ||
          !std::isfinite(max_acc) || max_acc <= 0.0)
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Invalid route state or parameter while selecting arc-length local target");
        return false;
      }

      double mission_end_unwrapped_s = std::numeric_limits<double>::infinity();
      double remaining = route.remainingDistance();
      if (route.closed_loop)
      {
        if (global_path_loop_count_ > 0)
        {
          // 有限圈闭环不能在最后一圈继续把目标选到下一圈。目标前视距离必须
          // 截止在指定圈数的接缝处，随后通过终点状态机确认位置和实际速度。
          mission_end_unwrapped_s =
              static_cast<double>(global_path_loop_count_) * route.total_path_length;
          remaining = std::max(
              0.0, mission_end_unwrapped_s - route.unwrapped_progress_s);
        }
        else
        {
          // 无限巡检每次最多向前看一整圈，且永远不触发最终终点。
          remaining = route.total_path_length;
        }
      }
      const double initial_lookahead = std::min(planning_horizon_, remaining);
      if (initial_lookahead <= 1e-6)
      {
        local_target_global_s_ = route.unwrapped_progress_s;
        local_target_pt_ = route.pointAtS(local_target_global_s_);
        local_target_vel_.setZero();
        selected_lookahead_distance_ = 0.0;
        return local_target_pt_.allFinite();
      }

      const std::vector<double> lookahead_candidates =
          buildAdaptiveLookaheadCandidates(
              initial_lookahead, adaptive_target_backoff_enabled_,
              adaptive_target_backoff_step_, minimum_lookahead_distance_);

      auto target_is_free = [&](double target_unwrapped_s,
                                Eigen::Vector3d *position,
                                Eigen::Vector3d *tangent) {
        *position = route.pointAtS(target_unwrapped_s);
        *tangent = route.tangentAtS(target_unwrapped_s);
        if (!position->allFinite() || !tangent->allFinite() ||
            tangent->head<2>().norm() <= 1e-6)
          return false;
        const double yaw = std::atan2(tangent->y(), tangent->x());
        if (planner_manager_->grid_map_->getInflateOccupancy(*position, yaw) != 0)
          return false;
        if (direct_corridor_enabled_ &&
            direct_corridor_parameters_.unknown_is_obstacle)
        {
          const auto raw_state =
              planner_manager_->grid_map_->queryRawVoxel(*position);
          if (raw_state == class4_GridMap3D::RawVoxelState::UNKNOWN ||
              raw_state == class4_GridMap3D::RawVoxelState::OUTSIDE)
            return false;
        }
        return true;
      };

      Eigen::Vector3d selected_tangent = Eigen::Vector3d::Zero();
      bool found = false;
      for (double lookahead : lookahead_candidates)
      {
        const double target_unwrapped_s = route.unwrapped_progress_s + lookahead;
        Eigen::Vector3d candidate_position;
        Eigen::Vector3d candidate_tangent;
        if (target_is_free(target_unwrapped_s, &candidate_position, &candidate_tangent))
        {
          local_target_global_s_ = target_unwrapped_s;
          local_target_pt_ = candidate_position;
          selected_tangent = candidate_tangent;
          selected_lookahead_distance_ = lookahead;
          found = true;
          visualization_->displayLocalTargetPoint(local_target_pt_,
                                                  planning_frame_);
          if (lookahead + 1e-6 < initial_lookahead)
          {
            RCLCPP_WARN(node_->get_logger(),
                        "Local target at %.2f m is occupied; backed off to %.2f m",
                        initial_lookahead, lookahead);
          }
          break;
        }
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target candidate %.2f m ahead is occupied", lookahead);
        if (!adaptive_target_backoff_enabled_)
          break;
      }

      if (!found)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "No collision-free local target in adaptive lookahead range");
        return false;
      }

      const double braking_distance = max_vel * max_vel / (2.0 * max_acc);
      const bool approaching_open_path_end =
          !route.closed_loop &&
          route.total_path_length - local_target_global_s_ <= braking_distance;
      const bool approaching_finite_loop_end =
          route.closed_loop && global_path_loop_count_ > 0 &&
          mission_end_unwrapped_s - local_target_global_s_ <= braking_distance;
      if (approaching_open_path_end || approaching_finite_loop_end)
        local_target_vel_.setZero();
      else
        local_target_vel_ = selected_tangent.normalized() * max_vel;

      RCLCPP_INFO_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Local target: global_s=%.2f m, lookahead=%.2f m, position=[%.2f, %.2f, %.2f]",
          local_target_global_s_, selected_lookahead_distance_, local_target_pt_.x(),
          local_target_pt_.y(), local_target_pt_.z());
      return local_target_pt_.allFinite() && local_target_vel_.allFinite();
    }

    // 手动目标和目标列表模式继续使用原有连续全局轨迹选择逻辑。
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;

    // 第二步：规划前检查所有关键参数和状态，防止NaN、无穷值或非法参数进入循环。
    if (!std::isfinite(planning_horizon_) || planning_horizon_ <= 0.0 ||
        !std::isfinite(max_vel) || max_vel <= 0.0 ||
        !std::isfinite(max_acc) || max_acc <= 0.0 ||
        !std::isfinite(duration) || duration < 0.0 ||
        !std::isfinite(global_data.last_progress_time_) ||
        !start_pt_.allFinite() || !odom_pos_.allFinite() || !end_pt_.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid state or parameter while selecting local target");
      return false;
    }

    // 第三步：把前视距离换算成全局轨迹的时间采样步长。
    // 按最大速度估算时，在一个planning_horizon内大约检查20个候选点。
    const double t_step = planning_horizon_ / 20.0 / max_vel;
    if (!std::isfinite(t_step) || t_step <= 1e-6)
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid local-target sampling step: %.6f", t_step);
      return false;
    }

    // 第四步：从上一次保存的全局轨迹进度继续搜索。
    // 如果后续没有任何候选点达到前视距离，则默认使用全局终点作为局部目标。
    const double progress_start = std::min(std::max(global_data.last_progress_time_, 0.0), duration);
    double dist_min = std::numeric_limits<double>::infinity();
    double dist_min_t = progress_start;
    double target_t = duration;
    local_target_pt_ = end_pt_;

    const size_t max_target_samples =
        std::min<size_t>(100000, static_cast<size_t>(std::ceil((duration - progress_start) / t_step)) + 2);
    double t = progress_start;

    // 第五步：按照全局轨迹的时间先后顺序寻找局部目标。
    for (size_t sample = 0; sample < max_target_samples && t < duration; ++sample, t += t_step)
    {
      const Eigen::Vector3d pos_t = global_data.getPosition(t);
      if (!pos_t.allFinite())
      {
        RCLCPP_ERROR(node_->get_logger(), "Global trajectory returned a non-finite position at t=%.3f", t);
        return false;
      }

      // 注意：这里计算的是规划起点到候选点的三维欧氏直线距离，
      // 不是沿全局参考轨迹从当前位置向前累计的路径长度。
      const double dist = (pos_t - start_pt_).norm();
      if (!std::isfinite(dist))
      {
        RCLCPP_ERROR(node_->get_logger(), "Non-finite distance while selecting local target");
        return false;
      }

      // 如果刚开始搜索时，进度点已经在前视范围以外，说明保存的全局轨迹
      // 进度与当前规划起点不匹配。此时直接采用该进度点，避免继续错误扫描。
      if (sample == 0 && dist > planning_horizon_)
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Local target progress mismatch: distance=%.3f horizon=%.3f progress_time=%.3f",
                     dist, planning_horizon_, global_data.last_progress_time_);
        local_target_pt_ = pos_t;
        target_t = t;
        global_data.last_progress_time_ = t;
        break;
      }

      // 记录与当前规划起点最近的全局轨迹时刻，作为下一轮搜索进度的参考。
      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      // 选择按时间向后搜索时，第一个直线距离达到前视距离的轨迹点。
      if (dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        global_data.last_progress_time_ = dist_min_t;
        break;
      }
    }

    // 第六步：确认初步选出的局部目标及其轨迹时刻有效。
    if (!local_target_pt_.allFinite() || !std::isfinite(target_t))
    {
      RCLCPP_ERROR(node_->get_logger(), "Selected local target is not finite");
      return false;
    }

    // 根据当前位置到候选目标的方向估算机身朝向，并使用膨胀栅格检查
    // 机器狗前后双圆柱模型在该目标位置是否会发生碰撞。
    auto target_occupancy = [&](const Eigen::Vector3d &pt) {
      if (!pt.allFinite())
        return -1;
      const double yaw = estimateYawFromSegment(odom_pos_, pt);
      if (!std::isfinite(yaw))
        return -1;
      return planner_manager_->grid_map_->getInflateOccupancy(pt, yaw);
    };

    // 第七步：如果初步目标被占据，则沿全局参考轨迹在目标前后逐步搜索安全点。
    if (target_occupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;
      const size_t max_adjust_samples =
          std::min<size_t>(100000, static_cast<size_t>(std::ceil(duration / t_step)) + 2);

      for (size_t sample = 0; sample < max_adjust_samples; ++sample)
      {
        const double dt = sample * t_step;

        // 优先检查原目标之后的轨迹点，尽量维持向终点前进。
        const double t_forward = target_t + dt;
        if (t_forward <= duration)
        {
          const Eigen::Vector3d pt = global_data.getPosition(t_forward);
          if (!pt.allFinite())
          {
            RCLCPP_ERROR(node_->get_logger(), "Global trajectory returned a non-finite forward target");
            return false;
          }
          if (target_occupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        // 前方没有安全点时，再检查原目标之前、且不早于最近进度点的位置。
        const double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, dist_min_t))
        {
          const Eigen::Vector3d pt = global_data.getPosition(t_backward);
          if (!pt.allFinite())
          {
            RCLCPP_ERROR(node_->get_logger(), "Global trajectory returned a non-finite backward target");
            return false;
          }
          if (target_occupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (!found_free_target)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target is in collision and no nearby free target was found");
        return false;
      }

      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Local target was adjusted to a nearby collision-free point");
      target_t = adjusted_t;
    }

    // 第八步：再次检查经过碰撞调整后的最终局部目标。
    if (!local_target_pt_.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Adjusted local target is not finite");
      return false;
    }

    // 第九步：使用 v²/(2a) 计算理论制动距离。
    // 局部目标接近全局终点时要求以零速度到达；否则沿用全局参考轨迹在目标时刻的速度。
    const double braking_distance = max_vel * max_vel / (2.0 * max_acc);
    if ((end_pt_ - local_target_pt_).norm() < braking_distance)
      local_target_vel_ = Eigen::Vector3d::Zero();
    else
      local_target_vel_ = global_data.getVelocity(target_t);

    if (!local_target_vel_.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Local target velocity is not finite");
      return false;
    }

    // 局部目标点和目标速度均已准备完毕，可继续生成局部B样条轨迹。
    return true;
  }

} // namespace codegroup_scanplanner
