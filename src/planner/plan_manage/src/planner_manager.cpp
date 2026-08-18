// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <thread>
#include <utility>

namespace codegroup_scanplanner
{
  namespace
  {
    constexpr int kMaxSamplingAttempts = 30;
    constexpr int kMaxRegenerationAttempts = 3;
    // 最终曲线到有序guide的硬偏差检查按不超过1cm的曲线弧长间隔采样。
    // A*规划包络额外覆盖这1cm，使离散验收可以推出连续曲线也位于包络内。
    constexpr double kMaximumGuideValidationCurveStep = 0.01;

    bool allPointsFinite(const std::vector<Eigen::Vector3d> &points)
    {
      return std::all_of(points.begin(), points.end(), [](const Eigen::Vector3d &point) {
        return point.allFinite();
      });
    }

    // 将整条B样条的时间轴绕有效起始时刻统一放大。与旧的lengthenTime()
    // 只调整中间节点不同，这里连两端节点也按同一比例缩放，因此空间曲线
    // 完全不变，而整条轨迹（包括起点和终点附近）的速度按1/ratio下降、
    // 加速度按1/ratio²下降。
    bool uniformlyScaleBsplineTime(UniformBspline &trajectory,
                                   const double ratio)
    {
      if (!std::isfinite(ratio) || ratio < 1.0)
        return false;
      if (ratio <= 1.0 + 1e-9)
        return true;

      double start_time = 0.0;
      double end_time = 0.0;
      if (!trajectory.getTimeSpan(start_time, end_time) ||
          !std::isfinite(start_time) || !std::isfinite(end_time) ||
          end_time <= start_time)
      {
        return false;
      }

      Eigen::VectorXd knots = trajectory.getKnot();
      if (!knots.allFinite())
        return false;
      for (Eigen::Index index = 0; index < knots.size(); ++index)
        knots(index) = start_time + ratio * (knots(index) - start_time);
      if (!knots.allFinite())
        return false;

      trajectory.setKnot(knots);
      return true;
    }

    struct OrderedGuideProjection
    {
      std::size_t segment_index{0};
      double guide_path_s{0.0};
      double global_path_s{0.0};
      double lateral_distance{0.0};
    };

    // 将一串已经按执行顺序排列的曲线采样点，只投影到有序guide的邻近前方。
    // guide允许向前推进的弧长由曲线自身实际走过的距离提供，不能因为U形另一边
    // 或交叉支路在空间上更近就一次跳到很远的未来段。
    bool projectCurveOntoOrderedGuide(
        const std::vector<Eigen::Vector3d> &curve_points,
        const std::vector<LocalReferenceSample> &guide,
        double max_guide_progress_ratio, double forward_slack,
        double max_lateral_distance,
        std::vector<OrderedGuideProjection> *projections)
    {
      if (!projections)
        return false;
      projections->clear();
      if (curve_points.size() < 2 || guide.size() < 2 ||
          !std::isfinite(max_guide_progress_ratio) ||
          max_guide_progress_ratio < 1.0 || !std::isfinite(forward_slack) ||
          forward_slack < 0.0 || !std::isfinite(max_lateral_distance) ||
          max_lateral_distance <= 0.0)
      {
        return false;
      }

      std::vector<double> guide_arc(guide.size(), 0.0);
      for (std::size_t index = 0; index < guide.size(); ++index)
      {
        if (!guide[index].position.allFinite() ||
            !std::isfinite(guide[index].global_path_s) ||
            (index > 0 && guide[index].global_path_s + 1e-6 <
                              guide[index - 1].global_path_s))
        {
          return false;
        }
        if (index > 0)
        {
          const double length =
              (guide[index].position - guide[index - 1].position).norm();
          if (!std::isfinite(length) || length <= 1e-9)
            return false;
          guide_arc[index] = guide_arc[index - 1] + length;
        }
      }
      if (guide_arc.back() <= 1e-9)
        return false;

      projections->reserve(curve_points.size());
      double last_guide_path_s = 0.0;
      double last_global_path_s = guide.front().global_path_s;
      double unconsumed_curve_distance = 0.0;
      // forward_slack是整条映射共享的一次性误差预算，不能在每个采样点
      // 都重新赠送一次；否则120个采样点、0.1m slack会凭空允许跳过12m。
      double remaining_forward_slack = forward_slack;
      Eigen::Vector3d previous_curve_point = curve_points.front();
      if (!previous_curve_point.allFinite())
        return false;

      for (std::size_t curve_index = 0; curve_index < curve_points.size();
           ++curve_index)
      {
        const Eigen::Vector3d &curve_point = curve_points[curve_index];
        if (!curve_point.allFinite())
          return false;
        if (curve_index > 0)
        {
          const double delta = (curve_point - previous_curve_point).norm();
          if (!std::isfinite(delta))
            return false;
          unconsumed_curve_distance += delta;
        }
        previous_curve_point = curve_point;

        const double maximum_forward_guide_s = std::min(
            guide_arc.back(), last_guide_path_s + remaining_forward_slack +
                                  max_guide_progress_ratio *
                                      unconsumed_curve_distance);
        const double minimum_guide_s = last_guide_path_s;

        OrderedGuideProjection best;
        bool found = false;
        double best_score = std::numeric_limits<double>::infinity();
        for (std::size_t segment = 0; segment + 1 < guide.size(); ++segment)
        {
          if (guide_arc[segment + 1] < minimum_guide_s - 1e-9 ||
              guide_arc[segment] > maximum_forward_guide_s + 1e-9)
            continue;

          const Eigen::Vector3d a = guide[segment].position;
          const Eigen::Vector3d delta = guide[segment + 1].position - a;
          const double length_squared = delta.squaredNorm();
          if (length_squared <= 1e-12)
            continue;
          const double ratio = std::clamp(
              (curve_point - a).dot(delta) / length_squared, 0.0, 1.0);
          const double candidate_guide_s =
              guide_arc[segment] + ratio * std::sqrt(length_squared);
          if (candidate_guide_s < minimum_guide_s - 1e-9 ||
              candidate_guide_s > maximum_forward_guide_s + 1e-9)
            continue;
          const double candidate_global_s =
              guide[segment].global_path_s +
              ratio * (guide[segment + 1].global_path_s -
                       guide[segment].global_path_s);
          if (candidate_global_s + 1e-6 < last_global_path_s)
            continue;
          const double distance = (curve_point - (a + ratio * delta)).norm();
          if (!std::isfinite(distance) || distance > max_lateral_distance)
            continue;
          const double score = distance +
                               0.01 * std::abs(candidate_guide_s -
                                               last_guide_path_s);
          if (score < best_score)
          {
            best_score = score;
            best.segment_index = segment;
            best.guide_path_s = candidate_guide_s;
            best.global_path_s = candidate_global_s;
            best.lateral_distance = distance;
            found = true;
          }
        }
        if (!found)
          return false;

        const double guide_advance =
            std::max(0.0, best.guide_path_s - last_guide_path_s);
        if (guide_advance > remaining_forward_slack +
                                max_guide_progress_ratio *
                                    unconsumed_curve_distance +
                                1e-6)
        {
          return false;
        }
        const double slack_consumed =
            std::min(guide_advance, remaining_forward_slack);
        remaining_forward_slack -= slack_consumed;
        const double motion_funded_guide_advance =
            guide_advance - slack_consumed;
        if (motion_funded_guide_advance > 0.0)
        {
          unconsumed_curve_distance = std::max(
              0.0, unconsumed_curve_distance -
                       motion_funded_guide_advance /
                           max_guide_progress_ratio);
        }
        last_guide_path_s = std::max(last_guide_path_s, best.guide_path_s);
        last_global_path_s = std::max(last_global_path_s, best.global_path_s);
        best.guide_path_s = last_guide_path_s;
        best.global_path_s = last_global_path_s;
        projections->push_back(best);
      }

      const double endpoint_tolerance =
          std::max(0.02, 0.5 * forward_slack);
      const double required_end_global_s =
          guide.back().global_path_s - endpoint_tolerance;
      return !projections->empty() &&
             projections->front().global_path_s <=
                 guide.front().global_path_s + endpoint_tolerance &&
             projections->back().global_path_s + 1e-6 >=
                 required_end_global_s;
    }

    struct OrderedReferenceDeviationEvaluation
    {
      bool valid{false};
      double maximum_deviation{std::numeric_limits<double>::infinity()};
      double worst_global_path_s{0.0};
    };

    OrderedReferenceDeviationEvaluation evaluateOrderedReferenceDeviation(
        UniformBspline position_traj,
        const std::vector<LocalReferenceSample> &reference_samples,
        const double minimum_global_path_s,
        const double max_guide_progress_ratio,
        const double forward_slack)
    {
      OrderedReferenceDeviationEvaluation evaluation;
      if (reference_samples.size() < 2 ||
          !std::isfinite(minimum_global_path_s))
        return evaluation;
      const double duration = position_traj.getTimeSum();
      if (!std::isfinite(duration) || duration <= 0.0)
        return evaluation;

      UniformBspline velocity_traj = position_traj.getDerivative();
      const Eigen::MatrixXd velocity_control_points =
          velocity_traj.getControlPoint();
      if (velocity_control_points.rows() != 3 ||
          velocity_control_points.cols() == 0 ||
          !velocity_control_points.allFinite())
        return evaluation;

      double maximum_speed_bound = 0.0;
      for (Eigen::Index column = 0;
           column < velocity_control_points.cols(); ++column)
      {
        maximum_speed_bound = std::max(
            maximum_speed_bound,
            velocity_control_points.col(column).norm());
      }
      const double speed_based_sample_count = std::ceil(
          duration * maximum_speed_bound /
          kMaximumGuideValidationCurveStep);
      constexpr double kMaximumSampleCount = 200000.0;
      if (!std::isfinite(speed_based_sample_count) ||
          speed_based_sample_count > kMaximumSampleCount)
        return evaluation;

      const std::size_t sample_count = std::max<std::size_t>(
          {120, reference_samples.size() * 6,
           static_cast<std::size_t>(
               std::max(1.0, speed_based_sample_count))});
      std::vector<Eigen::Vector3d> curve_points;
      curve_points.reserve(sample_count + 1);
      for (std::size_t sample_index = 0; sample_index <= sample_count;
           ++sample_index)
      {
        const double ratio =
            static_cast<double>(sample_index) / sample_count;
        const Eigen::Vector3d position =
            position_traj.evaluateDeBoorT(duration * ratio);
        if (!position.allFinite())
          return evaluation;
        curve_points.push_back(position);
      }

      std::vector<OrderedGuideProjection> projections;
      if (!projectCurveOntoOrderedGuide(
              curve_points, reference_samples, max_guide_progress_ratio,
              forward_slack, std::numeric_limits<double>::max() / 4.0,
              &projections))
        return evaluation;

      evaluation.maximum_deviation = 0.0;
      evaluation.worst_global_path_s = minimum_global_path_s;
      for (const auto &projection : projections)
      {
        // A到C属于有意设计的合流段，其相对原路径偏移不能被当成直通
        // 参考拟合误差。只约束C之后恢复原全局路径的参考跟随段。
        if (projection.global_path_s <= minimum_global_path_s + 1e-6)
          continue;
        if (projection.lateral_distance > evaluation.maximum_deviation)
        {
          evaluation.maximum_deviation = projection.lateral_distance;
          evaluation.worst_global_path_s = projection.global_path_s;
        }
      }
      evaluation.valid = std::isfinite(evaluation.maximum_deviation) &&
                         std::isfinite(evaluation.worst_global_path_s);
      return evaluation;
    }

    void applyLinearZReference(std::vector<Eigen::Vector3d> &points, const double start_z, const double target_z)
    {
      if (points.empty())
        return;

      if (points.size() == 1)
      {
        points.front()(2) = start_z;
        return;
      }

      std::vector<double> accumulated_xy_length(points.size(), 0.0);
      for (size_t i = 1; i < points.size(); ++i)
      {
        accumulated_xy_length[i] = accumulated_xy_length[i - 1] +
                                   (points[i].head<2>() - points[i - 1].head<2>()).norm();
      }

      const double total_xy_length = accumulated_xy_length.back();
      for (size_t i = 0; i < points.size(); ++i)
      {
        const double ratio = total_xy_length > 1e-6
                                 ? accumulated_xy_length[i] / total_xy_length
                                 : static_cast<double>(i) / static_cast<double>(points.size() - 1);
        points[i](2) = start_z + ratio * (target_z - start_z);
      }

      points.front()(2) = start_z;
      points.back()(2) = target_z;
    }
  } // namespace

  // SECTION interfaces for setup and query

  bool class2_scanplanner_manager::projectCurveOntoOrderedGuideForTest(
      const std::vector<Eigen::Vector3d> &curve_points,
      const std::vector<LocalReferenceSample> &guide,
      const double max_guide_progress_ratio, const double forward_slack,
      const double max_lateral_distance,
      std::vector<LocalPathProgressSample> *projections)
  {
    if (!projections)
      return false;
    projections->clear();

    std::vector<OrderedGuideProjection> ordered_projections;
    const bool result = projectCurveOntoOrderedGuide(
        curve_points, guide, max_guide_progress_ratio, forward_slack,
        max_lateral_distance, &ordered_projections);
    projections->reserve(ordered_projections.size());
    for (const auto &projection : ordered_projections)
    {
      projections->push_back(
          {Eigen::Vector3d::Zero(), projection.guide_path_s,
           projection.global_path_s});
    }
    return result;
  }

  Eigen::Vector3d
  class2_scanplanner_manager::alignTerminalVelocityWithReference(
      const Eigen::Vector3d &requested_velocity,
      const std::vector<LocalReferenceSample> &reference_samples)
  {
    if (!requested_velocity.allFinite() || reference_samples.size() < 2)
      return Eigen::Vector3d::Constant(
          std::numeric_limits<double>::quiet_NaN());

    const double requested_speed = requested_velocity.norm();
    if (!std::isfinite(requested_speed))
      return Eigen::Vector3d::Constant(
          std::numeric_limits<double>::quiet_NaN());
    if (requested_speed <= 1e-9)
      return Eigen::Vector3d::Zero();

    // 从终点反向寻找最后一个非退化空间段。global_path_s可能在当前位置
    // 接入点处重复，但终点附近只要存在有效段，就可定义本轮轨迹的左导数。
    for (std::size_t upper = reference_samples.size() - 1; upper > 0;
         --upper)
    {
      const Eigen::Vector3d delta =
          reference_samples[upper].position -
          reference_samples[upper - 1].position;
      const double length = delta.norm();
      if (!std::isfinite(length))
        return Eigen::Vector3d::Constant(
            std::numeric_limits<double>::quiet_NaN());
      if (length > 1e-9)
        return requested_speed * delta / length;
    }

    return Eigen::Vector3d::Constant(
        std::numeric_limits<double>::quiet_NaN());
  }

  class2_scanplanner_manager::class2_scanplanner_manager() {}

  class2_scanplanner_manager::~class2_scanplanner_manager() { std::cout << "des manager" << std::endl; }

  void class2_scanplanner_manager::initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis)
  {
    node_ = node;
    /* read algorithm parameters */
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<double>(name, default_value);
      return node->get_parameter(name).as_double();
    };
    const auto get_bool = [node](const std::string &name, bool default_value) {
      if (!node->has_parameter(name))
        node->declare_parameter<bool>(name, default_value);
      return node->get_parameter(name).as_bool();
    };
    pp_.max_vel_ = get_double("manager.max_vel", -1.0);
    pp_.max_acc_ = get_double("manager.max_acc", -1.0);
    pp_.max_jerk_ = get_double("manager.max_jerk", -1.0);
    pp_.vel_tolerance_ = get_double("optimization.vel_tolerance", 1.0);
    pp_.acc_tolerance_ = get_double("optimization.acc_tolerance", 1.0);
    pp_.feasibility_tolerance_ = get_double("manager.feasibility_tolerance", 0.0);
    pp_.ctrl_pt_dist = get_double("manager.control_points_distance", -1.0);
    pp_.planning_horizon_ = get_double("manager.planning_horizon", 5.0);
    pp_.global_path_resample_spacing_ = get_double("global_path.resampled_point_distance", 0.20);
    pp_.max_reference_path_deviation_ =
        get_double("direct_corridor.max_reference_path_deviation", 0.30);
    pp_.max_avoidance_guide_deviation_ =
        get_double("avoidance.max_composite_guide_deviation", 0.15);
    pp_.use_exact_composite_guide_ =
        get_bool("avoidance.use_exact_composite_guide", false);
    pp_.mapping_max_guide_progress_ratio_ =
        get_double("global_path.mapping_max_guide_progress_ratio", 1.5);
    pp_.mapping_forward_slack_ =
        get_double("global_path.mapping_forward_slack", 0.10);
    pp_.mapping_max_lateral_distance_ =
        get_double("global_path.mapping_max_lateral_distance", 1.0);
    pp_.a_star_time_limit_ =
        get_double("avoidance.a_star_time_limit", 0.50);
    pp_.a_star_search_resolution_ =
        get_double("avoidance.a_star_search_resolution", 0.10);

    if (!std::isfinite(pp_.global_path_resample_spacing_) ||
        pp_.global_path_resample_spacing_ <= 1e-6)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Invalid global_path.resampled_point_distance; using 0.20 m");
      pp_.global_path_resample_spacing_ = 0.20;
    }
    if (!std::isfinite(pp_.max_reference_path_deviation_) ||
        pp_.max_reference_path_deviation_ <= 0.0)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Invalid direct_corridor.max_reference_path_deviation; using 0.30 m");
      pp_.max_reference_path_deviation_ = 0.30;
    }
    if (!std::isfinite(pp_.max_avoidance_guide_deviation_) ||
        pp_.max_avoidance_guide_deviation_ <= 0.0)
    {
      RCLCPP_WARN(
          node_->get_logger(),
          "Invalid avoidance.max_composite_guide_deviation; using 0.15 m");
      pp_.max_avoidance_guide_deviation_ = 0.15;
    }
    if (!std::isfinite(pp_.mapping_max_guide_progress_ratio_) ||
        pp_.mapping_max_guide_progress_ratio_ < 1.0)
      pp_.mapping_max_guide_progress_ratio_ = 1.5;
    if (!std::isfinite(pp_.mapping_forward_slack_) ||
        pp_.mapping_forward_slack_ < 0.0)
      pp_.mapping_forward_slack_ = 0.10;
    if (!std::isfinite(pp_.mapping_max_lateral_distance_) ||
        pp_.mapping_max_lateral_distance_ <= 0.0)
      pp_.mapping_max_lateral_distance_ = 1.0;
    if (!std::isfinite(pp_.a_star_time_limit_) ||
        pp_.a_star_time_limit_ <= 0.0)
      pp_.a_star_time_limit_ = 0.50;
    if (!std::isfinite(pp_.a_star_search_resolution_) ||
        pp_.a_star_search_resolution_ <= 1e-6)
      pp_.a_star_search_resolution_ = 0.10;

    local_data_.traj_id_ = 0;
    grid_map_.reset(new class4_GridMap3D);
    grid_map_->initMap(node_);

    bspline_optimizer_rebound_.reset(new BsplineOptimizer);
    bspline_optimizer_rebound_->setParam(node_);
    bspline_optimizer_rebound_->setEnvironment(grid_map_);
    bspline_optimizer_rebound_->a_star_.reset(new AStar);
    bspline_optimizer_rebound_->a_star_->setSearchTimeLimit(
        pp_.a_star_time_limit_);
    bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    visualization_ = vis;
  }

  // !SECTION

  // SECTION rebond replanning

  bool class2_scanplanner_manager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit,
                                        bool flag_randomPolyTraj, bool enforce_exact_start_boundary)
  {

    bspline_optimizer_rebound_->setAvoidanceCostMultipliers(1.0, 1.0);
    bspline_optimizer_rebound_->setForcedCollisionIntervalsWithAnchors({});
    bspline_optimizer_rebound_->setForcedCurvePointConstraints({});
    bspline_optimizer_rebound_->setOptimizeAllReboundControlPoints(false);
    if (bspline_optimizer_rebound_->a_star_)
      bspline_optimizer_rebound_->a_star_->clearDirectCorridorConstraint();

    // 手动目标/目标列表模式没有“完整有序全局参考段”。每次进入旧接口时都
    // 主动清空，避免复用同一个优化器对象时残留上一次模式3的参考约束。
    bspline_optimizer_rebound_->setOrderedReferencePoints({});

    if (!start_pt.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
        !local_target_pt.allFinite() || !local_target_vel.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Rejecting replan request containing a non-finite state or target");
      continuous_failures_count_++;
      return false;
    }
    if (!std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0 ||
        !std::isfinite(pp_.max_acc_) || pp_.max_acc_ <= 0.0 ||
        !std::isfinite(pp_.ctrl_pt_dist) || pp_.ctrl_pt_dist <= 0.0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid planner limits: max_vel=%.3f max_acc=%.3f ctrl_pt_dist=%.3f",
                   pp_.max_vel_, pp_.max_acc_, pp_.ctrl_pt_dist);
      continuous_failures_count_++;
      return false;
    }

    std::cout << std::endl;
    cout.precision(3);
    cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
         << endl;

    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      cout << "Close to goal" << endl;
      continuous_failures_count_++;
      return false;
    }

    auto t_start = std::chrono::steady_clock::now();
    double t_init = 0.0, t_opt = 0.0, t_refine = 0.0;

    /*** STEP 1: INIT ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    if (!std::isfinite(ts) || ts <= 1e-6)
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid initial trajectory sampling interval: %.6f", ts);
      continuous_failures_count_++;
      return false;
    }
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    int regeneration_attempts = 0;
    do
    {
      if (++regeneration_attempts > kMaxRegenerationAttempts)
      {
        RCLCPP_ERROR(node_->get_logger(), "Initial trajectory regeneration exceeded %d attempts",
                     kMaxRegenerationAttempts);
        continuous_failures_count_++;
        return false;
      }
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Generate an initial path from a polynomial trajectory.
      {
        flag_first_call = false;
        flag_force_polynomial = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;
        if (!std::isfinite(dist) || !std::isfinite(time) || time <= 1e-6)
        {
          RCLCPP_ERROR(node_->get_logger(), "Invalid polynomial initialization: distance=%.6f time=%.6f", dist, time);
          continuous_failures_count_++;
          return false;
        }

        const Eigen::Vector3d lateral = (start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1));
        if (!flag_randomPolyTraj || lateral.squaredNorm() < 1e-10)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizon_dir = lateral.normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizon_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizon_dir * 0.8 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minJerkTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t = 0.0;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        int sampling_attempts = 0;
        do
        {
          if (++sampling_attempts > kMaxSamplingAttempts)
          {
            RCLCPP_ERROR(node_->get_logger(), "Polynomial sampling exceeded %d attempts", kMaxSamplingAttempts);
            continuous_failures_count_++;
            return false;
          }
          ts /= 1.5;
          if (!std::isfinite(ts) || ts <= 1e-6)
          {
            RCLCPP_ERROR(node_->get_logger(), "Polynomial sampling interval became invalid: %.9f", ts);
            continuous_failures_count_++;
            return false;
          }
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          if (!last_pt.allFinite())
          {
            RCLCPP_ERROR(node_->get_logger(), "Polynomial trajectory starts with a non-finite point");
            continuous_failures_count_++;
            return false;
          }
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if (!pt.allFinite())
            {
              RCLCPP_ERROR(node_->get_logger(), "Polynomial trajectory returned a non-finite point at t=%.6f", t);
              continuous_failures_count_++;
              return false;
            }
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        const Eigen::Vector3d initial_vel = gl_traj.evaluateVel(0);
        const Eigen::Vector3d initial_acc = gl_traj.evaluateAcc(0);
        const Eigen::Vector3d final_acc = gl_traj.evaluateAcc(t);
        if (!initial_vel.allFinite() || !initial_acc.allFinite() || !final_acc.allFinite())
        {
          RCLCPP_ERROR(node_->get_logger(), "Polynomial trajectory derivatives are not finite");
          continuous_failures_count_++;
          return false;
        }
        start_end_derivatives.push_back(initial_vel);
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(initial_acc);
        start_end_derivatives.push_back(final_acc);
      }
      else // Initial path generated from previous trajectory.
      {

        double t;
        double t_cur = (node_->now() - local_data_.start_time_).seconds();
        if (!std::isfinite(t_cur) || !std::isfinite(local_data_.duration_) || local_data_.duration_ < 0.0)
        {
          RCLCPP_ERROR(node_->get_logger(), "Invalid previous trajectory time state");
          continuous_failures_count_++;
          return false;
        }

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          const Eigen::Vector3d point = local_data_.position_traj_.evaluateDeBoorT(t);
          if (!point.allFinite())
          {
            RCLCPP_ERROR(node_->get_logger(), "Previous trajectory returned a non-finite point at t=%.6f", t);
            continuous_failures_count_++;
            return false;
          }
          segment_point.push_back(point);
          if (t > t_cur)
          {
            const double segment_length = (segment_point.back() - segment_point[segment_point.size() - 2]).norm();
            if (!std::isfinite(segment_length))
            {
              RCLCPP_ERROR(node_->get_logger(), "Previous trajectory has a non-finite arc length");
              continuous_failures_count_++;
              return false;
            }
            pseudo_arc_length.push_back(segment_length + pseudo_arc_length.back());
          }
        }
        t -= ts;

        if (segment_point.empty() || pseudo_arc_length.size() != segment_point.size())
        {
          RCLCPP_ERROR(node_->get_logger(), "Previous trajectory did not provide enough samples for replanning");
          continuous_failures_count_++;
          return false;
        }

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (!std::isfinite(poly_time))
        {
          RCLCPP_ERROR(node_->get_logger(), "Previous trajectory produced a non-finite connection time");
          continuous_failures_count_++;
          return false;
        }
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            if (!pseudo_arc_length.empty())
            {
              segment_point.push_back(gl_traj.evaluate(t));
              if (!segment_point.back().allFinite())
              {
                RCLCPP_ERROR(node_->get_logger(), "Connection trajectory returned a non-finite point");
                continuous_failures_count_++;
                return false;
              }
              const double segment_length = (segment_point.back() - segment_point[segment_point.size() - 2]).norm();
              if (!std::isfinite(segment_length))
              {
                RCLCPP_ERROR(node_->get_logger(), "Connection trajectory has a non-finite arc length");
                continuous_failures_count_++;
                return false;
              }
              pseudo_arc_length.push_back(segment_length + pseudo_arc_length.back());
            }
            else
            {
              RCLCPP_ERROR(node_->get_logger(), "pseudo_arc_length is empty; aborting replan");
              continuous_failures_count_++;
              return false;
            }
          }
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        int sampling_attempts = 0;
        do
        {
          if (++sampling_attempts > kMaxSamplingAttempts)
          {
            RCLCPP_ERROR(node_->get_logger(), "Previous trajectory resampling exceeded %d attempts",
                         kMaxSamplingAttempts);
            continuous_failures_count_++;
            return false;
          }
          cps_dist /= 1.5;
          if (!std::isfinite(cps_dist) || cps_dist <= 1e-6)
          {
            RCLCPP_ERROR(node_->get_logger(), "Previous trajectory sampling distance became invalid: %.9f", cps_dist);
            continuous_failures_count_++;
            return false;
          }
          point_set.clear();
          sample_length = 0;
          id = 0;
          while (id + 1 < pseudo_arc_length.size() && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              const double denominator = pseudo_arc_length[id + 1] - pseudo_arc_length[id];
              if (denominator <= 1e-9)
              {
                ++id;
                continue;
              }
              point_set.push_back((sample_length - pseudo_arc_length[id]) / denominator * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / denominator * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help

        const Eigen::Vector3d initial_vel = local_data_.velocity_traj_.evaluateDeBoorT(t_cur);
        const Eigen::Vector3d initial_acc = local_data_.acceleration_traj_.evaluateDeBoorT(t_cur);
        if (!initial_vel.allFinite() || !initial_acc.allFinite())
        {
          RCLCPP_ERROR(node_->get_logger(), "Previous trajectory derivatives are not finite");
          continuous_failures_count_++;
          return false;
        }
        start_end_derivatives.push_back(initial_vel);
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(initial_acc);
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizon_ / pp_.ctrl_pt_dist * 3) // The initial path is abnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    if (point_set.size() < 7 || !allPointsFinite(point_set) ||
        start_end_derivatives.size() != 4 || !allPointsFinite(start_end_derivatives) ||
        !std::isfinite(ts) || ts <= 1e-6)
    {
      RCLCPP_ERROR(node_->get_logger(), "Initial trajectory samples or derivatives are invalid");
      continuous_failures_count_++;
      return false;
    }

    applyLinearZReference(point_set, start_pt(2), local_target_pt(2));

    Eigen::MatrixXd ctrl_pts;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);
    if (!ctrl_pts.allFinite() || ctrl_pts.cols() < 4)
    {
      RCLCPP_ERROR(node_->get_logger(), "B-spline parameterization produced invalid control points");
      continuous_failures_count_++;
      return false;
    }

    if (enforce_exact_start_boundary)
    {
      // parameterizeToBspline通过超定方程最小二乘拟合路径点与边界导数，边界值
      // 可能存在小误差。对三次均匀B样条直接重建前三个控制点，使t=0处严格满足：
      // position=start_pt、velocity=start_vel、acceleration=start_acc。
      // 优化器从第order(=3)个控制点开始优化，因此这三个控制点随后保持固定。
      const double ts_squared = ts * ts;
      ctrl_pts.col(0) = start_pt - ts * start_vel + (ts_squared / 3.0) * start_acc;
      ctrl_pts.col(1) = start_pt - (ts_squared / 6.0) * start_acc;
      ctrl_pts.col(2) = start_pt + ts * start_vel + (ts_squared / 3.0) * start_acc;
      if (!ctrl_pts.leftCols(3).allFinite())
      {
        RCLCPP_ERROR(node_->get_logger(), "Exact B-spline start boundary produced invalid control points");
        continuous_failures_count_++;
        return false;
      }
    }

    // 保存优化前的ctrl_pts，待本次规划最终成功后与其他阶段一起发布，避免
    // 失败规划的中间点与上一次成功规划的最终点同时留在RViz中造成误解。
    const Eigen::MatrixXd initial_control_points = ctrl_pts;

    vector<vector<Eigen::Vector3d>> a_star_paths;
    a_star_paths = bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);
    if (!bspline_optimizer_rebound_->lastAStarSearchSucceeded())
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "A-star failed while initializing obstacle-avoidance control points");
      continuous_failures_count_++;
      return false;
    }

    t_init = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    static int vis_id = 0;
    visualization_->displayInitPathList(point_set, 0.2, 0);
    visualization_->displayAStarList(a_star_paths, vis_id);

    t_start = std::chrono::steady_clock::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    cout << "first_optimize_step_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success || !ctrl_pts.allFinite())
    {
      continuous_failures_count_++;
      return false;
    }

    // 第一阶段回弹优化结果：此时已经完成避障、平滑和动力学代价优化，
    // 但尚未进行后续可能触发的时间重分配与精细优化。
    const Eigen::MatrixXd rebound_control_points = ctrl_pts;

    t_opt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    t_start = std::chrono::steady_clock::now();

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    double ratio;
    bool flag_step_2_success = true;
    if (!pos.checkFeasibility(ratio, false))
    {
      cout << "Need to reallocate time." << endl;

      Eigen::MatrixXd optimal_control_points;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
      if (flag_step_2_success)
        pos = UniformBspline(optimal_control_points, 3, ts);
    }

    if (!flag_step_2_success || !checkDynamicFeasibility(pos))
    {
      printf("\033[34mThis refined trajectory is unsafe or dynamically infeasible. Skip publishing it.\n\033[0m");
      continuous_failures_count_++;
      return false;
    }

    // 三组控制点属于同一次成功规划，统一发布便于RViz逐阶段对比。
    visualization_->displayInitialControlPoints(initial_control_points, 0);
    visualization_->displayReboundControlPoints(rebound_control_points, 0);
    visualization_->displayOptimizedControlPoints(pos.getControlPoint(), 0);

    t_refine = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    // save planned results
    updateTrajInfo(pos, node_->now());

    cout << "total time:\033[42m" << (t_init + t_opt + t_refine)
         << "\033[0m,optimize:" << (t_init + t_opt) << ",refine:" << t_refine << endl;

    // success. YoY
    continuous_failures_count_ = 0;
    return true;
  }

  LocalTrajectoryPlanResult class2_scanplanner_manager::planLocalTrajectoryFromReference(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const Eigen::Vector3d &target_vel,
      const std::vector<LocalReferenceSample> &reference_samples,
      LocalPlanningBranch branch,
      const std::vector<ReferenceCollisionInterval> &collision_intervals,
      const class4_GridMap3D::DirectCorridorParams &corridor_parameters,
      const AvoidanceSmoothnessProfile &smoothness_profile,
      const double merge_end_global_s,
      const double maximum_merge_curvature,
      bool enforce_exact_start_boundary)
  {
    if (!start_pt.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
        !target_vel.allFinite() || reference_samples.size() < 2 ||
        !std::isfinite(pp_.ctrl_pt_dist) || pp_.ctrl_pt_dist <= 1e-6 ||
        !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 1e-6)
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid complete-reference local planning request");
      return false;
    }

    std::vector<LocalReferenceSample> ordered_reference = reference_samples;
    for (std::size_t index = 0; index < ordered_reference.size(); ++index)
    {
      if (!ordered_reference[index].position.allFinite() ||
          !ordered_reference[index].tangent.allFinite() ||
          !std::isfinite(ordered_reference[index].global_path_s) ||
          (index > 0 && ordered_reference[index].global_path_s + 1e-6 <
                            ordered_reference[index - 1].global_path_s))
      {
        RCLCPP_ERROR(node_->get_logger(), "Complete local reference contains invalid or unordered samples");
        return false;
      }
    }

    // 本轮B样条只包含当前位置到局部目标之间的参考段。因此它在终点处
    // 能满足的单侧切向，是最后一小段“进入终点”的方向。目标恰好落在
    // 折线拐点时，GlobalPathProgressData::tangentAtS()会返回拐点之后的
    // 下一段方向；直接把这个方向作为本轮终点速度，会让终点导数与本轮
    // 有序参考段互相矛盾，甚至导致有序投影失败并返回inf。
    const Eigen::Vector3d reference_terminal_velocity =
        alignTerminalVelocityWithReference(target_vel, ordered_reference);
    if (!reference_terminal_velocity.allFinite())
      return false;
    if (target_vel.norm() > 1e-6 &&
        (reference_terminal_velocity - target_vel).norm() > 1e-3)
    {
      RCLCPP_INFO(
          node_->get_logger(),
          "Local target lies on a reference corner; align terminal velocity with the incoming reference segment");
    }

    std::vector<ReferenceCollisionInterval> anchored_collision_intervals;
    std::vector<ForcedCollisionInterval> forced_collision_intervals;
    const double reference_start_s = ordered_reference.front().global_path_s;
    const double reference_end_s = ordered_reference.back().global_path_s;
    const double reference_s_span = reference_end_s - reference_start_s;
    if (!std::isfinite(reference_s_span) || reference_s_span <= 1e-6)
      return false;

    // 低丝滑度仍需给三次B样条在A*入口/出口附近的支撑过渡留出工程
    // 容差。0档虽然精确使用复合guide，但曲线在安全锚点两侧约3个控制点
    // 的支撑域内不可能瞬间从全局路径切到绕障折线；U形障碍场景实测该
    // 必要过渡约8.5cm，因此0档取10cm，其他档位至少5cm。该容差只检查
    // “是否贴参考线”，完整矩形走廊和双圆柱碰撞验收完全不放宽。
    const double minimum_reference_deviation =
        smoothness_profile.effective_level == 0 ? 0.12 : 0.05;
    const double effective_reference_deviation = std::max(
        minimum_reference_deviation,
        pp_.max_reference_path_deviation_ *
            (branch == LocalPlanningBranch::AVOID_OBSTACLE
                 ? smoothness_profile.deviation_multiplier
                 : 1.0));
    const double effective_guide_deviation =
        pp_.max_avoidance_guide_deviation_ *
        (branch == LocalPlanningBranch::AVOID_OBSTACLE
             ? smoothness_profile.deviation_multiplier
             : 1.0);
    // 6~9档允许最终B样条相对A*折线有更大的平滑偏移，但不能把这部分
    // “优化自由度”全部预先膨胀到A*搜索体积里；否则9档会把约1m宽的
    // 机器人包络塞进栅格搜索，在原本可通的环境中也找不到路径。A*只按
    // 基准guide容差预留空间，最终生成的真实B样条仍由完整扫掠碰撞检查
    // 逐点验收，因此这里不会放宽最终安全条件。
    const double a_star_envelope_deviation = std::min(
        effective_guide_deviation, pp_.max_avoidance_guide_deviation_);
    if (!std::isfinite(effective_reference_deviation) ||
        effective_reference_deviation <= 0.0 ||
        !std::isfinite(effective_guide_deviation) ||
        effective_guide_deviation <= 0.0)
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Invalid avoidance smoothness deviation multiplier");
      return false;
    }

    const auto reference_position_at_global_s =
        [&](double target_s, Eigen::Vector3d *position) {
          if (!position || !std::isfinite(target_s) ||
              target_s < reference_start_s - 1e-6 ||
              target_s > reference_end_s + 1e-6)
            return false;
          target_s = std::clamp(target_s, reference_start_s,
                                reference_end_s);
          for (std::size_t index = 1; index < ordered_reference.size();
               ++index)
          {
            const double lower_s =
                ordered_reference[index - 1].global_path_s;
            const double upper_s = ordered_reference[index].global_path_s;
            if (upper_s + 1e-9 < target_s ||
                upper_s <= lower_s + 1e-12)
              continue;
            const double ratio = std::clamp(
                (target_s - lower_s) / (upper_s - lower_s), 0.0, 1.0);
            *position = ordered_reference[index - 1].position +
                        ratio * (ordered_reference[index].position -
                                 ordered_reference[index - 1].position);
            return position->allFinite();
          }
          *position = ordered_reference.back().position;
          return position->allFinite() &&
                 std::abs(target_s - reference_end_s) <= 1e-6;
        };

    if (branch == LocalPlanningBranch::AVOID_OBSTACLE)
    {
      for (const auto &interval : collision_intervals)
      {
        if (!std::isfinite(interval.entry_global_path_s) ||
            !std::isfinite(interval.exit_global_path_s) ||
            interval.entry_global_path_s < reference_start_s - 1e-6 ||
            interval.exit_global_path_s > reference_end_s + 1e-6 ||
            interval.exit_global_path_s <=
                interval.entry_global_path_s + 1e-6 ||
            !interval.has_entry_anchor || !interval.has_exit_anchor ||
            !interval.entry_anchor.allFinite() ||
            !interval.exit_anchor.allFinite())
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Reject invalid or unanchored corridor collision interval [%.3f, %.3f] inside reference [%.3f, %.3f]",
                       interval.entry_global_path_s,
                       interval.exit_global_path_s, reference_start_s,
                       reference_end_s);
          return false;
        }

        ReferenceCollisionInterval adjusted_interval = interval;
        if (smoothness_profile.transition_extension > 1e-9)
        {
          adjusted_interval.entry_global_path_s = std::max(
              reference_start_s,
              interval.entry_global_path_s -
                  smoothness_profile.transition_extension);
          adjusted_interval.exit_global_path_s = std::min(
              reference_end_s,
              interval.exit_global_path_s +
                  smoothness_profile.transition_extension);
          if (!reference_position_at_global_s(
                  adjusted_interval.entry_global_path_s,
                  &adjusted_interval.entry_anchor) ||
              !reference_position_at_global_s(
                  adjusted_interval.exit_global_path_s,
                  &adjusted_interval.exit_anchor) ||
              adjusted_interval.exit_global_path_s <=
                  adjusted_interval.entry_global_path_s + 1e-6)
          {
            RCLCPP_ERROR(node_->get_logger(),
                         "Unable to extend avoidance transition anchors safely");
            return false;
          }
          adjusted_interval.has_entry_anchor = true;
          adjusted_interval.has_exit_anchor = true;
        }
        anchored_collision_intervals.push_back(adjusted_interval);
      }

      std::sort(
          anchored_collision_intervals.begin(),
          anchored_collision_intervals.end(),
          [](const ReferenceCollisionInterval &lhs,
             const ReferenceCollisionInterval &rhs) {
            if (lhs.entry_global_path_s != rhs.entry_global_path_s)
              return lhs.entry_global_path_s < rhs.entry_global_path_s;
            return lhs.exit_global_path_s < rhs.exit_global_path_s;
          });

      std::vector<ReferenceCollisionInterval> merged_intervals;
      for (const auto &interval : anchored_collision_intervals)
      {
        if (merged_intervals.empty() ||
            interval.entry_global_path_s >
                merged_intervals.back().exit_global_path_s + 1e-6)
        {
          merged_intervals.push_back(interval);
          continue;
        }

        auto &merged = merged_intervals.back();
        if (interval.exit_global_path_s >
            merged.exit_global_path_s + 1e-6)
        {
          merged.exit_global_path_s = interval.exit_global_path_s;
          merged.exit_anchor = interval.exit_anchor;
          merged.has_exit_anchor = interval.has_exit_anchor;
        }
        merged.blocked_samples.insert(merged.blocked_samples.end(),
                                       interval.blocked_samples.begin(),
                                       interval.blocked_samples.end());
      }
      anchored_collision_intervals = std::move(merged_intervals);

      if (!bspline_optimizer_rebound_->a_star_ || !grid_map_)
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "A-star and grid map are required to validate corridor anchors");
        return false;
      }
      auto &a_star = bspline_optimizer_rebound_->a_star_;
      a_star->setUnknownAsObstacle(corridor_parameters.unknown_is_obstacle);
      // A direct-corridor blocked sample records only the first raw voxel hit
      // in one rectangle.  Re-expanding that representative point loses the
      // rest of the cross-section and wrongly treats inflate-only robot-center
      // samples as raw obstacles.  Search candidates instead validate their
      // complete raw rectangular footprint against GridMap directly.
      a_star->clearVirtualCorridorObstacles();
      const double map_resolution = grid_map_->getResolution();
      a_star->setDirectCorridorConstraint(
          corridor_parameters,
          a_star_envelope_deviation + kMaximumGuideValidationCurveStep);

      // A*状态格可以比5cm体素地图更粗，以减少搜索节点；每条候选边仍由
      // AStar按GridMap分辨率密采样，最终B样条也继续使用原始地图复验。
      const double search_step =
          std::max(map_resolution, pp_.a_star_search_resolution_);
      if (!std::isfinite(search_step) || search_step <= 1e-9)
        return false;

      const auto reference_position_at_global_s =
          [&](double target_s, Eigen::Vector3d *position) {
            if (!position || !std::isfinite(target_s) ||
                target_s < reference_start_s - 1e-6 ||
                target_s > reference_end_s + 1e-6)
              return false;
            if (target_s <= reference_start_s + 1e-9)
            {
              *position = ordered_reference.front().position;
              return position->allFinite();
            }
            for (std::size_t index = 1; index < ordered_reference.size();
                 ++index)
            {
              const double lower_s =
                  ordered_reference[index - 1].global_path_s;
              const double upper_s = ordered_reference[index].global_path_s;
              if (upper_s + 1e-9 < target_s ||
                  upper_s <= lower_s + 1e-12)
                continue;
              const double ratio = std::clamp(
                  (target_s - lower_s) / (upper_s - lower_s), 0.0, 1.0);
              *position = ordered_reference[index - 1].position +
                          ratio * (ordered_reference[index].position -
                                   ordered_reference[index - 1].position);
              return position->allFinite();
            }
            *position = ordered_reference.back().position;
            return position->allFinite() &&
                   std::abs(target_s - reference_end_s) <= 1e-6;
          };

      // Corridor anchors are raw-safe center samples.  A-star additionally
      // applies the double-cylinder inflation, optional unknown-space policy,
      // endpoint grid quantization, and virtual corridor obstacles.  Move only
      // an unsafe side outward along global progress until the exact endpoint
      // pair is safe under that complete search occupancy semantics.
      const auto expand_to_safe_search_anchors =
          [&](ReferenceCollisionInterval *interval) {
            if (!interval)
              return false;
            const std::size_t iteration_limit = static_cast<std::size_t>(
                std::ceil(reference_s_span / search_step)) * 2U + 8U;
            for (std::size_t iteration = 0; iteration < iteration_limit;
                 ++iteration)
            {
              bool entry_safe = false;
              bool exit_safe = false;
              if (!a_star->checkSearchEndpointSafety(
                      search_step, interval->entry_anchor,
                      interval->exit_anchor, entry_safe, exit_safe))
                return false;
              if (entry_safe && exit_safe)
                return true;

              if (!entry_safe)
              {
                if (interval->entry_global_path_s <=
                    reference_start_s + 1e-9)
                  return false;
                interval->entry_global_path_s = std::max(
                    reference_start_s,
                    interval->entry_global_path_s - search_step);
                if (!reference_position_at_global_s(
                        interval->entry_global_path_s,
                        &interval->entry_anchor))
                  return false;
              }
              if (!exit_safe)
              {
                if (interval->exit_global_path_s >=
                    reference_end_s - 1e-9)
                  return false;
                interval->exit_global_path_s = std::min(
                    reference_end_s,
                    interval->exit_global_path_s + search_step);
                if (!reference_position_at_global_s(
                        interval->exit_global_path_s,
                        &interval->exit_anchor))
                  return false;
              }
            }
            return false;
          };

      // Expansion can make formerly separated blocked intervals overlap.  In
      // that case they represent one required avoidance segment; merge on true
      // global progress, retain the two outer anchors, then validate that new
      // endpoint pair again because its A-star yaw and quantization changed.
      for (std::size_t stabilization = 0;
           stabilization <= collision_intervals.size(); ++stabilization)
      {
        for (auto &interval : anchored_collision_intervals)
        {
          if (!expand_to_safe_search_anchors(&interval))
          {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Unable to expand corridor interval to A-star-safe anchors inside [%.3f, %.3f]",
                reference_start_s, reference_end_s);
            return false;
          }
        }

        std::vector<ReferenceCollisionInterval> expanded_merged;
        bool merged_any = false;
        for (const auto &interval : anchored_collision_intervals)
        {
          if (expanded_merged.empty() ||
              interval.entry_global_path_s >
                  expanded_merged.back().exit_global_path_s + 1e-6)
          {
            expanded_merged.push_back(interval);
            continue;
          }
          merged_any = true;
          auto &merged = expanded_merged.back();
          if (interval.exit_global_path_s >
              merged.exit_global_path_s + 1e-6)
          {
            merged.exit_global_path_s = interval.exit_global_path_s;
            merged.exit_anchor = interval.exit_anchor;
            merged.has_exit_anchor = interval.has_exit_anchor;
          }
          merged.blocked_samples.insert(merged.blocked_samples.end(),
                                         interval.blocked_samples.begin(),
                                         interval.blocked_samples.end());
        }
        anchored_collision_intervals = std::move(expanded_merged);
        if (!merged_any)
          break;
        if (stabilization == collision_intervals.size())
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Corridor interval anchor expansion did not stabilize");
          return false;
        }
      }
    }

    std::vector<Eigen::Vector3d> guide_vertices;
    std::vector<double> guide_vertex_global_s;
    guide_vertices.reserve(ordered_reference.size());
    guide_vertex_global_s.reserve(ordered_reference.size());
    for (const auto &sample : ordered_reference)
    {
      if (guide_vertices.empty() ||
          (sample.position - guide_vertices.back()).norm() > 1e-6)
      {
        guide_vertices.push_back(sample.position);
        guide_vertex_global_s.push_back(sample.global_path_s);
      }
    }
    if (guide_vertices.size() < 2)
      return false;

    double guide_length = 0.0;
    for (std::size_t index = 1; index < guide_vertices.size(); ++index)
      guide_length += (guide_vertices[index] - guide_vertices[index - 1]).norm();
    if (!std::isfinite(guide_length) || guide_length <= 0.2)
      return false;

    const double spatial_spacing =
        std::min(pp_.ctrl_pt_dist, guide_length / 8.0);
    std::vector<Eigen::Vector3d> local_reference_path_sample_points;
    std::vector<double> local_reference_path_sample_global_s;
    local_reference_path_sample_points.push_back(guide_vertices.front());
    local_reference_path_sample_global_s.push_back(
        guide_vertex_global_s.front());
    for (std::size_t index = 1; index < guide_vertices.size(); ++index)
    {
      const Eigen::Vector3d delta = guide_vertices[index] - guide_vertices[index - 1];
      const double length = delta.norm();
      const int segment_count = std::max(1, static_cast<int>(std::ceil(length / spatial_spacing)));
      for (int segment = 1; segment <= segment_count; ++segment)
      {
        const double ratio =
            static_cast<double>(segment) / segment_count;
        local_reference_path_sample_points.push_back(
            guide_vertices[index - 1] +
            ratio * delta);
        local_reference_path_sample_global_s.push_back(
            guide_vertex_global_s[index - 1] +
            ratio * (guide_vertex_global_s[index] -
                     guide_vertex_global_s[index - 1]));
      }
    }
    if (local_reference_path_sample_points.size() < 7 ||
        local_reference_path_sample_global_s.size() !=
            local_reference_path_sample_points.size() ||
        !allPointsFinite(local_reference_path_sample_points))
    {
      RCLCPP_ERROR(node_->get_logger(), "Complete reference did not produce enough finite B-spline samples");
      return false;
    }

    if (branch == LocalPlanningBranch::AVOID_OBSTACLE)
    {
      // 控制点索引近似按本轮参考样本的物理弧长均匀分布。当前位置若不在
      // 参考线上，最前面还包含一段“真实当前位置→已确认进度点”的接入段；
      // 因此A* mask的归一化区间必须按含接入段的物理弧长计算，不能直接
      // 用global_s/7m比例，否则碰撞区间会落到错误控制点上。
      std::vector<double> ordered_reference_arc(ordered_reference.size(), 0.0);
      for (std::size_t index = 1; index < ordered_reference.size(); ++index)
      {
        const double segment_length =
            (ordered_reference[index].position -
             ordered_reference[index - 1].position)
                .norm();
        if (!std::isfinite(segment_length))
          return false;
        ordered_reference_arc[index] =
            ordered_reference_arc[index - 1] + segment_length;
      }
      const double ordered_reference_length = ordered_reference_arc.back();
      if (!std::isfinite(ordered_reference_length) ||
          ordered_reference_length <= 1e-6)
        return false;

      const auto physical_arc_at_global_s = [&](double target_s,
                                                 double *physical_arc) {
        if (!physical_arc || !std::isfinite(target_s) ||
            target_s < reference_start_s - 1e-6 ||
            target_s > reference_end_s + 1e-6)
          return false;
        if (target_s <= reference_start_s + 1e-9)
        {
          *physical_arc = 0.0;
          return true;
        }
        for (std::size_t index = 1; index < ordered_reference.size(); ++index)
        {
          const double lower_s = ordered_reference[index - 1].global_path_s;
          const double upper_s = ordered_reference[index].global_path_s;
          if (upper_s + 1e-9 < target_s ||
              upper_s <= lower_s + 1e-12)
            continue;
          const double ratio = std::clamp(
              (target_s - lower_s) / (upper_s - lower_s), 0.0, 1.0);
          *physical_arc = ordered_reference_arc[index - 1] +
                          ratio * (ordered_reference_arc[index] -
                                   ordered_reference_arc[index - 1]);
          return std::isfinite(*physical_arc);
        }
        *physical_arc = ordered_reference_length;
        return std::abs(target_s - reference_end_s) <= 1e-6;
      };

      forced_collision_intervals.reserve(anchored_collision_intervals.size());
      for (const auto &interval : anchored_collision_intervals)
      {
        double begin_arc = 0.0;
        double end_arc = 0.0;
        if (!physical_arc_at_global_s(interval.entry_global_path_s,
                                      &begin_arc) ||
            !physical_arc_at_global_s(interval.exit_global_path_s,
                                      &end_arc) ||
            end_arc <= begin_arc + 1e-6)
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Unable to map anchored collision interval onto the physical local reference");
          return false;
        }
        ForcedCollisionInterval forced;
        forced.begin_normalized = begin_arc / ordered_reference_length;
        forced.end_normalized = end_arc / ordered_reference_length;
        forced.entry_anchor = interval.entry_anchor;
        forced.exit_anchor = interval.exit_anchor;
        forced_collision_intervals.push_back(forced);
      }
      if (forced_collision_intervals.empty())
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Obstacle-avoidance branch requires at least one valid corridor interval with two safe anchors");
        return false;
      }
    }

    double ts = pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2;
    if (!std::isfinite(ts) || ts <= 1e-6)
      return false;
    std::vector<Eigen::Vector3d> start_end_derivatives{
        start_vel, reference_terminal_velocity, start_acc,
        Eigen::Vector3d::Zero()};

    Eigen::MatrixXd ctrl_pts;
    bool direct_reference_fallback_used = false;
    OrderedReferenceDeviationEvaluation direct_reference_evaluation;
    if (branch == LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE)
    {
      const auto nearest_sample_index_at_global_s =
          [&](const double target_s,
              const std::vector<double> &sample_global_s) {
            int best_index = -1;
            double best_error = std::numeric_limits<double>::infinity();
            for (std::size_t index = 0; index < sample_global_s.size(); ++index)
            {
              const double error = std::abs(sample_global_s[index] - target_s);
              if (error < best_error)
              {
                best_error = error;
                best_index = static_cast<int>(index);
              }
            }
            return best_index;
          };

      std::vector<int> exact_reference_indices;
      const int merge_end_index = nearest_sample_index_at_global_s(
          merge_end_global_s, local_reference_path_sample_global_s);
      if (merge_end_index < 0)
        return false;
      exact_reference_indices.push_back(merge_end_index);
      exact_reference_indices.push_back(
          static_cast<int>(local_reference_path_sample_points.size()) - 1);

      constexpr int kMaximumDirectReferenceFitAttempts = 8;
      bool direct_fit_succeeded = false;
      for (int attempt = 0; attempt < kMaximumDirectReferenceFitAttempts;
           ++attempt)
      {
        std::sort(exact_reference_indices.begin(),
                  exact_reference_indices.end());
        exact_reference_indices.erase(
            std::unique(exact_reference_indices.begin(),
                        exact_reference_indices.end()),
            exact_reference_indices.end());
        if (!UniformBspline::parameterizeToBsplineWithExactPointConstraints(
                ts, local_reference_path_sample_points,
                start_end_derivatives, exact_reference_indices,
                true, ctrl_pts) ||
            !ctrl_pts.allFinite() || ctrl_pts.cols() < 4)
        {
          break;
        }

        UniformBspline candidate(ctrl_pts, 3, ts);
        direct_reference_evaluation = evaluateOrderedReferenceDeviation(
            candidate, ordered_reference, merge_end_global_s,
            pp_.mapping_max_guide_progress_ratio_,
            pp_.mapping_forward_slack_);
        if (!direct_reference_evaluation.valid)
          break;
        if (direct_reference_evaluation.valid &&
            direct_reference_evaluation.maximum_deviation <=
                effective_reference_deviation + 1e-9)
        {
          RCLCPP_INFO(
              node_->get_logger(),
              "Direct reference fit accepted: max deviation=%.3f m, constrained points=%zu",
              direct_reference_evaluation.maximum_deviation,
              exact_reference_indices.size());
          direct_fit_succeeded = true;
          break;
        }

        int worst_index = nearest_sample_index_at_global_s(
            direct_reference_evaluation.worst_global_path_s,
            local_reference_path_sample_global_s);
        if (worst_index < 0)
          break;
        if (std::find(exact_reference_indices.begin(),
                      exact_reference_indices.end(), worst_index) !=
            exact_reference_indices.end())
        {
          // 同一参考节点再次成为最差点时，向两侧逐级寻找尚未约束的邻点，
          // 避免八次迭代反复添加同一个索引而没有增强生成约束。
          int replacement = -1;
          for (int offset = 1;
               offset < static_cast<int>(local_reference_path_sample_points.size());
               ++offset)
          {
            for (const int candidate_index : {worst_index - offset,
                                              worst_index + offset})
            {
              if (candidate_index <= merge_end_index ||
                  candidate_index < 0 ||
                  candidate_index >= static_cast<int>(
                                         local_reference_path_sample_points.size()))
                continue;
              if (std::find(exact_reference_indices.begin(),
                            exact_reference_indices.end(), candidate_index) ==
                  exact_reference_indices.end())
              {
                replacement = candidate_index;
                break;
              }
            }
            if (replacement >= 0)
              break;
          }
          worst_index = replacement;
        }
        if (worst_index < 0)
          break;
        exact_reference_indices.push_back(worst_index);
        RCLCPP_INFO(
            node_->get_logger(),
            "Direct reference fit retry: attempt=%d, constrained points=%zu, max deviation=%.3f m",
            attempt + 1, exact_reference_indices.size(),
            direct_reference_evaluation.maximum_deviation);
      }

      if (!direct_fit_succeeded)
      {
        // 生成期约束仍不能达到目标时，保留完整渐变合流与C后参考拓扑，
        // 按不超过5cm密采并让三次B样条严格经过全部节点。偏差目标不再
        // 是失败门；后续动力学、端点、进度映射和完整碰撞检查仍必须通过。
        constexpr double kFallbackReferenceSpacing = 0.05;
        std::vector<Eigen::Vector3d> dense_reference_points;
        std::vector<double> dense_reference_global_s;
        dense_reference_points.push_back(guide_vertices.front());
        dense_reference_global_s.push_back(guide_vertex_global_s.front());
        for (std::size_t index = 1; index < guide_vertices.size(); ++index)
        {
          const Eigen::Vector3d delta =
              guide_vertices[index] - guide_vertices[index - 1];
          const double length = delta.norm();
          const int segment_count = std::max(
              1, static_cast<int>(std::ceil(
                     length / kFallbackReferenceSpacing)));
          for (int segment = 1; segment <= segment_count; ++segment)
          {
            const double ratio =
                static_cast<double>(segment) / segment_count;
            dense_reference_points.push_back(
                guide_vertices[index - 1] + ratio * delta);
            dense_reference_global_s.push_back(
                guide_vertex_global_s[index - 1] +
                ratio * (guide_vertex_global_s[index] -
                         guide_vertex_global_s[index - 1]));
          }
        }
        if (dense_reference_points.size() < 7 ||
            !allPointsFinite(dense_reference_points))
          return false;
        std::vector<int> all_exact_indices(dense_reference_points.size());
        std::iota(all_exact_indices.begin(), all_exact_indices.end(), 0);
        ts = kFallbackReferenceSpacing / pp_.max_vel_ * 1.2;
        bool fallback_parameterized =
            UniformBspline::parameterizeToBsplineWithExactPointConstraints(
                ts, dense_reference_points, start_end_derivatives,
                all_exact_indices, true, ctrl_pts);
        if (!fallback_parameterized)
        {
          // 某些点数/边界组合下，“全部位置节点+起点位置/速度/加速度”
          // 的满约束系统会秩亏。此时仍严格经过全部密集参考节点，并硬约束
          // 起终速度；只放松起点加速度等式，随后实际加速度仍必须通过统一
          // 动力学验收，绝不放松碰撞、端点或有限值检查。
          fallback_parameterized =
              UniformBspline::parameterizeToBsplineExactPoints(
                  ts, dense_reference_points, start_vel,
                  reference_terminal_velocity, ctrl_pts);
          if (fallback_parameterized)
          {
            RCLCPP_WARN(
                node_->get_logger(),
                "High-attachment direct fallback relaxed the exact start-acceleration equation; final dynamic validation remains mandatory");
          }
        }
        if (!fallback_parameterized || !ctrl_pts.allFinite() ||
            ctrl_pts.cols() < 4)
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Unable to generate the high-attachment direct reference fallback");
          return false;
        }
        local_reference_path_sample_points =
            std::move(dense_reference_points);
        local_reference_path_sample_global_s =
            std::move(dense_reference_global_s);
        direct_reference_fallback_used = true;
        UniformBspline fallback_candidate(ctrl_pts, 3, ts);
        direct_reference_evaluation = evaluateOrderedReferenceDeviation(
            fallback_candidate, ordered_reference, merge_end_global_s,
            pp_.mapping_max_guide_progress_ratio_,
            pp_.mapping_forward_slack_);
        RCLCPP_WARN(
            node_->get_logger(),
            "Direct reference fallback accepted for final validation: max deviation=%.3f m, samples=%zu, state=DIRECT_REFERENCE_FALLBACK",
            direct_reference_evaluation.maximum_deviation,
            local_reference_path_sample_points.size());
      }
    }
    else
    {
      UniformBspline::parameterizeToBspline(
          ts, local_reference_path_sample_points, start_end_derivatives,
          ctrl_pts);
      if (!ctrl_pts.allFinite() || ctrl_pts.cols() < 4)
        return false;
    }

    const auto enforce_start_boundary = [&](Eigen::MatrixXd *points) {
      if (!points || points->rows() != 3 || points->cols() < 3)
        return false;
      if (!enforce_exact_start_boundary)
        return points->allFinite();
      const double ts_squared = ts * ts;
      points->col(0) = start_pt - ts * start_vel +
                       (ts_squared / 3.0) * start_acc;
      points->col(1) = start_pt - (ts_squared / 6.0) * start_acc;
      points->col(2) = start_pt + ts * start_vel +
                       (ts_squared / 3.0) * start_acc;
      return points->leftCols(3).allFinite();
    };
    if (branch == LocalPlanningBranch::AVOID_OBSTACLE &&
        (!enforce_start_boundary(&ctrl_pts) || !ctrl_pts.allFinite()))
      return false;

    Eigen::MatrixXd initial_control_points = ctrl_pts;
    Eigen::MatrixXd rebound_control_points = ctrl_pts;
    std::vector<std::vector<Eigen::Vector3d>> a_star_paths;
    std::vector<ResolvedAvoidanceInterval> resolved_avoidance_intervals;

    // false恢复Git 4188350时期的柔和平滑方式：A*只提供避障方向，整段
    // B样条控制点共同参与平滑；有序参考代价和最终碰撞检查继续防止抄近路。
    // 丝滑度0的定义就是“尽量贴着原全局路径走，到障碍区才沿A*绕行，
    // 绕过后立即接回”。因此0档使用精确复合guide；1~9档仍保留可调的
    // 柔和平滑优化，显式配置也可以强制其他档位使用精确guide。
    const bool use_exact_composite_guide =
        pp_.use_exact_composite_guide_ ||
        (branch == LocalPlanningBranch::AVOID_OBSTACLE &&
         smoothness_profile.effective_level == 0);

    // 本接口每次都重新设置参考段，禁止共享优化器沿用旧路径。直通分支不执行
    // 回弹优化，因此清空参考代价；避障分支则用本轮完整、有序的参考样本。
    bspline_optimizer_rebound_->setForcedCollisionIntervalsWithAnchors(
        branch == LocalPlanningBranch::AVOID_OBSTACLE
            ? forced_collision_intervals
            : std::vector<ForcedCollisionInterval>{});
    // 每轮先清除上一条轨迹留下的硬节点约束；避障分支会在首次 A* 后用
    // 本轮复合参考段重新建立约束，直通分支始终保持为空。
    bspline_optimizer_rebound_->setForcedCurvePointConstraints({});
    bspline_optimizer_rebound_->setOptimizeAllReboundControlPoints(
        branch == LocalPlanningBranch::AVOID_OBSTACLE &&
        !use_exact_composite_guide);
    if (bspline_optimizer_rebound_->a_star_)
    {
      bspline_optimizer_rebound_->a_star_->setUnknownAsObstacle(
          branch == LocalPlanningBranch::AVOID_OBSTACLE &&
          corridor_parameters.unknown_is_obstacle);
      bspline_optimizer_rebound_->a_star_->clearVirtualCorridorObstacles();
      if (branch == LocalPlanningBranch::AVOID_OBSTACLE)
        bspline_optimizer_rebound_->a_star_->setDirectCorridorConstraint(
            corridor_parameters,
            a_star_envelope_deviation + kMaximumGuideValidationCurveStep);
      else
        bspline_optimizer_rebound_->a_star_->clearDirectCorridorConstraint();
    }

    if (branch == LocalPlanningBranch::AVOID_OBSTACLE)
    {
      bspline_optimizer_rebound_->setAvoidanceCostMultipliers(
          smoothness_profile.smoothness_multiplier,
          smoothness_profile.reference_multiplier);
      bspline_optimizer_rebound_->setOrderedReferencePoints(
          local_reference_path_sample_points);
    }
    else
    {
      bspline_optimizer_rebound_->setAvoidanceCostMultipliers(1.0, 1.0);
      bspline_optimizer_rebound_->setOrderedReferencePoints({});
    }

    const auto bind_a_star_results_to_corridor =
        [&](const std::vector<std::vector<Eigen::Vector3d>> &paths,
            const std::vector<AStarSearchIntervalMetadata> &metadata_list,
            const std::vector<ForcedCollisionInterval> &forced_intervals,
            const char *phase,
            std::vector<ResolvedAvoidanceInterval> *resolved) {
          if (!resolved)
            return false;
          resolved->clear();
          if (paths.empty() || paths.size() != metadata_list.size() ||
              paths.size() != forced_intervals.size() ||
              paths.size() != anchored_collision_intervals.size())
          {
            RCLCPP_ERROR(
                node_->get_logger(),
                "%s A-star results are not one-to-one with corridor intervals",
                phase);
            return false;
          }

          constexpr double kNormalizedIntervalTolerance = 1e-5;
          constexpr double kAnchorTolerance = 1e-5;
          resolved->reserve(paths.size());
          for (std::size_t path_index = 0; path_index < paths.size();
               ++path_index)
          {
            const auto &metadata = metadata_list[path_index];
            const auto &path = paths[path_index];
            const auto &forced = forced_intervals[path_index];
            const auto &anchored = anchored_collision_intervals[path_index];
            if (!metadata.has_forced_anchors || path.size() < 2 ||
                std::abs(metadata.begin_normalized -
                         forced.begin_normalized) >
                    kNormalizedIntervalTolerance ||
                std::abs(metadata.end_normalized - forced.end_normalized) >
                    kNormalizedIntervalTolerance ||
                (path.front() - metadata.entry).norm() > kAnchorTolerance ||
                (path.back() - metadata.exit).norm() > kAnchorTolerance ||
                (metadata.entry - forced.entry_anchor).norm() >
                    kAnchorTolerance ||
                (metadata.exit - forced.exit_anchor).norm() >
                    kAnchorTolerance)
            {
              RCLCPP_ERROR(
                  node_->get_logger(),
                  "%s A-star interval no longer matches its one-to-one corridor anchors",
                  phase);
              resolved->clear();
              return false;
            }

            ResolvedAvoidanceInterval interval;
            interval.entry_global_path_s = anchored.entry_global_path_s;
            interval.exit_global_path_s = anchored.exit_global_path_s;
            interval.entry_anchor = metadata.entry;
            interval.exit_anchor = metadata.exit;
            interval.a_star_path = path;
            resolved->push_back(std::move(interval));
          }
          return true;
        };

    if (branch == LocalPlanningBranch::AVOID_OBSTACLE)
    {
      // 第一遍只执行 A*，取得每个阻塞区间的实际绕障折线。旧实现随后仍然
      // 用原全局参考段参数化 B 样条，A* 只提供回弹方向，因此安全锚点并非
      // 曲线生成的不变量。这里先把 A* 段真正拼入有序参考，再进行第二遍
      // 参数化和优化。
      const auto initial_a_star_paths =
          bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);
      if (!bspline_optimizer_rebound_->lastAStarSearchSucceeded())
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "A-star failed for a collision interval in the complete reference segment");
        return false;
      }
      const auto initial_a_star_metadata =
          bspline_optimizer_rebound_->latestAStarIntervalMetadata();

      std::vector<ResolvedAvoidanceInterval> initial_resolved_intervals;
      if (!bind_a_star_results_to_corridor(
              initial_a_star_paths,
              initial_a_star_metadata,
              forced_collision_intervals, "Initial",
              &initial_resolved_intervals))
        return false;

      // Git提交4188350中的原始回弹流程：B样条继续由完整、有序全局参考段
      // 生成，A*只向优化器提供绕障方向，不把栅格折线变成必须逐点跟随的
      // 几何轨迹。这样平滑代价可以把转向铺开，同时最终碰撞、参考段顺序
      // 和区间外偏差检查仍负责安全与防跨分支。
      if (!use_exact_composite_guide)
      {
        initial_control_points = ctrl_pts;
        rebound_control_points = ctrl_pts;
        if (!bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts,
                                                                     ts) ||
            !ctrl_pts.allFinite())
        {
          RCLCPP_WARN(node_->get_logger(),
                      "Obstacle-avoidance optimization failed");
          return false;
        }
        if (!bspline_optimizer_rebound_->lastAStarSearchSucceeded())
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "A-star failed during obstacle-avoidance optimization");
          return false;
        }
        a_star_paths = bspline_optimizer_rebound_->latestAStarPaths();
        if (!bind_a_star_results_to_corridor(
                a_star_paths,
                bspline_optimizer_rebound_->latestAStarIntervalMetadata(),
                forced_collision_intervals, "Final",
                &resolved_avoidance_intervals))
          return false;
        rebound_control_points = ctrl_pts;
      }

      if (use_exact_composite_guide)
      {
      const auto composite_reference = buildAvoidanceProgressGuide(
          ordered_reference, initial_resolved_intervals);
      if (composite_reference.size() < 7)
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "A-star/reference composite guide is too short for a cubic B-spline");
        return false;
      }

      // 先记录原始复合guide中每个入口和出口的精确索引。后续空间采样
      // 使用地图走廊分辨率，而时间间隔也按同一空间尺度重新计算，因此
      // 不会因0.05m样本比0.20m参考点密四倍就把轨迹速度降为四分之一。
      std::vector<std::pair<int, int>> raw_interval_anchor_indices;
      raw_interval_anchor_indices.reserve(initial_resolved_intervals.size());
      const auto find_composite_anchor_index =
          [&](double global_s, const Eigen::Vector3d &anchor) {
            for (std::size_t index = 0; index < composite_reference.size();
                 ++index)
            {
              if (std::abs(composite_reference[index].global_path_s -
                           global_s) <= 1e-6 &&
                  (composite_reference[index].position - anchor).norm() <=
                      1e-6)
                return static_cast<int>(index);
            }
            return -1;
          };
      for (const auto &interval : initial_resolved_intervals)
      {
        const int entry_index = find_composite_anchor_index(
            interval.entry_global_path_s, interval.entry_anchor);
        const int exit_index = find_composite_anchor_index(
            interval.exit_global_path_s, interval.exit_anchor);
        if (entry_index < 0 || exit_index <= entry_index)
        {
          RCLCPP_ERROR(node_->get_logger(),
                       "Composite guide lost an ordered A-star safety anchor");
          return false;
        }
        raw_interval_anchor_indices.emplace_back(entry_index, exit_index);
      }

      std::vector<int> mandatory_indices{0,
          static_cast<int>(composite_reference.size()) - 1};
      for (const auto &indices : raw_interval_anchor_indices)
      {
        mandatory_indices.push_back(indices.first);
        mandatory_indices.push_back(indices.second);
      }
      // 保留大于60度的明显折角，避免重采样在直角/U形拓扑处切弦；最终
      // 碰撞与完整矩形走廊检查仍负责安全兜底。
      constexpr double kSharpCornerCosine = 0.5;
      for (std::size_t index = 1; index + 1 < composite_reference.size();
           ++index)
      {
        const Eigen::Vector3d incoming =
            composite_reference[index].position -
            composite_reference[index - 1].position;
        const Eigen::Vector3d outgoing =
            composite_reference[index + 1].position -
            composite_reference[index].position;
        if (incoming.norm() > 1e-8 && outgoing.norm() > 1e-8 &&
            incoming.normalized().dot(outgoing.normalized()) <
                kSharpCornerCosine)
          mandatory_indices.push_back(static_cast<int>(index));
      }
      std::sort(mandatory_indices.begin(), mandatory_indices.end());
      mandatory_indices.erase(
          std::unique(mandatory_indices.begin(), mandatory_indices.end()),
          mandatory_indices.end());

      std::vector<int> raw_to_resampled_index(composite_reference.size(), -1);
      local_reference_path_sample_points.clear();
      // B样条参考点继续使用规划层控制点间距（通常0.20m），避免把A*的
      // 5cm/10cm栅格折线逐格复制成高曲率局部路径。地图分辨率只负责A*
      // 搜索和最终连续碰撞复查；曲线是否切角仍由生成后的完整安全检查兜底。
      const double avoidance_sample_spacing = pp_.ctrl_pt_dist;
      if (!std::isfinite(avoidance_sample_spacing) ||
          avoidance_sample_spacing <= 1e-6)
        return false;
      for (std::size_t section = 1; section < mandatory_indices.size();
           ++section)
      {
        const int raw_begin = mandatory_indices[section - 1];
        const int raw_end = mandatory_indices[section];
        if (raw_begin < 0 || raw_end <= raw_begin ||
            raw_end >= static_cast<int>(composite_reference.size()))
          return false;

        std::vector<double> section_arc(
            static_cast<std::size_t>(raw_end - raw_begin + 1), 0.0);
        for (int raw_index = raw_begin + 1; raw_index <= raw_end;
             ++raw_index)
        {
          const double length =
              (composite_reference[raw_index].position -
               composite_reference[raw_index - 1].position)
                  .norm();
          if (!std::isfinite(length) || length <= 1e-9)
            return false;
          section_arc[raw_index - raw_begin] =
              section_arc[raw_index - raw_begin - 1] + length;
        }
        const double section_length = section_arc.back();
        const int sample_segment_count = std::max(
            1, static_cast<int>(
                   std::ceil(section_length / avoidance_sample_spacing)));
        if (local_reference_path_sample_points.empty())
        {
          local_reference_path_sample_points.push_back(
              composite_reference[raw_begin].position);
          raw_to_resampled_index[raw_begin] = 0;
        }

        int arc_segment = 0;
        for (int sample = 1; sample <= sample_segment_count; ++sample)
        {
          const double target_arc =
              section_length * static_cast<double>(sample) /
              static_cast<double>(sample_segment_count);
          while (arc_segment + 1 < static_cast<int>(section_arc.size()) &&
                 section_arc[arc_segment + 1] < target_arc - 1e-12)
            ++arc_segment;
          const double lower_arc = section_arc[arc_segment];
          const double upper_arc = section_arc[arc_segment + 1];
          const double ratio = std::clamp(
              (target_arc - lower_arc) / (upper_arc - lower_arc), 0.0,
              1.0);
          Eigen::Vector3d point =
              composite_reference[raw_begin + arc_segment].position +
              ratio *
                  (composite_reference[raw_begin + arc_segment + 1].position -
                   composite_reference[raw_begin + arc_segment].position);
          if (sample == sample_segment_count)
            point = composite_reference[raw_end].position;
          local_reference_path_sample_points.push_back(point);
        }
        raw_to_resampled_index[raw_end] =
            static_cast<int>(local_reference_path_sample_points.size()) - 1;
      }
      if (local_reference_path_sample_points.size() < 7 ||
          !allPointsFinite(local_reference_path_sample_points))
        return false;

      ts = avoidance_sample_spacing / pp_.max_vel_ * 1.2;
      if (!std::isfinite(ts) || ts <= 1e-6)
        return false;

      std::vector<int> exact_curve_sample_indices;
      std::vector<std::pair<int, int>> interval_anchor_sample_indices;
      exact_curve_sample_indices.reserve(1);
      interval_anchor_sample_indices.reserve(initial_resolved_intervals.size());
      for (std::size_t index = 0; index < initial_resolved_intervals.size();
           ++index)
      {
        const int entry_index =
            raw_to_resampled_index[raw_interval_anchor_indices[index].first];
        const int exit_index =
            raw_to_resampled_index[raw_interval_anchor_indices[index].second];
        if (entry_index < 0 || exit_index <= entry_index)
          return false;
        interval_anchor_sample_indices.emplace_back(entry_index, exit_index);
      }

      // 末端目标点也是精确位置约束。优化器本来就不优化最后
      // order(=3)个控制点，因而该约束在后续优化中也会保持。
      exact_curve_sample_indices.push_back(
          static_cast<int>(local_reference_path_sample_points.size()) - 1);

      // 恢复原版丝滑轨迹的软拟合方式：整条A*复合guide以及入口、出口
      // 都只是最小二乘参考，不要求曲线逐点精确穿过栅格折线。只保留
      // 起点状态与最终目标硬约束；锚点邻域、完整碰撞和有序偏差仍在
      // 后续验收中检查，因此可以圆滑转向而不能无约束抄近路。
      if (!UniformBspline::parameterizeToBsplineWithExactPointConstraints(
              ts, local_reference_path_sample_points,
              start_end_derivatives, exact_curve_sample_indices,
              enforce_exact_start_boundary, ctrl_pts) ||
          !ctrl_pts.allFinite())
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Unable to parameterize the A-star/reference composite guide with exact reconnect anchors");
        return false;
      }

      // 第二遍控制点数量和路径长度都可能改变。用锚点在新复合guide中的
      // 确切节点索引重建强制区间，避免继续沿用原参考段的归一化比例。
      const int supported_begin = 2;  // 三次B样条固定起始支撑域之后的首索引。
      const int supported_end =
          static_cast<int>(local_reference_path_sample_points.size()) - 1;
      const int supported_span = supported_end - supported_begin;
      if (supported_span <= 0)
        return false;
      forced_collision_intervals.clear();
      forced_collision_intervals.reserve(initial_resolved_intervals.size());
      for (std::size_t index = 0; index < initial_resolved_intervals.size();
           ++index)
      {
        const int entry_index = interval_anchor_sample_indices[index].first;
        const int exit_index = interval_anchor_sample_indices[index].second;
        ForcedCollisionInterval forced;
        forced.begin_normalized = std::clamp(
            static_cast<double>(entry_index - supported_begin) /
                static_cast<double>(supported_span),
            0.0, 1.0);
        forced.end_normalized = std::clamp(
            static_cast<double>(exit_index - supported_begin) /
                static_cast<double>(supported_span),
            0.0, 1.0);
        forced.entry_anchor = initial_resolved_intervals[index].entry_anchor;
        forced.exit_anchor = initial_resolved_intervals[index].exit_anchor;
        if (forced.end_normalized <= forced.begin_normalized + 1e-6)
          return false;
        forced_collision_intervals.push_back(forced);
      }

      initial_control_points = ctrl_pts;
      rebound_control_points = ctrl_pts;
      bspline_optimizer_rebound_->setForcedCollisionIntervalsWithAnchors(
          forced_collision_intervals);
      bspline_optimizer_rebound_->setForcedCurvePointConstraints({});
      bspline_optimizer_rebound_->setOrderedReferencePoints(
          local_reference_path_sample_points);

      bspline_optimizer_rebound_->initControlPointsFromKnownAStarPaths(
          ctrl_pts, initial_a_star_paths, initial_a_star_metadata, true);
      if (!bspline_optimizer_rebound_->lastAStarSearchSucceeded())
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Known A-star path reuse failed after exact composite-guide parameterization");
        return false;
      }
      if (!bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts) ||
          !ctrl_pts.allFinite())
      {
        RCLCPP_WARN(node_->get_logger(), "Obstacle-avoidance optimization failed");
        return false;
      }
      if (!bspline_optimizer_rebound_->lastAStarSearchSucceeded())
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "A-star failed during obstacle-avoidance optimization");
        return false;
      }

      // 优化器可能在回弹过程中重新执行A*；这里只读取最后一次成功搜索的
      // 路径和元数据，禁止继续使用初始化阶段已经过期的A*结果。
      a_star_paths = bspline_optimizer_rebound_->latestAStarPaths();
      const auto &latest_a_star_metadata =
          bspline_optimizer_rebound_->latestAStarIntervalMetadata();
      // 将最终A*路径重新绑定到走廊检测给出的真实global_s和安全锚点。
      // 优化器自行发现、但没有走廊安全锚点的残余碰撞段不能用于进度映射；
      // 这种轨迹应安全拒绝，等待下一轮用完整走廊重新确定区间。
      if (!bind_a_star_results_to_corridor(
              a_star_paths, latest_a_star_metadata,
              forced_collision_intervals, "Final",
              &resolved_avoidance_intervals))
        return false;
      rebound_control_points = ctrl_pts;
      }
    }

    std::vector<std::vector<Eigen::Vector3d>> collision_reference_interval_paths;
    collision_reference_interval_paths.reserve(
        resolved_avoidance_intervals.size());
    for (const auto &interval : resolved_avoidance_intervals)
    {
      const double begin_s = interval.entry_global_path_s;
      const double end_s = interval.exit_global_path_s;
      std::vector<Eigen::Vector3d> interval_path;
      interval_path.push_back(interval.entry_anchor);
      for (const auto &sample : ordered_reference)
      {
        if (sample.global_path_s > begin_s + 1e-6 &&
            sample.global_path_s < end_s - 1e-6)
          interval_path.push_back(sample.position);
      }
      interval_path.push_back(interval.exit_anchor);
      collision_reference_interval_paths.push_back(std::move(interval_path));
    }
    visualization_->displayCollisionReferenceIntervals(
        collision_reference_interval_paths);
    std::vector<std::vector<Eigen::Vector3d>> a_star_search_intervals;
    a_star_search_intervals.reserve(a_star_paths.size());
    for (const auto &interval : resolved_avoidance_intervals)
    {
      a_star_search_intervals.push_back(
          {interval.entry_anchor, interval.exit_anchor});
    }
    visualization_->displayAStarSearchIntervals(a_star_search_intervals);

    UniformBspline position_traj(ctrl_pts, 3, ts);
    position_traj.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_,
                                    pp_.feasibility_tolerance_);
    double ratio = 1.0;
    if (!position_traj.checkFeasibility(ratio, false))
    {
      if (!std::isfinite(ratio) || ratio <= 1.0)
        ratio = 1.05;
      // 只统一拉长时间轴，不改变完整参考段的空间形状。
      if (!uniformlyScaleBsplineTime(position_traj,
                                     std::min(10.0, ratio * 1.02)))
        return false;
    }

    // checkFeasibility使用控制点分量上界，而最终验收使用实际三维速度/加速度
    // 范数，两者并不完全等价。根据实际轨迹反复拉长时间，避免只调整一次后
    // 仍以轻微超限（例如1.68 > 1.50 m/s²）被最终检查拒绝。
    constexpr int kMaximumTimeScalingAttempts = 6;
    for (int attempt = 0; attempt < kMaximumTimeScalingAttempts; ++attempt)
    {
      const double required_scale = requiredDynamicTimeScale(position_traj);
      if (std::isfinite(required_scale) && required_scale <= 1.0 + 1e-3)
        break;
      if (!std::isfinite(required_scale) || required_scale <= 0.0)
        return false;
      if (!uniformlyScaleBsplineTime(
              position_traj,
              std::min(10.0, required_scale * 1.02)))
        return false;
    }

    if (!checkDynamicFeasibility(position_traj))
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Complete-reference trajectory failed final dynamic validation");
      return false;
    }
    // 直通分支的空间安全必须由flow围绕“最终实际B样条”统一执行：独立
    // 三维走廊、膨胀双圆柱和未知区域检查都在那里完成，并可把真实阻塞
    // 区间转换成带安全锚点的A*请求。若在这里提前丢弃候选，flow无法获得
    // 该实际曲线上的碰撞区间，也就无法按计划切换到避障分支。
    if (branch == LocalPlanningBranch::AVOID_OBSTACLE &&
        !validateWholeTrajectory(position_traj,
                                 corridor_parameters.unknown_is_obstacle))
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Obstacle-avoidance trajectory failed final full-path validation");
      return false;
    }

    constexpr double kTrajectoryEndpointTolerance = 0.10;
    const Eigen::Vector3d actual_start = position_traj.evaluateDeBoorT(0.0);
    const Eigen::Vector3d actual_end =
        position_traj.evaluateDeBoorT(position_traj.getTimeSum());
    if (!actual_start.allFinite() || !actual_end.allFinite() ||
        (actual_start - start_pt).norm() > kTrajectoryEndpointTolerance ||
        (actual_end - ordered_reference.back().position).norm() >
            kTrajectoryEndpointTolerance)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Final B-spline endpoint mismatch: start=%.3f m, end=%.3f m, tolerance=%.3f m",
                  (actual_start - start_pt).norm(),
                  (actual_end - ordered_reference.back().position).norm(),
                  kTrajectoryEndpointTolerance);
      return false;
    }

    double max_reference_deviation = 0.0;
    if (branch == LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE)
    {
      direct_reference_evaluation = evaluateOrderedReferenceDeviation(
          position_traj, ordered_reference, merge_end_global_s,
          pp_.mapping_max_guide_progress_ratio_,
          pp_.mapping_forward_slack_);
      if (!direct_reference_evaluation.valid)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Unable to evaluate the ordered C-to-target direct reference mapping");
        return false;
      }
      max_reference_deviation =
          direct_reference_evaluation.maximum_deviation;
      if (direct_reference_fallback_used)
      {
        RCLCPP_INFO(
            node_->get_logger(),
            "Direct reference fallback accepted: max deviation=%.3f m, samples=%zu, state=DIRECT_REFERENCE_FALLBACK",
            max_reference_deviation,
            local_reference_path_sample_points.size());
      }
      else if (max_reference_deviation > effective_reference_deviation + 1e-6)
      {
        // 偏差是生成目标而非独立失败门。理论上主生成迭代会在此之前满足
        // 目标；若时间缩放后的数值复算略有差异，继续交给完整碰撞、动力学
        // 和进度映射验收，不能回到“只凭偏差判失败”的旧逻辑。
        RCLCPP_WARN(
            node_->get_logger(),
            "Direct reference fit remains %.3f m above the %.3f m generation target; safety validation continues",
            max_reference_deviation, effective_reference_deviation);
      }
    }

    std::vector<LocalReferenceSample> progress_guide = ordered_reference;
    if (branch == LocalPlanningBranch::AVOID_OBSTACLE &&
        !resolved_avoidance_intervals.empty())
    {
      progress_guide = buildAvoidanceProgressGuide(
          ordered_reference, resolved_avoidance_intervals);
    }
    const auto progress_mapping =
        buildLocalProgressMapping(position_traj, progress_guide);
    if (progress_mapping.size() < 2)
      return false;

    if (branch == LocalPlanningBranch::AVOID_OBSTACLE)
    {
      const auto reference_position_at_s = [&](double target_s,
                                                Eigen::Vector3d *position) {
        if (!position || !std::isfinite(target_s))
          return false;
        target_s = std::clamp(target_s, reference_start_s,
                              reference_end_s);
        const auto upper = std::upper_bound(
            ordered_reference.begin(), ordered_reference.end(), target_s,
            [](double value, const LocalReferenceSample &sample) {
              return value < sample.global_path_s;
            });
        if (upper == ordered_reference.begin())
        {
          *position = ordered_reference.front().position;
          return position->allFinite();
        }
        if (upper == ordered_reference.end())
        {
          *position = ordered_reference.back().position;
          return position->allFinite();
        }
        const auto lower = std::prev(upper);
        const double ds = upper->global_path_s - lower->global_path_s;
        const double ratio = ds > 1e-9
                                 ? (target_s - lower->global_path_s) / ds
                                 : 0.0;
        *position = lower->position +
                    ratio * (upper->position - lower->position);
        return position->allFinite();
      };

      const auto trajectory_position_at_global_s =
          [&](double target_s, Eigen::Vector3d *position) {
            if (!position || !std::isfinite(target_s))
              return false;
            for (std::size_t index = 1; index < progress_mapping.size();
                 ++index)
            {
              const auto &lower = progress_mapping[index - 1];
              const auto &upper = progress_mapping[index];
              if (upper.global_path_s + 1e-9 < target_s)
                continue;
              const double ds = upper.global_path_s - lower.global_path_s;
              if (ds <= 1e-9)
                continue;
              const double ratio = std::clamp(
                  (target_s - lower.global_path_s) / ds, 0.0, 1.0);
              *position = lower.position +
                          ratio * (upper.position - lower.position);
              return position->allFinite();
            }
            *position = progress_mapping.back().position;
            return std::abs(target_s - progress_mapping.back().global_path_s) <=
                       1e-6 &&
                   position->allFinite();
          };

      // 锚点是A*搜索区间的安全边界，不应被当作必须精确穿过的轨迹点。
      // 允许B样条在一个控制点间距量级内提前展开转向，真正安全仍由
      // 完整膨胀碰撞和走廊复查负责。
      constexpr double kAvoidanceAnchorTolerance = 0.30;
      for (const auto &interval : resolved_avoidance_intervals)
      {
        Eigen::Vector3d entry_position;
        Eigen::Vector3d exit_position;
        const bool have_entry = trajectory_position_at_global_s(
            interval.entry_global_path_s, &entry_position);
        const bool have_exit = trajectory_position_at_global_s(
            interval.exit_global_path_s, &exit_position);
        const double entry_error =
            have_entry ? (entry_position - interval.entry_anchor).norm()
                       : std::numeric_limits<double>::infinity();
        const double exit_error =
            have_exit ? (exit_position - interval.exit_anchor).norm()
                      : std::numeric_limits<double>::infinity();
        if (!have_entry || !have_exit ||
            entry_error > kAvoidanceAnchorTolerance ||
            exit_error > kAvoidanceAnchorTolerance)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Smooth avoidance passed beside A-star search anchors [%.3f, %.3f]: entry offset=%.3f m, exit offset=%.3f m",
                      interval.entry_global_path_s,
                      interval.exit_global_path_s, entry_error, exit_error);
        }
      }

      // 诊断最终曲线在A*区间内相对复合guide的真实空间偏差。
      // 该数值只用于判断搜索阶段的planning margin是否足以覆盖
      // B样条平滑偏移，不放宽任何最终安全验收。
      const auto avoidance_guide_position_at_s =
          [&](double target_s, Eigen::Vector3d *position) {
            if (!position || !std::isfinite(target_s) ||
                progress_guide.size() < 2)
              return false;
            const auto upper = std::upper_bound(
                progress_guide.begin(), progress_guide.end(), target_s,
                [](double value, const LocalReferenceSample &sample) {
                  return value < sample.global_path_s;
                });
            if (upper == progress_guide.begin())
            {
              *position = progress_guide.front().position;
              return position->allFinite();
            }
            if (upper == progress_guide.end())
            {
              *position = progress_guide.back().position;
              return position->allFinite();
            }
            const auto lower = std::prev(upper);
            const double ds = upper->global_path_s - lower->global_path_s;
            const double ratio = ds > 1e-9
                                     ? std::clamp(
                                           (target_s - lower->global_path_s) /
                                               ds,
                                           0.0, 1.0)
                                     : 0.0;
            *position = lower->position +
                        ratio * (upper->position - lower->position);
            return position->allFinite();
          };
      const auto avoidance_guide_heading_at_s =
          [&](double target_s, double *heading) {
            if (!heading || !std::isfinite(target_s) ||
                progress_guide.size() < 2)
              return false;
            auto upper = std::upper_bound(
                progress_guide.begin(), progress_guide.end(), target_s,
                [](double value, const LocalReferenceSample &sample) {
                  return value < sample.global_path_s;
                });
            if (upper == progress_guide.begin())
              ++upper;
            if (upper == progress_guide.end())
              upper = std::prev(progress_guide.end());
            const auto lower = std::prev(upper);
            const Eigen::Vector2d direction =
                (upper->position - lower->position).head<2>();
            if (!direction.allFinite() || direction.squaredNorm() <= 1e-12)
              return false;
            *heading = std::atan2(direction.y(), direction.x());
            return std::isfinite(*heading);
          };
      double max_avoidance_guide_deviation = 0.0;
      double max_avoidance_heading_error = 0.0;
      Eigen::Vector3d worst_curve_position = Eigen::Vector3d::Zero();
      Eigen::Vector3d worst_guide_position = Eigen::Vector3d::Zero();
      double worst_curve_heading = 0.0;
      double worst_guide_heading = 0.0;
      for (std::size_t sample_index = 0;
           sample_index < progress_mapping.size(); ++sample_index)
      {
        const auto &sample = progress_mapping[sample_index];
        const bool inside_avoidance_interval = std::any_of(
            resolved_avoidance_intervals.begin(),
            resolved_avoidance_intervals.end(),
            [&](const ResolvedAvoidanceInterval &interval) {
              return sample.global_path_s >=
                         interval.entry_global_path_s - 1e-6 &&
                     sample.global_path_s <=
                         interval.exit_global_path_s + 1e-6;
            });
        if (!inside_avoidance_interval)
          continue;
        Eigen::Vector3d guide_position;
        if (!avoidance_guide_position_at_s(sample.global_path_s,
                                           &guide_position))
          return false;
        const double deviation = (sample.position - guide_position).norm();
        if (deviation > max_avoidance_guide_deviation)
        {
          max_avoidance_guide_deviation = deviation;
          worst_curve_position = sample.position;
          worst_guide_position = guide_position;
        }

        const std::size_t lower_index =
            sample_index > 0 ? sample_index - 1 : sample_index;
        const std::size_t upper_index =
            sample_index + 1 < progress_mapping.size()
                ? sample_index + 1
                : sample_index;
        const Eigen::Vector2d curve_direction =
            (progress_mapping[upper_index].position -
             progress_mapping[lower_index].position)
                .head<2>();
        double guide_heading = 0.0;
        if (curve_direction.allFinite() &&
            curve_direction.squaredNorm() > 1e-12 &&
            avoidance_guide_heading_at_s(sample.global_path_s,
                                         &guide_heading))
        {
          const double curve_heading =
              std::atan2(curve_direction.y(), curve_direction.x());
          const double cosine = std::clamp(
              std::cos(curve_heading - guide_heading), -1.0, 1.0);
          const double heading_error = std::acos(cosine);
          if (heading_error > max_avoidance_heading_error)
          {
            max_avoidance_heading_error = heading_error;
            worst_curve_heading = curve_heading;
            worst_guide_heading = guide_heading;
          }
        }
      }
      RCLCPP_INFO(
          node_->get_logger(),
          "Avoidance B-spline/composite-guide interval diagnostics: max deviation=%.3f m, curve=[%.2f, %.2f, %.2f], guide=[%.2f, %.2f, %.2f], max heading error=%.1f deg (curve=%.1f, guide=%.1f)",
          max_avoidance_guide_deviation, worst_curve_position.x(),
          worst_curve_position.y(), worst_curve_position.z(),
          worst_guide_position.x(), worst_guide_position.y(),
          worst_guide_position.z(),
          max_avoidance_heading_error * 57.29577951308232,
          worst_curve_heading * 57.29577951308232,
          worst_guide_heading * 57.29577951308232);
      if (!std::isfinite(max_avoidance_guide_deviation))
        return false;
      if (max_avoidance_guide_deviation >
          effective_guide_deviation)
      {
        RCLCPP_INFO(
            node_->get_logger(),
            "Smooth avoidance intentionally differs %.3f m from the A-star search polyline inside collision intervals (reference scale %.3f m)",
            max_avoidance_guide_deviation,
            effective_guide_deviation);
      }

      double max_non_collision_deviation = 0.0;
      // 三次B样条的一个局部转向会影响相邻约三个控制点。若只把A*锚点
      // 之间的狭窄区间视为“允许绕障”，平滑曲线刚越过锚点就会被参考
      // 贴合阈值截断，转向只能挤在障碍区内部完成。按三次B样条支撑宽度
      // 在两端各留出过渡距离，让转向逐渐展开；更远处仍严格贴合有序
      // 全局参考，最终完整机身碰撞检查也不会因此放宽。
      const double avoidance_transition_distance =
          3.0 * pp_.ctrl_pt_dist;
      for (const auto &sample : progress_mapping)
      {
        if (sample.global_path_s <= reference_start_s + 1e-6)
          continue;  // 允许真实当前位置到已确认路径进度点的短接入段。
        const bool inside_avoidance_interval = std::any_of(
            resolved_avoidance_intervals.begin(),
            resolved_avoidance_intervals.end(),
            [&](const ResolvedAvoidanceInterval &interval) {
              return sample.global_path_s >=
                         interval.entry_global_path_s -
                             avoidance_transition_distance - 1e-6 &&
                     sample.global_path_s <=
                         interval.exit_global_path_s +
                             avoidance_transition_distance + 1e-6;
            });
        if (inside_avoidance_interval)
          continue;
        Eigen::Vector3d reference_position;
        if (!reference_position_at_s(sample.global_path_s,
                                     &reference_position))
          return false;
        max_non_collision_deviation = std::max(
            max_non_collision_deviation,
            (sample.position - reference_position).norm());
      }
      max_reference_deviation = max_non_collision_deviation;
      if (max_non_collision_deviation >
          effective_reference_deviation)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Avoidance B-spline deviates %.3f m outside collision intervals (limit %.3f m)",
                    max_non_collision_deviation,
                    effective_reference_deviation);
        return false;
      }
    }

    double measured_merge_curvature = 0.0;
    const bool obstacle_overlaps_merge_segment =
        branch == LocalPlanningBranch::AVOID_OBSTACLE &&
        std::any_of(anchored_collision_intervals.begin(),
                    anchored_collision_intervals.end(),
                    [&](const ReferenceCollisionInterval &interval) {
                      return interval.entry_global_path_s <=
                                 merge_end_global_s + 1e-6 &&
                             interval.exit_global_path_s >=
                                 reference_start_s - 1e-6;
                    });
    if (std::isfinite(maximum_merge_curvature) &&
        maximum_merge_curvature > 0.0 &&
        std::isfinite(merge_end_global_s) &&
        merge_end_global_s > reference_start_s + 1e-6 &&
        !obstacle_overlaps_merge_segment)
    {
      measured_merge_curvature =
          maximumMergeCurvature(progress_mapping, merge_end_global_s);
      if (!std::isfinite(measured_merge_curvature))
      {
        RCLCPP_ERROR(node_->get_logger(),
                     "Unable to calculate finite curvature for the final merge segment");
        return false;
      }
      if (measured_merge_curvature > maximum_merge_curvature + 1e-6)
      {
        RCLCPP_WARN(
            node_->get_logger(),
            "Final merge curvature %.3f rad/m exceeds limit %.3f rad/m at C global_s=%.3f",
            measured_merge_curvature, maximum_merge_curvature,
            merge_end_global_s);
        LocalTrajectoryPlanResult result;
        result.status =
            LocalTrajectoryPlanStatus::MERGE_CURVATURE_EXCEEDED;
        result.maximum_merge_curvature = measured_merge_curvature;
        return result;
      }
    }
    else if (obstacle_overlaps_merge_segment)
    {
      RCLCPP_INFO(
          node_->get_logger(),
          "Merge curvature retry skipped because an obstacle-avoidance interval overlaps A-to-C; final collision validation remains mandatory");
    }

    visualization_->displayInitPathList(local_reference_path_sample_points, 0.2, 0);
    visualization_->displayAStarList(a_star_paths, 0);
    visualization_->displayInitialControlPoints(initial_control_points, 0);
    visualization_->displayReboundControlPoints(rebound_control_points, 0);
    visualization_->displayOptimizedControlPoints(position_traj.getControlPoint(), 0);

    updateTrajInfo(position_traj, node_->now());
    local_data_.progress_mapping_ = progress_mapping;
    local_data_.planning_branch_ = branch;
    local_data_.reference_start_s_ = ordered_reference.front().global_path_s;
    local_data_.reference_end_s_ = ordered_reference.back().global_path_s;
    continuous_failures_count_ = 0;
    RCLCPP_INFO(
        node_->get_logger(),
        "Complete-reference local trajectory accepted: branch=%s, smoothness=%d, mode=%s, smooth_mult=%.2f, reference_mult=%.2f, deviation_limit=%.3f m, transition_extension=%.2f m, samples=%zu, max deviation=%.3f m, max merge curvature=%.3f rad/m",
        branch == LocalPlanningBranch::FOLLOW_GLOBAL_REFERENCE ? "DIRECT"
                                                               : "AVOID",
        smoothness_profile.effective_level,
        avoidanceSmoothnessModeName(smoothness_profile),
        branch == LocalPlanningBranch::AVOID_OBSTACLE
            ? smoothness_profile.smoothness_multiplier
            : 1.0,
        branch == LocalPlanningBranch::AVOID_OBSTACLE
            ? smoothness_profile.reference_multiplier
            : 1.0,
        branch == LocalPlanningBranch::AVOID_OBSTACLE
            ? effective_reference_deviation
            : pp_.max_reference_path_deviation_,
        branch == LocalPlanningBranch::AVOID_OBSTACLE
            ? smoothness_profile.transition_extension
            : 0.0,
        ordered_reference.size(), max_reference_deviation,
        measured_merge_curvature);
    LocalTrajectoryPlanResult result(true);
    result.maximum_merge_curvature = measured_merge_curvature;
    return result;
  }

  LocalTrajectoryPlanResult
  class2_scanplanner_manager::planLegacyTwoPointAvoidance(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const Eigen::Vector3d &target_pt,
      const Eigen::Vector3d &target_vel, const double start_global_s,
      const double target_global_s, const bool unknown_is_obstacle,
      const bool enforce_exact_start_boundary)
  {
    if (!std::isfinite(start_global_s) || !std::isfinite(target_global_s) ||
        target_global_s <= start_global_s + 1e-6 ||
        !start_pt.allFinite() || !start_vel.allFinite() ||
        !start_acc.allFinite() || !target_pt.allFinite() ||
        !target_vel.allFinite())
      return false;

    // 丝滑度10恢复为旧版双点避障语义：局部规划器只接收当前位置状态
    // 和局部目标状态，由reboundReplan内部根据占据栅格执行A*及B样条
    // 优化。这里不再附加完整参考段、参考偏差或最终矩形走廊等后置门限；
    // 只要双点+A*求解成功，就提交并发布完整局部轨迹。
    if (bspline_optimizer_rebound_->a_star_)
      bspline_optimizer_rebound_->a_star_->setUnknownAsObstacle(
          unknown_is_obstacle);
    bspline_optimizer_rebound_->setAcceptAdjustedAStarEndpoints(true);
    const bool planning_succeeded = reboundReplan(
        start_pt, start_vel, start_acc, target_pt, target_vel, true, false,
        enforce_exact_start_boundary);
    bspline_optimizer_rebound_->setAcceptAdjustedAStarEndpoints(false);
    if (!planning_succeeded)
      return false;

    std::size_t sample_count = 0;
    if (!conservativeSpatialSampleCount(
            local_data_.position_traj_, 0.02, 200000, &sample_count) ||
        sample_count < 1)
      return false;

    const double duration = local_data_.position_traj_.getTimeSum();
    std::vector<LocalPathProgressSample> mapping;
    mapping.reserve(sample_count + 1);
    double local_path_s = 0.0;
    Eigen::Vector3d previous =
        local_data_.position_traj_.evaluateDeBoorT(0.0);
    for (std::size_t index = 0; index <= sample_count; ++index)
    {
      const double ratio = static_cast<double>(index) /
                           static_cast<double>(sample_count);
      const Eigen::Vector3d position =
          local_data_.position_traj_.evaluateDeBoorT(duration * ratio);
      if (!position.allFinite())
        return false;
      if (index > 0)
        local_path_s += (position - previous).norm();
      previous = position;
      mapping.push_back({position, local_path_s, start_global_s});
    }
    if (mapping.size() < 2 || !std::isfinite(local_path_s) ||
        local_path_s <= 1e-6)
      return false;
    for (auto &sample : mapping)
    {
      const double arc_ratio =
          std::clamp(sample.local_path_s / local_path_s, 0.0, 1.0);
      sample.global_path_s =
          start_global_s + arc_ratio * (target_global_s - start_global_s);
    }
    mapping.front().global_path_s = start_global_s;
    mapping.back().global_path_s = target_global_s;

    local_data_.progress_mapping_ = std::move(mapping);
    local_data_.planning_branch_ = LocalPlanningBranch::AVOID_OBSTACLE;
    local_data_.reference_start_s_ = start_global_s;
    local_data_.reference_end_s_ = target_global_s;
    RCLCPP_INFO(
        node_->get_logger(),
        "Legacy two-point local trajectory accepted: smoothness=10, mode=LEGACY_TWO_POINT, start_s=%.3f, target_s=%.3f",
        start_global_s, target_global_s);
    return LocalTrajectoryPlanResult(true);
  }

  bool class2_scanplanner_manager::truncateLocalTrajectoryAtTime(
      const double stop_time)
  {
    if (!node_ || !std::isfinite(stop_time) || stop_time <= 1e-6)
      return false;

    struct2_LocalTrajData original = local_data_;
    const double original_duration = original.position_traj_.getTimeSum();
    if (!std::isfinite(original_duration) || original_duration <= 0.0 ||
        stop_time >= original_duration - 1e-6 ||
        original.progress_mapping_.size() < 2)
    {
      return false;
    }

    // 以不超过5cm的原轨迹样本重建前缀。所有样本位置和前缀两端速度
    // 都作为严格等式，因此发布的B样条与已经检查过的原轨迹前缀保持
    // 一致；按用户要求不再对该截取结果重复执行矩形走廊检查。
    std::size_t full_sample_count = 0;
    if (!conservativeSpatialSampleCount(
            original.position_traj_, 0.05, 200000, &full_sample_count))
      return false;
    const std::size_t prefix_interval_count = std::max<std::size_t>(
        3, static_cast<std::size_t>(std::ceil(
               static_cast<double>(full_sample_count) * stop_time /
               original_duration)));
    if (prefix_interval_count > 200000)
      return false;

    const double sample_interval =
        stop_time / static_cast<double>(prefix_interval_count);
    if (!std::isfinite(sample_interval) || sample_interval <= 1e-9)
      return false;

    std::vector<Eigen::Vector3d> prefix_points;
    prefix_points.reserve(prefix_interval_count + 1);
    for (std::size_t index = 0; index <= prefix_interval_count; ++index)
    {
      const double time =
          stop_time * static_cast<double>(index) /
          static_cast<double>(prefix_interval_count);
      const Eigen::Vector3d position =
          original.position_traj_.evaluateDeBoorT(time);
      if (!position.allFinite())
        return false;
      prefix_points.push_back(position);
    }

    const Eigen::Vector3d start_velocity =
        original.velocity_traj_.evaluateDeBoorT(0.0);
    const Eigen::Vector3d end_velocity =
        original.velocity_traj_.evaluateDeBoorT(stop_time);
    if (!start_velocity.allFinite() || !end_velocity.allFinite())
      return false;

    Eigen::MatrixXd control_points;
    if (!UniformBspline::parameterizeToBsplineExactPoints(
            sample_interval, prefix_points, start_velocity, end_velocity,
            control_points))
    {
      return false;
    }
    UniformBspline prefix_trajectory(control_points, 3, sample_interval);
    const double prefix_duration = prefix_trajectory.getTimeSum();
    if (!std::isfinite(prefix_duration) || prefix_duration <= 0.0)
      return false;

    const auto global_s_at_original_local_s =
        [&](double local_path_s) {
          local_path_s = std::clamp(
              local_path_s, 0.0,
              original.progress_mapping_.back().local_path_s);
          const auto upper = std::upper_bound(
              original.progress_mapping_.begin(),
              original.progress_mapping_.end(), local_path_s,
              [](double value, const LocalPathProgressSample &sample) {
                return value < sample.local_path_s;
              });
          if (upper == original.progress_mapping_.begin())
            return original.progress_mapping_.front().global_path_s;
          if (upper == original.progress_mapping_.end())
            return original.progress_mapping_.back().global_path_s;
          const auto lower = std::prev(upper);
          const double length = upper->local_path_s - lower->local_path_s;
          const double ratio = length > 1e-9
                                   ? (local_path_s - lower->local_path_s) /
                                         length
                                   : 0.0;
          return lower->global_path_s +
                 ratio * (upper->global_path_s - lower->global_path_s);
        };

    std::vector<LocalPathProgressSample> prefix_mapping;
    prefix_mapping.reserve(prefix_interval_count + 1);
    double prefix_local_s = 0.0;
    Eigen::Vector3d previous =
        prefix_trajectory.evaluateDeBoorT(0.0);
    for (std::size_t index = 0; index <= prefix_interval_count; ++index)
    {
      const double time =
          prefix_duration * static_cast<double>(index) /
          static_cast<double>(prefix_interval_count);
      const Eigen::Vector3d position =
          prefix_trajectory.evaluateDeBoorT(time);
      if (!position.allFinite())
        return false;
      if (index > 0)
        prefix_local_s += (position - previous).norm();
      previous = position;
      prefix_mapping.push_back(
          {position, prefix_local_s,
           global_s_at_original_local_s(prefix_local_s)});
    }
    if (prefix_mapping.size() < 2 || !std::isfinite(prefix_local_s) ||
        prefix_local_s <= 1e-6)
      return false;

    updateTrajInfo(prefix_trajectory, node_->now());
    local_data_.progress_mapping_ = std::move(prefix_mapping);
    local_data_.planning_branch_ = original.planning_branch_;
    local_data_.reference_start_s_ = original.reference_start_s_;
    local_data_.reference_end_s_ =
        local_data_.progress_mapping_.back().global_path_s;
    return true;
  }

  bool class2_scanplanner_manager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), node_->now());

    return true;
  }

  bool class2_scanplanner_manager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel,
                                                  const Eigen::Vector3d &end_acc, bool closed_loop)
  {

    // generate global reference trajectory

    if (waypoints.empty() || !start_pos.allFinite() || !start_vel.allFinite() ||
        !start_acc.allFinite() || !end_vel.allFinite() || !end_acc.allFinite() ||
        !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0)
      return false;

    vector<Eigen::Vector3d> route_points;
    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      if (!waypoints[wp_i].allFinite())
      {
        RCLCPP_ERROR(node_->get_logger(), "Global waypoint %zu is not finite", wp_i);
        return false;
      }
      if (route_points.empty() || (waypoints[wp_i] - route_points.back()).norm() > 1e-4)
        route_points.push_back(waypoints[wp_i]);
    }

    if (route_points.size() < 2)
      return false;

    // 永久路径只来自上游全局路径；当前位置到路径首点的临时接入不能改变
    // 全局拓扑、总长度、闭环圈数或“贪吃蛇”进度。
    vector<Eigen::Vector3d> route_geometry_points = route_points;
    if (closed_loop)
    {
      const double seam_distance =
          (route_geometry_points.front() - route_geometry_points.back()).norm();
      if (seam_distance > 1e-4)
        route_geometry_points.push_back(route_geometry_points.front());
      else
        route_geometry_points.back() = route_geometry_points.front();
    }

    vector<Eigen::Vector3d> resampled_20cm_globalpath_points;
    vector<double> resampled_20cm_globalpath_arc_lengths;
    GlobalPathResamplingStatistics statistics;
    GlobalPathProgressData new_global_path_progress;
    if (!resampleGlobalPath(route_geometry_points,
                            pp_.global_path_resample_spacing_,
                            resampled_20cm_globalpath_points,
                            &statistics,
                            &resampled_20cm_globalpath_arc_lengths) ||
        !new_global_path_progress.initialize(route_geometry_points, closed_loop) ||
        !new_global_path_progress.setProgressCheckpoints(
            resampled_20cm_globalpath_points, resampled_20cm_globalpath_arc_lengths))
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to resample global waypoint path");
      return false;
    }

    RCLCPP_INFO(node_->get_logger(),
                "Global path resampled: %zu -> %zu points, target=%.3f m, average=%.3f m, min=%.3f m, max=%.3f m",
                route_points.size(), resampled_20cm_globalpath_points.size(),
                pp_.global_path_resample_spacing_, statistics.average_spacing,
                statistics.minimum_spacing, statistics.maximum_spacing);

    vector<Eigen::Vector3d> trajectory_points = resampled_20cm_globalpath_points;
    if ((start_pos - trajectory_points.front()).norm() > 1e-4)
      trajectory_points.insert(trajectory_points.begin(), start_pos);

    // write position matrix
    int pt_num = trajectory_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = trajectory_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    if (!pos.allFinite() || !time.allFinite() || (time.array() <= 1e-6).any())
    {
      RCLCPP_ERROR(node_->get_logger(), "Global waypoint trajectory contains invalid points or segment times");
      return false;
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minJerkTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = node_->now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    if (!std::isfinite(global_data_.global_duration_) || global_data_.global_duration_ <= 1e-6 ||
        !global_data_.global_traj_.evaluate(0.0).allFinite() ||
        !global_data_.global_traj_.evaluate(global_data_.global_duration_).allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Generated global waypoint trajectory is not finite");
      return false;
    }

    global_path_progress_ = std::move(new_global_path_progress);

    return true;
  }

  bool class2_scanplanner_manager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    if (!start_pos.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
        !end_pos.allFinite() || !end_vel.allFinite() || !end_acc.allFinite() ||
        !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0 ||
        (end_pos - start_pos).norm() <= 1e-6)
      return false;

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    if (!pos.allFinite() || !time.allFinite() || (time.array() <= 1e-6).any())
    {
      RCLCPP_ERROR(node_->get_logger(), "Global trajectory contains invalid points or segment times");
      return false;
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minJerkTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = node_->now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    if (!std::isfinite(global_data_.global_duration_) || global_data_.global_duration_ <= 1e-6 ||
        !global_data_.global_traj_.evaluate(0.0).allFinite() ||
        !global_data_.global_traj_.evaluate(global_data_.global_duration_).allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Generated global trajectory is not finite");
      return false;
    }

    return true;
  }

  bool class2_scanplanner_manager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_rebound_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  bool class2_scanplanner_manager::conservativeSpatialSampleCount(
      UniformBspline position_traj, const double maximum_curve_step,
      const std::size_t maximum_sample_count, std::size_t *sample_count,
      double *maximum_speed_bound)
  {
    if (sample_count)
      *sample_count = 0;
    if (maximum_speed_bound)
      *maximum_speed_bound = 0.0;
    const double duration = position_traj.getTimeSum();
    if (!sample_count || !std::isfinite(duration) || duration <= 0.0 ||
        !std::isfinite(maximum_curve_step) || maximum_curve_step <= 0.0 ||
        maximum_sample_count < 2)
    {
      return false;
    }

    UniformBspline velocity_trajectory = position_traj.getDerivative();
    const Eigen::MatrixXd velocity_control_points =
        velocity_trajectory.getControlPoint();
    if (velocity_control_points.rows() != 3 ||
        velocity_control_points.cols() == 0 ||
        !velocity_control_points.allFinite())
    {
      return false;
    }

    double speed_bound = 0.0;
    for (Eigen::Index column = 0;
         column < velocity_control_points.cols(); ++column)
    {
      speed_bound = std::max(speed_bound,
                             velocity_control_points.col(column).norm());
    }
    const double requested_count =
        std::ceil(duration * speed_bound / maximum_curve_step);
    if (!std::isfinite(speed_bound) || !std::isfinite(requested_count) ||
        requested_count > static_cast<double>(maximum_sample_count))
    {
      return false;
    }

    *sample_count = std::max<std::size_t>(
        2, static_cast<std::size_t>(std::max(1.0, requested_count)));
    if (maximum_speed_bound)
      *maximum_speed_bound = speed_bound;
    return true;
  }

  void class2_scanplanner_manager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  bool class2_scanplanner_manager::checkDynamicFeasibility(UniformBspline position_traj)
  {
    UniformBspline vel_traj = position_traj.getDerivative();
    UniformBspline acc_traj = vel_traj.getDerivative();
    const double duration = position_traj.getTimeSum();
    const double sample_dt = std::max(0.01, std::min(0.05, duration / 50.0));
    const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;

    if (!std::isfinite(duration) || duration <= 0.0 || !std::isfinite(sample_dt) || sample_dt <= 0.0 ||
        !std::isfinite(vel_limit) || !std::isfinite(acc_limit))
    {
      RCLCPP_WARN(node_->get_logger(), "Dynamic feasibility received invalid trajectory limits");
      return false;
    }

    const std::size_t sample_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(duration / sample_dt)));
    for (std::size_t sample_index = 0; sample_index <= sample_count;
         ++sample_index)
    {
      const double tc = duration * static_cast<double>(sample_index) /
                        static_cast<double>(sample_count);
      Eigen::Vector3d vel = vel_traj.evaluateDeBoorT(tc);
      if (!vel.allFinite() || vel.norm() > vel_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: velocity at t=%.3f is %.3f > %.3f",
                    tc, vel.norm(), vel_limit);
        return false;
      }

      Eigen::Vector3d acc = acc_traj.evaluateDeBoorT(tc);
      if (!acc.allFinite() || acc.norm() > acc_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: acceleration at t=%.3f is %.3f > %.3f",
                    tc, acc.norm(), acc_limit);
        return false;
      }
    }

    return true;
  }

  double class2_scanplanner_manager::requiredDynamicTimeScale(
      UniformBspline position_traj) const
  {
    const double duration = position_traj.getTimeSum();
    const double velocity_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    const double acceleration_limit = pp_.max_acc_ + pp_.acc_tolerance_;
    if (!std::isfinite(duration) || duration <= 0.0 ||
        !std::isfinite(velocity_limit) || velocity_limit <= 0.0 ||
        !std::isfinite(acceleration_limit) || acceleration_limit <= 0.0)
    {
      return std::numeric_limits<double>::infinity();
    }

    UniformBspline velocity_traj = position_traj.getDerivative();
    UniformBspline acceleration_traj = velocity_traj.getDerivative();
    const double sample_dt = std::max(0.005, std::min(0.02, duration / 200.0));
    double maximum_velocity = 0.0;
    double maximum_acceleration = 0.0;
    const std::size_t sample_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(duration / sample_dt)));
    for (std::size_t sample_index = 0; sample_index <= sample_count;
         ++sample_index)
    {
      const double checked_time =
          duration * static_cast<double>(sample_index) /
          static_cast<double>(sample_count);
      const Eigen::Vector3d velocity =
          velocity_traj.evaluateDeBoorT(checked_time);
      const Eigen::Vector3d acceleration =
          acceleration_traj.evaluateDeBoorT(checked_time);
      if (!velocity.allFinite() || !acceleration.allFinite())
        return std::numeric_limits<double>::infinity();
      maximum_velocity = std::max(maximum_velocity, velocity.norm());
      maximum_acceleration = std::max(maximum_acceleration,
                                      acceleration.norm());
    }

    // 轨迹时间放大r后，速度按1/r下降，加速度按1/r²下降。
    return std::max(
        1.0,
        std::max(maximum_velocity / velocity_limit,
                 std::sqrt(maximum_acceleration / acceleration_limit)));
  }

  bool class2_scanplanner_manager::validateWholeTrajectory(
      UniformBspline position_traj, bool unknown_is_obstacle) const
  {
    if (!grid_map_)
      return false;
    const double duration = position_traj.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0)
      return false;
    UniformBspline velocity_traj = position_traj.getDerivative();
    const double sample_dt = std::max(0.01, std::min(0.03, duration / 250.0));
    const std::size_t sample_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(duration / sample_dt)));
    // 静止起步时t=0速度可能严格为0，不能把双圆柱姿态默认成map +X。
    // 先用实际B样条的第一个非零小段初始化方向，之后再由速度连续更新。
    const Eigen::Vector3d initial_position =
        position_traj.evaluateDeBoorT(0.0);
    const Eigen::Vector3d initial_probe = position_traj.evaluateDeBoorT(
        duration / static_cast<double>(sample_count));
    if (!initial_position.allFinite() || !initial_probe.allFinite())
      return false;
    const Eigen::Vector2d initial_direction =
        (initial_probe - initial_position).head<2>();
    double last_yaw = initial_direction.squaredNorm() > 1e-10
                          ? std::atan2(initial_direction.y(),
                                      initial_direction.x())
                          : 0.0;
    for (std::size_t sample_index = 0; sample_index <= sample_count;
         ++sample_index)
    {
      const double checked_time =
          duration * static_cast<double>(sample_index) /
          static_cast<double>(sample_count);
      const Eigen::Vector3d position = position_traj.evaluateDeBoorT(checked_time);
      const Eigen::Vector3d velocity = velocity_traj.evaluateDeBoorT(checked_time);
      if (!position.allFinite() || !velocity.allFinite())
        return false;
      if (velocity.head<2>().norm() > 1e-5)
        last_yaw = std::atan2(velocity.y(), velocity.x());
      if (grid_map_->getInflateOccupancy(position, last_yaw) != 0)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Full trajectory collision validation failed at t=%.3f [%.2f, %.2f, %.2f]",
                    checked_time, position.x(), position.y(), position.z());
        return false;
      }
      if (unknown_is_obstacle)
      {
        const auto raw_state = grid_map_->queryRawVoxel(position);
        if (raw_state == class4_GridMap3D::RawVoxelState::UNKNOWN ||
            raw_state == class4_GridMap3D::RawVoxelState::OUTSIDE)
        {
          RCLCPP_WARN(node_->get_logger(),
                      "Full trajectory known-space validation failed at t=%.3f [%.2f, %.2f, %.2f]",
                      checked_time, position.x(), position.y(), position.z());
          return false;
        }
      }
    }
    return true;
  }

  double class2_scanplanner_manager::maximumOrderedReferenceDeviation(
      UniformBspline position_traj,
      const std::vector<LocalReferenceSample> &reference_samples) const
  {
    if (reference_samples.size() < 2)
      return std::numeric_limits<double>::infinity();
    const double duration = position_traj.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0)
      return std::numeric_limits<double>::infinity();

    // B样条导数仍是B样条，其速度始终位于速度控制点的凸包内；因此速度
    // 控制点最大模长是整条曲线速度的保守上界。用它保证相邻验收采样之间
    // 的曲线弧长不超过1cm，避免只在稀疏采样点满足偏差、两点之间却越界。
    UniformBspline velocity_traj = position_traj.getDerivative();
    const Eigen::MatrixXd velocity_control_points =
        velocity_traj.getControlPoint();
    if (velocity_control_points.rows() != 3 ||
        velocity_control_points.cols() == 0 ||
        !velocity_control_points.allFinite())
    {
      return std::numeric_limits<double>::infinity();
    }
    double maximum_speed_bound = 0.0;
    for (Eigen::Index column = 0;
         column < velocity_control_points.cols(); ++column)
    {
      maximum_speed_bound = std::max(
          maximum_speed_bound,
          velocity_control_points.col(column).norm());
    }
    if (!std::isfinite(maximum_speed_bound))
      return std::numeric_limits<double>::infinity();
    const double speed_based_sample_count = std::ceil(
        duration * maximum_speed_bound /
        kMaximumGuideValidationCurveStep);
    constexpr double kMaximumMappingSampleCount = 200000.0;
    if (!std::isfinite(speed_based_sample_count) ||
        speed_based_sample_count > kMaximumMappingSampleCount)
    {
      return std::numeric_limits<double>::infinity();
    }
    const std::size_t sample_count = std::max<std::size_t>(
        {120, reference_samples.size() * 6,
         static_cast<std::size_t>(std::max(1.0,
                                           speed_based_sample_count))});
    std::vector<Eigen::Vector3d> curve_points;
    curve_points.reserve(sample_count + 1);
    for (std::size_t sample_index = 0; sample_index <= sample_count; ++sample_index)
    {
      const double ratio = static_cast<double>(sample_index) / sample_count;
      const Eigen::Vector3d position =
          position_traj.evaluateDeBoorT(duration * ratio);
      if (!position.allFinite())
        return std::numeric_limits<double>::infinity();
      curve_points.push_back(position);
    }

    std::vector<OrderedGuideProjection> projections;
    if (!projectCurveOntoOrderedGuide(
            curve_points, reference_samples,
            pp_.mapping_max_guide_progress_ratio_,
            pp_.mapping_forward_slack_,
            std::numeric_limits<double>::max() / 4.0, &projections))
      return std::numeric_limits<double>::infinity();

    double maximum_deviation = 0.0;
    for (const auto &projection : projections)
      maximum_deviation = std::max(maximum_deviation,
                                   projection.lateral_distance);
    return maximum_deviation;
  }

  std::vector<LocalReferenceSample>
  class2_scanplanner_manager::buildAvoidanceProgressGuide(
      const std::vector<LocalReferenceSample> &reference_samples,
      const std::vector<ResolvedAvoidanceInterval> &avoidance_intervals) const
  {
    if (reference_samples.size() < 2 || avoidance_intervals.empty())
      return {};

    const double start_s = reference_samples.front().global_path_s;
    const double end_s = reference_samples.back().global_path_s;
    if (!std::isfinite(start_s) || !std::isfinite(end_s) ||
        end_s <= start_s + 1e-6)
      return {};

    const auto sample_at_s = [&](double target_s) {
      target_s = std::clamp(target_s, start_s, end_s);
      auto upper = std::upper_bound(
          reference_samples.begin(), reference_samples.end(), target_s,
          [](double value, const LocalReferenceSample &sample) {
            return value < sample.global_path_s;
          });
      if (upper == reference_samples.begin())
        return reference_samples.front();
      if (upper == reference_samples.end())
        return reference_samples.back();
      const auto lower = std::prev(upper);
      const double ds = upper->global_path_s - lower->global_path_s;
      const double ratio = ds > 1e-9
                               ? (target_s - lower->global_path_s) / ds
                               : 0.0;
      LocalReferenceSample sample;
      sample.position = lower->position +
                        ratio * (upper->position - lower->position);
      sample.tangent = lower->tangent +
                       ratio * (upper->tangent - lower->tangent);
      if (sample.tangent.norm() > 1e-9)
        sample.tangent.normalize();
      sample.global_path_s = target_s;
      sample.reference_time = lower->reference_time +
                              ratio * (upper->reference_time -
                                       lower->reference_time);
      return sample;
    };

    std::vector<LocalReferenceSample> guide;
    const auto append = [&](const LocalReferenceSample &sample,
                            std::vector<LocalReferenceSample> *output) {
      if (!sample.position.allFinite() ||
          !sample.tangent.allFinite() ||
          !std::isfinite(sample.global_path_s) ||
          !std::isfinite(sample.reference_time))
        return false;
      if (!output->empty() &&
          sample.global_path_s + 1e-6 < output->back().global_path_s)
        return false;
      if (!output->empty() &&
          (sample.position - output->back().position).norm() <= 1e-6 &&
          std::abs(sample.global_path_s - output->back().global_path_s) <=
              1e-6)
        return true;
      output->push_back(sample);
      return true;
    };

    std::size_t reference_index = 0;
    double previous_interval_end = start_s;
    for (const auto &interval : avoidance_intervals)
    {
      const double interval_begin = interval.entry_global_path_s;
      const double interval_end = interval.exit_global_path_s;
      const auto &path = interval.a_star_path;
      if (!std::isfinite(interval_begin) || !std::isfinite(interval_end) ||
          interval_begin < start_s - 1e-6 ||
          interval_end > end_s + 1e-6 ||
          interval_begin < previous_interval_end - 1e-6 ||
          interval_end <= interval_begin + 1e-6 || path.size() < 2 ||
          !allPointsFinite(path) ||
          !interval.entry_anchor.allFinite() ||
          !interval.exit_anchor.allFinite() ||
          (path.front() - interval.entry_anchor).norm() > 1e-5 ||
          (path.back() - interval.exit_anchor).norm() > 1e-5)
        return {};

      while (reference_index < reference_samples.size() &&
             reference_samples[reference_index].global_path_s <
                 interval_begin - 1e-6)
      {
        if (!append(reference_samples[reference_index], &guide))
          return {};
        ++reference_index;
      }
      LocalReferenceSample entry_sample = sample_at_s(interval_begin);
      entry_sample.position = interval.entry_anchor;
      if (!append(entry_sample, &guide))
        return {};

      std::vector<double> path_arc(path.size(), 0.0);
      for (std::size_t index = 1; index < path.size(); ++index)
      {
        if (!path[index].allFinite())
          return {};
        const double segment_length =
            (path[index] - path[index - 1]).norm();
        if (!std::isfinite(segment_length))
          return {};
        path_arc[index] = path_arc[index - 1] + segment_length;
      }
      if (!std::isfinite(path_arc.back()) || path_arc.back() <= 1e-6)
        return {};
      for (std::size_t index = 0; index < path.size(); ++index)
      {
        LocalReferenceSample sample;
        sample.position = path[index];
        const double ratio = path_arc[index] / path_arc.back();
        sample.global_path_s = interval_begin +
                               ratio * (interval_end - interval_begin);
        if (index + 1 < path.size())
          sample.tangent = path[index + 1] - path[index];
        else
          sample.tangent = path[index] - path[index - 1];
        if (sample.tangent.norm() > 1e-9)
          sample.tangent.normalize();
        sample.reference_time =
            (sample.global_path_s - start_s) / pp_.max_vel_;
        if (!append(sample, &guide))
          return {};
      }
      LocalReferenceSample exit_sample = sample_at_s(interval_end);
      exit_sample.position = interval.exit_anchor;
      if (!append(exit_sample, &guide))
        return {};
      while (reference_index < reference_samples.size() &&
             reference_samples[reference_index].global_path_s <=
                 interval_end + 1e-6)
        ++reference_index;
      previous_interval_end = interval_end;
    }
    while (reference_index < reference_samples.size())
    {
      if (!append(reference_samples[reference_index], &guide))
        return {};
      ++reference_index;
    }
    if (guide.size() < 2 ||
        std::abs(guide.front().global_path_s - start_s) > 1e-6 ||
        std::abs(guide.back().global_path_s - end_s) > 1e-6)
      return {};
    return guide;
  }

  std::vector<LocalPathProgressSample>
  class2_scanplanner_manager::buildLocalProgressMapping(
      UniformBspline position_traj,
      const std::vector<LocalReferenceSample> &reference_samples) const
  {
    std::vector<LocalPathProgressSample> mapping;
    if (reference_samples.size() < 2)
      return mapping;
    const double duration = position_traj.getTimeSum();
    if (!std::isfinite(duration) || duration <= 0.0)
      return mapping;

    UniformBspline velocity_traj = position_traj.getDerivative();
    const Eigen::MatrixXd velocity_control_points =
        velocity_traj.getControlPoint();
    if (velocity_control_points.rows() != 3 ||
        velocity_control_points.cols() == 0 ||
        !velocity_control_points.allFinite())
    {
      return {};
    }
    double maximum_speed_bound = 0.0;
    for (Eigen::Index column = 0;
         column < velocity_control_points.cols(); ++column)
    {
      maximum_speed_bound = std::max(
          maximum_speed_bound,
          velocity_control_points.col(column).norm());
    }
    if (!std::isfinite(maximum_speed_bound))
      return {};
    const double speed_based_sample_count = std::ceil(
        duration * maximum_speed_bound /
        kMaximumGuideValidationCurveStep);
    constexpr double kMaximumMappingSampleCount = 200000.0;
    if (!std::isfinite(speed_based_sample_count) ||
        speed_based_sample_count > kMaximumMappingSampleCount)
    {
      return {};
    }
    const std::size_t sample_count = std::max<std::size_t>(
        {120, reference_samples.size() * 6,
         static_cast<std::size_t>(std::max(1.0,
                                           speed_based_sample_count))});
    std::vector<Eigen::Vector3d> curve_points;
    curve_points.reserve(sample_count + 1);
    std::vector<double> local_path_distances;
    local_path_distances.reserve(sample_count + 1);
    double local_path_s = 0.0;
    Eigen::Vector3d previous_position =
        position_traj.evaluateDeBoorT(0.0);
    for (std::size_t sample_index = 0; sample_index <= sample_count; ++sample_index)
    {
      const double ratio = static_cast<double>(sample_index) / sample_count;
      const Eigen::Vector3d position =
          position_traj.evaluateDeBoorT(duration * ratio);
      if (!position.allFinite())
      {
        mapping.clear();
        return mapping;
      }
      if (sample_index > 0)
        local_path_s += (position - previous_position).norm();
      previous_position = position;
      curve_points.push_back(position);
      local_path_distances.push_back(local_path_s);
    }

    std::vector<OrderedGuideProjection> projections;
    if (!projectCurveOntoOrderedGuide(
            curve_points, reference_samples,
            pp_.mapping_max_guide_progress_ratio_,
            pp_.mapping_forward_slack_,
            pp_.mapping_max_lateral_distance_, &projections) ||
        projections.size() != curve_points.size())
    {
      return {};
    }

    mapping.reserve(curve_points.size());
    for (std::size_t index = 0; index < curve_points.size(); ++index)
    {
      mapping.push_back({curve_points[index], local_path_distances[index],
                         projections[index].global_path_s});
    }
    // 每次重规划的新映射必须严格从已确认progress开始，并精确结束在本轮
    // target_s；不能因为采样投影余量让静止机器狗在换轨迹时自动吃点。
    mapping.front().global_path_s = reference_samples.front().global_path_s;
    mapping.back().global_path_s = reference_samples.back().global_path_s;
    return mapping;
  }

  double class2_scanplanner_manager::maximumMergeCurvature(
      const std::vector<LocalPathProgressSample> &progress_mapping,
      const double merge_end_global_s)
  {
    if (progress_mapping.size() < 3 || !std::isfinite(merge_end_global_s))
      return std::numeric_limits<double>::quiet_NaN();

    double merge_end_local_s = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t index = 1; index < progress_mapping.size(); ++index)
    {
      const auto &lower = progress_mapping[index - 1];
      const auto &upper = progress_mapping[index];
      if (!lower.position.allFinite() || !upper.position.allFinite() ||
          !std::isfinite(lower.local_path_s) ||
          !std::isfinite(upper.local_path_s) ||
          !std::isfinite(lower.global_path_s) ||
          !std::isfinite(upper.global_path_s) ||
          upper.local_path_s + 1e-9 < lower.local_path_s ||
          upper.global_path_s + 1e-9 < lower.global_path_s)
        return std::numeric_limits<double>::quiet_NaN();
      if (upper.global_path_s < merge_end_global_s - 1e-6)
        continue;
      const double global_span = upper.global_path_s - lower.global_path_s;
      const double ratio = global_span > 1e-9
                               ? std::clamp(
                                     (merge_end_global_s -
                                      lower.global_path_s) /
                                         global_span,
                                     0.0, 1.0)
                               : 1.0;
      merge_end_local_s = lower.local_path_s +
                          ratio * (upper.local_path_s - lower.local_path_s);
      break;
    }
    if (!std::isfinite(merge_end_local_s) || merge_end_local_s <= 0.0)
      return std::numeric_limits<double>::quiet_NaN();

    std::vector<Eigen::Vector3d> merge_points;
    merge_points.reserve(progress_mapping.size());
    double last_accepted_local_s = -std::numeric_limits<double>::infinity();
    constexpr double kMinimumCurvatureSampleSpacing = 0.005;
    for (const auto &sample : progress_mapping)
    {
      if (sample.local_path_s > merge_end_local_s + 1e-9)
        break;
      if (merge_points.empty() ||
          sample.local_path_s - last_accepted_local_s >=
              kMinimumCurvatureSampleSpacing)
      {
        merge_points.push_back(sample.position);
        last_accepted_local_s = sample.local_path_s;
      }
    }
    if (merge_points.empty() ||
        merge_end_local_s - last_accepted_local_s > 1e-4)
    {
      for (std::size_t index = 1; index < progress_mapping.size(); ++index)
      {
        const auto &lower = progress_mapping[index - 1];
        const auto &upper = progress_mapping[index];
        if (upper.local_path_s < merge_end_local_s - 1e-9)
          continue;
        const double local_span = upper.local_path_s - lower.local_path_s;
        const double ratio = local_span > 1e-9
                                 ? std::clamp(
                                       (merge_end_local_s -
                                        lower.local_path_s) /
                                           local_span,
                                       0.0, 1.0)
                                 : 0.0;
        merge_points.push_back(
            lower.position + ratio * (upper.position - lower.position));
        break;
      }
    }
    if (merge_points.size() < 3)
      return std::numeric_limits<double>::quiet_NaN();
    return maximumPlanarPolylineCurvature(merge_points, 1e-3);
  }

  void class2_scanplanner_manager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace codegroup_scanplanner
