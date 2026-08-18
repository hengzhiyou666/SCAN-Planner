#ifndef _PLAN_CONTAINER_H_
#define _PLAN_CONTAINER_H_

#include <Eigen/Eigen>
#include <vector>
#include <rclcpp/rclcpp.hpp>

#include <bspline_opt/uniform_bspline.h>
#include <traj_utils/polynomial_traj.h>

using std::vector;

namespace codegroup_scanplanner
{

  enum class LocalPlanningBranch
  {
    FOLLOW_GLOBAL_REFERENCE,
    AVOID_OBSTACLE
  };

  enum class LocalTrajectoryPlanStatus
  {
    SUCCESS,
    MERGE_CURVATURE_EXCEEDED,
    FAILED
  };

  struct LocalTrajectoryPlanResult
  {
    LocalTrajectoryPlanStatus status{LocalTrajectoryPlanStatus::FAILED};
    double maximum_merge_curvature{0.0};

    LocalTrajectoryPlanResult() = default;
    LocalTrajectoryPlanResult(bool success)
        : status(success ? LocalTrajectoryPlanStatus::SUCCESS
                         : LocalTrajectoryPlanStatus::FAILED)
    {
    }

    bool succeeded() const
    {
      return status == LocalTrajectoryPlanStatus::SUCCESS;
    }
  };

  struct LocalReferenceSample
  {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d tangent{Eigen::Vector3d::Zero()};
    double global_path_s{0.0};
    double reference_time{0.0};
  };

  struct LocalPathProgressSample
  {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    double local_path_s{0.0};
    double global_path_s{0.0};
  };

  struct ReferenceCollisionSample
  {
    Eigen::Vector3d center_position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d blocked_position{Eigen::Vector3d::Zero()};
    double global_path_s{0.0};
  };

  struct ReferenceCollisionInterval
  {
    double entry_global_path_s{0.0};
    double exit_global_path_s{0.0};
    Eigen::Vector3d entry_anchor{Eigen::Vector3d::Zero()};
    Eigen::Vector3d exit_anchor{Eigen::Vector3d::Zero()};
    bool has_entry_anchor{false};
    bool has_exit_anchor{false};
    std::vector<ReferenceCollisionSample> blocked_samples;
  };

  /**
   * @brief 已由A*成功解析的单个避障区间。
   *
   * 全局进度边界和安全锚点直接来自三维直通走廊检测；a_star_path按
   * entry_anchor到exit_anchor的顺序保存，并且首尾必须精确等于这两个
   * 锚点。该结构把拓扑进度与实际绕障路径绑定在一起，避免再用控制点
   * 索引或归一化控制点区间反推global_path_s。
   */
  struct ResolvedAvoidanceInterval
  {
    double entry_global_path_s{0.0};
    double exit_global_path_s{0.0};
    Eigen::Vector3d entry_anchor{Eigen::Vector3d::Zero()};
    Eigen::Vector3d exit_anchor{Eigen::Vector3d::Zero()};
    std::vector<Eigen::Vector3d> a_star_path;
  };

  class class3_GlobalTrajData
  {
  private:
  public:
    PolynomialTraj global_traj_;
    vector<UniformBspline> local_traj_;

    double global_duration_;
    rclcpp::Time global_start_time_;
    double local_start_time_, local_end_time_;
    double time_increase_;
    double last_time_inc_;
    double last_progress_time_;

    class3_GlobalTrajData(/* args */) {}

    ~class3_GlobalTrajData() {}

    bool localTrajReachTarget() { return fabs(local_end_time_ - global_duration_) < 0.1; }

    void setGlobalTraj(const PolynomialTraj &traj, const rclcpp::Time &time)
    {
      global_traj_ = traj;
      global_traj_.init();
      global_duration_ = global_traj_.getTimeSum();
      global_start_time_ = time;

      local_traj_.clear();
      local_start_time_ = -1;
      local_end_time_ = -1;
      time_increase_ = 0.0;
      last_time_inc_ = 0.0;
      last_progress_time_ = 0.0;
    }

    void setLocalTraj(UniformBspline traj, double local_ts, double local_te, double time_inc)
    {
      local_traj_.resize(3);
      local_traj_[0] = traj;
      local_traj_[1] = local_traj_[0].getDerivative();
      local_traj_[2] = local_traj_[1].getDerivative();

      local_start_time_ = local_ts;
      local_end_time_ = local_te;
      global_duration_ += time_inc;
      time_increase_ += time_inc;
      last_time_inc_ = time_inc;
    }

    Eigen::Vector3d getPosition(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluate(t - time_increase_ + last_time_inc_);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluate(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[0].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    Eigen::Vector3d getVelocity(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluateVel(t);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluateVel(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[1].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    Eigen::Vector3d getAcceleration(double t)
    {
      if (t >= -1e-3 && t <= local_start_time_)
      {
        return global_traj_.evaluateAcc(t);
      }
      else if (t >= local_end_time_ && t <= global_duration_ + 1e-3)
      {
        return global_traj_.evaluateAcc(t - time_increase_);
      }
      else
      {
        double tm, tmp;
        local_traj_[0].getTimeSpan(tm, tmp);
        return local_traj_[2].evaluateDeBoor(tm + t - local_start_time_);
      }
    }

    // get Bspline parameterization data of a local trajectory within a sphere
    // start_t: start time of the trajectory
    // dist_pt: distance between the discretized points
    void getTrajByRadius(const double &start_t, const double &des_radius, const double &dist_pt,
                         vector<Eigen::Vector3d> &point_set, vector<Eigen::Vector3d> &start_end_derivative,
                         double &dt, double &seg_duration)
    {
      double seg_length = 0.0; // length of the truncated segment
      double seg_time = 0.0;   // duration of the truncated segment
      double radius = 0.0;     // distance to the first point of the segment

      double delta = 0.2;
      Eigen::Vector3d first_pt = getPosition(start_t); // first point of the segment
      Eigen::Vector3d prev_pt = first_pt;              // previous point
      Eigen::Vector3d cur_pt;                          // current point

      // go forward until the traj exceed radius or global time

      while (radius < des_radius && seg_time < global_duration_ - start_t - 1e-3)
      {
        seg_time += delta;
        seg_time = min(seg_time, global_duration_ - start_t);

        cur_pt = getPosition(start_t + seg_time);
        seg_length += (cur_pt - prev_pt).norm();
        prev_pt = cur_pt;
        radius = (cur_pt - first_pt).norm();
      }

      // get parameterization dt by desired density of points
      int seg_num = floor(seg_length / dist_pt);

      // get outputs

      seg_duration = seg_time; // duration of the truncated segment
      dt = seg_time / seg_num; // time difference between two points

      for (double tp = 0.0; tp <= seg_time + 1e-4; tp += dt)
      {
        cur_pt = getPosition(start_t + tp);
        point_set.push_back(cur_pt);
      }

      start_end_derivative.push_back(getVelocity(start_t));
      start_end_derivative.push_back(getVelocity(start_t + seg_time));
      start_end_derivative.push_back(getAcceleration(start_t));
      start_end_derivative.push_back(getAcceleration(start_t + seg_time));
    }

    // get Bspline parameterization data of a fixed duration local trajectory
    // start_t: start time of the trajectory
    // duration: time length of the segment
    // seg_num: discretized the segment into *seg_num* parts
    void getTrajByDuration(double start_t, double duration, int seg_num,
                           vector<Eigen::Vector3d> &point_set,
                           vector<Eigen::Vector3d> &start_end_derivative, double &dt)
    {
      dt = duration / seg_num;
      Eigen::Vector3d cur_pt;
      for (double tp = 0.0; tp <= duration + 1e-4; tp += dt)
      {
        cur_pt = getPosition(start_t + tp);
        point_set.push_back(cur_pt);
      }

      start_end_derivative.push_back(getVelocity(start_t));
      start_end_derivative.push_back(getVelocity(start_t + duration));
      start_end_derivative.push_back(getAcceleration(start_t));
      start_end_derivative.push_back(getAcceleration(start_t + duration));
    }
  };

  struct struct1_scanplanner_parameters
  {
    /* planning algorithm parameters */
    double max_vel_, max_acc_, max_jerk_; // physical limits
    double vel_tolerance_, acc_tolerance_;
    double ctrl_pt_dist;                  // distance between adjacient B-spline control points
    double feasibility_tolerance_;        // permitted ratio of vel/acc exceeding limits
    double planning_horizon_;
    double global_path_resample_spacing_; // target spacing of resampled global path points
    double max_reference_path_deviation_{0.30};
    // 避障分支最终B样条中心线相对A*复合guide允许的最大有序偏差。
    // A*使用同一个数值扩张规划期扫掠包络，最终轨迹再用此值硬验收。
    double max_avoidance_guide_deviation_{0.15};
    // true时把A*折线拼成精确复合guide；false时A*只提供回弹方向，
    // 由整段B样条平滑优化生成最终绕障轨迹。
    bool use_exact_composite_guide_{false};
    double mapping_max_guide_progress_ratio_{1.5};
    double mapping_forward_slack_{0.10};
    double mapping_max_lateral_distance_{1.0};
    double a_star_time_limit_{0.50};
    // A*搜索网格间距；地图和最终连续碰撞检查仍使用GridMap原始分辨率。
    double a_star_search_resolution_{0.10};

    /* processing time */
    double time_search_ = 0.0;
    double time_optimize_ = 0.0;
    double time_adjust_ = 0.0;
  };

  struct struct2_LocalTrajData
  {
    /* 保存当前已经生成并正在执行的局部轨迹数据。 */

    int traj_id_;              // 局部轨迹编号；每成功生成一条新局部轨迹就加1。
    double duration_;          // 当前局部轨迹从开始到结束的总持续时间，单位：秒。
    double global_time_offset; // 局部轨迹结束并切回全局轨迹时，用于补偿全局轨迹时间与实际运行时间之间的偏差。
    rclcpp::Time start_time_;   // 当前局部轨迹开始执行时对应的ROS时间。
    Eigen::Vector3d start_pos_; // 当前局部轨迹在t=0时的起始位置，依次为x、y、z，单位：米。

    // 当前局部轨迹的位置B样条，以及由位置轨迹求导得到的速度和加速度B样条。
    UniformBspline position_traj_, velocity_traj_, acceleration_traj_;
    std::vector<LocalPathProgressSample> progress_mapping_;
    LocalPlanningBranch planning_branch_{LocalPlanningBranch::AVOID_OBSTACLE};
    double reference_start_s_{0.0};
    double reference_end_s_{0.0};
  };

} // namespace codegroup_scanplanner

#endif
