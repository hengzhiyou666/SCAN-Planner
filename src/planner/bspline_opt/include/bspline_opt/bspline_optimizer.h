#ifndef _BSPLINE_OPTIMIZER_H_
#define _BSPLINE_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <path_searching/dyn_a_star.h>
#include <bspline_opt/uniform_bspline.h>
#include <plan_env/grid_map.h>
#include <rclcpp/rclcpp.hpp>
#include "bspline_opt/lbfgs.hpp"

// Gradient and elastic band optimization

// Input: a signed distance field and a sequence of points
// Output: the optimized sequence of points
// The format of points: N x 3 matrix, each row is a point
namespace codegroup_scanplanner
{

  /**
   * @brief 由上游完整走廊检测明确指定、必须交给 A* 处理的阻塞区间。
   *
   * begin_normalized/end_normalized 是区间在本轮有序局部参考段上的归一化
   * 进度；entry_anchor/exit_anchor 是走廊检测确认过的区间前后安全锚点。
   * 优化器必须直接以这两个锚点作为 A* 输入，不能再用附近控制点替代。
   */
  struct ForcedCollisionInterval
  {
    double begin_normalized{0.0};
    double end_normalized{0.0};
    Eigen::Vector3d entry_anchor{Eigen::Vector3d::Zero()};
    Eigen::Vector3d exit_anchor{Eigen::Vector3d::Zero()};

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  /**
   * @brief 与一条最新 A* 路径一一对应的搜索区间元数据。
   *
   * has_forced_anchors=true 表示 entry/exit 来自上游走廊检测确认的安全
   * 锚点，可用于严格的全局进度映射；false 表示该段仅由优化器地图自检
   * 发现，entry/exit 只是控制点搜索端点，上层不得冒充安全锚点使用。
   */
  struct AStarSearchIntervalMetadata
  {
    double begin_normalized{0.0};
    double end_normalized{0.0};
    bool has_forced_anchors{false};
    Eigen::Vector3d entry{Eigen::Vector3d::Zero()};
    Eigen::Vector3d exit{Eigen::Vector3d::Zero()};

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  /**
   * @brief 必须由最终 B 样条精确经过的节点点位。
   *
   * sample_index 对应三次均匀 B 样条节点时刻 i*dt；该点由控制点
   * Q_i、Q_{i+1}、Q_{i+2} 共同决定。避障优化会冻结这三个局部支撑
   * 控制点，防止已经严格插值的安全入口/出口在平滑时再次漂移。
   */
  struct ForcedCurvePointConstraint
  {
    int sample_index{-1};
    Eigen::Vector3d point{Eigen::Vector3d::Zero()};

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

  class ControlPoints
  {
  public:
    double clearance;
    int size;
    Eigen::MatrixXd points;
    std::vector<std::vector<Eigen::Vector3d>> base_point; // The point at the start of the direction vector (collision point)
    std::vector<std::vector<Eigen::Vector3d>> direction;  // Direction vector, must be normalized.
    std::vector<bool> flag_temp;                          // A flag that used in many places. Initialize it every time before using it.
    // std::vector<bool> occupancy;

    void resize(const int size_set)
    {
      size = size_set;

      base_point.clear();
      direction.clear();
      flag_temp.clear();
      // occupancy.clear();

      points.resize(3, size_set);
      base_point.resize(size);
      direction.resize(size);
      flag_temp.resize(size);
      // occupancy.resize(size);
    }
  };

  class BsplineOptimizer
  {

  public:
    BsplineOptimizer() {}
    ~BsplineOptimizer() {}

    /* main API */
    void setEnvironment(const class4_GridMap3D::Ptr &env);
    void setParam(rclcpp::Node *node);
    Eigen::MatrixXd BsplineOptimizeTraj(const Eigen::MatrixXd &points, const double &ts,
                                        const int &cost_function, int max_num_id, int max_time_id);

    /* helper function */

    // required inputs
    void setControlPoints(const Eigen::MatrixXd &points);
    void setBsplineInterval(const double &ts);
    void setCostFunction(const int &cost_function);
    void setTerminateCond(const int &max_num_id, const int &max_time_id);

    // optional inputs
    void setGuidePath(const vector<Eigen::Vector3d> &guide_pt);
    void setWaypoints(const vector<Eigen::Vector3d> &waypts,
                      const vector<int> &waypt_idx); // N-2 constraints at most
    void setOrderedReferencePoints(const std::vector<Eigen::Vector3d> &reference_points);
    void setAvoidanceCostMultipliers(double smoothness_multiplier,
                                     double reference_multiplier);
    void setOptimizeAllReboundControlPoints(bool enabled);
    void setAcceptAdjustedAStarEndpoints(bool enabled)
    {
      accept_adjusted_a_star_endpoints_ = enabled;
    }
    // 区间使用[0,1]归一化参考进度；用于把直通走廊检测到的连续阻塞段
    // 明确交给A*，避免优化器只看控制点折线而漏掉走廊侧向障碍。
    // 旧接口没有安全锚点，仅为兼容现有调用；新代码应优先使用下方强类型接口。
    void setForcedCollisionIntervals(
        const std::vector<std::pair<double, double>> &normalized_intervals);
    void setForcedCollisionIntervalsWithAnchors(
        const std::vector<ForcedCollisionInterval> &intervals);
    void setForcedCurvePointConstraints(
        const std::vector<ForcedCurvePointConstraint> &constraints);

    void optimize();

    Eigen::MatrixXd getControlPoints();

    AStar::Ptr a_star_;
    std::vector<Eigen::Vector3d> ref_pts_;

    std::vector<std::vector<Eigen::Vector3d>> initControlPoints(Eigen::MatrixXd &init_points, bool flag_first_init = true);
    /**
     * @brief 用本轮前一阶段已经验证过的 A* 路径初始化新的控制点。
     *
     * 该接口只复用当前一次局部规划中的搜索结果，不跨规划周期缓存。
     * 路径会重新核对安全锚点，并逐边使用当前 A* 占据语义复验；随后仍按
     * 新控制点和新归一化区间重建回弹方向、优化掩码及结果元数据。
     */
    std::vector<std::vector<Eigen::Vector3d>>
    initControlPointsFromKnownAStarPaths(
        Eigen::MatrixXd &init_points,
        const std::vector<std::vector<Eigen::Vector3d>> &known_paths,
        const std::vector<AStarSearchIntervalMetadata> &known_metadata,
        bool flag_first_init = true);
    bool lastAStarSearchSucceeded() const { return last_a_star_search_succeeded_; }
    // 返回本轮最近一次成功 A* 阶段的最终路径；任何后续 A* 或优化失败都会清空。
    const std::vector<std::vector<Eigen::Vector3d>> &latestAStarPaths() const
    {
      return latest_a_star_paths_;
    }
    // 与 latestAStarPaths() 一一对应；内部碰撞重试成功后会同步替换。
    const std::vector<std::pair<double, double>> &latestAStarIntervalsNormalized() const
    {
      return last_collision_intervals_normalized_;
    }
    const std::vector<AStarSearchIntervalMetadata> &latestAStarIntervalMetadata() const
    {
      return latest_a_star_interval_metadata_;
    }
    const std::vector<std::pair<double, double>> &lastCollisionIntervalsNormalized() const
    {
      return last_collision_intervals_normalized_;
    }
    bool BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts); // must be called after initControlPoints()
    bool BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points);

    inline int getOrder(void) { return order_; }

  private:
    friend struct BsplineOptimizerTestAccess;

    struct CollisionSearchSegment
    {
      int first_control_index{-1};
      int last_control_index{-1};
      double begin_normalized{0.0};
      double end_normalized{0.0};
      bool has_forced_anchors{false};
      Eigen::Vector3d entry_anchor{Eigen::Vector3d::Zero()};
      Eigen::Vector3d exit_anchor{Eigen::Vector3d::Zero()};
    };

    struct ForcedCollisionAnchors
    {
      bool available{false};
      Eigen::Vector3d entry{Eigen::Vector3d::Zero()};
      Eigen::Vector3d exit{Eigen::Vector3d::Zero()};
    };

    class4_GridMap3D::Ptr grid_map_;

    enum FORCE_STOP_OPTIMIZE_TYPE
    {
      DONT_STOP,
      STOP_FOR_REBOUND,
      STOP_FOR_ERROR
    } force_stop_type_;

    // main input
    // Eigen::MatrixXd control_points_;     // B-spline control points, N x dim
    double bspline_interval_; // B-spline knot span
    Eigen::Vector3d end_pt_;  // end of the trajectory
    // int             dim_;                // dimension of the B-spline
    //
    vector<Eigen::Vector3d> guide_pts_; // geometric guiding path points, N-6
    vector<Eigen::Vector3d> waypoints_; // waypts constraints
    vector<int> waypt_idx_;             // waypts constraints index
    std::vector<Eigen::Vector3d> ordered_reference_points_;
    std::vector<double> ordered_reference_arc_lengths_;
    double ordered_reference_length_{0.0};
    bool last_a_star_search_succeeded_{true};
    bool accept_adjusted_a_star_endpoints_{false};
    std::vector<std::pair<double, double>> forced_collision_intervals_normalized_;
    std::vector<ForcedCollisionAnchors> forced_collision_interval_anchors_;
    bool forced_collision_interval_input_valid_{true};
    std::vector<ForcedCurvePointConstraint> forced_curve_point_constraints_;
    bool forced_curve_point_constraints_valid_{true};
    std::vector<std::pair<double, double>> last_collision_intervals_normalized_;
    std::vector<std::vector<Eigen::Vector3d>> latest_a_star_paths_;
    std::vector<AStarSearchIntervalMetadata> latest_a_star_interval_metadata_;
                                        //
    int max_num_id_, max_time_id_;      // stopping criteria
    int cost_function_;                 // used to determine objective function
    double start_time_;                 // global time for moving obstacles

    /* optimization parameters */
    int order_{3};                 // bspline degree
    double lambda1_;               // jerk smoothness weight
    double lambda2_, new_lambda2_; // distance weight
    double lambda3_;               // feasibility weight
    double lambda4_;               // curve fitting
    double lambda_reference_path_{0.0}; // ordered reference-path fitting
    double base_lambda_smooth_{0.0};
    double base_lambda_reference_path_{0.0};
    double a_star_search_resolution_{0.10};
    int a;
    //
    double dist0_;             // safe distance
    double max_vel_, max_acc_; // dynamic limits

    int variable_num_;              // optimization variables
    int iter_num_;                  // iteration of the solver
    Eigen::VectorXd best_variable_; //
    double min_cost_;               //

    ControlPoints cps_;
    Eigen::MatrixXd rebound_initial_points_;
    std::vector<bool> rebound_optimization_mask_;
    bool optimize_all_rebound_control_points_{false};

    /* cost function */
    /* calculate each part of cost function with control points q as input */

    static double costFunction(const std::vector<double> &x, std::vector<double> &grad, void *func_data);
    void combineCost(const std::vector<double> &x, vector<double> &grad, double &cost);

    // q contains all control points
    void calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                            Eigen::MatrixXd &gradient, bool falg_use_jerk = true);
    void calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                             Eigen::MatrixXd &gradient);
    void calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost);
    void calcOrderedReferenceCost(const Eigen::MatrixXd &q, double &cost,
                                  Eigen::MatrixXd &gradient) const;
    void calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient);
    bool check_collision_and_rebound(void);
    bool isTrajectoryCollisionFree(UniformBspline &trajectory,
                                   double *first_collision_time = nullptr) const;
    Eigen::Vector3d orderedReferencePoint(double progress) const;
    void refreshReboundOptimizationMask();
    void applyReboundVariables(const double *x, int n);
    void restoreFrozenReboundControlPoints();
    bool projectForcedCurvePointConstraints(Eigen::MatrixXd &points) const;
    void projectForcedCurvePointGradients(Eigen::MatrixXd &gradient) const;
    void zeroFrozenReboundGradients(Eigen::MatrixXd &gradient) const;
    double estimateSegmentYaw(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    double estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const;
    bool buildCollisionSearchSegments(
        const std::vector<std::pair<int, int>> &self_detected_segments,
        int supported_begin, int supported_end,
        std::vector<CollisionSearchSegment> &segments) const;
    bool validateAndPinAStarPath(
        std::vector<Eigen::Vector3d> &path,
        const Eigen::Vector3d &requested_start,
        const Eigen::Vector3d &requested_end,
        double map_resolution);
    std::vector<std::vector<Eigen::Vector3d>> initControlPointsImpl(
        Eigen::MatrixXd &init_points, bool flag_first_init,
        const std::vector<std::vector<Eigen::Vector3d>> *known_paths,
        const std::vector<AStarSearchIntervalMetadata> *known_metadata);
    static bool collisionSearchEndpoints(
        const CollisionSearchSegment &segment,
        const Eigen::MatrixXd &control_points,
        Eigen::Vector3d &start, Eigen::Vector3d &end);
    void resetAStarResultForAttempt();
    void clearAStarResultOnFailure();
    void recordSuccessfulAStarResult(
        const std::vector<std::vector<Eigen::Vector3d>> &paths,
        const std::vector<AStarSearchIntervalMetadata> &metadata);

    static int earlyExit(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls);
    static double costFunctionRebound(void *func_data, const double *x, double *grad, const int n);
    static double costFunctionRefine(void *func_data, const double *x, double *grad, const int n);

    bool rebound_optimize();
    bool refine_optimize();
    void combineCostRebound(const double *x, double *grad, double &f_combine, const int n);
    void combineCostRefine(const double *x, double *grad, double &f_combine, const int n);

    /* for benchmark evaluation only */
  public:
    typedef unique_ptr<BsplineOptimizer> Ptr;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace codegroup_scanplanner
#endif
