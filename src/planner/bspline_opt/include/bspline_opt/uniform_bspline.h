#ifndef _UNIFORM_BSPLINE_H_
#define _UNIFORM_BSPLINE_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>

using namespace std;

namespace codegroup_scanplanner
{
  // An implementation of non-uniform B-spline with different dimensions
  // It also represents uniform B-spline which is a special case of non-uniform
  class UniformBspline
  {
  private:
    // control points for B-spline with different dimensions.
    // Each row represents one single control point
    // The dimension is determined by column number
    // e.g. B-spline with N points in 3D space -> Nx3 matrix
    Eigen::MatrixXd control_points_;

    int p_, n_, m_;     // p degree, n+1 control points, m = n+p+1
    Eigen::VectorXd u_; // knots vector
    double interval_;   // knot span \delta t

    Eigen::MatrixXd getDerivativeControlPoints();

    double limit_vel_, limit_acc_, feasibility_tolerance_; // physical limits and feasibility tolerance

  public:
    UniformBspline() {}
    UniformBspline(const Eigen::MatrixXd &points, const int &order, const double &interval);
    ~UniformBspline();

    Eigen::MatrixXd get_control_points(void) { return control_points_; }

    // initialize as an uniform B-spline
    void setUniformBspline(const Eigen::MatrixXd &points, const int &order, const double &interval);

    // get / set basic bspline info

    void setKnot(const Eigen::VectorXd &knot);
    Eigen::VectorXd getKnot();
    Eigen::MatrixXd getControlPoint();
    double getInterval();
    bool getTimeSpan(double &um, double &um_p);

    // compute position / derivative

    Eigen::VectorXd evaluateDeBoor(const double &u) const;                                               // use u \in [up, u_mp]
    inline Eigen::VectorXd evaluateDeBoorT(const double &t) const { return evaluateDeBoor(t + u_(p_)); } // use t \in [0, duration]
    UniformBspline getDerivative();

    // 3D B-spline interpolation of points in point_set, with boundary vel&acc
    // constraints
    // input : (K+2) points with boundary vel/acc; ts
    // output: (K+6) control_pts
    static void parameterizeToBspline(const double &ts, const vector<Eigen::Vector3d> &point_set,
                                      const vector<Eigen::Vector3d> &start_end_derivative,
                                      Eigen::MatrixXd &ctrl_pts);

    /**
     * @brief 生成严格经过全部离散点的三次均匀 B 样条控制点。
     *
     * 位置方程和起终点速度方程组成方阵，因此与上方兼顾位置、速度、
     * 加速度的最小二乘接口不同：本接口优先保证每个 point_set 点在对应
     * 节点时刻被曲线精确经过。避障规划用它把 A* 安全锚点变成初始曲线
     * 的确定性约束；起点加速度仍可由调用方随后重建前三个控制点。
     *
     * @return true 方程可解，且生成控制点通过有限值和残差检查。
     */
    static bool parameterizeToBsplineExactPoints(
        const double &ts, const vector<Eigen::Vector3d> &point_set,
        const Eigen::Vector3d &start_velocity,
        const Eigen::Vector3d &end_velocity, Eigen::MatrixXd &ctrl_pts);

    /**
     * @brief 用约束最小二乘生成仅严格经过指定节点的三次均匀 B 样条。
     *
     * 所有 point_set 位置和起终点速度、加速度都进入最小二乘软目标；
     * exact_point_indices 对应的节点位置作为硬等式。当
     * enforce_exact_start_boundary=true 时，起点位置、速度和加速度
     * 也作为硬等式直接纳入同一 KKT 系统，不再在求解后覆盖控制点。
     *
     * @return true KKT 系统满秩、解为有限值，且所有硬约束残差通过检查。
     */
    static bool parameterizeToBsplineWithExactPointConstraints(
        const double &ts, const vector<Eigen::Vector3d> &point_set,
        const vector<Eigen::Vector3d> &start_end_derivative,
        const vector<int> &exact_point_indices,
        bool enforce_exact_start_boundary, Eigen::MatrixXd &ctrl_pts);

    /* check feasibility, adjust time */

    void setPhysicalLimits(const double &vel, const double &acc, const double &tolerance);
    bool checkFeasibility(double &ratio, bool show = false);
    void lengthenTime(const double &ratio);

    /* for performance evaluation */

    double getTimeSum();
    double getLength(const double &res = 0.01);
    double getJerk();
    void getMeanAndMaxVel(double &mean_v, double &max_v);
    void getMeanAndMaxAcc(double &mean_a, double &max_a);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
} // namespace codegroup_scanplanner
#endif
