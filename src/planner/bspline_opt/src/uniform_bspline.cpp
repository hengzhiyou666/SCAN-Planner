#include "bspline_opt/uniform_bspline.h"

namespace codegroup_scanplanner
{

  UniformBspline::UniformBspline(const Eigen::MatrixXd &points, const int &order,
                                 const double &interval)
  {
    setUniformBspline(points, order, interval);
  }

  UniformBspline::~UniformBspline() {}

  void UniformBspline::setUniformBspline(const Eigen::MatrixXd &points, const int &order,
                                         const double &interval)
  {
    control_points_ = points;
    p_ = order;
    interval_ = interval;

    n_ = points.cols() - 1;
    m_ = n_ + p_ + 1;

    u_ = Eigen::VectorXd::Zero(m_ + 1);
    for (int i = 0; i <= m_; ++i)
    {

      if (i <= p_)
      {
        u_(i) = double(-p_ + i) * interval_;
      }
      else if (i > p_ && i <= m_ - p_)
      {
        u_(i) = u_(i - 1) + interval_;
      }
      else if (i > m_ - p_)
      {
        u_(i) = u_(i - 1) + interval_;
      }
    }
  }

  void UniformBspline::setKnot(const Eigen::VectorXd &knot) { this->u_ = knot; }

  Eigen::VectorXd UniformBspline::getKnot() { return this->u_; }

  bool UniformBspline::getTimeSpan(double &um, double &um_p)
  {
    if (p_ > u_.rows() || m_ - p_ > u_.rows())
      return false;

    um = u_(p_);
    um_p = u_(m_ - p_);

    return true;
  }

  Eigen::MatrixXd UniformBspline::getControlPoint() { return control_points_; }

  Eigen::VectorXd UniformBspline::evaluateDeBoor(const double &u) const
  {

    double ub = min(max(u_(p_), u), u_(m_ - p_));

    // determine which [ui,ui+1] lay in
    int k = p_;
    while (true)
    {
      if (u_(k + 1) >= ub)
        break;
      ++k;
    }

    /* deBoor's alg */
    vector<Eigen::VectorXd> d;
    for (int i = 0; i <= p_; ++i)
    {
      d.push_back(control_points_.col(k - p_ + i));
      // cout << d[i].transpose() << endl;
    }

    for (int r = 1; r <= p_; ++r)
    {
      for (int i = p_; i >= r; --i)
      {
        double alpha = (ub - u_[i + k - p_]) / (u_[i + 1 + k - r] - u_[i + k - p_]);
        // cout << "alpha: " << alpha << endl;
        d[i] = (1 - alpha) * d[i - 1] + alpha * d[i];
      }
    }

    return d[p_];
  }

  // Eigen::VectorXd UniformBspline::evaluateDeBoorT(const double& t) {
  //   return evaluateDeBoor(t + u_(p_));
  // }

  Eigen::MatrixXd UniformBspline::getDerivativeControlPoints()
  {
    // The derivative of a b-spline is also a b-spline, its order become p_-1
    // control point Qi = p_*(Pi+1-Pi)/(ui+p_+1-ui+1)
    Eigen::MatrixXd ctp(control_points_.rows(), control_points_.cols() - 1);
    for (int i = 0; i < ctp.cols(); ++i)
    {
      ctp.col(i) =
          p_ * (control_points_.col(i + 1) - control_points_.col(i)) / (u_(i + p_ + 1) - u_(i + 1));
    }
    return ctp;
  }

  UniformBspline UniformBspline::getDerivative()
  {
    Eigen::MatrixXd ctp = getDerivativeControlPoints();
    UniformBspline derivative(ctp, p_ - 1, interval_);

    /* cut the first and last knot */
    Eigen::VectorXd knot(u_.rows() - 2);
    knot = u_.segment(1, u_.rows() - 2);
    derivative.setKnot(knot);

    return derivative;
  }

  double UniformBspline::getInterval() { return interval_; }

  void UniformBspline::setPhysicalLimits(const double &vel, const double &acc, const double &tolerance)
  {
    limit_vel_ = vel;
    limit_acc_ = acc;
    feasibility_tolerance_ = tolerance;
  }

  bool UniformBspline::checkFeasibility(double &ratio, bool show)
  {
    bool fea = true;

    Eigen::MatrixXd P = control_points_;
    int dimension = control_points_.rows();

    /* check vel feasibility and insert points */
    double max_vel = -1.0;
    double enlarged_vel_lim = limit_vel_ * (1.0 + feasibility_tolerance_) + 1e-4;
    for (int i = 0; i < P.cols() - 1; ++i)
    {
      Eigen::VectorXd vel = p_ * (P.col(i + 1) - P.col(i)) / (u_(i + p_ + 1) - u_(i + 1));

      if (fabs(vel(0)) > enlarged_vel_lim || fabs(vel(1)) > enlarged_vel_lim ||
          fabs(vel(2)) > enlarged_vel_lim)
      {

        if (show)
          cout << "[Check]: Infeasible vel " << i << " :" << vel.transpose() << endl;
        fea = false;

        for (int j = 0; j < dimension; ++j)
        {
          max_vel = max(max_vel, fabs(vel(j)));
        }
      }
    }

    /* acc feasibility */
    double max_acc = -1.0;
    double enlarged_acc_lim = limit_acc_ * (1.0 + feasibility_tolerance_) + 1e-4;
    for (int i = 0; i < P.cols() - 2; ++i)
    {

      Eigen::VectorXd acc = p_ * (p_ - 1) *
                            ((P.col(i + 2) - P.col(i + 1)) / (u_(i + p_ + 2) - u_(i + 2)) -
                             (P.col(i + 1) - P.col(i)) / (u_(i + p_ + 1) - u_(i + 1))) /
                            (u_(i + p_ + 1) - u_(i + 2));

      if (fabs(acc(0)) > enlarged_acc_lim || fabs(acc(1)) > enlarged_acc_lim ||
          fabs(acc(2)) > enlarged_acc_lim)
      {

        if (show)
          cout << "[Check]: Infeasible acc " << i << " :" << acc.transpose() << endl;
        fea = false;

        for (int j = 0; j < dimension; ++j)
        {
          max_acc = max(max_acc, fabs(acc(j)));
        }
      }
    }

    ratio = max(max_vel / limit_vel_, sqrt(fabs(max_acc) / limit_acc_));

    return fea;
  }

  void UniformBspline::lengthenTime(const double &ratio)
  {
    int num1 = 5;
    int num2 = getKnot().rows() - 1 - 5;

    double delta_t = (ratio - 1.0) * (u_(num2) - u_(num1));
    double t_inc = delta_t / double(num2 - num1);
    for (int i = num1 + 1; i <= num2; ++i)
      u_(i) += double(i - num1) * t_inc;
    for (int i = num2 + 1; i < u_.rows(); ++i)
      u_(i) += delta_t;
  }

  // void UniformBspline::recomputeInit() {}

  void UniformBspline::parameterizeToBspline(const double &ts, const vector<Eigen::Vector3d> &point_set,
                                             const vector<Eigen::Vector3d> &start_end_derivative,
                                             Eigen::MatrixXd &ctrl_pts)
  {
    if (ts <= 0)
    {
      cout << "[B-spline]:time step error." << endl;
      return;
    }

    if (point_set.size() <= 3)
    {
      cout << "[B-spline]:point set have only " << point_set.size() << " points." << endl;
      return;
    }

    if (start_end_derivative.size() != 4)
    {
      cout << "[B-spline]:derivatives error." << endl;
    }

    int K = point_set.size();

    // write A
    Eigen::Vector3d prow(3), vrow(3), arow(3);
    prow << 1, 4, 1;
    vrow << -1, 0, 1;
    arow << 1, -2, 1;

    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(K + 4, K + 2);

    for (int i = 0; i < K; ++i)
      A.block(i, i, 1, 3) = (1 / 6.0) * prow.transpose();

    A.block(K, 0, 1, 3) = (1 / 2.0 / ts) * vrow.transpose();
    A.block(K + 1, K - 1, 1, 3) = (1 / 2.0 / ts) * vrow.transpose();

    A.block(K + 2, 0, 1, 3) = (1 / ts / ts) * arow.transpose();
    A.block(K + 3, K - 1, 1, 3) = (1 / ts / ts) * arow.transpose();

    //cout << "A" << endl << A << endl << endl;

    // write b
    Eigen::VectorXd bx(K + 4), by(K + 4), bz(K + 4);
    for (int i = 0; i < K; ++i)
    {
      bx(i) = point_set[i](0);
      by(i) = point_set[i](1);
      bz(i) = point_set[i](2);
    }

    for (int i = 0; i < 4; ++i)
    {
      bx(K + i) = start_end_derivative[i](0);
      by(K + i) = start_end_derivative[i](1);
      bz(K + i) = start_end_derivative[i](2);
    }

    // solve Ax = b
    Eigen::VectorXd px = A.colPivHouseholderQr().solve(bx);
    Eigen::VectorXd py = A.colPivHouseholderQr().solve(by);
    Eigen::VectorXd pz = A.colPivHouseholderQr().solve(bz);

    // convert to control pts
    ctrl_pts.resize(3, K + 2);
    ctrl_pts.row(0) = px.transpose();
    ctrl_pts.row(1) = py.transpose();
    ctrl_pts.row(2) = pz.transpose();

    // cout << "[B-spline]: parameterization ok." << endl;
  }

  bool UniformBspline::parameterizeToBsplineExactPoints(
      const double &ts, const vector<Eigen::Vector3d> &point_set,
      const Eigen::Vector3d &start_velocity,
      const Eigen::Vector3d &end_velocity, Eigen::MatrixXd &ctrl_pts)
  {
    ctrl_pts.resize(0, 0);
    if (!std::isfinite(ts) || ts <= 1e-9 || point_set.size() <= 3 ||
        !start_velocity.allFinite() || !end_velocity.allFinite())
      return false;
    for (const auto &point : point_set)
      if (!point.allFinite())
        return false;

    const Eigen::Index point_count =
        static_cast<Eigen::Index>(point_set.size());
    Eigen::MatrixXd system =
        Eigen::MatrixXd::Zero(point_count + 2, point_count + 2);
    Eigen::MatrixXd right_hand_side =
        Eigen::MatrixXd::Zero(point_count + 2, 3);

    // 在均匀三次 B 样条的节点时刻，第 i 个曲线点为
    // (Q_i + 4 Q_{i+1} + Q_{i+2}) / 6。
    for (Eigen::Index index = 0; index < point_count; ++index)
    {
      system(index, index) = 1.0 / 6.0;
      system(index, index + 1) = 4.0 / 6.0;
      system(index, index + 2) = 1.0 / 6.0;
      right_hand_side.row(index) = point_set[index].transpose();
    }

    // 两个剩余自由度用于满足起终点速度；位置方程仍保持严格成立。
    system(point_count, 0) = -1.0 / (2.0 * ts);
    system(point_count, 2) = 1.0 / (2.0 * ts);
    right_hand_side.row(point_count) = start_velocity.transpose();
    system(point_count + 1, point_count - 1) = -1.0 / (2.0 * ts);
    system(point_count + 1, point_count + 1) = 1.0 / (2.0 * ts);
    right_hand_side.row(point_count + 1) = end_velocity.transpose();

    const Eigen::FullPivLU<Eigen::MatrixXd> decomposition(system);
    if (!decomposition.isInvertible())
      return false;
    const Eigen::MatrixXd solution = decomposition.solve(right_hand_side);
    if (!solution.allFinite())
      return false;

    const double residual =
        (system * solution - right_hand_side).cwiseAbs().maxCoeff();
    if (!std::isfinite(residual) || residual > 1e-8)
      return false;

    ctrl_pts = solution.transpose();
    return ctrl_pts.rows() == 3 && ctrl_pts.cols() == point_count + 2 &&
           ctrl_pts.allFinite();
  }

  bool UniformBspline::parameterizeToBsplineWithExactPointConstraints(
      const double &ts, const vector<Eigen::Vector3d> &point_set,
      const vector<Eigen::Vector3d> &start_end_derivative,
      const vector<int> &exact_point_indices,
      const bool enforce_exact_start_boundary, Eigen::MatrixXd &ctrl_pts)
  {
    ctrl_pts.resize(0, 0);
    if (!std::isfinite(ts) || ts <= 1e-9 || point_set.size() <= 3 ||
        start_end_derivative.size() != 4 || exact_point_indices.empty())
      return false;
    for (const auto &point : point_set)
      if (!point.allFinite())
        return false;
    for (const auto &derivative : start_end_derivative)
      if (!derivative.allFinite())
        return false;

    const Eigen::Index point_count =
        static_cast<Eigen::Index>(point_set.size());
    const Eigen::Index control_point_count = point_count + 2;

    // Soft least-squares system: every composite-guide point plus endpoint
    // velocity/acceleration.  These are the same equations as the original
    // parameterizeToBspline(), but only selected positions are made exact.
    Eigen::MatrixXd soft_system =
        Eigen::MatrixXd::Zero(point_count + 4, control_point_count);
    Eigen::MatrixXd soft_right_hand_side =
        Eigen::MatrixXd::Zero(point_count + 4, 3);
    for (Eigen::Index index = 0; index < point_count; ++index)
    {
      soft_system(index, index) = 1.0 / 6.0;
      soft_system(index, index + 1) = 4.0 / 6.0;
      soft_system(index, index + 2) = 1.0 / 6.0;
      soft_right_hand_side.row(index) = point_set[index].transpose();
    }
    soft_system(point_count, 0) = -1.0 / (2.0 * ts);
    soft_system(point_count, 2) = 1.0 / (2.0 * ts);
    soft_system(point_count + 1, point_count - 1) = -1.0 / (2.0 * ts);
    soft_system(point_count + 1, point_count + 1) = 1.0 / (2.0 * ts);
    soft_system(point_count + 2, 0) = 1.0 / (ts * ts);
    soft_system(point_count + 2, 1) = -2.0 / (ts * ts);
    soft_system(point_count + 2, 2) = 1.0 / (ts * ts);
    soft_system(point_count + 3, point_count - 1) = 1.0 / (ts * ts);
    soft_system(point_count + 3, point_count) = -2.0 / (ts * ts);
    soft_system(point_count + 3, point_count + 1) = 1.0 / (ts * ts);
    for (Eigen::Index index = 0; index < 4; ++index)
      soft_right_hand_side.row(point_count + index) =
          start_end_derivative[index].transpose();

    std::vector<int> exact_indices = exact_point_indices;
    std::sort(exact_indices.begin(), exact_indices.end());
    exact_indices.erase(
        std::unique(exact_indices.begin(), exact_indices.end()),
        exact_indices.end());
    for (const int index : exact_indices)
      if (index < 0 || index >= point_count)
        return false;

    // The exact start-position row is already implied by the complete start
    // boundary below.  Removing a duplicate row keeps the KKT matrix full rank.
    if (enforce_exact_start_boundary)
    {
      exact_indices.erase(
          std::remove(exact_indices.begin(), exact_indices.end(), 0),
          exact_indices.end());
    }

    const Eigen::Index start_constraint_count =
        enforce_exact_start_boundary ? 3 : 0;
    const Eigen::Index hard_constraint_count =
        start_constraint_count +
        static_cast<Eigen::Index>(exact_indices.size());
    if (hard_constraint_count <= 0 ||
        hard_constraint_count > control_point_count)
      return false;

    Eigen::MatrixXd hard_system =
        Eigen::MatrixXd::Zero(hard_constraint_count, control_point_count);
    Eigen::MatrixXd hard_right_hand_side =
        Eigen::MatrixXd::Zero(hard_constraint_count, 3);
    Eigen::Index hard_row = 0;
    if (enforce_exact_start_boundary)
    {
      // These three equations are algebraically identical to the former
      // post-solve reconstruction of Q0,Q1,Q2, but they now participate in the
      // constrained solve and therefore cannot invalidate another hard anchor.
      hard_system(hard_row, 0) = 1.0 / 6.0;
      hard_system(hard_row, 1) = 4.0 / 6.0;
      hard_system(hard_row, 2) = 1.0 / 6.0;
      hard_right_hand_side.row(hard_row++) = point_set.front().transpose();
      hard_system(hard_row, 0) = -1.0 / (2.0 * ts);
      hard_system(hard_row, 2) = 1.0 / (2.0 * ts);
      hard_right_hand_side.row(hard_row++) =
          start_end_derivative[0].transpose();
      hard_system(hard_row, 0) = 1.0 / (ts * ts);
      hard_system(hard_row, 1) = -2.0 / (ts * ts);
      hard_system(hard_row, 2) = 1.0 / (ts * ts);
      hard_right_hand_side.row(hard_row++) =
          start_end_derivative[2].transpose();
    }
    for (const int index : exact_indices)
    {
      hard_system(hard_row, index) = 1.0 / 6.0;
      hard_system(hard_row, index + 1) = 4.0 / 6.0;
      hard_system(hard_row, index + 2) = 1.0 / 6.0;
      hard_right_hand_side.row(hard_row++) = point_set[index].transpose();
    }

    // 当硬约束数量恰好等于控制点数量时（高贴合退化会严格经过全部
    // 密集参考节点，同时硬约束起点位置/速度/加速度），约束本身已经
    // 唯一决定控制点。此时直接解 C Q=D 比构造带冗余软目标的KKT系统
    // 数值上更稳定，也避免满约束KKT被FullPivLU判为奇异。
    if (hard_constraint_count == control_point_count)
    {
      Eigen::MatrixXd scaled_hard_system = hard_system;
      Eigen::MatrixXd scaled_hard_right_hand_side = hard_right_hand_side;
      for (Eigen::Index row = 0; row < hard_constraint_count; ++row)
      {
        const double row_scale =
            scaled_hard_system.row(row).cwiseAbs().maxCoeff();
        if (!std::isfinite(row_scale) || row_scale <= 1e-15)
          return false;
        scaled_hard_system.row(row) /= row_scale;
        scaled_hard_right_hand_side.row(row) /= row_scale;
      }
      const Eigen::FullPivLU<Eigen::MatrixXd> hard_decomposition(
          scaled_hard_system);
      if (!hard_decomposition.isInvertible())
        return false;
      const Eigen::MatrixXd control_solution =
          hard_decomposition.solve(scaled_hard_right_hand_side);
      if (!control_solution.allFinite())
        return false;
      const double hard_scale = std::max(
          1.0, hard_right_hand_side.cwiseAbs().maxCoeff());
      const double hard_residual =
          (hard_system * control_solution - hard_right_hand_side)
              .cwiseAbs()
              .maxCoeff();
      if (!std::isfinite(hard_residual) ||
          hard_residual > 1e-8 * hard_scale)
        return false;
      ctrl_pts = control_solution.transpose();
      return ctrl_pts.rows() == 3 &&
             ctrl_pts.cols() == control_point_count && ctrl_pts.allFinite();
    }

    // Equality-constrained least squares:
    //   min ||A Q - B||^2  subject to C Q = D
    // is solved by the KKT system [A^T A C^T; C 0][Q;lambda]=[A^T B;D].
    const Eigen::MatrixXd normal_matrix =
        soft_system.transpose() * soft_system;
    Eigen::MatrixXd kkt = Eigen::MatrixXd::Zero(
        control_point_count + hard_constraint_count,
        control_point_count + hard_constraint_count);
    kkt.topLeftCorner(control_point_count, control_point_count) =
        normal_matrix;
    kkt.topRightCorner(control_point_count, hard_constraint_count) =
        hard_system.transpose();
    kkt.bottomLeftCorner(hard_constraint_count, control_point_count) =
        hard_system;

    Eigen::MatrixXd kkt_right_hand_side = Eigen::MatrixXd::Zero(
        control_point_count + hard_constraint_count, 3);
    kkt_right_hand_side.topRows(control_point_count) =
        soft_system.transpose() * soft_right_hand_side;
    kkt_right_hand_side.bottomRows(hard_constraint_count) =
        hard_right_hand_side;

    const Eigen::FullPivLU<Eigen::MatrixXd> decomposition(kkt);
    if (!decomposition.isInvertible())
      return false;
    const Eigen::MatrixXd solution =
        decomposition.solve(kkt_right_hand_side);
    if (!solution.allFinite())
      return false;

    const Eigen::MatrixXd control_solution =
        solution.topRows(control_point_count);
    const double hard_scale = std::max(
        1.0, hard_right_hand_side.cwiseAbs().maxCoeff());
    const double hard_residual =
        (hard_system * control_solution - hard_right_hand_side)
            .cwiseAbs()
            .maxCoeff();
    const double kkt_scale = std::max(
        1.0, kkt_right_hand_side.cwiseAbs().maxCoeff());
    const double kkt_residual =
        (kkt * solution - kkt_right_hand_side).cwiseAbs().maxCoeff();
    if (!std::isfinite(hard_residual) || !std::isfinite(kkt_residual) ||
        hard_residual > 1e-8 * hard_scale ||
        kkt_residual > 1e-8 * kkt_scale)
      return false;

    ctrl_pts = control_solution.transpose();
    return ctrl_pts.rows() == 3 && ctrl_pts.cols() == control_point_count &&
           ctrl_pts.allFinite();
  }

  double UniformBspline::getTimeSum()
  {
    double tm, tmp;
    if (getTimeSpan(tm, tmp))
      return tmp - tm;
    else
      return -1.0;
  }

  double UniformBspline::getLength(const double &res)
  {
    double length = 0.0;
    double dur = getTimeSum();
    Eigen::VectorXd p_l = evaluateDeBoorT(0.0), p_n;
    for (double t = res; t <= dur + 1e-4; t += res)
    {
      p_n = evaluateDeBoorT(t);
      length += (p_n - p_l).norm();
      p_l = p_n;
    }
    return length;
  }

  double UniformBspline::getJerk()
  {
    UniformBspline jerk_traj = getDerivative().getDerivative().getDerivative();

    Eigen::VectorXd times = jerk_traj.getKnot();
    Eigen::MatrixXd ctrl_pts = jerk_traj.getControlPoint();
    int dimension = ctrl_pts.rows();

    double jerk = 0.0;
    for (int i = 0; i < ctrl_pts.cols(); ++i)
    {
      for (int j = 0; j < dimension; ++j)
      {
        jerk += (times(i + 1) - times(i)) * ctrl_pts(j, i) * ctrl_pts(j, i);
      }
    }

    return jerk;
  }

  void UniformBspline::getMeanAndMaxVel(double &mean_v, double &max_v)
  {
    UniformBspline vel = getDerivative();
    double tm, tmp;
    vel.getTimeSpan(tm, tmp);

    double max_vel = -1.0, mean_vel = 0.0;
    int num = 0;
    for (double t = tm; t <= tmp; t += 0.01)
    {
      Eigen::VectorXd vxd = vel.evaluateDeBoor(t);
      double vn = vxd.norm();

      mean_vel += vn;
      ++num;
      if (vn > max_vel)
      {
        max_vel = vn;
      }
    }

    mean_vel = mean_vel / double(num);
    mean_v = mean_vel;
    max_v = max_vel;
  }

  void UniformBspline::getMeanAndMaxAcc(double &mean_a, double &max_a)
  {
    UniformBspline acc = getDerivative().getDerivative();
    double tm, tmp;
    acc.getTimeSpan(tm, tmp);

    double max_acc = -1.0, mean_acc = 0.0;
    int num = 0;
    for (double t = tm; t <= tmp; t += 0.01)
    {
      Eigen::VectorXd axd = acc.evaluateDeBoor(t);
      double an = axd.norm();

      mean_acc += an;
      ++num;
      if (an > max_acc)
      {
        max_acc = an;
      }
    }

    mean_acc = mean_acc / double(num);
    mean_a = mean_acc;
    max_a = max_acc;
  }
} // namespace codegroup_scanplanner
