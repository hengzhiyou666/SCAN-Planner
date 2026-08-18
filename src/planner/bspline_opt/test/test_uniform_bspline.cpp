#include <gtest/gtest.h>

#include <Eigen/Core>
#include <bspline_opt/uniform_bspline.h>

#include <numeric>

TEST(UniformBspline, EvaluatesLinearControlPoints)
{
  Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 6);
  for (int i = 0; i < points.cols(); ++i) points(0, i) = static_cast<double>(i);

  codegroup_scanplanner::UniformBspline spline(points, 3, 1.0);
  EXPECT_NEAR(spline.evaluateDeBoorT(0.0).x(), 1.0, 1e-9);
  EXPECT_NEAR(spline.evaluateDeBoorT(2.0).x(), 3.0, 1e-9);
  EXPECT_NEAR(spline.evaluateDeBoorT(2.0).y(), 0.0, 1e-9);
}

TEST(UniformBspline, DerivativeMatchesLinearSlope)
{
  Eigen::MatrixXd points = Eigen::MatrixXd::Zero(3, 6);
  for (int i = 0; i < points.cols(); ++i) points(0, i) = static_cast<double>(i);

  auto derivative = codegroup_scanplanner::UniformBspline(points, 3, 0.5).getDerivative();
  const Eigen::Vector3d velocity = derivative.evaluateDeBoorT(0.75);
  EXPECT_NEAR(velocity.x(), 2.0, 1e-9);
  EXPECT_NEAR(velocity.y(), 0.0, 1e-9);
  EXPECT_NEAR(velocity.z(), 0.0, 1e-9);
}

TEST(UniformBspline, ExactPointParameterizationPassesEveryInputPoint)
{
  const double interval = 0.25;
  const std::vector<Eigen::Vector3d> points{
      {0.0, 0.0, 0.0}, {0.2, 0.0, 0.0}, {0.4, 0.1, 0.0},
      {0.6, 0.35, 0.0}, {0.8, 0.35, 0.0}, {1.0, 0.1, 0.0},
      {1.2, 0.0, 0.0}};
  const Eigen::Vector3d start_velocity(0.8, 0.0, 0.0);
  const Eigen::Vector3d end_velocity(0.8, -0.2, 0.0);

  Eigen::MatrixXd control_points;
  ASSERT_TRUE(codegroup_scanplanner::UniformBspline::
                  parameterizeToBsplineExactPoints(
                      interval, points, start_velocity, end_velocity,
                      control_points));
  codegroup_scanplanner::UniformBspline spline(control_points, 3, interval);

  for (std::size_t index = 0; index < points.size(); ++index)
  {
    const Eigen::Vector3d actual =
        spline.evaluateDeBoorT(interval * static_cast<double>(index));
    EXPECT_LE((actual - points[index]).norm(), 1e-8)
        << "index=" << index << " actual=" << actual.transpose()
        << " expected=" << points[index].transpose();
  }
  const auto velocity = spline.getDerivative();
  EXPECT_TRUE(velocity.evaluateDeBoorT(0.0).isApprox(start_velocity, 1e-8));
  EXPECT_TRUE(velocity.evaluateDeBoorT(
                  interval * static_cast<double>(points.size() - 1))
                  .isApprox(end_velocity, 1e-8));
}

TEST(UniformBspline, ExactPointParameterizationRejectsInvalidInput)
{
  Eigen::MatrixXd control_points;
  const std::vector<Eigen::Vector3d> too_few_points{
      Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(),
      2.0 * Eigen::Vector3d::UnitX()};
  EXPECT_FALSE(codegroup_scanplanner::UniformBspline::
                   parameterizeToBsplineExactPoints(
                       0.2, too_few_points, Eigen::Vector3d::Zero(),
                       Eigen::Vector3d::Zero(), control_points));
  EXPECT_FALSE(codegroup_scanplanner::UniformBspline::
                   parameterizeToBsplineExactPoints(
                       0.0,
                       {Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(),
                        2.0 * Eigen::Vector3d::UnitX(),
                        3.0 * Eigen::Vector3d::UnitX()},
                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                       control_points));
}

TEST(UniformBspline,
     ConstrainedLeastSquaresKeepsReconnectAnchorsTargetAndStartBoundaryExact)
{
  const double interval = 0.2;
  const std::vector<Eigen::Vector3d> guide{
      {0.0, 0.0, 0.0},   {0.15, 0.08, 0.0}, {0.35, -0.04, 0.0},
      {0.55, 0.30, 0.0},  {0.75, 0.55, 0.0}, {0.95, 0.42, 0.0},
      {1.15, 0.10, 0.0},  {1.35, -0.20, 0.0}, {1.55, 0.0, 0.0}};
  const std::vector<Eigen::Vector3d> derivatives{
      {0.6, 0.0, 0.0}, {0.5, 0.1, 0.0},
      {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  const std::vector<int> exact_indices{3, 6,
                                       static_cast<int>(guide.size()) - 1};

  Eigen::MatrixXd control_points;
  ASSERT_TRUE(codegroup_scanplanner::UniformBspline::
                  parameterizeToBsplineWithExactPointConstraints(
                      interval, guide, derivatives, exact_indices, true,
                      control_points));
  codegroup_scanplanner::UniformBspline spline(
      control_points, 3, interval);

  EXPECT_LE((spline.evaluateDeBoorT(0.0) - guide.front()).norm(), 1e-8);
  auto velocity = spline.getDerivative();
  const auto acceleration = velocity.getDerivative();
  EXPECT_TRUE(velocity.evaluateDeBoorT(0.0).isApprox(
      derivatives[0], 1e-8));
  EXPECT_LE((acceleration.evaluateDeBoorT(0.0) - derivatives[2]).norm(),
            1e-8);

  for (const int index : exact_indices)
  {
    const Eigen::Vector3d actual = spline.evaluateDeBoorT(
        interval * static_cast<double>(index));
    EXPECT_TRUE(actual.isApprox(guide[index], 1e-8))
        << "index=" << index << " actual=" << actual.transpose()
        << " expected=" << guide[index].transpose();
  }

  // The interior A-star guide remains a soft objective rather than a sequence
  // of hidden exact constraints.  At least one unconstrained guide point must
  // therefore retain a measurable least-squares residual for this data set.
  double maximum_unconstrained_residual = 0.0;
  for (std::size_t index = 1; index + 1 < guide.size(); ++index)
  {
    if (std::find(exact_indices.begin(), exact_indices.end(),
                  static_cast<int>(index)) != exact_indices.end())
      continue;
    maximum_unconstrained_residual = std::max(
        maximum_unconstrained_residual,
        (spline.evaluateDeBoorT(interval * static_cast<double>(index)) -
         guide[index])
            .norm());
  }
  EXPECT_GT(maximum_unconstrained_residual, 1e-5);
}

TEST(UniformBspline, ConstrainedLeastSquaresRejectsInvalidExactPointIndex)
{
  const std::vector<Eigen::Vector3d> guide{
      Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(),
      2.0 * Eigen::Vector3d::UnitX(), 3.0 * Eigen::Vector3d::UnitX(),
      4.0 * Eigen::Vector3d::UnitX()};
  const std::vector<Eigen::Vector3d> derivatives(
      4, Eigen::Vector3d::Zero());
  Eigen::MatrixXd control_points;
  EXPECT_FALSE(codegroup_scanplanner::UniformBspline::
                   parameterizeToBsplineWithExactPointConstraints(
                       0.2, guide, derivatives,
                       {static_cast<int>(guide.size())}, true,
                       control_points));
}

TEST(UniformBspline, FullyConstrainedReferenceKeepsEveryNodeAndStartStateExact)
{
  const double interval = 0.1;
  std::vector<Eigen::Vector3d> guide;
  for (int index = 0; index < 12; ++index)
  {
    const double x = 0.05 * index;
    guide.emplace_back(x, 0.02 * std::sin(0.4 * index), 0.5);
  }
  const std::vector<Eigen::Vector3d> derivatives{
      {0.5, 0.0, 0.0}, {0.5, 0.0, 0.0},
      {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
  std::vector<int> exact_indices(guide.size());
  std::iota(exact_indices.begin(), exact_indices.end(), 0);

  Eigen::MatrixXd control_points;
  ASSERT_TRUE(codegroup_scanplanner::UniformBspline::
                  parameterizeToBsplineWithExactPointConstraints(
                      interval, guide, derivatives, exact_indices, true,
                      control_points));
  codegroup_scanplanner::UniformBspline spline(
      control_points, 3, interval);
  for (std::size_t index = 0; index < guide.size(); ++index)
  {
    EXPECT_LE((spline.evaluateDeBoorT(interval * index) - guide[index]).norm(),
              1e-8);
  }
  EXPECT_LE((spline.getDerivative().evaluateDeBoorT(0.0) - derivatives[0]).norm(),
            1e-8);
  EXPECT_LE((spline.getDerivative().getDerivative().evaluateDeBoorT(0.0) -
             derivatives[2]).norm(),
            1e-8);
}
