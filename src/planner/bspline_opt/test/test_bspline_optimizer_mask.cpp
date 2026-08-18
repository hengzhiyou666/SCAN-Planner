#include <gtest/gtest.h>

#include <Eigen/Core>
#include <bspline_opt/bspline_optimizer.h>

#include <cmath>
#include <limits>
#include <vector>

namespace codegroup_scanplanner
{

struct BsplineOptimizerTestAccess
{
  struct SegmentSummary
  {
    int first{-1};
    int last{-1};
    double begin_normalized{0.0};
    double end_normalized{0.0};
    bool has_forced_anchors{false};
    Eigen::Vector3d entry_anchor{Eigen::Vector3d::Zero()};
    Eigen::Vector3d exit_anchor{Eigen::Vector3d::Zero()};
  };

  static void initializeMask(BsplineOptimizer &optimizer,
                             const Eigen::MatrixXd &initial_points,
                             int collision_control_index)
  {
    optimizer.order_ = 3;
    optimizer.cps_.resize(initial_points.cols());
    optimizer.cps_.points = initial_points;
    optimizer.rebound_initial_points_ = initial_points;
    optimizer.cps_.direction[collision_control_index].push_back(Eigen::Vector3d::UnitX());
    optimizer.refreshReboundOptimizationMask();
  }

  static const std::vector<bool> &mask(const BsplineOptimizer &optimizer)
  {
    return optimizer.rebound_optimization_mask_;
  }

  static const Eigen::MatrixXd &points(const BsplineOptimizer &optimizer)
  {
    return optimizer.cps_.points;
  }

  static void applyVariables(BsplineOptimizer &optimizer, const std::vector<double> &variables)
  {
    optimizer.applyReboundVariables(variables.data(), static_cast<int>(variables.size()));
  }

  static void zeroFrozenGradients(const BsplineOptimizer &optimizer,
                                  Eigen::MatrixXd &gradient)
  {
    optimizer.zeroFrozenReboundGradients(gradient);
  }

  static Eigen::Vector3d referencePoint(const BsplineOptimizer &optimizer,
                                        double progress)
  {
    return optimizer.orderedReferencePoint(progress);
  }

  static const std::vector<std::pair<double, double>> &forcedIntervals(
      const BsplineOptimizer &optimizer)
  {
    return optimizer.forced_collision_intervals_normalized_;
  }

  static bool forcedInputValid(const BsplineOptimizer &optimizer)
  {
    return optimizer.forced_collision_interval_input_valid_;
  }

  static std::vector<SegmentSummary> buildSegments(
      const BsplineOptimizer &optimizer,
      const std::vector<std::pair<int, int>> &self_detected,
      int supported_begin, int supported_end,
      bool *success = nullptr)
  {
    std::vector<BsplineOptimizer::CollisionSearchSegment> internal;
    const bool built = optimizer.buildCollisionSearchSegments(
        self_detected, supported_begin, supported_end, internal);
    if (success != nullptr)
      *success = built;
    std::vector<SegmentSummary> result;
    result.reserve(internal.size());
    for (const auto &segment : internal)
    {
      result.push_back({segment.first_control_index,
                        segment.last_control_index,
                        segment.begin_normalized,
                        segment.end_normalized,
                        segment.has_forced_anchors,
                        segment.entry_anchor,
                        segment.exit_anchor});
    }
    return result;
  }

  static bool validateAndPinPath(std::vector<Eigen::Vector3d> &path,
                                 const Eigen::Vector3d &start,
                                 const Eigen::Vector3d &end,
                                 double resolution,
                                 bool accept_adjusted_endpoints = false)
  {
    BsplineOptimizer optimizer;
    optimizer.setAcceptAdjustedAStarEndpoints(accept_adjusted_endpoints);
    return optimizer.validateAndPinAStarPath(path, start, end, resolution);
  }

  static bool searchEndpoints(const BsplineOptimizer &optimizer,
                              const std::vector<std::pair<int, int>> &self_detected,
                              int supported_begin, int supported_end,
                              std::size_t segment_index,
                              const Eigen::MatrixXd &control_points,
                              Eigen::Vector3d &start, Eigen::Vector3d &end)
  {
    std::vector<BsplineOptimizer::CollisionSearchSegment> segments;
    if (!optimizer.buildCollisionSearchSegments(
            self_detected, supported_begin, supported_end, segments) ||
        segment_index >= segments.size())
      return false;
    return BsplineOptimizer::collisionSearchEndpoints(
        segments[segment_index], control_points, start, end);
  }

  static void recordAStarResult(
      BsplineOptimizer &optimizer,
      const std::vector<std::vector<Eigen::Vector3d>> &paths,
      const std::vector<AStarSearchIntervalMetadata> &metadata)
  {
    optimizer.recordSuccessfulAStarResult(paths, metadata);
  }

  static void failAStarResult(BsplineOptimizer &optimizer)
  {
    optimizer.clearAStarResultOnFailure();
  }

  static void setBaseAvoidanceWeights(BsplineOptimizer &optimizer,
                                      double smoothness,
                                      double reference)
  {
    optimizer.base_lambda_smooth_ = smoothness;
    optimizer.base_lambda_reference_path_ = reference;
    optimizer.lambda1_ = smoothness;
    optimizer.lambda_reference_path_ = reference;
  }

  static std::pair<double, double> avoidanceWeights(
      const BsplineOptimizer &optimizer)
  {
    return {optimizer.lambda1_, optimizer.lambda_reference_path_};
  }
};

TEST(BsplineOptimizerSmoothnessProfile, RecomputesEveryPlanFromBaseWeights)
{
  BsplineOptimizer optimizer;
  BsplineOptimizerTestAccess::setBaseAvoidanceWeights(optimizer, 5.0, 1.0);

  optimizer.setAvoidanceCostMultipliers(2.0, 0.18);
  auto weights = BsplineOptimizerTestAccess::avoidanceWeights(optimizer);
  EXPECT_DOUBLE_EQ(weights.first, 10.0);
  EXPECT_DOUBLE_EQ(weights.second, 0.18);

  optimizer.setAvoidanceCostMultipliers(0.5, 8.0);
  weights = BsplineOptimizerTestAccess::avoidanceWeights(optimizer);
  EXPECT_DOUBLE_EQ(weights.first, 2.5);
  EXPECT_DOUBLE_EQ(weights.second, 8.0);

  optimizer.setAvoidanceCostMultipliers(1.0, 1.0);
  weights = BsplineOptimizerTestAccess::avoidanceWeights(optimizer);
  EXPECT_DOUBLE_EQ(weights.first, 5.0);
  EXPECT_DOUBLE_EQ(weights.second, 1.0);
}

TEST(BsplineOptimizerReference, ProgressMappingPreservesReferenceOrder)
{
  BsplineOptimizer optimizer;
  optimizer.setOrderedReferencePoints({
      Eigen::Vector3d(0.0, 0.0, 0.0),
      Eigen::Vector3d(1.0, 0.0, 0.0),
      Eigen::Vector3d(1.0, 1.0, 0.0),
      Eigen::Vector3d(0.0, 1.0, 0.0)});

  EXPECT_TRUE(BsplineOptimizerTestAccess::referencePoint(optimizer, 0.0).isApprox(
      Eigen::Vector3d(0.0, 0.0, 0.0)));
  EXPECT_TRUE(BsplineOptimizerTestAccess::referencePoint(optimizer, 0.5).isApprox(
      Eigen::Vector3d(1.0, 0.5, 0.0)));
  EXPECT_TRUE(BsplineOptimizerTestAccess::referencePoint(optimizer, 1.0).isApprox(
      Eigen::Vector3d(0.0, 1.0, 0.0)));
}

TEST(BsplineOptimizerCollisionIntervals, NormalizesSortsAndMergesInput)
{
  BsplineOptimizer optimizer;
  optimizer.setForcedCollisionIntervals({
      {0.8, 0.6},
      {-0.2, 0.1},
      {0.05, 0.2},
      {0.4, 0.4},
      {0.9, 1.4},
      {std::numeric_limits<double>::quiet_NaN(), 0.3}});

  const auto &intervals = BsplineOptimizerTestAccess::forcedIntervals(optimizer);
  ASSERT_EQ(intervals.size(), 3U);
  EXPECT_NEAR(intervals[0].first, 0.0, 1e-12);
  EXPECT_NEAR(intervals[0].second, 0.2, 1e-12);
  EXPECT_NEAR(intervals[1].first, 0.6, 1e-12);
  EXPECT_NEAR(intervals[1].second, 0.8, 1e-12);
  EXPECT_NEAR(intervals[2].first, 0.9, 1e-12);
  EXPECT_NEAR(intervals[2].second, 1.0, 1e-12);
}

TEST(BsplineOptimizerCollisionIntervals, AnchoredIntervalsKeepOuterSafeAnchors)
{
  BsplineOptimizer optimizer;
  const Eigen::Vector3d first_entry(1.0, 0.0, 0.0);
  const Eigen::Vector3d first_exit(2.0, 0.0, 0.0);
  const Eigen::Vector3d reversed_entry(7.0, 0.0, 0.0);
  const Eigen::Vector3d reversed_exit(4.0, 0.0, 0.0);
  const Eigen::Vector3d merged_exit(9.0, 0.0, 0.0);
  optimizer.setForcedCollisionIntervalsWithAnchors({
      {0.10, 0.20, first_entry, first_exit},
      {0.70, 0.40, reversed_entry, reversed_exit},
      {0.60, 0.90, Eigen::Vector3d(6.0, 0.0, 0.0), merged_exit}});

  ASSERT_TRUE(BsplineOptimizerTestAccess::forcedInputValid(optimizer));
  const auto segments = BsplineOptimizerTestAccess::buildSegments(
      optimizer, {}, 2, 102);
  ASSERT_EQ(segments.size(), 2U);

  EXPECT_NEAR(segments[0].begin_normalized, 0.10, 1e-12);
  EXPECT_NEAR(segments[0].end_normalized, 0.20, 1e-12);
  EXPECT_TRUE(segments[0].has_forced_anchors);
  EXPECT_TRUE(segments[0].entry_anchor.isApprox(first_entry));
  EXPECT_TRUE(segments[0].exit_anchor.isApprox(first_exit));

  // 0.70 -> 0.40 输入反向时，进度和锚点必须一起交换；再与 0.60 -> 0.90
  // 合并后，A* 使用整个连续阻塞区间最外侧的两个安全锚点。
  EXPECT_NEAR(segments[1].begin_normalized, 0.40, 1e-12);
  EXPECT_NEAR(segments[1].end_normalized, 0.90, 1e-12);
  EXPECT_TRUE(segments[1].has_forced_anchors);
  EXPECT_TRUE(segments[1].entry_anchor.isApprox(reversed_exit));
  EXPECT_TRUE(segments[1].exit_anchor.isApprox(merged_exit));
}

TEST(BsplineOptimizerCollisionIntervals,
     SeparatedAnchoredIntervalsStayIndependentWhenControlRangesOverlap)
{
  BsplineOptimizer optimizer;
  const Eigen::Vector3d first_entry(2.0, 1.0, 0.0);
  const Eigen::Vector3d first_exit(2.5, 1.0, 0.0);
  const Eigen::Vector3d second_entry(3.0, -1.0, 0.0);
  const Eigen::Vector3d second_exit(3.5, -1.0, 0.0);
  optimizer.setForcedCollisionIntervalsWithAnchors({
      {0.20, 0.25, first_entry, first_exit},
      {0.30, 0.35, second_entry, second_exit}});

  bool built = false;
  const auto segments = BsplineOptimizerTestAccess::buildSegments(
      optimizer, {}, 2, 12, &built);
  ASSERT_TRUE(built);
  ASSERT_EQ(segments.size(), 2U);

  // 三次B样条支撑域扩张使两段分别覆盖 [2, 8] 和 [2, 9]，但 normalized
  // 区间之间仍有安全间隔 [0.25, 0.30]，不能跨过它合成一条 A*。
  EXPECT_EQ(segments[0].first, 2);
  EXPECT_EQ(segments[0].last, 8);
  EXPECT_EQ(segments[1].first, 2);
  EXPECT_EQ(segments[1].last, 9);
  EXPECT_LE(segments[1].first, segments[0].last);

  EXPECT_NEAR(segments[0].begin_normalized, 0.20, 1e-12);
  EXPECT_NEAR(segments[0].end_normalized, 0.25, 1e-12);
  EXPECT_TRUE(segments[0].has_forced_anchors);
  EXPECT_TRUE(segments[0].entry_anchor.isApprox(first_entry));
  EXPECT_TRUE(segments[0].exit_anchor.isApprox(first_exit));

  EXPECT_NEAR(segments[1].begin_normalized, 0.30, 1e-12);
  EXPECT_NEAR(segments[1].end_normalized, 0.35, 1e-12);
  EXPECT_TRUE(segments[1].has_forced_anchors);
  EXPECT_TRUE(segments[1].entry_anchor.isApprox(second_entry));
  EXPECT_TRUE(segments[1].exit_anchor.isApprox(second_exit));
}

TEST(BsplineOptimizerCollisionIntervals,
     TouchingAnchoredIntervalsDoNotCountAsTrueOverlap)
{
  BsplineOptimizer optimizer;
  optimizer.setForcedCollisionIntervalsWithAnchors({
      {0.20, 0.30,
       Eigen::Vector3d(2.0, 0.0, 0.0),
       Eigen::Vector3d(3.0, 0.0, 0.0)},
      {0.30, 0.40,
       Eigen::Vector3d(3.0, 1.0, 0.0),
       Eigen::Vector3d(4.0, 1.0, 0.0)}});

  ASSERT_EQ(BsplineOptimizerTestAccess::forcedIntervals(optimizer).size(), 2U);
  const auto segments = BsplineOptimizerTestAccess::buildSegments(
      optimizer, {}, 2, 12);
  ASSERT_EQ(segments.size(), 2U);
  EXPECT_NEAR(segments[0].end_normalized, 0.30, 1e-12);
  EXPECT_NEAR(segments[1].begin_normalized, 0.30, 1e-12);
}

TEST(BsplineOptimizerCollisionIntervals,
     ForcedAnchorsRemainAuthoritativeOverSelfDetectedSupportSlivers)
{
  BsplineOptimizer optimizer;
  const Eigen::Vector3d entry(3.0, 1.0, 0.0);
  const Eigen::Vector3d exit(6.0, 1.0, 0.0);
  optimizer.setForcedCollisionIntervalsWithAnchors({
      {0.30, 0.60, entry, exit}});

  bool built = false;
  const auto segments = BsplineOptimizerTestAccess::buildSegments(
      optimizer, {{2, 12}}, 2, 12, &built);
  ASSERT_TRUE(built);
  ASSERT_EQ(segments.size(), 1U);

  EXPECT_TRUE(segments[0].has_forced_anchors);
  EXPECT_EQ(segments[0].first, 2);
  EXPECT_EQ(segments[0].last, 11);
  EXPECT_TRUE(segments[0].entry_anchor.isApprox(entry));
  EXPECT_TRUE(segments[0].exit_anchor.isApprox(exit));

  Eigen::MatrixXd control_points(3, 13);
  for (int index = 0; index < control_points.cols(); ++index)
    control_points.col(index) = Eigen::Vector3d(index, 0.0, 0.0);
  Eigen::Vector3d search_start;
  Eigen::Vector3d search_end;
  ASSERT_TRUE(BsplineOptimizerTestAccess::searchEndpoints(
      optimizer, {{2, 12}}, 2, 12, 0, control_points,
      search_start, search_end));
  EXPECT_TRUE(search_start.isApprox(entry));
  EXPECT_TRUE(search_end.isApprox(exit));
  EXPECT_FALSE(search_start.isApprox(control_points.col(3)));
  EXPECT_FALSE(search_end.isApprox(control_points.col(11)));
}

TEST(BsplineOptimizerCollisionIntervals, InvalidAnchorInputFailsClosed)
{
  BsplineOptimizer optimizer;
  optimizer.setForcedCollisionIntervalsWithAnchors({
      {0.20, 0.60,
       Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0),
       Eigen::Vector3d(1.0, 0.0, 0.0)}});

  EXPECT_FALSE(BsplineOptimizerTestAccess::forcedInputValid(optimizer));
  bool built = true;
  EXPECT_TRUE(BsplineOptimizerTestAccess::buildSegments(
                  optimizer, {}, 2, 12, &built)
                  .empty());
  EXPECT_FALSE(built);
}

TEST(BsplineOptimizerAStarResult, EndpointValidationPinsExactAnchors)
{
  const Eigen::Vector3d start(-0.93, 0.12, 0.50);
  const Eigen::Vector3d end(1.07, 0.12, 0.50);
  constexpr double resolution = 0.05;
  const Eigen::Vector3d center = 0.5 * (start + end);
  const auto quantized = [&](const Eigen::Vector3d &point) -> Eigen::Vector3d {
    Eigen::Vector3i relative_index;
    const Eigen::Vector3d relative = (point - center) / resolution;
    for (int axis = 0; axis < 3; ++axis)
      relative_index(axis) = static_cast<int>(std::lround(relative(axis)));
    return (center + relative_index.cast<double>() * resolution).eval();
  };
  std::vector<Eigen::Vector3d> path{
      quantized(start),
      Eigen::Vector3d(0.0, 0.5, 0.5),
      quantized(end)};

  ASSERT_TRUE(BsplineOptimizerTestAccess::validateAndPinPath(
      path, start, end, resolution));
  EXPECT_TRUE(path.front().isApprox(start));
  EXPECT_TRUE(path.back().isApprox(end));

  path.front() = start + Eigen::Vector3d(1.0, 0.0, 0.0);
  EXPECT_FALSE(BsplineOptimizerTestAccess::validateAndPinPath(
      path, start, end, resolution));

  const Eigen::Vector3d adjusted_start = path.front();
  const Eigen::Vector3d adjusted_end = path.back();
  EXPECT_TRUE(BsplineOptimizerTestAccess::validateAndPinPath(
      path, start, end, resolution, true));
  EXPECT_TRUE(path.front().isApprox(adjusted_start));
  EXPECT_TRUE(path.back().isApprox(adjusted_end));
}

TEST(BsplineOptimizerAStarResult, FailureClearsLatestPathsAndIntervals)
{
  BsplineOptimizer optimizer;
  const std::vector<std::vector<Eigen::Vector3d>> paths{{
      Eigen::Vector3d(0.0, 0.0, 0.0),
      Eigen::Vector3d(1.0, 1.0, 0.0)}};
  const std::vector<AStarSearchIntervalMetadata> metadata{{
      0.2, 0.7, true,
      Eigen::Vector3d(0.0, 0.0, 0.0),
      Eigen::Vector3d(1.0, 1.0, 0.0)}};
  BsplineOptimizerTestAccess::recordAStarResult(optimizer, paths, metadata);

  ASSERT_TRUE(optimizer.lastAStarSearchSucceeded());
  ASSERT_EQ(optimizer.latestAStarPaths().size(), 1U);
  ASSERT_EQ(optimizer.latestAStarIntervalsNormalized().size(), 1U);
  ASSERT_EQ(optimizer.latestAStarIntervalMetadata().size(), 1U);
  EXPECT_TRUE(optimizer.latestAStarIntervalMetadata().front().has_forced_anchors);
  EXPECT_TRUE(optimizer.latestAStarIntervalMetadata().front().entry.isApprox(
      paths.front().front()));
  EXPECT_TRUE(optimizer.latestAStarIntervalMetadata().front().exit.isApprox(
      paths.front().back()));

  BsplineOptimizerTestAccess::failAStarResult(optimizer);
  EXPECT_FALSE(optimizer.lastAStarSearchSucceeded());
  EXPECT_TRUE(optimizer.latestAStarPaths().empty());
  EXPECT_TRUE(optimizer.latestAStarIntervalsNormalized().empty());
  EXPECT_TRUE(optimizer.latestAStarIntervalMetadata().empty());
}

TEST(BsplineOptimizerMask, FrozenControlPointsIgnoreSolverVariables)
{
  constexpr int kControlPointCount = 16;
  constexpr int kOrder = 3;
  constexpr int kCollisionControlIndex = 8;

  Eigen::MatrixXd initial_points(3, kControlPointCount);
  for (int index = 0; index < kControlPointCount; ++index)
  {
    initial_points.col(index) =
        Eigen::Vector3d(index, 10.0 + index, 20.0 + index);
  }

  BsplineOptimizer optimizer;
  BsplineOptimizerTestAccess::initializeMask(
      optimizer, initial_points, kCollisionControlIndex);

  const std::vector<bool> &mask = BsplineOptimizerTestAccess::mask(optimizer);
  ASSERT_EQ(mask.size(), static_cast<std::size_t>(kControlPointCount));
  for (int index = 0; index < kControlPointCount; ++index)
  {
    const bool expected_movable = index >= 5 && index <= 11;
    EXPECT_EQ(mask[index], expected_movable) << "control index " << index;
  }

  const int variable_control_count = kControlPointCount - 2 * kOrder;
  std::vector<double> variables(3 * variable_control_count);
  for (int offset = 0; offset < variable_control_count; ++offset)
  {
    const int control_index = kOrder + offset;
    Eigen::Map<Eigen::Vector3d>(variables.data() + 3 * offset) =
        Eigen::Vector3d(100.0 + control_index,
                        200.0 + control_index,
                        300.0 + control_index);
  }

  BsplineOptimizerTestAccess::applyVariables(optimizer, variables);
  const Eigen::MatrixXd &result_points =
      BsplineOptimizerTestAccess::points(optimizer);
  for (int control_index = 0; control_index < kOrder; ++control_index)
  {
    EXPECT_TRUE(result_points.col(control_index).isApprox(
        initial_points.col(control_index)));
    EXPECT_TRUE(result_points.col(kControlPointCount - 1 - control_index).isApprox(
        initial_points.col(kControlPointCount - 1 - control_index)));
  }
  for (int control_index = kOrder;
       control_index < kControlPointCount - kOrder;
       ++control_index)
  {
    if (mask[control_index])
    {
      const int offset = control_index - kOrder;
      const Eigen::Map<const Eigen::Vector3d> expected(
          variables.data() + 3 * offset);
      EXPECT_TRUE(result_points.col(control_index).isApprox(expected));
    }
    else
    {
      EXPECT_TRUE(result_points.col(control_index).isApprox(
          initial_points.col(control_index)));
    }
  }

  Eigen::MatrixXd gradient = Eigen::MatrixXd::Ones(3, kControlPointCount);
  BsplineOptimizerTestAccess::zeroFrozenGradients(optimizer, gradient);
  for (int control_index = kOrder;
       control_index < kControlPointCount - kOrder;
       ++control_index)
  {
    if (mask[control_index])
      EXPECT_TRUE(gradient.col(control_index).isApprox(Eigen::Vector3d::Ones()));
    else
      EXPECT_TRUE(gradient.col(control_index).isZero());
  }
}

TEST(BsplineOptimizerMask,
     RequiredCurvePointKeepsExactPositionWithoutFreezingItsTangent)
{
  constexpr int kControlPointCount = 18;
  constexpr int kOrder = 3;
  constexpr int kRequiredSampleIndex = 7;
  Eigen::MatrixXd initial_points(3, kControlPointCount);
  for (int index = 0; index < kControlPointCount; ++index)
    initial_points.col(index) = Eigen::Vector3d(index, 0.0, 0.0);

  BsplineOptimizer optimizer;
  optimizer.setForcedCurvePointConstraints({
      {kRequiredSampleIndex,
       (initial_points.col(kRequiredSampleIndex) +
        4.0 * initial_points.col(kRequiredSampleIndex + 1) +
        initial_points.col(kRequiredSampleIndex + 2)) /
           6.0}});
  BsplineOptimizerTestAccess::initializeMask(
      optimizer, initial_points, kRequiredSampleIndex + 1);

  const auto &mask = BsplineOptimizerTestAccess::mask(optimizer);
  ASSERT_EQ(mask.size(), static_cast<std::size_t>(kControlPointCount));
  EXPECT_TRUE(mask[kRequiredSampleIndex - 1]);
  EXPECT_TRUE(mask[kRequiredSampleIndex]);
  EXPECT_TRUE(mask[kRequiredSampleIndex + 1]);
  EXPECT_TRUE(mask[kRequiredSampleIndex + 2]);
  EXPECT_TRUE(mask[kRequiredSampleIndex + 3]);

  const int variable_control_count = kControlPointCount - 2 * kOrder;
  std::vector<double> variables(3 * variable_control_count);
  for (int offset = 0; offset < variable_control_count; ++offset)
  {
    const int control_index = kOrder + offset;
    Eigen::Map<Eigen::Vector3d>(variables.data() + 3 * offset) =
        Eigen::Vector3d(10.0 + 0.3 * control_index,
                        -2.0 + 0.2 * control_index, 0.0);
  }
  BsplineOptimizerTestAccess::applyVariables(optimizer, variables);

  const Eigen::MatrixXd &projected =
      BsplineOptimizerTestAccess::points(optimizer);
  const Eigen::Vector3d curve_point =
      (projected.col(kRequiredSampleIndex) +
       4.0 * projected.col(kRequiredSampleIndex + 1) +
       projected.col(kRequiredSampleIndex + 2)) /
      6.0;
  EXPECT_TRUE(curve_point.isApprox(
      (initial_points.col(kRequiredSampleIndex) +
       4.0 * initial_points.col(kRequiredSampleIndex + 1) +
       initial_points.col(kRequiredSampleIndex + 2)) /
          6.0,
      1e-9));
  EXPECT_FALSE(projected.col(kRequiredSampleIndex).isApprox(
      initial_points.col(kRequiredSampleIndex)));
  EXPECT_FALSE(projected.col(kRequiredSampleIndex + 2).isApprox(
      initial_points.col(kRequiredSampleIndex + 2)));

  Eigen::MatrixXd gradient = Eigen::MatrixXd::Random(3, kControlPointCount);
  BsplineOptimizerTestAccess::zeroFrozenGradients(optimizer, gradient);
  const Eigen::Vector3d constrained_gradient =
      (gradient.col(kRequiredSampleIndex) +
       4.0 * gradient.col(kRequiredSampleIndex + 1) +
       gradient.col(kRequiredSampleIndex + 2)) /
      6.0;
  EXPECT_LE(constrained_gradient.norm(), 1e-9);
}

} // namespace codegroup_scanplanner
