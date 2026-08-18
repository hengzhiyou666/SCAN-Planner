#include <gtest/gtest.h>

#include <plan_manage/avoidance_smoothness.h>
#include <plan_manage/planner_manager.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace codegroup_scanplanner
{

struct PlannerManagerTestAccess
{
  static bool projectCurveOntoOrderedGuide(
      const std::vector<Eigen::Vector3d> &curve_points,
      const std::vector<LocalReferenceSample> &guide,
      const double max_guide_progress_ratio, const double forward_slack,
      const double max_lateral_distance,
      std::vector<LocalPathProgressSample> *projections)
  {
    return class2_scanplanner_manager::projectCurveOntoOrderedGuideForTest(
        curve_points, guide, max_guide_progress_ratio, forward_slack,
        max_lateral_distance, projections);
  }

  static std::vector<LocalReferenceSample> buildAvoidanceProgressGuide(
      const class2_scanplanner_manager &manager,
      const std::vector<LocalReferenceSample> &reference_samples,
      const std::vector<ResolvedAvoidanceInterval> &avoidance_intervals)
  {
    return manager.buildAvoidanceProgressGuide(reference_samples,
                                               avoidance_intervals);
  }

  static std::vector<LocalPathProgressSample> buildLocalProgressMapping(
      const class2_scanplanner_manager &manager,
      const UniformBspline &position_traj,
      const std::vector<LocalReferenceSample> &reference_samples)
  {
    return manager.buildLocalProgressMapping(position_traj,
                                             reference_samples);
  }

  static double maximumOrderedReferenceDeviation(
      const class2_scanplanner_manager &manager,
      const UniformBspline &position_traj,
      const std::vector<LocalReferenceSample> &reference_samples)
  {
    return manager.maximumOrderedReferenceDeviation(position_traj,
                                                     reference_samples);
  }

  static Eigen::Vector3d alignTerminalVelocityWithReference(
      const Eigen::Vector3d &requested_velocity,
      const std::vector<LocalReferenceSample> &reference_samples)
  {
    return class2_scanplanner_manager::alignTerminalVelocityWithReference(
        requested_velocity, reference_samples);
  }

  static double maximumMergeCurvature(
      const std::vector<LocalPathProgressSample> &progress_mapping,
      const double merge_end_global_s)
  {
    return class2_scanplanner_manager::maximumMergeCurvature(
        progress_mapping, merge_end_global_s);
  }

};

namespace
{

LocalReferenceSample referenceSample(const double x, const double y,
                                     const double global_path_s)
{
  LocalReferenceSample sample;
  sample.position = {x, y, 0.0};
  sample.tangent = Eigen::Vector3d::UnitX();
  sample.global_path_s = global_path_s;
  sample.reference_time = global_path_s;
  return sample;
}

std::vector<LocalReferenceSample> straightReference(const int end_x)
{
  std::vector<LocalReferenceSample> reference;
  for (int x = 0; x <= end_x; ++x)
    reference.push_back(referenceSample(x, 0.0, x));
  return reference;
}

std::vector<LocalReferenceSample> uReferenceUntil(const double end_s)
{
  constexpr double kSpacing = 0.2;
  const int sample_count = static_cast<int>(std::llround(end_s / kSpacing));
  std::vector<LocalReferenceSample> reference;
  reference.reserve(static_cast<std::size_t>(sample_count + 1));
  for (int index = 0; index <= sample_count; ++index)
  {
    const double global_s = kSpacing * index;
    LocalReferenceSample sample;
    if (global_s <= 3.0)
    {
      sample.position = {-global_s, 0.0, 0.0};
      sample.tangent = {-1.0, 0.0, 0.0};
    }
    else if (global_s <= 5.0)
    {
      sample.position = {-3.0, global_s - 3.0, 0.0};
      sample.tangent = {0.0, 1.0, 0.0};
    }
    else
    {
      sample.position = {-3.0 + global_s - 5.0, 2.0, 0.0};
      sample.tangent = {1.0, 0.0, 0.0};
    }
    sample.global_path_s = global_s;
    sample.reference_time = global_s / 0.75;
    reference.push_back(sample);
  }
  return reference;
}

UniformBspline parameterizeRuntimeReference(
    const std::vector<LocalReferenceSample> &reference,
    const Eigen::Vector3d &terminal_velocity)
{
  std::vector<Eigen::Vector3d> point_set;
  point_set.reserve(reference.size());
  for (const auto &sample : reference)
    point_set.push_back(sample.position);

  constexpr double kTimeStep = 0.2 / 0.75 * 1.2;
  const std::vector<Eigen::Vector3d> derivatives{
      Eigen::Vector3d::Zero(), terminal_velocity,
      -0.5 * Eigen::Vector3d::UnitX(), Eigen::Vector3d::Zero()};
  Eigen::MatrixXd control_points;
  UniformBspline::parameterizeToBspline(kTimeStep, point_set, derivatives,
                                        control_points);
  const double time_step_squared = kTimeStep * kTimeStep;
  control_points.col(0) = point_set.front() +
                          (time_step_squared / 3.0) * derivatives[2];
  control_points.col(1) = point_set.front() -
                          (time_step_squared / 6.0) * derivatives[2];
  control_points.col(2) = point_set.front() +
                          (time_step_squared / 3.0) * derivatives[2];
  return UniformBspline(control_points, 3, kTimeStep);
}

const LocalReferenceSample *sampleAtGlobalS(
    const std::vector<LocalReferenceSample> &guide, const double target_s,
    const double tolerance = 1e-9)
{
  const auto match = std::find_if(
      guide.begin(), guide.end(), [&](const LocalReferenceSample &sample) {
        return std::abs(sample.global_path_s - target_s) <= tolerance;
      });
  return match == guide.end() ? nullptr : &*match;
}

ResolvedAvoidanceInterval avoidanceInterval(
    const double entry_s, const double exit_s,
    const std::vector<Eigen::Vector3d> &path)
{
  ResolvedAvoidanceInterval interval;
  interval.entry_global_path_s = entry_s;
  interval.exit_global_path_s = exit_s;
  interval.entry_anchor = path.front();
  interval.exit_anchor = path.back();
  interval.a_star_path = path;
  return interval;
}

}  // namespace

TEST(AvoidanceSmoothnessProfile, ClampsAndSelectsLegacyMode)
{
  const auto below = avoidanceSmoothnessProfileForLevel(-3);
  const auto above = avoidanceSmoothnessProfileForLevel(42);
  EXPECT_EQ(below.requested_level, -3);
  EXPECT_EQ(below.effective_level, 0);
  EXPECT_FALSE(below.legacy_two_point_mode);
  EXPECT_EQ(above.requested_level, 42);
  EXPECT_EQ(above.effective_level, 10);
  EXPECT_TRUE(above.legacy_two_point_mode);
  EXPECT_STREQ(avoidanceSmoothnessModeName(above), "LEGACY_TWO_POINT");
}

TEST(AvoidanceSmoothnessProfile, LevelFiveExactlyPreservesCurrentTuning)
{
  const auto profile = avoidanceSmoothnessProfileForLevel(5);
  EXPECT_EQ(profile.effective_level, 5);
  EXPECT_DOUBLE_EQ(profile.smoothness_multiplier, 1.0);
  EXPECT_DOUBLE_EQ(profile.reference_multiplier, 1.0);
  EXPECT_DOUBLE_EQ(profile.deviation_multiplier, 1.0);
  EXPECT_DOUBLE_EQ(profile.transition_extension, 0.0);
  EXPECT_FALSE(profile.legacy_two_point_mode);
}

TEST(AvoidanceSmoothnessProfile, OrderedReferenceLevelsChangeMonotonically)
{
  auto previous = avoidanceSmoothnessProfileForLevel(0);
  for (int level = 1; level <= 9; ++level)
  {
    const auto current = avoidanceSmoothnessProfileForLevel(level);
    EXPECT_GT(current.smoothness_multiplier,
              previous.smoothness_multiplier);
    EXPECT_LT(current.reference_multiplier,
              previous.reference_multiplier);
    EXPECT_GT(current.deviation_multiplier,
              previous.deviation_multiplier);
    EXPECT_GE(current.transition_extension,
              previous.transition_extension);
    EXPECT_FALSE(current.legacy_two_point_mode);
    previous = current;
  }
}

TEST(PlannerManagerMergeCurvature, EvaluatesOnlyTheFinalMergePrefix)
{
  std::vector<LocalPathProgressSample> mapping;
  constexpr double kRadius = 0.50;
  for (int index = 0; index <= 50; ++index)
  {
    const double angle = (M_PI_2 * index) / 50.0;
    const double local_s = kRadius * angle;
    mapping.push_back({{kRadius * std::sin(angle),
                        kRadius * (1.0 - std::cos(angle)), 0.0},
                       local_s, local_s});
  }
  mapping.push_back({{1.0, 1.0, 0.0}, 2.0, 2.0});
  EXPECT_NEAR(PlannerManagerTestAccess::maximumMergeCurvature(
                  mapping, kRadius * M_PI_2),
              2.0, 2e-3);
}

TEST(PlannerManagerOrderedMapping, RejectsUShapeChordShortcut)
{
  const std::vector<LocalReferenceSample> u_guide = {
      referenceSample(0.0, 0.0, 0.0),
      referenceSample(4.0, 0.0, 4.0),
      referenceSample(4.0, 1.0, 5.0),
      referenceSample(0.0, 1.0, 9.0)};
  const std::vector<Eigen::Vector3d> shortcut = {
      {0.0, 0.0, 0.0}, {0.0, 0.25, 0.0}, {0.0, 0.5, 0.0},
      {0.0, 0.75, 0.0}, {0.0, 1.0, 0.0}};

  std::vector<LocalPathProgressSample> projections;
  EXPECT_FALSE(PlannerManagerTestAccess::projectCurveOntoOrderedGuide(
      shortcut, u_guide, 1.5, 0.05, 10.0, &projections));
  ASSERT_FALSE(projections.empty());
  EXPECT_LT(projections.back().global_path_s, 2.0);
  EXPECT_LT(projections.back().global_path_s,
            u_guide.back().global_path_s - 1.0);
}

TEST(PlannerManagerOrderedMapping, CrossingAtSameXyzDoesNotJumpToFutureProgress)
{
  const std::vector<LocalReferenceSample> crossing_guide = {
      referenceSample(-2.0, 0.0, 0.0),
      referenceSample(0.0, 0.0, 2.0),
      referenceSample(2.0, 0.0, 4.0),
      referenceSample(2.0, 2.0, 6.0),
      referenceSample(0.0, 0.0, 6.0 + std::sqrt(8.0)),
      referenceSample(-2.0, 2.0, 8.0 + std::sqrt(8.0))};
  std::vector<Eigen::Vector3d> curve;
  curve.reserve(crossing_guide.size());
  for (const auto &sample : crossing_guide)
    curve.push_back(sample.position);

  std::vector<LocalPathProgressSample> projections;
  ASSERT_TRUE(PlannerManagerTestAccess::projectCurveOntoOrderedGuide(
      curve, crossing_guide, 1.5, 0.05, 0.5, &projections));
  ASSERT_EQ(projections.size(), crossing_guide.size());
  EXPECT_NEAR(projections[1].global_path_s, 2.0, 1e-9);
  EXPECT_LT(projections[1].global_path_s,
            crossing_guide[4].global_path_s - 1.0);
  for (std::size_t index = 1; index < projections.size(); ++index)
  {
    EXPECT_GE(projections[index].global_path_s + 1e-9,
              projections[index - 1].global_path_s);
  }
}

TEST(PlannerManagerAvoidanceGuide,
     ScalesOnlyInsideOneAvoidanceIntervalByAStarArcLength)
{
  class2_scanplanner_manager manager;
  manager.pp_.max_vel_ = 1.0;
  const auto reference = straightReference(10);
  const auto interval = avoidanceInterval(
      3.0, 6.0,
      {{3.0, 0.0, 0.0}, {3.0, 2.0, 0.0}, {6.0, 2.0, 0.0},
       {6.0, 0.0, 0.0}});

  const auto guide = PlannerManagerTestAccess::buildAvoidanceProgressGuide(
      manager, reference, {interval});
  ASSERT_FALSE(guide.empty());

  for (const double unchanged_s : {0.0, 1.0, 2.0, 7.0, 8.0, 9.0, 10.0})
  {
    const auto *sample = sampleAtGlobalS(guide, unchanged_s);
    ASSERT_NE(sample, nullptr) << "missing reference sample s=" << unchanged_s;
    EXPECT_NEAR(sample->position.x(), unchanged_s, 1e-9);
    EXPECT_NEAR(sample->position.y(), 0.0, 1e-9);
  }

  const double first_detour_s = 3.0 + (2.0 / 7.0) * 3.0;
  const double second_detour_s = 3.0 + (5.0 / 7.0) * 3.0;
  const auto *first_detour = sampleAtGlobalS(guide, first_detour_s, 1e-8);
  const auto *second_detour = sampleAtGlobalS(guide, second_detour_s, 1e-8);
  ASSERT_NE(first_detour, nullptr);
  ASSERT_NE(second_detour, nullptr);
  EXPECT_NEAR(first_detour->position.x(), 3.0, 1e-9);
  EXPECT_NEAR(first_detour->position.y(), 2.0, 1e-9);
  EXPECT_NEAR(second_detour->position.x(), 6.0, 1e-9);
  EXPECT_NEAR(second_detour->position.y(), 2.0, 1e-9);
}

TEST(PlannerManagerAvoidanceGuide, PreservesTwoIndependentAvoidanceIntervals)
{
  class2_scanplanner_manager manager;
  manager.pp_.max_vel_ = 1.0;
  const auto reference = straightReference(12);
  const auto first = avoidanceInterval(
      2.0, 4.0,
      {{2.0, 0.0, 0.0}, {2.0, 1.0, 0.0}, {4.0, 1.0, 0.0},
       {4.0, 0.0, 0.0}});
  const auto second = avoidanceInterval(
      7.0, 9.0,
      {{7.0, 0.0, 0.0}, {7.0, -2.0, 0.0}, {9.0, -2.0, 0.0},
       {9.0, 0.0, 0.0}});

  const auto guide = PlannerManagerTestAccess::buildAvoidanceProgressGuide(
      manager, reference, {first, second});
  ASSERT_FALSE(guide.empty());
  EXPECT_DOUBLE_EQ(guide.front().global_path_s, 0.0);
  EXPECT_DOUBLE_EQ(guide.back().global_path_s, 12.0);

  EXPECT_TRUE(std::any_of(guide.begin(), guide.end(), [](const auto &sample) {
    return sample.global_path_s > 2.0 && sample.global_path_s < 4.0 &&
           sample.position.y() > 0.9;
  }));
  EXPECT_TRUE(std::any_of(guide.begin(), guide.end(), [](const auto &sample) {
    return sample.global_path_s > 7.0 && sample.global_path_s < 9.0 &&
           sample.position.y() < -1.9;
  }));
  for (const double unchanged_s : {5.0, 6.0, 10.0, 11.0})
  {
    const auto *sample = sampleAtGlobalS(guide, unchanged_s);
    ASSERT_NE(sample, nullptr);
    EXPECT_NEAR(sample->position.x(), unchanged_s, 1e-9);
    EXPECT_NEAR(sample->position.y(), 0.0, 1e-9);
  }
  for (std::size_t index = 1; index < guide.size(); ++index)
    EXPECT_GE(guide[index].global_path_s + 1e-9,
              guide[index - 1].global_path_s);
}

TEST(PlannerManagerOrderedMapping,
     ForwardSlackIsOneSharedBudgetIndependentOfSamplingDensity)
{
  std::vector<LocalReferenceSample> guide;
  for (int index = 0; index <= 50; ++index)
  {
    const double x = 0.1 * index;
    guide.push_back(referenceSample(x, 0.0, x));
  }
  const std::vector<Eigen::Vector3d> sparse_curve(2, {5.0, 0.0, 0.0});
  const std::vector<Eigen::Vector3d> dense_curve(101, {5.0, 0.0, 0.0});

  std::vector<LocalPathProgressSample> sparse_projections;
  std::vector<LocalPathProgressSample> dense_projections;
  EXPECT_FALSE(PlannerManagerTestAccess::projectCurveOntoOrderedGuide(
      sparse_curve, guide, 1.5, 0.1, 10.0, &sparse_projections));
  EXPECT_FALSE(PlannerManagerTestAccess::projectCurveOntoOrderedGuide(
      dense_curve, guide, 1.5, 0.1, 10.0, &dense_projections));
  ASSERT_EQ(sparse_projections.size(), sparse_curve.size());
  ASSERT_EQ(dense_projections.size(), dense_curve.size());
  EXPECT_NEAR(sparse_projections.back().local_path_s, 0.1, 1e-9);
  EXPECT_NEAR(dense_projections.back().local_path_s, 0.1, 1e-9);
  EXPECT_NEAR(dense_projections.back().local_path_s,
              sparse_projections.back().local_path_s, 1e-9);
}

TEST(PlannerManagerOrderedMapping,
     LocalProgressMappingUsesExactReferenceEndpointProgress)
{
  Eigen::MatrixXd control_points = Eigen::MatrixXd::Zero(3, 8);
  for (Eigen::Index index = 0; index < control_points.cols(); ++index)
    control_points(0, index) = static_cast<double>(index);
  UniformBspline trajectory(control_points, 3, 0.2);
  const double duration = trajectory.getTimeSum();
  ASSERT_GT(duration, 0.0);

  constexpr std::size_t kGuideSamples = 50;
  constexpr double kStartGlobalS = 12.3456789;
  constexpr double kEndGlobalS = 20.7654321;
  std::vector<LocalReferenceSample> reference;
  reference.reserve(kGuideSamples + 1);
  for (std::size_t index = 0; index <= kGuideSamples; ++index)
  {
    const double ratio = static_cast<double>(index) / kGuideSamples;
    LocalReferenceSample sample;
    sample.position = trajectory.evaluateDeBoorT(duration * ratio);
    sample.tangent = Eigen::Vector3d::UnitX();
    sample.global_path_s =
        kStartGlobalS + ratio * (kEndGlobalS - kStartGlobalS);
    sample.reference_time = duration * ratio;
    reference.push_back(sample);
  }

  class2_scanplanner_manager manager;
  manager.pp_.mapping_max_guide_progress_ratio_ = 1.5;
  manager.pp_.mapping_forward_slack_ = 0.1;
  manager.pp_.mapping_max_lateral_distance_ = 0.2;
  const auto mapping = PlannerManagerTestAccess::buildLocalProgressMapping(
      manager, trajectory, reference);

  ASSERT_FALSE(mapping.empty());
  EXPECT_DOUBLE_EQ(mapping.front().global_path_s, kStartGlobalS);
  EXPECT_DOUBLE_EQ(mapping.back().global_path_s, kEndGlobalS);
  EXPECT_DOUBLE_EQ(mapping.front().local_path_s, 0.0);
  EXPECT_GT(mapping.back().local_path_s, 0.0);
}

TEST(PlannerManagerOrderedMapping,
     TerminalSharpCornerUsesIncomingOneSidedVelocityAndRemainsMappable)
{
  const auto reference = uReferenceUntil(5.0);
  const Eigen::Vector3d requested_terminal_velocity =
      0.75 * Eigen::Vector3d::UnitX();
  const Eigen::Vector3d aligned_terminal_velocity =
      PlannerManagerTestAccess::alignTerminalVelocityWithReference(
          requested_terminal_velocity, reference);
  EXPECT_TRUE(aligned_terminal_velocity.isApprox(
      0.75 * Eigen::Vector3d::UnitY(), 1e-12));
  const UniformBspline trajectory =
      parameterizeRuntimeReference(reference, aligned_terminal_velocity);
  class2_scanplanner_manager manager;
  manager.pp_.mapping_max_guide_progress_ratio_ = 1.5;
  manager.pp_.mapping_forward_slack_ = 0.1;
  const double deviation =
      PlannerManagerTestAccess::maximumOrderedReferenceDeviation(
          manager, trajectory, reference);
  EXPECT_TRUE(std::isfinite(deviation));
  EXPECT_LE(deviation, 0.15);
}

TEST(PlannerManagerOrderedMapping,
     TerminalVelocitySwitchesToOutgoingSegmentAfterPassingCorner)
{
  const auto reference = uReferenceUntil(5.2);
  const Eigen::Vector3d requested_terminal_velocity =
      0.75 * Eigen::Vector3d::UnitX();
  const Eigen::Vector3d aligned_terminal_velocity =
      PlannerManagerTestAccess::alignTerminalVelocityWithReference(
          requested_terminal_velocity, reference);
  EXPECT_TRUE(aligned_terminal_velocity.isApprox(
      requested_terminal_velocity, 1e-12));

  const UniformBspline trajectory =
      parameterizeRuntimeReference(reference, aligned_terminal_velocity);
  class2_scanplanner_manager manager;
  manager.pp_.mapping_max_guide_progress_ratio_ = 1.5;
  manager.pp_.mapping_forward_slack_ = 0.1;
  const double deviation =
      PlannerManagerTestAccess::maximumOrderedReferenceDeviation(
          manager, trajectory, reference);
  EXPECT_TRUE(std::isfinite(deviation));
  EXPECT_LE(deviation, 0.15);
}

TEST(PlannerManagerSpatialRecheck,
     UsesDerivativeControlPointBoundInsteadOfConfiguredNominalSpeed)
{
  Eigen::MatrixXd control_points = Eigen::MatrixXd::Zero(3, 8);
  for (Eigen::Index column = 0; column < control_points.cols(); ++column)
    control_points(0, column) = 0.2 * static_cast<double>(column);

  // A short knot interval creates a curve whose actual speed bound is much
  // greater than the planner's usual 0.75m/s nominal setting.  A fixed 33ms
  // check could skip a 5cm voxel; the spatial sampler must increase density.
  UniformBspline trajectory(control_points, 3, 0.02);
  constexpr double kMaximumCurveStep = 0.025;
  std::size_t sample_count = 0;
  double maximum_speed_bound = 0.0;
  ASSERT_TRUE(class2_scanplanner_manager::conservativeSpatialSampleCount(
      trajectory, kMaximumCurveStep, 200000, &sample_count,
      &maximum_speed_bound));
  ASSERT_GT(maximum_speed_bound, 0.0);
  ASSERT_GE(sample_count, 2U);
  EXPECT_LE(trajectory.getTimeSum() * maximum_speed_bound /
                static_cast<double>(sample_count),
            kMaximumCurveStep + 1e-12);
  EXPECT_GT(sample_count, static_cast<std::size_t>(
                              std::ceil(trajectory.getTimeSum() / 0.033)));

  std::size_t rejected_count = 123;
  EXPECT_FALSE(class2_scanplanner_manager::conservativeSpatialSampleCount(
      trajectory, kMaximumCurveStep, sample_count - 1, &rejected_count));
  EXPECT_EQ(rejected_count, 0U);
}

}  // namespace codegroup_scanplanner
