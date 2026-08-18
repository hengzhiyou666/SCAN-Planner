#include <gtest/gtest.h>

#include <plan_manage/global_path_progress.h>

#include <algorithm>
#include <cmath>

namespace codegroup_scanplanner
{
namespace
{
GlobalPathProgressParameters permissiveParameters()
{
  GlobalPathProgressParameters parameters;
  parameters.search_backward_distance = 0.5;
  parameters.search_forward_distance = 2.0;
  parameters.max_lateral_distance = 0.8;
  parameters.max_heading_error_rad = 3.14159265358979323846;
  parameters.max_jump_distance = 1.0;
  parameters.backward_tolerance = 0.1;
  parameters.displacement_scale = 2.0;
  parameters.displacement_slack = 0.05;
  return parameters;
}
}  // namespace

TEST(GlobalPathProgress, AdvancesInOrderOnStraightPath)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}}, false));
  auto parameters = permissiveParameters();

  EXPECT_TRUE(route.update({0.45, 0.02, 0}, {1, 0, 0}, 0.45, parameters));
  EXPECT_NEAR(route.progress_s, 0.45, 1e-6);
  EXPECT_EQ(route.next_unfinished_point_index, 1U);

  EXPECT_TRUE(route.update({1.15, 0.01, 0}, {1, 0, 0}, 0.70, parameters));
  EXPECT_TRUE(route.update({1.65, 0.01, 0}, {1, 0, 0}, 0.50, parameters));
  EXPECT_NEAR(route.progress_s, 1.65, 1e-6);
  EXPECT_EQ(route.next_unfinished_point_index, 2U);
}

TEST(GlobalPathProgress, StationaryNoiseDoesNotEatPoints)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {0.2, 0, 0}, {0.4, 0, 0}, {1.0, 0, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.displacement_slack = 0.03;

  for (int i = 0; i < 50; ++i)
  {
    const double noise = (i % 2 == 0) ? 0.01 : -0.01;
    route.update({noise, 0.01, 0}, {1, 0, 0}, 0.002, parameters);
  }
  EXPECT_LE(route.progress_s, 0.03 + 1e-6);
  EXPECT_EQ(route.next_unfinished_point_index, 1U);
}

TEST(GlobalPathProgress, UShapeDoesNotJumpToNearbyReturnBranch)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{0, 0, 0}, {2, 0, 0}, {2, 0.5, 0}, {0, 0.5, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.search_forward_distance = 0.8;
  parameters.max_jump_distance = 0.4;
  parameters.max_lateral_distance = 0.2;
  parameters.max_heading_error_rad = 1.3962634015954636;

  ASSERT_TRUE(route.update({0.3, 0.03, 0}, {1, 0, 0}, 0.3, parameters));
  EXPECT_EQ(route.current_segment_index, 0U);
  EXPECT_LT(route.progress_s, 0.5);

  EXPECT_FALSE(route.update({0.35, 0.47, 0}, {1, 0, 0}, 0.05, parameters));
  EXPECT_EQ(route.current_segment_index, 0U);
  EXPECT_NEAR(route.progress_s, 0.3, 1e-6);
}

TEST(GlobalPathProgress, CrossingPathDoesNotSwitchToFutureSegment)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{-2, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 0, 0}, {-2, 2, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.search_forward_distance = 0.7;
  parameters.max_jump_distance = 0.4;

  ASSERT_TRUE(route.update({-1.7, 0.01, 0}, {1, 0, 0}, 0.3, parameters));
  ASSERT_TRUE(route.update({-1.35, 0.01, 0}, {1, 0, 0}, 0.35, parameters));
  ASSERT_TRUE(route.update({-1.0, 0.01, 0}, {1, 0, 0}, 0.35, parameters));
  ASSERT_TRUE(route.update({-0.65, 0.01, 0}, {1, 0, 0}, 0.35, parameters));
  ASSERT_TRUE(route.update({-0.25, 0.01, 0}, {1, 0, 0}, 0.40, parameters));
  ASSERT_TRUE(route.update({0.0, 0.01, 0}, {1, 0, 0}, 0.25, parameters));
  EXPECT_EQ(route.current_segment_index, 0U);
  const double before = route.progress_s;
  route.update({0.0, 0.02, 0}, {1, 0, 0}, 0.2, parameters);
  EXPECT_EQ(route.current_segment_index, 0U);
  EXPECT_LT(route.progress_s - before, 0.4 + 1e-6);
}

TEST(GlobalPathProgress, OpenPathWithCoincidentEndsStartsAtZero)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {2, 0, 0}, {2, 2, 0}, {0, 0, 0}}, false));
  auto parameters = permissiveParameters();
  for (int index = 0; index < 20; ++index)
    route.update({0.002, -0.002, 0}, {1, 0, 0}, 0.001, parameters);
  EXPECT_LT(route.progress_s, 0.01);
  EXPECT_GT(route.remainingDistance(), 6.0);
}

TEST(GlobalPathProgress, ClosedLoopOnlyCountsLapAfterSequentialSeamCrossing)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 0}}, true));
  auto parameters = permissiveParameters();
  parameters.search_forward_distance = 1.5;
  parameters.max_jump_distance = 1.2;

  EXPECT_EQ(route.lap_count, 0U);
  EXPECT_EQ(route.confirmed_seam_crossings, 0U);
  ASSERT_TRUE(route.update({0.4, 0.0, 0}, {1, 0, 0}, 0.4, parameters));
  ASSERT_TRUE(route.update({0.9, 0.0, 0}, {1, 0, 0}, 0.5, parameters));
  ASSERT_TRUE(route.update({1.0, 0.5, 0}, {0, 1, 0}, 0.5, parameters));
  ASSERT_TRUE(route.update({0.9, 1.0, 0}, {-1, 0, 0}, 0.5, parameters));
  ASSERT_TRUE(route.update({0.3, 1.0, 0}, {-1, 0, 0}, 0.6, parameters));
  ASSERT_TRUE(route.update({0.0, 0.5, 0}, {0, -1, 0}, 0.5, parameters));
  EXPECT_EQ(route.lap_count, 0U);
  EXPECT_EQ(route.confirmed_seam_crossings, 0U);
  ASSERT_TRUE(route.update({0.2, 0.0, 0}, {1, 0, 0}, 0.7, parameters));
  EXPECT_EQ(route.lap_count, 1U);
  EXPECT_EQ(route.confirmed_seam_crossings, 1U);
  EXPECT_NEAR(route.progress_s, 0.2, 1e-6);
}

TEST(GlobalPathProgress, ClosedLoopRejectsProjectionAcrossSeamWithoutCurrentMotion)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 0}}, true));
  auto parameters = permissiveParameters();
  parameters.search_forward_distance = 1.5;
  parameters.max_jump_distance = 1.2;

  ASSERT_TRUE(route.update({0.5, 0.0, 0}, {1, 0, 0}, 0.5, parameters));
  ASSERT_TRUE(route.update({1.0, 0.4, 0}, {0, 1, 0}, 0.9, parameters));
  ASSERT_TRUE(route.update({0.6, 1.0, 0}, {-1, 0, 0}, 1.0, parameters));
  ASSERT_TRUE(route.update({0.0, 0.4, 0}, {0, -1, 0}, 1.0, parameters));
  ASSERT_NEAR(route.progress_s, 3.6, 1e-6);

  const double old_unwrapped_s = route.unwrapped_progress_s;
  EXPECT_FALSE(route.update({0.2, 0.0, 0}, {1, 0, 0}, 0.0, parameters));
  EXPECT_NEAR(route.unwrapped_progress_s, old_unwrapped_s, 1e-9);
  EXPECT_NEAR(route.progress_s, 3.6, 1e-9);
  EXPECT_EQ(route.confirmed_seam_crossings, 0U);
  EXPECT_EQ(route.lap_count, 0U);

  ASSERT_TRUE(route.update({0.2, 0.0, 0}, {1, 0, 0}, 0.6, parameters));
  EXPECT_NEAR(route.unwrapped_progress_s, 4.2, 1e-9);
  EXPECT_NEAR(route.progress_s, 0.2, 1e-9);
  EXPECT_EQ(route.confirmed_seam_crossings, 1U);
  EXPECT_EQ(route.lap_count, 1U);
}

TEST(GlobalPathProgress, ClosedLoopMappedProgressRequiresBothSeamGatesAndMotion)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 0}}, true));
  auto parameters = permissiveParameters();
  parameters.search_forward_distance = 1.5;
  parameters.max_jump_distance = 1.2;

  ASSERT_TRUE(route.advanceFromLocalPathMapping(1.0, 1.0, parameters));
  ASSERT_TRUE(route.advanceFromLocalPathMapping(2.0, 1.0, parameters));
  ASSERT_TRUE(route.advanceFromLocalPathMapping(3.0, 1.0, parameters));
  ASSERT_TRUE(route.advanceFromLocalPathMapping(3.4, 0.4, parameters));

  // 旧进度尚未进入末端0.5m门区，即使有真实位移也不能跨缝。
  EXPECT_FALSE(route.advanceFromLocalPathMapping(4.1, 0.7, parameters));
  EXPECT_NEAR(route.unwrapped_progress_s, 3.4, 1e-9);
  EXPECT_EQ(route.confirmed_seam_crossings, 0U);

  ASSERT_TRUE(route.advanceFromLocalPathMapping(3.7, 0.3, parameters));
  // 已进入门区，但当前调用没有正向真实位移证据，仍不能跨缝。
  EXPECT_FALSE(route.advanceFromLocalPathMapping(4.2, 0.0, parameters));
  EXPECT_NEAR(route.unwrapped_progress_s, 3.7, 1e-9);
  EXPECT_EQ(route.confirmed_seam_crossings, 0U);

  ASSERT_TRUE(route.advanceFromLocalPathMapping(4.2, 0.5, parameters));
  EXPECT_NEAR(route.progress_s, 0.2, 1e-9);
  EXPECT_EQ(route.confirmed_seam_crossings, 1U);
  EXPECT_EQ(route.lap_count, 1U);
}

TEST(GlobalPathProgress, SampleRangeKeepsTheOrderedUShape)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}}, false));
  const auto samples = route.sampleRange(0.0, route.total_path_length, 0.5);
  ASSERT_GE(samples.size(), 11U);
  EXPECT_NEAR(samples.front().x(), 0.0, 1e-9);
  EXPECT_NEAR(samples.front().y(), 0.0, 1e-9);
  EXPECT_NEAR(samples.back().x(), 0.0, 1e-9);
  EXPECT_NEAR(samples.back().y(), 1.0, 1e-9);
  EXPECT_NEAR(route.pointAtS(2.5).x(), 2.0, 1e-9);
  EXPECT_NEAR(route.pointAtS(2.5).y(), 0.5, 1e-9);
}

TEST(GlobalPathProgress, SampleRangeDoesNotRepeatDenseCollinearVertices)
{
  std::vector<Eigen::Vector3d> dense_straight_path;
  for (int index = 0; index <= 20; ++index)
    dense_straight_path.emplace_back(index * 0.1, 0.0, 0.0);

  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(dense_straight_path, false));
  const auto samples = route.sampleRangeWithS(0.0, 2.0, 0.2);
  ASSERT_EQ(samples.size(), 11U);
  for (std::size_t index = 0; index < samples.size(); ++index)
  {
    EXPECT_NEAR(samples[index].unwrapped_s, index * 0.2, 1e-9);
    EXPECT_NEAR(samples[index].position.x(), index * 0.2, 1e-9);
    EXPECT_NEAR(samples[index].position.y(), 0.0, 1e-9);
  }
}

TEST(GlobalPathProgress, SampleRangeKeepsNonAlignedCornerButDropsCollinearVertices)
{
  const std::vector<Eigen::Vector3d> path{
      {0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.2, 0.0, 0.0},
      {0.3, 0.0, 0.0}, {0.4, 0.0, 0.0}, {0.5, 0.0, 0.0},
      {0.6, 0.0, 0.0}, {0.7, 0.0, 0.0}, {0.8, 0.0, 0.0},
      {0.9, 0.0, 0.0}, {1.03, 0.0, 0.0}, {1.03, 1.0, 0.0}};
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(path, false));

  const auto samples = route.sampleRangeWithS(0.0, route.total_path_length, 0.2);
  const auto contains_s = [&samples](double expected) {
    return std::any_of(samples.begin(), samples.end(), [expected](const auto &sample) {
      return std::abs(sample.unwrapped_s - expected) < 1e-9;
    });
  };
  EXPECT_TRUE(contains_s(1.03));
  EXPECT_FALSE(contains_s(0.1));
  EXPECT_FALSE(contains_s(0.3));
  EXPECT_FALSE(contains_s(0.9));
}

TEST(GlobalPathProgress, ClosedLoopSampleRangePreservesCornerAcrossSeam)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 0}}, true));

  const auto samples = route.sampleRangeWithS(3.65, 4.35, 0.3);
  ASSERT_EQ(samples.size(), 5U);
  const std::vector<double> expected_s{3.65, 3.95, 4.0, 4.25, 4.35};
  for (std::size_t index = 0; index < expected_s.size(); ++index)
    EXPECT_NEAR(samples[index].unwrapped_s, expected_s[index], 1e-9);
  EXPECT_TRUE(samples[2].position.isApprox(Eigen::Vector3d::Zero(), 1e-9));
  EXPECT_TRUE(samples[2].tangent.isApprox(Eigen::Vector3d::UnitX(), 1e-9));
}

TEST(GlobalPathProgress, TangentAtCornerUsesTheOutgoingSegment)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(
      {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}}, false));

  const Eigen::Vector3d tangent = route.tangentAtS(1.0);
  EXPECT_NEAR(tangent.x(), 0.0, 1e-9);
  EXPECT_NEAR(tangent.y(), 1.0, 1e-9);
  EXPECT_NEAR(tangent.z(), 0.0, 1e-9);
}

TEST(GlobalPathProgress, LocalPathMappingAdvancesButCannotJump)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}, false));
  auto parameters = permissiveParameters();
  ASSERT_TRUE(route.update({0, 0, 0}, {1, 0, 0}, 0.0, parameters));
  EXPECT_TRUE(route.advanceFromLocalPathMapping(0.4, 0.2, parameters));
  EXPECT_NEAR(route.progress_s, 0.4, 1e-9);
  EXPECT_FALSE(route.advanceFromLocalPathMapping(1.5, 0.1, parameters));
  EXPECT_NEAR(route.progress_s, 0.4, 1e-9);
}

TEST(GlobalPathProgress, ProjectionSlackIsAOneTimeCumulativeBudget)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {2, 0, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.displacement_scale = 1.0;
  parameters.displacement_slack = 0.05;
  parameters.max_jump_distance = 1.0;

  ASSERT_TRUE(route.update({0.06, 0, 0}, {1, 0, 0}, 0.01, parameters));
  EXPECT_NEAR(route.progress_s, 0.06, 1e-9);

  // 旧实现会在每帧重新加0.05m slack，因而每0.01m真实运动可推进0.06m。
  double cumulative_motion = 0.01;
  for (int frame = 0; frame < 9; ++frame)
  {
    route.update({route.progress_s + 0.06, 0, 0}, {1, 0, 0}, 0.01,
                 parameters);
    cumulative_motion += 0.01;
    EXPECT_LE(route.unwrapped_progress_s,
              cumulative_motion * parameters.displacement_scale +
                  parameters.displacement_slack + 1e-9);
  }
  EXPECT_LE(route.progress_s, 0.15 + 1e-9);
}

TEST(GlobalPathProgress, MappingSlackIsAOneTimeCumulativeBudget)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {2, 0, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.displacement_scale = 1.0;
  parameters.displacement_slack = 0.05;
  parameters.max_jump_distance = 1.0;

  ASSERT_TRUE(route.advanceFromLocalPathMapping(0.06, 0.01, parameters));
  EXPECT_NEAR(route.progress_s, 0.06, 1e-9);
  double cumulative_motion = 0.01;
  for (int frame = 0; frame < 9; ++frame)
  {
    route.advanceFromLocalPathMapping(route.unwrapped_progress_s + 0.06,
                                      0.01, parameters);
    cumulative_motion += 0.01;
    EXPECT_LE(route.unwrapped_progress_s,
              cumulative_motion * parameters.displacement_scale +
                  parameters.displacement_slack + 1e-9);
  }
  EXPECT_LE(route.progress_s, 0.15 + 1e-9);
}

TEST(GlobalPathProgress, SwitchingToLocalMappingDoesNotRefillGlobalSlack)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {2, 0, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.displacement_scale = 1.0;
  parameters.displacement_slack = 0.05;
  parameters.max_jump_distance = 1.0;

  ASSERT_TRUE(route.update({0.06, 0, 0}, {1, 0, 0}, 0.01, parameters));
  EXPECT_FALSE(route.advanceFromLocalPathMapping(0.12, 0.01, parameters));
  EXPECT_NEAR(route.unwrapped_progress_s, 0.06, 1e-9);
  EXPECT_LE(route.unwrapped_progress_s,
            0.02 * parameters.displacement_scale +
                parameters.displacement_slack + 1e-9);
}

TEST(GlobalPathProgress, StationaryFramesCannotSpendRemainingSlack)
{
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize({{0, 0, 0}, {2, 0, 0}}, false));
  auto parameters = permissiveParameters();
  parameters.displacement_scale = 1.0;
  parameters.displacement_slack = 0.10;

  ASSERT_TRUE(route.advanceFromLocalPathMapping(0.05, 0.05, parameters));
  const double confirmed = route.unwrapped_progress_s;
  for (int frame = 0; frame < 20; ++frame)
  {
    EXPECT_FALSE(route.advanceFromLocalPathMapping(
        confirmed + 0.01, 0.0, parameters));
  }
  EXPECT_NEAR(route.unwrapped_progress_s, confirmed, 1e-9);
}

TEST(GlobalPathProgress, ResamplingUsesStrictSpacingAndSharesTheTail)
{
  std::vector<Eigen::Vector3d> points;
  std::vector<double> arc_lengths;
  GlobalPathResamplingStatistics statistics;
  ASSERT_TRUE(resampleGlobalPath({{0, 0, 0}, {1.03, 0, 0}}, 0.2,
                                 points, &statistics, &arc_lengths));
  ASSERT_EQ(arc_lengths.size(), 7U);
  const std::vector<double> expected{0.0, 0.2, 0.4, 0.6, 0.8, 0.915, 1.03};
  for (std::size_t index = 0; index < expected.size(); ++index)
    EXPECT_NEAR(arc_lengths[index], expected[index], 1e-9);
}

TEST(GlobalPathProgress, AdaptiveLookaheadUsesConfiguredSevenToOneSequence)
{
  const std::vector<double> candidates =
      buildAdaptiveLookaheadCandidates(7.0, true, 1.0, 1.0);
  const std::vector<double> expected{7.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0};
  EXPECT_EQ(candidates, expected);
}

TEST(GlobalPathProgress, AdaptiveLookaheadPreservesRemainingDistanceRemainder)
{
  const std::vector<double> candidates =
      buildAdaptiveLookaheadCandidates(4.3, true, 1.0, 1.0);
  const std::vector<double> expected{4.3, 3.3, 2.3, 1.3, 1.0};
  ASSERT_EQ(candidates.size(), expected.size());
  for (std::size_t index = 0; index < expected.size(); ++index)
    EXPECT_NEAR(candidates[index], expected[index], 1e-9);

  EXPECT_EQ(buildAdaptiveLookaheadCandidates(0.6, true, 1.0, 1.0),
            std::vector<double>({0.6}));
  EXPECT_EQ(buildAdaptiveLookaheadCandidates(7.0, false, 1.0, 1.0),
            std::vector<double>({7.0}));
}

TEST(GlobalPathProgress, ExactCheckpointsDoNotReplaceCornerTopology)
{
  const std::vector<Eigen::Vector3d> geometry{{0, 0, 0}, {1.03, 0, 0}, {1.03, 1, 0}};
  std::vector<Eigen::Vector3d> checkpoints;
  std::vector<double> checkpoint_s;
  ASSERT_TRUE(resampleGlobalPath(geometry, 0.2, checkpoints, nullptr, &checkpoint_s));
  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(geometry, false));
  ASSERT_TRUE(route.setProgressCheckpoints(checkpoints, checkpoint_s));
  const auto samples = route.sampleRangeWithS(0.8, 1.3, 0.2);
  ASSERT_FALSE(samples.empty());
  const bool contains_corner = std::any_of(
      samples.begin(), samples.end(), [](const GlobalPathArcSample &sample) {
        return (sample.position - Eigen::Vector3d(1.03, 0, 0)).norm() < 1e-9;
      });
  EXPECT_TRUE(contains_corner);
}

TEST(GlobalPathProgress, UnfinishedDebugPathKeepsCornerAndCurrentProgress)
{
  const std::vector<Eigen::Vector3d> geometry{{0, 0, 0}, {1.03, 0, 0}, {1.03, 1, 0}};
  std::vector<Eigen::Vector3d> checkpoints;
  std::vector<double> checkpoint_s;
  ASSERT_TRUE(resampleGlobalPath(geometry, 0.2, checkpoints, nullptr, &checkpoint_s));

  GlobalPathProgressData route;
  ASSERT_TRUE(route.initialize(geometry, false));
  ASSERT_TRUE(route.setProgressCheckpoints(checkpoints, checkpoint_s));
  auto parameters = permissiveParameters();
  ASSERT_TRUE(route.update({0.45, 0, 0}, {1, 0, 0}, 0.45, parameters));

  ASSERT_FALSE(route.globalpath_unfinished.empty());
  EXPECT_NEAR(route.globalpath_unfinished.front().x(), 0.45, 1e-9);
  const bool contains_corner = std::any_of(
      route.globalpath_unfinished.begin(), route.globalpath_unfinished.end(),
      [](const Eigen::Vector3d &point) {
        return (point - Eigen::Vector3d(1.03, 0, 0)).norm() < 1e-9;
      });
  EXPECT_TRUE(contains_corner);
}

}  // namespace codegroup_scanplanner
