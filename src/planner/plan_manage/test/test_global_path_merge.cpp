#include <gtest/gtest.h>

#include <plan_manage/global_path_merge.h>

#include <cmath>
#include <vector>

namespace codegroup_scanplanner
{
namespace
{

GlobalPathProgressData makeRoute(
    const std::vector<Eigen::Vector3d> &points)
{
  GlobalPathProgressData route;
  EXPECT_TRUE(route.initialize(points, false));
  return route;
}

const LocalReferenceSample *sampleAt(
    const std::vector<LocalReferenceSample> &samples, const double global_s)
{
  for (const auto &sample : samples)
  {
    if (std::abs(sample.global_path_s - global_s) <= 1e-9)
      return &sample;
  }
  return nullptr;
}

std::vector<Eigen::Vector3d> circlePoints(const double radius)
{
  std::vector<Eigen::Vector3d> points;
  for (int index = 0; index <= 40; ++index)
  {
    const double angle = (M_PI_2 * index) / 40.0;
    points.push_back(
        {radius * std::cos(angle), radius * std::sin(angle), 0.0});
  }
  return points;
}

}  // namespace

TEST(GlobalPathMerge, UsesMinimumDistanceForSmallHorizontalOffset)
{
  GlobalPathMergeParameters parameters;
  EXPECT_NEAR(initialGlobalPathMergeForwardDistance(
                  {0.0, 0.07, 3.0}, Eigen::Vector3d::Zero(), parameters),
              0.50, 1e-12);
}

TEST(GlobalPathMerge, UsesScaledHorizontalOffsetWhenItIsLarger)
{
  GlobalPathMergeParameters parameters;
  EXPECT_NEAR(initialGlobalPathMergeForwardDistance(
                  {0.0, 0.80, 5.0}, Eigen::Vector3d::Zero(), parameters),
              0.80, 1e-12);
}

TEST(GlobalPathMerge, OffsetFadesMonotonicallyAndEndsOnOriginalPath)
{
  const auto route = makeRoute(
      {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}});
  GlobalPathMergeParameters parameters;
  std::vector<LocalReferenceSample> reference;
  GlobalPathMergeInfo info;
  ASSERT_TRUE(buildGlobalPathMergeReference(
      route, {0.0, 0.10, 0.0}, 2.0, 0.50, 0.05, 0.75,
      parameters, &reference, &info));
  ASSERT_GE(reference.size(), 10U);
  EXPECT_NEAR((reference.front().position -
               Eigen::Vector3d(0.0, 0.10, 0.0)).norm(),
              0.0, 1e-12);
  const auto *merge_end = sampleAt(reference, 0.50);
  ASSERT_NE(merge_end, nullptr);
  EXPECT_NEAR(merge_end->position.y(), 0.0, 1e-12);
  EXPECT_NEAR(info.actual_forward_distance, 0.50, 1e-12);

  double previous_offset = 0.11;
  for (const auto &sample : reference)
  {
    if (sample.global_path_s > info.merge_end_global_s + 1e-9)
      break;
    EXPECT_GE(sample.position.y(), -1e-12);
    EXPECT_LE(sample.position.y(), previous_offset + 1e-12);
    previous_offset = sample.position.y();
  }
}

TEST(GlobalPathMerge, PreservesNinetyDegreeAndUShapeVertices)
{
  const auto route = makeRoute({{0.0, 0.0, 0.0},
                                {1.0, 0.0, 0.0},
                                {1.0, 1.0, 0.0},
                                {0.0, 1.0, 0.0}});
  GlobalPathMergeParameters parameters;
  std::vector<LocalReferenceSample> reference;
  GlobalPathMergeInfo info;
  ASSERT_TRUE(buildGlobalPathMergeReference(
      route, {0.0, -0.20, 0.0}, 3.0, 2.0, 0.20, 0.75,
      parameters, &reference, &info));

  const auto *first_corner = sampleAt(reference, 1.0);
  const auto *second_corner = sampleAt(reference, 2.0);
  ASSERT_NE(first_corner, nullptr);
  ASSERT_NE(second_corner, nullptr);
  EXPECT_GT(first_corner->position.x(), 0.99);
  EXPECT_GT(second_corner->position.y(), 0.99);

  const Eigen::Vector2d chord_start = reference.front().position.head<2>();
  const Eigen::Vector2d chord_end =
      sampleAt(reference, info.merge_end_global_s)->position.head<2>();
  const Eigen::Vector2d chord = chord_end - chord_start;
  const double corner_distance_to_chord =
      std::abs(chord.x() *
                   (first_corner->position.y() - chord_start.y()) -
               chord.y() *
                   (first_corner->position.x() - chord_start.x())) /
      chord.norm();
  EXPECT_GT(corner_distance_to_chord, 0.20);
}

TEST(GlobalPathMerge, CurvatureLimitMatchesHalfMeterRadius)
{
  EXPECT_NEAR(maximumPlanarPolylineCurvature(circlePoints(0.50)),
              2.0, 2e-3);
  EXPECT_GT(maximumPlanarPolylineCurvature(circlePoints(0.40)), 2.0);
}

TEST(GlobalPathMerge, ClipsMergeEndToARealTerminalTarget)
{
  const auto route = makeRoute(
      {{0.0, 0.0, 0.0}, {0.30, 0.0, 0.0}});
  GlobalPathMergeParameters parameters;
  std::vector<LocalReferenceSample> reference;
  GlobalPathMergeInfo info;
  ASSERT_TRUE(buildGlobalPathMergeReference(
      route, {0.0, 0.10, 0.0}, 0.30, 0.50, 0.05, 0.75,
      parameters, &reference, &info));
  EXPECT_TRUE(info.clipped_by_local_target);
  EXPECT_NEAR(info.actual_forward_distance, 0.30, 1e-12);
  EXPECT_NEAR(info.merge_end_global_s, 0.30, 1e-12);
  EXPECT_NEAR((reference.back().position - Eigen::Vector3d(0.30, 0.0, 0.0)).norm(),
              0.0, 1e-12);
}

}  // namespace codegroup_scanplanner
