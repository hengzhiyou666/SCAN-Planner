#include <gtest/gtest.h>

#include <plan_env/double_cylinder_geometry.h>
#include <plan_env/grid_map.h>

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace
{
class DirectCorridorTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    char** argv = nullptr;
    if (!rclcpp::ok())
      rclcpp::init(argc, argv);

    std::vector<rclcpp::Parameter> parameters{
        {"grid_map.resolution", 0.25},
        {"grid_map.sliding_map_size_x", 4.0},
        {"grid_map.sliding_map_size_y", 4.0},
        {"grid_map.sliding_map_size_z", 2.0},
        {"grid_map.map_sliding_en", false},
        {"grid_map.occupancy_frame_history_count", 2},
        {"grid_map.obstacles_inflation_z_up", 0.0},
        {"grid_map.obstacles_inflation_z_down", 0.0},
        {"grid_map.double_cylinder_radius", 0.4},
        {"grid_map.double_cylinder_offset", 0.0},
        {"grid_map.skip_pixel", 1},
        {"grid_map.p_hit", 0.85},
        {"grid_map.p_miss", 0.30},
        {"grid_map.p_min", 0.12},
        {"grid_map.p_max", 0.98},
        {"grid_map.p_occ", 0.80},
        {"grid_map.max_ray_length", 3.0},
        {"grid_map.ground_height", 0.0},
        {"grid_map.sensor_type", "lidar"},
        {"grid_map.cloud_is_world", true},
        {"grid_map.need_extrinsic", false},
    };
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    node_ = std::make_shared<rclcpp::Node>("direct_corridor_test", options);
    map_ = std::make_unique<class4_GridMap3D>();
    map_->initMap(node_.get());
  }

  static void TearDownTestSuite()
  {
    map_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    map_->resetBuffer();
  }

  void fillMapFree()
  {
    Eigen::Vector3d origin;
    Eigen::Vector3d size;
    map_->getRegion(origin, size);
    const double resolution = map_->getResolution();
    const Eigen::Vector3i voxel_count = (size / resolution).array().round().cast<int>();
    for (int x = 0; x < voxel_count.x(); ++x)
      for (int y = 0; y < voxel_count.y(); ++y)
        for (int z = 0; z < voxel_count.z(); ++z)
        {
          const Eigen::Vector3d position =
              origin + resolution * (Eigen::Vector3d(x, y, z) + Eigen::Vector3d::Constant(0.5));
          map_->setOccupancy(position, 0.0);
        }
  }

  static std::shared_ptr<rclcpp::Node> node_;
  static std::unique_ptr<class4_GridMap3D> map_;
};

std::shared_ptr<rclcpp::Node> DirectCorridorTest::node_;
std::unique_ptr<class4_GridMap3D> DirectCorridorTest::map_;

TEST(DoubleCylinderGeometry, YawPlusPiProducesSameUnorderedCenters)
{
  const Eigen::Vector3d center(1.0, -2.0, 0.5);
  const double yaw = 0.37;
  const double offset = 0.18;
  const auto first =
      plan_env_geometry::doubleCylinderCenters(center, yaw, offset);
  const auto second = plan_env_geometry::doubleCylinderCenters(
      center, yaw + plan_env_geometry::kPi, offset);

  EXPECT_NEAR(plan_env_geometry::symmetricAxisDifference(
                  yaw, yaw + plan_env_geometry::kPi),
              0.0, 1e-12);
  EXPECT_NEAR(plan_env_geometry::unorderedCenterPairMotion(first, second),
              0.0, 1e-12);
}

TEST(DoubleCylinderGeometry, RotationMarginSurvivesTranslationCancellation)
{
  const double offset = 0.18;
  const double axis_change = 12.0 * plan_env_geometry::kPi / 180.0;
  const Eigen::Vector3d center_before = Eigen::Vector3d::Zero();
  const Eigen::Vector3d heading_before(1.0, 0.0, 0.0);
  const Eigen::Vector3d heading_after(
      std::cos(axis_change), std::sin(axis_change), 0.0);
  const Eigen::Vector3d center_after =
      center_before + offset * (heading_before - heading_after);
  const auto before = plan_env_geometry::doubleCylinderCenters(
      center_before, 0.0, offset);
  const auto after = plan_env_geometry::doubleCylinderCenters(
      center_after, axis_change, offset);

  // 前圆柱的端点位移被中心平移恰好抵消，但区间内的旋转
  // 扫掠仍必须保留在水平安全余量中。
  EXPECT_NEAR((before[0] - after[0]).norm(), 0.0, 1e-12);
  const auto margins = plan_env_geometry::composeSweepMargins(
      0.01, 0.002, axis_change, offset, 0.0);
  ASSERT_TRUE(margins.valid);
  const double expected_rotation =
      2.0 * offset * std::sin(0.5 * axis_change);
  EXPECT_NEAR(margins.rotation, expected_rotation, 1e-12);
  EXPECT_NEAR(margins.horizontal, 0.01 + expected_rotation, 1e-12);
  EXPECT_NEAR(margins.vertical, 0.002, 1e-12);
}

TEST(DoubleCylinderGeometry, AxisChangeBoundFailsClosedOnlyForLowSpeedSegment)
{
  const double low_speed_bound =
      plan_env_geometry::conservativeAxisChangeBound(
          0.0, 0.5, 0.0025, 0.01);
  EXPECT_NEAR(low_speed_bound, 0.5 * plan_env_geometry::kPi, 1e-12);

  const double constant_velocity_bound =
      plan_env_geometry::conservativeAxisChangeBound(
          0.5, 0.0, 0.0025, 0.01);
  EXPECT_NEAR(constant_velocity_bound, 0.0, 1e-12);

  const double accelerating_bound =
      plan_env_geometry::conservativeAxisChangeBound(
          0.5, 0.5, 0.0025, 0.01);
  const double expected = 0.5 / (0.5 - 0.5 * 0.0025) * 0.0025;
  EXPECT_NEAR(accelerating_bound, expected, 1e-12);
}

TEST_F(DirectCorridorTest, ClassifiesRawVoxelsWithoutInflation)
{
  const Eigen::Vector3d position(0.125, 0.125, 0.625);
  const Eigen::Vector3d inflated_neighbor(0.375, 0.125, 0.625);
  EXPECT_EQ(map_->queryRawVoxel(position), class4_GridMap3D::RawVoxelState::UNKNOWN);

  map_->setOccupancy(position, 0.0);
  EXPECT_EQ(map_->queryRawVoxel(position), class4_GridMap3D::RawVoxelState::FREE);

  map_->setOccupancy(inflated_neighbor, 0.0);
  map_->setOccupancy(position, 1.0);
  EXPECT_EQ(map_->queryRawVoxel(position), class4_GridMap3D::RawVoxelState::OCCUPIED);
  EXPECT_EQ(map_->getInflateOccupancy(inflated_neighbor, 0.0), 1);
  EXPECT_EQ(map_->queryRawVoxel(inflated_neighbor), class4_GridMap3D::RawVoxelState::FREE);
  EXPECT_EQ(map_->queryRawVoxel(Eigen::Vector3d(2.0, 0.0, 0.5)),
            class4_GridMap3D::RawVoxelState::OUTSIDE);
}

TEST_F(DirectCorridorTest, RecentFrameHistoryUsesConfiguredTwoFrameUnion)
{
  ASSERT_EQ(map_->getOccupancyFrameHistoryCount(), 2);
  const Eigen::Vector3d first(-0.875, 0.125, 0.625);
  const Eigen::Vector3d second(0.125, 0.125, 0.625);
  const Eigen::Vector3d third(0.875, 0.125, 0.625);

  // 同一帧重复命中同一体素只计一次。
  map_->updateRecentOccupancyFrame({first, first});
  EXPECT_EQ(map_->queryRawVoxel(first),
            class4_GridMap3D::RawVoxelState::OCCUPIED);

  map_->updateRecentOccupancyFrame({second});
  EXPECT_EQ(map_->queryRawVoxel(first),
            class4_GridMap3D::RawVoxelState::OCCUPIED);
  EXPECT_EQ(map_->queryRawVoxel(second),
            class4_GridMap3D::RawVoxelState::OCCUPIED);

  // 第三帧到来后第一帧退出历史，只剩第二、三帧的并集。
  map_->updateRecentOccupancyFrame({third});
  EXPECT_EQ(map_->queryRawVoxel(first),
            class4_GridMap3D::RawVoxelState::FREE);
  EXPECT_EQ(map_->queryRawVoxel(second),
            class4_GridMap3D::RawVoxelState::OCCUPIED);
  EXPECT_EQ(map_->queryRawVoxel(third),
            class4_GridMap3D::RawVoxelState::OCCUPIED);
}

TEST_F(DirectCorridorTest, ResetClearsRecentFrameHistory)
{
  const Eigen::Vector3d old_point(-0.875, 0.125, 0.625);
  const Eigen::Vector3d new_point(0.875, 0.125, 0.625);
  map_->updateRecentOccupancyFrame({old_point});
  ASSERT_EQ(map_->queryRawVoxel(old_point),
            class4_GridMap3D::RawVoxelState::OCCUPIED);

  map_->resetBuffer();
  EXPECT_EQ(map_->queryRawVoxel(old_point),
            class4_GridMap3D::RawVoxelState::UNKNOWN);
  map_->updateRecentOccupancyFrame({new_point});
  EXPECT_NE(map_->queryRawVoxel(old_point),
            class4_GridMap3D::RawVoxelState::OCCUPIED);
  EXPECT_EQ(map_->queryRawVoxel(new_point),
            class4_GridMap3D::RawVoxelState::OCCUPIED);
}

TEST_F(DirectCorridorTest, StartObstacleSphereUsesExactVoxelAabbDistance)
{
  fillMapFree();
  const Eigen::Vector3d occupied_voxel_center(0.375, 0.125, 0.625);
  map_->setOccupied(occupied_voxel_center);

  // 该体素AABB的X下边界为0.25。球心x=-0.04时最近距离恰为0.29m，
  // 必须触发；球心x=-0.06时最近距离为0.31m，不应触发。
  const auto inside = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(-0.04, 0.125, 0.625), 0.30);
  ASSERT_TRUE(inside.valid);
  EXPECT_FALSE(inside.clear);
  EXPECT_EQ(inside.blocked_state,
            class4_GridMap3D::RawVoxelState::OCCUPIED);

  const auto outside = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(-0.06, 0.125, 0.625), 0.30);
  ASSERT_TRUE(outside.valid);
  EXPECT_TRUE(outside.clear);
}

TEST_F(DirectCorridorTest, StartObstacleSphereIsThreeDimensional)
{
  fillMapFree();
  map_->setOccupied(Eigen::Vector3d(0.125, 0.125, 0.625));

  // XY完全相同，但占据体素AABB的最低Z为0.50，距离球心0.375m。
  const auto result = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(0.125, 0.125, 0.125), 0.30);
  ASSERT_TRUE(result.valid);
  EXPECT_TRUE(result.clear);
}

TEST_F(DirectCorridorTest, StartObstacleSphereIgnoresUnknownOutsideAndBelowGround)
{
  const auto unknown = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(0.0, 0.0, 0.625), 0.30);
  ASSERT_TRUE(unknown.valid);
  EXPECT_TRUE(unknown.clear);

  const auto outside = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(1.90, 0.0, 0.625), 0.30);
  ASSERT_TRUE(outside.valid);
  EXPECT_TRUE(outside.clear);

  const auto below_ground = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(0.0, 0.0, -0.40), 0.30);
  ASSERT_TRUE(below_ground.valid);
  EXPECT_TRUE(below_ground.clear);

  // 即使球心在地面以下，只要球体与地图交集内确实存在占据体素，仍应阻塞。
  fillMapFree();
  map_->setOccupied(Eigen::Vector3d(0.125, 0.125, 0.125));
  const auto intersecting_occupied = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(0.125, 0.125, -0.10), 0.30);
  ASSERT_TRUE(intersecting_occupied.valid);
  EXPECT_FALSE(intersecting_occupied.clear);
  EXPECT_EQ(intersecting_occupied.blocked_state,
            class4_GridMap3D::RawVoxelState::OCCUPIED);

  const auto invalid = map_->checkRawOccupiedSphere(
      Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.5),
      0.30);
  EXPECT_FALSE(invalid.valid);
}

TEST_F(DirectCorridorTest, UnknownPolicyIsExplicit)
{
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  const std::vector<Eigen::Vector3d> path{{-0.5, 0.0, 0.5}, {0.5, 0.0, 0.5}};
  parameters.unknown_is_obstacle = true;
  const auto blocked = map_->checkDirectCorridor(path, parameters);
  ASSERT_TRUE(blocked.valid);
  EXPECT_FALSE(blocked.clear);
  EXPECT_EQ(blocked.blocked_state, class4_GridMap3D::RawVoxelState::UNKNOWN);
  EXPECT_EQ(blocked.path_sample_index, 0U);

  parameters.unknown_is_obstacle = false;
  const auto clear = map_->checkDirectCorridor(path, parameters);
  EXPECT_TRUE(clear.valid);
  EXPECT_TRUE(clear.clear);
}

TEST_F(DirectCorridorTest, SweepsLeftOfPolylineTangentAndReturnsFirstHit)
{
  fillMapFree();
  map_->setOccupied(Eigen::Vector3d(-0.375, 0.375, 0.625));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.5;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  const auto result = map_->checkDirectCorridor(
      {{-1.0, 0.0, 0.5}, {1.0, 0.0, 0.5}}, parameters);
  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.clear);
  EXPECT_EQ(result.blocked_state, class4_GridMap3D::RawVoxelState::OCCUPIED);
  EXPECT_EQ(result.path_sample_index, 2U);
  EXPECT_NEAR(result.blocked_position.x(), -0.5, 1e-12);
  EXPECT_NEAR(result.blocked_position.y(), 0.25, 1e-12);
}

TEST_F(DirectCorridorTest, SingleCrossSectionUsesTheCandidateHeading)
{
  fillMapFree();
  map_->setOccupied(Eigen::Vector3d(0.125, 0.375, 0.625));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.25;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  const Eigen::Vector3d center(0.125, 0.125, 0.625);
  const auto facing_x =
      map_->checkDirectCorridorCrossSection(center, 0.0, parameters);
  ASSERT_TRUE(facing_x.valid);
  EXPECT_FALSE(facing_x.clear);
  EXPECT_EQ(facing_x.blocked_state,
            class4_GridMap3D::RawVoxelState::OCCUPIED);
  EXPECT_TRUE(facing_x.blocked_position.isApprox(
      Eigen::Vector3d(0.125, 0.375, 0.625)));

  const auto facing_y = map_->checkDirectCorridorCrossSection(
      center, 0.5 * std::acos(-1.0), parameters);
  ASSERT_TRUE(facing_y.valid);
  EXPECT_TRUE(facing_y.clear);
}

TEST_F(DirectCorridorTest, HorizontalMarginDoesNotAffectGroundExtent)
{
  fillMapFree();
  const Eigen::Vector3d center(0.0, 0.0, 0.125);

  const auto horizontal_only =
      map_->checkOrientedInflatedBodySafetyEnvelope(
          center, 0.0, 0.25, 0.0);
  ASSERT_TRUE(horizontal_only.valid);
  EXPECT_TRUE(horizontal_only.clear);

  const auto vertical_crossing =
      map_->checkOrientedInflatedBodySafetyEnvelope(
          center, 0.0, 0.0, 0.13);
  ASSERT_TRUE(vertical_crossing.valid);
  EXPECT_FALSE(vertical_crossing.clear);
  EXPECT_EQ(vertical_crossing.blocked_state,
            class4_GridMap3D::RawVoxelState::OUTSIDE);
}

TEST_F(DirectCorridorTest, YawInvariantEnvelopeCoversEveryCandidateHeading)
{
  fillMapFree();
  const Eigen::Vector3d center(0.125, 0.125, 0.625);
  map_->setOccupied(Eigen::Vector3d(0.375, 0.375, 0.625));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.5;
  parameters.right_width = 0.5;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;
  parameters.unknown_is_obstacle = false;

  // The obstacle is not on the lateral line for an x-directed edge.
  const auto facing_x =
      map_->checkDirectCorridorCrossSection(center, 0.0, parameters);
  ASSERT_TRUE(facing_x.valid);
  EXPECT_TRUE(facing_x.clear);

  // A continuously rotating spline can expose the same center at another
  // heading.  The yaw-independent disk must therefore reject it.
  const auto facing_minus_45 = map_->checkDirectCorridorCrossSection(
      center, -0.25 * std::acos(-1.0), parameters);
  ASSERT_TRUE(facing_minus_45.valid);
  EXPECT_FALSE(facing_minus_45.clear);

  const auto envelope = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, 0.0);
  ASSERT_TRUE(envelope.valid);
  EXPECT_FALSE(envelope.clear);
  EXPECT_EQ(envelope.blocked_state,
            class4_GridMap3D::RawVoxelState::OCCUPIED);
}

TEST_F(DirectCorridorTest, YawInvariantEnvelopeCoversInflatedCylinderRotation)
{
  std::vector<rclcpp::Parameter> parameters{
      {"grid_map.resolution", 0.25},
      {"grid_map.sliding_map_size_x", 4.0},
      {"grid_map.sliding_map_size_y", 4.0},
      {"grid_map.sliding_map_size_z", 2.0},
      {"grid_map.map_sliding_en", false},
      {"grid_map.obstacles_inflation_z_up", 0.0},
      {"grid_map.obstacles_inflation_z_down", 0.0},
      {"grid_map.double_cylinder_radius", 0.1},
      {"grid_map.double_cylinder_offset", 0.5},
      {"grid_map.skip_pixel", 1},
      {"grid_map.p_hit", 0.85},
      {"grid_map.p_miss", 0.30},
      {"grid_map.p_min", 0.12},
      {"grid_map.p_max", 0.98},
      {"grid_map.p_occ", 0.80},
      {"grid_map.max_ray_length", 3.0},
      {"grid_map.ground_height", 0.0},
      {"grid_map.sensor_type", "lidar"},
      {"grid_map.cloud_is_world", true},
      {"grid_map.need_extrinsic", false},
  };
  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  auto offset_node = std::make_shared<rclcpp::Node>(
      "yaw_invariant_inflate_envelope_test", options);
  auto offset_map = std::make_unique<class4_GridMap3D>();
  offset_map->initMap(offset_node.get());
  offset_map->resetBuffer();

  const Eigen::Vector3d center(0.0, 0.0, 0.5);
  offset_map->setOccupied(Eigen::Vector3d(0.0, 0.5, 0.5));
  // The fixed x heading probes front/rear along +/-x and is clear.
  ASSERT_EQ(offset_map->getInflateOccupancy(center, 0.0), 0);

  class4_GridMap3D::DirectCorridorParams corridor;
  corridor.left_width = 0.0;
  corridor.right_width = 0.0;
  corridor.up_height = 0.0;
  corridor.down_height = 0.0;
  corridor.resolution = 0.25;
  corridor.unknown_is_obstacle = false;
  const auto envelope = offset_map->checkDirectCorridorSafetyEnvelope(
      center, corridor, 0.0);
  ASSERT_TRUE(envelope.valid);
  EXPECT_FALSE(envelope.clear);
  EXPECT_TRUE(envelope.inflated_collision);

  // The oriented API must not inherit the arbitrary-yaw union's side
  // rejection. The obstacle is hit only after rotating the body by 90 deg.
  const auto oriented_x =
      offset_map->checkOrientedInflatedBodySafetyEnvelope(center, 0.0, 0.0);
  ASSERT_TRUE(oriented_x.valid);
  EXPECT_TRUE(oriented_x.clear);
  const auto oriented_y = offset_map->checkOrientedInflatedBodySafetyEnvelope(
      center, 0.5 * std::acos(-1.0), 0.0);
  ASSERT_TRUE(oriented_y.valid);
  EXPECT_FALSE(oriented_y.clear);
  EXPECT_TRUE(oriented_y.inflated_collision);

  // 关闭独立raw矩形走廊时，任意yaw的双圆柱inflate包络仍必须保留。
  corridor.enabled = false;
  const auto inflate_only_envelope =
      offset_map->checkDirectCorridorSafetyEnvelope(center, corridor, 0.0);
  ASSERT_TRUE(inflate_only_envelope.valid);
  EXPECT_FALSE(inflate_only_envelope.clear);
  EXPECT_TRUE(inflate_only_envelope.inflated_collision);
  corridor.enabled = true;

  // Obstacle-side Z inflation is zero in this fixture. A vertically displaced
  // spline center can still move the cylinder into the next Z voxel, so the
  // centerline margin must also be swept in the inflate layer.
  offset_map->resetBuffer();
  offset_map->setOccupied(Eigen::Vector3d(0.0, 0.5, 0.875));
  const auto without_vertical_deviation =
      offset_map->checkDirectCorridorSafetyEnvelope(center, corridor, 0.0);
  ASSERT_TRUE(without_vertical_deviation.valid);
  EXPECT_TRUE(without_vertical_deviation.clear);
  const auto with_vertical_deviation =
      offset_map->checkDirectCorridorSafetyEnvelope(center, corridor, 0.25);
  ASSERT_TRUE(with_vertical_deviation.valid);
  EXPECT_FALSE(with_vertical_deviation.clear);
  EXPECT_TRUE(with_vertical_deviation.inflated_collision);

  // The fixed-yaw front center lies in the preceding free voxel. A bounded
  // inter-sample translation reaches the adjacent thin occupied voxel and
  // must be caught by voxel-AABB/disk intersection, not lattice point probes.
  offset_map->resetBuffer();
  const Eigen::Vector3d shifted_center(0.125, 0.125, 0.625);
  offset_map->setOccupied(Eigen::Vector3d(0.875, 0.125, 0.625));
  const auto no_inter_sample_margin =
      offset_map->checkOrientedInflatedBodySafetyEnvelope(
          shifted_center, 0.0, 0.0);
  ASSERT_TRUE(no_inter_sample_margin.valid);
  EXPECT_TRUE(no_inter_sample_margin.clear);
  const auto with_inter_sample_margin =
      offset_map->checkOrientedInflatedBodySafetyEnvelope(
          shifted_center, 0.0, 0.13);
  ASSERT_TRUE(with_inter_sample_margin.valid);
  EXPECT_FALSE(with_inter_sample_margin.clear);
  EXPECT_TRUE(with_inter_sample_margin.inflated_collision);

  // The complete possible front-cylinder center set crosses the continuous
  // map boundary even though its nominal center is still inside.
  offset_map->resetBuffer();
  const Eigen::Vector3d near_boundary_center(1.4, 0.0, 0.5);
  const auto nominal_inside =
      offset_map->checkOrientedInflatedBodySafetyEnvelope(
          near_boundary_center, 0.0, 0.0);
  ASSERT_TRUE(nominal_inside.valid);
  EXPECT_TRUE(nominal_inside.clear);
  const auto boundary_crossing =
      offset_map->checkOrientedInflatedBodySafetyEnvelope(
          near_boundary_center, 0.0, 0.11);
  ASSERT_TRUE(boundary_crossing.valid);
  EXPECT_FALSE(boundary_crossing.clear);
  EXPECT_EQ(boundary_crossing.blocked_state,
            class4_GridMap3D::RawVoxelState::OUTSIDE);

  const auto invalid_margin =
      offset_map->checkOrientedInflatedBodySafetyEnvelope(
          center, 0.0, -0.01);
  EXPECT_FALSE(invalid_margin.valid);
  EXPECT_FALSE(invalid_margin.clear);
}

TEST_F(DirectCorridorTest,
       InflateOnlyEnvelopeCoversOneVoxelBetweenTrajectorySamples)
{
  std::vector<rclcpp::Parameter> parameters{
      {"grid_map.resolution", 0.05},
      {"grid_map.sliding_map_size_x", 2.0},
      {"grid_map.sliding_map_size_y", 2.0},
      {"grid_map.sliding_map_size_z", 1.0},
      {"grid_map.map_sliding_en", false},
      {"grid_map.obstacles_inflation_z_up", 0.0},
      {"grid_map.obstacles_inflation_z_down", 0.0},
      // Keep only the occupied voxel itself in the inflated buffer.  A strict
      // zero radius produces no inflation offsets in the legacy map code.
      {"grid_map.double_cylinder_radius", 0.001},
      {"grid_map.double_cylinder_offset", 0.0},
      {"grid_map.skip_pixel", 1},
      {"grid_map.p_hit", 0.85},
      {"grid_map.p_miss", 0.30},
      {"grid_map.p_min", 0.12},
      {"grid_map.p_max", 0.98},
      {"grid_map.p_occ", 0.80},
      {"grid_map.max_ray_length", 2.0},
      {"grid_map.ground_height", 0.0},
      {"grid_map.sensor_type", "lidar"},
      {"grid_map.cloud_is_world", true},
      {"grid_map.need_extrinsic", false},
  };
  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  auto thin_voxel_node = std::make_shared<rclcpp::Node>(
      "inflate_only_thin_voxel_test", options);
  auto thin_voxel_map = std::make_unique<class4_GridMap3D>();
  thin_voxel_map->initMap(thin_voxel_node.get());
  thin_voxel_map->resetBuffer();

  const Eigen::Vector3d obstacle(0.025, 0.025, 0.525);
  const Eigen::Vector3d before(-0.030, 0.025, 0.525);
  const Eigen::Vector3d after(0.080, 0.025, 0.525);
  thin_voxel_map->setOccupied(obstacle);
  ASSERT_EQ(thin_voxel_map->getInflateOccupancy(before, 0.0), 0);
  ASSERT_EQ(thin_voxel_map->getInflateOccupancy(after, 0.0), 0);

  class4_GridMap3D::DirectCorridorParams corridor;
  corridor.enabled = false;
  corridor.resolution = 0.05;
  corridor.unknown_is_obstacle = false;
  // The old fixed-time check could inspect only before/after and miss the
  // occupied middle voxel.  The continuous spatial recheck adds the maximum
  // nearest-sample distance to the arbitrary-yaw inflate envelope.
  const auto before_envelope =
      thin_voxel_map->checkDirectCorridorSafetyEnvelope(
          before, corridor, 0.0, 0.030000001);
  const auto after_envelope =
      thin_voxel_map->checkDirectCorridorSafetyEnvelope(
          after, corridor, 0.0, 0.030000001);
  ASSERT_TRUE(before_envelope.valid);
  ASSERT_TRUE(after_envelope.valid);
  EXPECT_FALSE(before_envelope.clear);
  EXPECT_FALSE(after_envelope.clear);
  EXPECT_TRUE(before_envelope.inflated_collision);
  EXPECT_TRUE(after_envelope.inflated_collision);
}

TEST_F(DirectCorridorTest,
       YawInvariantEnvelopeHandlesUnknownOutsideAndBelowGround)
{
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  const Eigen::Vector3d center(0.125, 0.125, 0.625);
  parameters.unknown_is_obstacle = true;
  const auto unknown_blocked = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, 0.0);
  ASSERT_TRUE(unknown_blocked.valid);
  EXPECT_FALSE(unknown_blocked.clear);
  EXPECT_EQ(unknown_blocked.blocked_state,
            class4_GridMap3D::RawVoxelState::UNKNOWN);

  parameters.unknown_is_obstacle = false;
  const auto unknown_allowed = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, 0.0);
  ASSERT_TRUE(unknown_allowed.valid);
  EXPECT_TRUE(unknown_allowed.clear);

  fillMapFree();
  parameters.left_width = 0.5;
  parameters.right_width = 0.5;
  const auto outside_blocked = map_->checkDirectCorridorSafetyEnvelope(
      Eigen::Vector3d(1.875, 0.0, 0.625), parameters, 0.0);
  ASSERT_TRUE(outside_blocked.valid);
  EXPECT_FALSE(outside_blocked.clear);
  EXPECT_EQ(outside_blocked.blocked_state,
            class4_GridMap3D::RawVoxelState::OUTSIDE);

  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.down_height = 0.5;
  const auto below_ground_ignored = map_->checkDirectCorridorSafetyEnvelope(
      Eigen::Vector3d(0.125, 0.125, 0.1), parameters, 0.0);
  ASSERT_TRUE(below_ground_ignored.valid);
  EXPECT_TRUE(below_ground_ignored.clear);

  const auto center_below_ground_blocked =
      map_->checkDirectCorridorSafetyEnvelope(
          Eigen::Vector3d(0.125, 0.125, -0.01), parameters, 0.0);
  ASSERT_TRUE(center_below_ground_blocked.valid);
  EXPECT_FALSE(center_below_ground_blocked.clear);
  EXPECT_EQ(center_below_ground_blocked.blocked_state,
            class4_GridMap3D::RawVoxelState::OUTSIDE);
}

TEST_F(DirectCorridorTest, YawInvariantEnvelopeRejectsInvalidInput)
{
  fillMapFree();
  class4_GridMap3D::DirectCorridorParams parameters;
  const Eigen::Vector3d center(0.125, 0.125, 0.625);

  const auto negative_margin = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, -0.01);
  EXPECT_FALSE(negative_margin.valid);
  EXPECT_FALSE(negative_margin.clear);

  const auto nonfinite_margin = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(nonfinite_margin.valid);
  EXPECT_FALSE(nonfinite_margin.clear);

  parameters.resolution = 0.0;
  const auto invalid_resolution = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, 0.0);
  EXPECT_FALSE(invalid_resolution.valid);
  EXPECT_FALSE(invalid_resolution.clear);

  parameters.resolution = 0.25;
  const auto invalid_epsilon = map_->checkDirectCorridorSafetyEnvelope(
      center, parameters, 0.0, -1e-9);
  EXPECT_FALSE(invalid_epsilon.valid);
  EXPECT_FALSE(invalid_epsilon.clear);
}

TEST_F(DirectCorridorTest, ReportsSeparatedBlockedIntervalsWithSafeAnchors)
{
  fillMapFree();
  map_->setOccupied(Eigen::Vector3d(-0.75, 0.0, 0.5));
  map_->setOccupied(Eigen::Vector3d(0.75, 0.0, 0.5));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  const auto result = map_->checkDirectCorridor(
      {{-1.5, 0.0, 0.5}, {1.5, 0.0, 0.5}}, parameters);
  ASSERT_TRUE(result.valid);
  ASSERT_FALSE(result.clear);
  ASSERT_EQ(result.blocked_intervals.size(), 2U);

  const auto &first = result.blocked_intervals[0];
  ASSERT_EQ(first.blocked_samples.size(), 1U);
  EXPECT_TRUE(first.has_entry_anchor);
  EXPECT_TRUE(first.has_exit_anchor);
  EXPECT_NEAR(first.entry_path_s, 0.5, 1e-12);
  EXPECT_NEAR(first.blocked_samples.front().path_s, 0.75, 1e-12);
  EXPECT_NEAR(first.exit_path_s, 1.0, 1e-12);
  EXPECT_TRUE(first.entry_anchor.isApprox(Eigen::Vector3d(-1.0, 0.0, 0.5)));
  EXPECT_TRUE(first.exit_anchor.isApprox(Eigen::Vector3d(-0.5, 0.0, 0.5)));

  const auto &second = result.blocked_intervals[1];
  ASSERT_EQ(second.blocked_samples.size(), 1U);
  EXPECT_TRUE(second.has_entry_anchor);
  EXPECT_TRUE(second.has_exit_anchor);
  EXPECT_NEAR(second.entry_path_s, 2.0, 1e-12);
  EXPECT_NEAR(second.blocked_samples.front().path_s, 2.25, 1e-12);
  EXPECT_NEAR(second.exit_path_s, 2.5, 1e-12);
  EXPECT_TRUE(second.entry_anchor.isApprox(Eigen::Vector3d(0.5, 0.0, 0.5)));
  EXPECT_TRUE(second.exit_anchor.isApprox(Eigen::Vector3d(1.0, 0.0, 0.5)));

  EXPECT_EQ(result.path_sample_index, 3U);
  EXPECT_EQ(result.blocked_state, class4_GridMap3D::RawVoxelState::OCCUPIED);
}

TEST_F(DirectCorridorTest, MarksMissingAnchorsAtBlockedPathEnds)
{
  fillMapFree();
  map_->setOccupied(Eigen::Vector3d(-1.5, 0.0, 0.5));
  map_->setOccupied(Eigen::Vector3d(1.5, 0.0, 0.5));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  const auto result = map_->checkDirectCorridor(
      {{-1.5, 0.0, 0.5}, {1.5, 0.0, 0.5}}, parameters);
  ASSERT_TRUE(result.valid);
  ASSERT_FALSE(result.clear);
  ASSERT_EQ(result.blocked_intervals.size(), 2U);

  const auto &at_start = result.blocked_intervals.front();
  ASSERT_EQ(at_start.blocked_samples.size(), 1U);
  EXPECT_FALSE(at_start.has_entry_anchor);
  EXPECT_TRUE(at_start.has_exit_anchor);
  EXPECT_NEAR(at_start.entry_path_s, 0.0, 1e-12);
  EXPECT_NEAR(at_start.exit_path_s, 0.25, 1e-12);

  const auto &at_end = result.blocked_intervals.back();
  ASSERT_EQ(at_end.blocked_samples.size(), 1U);
  EXPECT_TRUE(at_end.has_entry_anchor);
  EXPECT_FALSE(at_end.has_exit_anchor);
  EXPECT_NEAR(at_end.entry_path_s, 2.75, 1e-12);
  EXPECT_NEAR(at_end.exit_path_s, 3.0, 1e-12);
}

TEST_F(DirectCorridorTest, IgnoresBelowGroundButBlocksAboveMap)
{
  fillMapFree();
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.4;
  parameters.resolution = 0.2;

  const std::vector<Eigen::Vector3d> path{{-0.5, 0.0, 0.1}, {0.5, 0.0, 0.1}};
  const auto ground_clear = map_->checkDirectCorridor(path, parameters);
  ASSERT_TRUE(ground_clear.valid);
  EXPECT_TRUE(ground_clear.clear);

  parameters.down_height = 0.0;
  parameters.up_height = 2.0;
  const auto above_map = map_->checkDirectCorridor(path, parameters);
  ASSERT_TRUE(above_map.valid);
  EXPECT_FALSE(above_map.clear);
  EXPECT_EQ(above_map.blocked_state, class4_GridMap3D::RawVoxelState::OUTSIDE);
  EXPECT_EQ(above_map.path_sample_index, 0U);
}
}  // namespace
