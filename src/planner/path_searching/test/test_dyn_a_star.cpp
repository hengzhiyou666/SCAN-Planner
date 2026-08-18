#include <gtest/gtest.h>

#include <path_searching/dyn_a_star.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

namespace
{
class DynamicAStarTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    int argc = 0;
    char **argv = nullptr;
    if (!rclcpp::ok())
      rclcpp::init(argc, argv);

    std::vector<rclcpp::Parameter> parameters{
        {"grid_map.resolution", 0.25},
        {"grid_map.sliding_map_size_x", 20.0},
        {"grid_map.sliding_map_size_y", 20.0},
        {"grid_map.sliding_map_size_z", 2.0},
        {"grid_map.map_sliding_en", false},
        {"grid_map.obstacles_inflation_z_up", 0.0},
        {"grid_map.obstacles_inflation_z_down", 0.0},
        // A positive radius smaller than one voxel inflates only the occupied
        // voxel itself.  A zero radius intentionally creates no inflation
        // offsets in GridMap and therefore cannot be used by A-star tests.
        {"grid_map.double_cylinder_radius", 0.1},
        {"grid_map.double_cylinder_offset", 0.0},
        {"grid_map.skip_pixel", 1},
        {"grid_map.p_hit", 0.85},
        {"grid_map.p_miss", 0.30},
        {"grid_map.p_min", 0.12},
        {"grid_map.p_max", 0.98},
        {"grid_map.p_occ", 0.80},
        {"grid_map.max_ray_length", 10.0},
        {"grid_map.ground_height", 0.0},
        {"grid_map.sensor_type", "lidar"},
        {"grid_map.cloud_is_world", true},
        {"grid_map.need_extrinsic", false},
    };
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    node_ = std::make_shared<rclcpp::Node>("dynamic_a_star_test", options);
    map_ = std::make_shared<class4_GridMap3D>();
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

  static Eigen::Vector3d point(double x, double y)
  {
    return Eigen::Vector3d(x, y, 0.5);
  }

  void setObstacles(const std::vector<std::pair<int, int>> &cells,
                    const Eigen::Vector2d &origin = Eigen::Vector2d::Zero())
  {
    for (const auto &[x, y] : cells)
      map_->setOccupied(point(origin.x() + x, origin.y() + y));
  }

  static double pathLength(const std::vector<Eigen::Vector3d> &path)
  {
    double length = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i)
      length += (path[i] - path[i - 1]).norm();
    return length;
  }

  static std::shared_ptr<rclcpp::Node> node_;
  static class4_GridMap3D::Ptr map_;
};

std::shared_ptr<rclcpp::Node> DynamicAStarTest::node_;
class4_GridMap3D::Ptr DynamicAStarTest::map_;

TEST_F(DynamicAStarTest, RejectsDiagonalEscapeThroughBlockedCardinalNeighbors)
{
  // The search-grid start is (-2,-2).  All four cardinal neighbors are
  // occupied, while the four diagonal cells remain free.  A valid grid path
  // cannot leave the start without cutting an obstacle corner.
  setObstacles({{-3, -2}, {-1, -2}, {-2, -3}, {-2, -1}});

  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(15, 15, 5));
  EXPECT_EQ(astar.AstarSearch(1.0, point(-2.0, -2.0), point(2.0, 2.0)),
            ASTAR_RET::SEARCH_ERR);
  EXPECT_TRUE(astar.getPath().empty());
}

TEST_F(DynamicAStarTest, RequeuesImprovedNodesAndFindsTheLowerCostRoute)
{
  // This deterministic maze makes several open nodes receive a lower g-score
  // after insertion.  Keeping mutable node pointers in std::priority_queue
  // returns an 18.2426-cell route; immutable entries with lazy stale-entry
  // removal return the lower 17.6569-cell route.
  const std::vector<std::pair<int, int>> obstacle_cells{
      {0, 1}, {0, 10}, {1, 3}, {1, 7}, {1, 8}, {1, 10}, {2, 0},
      {2, 2}, {2, 3}, {2, 9}, {2, 10}, {3, 7}, {3, 9}, {4, 2},
      {4, 5}, {5, 3}, {5, 5}, {5, 10}, {6, 0}, {6, 2}, {7, 3},
      {7, 5}, {7, 6}, {8, 1}, {8, 4}, {8, 8}, {9, 3}, {9, 4},
      {9, 5}, {9, 8}, {9, 9}, {10, 1}, {10, 9}};
  const Eigen::Vector2d logical_origin(-5.0, -5.0);
  setObstacles(obstacle_cells, logical_origin);

  // Prevent the search from leaving the logical 11x11 test grid.
  for (int coordinate = -6; coordinate <= 6; ++coordinate)
  {
    map_->setOccupied(point(-6.0, coordinate));
    map_->setOccupied(point(6.0, coordinate));
    map_->setOccupied(point(coordinate, -6.0));
    map_->setOccupied(point(coordinate, 6.0));
  }

  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(15, 15, 5));
  ASSERT_EQ(astar.AstarSearch(1.0, point(-5.0, -5.0), point(5.0, 5.0)),
            ASTAR_RET::SUCCESS);
  const auto path = astar.getPath();
  ASSERT_FALSE(path.empty());
  EXPECT_NEAR(pathLength(path), 12.0 + 4.0 * std::sqrt(2.0), 1e-9);
}

TEST_F(DynamicAStarTest, QuantizesPositiveAndNegativeEndpointsSymmetrically)
{
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(15, 15, 5));
  ASSERT_EQ(astar.AstarSearch(1.0, point(-1.5, 0.0), point(1.5, 0.0)),
            ASTAR_RET::SUCCESS);

  const auto path = astar.getPath();
  ASSERT_FALSE(path.empty());
  EXPECT_NEAR(path.front().x(), -2.0, 1e-12);
  EXPECT_NEAR(path.back().x(), 2.0, 1e-12);
  EXPECT_NEAR(path.front().x(), -path.back().x(), 1e-12);
}

TEST_F(DynamicAStarTest, ClearsPreviousPathWhenTheNextRequestIsInvalid)
{
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(15, 15, 5));
  ASSERT_EQ(astar.AstarSearch(1.0, point(-2.0, 0.0), point(2.0, 0.0)),
            ASTAR_RET::SUCCESS);
  ASSERT_FALSE(astar.getPath().empty());

  EXPECT_EQ(astar.AstarSearch(1.0, point(0.0, 0.0), point(0.0, 0.0)),
            ASTAR_RET::INIT_ERR);
  EXPECT_TRUE(astar.getPath().empty());
}

TEST_F(DynamicAStarTest, RejectsInvalidStepSizeWithoutUsingTheNodePool)
{
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(15, 15, 5));
  EXPECT_EQ(astar.AstarSearch(0.0, point(-1.0, 0.0), point(1.0, 0.0)),
            ASTAR_RET::INIT_ERR);
  EXPECT_TRUE(astar.getPath().empty());
}

TEST_F(DynamicAStarTest, VirtualCorridorDoesNotSwallowAdjacentSafeAnchor)
{
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(31, 31, 5));
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.5;
  parameters.right_width = 0.5;
  parameters.up_height = 0.3;
  parameters.down_height = 0.3;
  parameters.resolution = 0.05;
  astar.setVirtualCorridorObstacles({point(0.0, 0.0)}, parameters);

  bool start_safe = false;
  bool end_safe = false;
  ASSERT_TRUE(astar.checkSearchEndpointSafety(
      0.05, point(-0.05, 0.0), point(0.55, 0.0),
      start_safe, end_safe));
  EXPECT_TRUE(start_safe);
  EXPECT_TRUE(end_safe);

  ASSERT_EQ(astar.AstarSearch(
                0.05, point(-0.05, 0.0), point(0.55, 0.0)),
            ASTAR_RET::SUCCESS);
  const auto path = astar.getPath();
  ASSERT_GE(path.size(), 2U);
  EXPECT_NEAR(path.front().x(), -0.05, 1e-12);
  EXPECT_NEAR(path.back().x(), 0.55, 1e-12);
}

TEST_F(DynamicAStarTest, SweepsEveryCandidateEdgeBetweenGridNodes)
{
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(31, 31, 5));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.0;
  parameters.right_width = 0.0;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;

  // This obstacle lies halfway along the first direct diagonal edge from
  // (-0.50,-0.50) to (-0.25,-0.25).  Both grid endpoints and both cardinal
  // side cells are clear: an endpoint-only search therefore misses it.  The
  // half-resolution edge sweep must reject that edge and find a longer route.
  astar.setVirtualCorridorObstacles(
      {point(-0.375, -0.375)}, parameters);

  EXPECT_FALSE(astar.checkSearchEdgeSafety(
      point(-0.50, -0.50), point(-0.25, -0.25)));

  ASSERT_EQ(astar.AstarSearch(
                0.25, point(-0.50, -0.50), point(0.50, 0.50)),
            ASTAR_RET::SUCCESS);
  const auto path = astar.getPath();
  ASSERT_GE(path.size(), 2U);
  const double direct_length = std::sqrt(2.0);
  EXPECT_GT(pathLength(path), direct_length + 1e-9);
}

TEST_F(DynamicAStarTest, EndpointSafetyUsesInflatedAndVirtualOccupancy)
{
  map_->setOccupied(point(-0.50, 0.0));
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(31, 31, 5));
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.resolution = 0.05;
  astar.setVirtualCorridorObstacles({point(0.50, 0.0)}, parameters);

  bool start_safe = true;
  bool end_safe = true;
  ASSERT_TRUE(astar.checkSearchEndpointSafety(
      0.05, point(-0.50, 0.0), point(0.50, 0.0),
      start_safe, end_safe));
  EXPECT_FALSE(start_safe);
  EXPECT_FALSE(end_safe);
}

TEST_F(DynamicAStarTest, FullRawCorridorConstraintDetoursAroundLateralObstacle)
{
  // The raw obstacle is outside the small double-cylinder footprint, so a
  // centerline-only A-star would go straight through x=0,y=0.  The explicit
  // rectangular constraint must make every candidate robot center keep the
  // configured lateral clearance.
  map_->setOccupied(point(0.0, 0.50));

  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(31, 31, 5));
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.50;
  parameters.right_width = 0.50;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;
  parameters.unknown_is_obstacle = false;
  astar.setDirectCorridorConstraint(parameters);

  ASSERT_EQ(astar.AstarSearch(
                0.25, point(-1.0, 0.0), point(1.0, 0.0)),
            ASTAR_RET::SUCCESS);
  const auto path = astar.getPath();
  ASSERT_GE(path.size(), 2U);

  double maximum_lateral_detour = 0.0;
  for (std::size_t index = 0; index + 1 < path.size(); ++index)
  {
    const Eigen::Vector3d delta = path[index + 1] - path[index];
    const double yaw = std::atan2(delta.y(), delta.x());
    const auto cross_section = map_->checkDirectCorridorCrossSection(
        path[index], yaw, parameters);
    ASSERT_TRUE(cross_section.valid);
    EXPECT_TRUE(cross_section.clear);
    maximum_lateral_detour =
        std::max(maximum_lateral_detour, std::abs(path[index].y()));
  }
  EXPECT_GE(maximum_lateral_detour, 0.25);
}

TEST_F(DynamicAStarTest,
       DirectCorridorConstraintRejectsYawDependentCornerExposure)
{
  // For an x-directed edge, the oriented cross-section through the start is
  // the y-axis and misses this diagonal obstacle.  A smoothed curve can rotate
  // toward -45 degrees at the same center, where the footprint hits it.  The
  // A-star endpoint safety check must use the yaw-independent disk instead of
  // accepting the edge-yaw-only result.
  map_->setOccupied(point(0.25, 0.25));

  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.left_width = 0.5;
  parameters.right_width = 0.5;
  parameters.up_height = 0.0;
  parameters.down_height = 0.0;
  parameters.resolution = 0.25;
  parameters.unknown_is_obstacle = false;

  const auto edge_yaw_section = map_->checkDirectCorridorCrossSection(
      point(0.0, 0.0), 0.0, parameters);
  ASSERT_TRUE(edge_yaw_section.valid);
  ASSERT_TRUE(edge_yaw_section.clear);
  const auto rotated_section = map_->checkDirectCorridorCrossSection(
      point(0.0, 0.0), -0.25 * std::acos(-1.0), parameters);
  ASSERT_TRUE(rotated_section.valid);
  ASSERT_FALSE(rotated_section.clear);

  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(31, 31, 5));
  astar.setDirectCorridorConstraint(parameters, 0.0);
  EXPECT_FALSE(astar.checkSearchEdgeSafety(
      point(0.0, 0.0), point(0.25, 0.0)));
  bool start_safe = true;
  bool end_safe = false;
  ASSERT_TRUE(astar.checkSearchEndpointSafety(
      0.25, point(0.0, 0.0), point(2.0, 0.0), start_safe, end_safe));
  EXPECT_FALSE(start_safe);
  EXPECT_TRUE(end_safe);
}

TEST_F(DynamicAStarTest, InvalidDirectCorridorEnvelopeFailsClosed)
{
  AStar astar;
  astar.initGridMap(map_, Eigen::Vector3i(31, 31, 5));
  class4_GridMap3D::DirectCorridorParams parameters;
  parameters.unknown_is_obstacle = false;
  astar.setDirectCorridorConstraint(parameters, -0.01);

  bool start_safe = true;
  bool end_safe = true;
  ASSERT_TRUE(astar.checkSearchEndpointSafety(
      0.25, point(-0.5, 0.0), point(0.5, 0.0), start_safe, end_safe));
  EXPECT_FALSE(start_safe);
  EXPECT_FALSE(end_safe);
}

TEST_F(DynamicAStarTest, ConservativeEnvelopeMeetsSearchTimeBudget)
{
  std::vector<rclcpp::Parameter> map_parameters{
      {"grid_map.resolution", 0.05},
      {"grid_map.sliding_map_size_x", 6.0},
      {"grid_map.sliding_map_size_y", 6.0},
      {"grid_map.sliding_map_size_z", 2.0},
      {"grid_map.map_sliding_en", false},
      {"grid_map.obstacles_inflation_z_up", 0.15},
      {"grid_map.obstacles_inflation_z_down", 0.15},
      {"grid_map.double_cylinder_radius", 0.3},
      {"grid_map.double_cylinder_offset", 0.3},
      {"grid_map.skip_pixel", 1},
      {"grid_map.p_hit", 0.85},
      {"grid_map.p_miss", 0.30},
      {"grid_map.p_min", 0.12},
      {"grid_map.p_max", 0.98},
      {"grid_map.p_occ", 0.80},
      {"grid_map.max_ray_length", 5.0},
      {"grid_map.ground_height", 0.0},
      {"grid_map.sensor_type", "lidar"},
      {"grid_map.cloud_is_world", true},
      {"grid_map.need_extrinsic", false},
  };
  rclcpp::NodeOptions options;
  options.parameter_overrides(map_parameters);
  auto benchmark_node = std::make_shared<rclcpp::Node>(
      "conservative_envelope_search_benchmark", options);
  auto benchmark_map = std::make_shared<class4_GridMap3D>();
  benchmark_map->initMap(benchmark_node.get());

  class4_GridMap3D::DirectCorridorParams corridor;
  corridor.left_width = 0.5;
  corridor.right_width = 0.5;
  corridor.up_height = 0.35;
  corridor.down_height = 0.35;
  corridor.resolution = 0.05;
  corridor.unknown_is_obstacle = false;

  AStar astar;
  astar.initGridMap(benchmark_map, Eigen::Vector3i(81, 81, 5));
  astar.setDirectCorridorConstraint(corridor, 0.15);
  const auto begin = std::chrono::steady_clock::now();
  const auto search_result = astar.AstarSearch(
      0.05, Eigen::Vector3d(-1.0, 0.0, 0.5),
      Eigen::Vector3d(1.0, 0.0, 0.5));
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - begin)
                                .count();
  std::cout << "conservative envelope A-star benchmark: " << elapsed_ms
            << " ms" << std::endl;
  EXPECT_EQ(search_result, ASTAR_RET::SUCCESS);
  EXPECT_LT(elapsed_ms, 200.0);
}
}  // namespace
