"""End-to-end black-box tests for route progress and anti-shortcut planning."""

import os
import math
import sys
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.util
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(__file__))
from scan_planner_test_harness import (  # noqa: E402
    SyntheticPlannerHarness,
    closest_path_point_distance,
    point_polyline_distance,
    polyline_length,
)


Z = 0.5
U_ROUTE = [(0.0, 0.0, Z), (-3.0, 0.0, Z), (-3.0, 2.0, Z), (1.0, 2.0, Z)]
U_OBSTACLE_ROUTE = [
    (0.0, 0.0, Z),
    (-3.0, 0.0, Z),
    (-3.0, 2.0, Z),
    (1.0, 2.0, Z),
]

SCENARIOS = [
    {"name": "off_path_smooth_merge", "horizon": 7.0, "closed_loop": False, "loop_count": 0},
    {"name": "off_path_merge_auto_extend", "horizon": 7.0, "closed_loop": False, "loop_count": 0},
    {
        "name": "off_path_merge_obstacle",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {
            "grid_map.double_cylinder_radius": 0.03,
            "grid_map.double_cylinder_offset": 0.0,
            "direct_corridor.left_width": 0.10,
            "direct_corridor.right_width": 0.10,
            "avoidance.max_composite_guide_deviation": 0.30,
        },
    },
    {"name": "turn90_clear", "horizon": 7.0, "closed_loop": False, "loop_count": 0},
    {"name": "u_clear_5m", "horizon": 5.0, "closed_loop": False, "loop_count": 0},
    {"name": "u_clear_7m", "horizon": 7.0, "closed_loop": False, "loop_count": 0},
    {"name": "u_obstacle_7m", "horizon": 7.0, "closed_loop": False, "loop_count": 0},
    {
        "name": "smoothness_0_obstacle",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {"avoidance.smoothness_level_0_to_10": 0},
    },
    {
        "name": "smoothness_9_obstacle",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {"avoidance.smoothness_level_0_to_10": 9},
    },
    {
        "name": "smoothness_10_legacy",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {"avoidance.smoothness_level_0_to_10": 10},
    },
    {
        "name": "smoothness_10_full_astar",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {"avoidance.smoothness_level_0_to_10": 10},
    },
    {"name": "moving_path_updates", "horizon": 3.0, "closed_loop": False, "loop_count": 0},
    {"name": "finite_closed_loop", "horizon": 2.0, "closed_loop": True, "loop_count": 1},
    {"name": "crossing_moving", "horizon": 3.0, "closed_loop": False, "loop_count": 0},
    {"name": "open_coincident_end", "horizon": 2.0, "closed_loop": False, "loop_count": 0},
    {"name": "infinite_closed_loop", "horizon": 2.0, "closed_loop": True, "loop_count": 0},
    {"name": "adaptive_target_backoff", "horizon": 7.0, "closed_loop": False, "loop_count": 0},
    {
        "name": "generated_corner_collision_fallback",
        "horizon": 6.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {
            "grid_map.resolution": 0.02,
            "grid_map.sliding_map_size_x": 10.0,
            "grid_map.sliding_map_size_y": 10.0,
            "grid_map.sliding_map_size_z": 2.0,
            "grid_map.local_update_range_x": 4.8,
            "grid_map.local_update_range_y": 4.8,
            "grid_map.local_update_range_z": 0.9,
            "grid_map.double_cylinder_radius": 0.035,
            "grid_map.double_cylinder_offset": 0.0,
            "direct_corridor.left_width": 0.001,
            "direct_corridor.right_width": 0.001,
            "direct_corridor.up_height": 0.05,
            "direct_corridor.down_height": 0.05,
            "direct_corridor.resolution": 0.02,
        },
    },
    {
        "name": "failure_stop_and_retry",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {
            "fsm.max_replan_fail_count": 3,
            "fsm.failure_retry_wait_time": 0.10,
            "fsm.max_time_between_replans": 100.0,
            "global_path.merge_max_forward_distance": 0.50,
        },
    },
    {
        "name": "start_obstacle_guard_stop_and_resume",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {
            "local_path.start_obstacle_guard_enabled": True,
            "local_path.start_obstacle_guard_radius": 0.30,
        },
    },
    {
        "name": "direct_reference_fit_or_fallback",
        "horizon": 7.0,
        "closed_loop": False,
        "loop_count": 0,
        "parameters": {
            "direct_corridor.max_reference_path_deviation": 0.001,
        },
    },
]
_SCENARIO_FILTER = os.environ.get("SCAN_PLANNER_E2E_SCENARIO")
if _SCENARIO_FILTER:
    SCENARIOS = [scenario for scenario in SCENARIOS if scenario["name"] == _SCENARIO_FILTER]
    if not SCENARIOS:
        raise RuntimeError(f"Unknown SCAN_PLANNER_E2E_SCENARIO={_SCENARIO_FILTER!r}")


@pytest.mark.launch_test
@launch_testing.parametrize("scenario", SCENARIOS)
def generate_test_description(scenario):
    package_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    periodically_replanned_scenarios = {
        "moving_path_updates",
        "finite_closed_loop",
        "crossing_moving",
        "open_coincident_end",
        "infinite_closed_loop",
    }
    scenario_parameters = {
        "fsm.planning_horizon": scenario["horizon"],
        "manager.planning_horizon": scenario["horizon"],
        "global_path.closed_loop": scenario["closed_loop"],
        "global_path.loop_count": scenario["loop_count"],
        "avoidance.max_composite_guide_deviation": (
            0.30 if scenario["name"] == "u_obstacle_7m" else 0.20
        ),
        "fsm.max_time_between_replans": (
            0.40 if scenario["name"] in periodically_replanned_scenarios else 100.0
        ),
    }
    if scenario["name"] == "open_coincident_end":
        # Keep terminal-state observations slow enough to exercise the latch,
        # while a 0.30 s window makes an intentional odometry dropout stale
        # well before the following FSM observation.
        scenario_parameters.update(
            {
                "fsm.exec_frequency": 2.0,
                "motion.odom_timeout": 0.30,
            }
        )
    scenario_parameters.update(scenario.get("parameters", {}))
    planner = launch_ros.actions.Node(
        package="scan_planner",
        executable="scan_planner_node",
        name="scan_planner_node",
        parameters=[
            os.path.join(package_root, "config", "planner_params.yaml"),
            os.path.join(os.path.dirname(__file__), "config", "planner_end_to_end.yaml"),
            scenario_parameters,
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                planner,
                launch_testing.util.KeepAliveProc(),
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"planner": planner},
    )


class TestScanPlannerEndToEnd(unittest.TestCase):
    def test_scenario(self, scenario, planner, proc_info, proc_output):
        proc_info.assertWaitForStartup(process=planner, timeout=15)
        rclpy.init()
        harness = SyntheticPlannerHarness()
        try:
            getattr(self, f"_run_{scenario['name']}")(harness, planner, proc_output)
        finally:
            harness.destroy_node()
            rclpy.shutdown()

    def _prepare_static(self, harness, route, obstacles=()):
        harness.set_route(route)
        harness.set_state_on_route(0.0, speed=0.0)
        harness.set_obstacles(obstacles)
        harness.prepare_map(duration=1.0 if not obstacles else 1.5)
        return harness.wait_for_local_path(timeout=12.0)

    def _assert_direct_route(self, harness, path, expected_end, corners, minimum_length):
        harness.pump(0.20, publish_path=True)
        self.assertTrue(harness.saw_branch("FOLLOW_GLOBAL_REFERENCE"), harness.status_texts[-5:])
        self.assertLess(math_dist(path[-1], expected_end), 0.30)
        self.assertGreater(polyline_length(path), minimum_length)
        for corner in corners:
            self.assertLess(closest_path_point_distance(path, corner), 0.20)

    def _assert_progress_sequence(
        self, values, *, minimum_final, maximum_step=0.85, backward_tolerance=0.05
    ):
        self.assertGreaterEqual(len(values), 2, values)
        self.assertGreaterEqual(values[-1], minimum_final, values[-10:])
        for previous, current in zip(values, values[1:]):
            self.assertGreaterEqual(
                current + backward_tolerance,
                previous,
                f"progress moved backward: {previous:.2f} -> {current:.2f}",
            )
            self.assertLessEqual(
                current - previous,
                maximum_step,
                f"progress jumped too far: {previous:.2f} -> {current:.2f}",
            )

    def _run_off_path_smooth_merge(self, harness, planner, proc_output):
        route = [(0.0, 0.0, Z), (-10.0, 0.0, Z)]
        harness.set_route(route)
        harness.set_state((0.06, 0.04, Z), (-1.0, 0.0, 0.0), speed=0.0)
        harness.set_obstacles([])
        harness.prepare_map(duration=1.0)
        path = harness.wait_for_local_path(timeout=12.0)
        proc_output.assertWaitFor(
            "Global-path merge accepted: AB=0.072 m, initial BC=0.500 m",
            process=planner,
            timeout=5,
        )

        first_heading = None
        for first, second in zip(path, path[1:]):
            dx = second[0] - first[0]
            dy = second[1] - first[1]
            if math.hypot(dx, dy) >= 0.005:
                first_heading = math.atan2(dy, dx)
                break
        self.assertIsNotNone(first_heading)
        heading_error = abs(
            math.atan2(math.sin(first_heading - math.pi),
                       math.cos(first_heading - math.pi))
        )
        self.assertLessEqual(math.degrees(heading_error), 5.0)

        merge_prefix = []
        prefix_length = 0.0
        for point in path:
            if merge_prefix:
                prefix_length += math_dist(point, merge_prefix[-1])
            merge_prefix.append(point)
            if prefix_length >= 0.70:
                break
        filtered = []
        for point in merge_prefix:
            if not filtered or math_dist(point, filtered[-1]) >= 0.01:
                filtered.append(point)
        maximum_curvature = 0.0
        for first, middle, last in zip(filtered, filtered[1:], filtered[2:]):
            a = math_dist(first, middle)
            b = math_dist(middle, last)
            c = math_dist(first, last)
            if min(a, b, c) <= 1e-6:
                continue
            twice_area = abs(
                (middle[0] - first[0]) * (last[1] - first[1])
                - (middle[1] - first[1]) * (last[0] - first[0])
            )
            maximum_curvature = max(
                maximum_curvature, 2.0 * twice_area / (a * b * c)
            )
        self.assertLessEqual(maximum_curvature, 2.02)

        lateral_errors = [point[1] for point in merge_prefix]
        self.assertLessEqual(max(abs(value) for value in lateral_errors), 0.055)
        nonzero_signs = []
        for value in lateral_errors:
            if abs(value) <= 0.003:
                continue
            sign = 1 if value > 0.0 else -1
            if not nonzero_signs or sign != nonzero_signs[-1]:
                nonzero_signs.append(sign)
        self.assertLessEqual(len(nonzero_signs), 2, lateral_errors)

    def _run_turn90_clear(self, harness, _planner, _proc_output):
        route = [(0.0, 0.0, Z), (-3.0, 0.0, Z), (-3.0, 7.0, Z)]
        path = self._prepare_static(harness, route)
        self._assert_direct_route(
            harness, path, (-3.0, 4.0, Z), [(-3.0, 0.0, Z)], 6.4
        )
        self.assertLess(max(point_polyline_distance(point, route) for point in path), 0.16)

    def _run_off_path_merge_auto_extend(self, harness, planner, proc_output):
        route = [(0.0, 0.0, Z), (-10.0, 0.0, Z)]
        harness.set_route(route)
        harness.set_state((0.0, 0.12, Z), (-1.0, 0.0, 0.0), speed=0.0)
        harness.set_obstacles([])
        harness.prepare_map(duration=1.0)
        path = harness.wait_for_local_path(timeout=12.0)
        proc_output.assertWaitFor(
            "increasing BC from 0.500 m to 0.700 m",
            process=planner,
            timeout=5,
        )
        proc_output.assertWaitFor(
            "Global-path merge accepted: AB=0.120 m, initial BC=0.500 m",
            process=planner,
            timeout=5,
        )
        self.assertLess(math_dist(path[0], (0.0, 0.12, Z)), 0.03)
        self.assertLess(abs(path[-1][1]), 0.10)

    def _run_off_path_merge_obstacle(self, harness, planner, proc_output):
        route = [(0.0, 0.0, Z), (-10.0, 0.0, Z)]
        harness.set_route(route)
        harness.set_state((0.0, 0.20, Z), (-1.0, 0.0, 0.0), speed=0.0)
        harness.set_obstacles([(-1.40, 0.10, Z)], half_steps=0, step=0.10)
        harness.prepare_map(duration=1.5)
        path = harness.wait_for_local_path(timeout=15.0)
        harness.wait_until(
            lambda: harness.saw_branch("AVOID_OBSTACLE")
            and bool(harness.a_star_paths),
            8.0,
            message="merge-segment AVOID branch and A* path",
        )
        proc_output.assertWaitFor(
            "Complete-reference local trajectory accepted: branch=AVOID",
            process=planner,
            timeout=5,
        )
        self.assertGreater(
            closest_path_point_distance(path, (-1.40, 0.10, Z)), 0.03
        )

    def _run_u_clear_5m(self, harness, _planner, _proc_output):
        path = self._prepare_static(harness, U_ROUTE)
        self._assert_direct_route(
            harness,
            path,
            (-3.0, 2.0, Z),
            [(-3.0, 0.0, Z), (-3.0, 2.0, Z)],
            4.5,
        )

    def _run_u_clear_7m(self, harness, _planner, _proc_output):
        path = self._prepare_static(harness, U_ROUTE)
        self._assert_direct_route(
            harness,
            path,
            (-1.0, 2.0, Z),
            [(-3.0, 0.0, Z), (-3.0, 2.0, Z)],
            6.3,
        )
        self.assertLess(max(point_polyline_distance(point, U_ROUTE) for point in path), 0.16)

    def _run_u_obstacle_7m(self, harness, _planner, _proc_output):
        path = self._prepare_static(
            harness, U_OBSTACLE_ROUTE, obstacles=[(-1.5, 0.0, Z)]
        )
        harness.wait_until(
            lambda: harness.saw_branch("AVOID_OBSTACLE") and bool(harness.a_star_paths),
            10.0,
            message="AVOID branch and a non-empty A* path",
        )
        path = harness.local_paths[-1]
        self.assertTrue(harness.a_star_intervals)
        self.assertLess(math_dist(path[-1], (-1.0, 2.0, Z)), 0.35)
        self.assertGreater(polyline_length(path), 5.6)
        self.assertGreater(
            max(point_polyline_distance(point, U_OBSTACLE_ROUTE) for point in path), 0.25
        )
        self.assertLess(closest_path_point_distance(path, (-3.0, 0.0, Z)), 0.30)
        self.assertLess(closest_path_point_distance(path, (-3.0, 2.0, Z)), 0.30)

    def _run_smoothness_0_obstacle(self, harness, planner, proc_output):
        path = self._prepare_static(
            harness, U_OBSTACLE_ROUTE, obstacles=[(-1.5, 0.0, Z)]
        )
        harness.wait_until(
            lambda: harness.saw_branch("AVOID_OBSTACLE")
            and bool(harness.a_star_paths),
            12.0,
            message="level-0 ordered-reference avoidance",
        )
        proc_output.assertWaitFor(
            "smoothness=0, mode=ORDERED_REFERENCE",
            process=planner,
            timeout=5,
        )
        self.assertGreater(polyline_length(path), 5.8)
        self.assertLess(closest_path_point_distance(path, (-3.0, 0.0, Z)), 0.35)
        self.assertLess(closest_path_point_distance(path, (-3.0, 2.0, Z)), 0.35)

    def _run_smoothness_9_obstacle(self, harness, planner, proc_output):
        path = self._prepare_static(
            harness, U_OBSTACLE_ROUTE, obstacles=[(-1.5, 0.0, Z)]
        )
        harness.wait_until(
            lambda: harness.saw_branch("AVOID_OBSTACLE")
            and bool(harness.a_star_paths),
            12.0,
            message="level-9 ordered-reference avoidance",
        )
        proc_output.assertWaitFor(
            "smoothness=9, mode=ORDERED_REFERENCE",
            process=planner,
            timeout=5,
        )
        self.assertGreater(polyline_length(path), 5.0)
        self.assertLess(math_dist(path[-1], (-1.0, 2.0, Z)), 0.40)

    def _run_smoothness_10_legacy(self, harness, planner, proc_output):
        path = self._prepare_static(
            harness, U_OBSTACLE_ROUTE, obstacles=[(-1.5, 0.0, Z)]
        )
        proc_output.assertWaitFor(
            "Legacy two-point local trajectory accepted: smoothness=10, mode=LEGACY_TWO_POINT",
            process=planner,
            timeout=8,
        )
        harness.pump(0.20, publish_path=True)
        self.assertTrue(
            any("smoothness 10 LEGACY_TWO_POINT" in text for _, text in harness.status_texts),
            harness.status_texts[-5:],
        )
        self.assertLess(math_dist(path[-1], (-1.0, 2.0, Z)), 0.40)
        self.assertLess(polyline_length(path), 5.5)

    def _run_smoothness_10_full_astar(self, harness, planner, proc_output):
        route = [(0.0, 0.0, Z), (-9.0, 0.0, Z)]
        self._prepare_static(
            harness, route, obstacles=[(-3.0, 0.0, Z)]
        )
        proc_output.assertWaitFor(
            "Legacy two-point local trajectory accepted: smoothness=10, mode=LEGACY_TWO_POINT",
            process=planner,
            timeout=8,
        )
        proc_output.assertWaitFor(
            "Smoothness 10 legacy two-point A-star trajectory accepted without additional reference/corridor post-validation",
            process=planner,
            timeout=5,
        )
        harness.wait_until(
            lambda: bool(harness.a_star_paths) and bool(harness.local_paths),
            8.0,
            message="smoothness-10 full A-star trajectory",
        )
        path = harness.local_paths[-1]
        self.assertGreater(polyline_length(path), 6.5)
        self.assertLess(math_dist(path[-1], (-7.0, 0.0, Z)), 0.40)

    def _run_moving_path_updates(self, harness, _planner, _proc_output):
        old_route = [(0.0, 0.0, Z), (-8.0, 0.0, Z)]
        harness.set_route(old_route)
        harness.set_state_on_route(0.0)
        harness.prepare_map()
        harness.wait_for_local_path(timeout=10.0)
        initial_complete_count = len(harness.complete_paths)
        self.assertGreaterEqual(initial_complete_count, 1)

        first_route_motion_time = time.monotonic()
        harness.drive(0.0, 2.0, speed=0.5)
        harness.wait_until(
            lambda: harness.progress_values_since()
            and max(harness.progress_values_since()) >= 1.5,
            5.0,
            message="monotonic non-zero progress on the first route",
        )
        first_route_progress = harness.progress_values_since(first_route_motion_time)
        self._assert_progress_sequence(first_route_progress, minimum_final=1.5)
        first_route_local_path_count = len(harness.local_paths)
        self.assertGreaterEqual(first_route_local_path_count, 4)
        before_duplicate_hold = time.monotonic()
        harness.set_state_on_route(2.0, speed=0.0)
        harness.pump(0.8, publish_path=True)
        duplicate_progress = harness.progress_values_since(before_duplicate_hold)
        self.assertTrue(duplicate_progress)
        self.assertGreater(min(duplicate_progress), 1.2)
        self.assertEqual(len(harness.complete_paths), initial_complete_count)

        new_route = [(-2.0, 0.0, Z), (-2.0, 3.0, Z), (-5.0, 3.0, Z)]
        switch_time = time.monotonic()
        old_local_path_count = len(harness.local_paths)
        harness.set_route(new_route)
        harness.set_state_on_route(0.0, speed=0.0)
        harness.wait_until(
            lambda: len(harness.complete_paths) > initial_complete_count
            and len(harness.local_paths) > old_local_path_count,
            12.0,
            message="new global path acceptance and replanning",
        )
        new_route_accepted_time = time.monotonic()
        self.assertLess(math_dist(harness.complete_paths[-1][0], new_route[0]), 0.05)
        self.assertLess(math_dist(harness.complete_paths[-1][-1], new_route[-1]), 0.05)
        reset_progress = harness.progress_values_since(switch_time)
        self.assertTrue(reset_progress)
        self.assertLess(min(reset_progress), 0.25)
        self.assertLess(math_dist(harness.local_targets[-1], (-2.0, 3.0, Z)), 0.30)

        harness.drive(0.0, 0.8, speed=0.5)
        harness.wait_until(
            lambda: harness.progress_values_since(switch_time)
            and max(harness.progress_values_since(switch_time)) >= 0.5,
            5.0,
            message="progress on the replacement route",
        )
        new_route_progress = harness.progress_values_since(new_route_accepted_time)
        self._assert_progress_sequence(new_route_progress, minimum_final=0.5)
        self.assertGreaterEqual(len(harness.local_paths), first_route_local_path_count + 2)
        local_path_lengths = [polyline_length(path) for path in harness.local_paths]
        self.assertGreater(max(local_path_lengths) - min(local_path_lengths), 0.01)

    def _run_finite_closed_loop(self, harness, planner, proc_output):
        route = [
            (0.0, 0.0, Z),
            (-1.5, 0.0, Z),
            (-1.5, 1.5, Z),
            (0.0, 1.5, Z),
            (0.0, 0.0, Z),
        ]
        harness.set_route(route)
        harness.set_state_on_route(0.0, speed=0.0)
        harness.prepare_map()
        harness.wait_for_local_path(timeout=10.0)
        self.assertIn(0, harness.lap_values())

        harness.drive(0.0, polyline_length(route), speed=0.5, step=0.04)
        harness.set_state_on_route(polyline_length(route), speed=0.0)
        harness.pump(1.2, publish_path=True)
        proc_output.assertWaitFor(
            "Global path mission completed", process=planner, timeout=8
        )
        proc_output.assertWaitFor(
            "to WAIT_TARGET", process=planner, timeout=8, stream="stdout"
        )
        self.assertIn(1, harness.lap_values())

        completed_path_count = len(harness.local_paths)
        harness.pump(1.0, publish_path=True)
        self.assertEqual(len(harness.local_paths), completed_path_count)

    def _run_crossing_moving(self, harness, planner, proc_output):
        diagonal = 2.0 * (2.0 ** 0.5)
        route = [
            (0.0, 0.0, Z),
            (-2.0, -2.0, Z),
            (-4.0, 0.0, Z),
            (-2.0, 2.0, Z),
            (0.0, 0.0, Z),
            (-2.0, -2.0, Z),
        ]
        route_length = polyline_length(route)
        repeated_origin_s = 4.0 * diagonal
        harness.set_route(route)
        harness.set_state_on_route(0.0)
        harness.prepare_map()
        harness.wait_for_local_path(timeout=10.0)
        motion_start = time.monotonic()

        # At the spatially repeated start point the accepted progress must still
        # be the beginning of the route, not the future crossing at ~11.31 m.
        initial_values = harness.progress_values_since(motion_start - 0.5)
        self.assertTrue(initial_values)
        self.assertLess(max(initial_values), 0.30)

        harness.drive(0.0, 3.0, speed=0.75, step=0.05)
        first_leg_values = harness.progress_values_since(motion_start)
        self._assert_progress_sequence(first_leg_values, minimum_final=2.4)
        self.assertLess(max(first_leg_values), 3.7)

        harness.drive(3.0, repeated_origin_s + 0.30, speed=0.75, step=0.05)
        crossing_values = harness.progress_values_since(motion_start)
        self._assert_progress_sequence(crossing_values, minimum_final=repeated_origin_s - 0.25)

        harness.drive(
            repeated_origin_s + 0.30, route_length, speed=0.75, step=0.05
        )
        harness.set_state_on_route(route_length, speed=0.0)
        harness.pump(1.2, publish_path=True)
        final_values = harness.progress_values_since(motion_start)
        self._assert_progress_sequence(final_values, minimum_final=route_length - 0.25)
        proc_output.assertWaitFor(
            "Global path mission completed", process=planner, timeout=8
        )
        proc_output.assertWaitFor(
            "to WAIT_TARGET", process=planner, timeout=8, stream="stdout"
        )
        self.assertGreaterEqual(len(harness.local_paths), 8)

    def _run_open_coincident_end(self, harness, planner, proc_output):
        route = [
            (0.0, 0.0, Z),
            (-2.0, 0.0, Z),
            (-2.0, 2.0, Z),
            (0.0, 2.0, Z),
            (0.0, 0.0, Z),
        ]
        route_length = polyline_length(route)
        harness.set_route(route)
        harness.set_state_on_route(0.0)
        harness.prepare_map()
        harness.wait_for_local_path(timeout=10.0)
        self.assertGreater(len(harness.local_paths), 0)
        self.assertFalse(
            proc_output.waitFor(
                "Global path mission completed", process=planner, timeout=0.10
            )
        )

        motion_start = time.monotonic()
        harness.drive(0.0, route_length, speed=0.75, step=0.05)
        proc_output.assertWaitFor(
            "Global path terminal progress reached; latching stop wait",
            process=planner,
            timeout=5,
        )
        latched_path_count = len(harness.local_paths)

        # Simulate inertia carrying the robot beyond the terminal position
        # tolerance. Terminal progress is already latched, so the planner must
        # hold fail-closed: no completion and no zero-length replan.
        harness.set_state((0.35, 0.0, Z), (-1.0, 0.0, 0.0), speed=0.75)
        # The latch log is emitted on an FSM tick. Publish a short burst roughly
        # 0.2--0.3 s later, so best-effort odometry is reliably received and
        # remains fresh at the following 0.5 s tick.
        time.sleep(0.20)
        harness.pump(0.12, publish_path=True)
        proc_output.assertWaitFor(
            "terminal distance 0.350 m exceeds 0.200 m, holding fail-closed",
            process=planner,
            timeout=1.0,
        )
        self.assertFalse(
            proc_output.waitFor(
                "Global path mission completed", process=planner, timeout=0.10
            )
        )
        self.assertEqual(len(harness.local_paths), latched_path_count)

        # Stop odometry completely for longer than motion.odom_timeout.  The
        # last cached sample is still the high-speed, out-of-tolerance state
        # above, so this is a deterministic sensor-dropout regression instead
        # of racing one low-speed sample against the next 2 Hz FSM tick.
        # Stale odometry must never be sufficient to announce completion.
        harness.pump(0.70, publish_path=True, publish_odom=False)
        proc_output.assertWaitFor(
            "waiting for fresh odometry before completion",
            process=planner,
            timeout=3,
        )
        self.assertFalse(
            proc_output.waitFor(
                "Global path mission completed", process=planner, timeout=0.10
            )
        )
        self.assertEqual(len(harness.local_paths), latched_path_count)

        # Only fresh, low-speed odometry back inside terminal tolerance may
        # finish the mission and return the FSM to WAIT_TARGET.
        harness.set_state_on_route(route_length, speed=0.0)
        harness.pump(1.2, publish_path=True)
        progress = harness.progress_values_since(motion_start)
        self._assert_progress_sequence(progress, minimum_final=route_length - 0.25)
        proc_output.assertWaitFor(
            "Global path mission completed", process=planner, timeout=8
        )
        proc_output.assertWaitFor(
            "to WAIT_TARGET", process=planner, timeout=8, stream="stdout"
        )
        completed_path_count = len(harness.local_paths)
        harness.pump(1.0, publish_path=True)
        self.assertEqual(len(harness.local_paths), completed_path_count)

    def _run_infinite_closed_loop(self, harness, planner, proc_output):
        route = [
            (0.0, 0.0, Z),
            (-1.5, 0.0, Z),
            (-1.5, 1.5, Z),
            (0.0, 1.5, Z),
            (0.0, 0.0, Z),
        ]
        route_length = polyline_length(route)
        harness.set_route(route)
        harness.set_state_on_route(0.0)
        harness.prepare_map()
        harness.wait_for_local_path(timeout=10.0)
        self.assertIn(0, harness.lap_values())
        motion_start = time.monotonic()

        harness.drive(
            0.0, route_length + 0.20, speed=0.75, step=0.05, wrap=True
        )
        harness.wait_until(
            lambda: 1 in harness.lap_values(),
            5.0,
            message="the first sequential loop seam crossing",
        )
        path_count_after_seam = len(harness.local_paths)
        harness.drive(
            route_length + 0.20,
            route_length + 1.00,
            speed=0.75,
            step=0.05,
            wrap=True,
        )
        progress = harness.progress_values_since(motion_start)
        self._assert_progress_sequence(progress, minimum_final=route_length + 0.60)
        self.assertGreater(len(harness.local_paths), path_count_after_seam)
        self.assertFalse(
            proc_output.waitFor(
                "Global path mission completed", process=planner, timeout=0.10
            )
        )

    def _run_adaptive_target_backoff(self, harness, planner, proc_output):
        route = [(0.0, 0.0, Z), (-10.0, 0.0, Z)]
        path = self._prepare_static(
            harness, route, obstacles=[(-7.0, 0.0, Z), (-6.0, 0.0, Z)]
        )
        harness.pump(0.20, publish_path=True)
        self.assertTrue(harness.local_targets)
        self.assertLess(math_dist(harness.local_targets[-1], (-5.0, 0.0, Z)), 0.25)
        self.assertLess(math_dist(path[-1], (-5.0, 0.0, Z)), 0.30)
        self.assertGreater(polyline_length(path), 4.6)
        proc_output.assertWaitFor(
            "Local target at 7.00 m is occupied; backed off to 5.00 m",
            process=planner,
            timeout=5,
        )

    def _run_generated_corner_collision_fallback(
        self, harness, planner, proc_output
    ):
        route = [(0.0, 0.0, Z), (-3.0, 0.0, Z), (-3.0, 4.0, Z)]
        harness.set_route(route)
        harness.set_state_on_route(0.0, speed=0.0)
        harness.set_obstacles([(-3.040, 0.040, Z)], half_steps=0, step=0.02)
        harness.prepare_map(duration=1.5)
        harness.wait_for_local_path(timeout=12.0)
        harness.wait_until(
            lambda: harness.saw_branch("AVOID_OBSTACLE") and bool(harness.a_star_paths),
            10.0,
            message="corner fallback AVOID branch and A* path",
        )
        proc_output.assertWaitFor(
            "Local planning branch: FOLLOW_GLOBAL_REFERENCE, direct corridor clear",
            process=planner,
            timeout=5,
        )
        path = harness.local_paths[-1]
        proc_output.assertWaitFor(
            "Final local-path corridor blocked",
            process=planner,
            timeout=5,
        )
        proc_output.assertWaitFor(
            "Direct B-spline failed final spatial validation; falling back to anchored obstacle avoidance",
            process=planner,
            timeout=5,
        )
        proc_output.assertWaitFor(
            "Complete-reference local trajectory accepted: branch=AVOID",
            process=planner,
            timeout=5,
        )
        self.assertTrue(harness.a_star_intervals)
        self.assertLess(math_dist(path[-1], (-3.0, 3.0, Z)), 0.35)
        self.assertGreater(polyline_length(path), 5.5)

    def _run_failure_stop_and_retry(self, harness, planner, proc_output):
        # Start 12 cm beside a straight route while the test limits the maximum
        # merge distance to 0.50 m. This deterministically makes merge curvature
        # fail without changing or invalidating the global route itself.
        bad_route = [(0.0, 0.0, Z), (-9.0, 0.0, Z)]
        harness.set_route(bad_route)
        harness.set_state((0.0, 0.12, Z), (-1.0, 0.0, 0.0), speed=0.0)
        harness.set_obstacles([])
        harness.prepare_map(duration=1.0)
        local_before_stop = len(harness.local_paths)
        harness.wait_until(
            lambda: proc_output.waitFor(
                "Replan failed 3 consecutive times; publishing a stationary stop path",
                process=planner,
                timeout=0.01,
            ),
            12.0,
            publish_path=True,
            message="stationary path after three consecutive planning failures",
        )
        stop_path = harness.wait_for_local_path(
            after_count=local_before_stop, timeout=5.0
        )
        self.assertLess(polyline_length(stop_path), 0.01)
        self.assertFalse(
            proc_output.waitFor(
                "to EMERGENCY_STOP",
                process=planner,
                timeout=0.20,
                stream="stdout",
            )
        )

        # Keep the exact same global path and target, and move only the measured
        # robot position onto the route. The next scheduled retry can now form a
        # low-curvature merge and must replace the stationary stop path.
        complete_before = len(harness.complete_paths)
        harness.set_state_on_route(0.0, speed=0.0)
        recovered_path = harness.wait_for_local_path(
            after_count=len(harness.local_paths), timeout=12.0
        )
        proc_output.assertWaitFor(
            "Local planning recovered after the stationary failure stop; "
            "publishing a valid local path and resuming execution",
            process=planner,
            timeout=5,
        )
        self.assertGreater(polyline_length(recovered_path), 6.0)
        self.assertLess(abs(recovered_path[-1][0] + 7.0), 0.35)
        self.assertLess(abs(recovered_path[-1][1]), 0.30)

        # Re-publishing the unchanged mission must not rebuild or reset it.
        harness.pump(1.0, publish_path=True)
        self.assertEqual(len(harness.complete_paths), complete_before)
        proc_output.assertWaitFor(
            "Reference path is unchanged; skipping global path preprocessing",
            process=planner,
            timeout=5,
        )

    def _run_start_obstacle_guard_stop_and_resume(
        self, harness, planner, proc_output
    ):
        route = [(0.0, 0.0, Z), (-9.0, 0.0, Z)]
        harness.set_route(route)
        harness.set_state_on_route(0.0, speed=0.0)
        # 该点距球心约0.283m，并位于测试点云固定远端哨兵射线上；清除
        # 障碍发布后，后续ray miss能确定性地把该体素恢复为空闲。
        harness.set_obstacles([(0.20, -0.20, Z)], half_steps=0, step=0.10)
        harness.prepare_map(duration=1.5)

        stop_path = harness.wait_for_local_path(timeout=8.0)
        self.assertEqual(len(stop_path), 1, stop_path)
        self.assertLess(math_dist(stop_path[0], (0.0, 0.0, Z)), 0.03)
        proc_output.assertWaitFor(
            "Start obstacle guard blocked: radius=0.30m",
            process=planner,
            timeout=5,
        )
        blocked_path_count = len(harness.local_paths)
        harness.pump(0.8, publish_path=True)
        self.assertEqual(
            len(harness.local_paths), blocked_path_count,
            "blocked guard must publish its one-point stop only once",
        )
        self.assertFalse(
            proc_output.waitFor(
                "to EMERGENCY_STOP", process=planner, timeout=0.20,
                stream="stdout"
            )
        )

        # 测试地图采用概率占据，旧hit不会在一帧内消失。将实测位置沿原
        # 路径顺序移动0.5m，使原障碍明确离开当前位置30cm球；全局任务和
        # progress_s仍然保留，随后应自动恢复规划。
        harness.set_obstacles([])
        harness.set_state_on_route(0.50, speed=0.0)
        recovered = harness.wait_for_local_path(
            after_count=blocked_path_count, timeout=12.0
        )
        proc_output.assertWaitFor(
            "Start obstacle guard cleared; resuming local planning",
            process=planner,
            timeout=5,
        )
        self.assertGreater(len(recovered), 2)
        self.assertGreater(polyline_length(recovered), 6.0)

    def _run_direct_reference_fit_or_fallback(
        self, harness, planner, proc_output
    ):
        route = [(0.0, 0.0, Z), (-10.0, 0.0, Z)]
        harness.set_route(route)
        harness.set_state((0.0, 0.08, Z), (-1.0, 0.0, 0.0), speed=0.0)
        harness.set_obstacles([])
        harness.prepare_map(duration=1.0)
        path = harness.wait_for_local_path(timeout=15.0)
        self.assertGreater(polyline_length(path), 6.0)
        self.assertLess(abs(path[-1][1]), 0.05)
        # 极小的1mm生成目标会触发补充硬约束；若八次仍不能满足，则允许
        # 进入高贴合退化。两条路径都不能回到旧的“偏差超限直接失败”。
        proc_output.assertWaitFor(
            "Direct reference fit retry:", process=planner, timeout=5
        )
        self.assertTrue(
            proc_output.waitFor(
                "Direct reference fit accepted:", process=planner,
                timeout=0.5
            )
            or proc_output.waitFor(
                "Direct reference fallback accepted:", process=planner,
                timeout=0.5
            )
        )


def math_dist(first, second):
    return sum((first[index] - second[index]) ** 2 for index in range(3)) ** 0.5
