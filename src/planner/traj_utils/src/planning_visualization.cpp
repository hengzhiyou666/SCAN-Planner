#include <traj_utils/planning_visualization.h>

#include <array>
#include <cmath>

using std::cout;
using std::endl;
namespace codegroup_scanplanner
{
  PlanningVisualization::PlanningVisualization(rclcpp::Node *node)
  {
    node_ = node;
    const auto marker_qos = rclcpp::QoS(20).reliable().transient_local();
    goal_point_pub = node_->create_publisher<visualization_msgs::msg::Marker>("goal_point", marker_qos);
    global_list_pub = node_->create_publisher<visualization_msgs::msg::Marker>("global_list", marker_qos);
    init_list_pub = node_->create_publisher<visualization_msgs::msg::Marker>("init_list", marker_qos);
    initial_control_points_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("initial_control_points", marker_qos);
    rebound_control_points_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("rebound_control_points", marker_qos);
    optimized_control_points_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("optimized_control_points", marker_qos);
    a_star_list_pub = node_->create_publisher<visualization_msgs::msg::Marker>("a_star_list", marker_qos);
    complete_global_path_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/global_path_complete", marker_qos);
    unfinished_global_path_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/global_path_unfinished", marker_qos);
    global_path_progress_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/global_path_progress", marker_qos);
    local_reference_segment_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/local_reference_segment", marker_qos);
    local_target_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/local_target", marker_qos);
    direct_corridor_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/direct_corridor", marker_qos);
    collision_reference_intervals_pub = node_->create_publisher<visualization_msgs::msg::Marker>(
        "/planning/debug/collision_reference_intervals", marker_qos);
    a_star_search_intervals_pub = node_->create_publisher<visualization_msgs::msg::Marker>(
        "/planning/debug/a_star_search_intervals", marker_qos);
    planning_status_pub =
        node_->create_publisher<visualization_msgs::msg::Marker>("/planning/debug/planning_status", marker_qos);
  }

  void PlanningVisualization::clearMarkers(const MarkerPublisher::SharedPtr &pub,
                                           const std::string &frame_id)
  {
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = frame_id;
    clear.header.stamp = node_->now();
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    pub->publish(clear);
  }

  void PlanningVisualization::displayDebugPath(const MarkerPublisher::SharedPtr &pub,
                                               const vector<Eigen::Vector3d> &points,
                                               const Eigen::Vector4d &color,
                                               double point_scale,
                                               double line_width,
                                               const std::string &marker_namespace,
                                               const std::string &frame_id)
  {
    clearMarkers(pub, frame_id);

    visualization_msgs::msg::Marker points_marker;
    visualization_msgs::msg::Marker line_marker;
    points_marker.header.frame_id = line_marker.header.frame_id = frame_id;
    points_marker.header.stamp = line_marker.header.stamp = node_->now();
    points_marker.ns = line_marker.ns = marker_namespace;
    points_marker.id = 0;
    line_marker.id = 1;
    points_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    line_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    points_marker.action = line_marker.action = visualization_msgs::msg::Marker::ADD;
    points_marker.pose.orientation.w = line_marker.pose.orientation.w = 1.0;
    points_marker.scale.x = points_marker.scale.y = points_marker.scale.z = point_scale;
    line_marker.scale.x = line_width;
    points_marker.color.r = line_marker.color.r = color.x();
    points_marker.color.g = line_marker.color.g = color.y();
    points_marker.color.b = line_marker.color.b = color.z();
    points_marker.color.a = line_marker.color.a = color.w();

    for (const Eigen::Vector3d &point : points)
    {
      if (!point.allFinite())
      {
        continue;
      }
      geometry_msgs::msg::Point ros_point;
      ros_point.x = point.x();
      ros_point.y = point.y();
      ros_point.z = point.z();
      points_marker.points.push_back(ros_point);
      line_marker.points.push_back(ros_point);
    }

    if (points_marker.points.empty())
    {
      return;
    }
    pub->publish(points_marker);
    pub->publish(line_marker);
  }

  void PlanningVisualization::displayDebugPoint(const MarkerPublisher::SharedPtr &pub,
                                                const Eigen::Vector3d &point,
                                                const Eigen::Vector4d &color,
                                                double scale,
                                                const std::string &marker_namespace,
                                                const std::string &frame_id)
  {
    clearMarkers(pub, frame_id);
    if (!point.allFinite())
    {
      return;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = node_->now();
    marker.ns = marker_namespace;
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = point.x();
    marker.pose.position.y = point.y();
    marker.pose.position.z = point.z();
    marker.scale.x = marker.scale.y = marker.scale.z = scale;
    marker.color.r = color.x();
    marker.color.g = color.y();
    marker.color.b = color.z();
    marker.color.a = color.w();
    pub->publish(marker);
  }

  void PlanningVisualization::displayDebugIntervals(const MarkerPublisher::SharedPtr &pub,
                                                    const vector<vector<Eigen::Vector3d>> &intervals,
                                                    const Eigen::Vector4d &color,
                                                    double line_width,
                                                    const std::string &marker_namespace,
                                                    const std::string &frame_id)
  {
    clearMarkers(pub, frame_id);

    int marker_id = 0;
    for (const vector<Eigen::Vector3d> &interval : intervals)
    {
      visualization_msgs::msg::Marker line_marker;
      visualization_msgs::msg::Marker endpoint_marker;
      line_marker.header.frame_id = endpoint_marker.header.frame_id = frame_id;
      line_marker.header.stamp = endpoint_marker.header.stamp = node_->now();
      line_marker.ns = endpoint_marker.ns = marker_namespace;
      line_marker.id = marker_id++;
      endpoint_marker.id = marker_id++;
      line_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      endpoint_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
      line_marker.action = endpoint_marker.action = visualization_msgs::msg::Marker::ADD;
      line_marker.pose.orientation.w = endpoint_marker.pose.orientation.w = 1.0;
      line_marker.scale.x = line_width;
      endpoint_marker.scale.x = endpoint_marker.scale.y = endpoint_marker.scale.z = 2.5 * line_width;
      line_marker.color.r = endpoint_marker.color.r = color.x();
      line_marker.color.g = endpoint_marker.color.g = color.y();
      line_marker.color.b = endpoint_marker.color.b = color.z();
      line_marker.color.a = endpoint_marker.color.a = color.w();

      for (const Eigen::Vector3d &point : interval)
      {
        if (!point.allFinite())
        {
          continue;
        }
        geometry_msgs::msg::Point ros_point;
        ros_point.x = point.x();
        ros_point.y = point.y();
        ros_point.z = point.z();
        line_marker.points.push_back(ros_point);
      }

      if (line_marker.points.empty())
      {
        continue;
      }
      endpoint_marker.points.push_back(line_marker.points.front());
      if (line_marker.points.size() > 1)
      {
        endpoint_marker.points.push_back(line_marker.points.back());
      }
      pub->publish(line_marker);
      pub->publish(endpoint_marker);
    }
  }

  // // real ids used: {id, id+1000}
  void PlanningVisualization::displayMarkerList(const MarkerPublisher::SharedPtr &pub, const vector<Eigen::Vector3d> &list, double scale,
                                                Eigen::Vector4d color, int id, const std::string &frame_id)
  {
    visualization_msgs::msg::Marker sphere, line_strip;
    sphere.header.frame_id = line_strip.header.frame_id = frame_id;
    sphere.header.stamp = line_strip.header.stamp = node_->now();
    sphere.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
    sphere.action = line_strip.action = visualization_msgs::msg::Marker::ADD;
    sphere.id = id;
    line_strip.id = id + 1000;

    sphere.pose.orientation.w = line_strip.pose.orientation.w = 1.0;
    sphere.color.r = line_strip.color.r = color(0);
    sphere.color.g = line_strip.color.g = color(1);
    sphere.color.b = line_strip.color.b = color(2);
    sphere.color.a = line_strip.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    line_strip.scale.x = scale / 2;
    geometry_msgs::msg::Point pt;
    for (int i = 0; i < int(list.size()); i++)
    {
      pt.x = list[i](0);
      pt.y = list[i](1);
      pt.z = list[i](2);
      sphere.points.push_back(pt);
      line_strip.points.push_back(pt);
    }
    pub->publish(sphere);
    pub->publish(line_strip);
  }

  // real ids used: {id, id+1}
  void PlanningVisualization::generatePathDisplayArray(visualization_msgs::msg::MarkerArray &array,
                                                       const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id)
  {
    visualization_msgs::msg::Marker sphere, line_strip;
    sphere.header.frame_id = line_strip.header.frame_id = "map";
    sphere.header.stamp = line_strip.header.stamp = node_->now();
    sphere.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
    sphere.action = line_strip.action = visualization_msgs::msg::Marker::ADD;
    sphere.id = id;
    line_strip.id = id + 1;

    sphere.pose.orientation.w = line_strip.pose.orientation.w = 1.0;
    sphere.color.r = line_strip.color.r = color(0);
    sphere.color.g = line_strip.color.g = color(1);
    sphere.color.b = line_strip.color.b = color(2);
    sphere.color.a = line_strip.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    line_strip.scale.x = scale / 3;
    geometry_msgs::msg::Point pt;
    for (int i = 0; i < int(list.size()); i++)
    {
      pt.x = list[i](0);
      pt.y = list[i](1);
      pt.z = list[i](2);
      sphere.points.push_back(pt);
      line_strip.points.push_back(pt);
    }
    array.markers.push_back(sphere);
    array.markers.push_back(line_strip);
  }

  // real ids used: {1000*id ~ (arrow nums)+1000*id}
  void PlanningVisualization::generateArrowDisplayArray(visualization_msgs::msg::MarkerArray &array,
                                                        const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id)
  {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = "map";
    arrow.header.stamp = node_->now();
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;

    // geometry_msgs::Point start, end;
    // arrow.points

    arrow.color.r = color(0);
    arrow.color.g = color(1);
    arrow.color.b = color(2);
    arrow.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    arrow.scale.x = scale;
    arrow.scale.y = 2 * scale;
    arrow.scale.z = 2 * scale;

    geometry_msgs::msg::Point start, end;
    for (int i = 0; i < int(list.size() / 2); i++)
    {
      // arrow.color.r = color(0) / (1+i);
      // arrow.color.g = color(1) / (1+i);
      // arrow.color.b = color(2) / (1+i);

      start.x = list[2 * i](0);
      start.y = list[2 * i](1);
      start.z = list[2 * i](2);
      end.x = list[2 * i + 1](0);
      end.y = list[2 * i + 1](1);
      end.z = list[2 * i + 1](2);
      arrow.points.clear();
      arrow.points.push_back(start);
      arrow.points.push_back(end);
      arrow.id = i + id * 1000;

      array.markers.push_back(arrow);
    }
  }

  void PlanningVisualization::displayGoalPoint(Eigen::Vector3d goal_point, Eigen::Vector4d color, const double scale, int id)
  {
    visualization_msgs::msg::Marker sphere;
    sphere.header.frame_id = "world";
    sphere.header.stamp = node_->now();
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = visualization_msgs::msg::Marker::ADD;
    sphere.id = id;

    sphere.pose.orientation.w = 1.0;
    sphere.color.r = 1.0;
    sphere.color.g = 1.0;
    sphere.color.b = 1.0;
    sphere.color.a = color(3);
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    sphere.pose.position.x = goal_point(0);
    sphere.pose.position.y = goal_point(1);
    sphere.pose.position.z = goal_point(2);

    goal_point_pub->publish(sphere);
  }

  void PlanningVisualization::displayGlobalPathList(vector<Eigen::Vector3d> init_pts, const double scale, int id)
  {

    if (global_list_pub->get_subscription_count() == 0)
    {
      return;
    }

    Eigen::Vector4d color(0, 0.5, 0.5, 1);
    displayMarkerList(global_list_pub, init_pts, scale, color, id);
  }

  void PlanningVisualization::displayInitPathList(vector<Eigen::Vector3d> init_pts, const double scale, int id)
  {

    if (init_list_pub->get_subscription_count() == 0)
    {
      return;
    }

    Eigen::Vector4d color(0, 0, 1, 1);
    displayMarkerList(init_list_pub, init_pts, scale, color, id);
  }

  void PlanningVisualization::displayInitialControlPoints(const Eigen::MatrixXd &control_points, int id)
  {
    vector<Eigen::Vector3d> list;
    list.reserve(control_points.cols());
    for (int i = 0; i < control_points.cols(); ++i)
    {
      list.push_back(control_points.col(i));
    }

    // 蓝色球体表示进入A*引导和B样条优化之前的初始控制点。
    Eigen::Vector4d color(0, 0.4, 1, 1);
    displayMarkerList(initial_control_points_pub, list, 0.16, color, id, "map_frame");
  }

  void PlanningVisualization::displayOptimizedControlPoints(const Eigen::MatrixXd &control_points, int id)
  {
    vector<Eigen::Vector3d> list;
    list.reserve(control_points.cols());
    for (int i = 0; i < control_points.cols(); ++i)
    {
      list.push_back(control_points.col(i));
    }

    // 黄色球体表示最终优化后的三次B样条控制点，连线用于观察控制多边形。
    Eigen::Vector4d color(1, 1, 0, 1);
    displayMarkerList(optimized_control_points_pub, list, 0.18, color, id, "map_frame");
  }

  void PlanningVisualization::displayReboundControlPoints(const Eigen::MatrixXd &control_points, int id)
  {
    vector<Eigen::Vector3d> list;
    list.reserve(control_points.cols());
    for (int i = 0; i < control_points.cols(); ++i)
    {
      list.push_back(control_points.col(i));
    }

    // 橙色球体表示避障回弹优化完成、可选精细优化开始之前的控制点。
    Eigen::Vector4d color(1, 0.45, 0, 1);
    displayMarkerList(rebound_control_points_pub, list, 0.17, color, id, "map_frame");
  }

  void PlanningVisualization::displayAStarList(std::vector<std::vector<Eigen::Vector3d>> a_star_paths, int id /* = Eigen::Vector4d(0.5,0.5,0,1)*/)
  {

    if (a_star_list_pub->get_subscription_count() == 0)
    {
      return;
    }

    int i = 0;
    vector<Eigen::Vector3d> list;

    Eigen::Vector4d color = Eigen::Vector4d(0.5 + ((double)rand() / RAND_MAX / 2), 0.5 + ((double)rand() / RAND_MAX / 2), 0, 1); // make the A star paths different every time.
    double scale = 0.05 + (double)rand() / RAND_MAX / 10;

    // for ( int i=0; i<10; i++ )
    // {
    //   //Eigen::Vector4d color(1,1,0,0);
    //   displayMarkerList(a_star_list_pub, list, scale, color, id+i);
    // }

    for (auto block : a_star_paths)
    {
      list.clear();
      for (auto pt : block)
      {
        list.push_back(pt);
      }
      //Eigen::Vector4d color(0.5,0.5,0,1);
      displayMarkerList(a_star_list_pub, list, scale, color, id + i); // real ids used: [ id ~ id+a_star_paths.size() ]
      i++;
    }
  }

  void PlanningVisualization::displayCompleteGlobalPath(const vector<Eigen::Vector3d> &points,
                                                        const std::string &frame_id)
  {
    // 蓝色：永久保存的完整全局路径拓扑。
    displayDebugPath(complete_global_path_pub, points, Eigen::Vector4d(0.1, 0.45, 1.0, 0.9),
                     0.07, 0.035, "complete_global_path", frame_id);
  }

  void PlanningVisualization::displayUnfinishedGlobalPath(const vector<Eigen::Vector3d> &points,
                                                          const std::string &frame_id)
  {
    // 亮绿色：当前进度之后尚未“吃掉”的路径点。
    displayDebugPath(unfinished_global_path_pub, points, Eigen::Vector4d(0.15, 1.0, 0.2, 1.0),
                     0.09, 0.045, "unfinished_global_path", frame_id);
  }

  void PlanningVisualization::displayGlobalPathProgressPoint(const Eigen::Vector3d &point,
                                                             const std::string &frame_id)
  {
    // 白色大球：当前位置投影并经过连续性约束后的全局进度点。
    displayDebugPoint(global_path_progress_pub, point, Eigen::Vector4d(1.0, 1.0, 1.0, 1.0),
                      0.24, "global_path_progress", frame_id);
  }

  void PlanningVisualization::displayLocalReferenceSegment(const vector<Eigen::Vector3d> &points,
                                                           const std::string &frame_id)
  {
    // 青色：本轮真正交给局部B样条的有序全局参考段。
    displayDebugPath(local_reference_segment_pub, points, Eigen::Vector4d(0.0, 0.95, 1.0, 1.0),
                     0.08, 0.05, "local_reference_segment", frame_id);
  }

  void PlanningVisualization::displayLocalTargetPoint(const Eigen::Vector3d &point,
                                                      const std::string &frame_id)
  {
    // 洋红色大球：经过目标点占据检查和自适应回退后采用的局部目标。
    displayDebugPoint(local_target_pub, point, Eigen::Vector4d(1.0, 0.1, 0.85, 1.0),
                      0.28, "local_target", frame_id);
  }

  void PlanningVisualization::displayDirectCorridor(const vector<Eigen::Vector3d> &centerline,
                                                    double left_width,
                                                    double right_width,
                                                    double up_height,
                                                    double down_height,
                                                    double sample_distance,
                                                    const std::string &frame_id)
  {
    clearMarkers(direct_corridor_pub, frame_id);
    if (centerline.empty() || !std::isfinite(left_width) || !std::isfinite(right_width) ||
        !std::isfinite(up_height) || !std::isfinite(down_height) || left_width < 0.0 ||
        right_width < 0.0 || up_height < 0.0 || down_height < 0.0)
    {
      return;
    }

    sample_distance = std::max(0.05, sample_distance);
    vector<std::size_t> sample_indices;
    sample_indices.reserve(centerline.size());
    sample_indices.push_back(0);
    double distance_after_last_sample = 0.0;
    for (std::size_t i = 1; i < centerline.size(); ++i)
    {
      if (!centerline[i - 1].allFinite() || !centerline[i].allFinite())
      {
        continue;
      }
      distance_after_last_sample += (centerline[i] - centerline[i - 1]).norm();
      if (distance_after_last_sample + 1e-9 >= sample_distance)
      {
        sample_indices.push_back(i);
        distance_after_last_sample = 0.0;
      }
    }
    if (sample_indices.back() != centerline.size() - 1)
    {
      sample_indices.push_back(centerline.size() - 1);
    }

    visualization_msgs::msg::Marker boundary_marker;
    visualization_msgs::msg::Marker centerline_marker;
    boundary_marker.header.frame_id = centerline_marker.header.frame_id = frame_id;
    boundary_marker.header.stamp = centerline_marker.header.stamp = node_->now();
    boundary_marker.ns = centerline_marker.ns = "direct_corridor";
    boundary_marker.id = 0;
    centerline_marker.id = 1;
    boundary_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    centerline_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    boundary_marker.action = centerline_marker.action = visualization_msgs::msg::Marker::ADD;
    boundary_marker.pose.orientation.w = centerline_marker.pose.orientation.w = 1.0;
    boundary_marker.scale.x = 0.035;
    centerline_marker.scale.x = 0.025;
    boundary_marker.color.r = 1.0;
    boundary_marker.color.g = 0.72;
    boundary_marker.color.b = 0.05;
    boundary_marker.color.a = 0.8;
    centerline_marker.color.r = 1.0;
    centerline_marker.color.g = 0.9;
    centerline_marker.color.b = 0.2;
    centerline_marker.color.a = 0.55;

    vector<std::array<Eigen::Vector3d, 4>> corridor_sections;
    corridor_sections.reserve(sample_indices.size());
    Eigen::Vector3d previous_tangent = Eigen::Vector3d::UnitX();
    for (std::size_t sample_number = 0; sample_number < sample_indices.size(); ++sample_number)
    {
      const std::size_t index = sample_indices[sample_number];
      const Eigen::Vector3d &center = centerline[index];
      if (!center.allFinite())
      {
        continue;
      }

      const std::size_t previous_index = index > 0 ? index - 1 : index;
      const std::size_t next_index = index + 1 < centerline.size() ? index + 1 : index;
      Eigen::Vector3d tangent = centerline[next_index] - centerline[previous_index];
      tangent.z() = 0.0;
      if (!tangent.allFinite() || tangent.head<2>().norm() < 1e-6)
      {
        tangent = previous_tangent;
      }
      else
      {
        tangent.normalize();
        previous_tangent = tangent;
      }
      const Eigen::Vector3d left(-tangent.y(), tangent.x(), 0.0);
      const Eigen::Vector3d left_center = center + left_width * left;
      const Eigen::Vector3d right_center = center - right_width * left;
      corridor_sections.push_back({
          left_center - Eigen::Vector3d(0.0, 0.0, down_height),
          left_center + Eigen::Vector3d(0.0, 0.0, up_height),
          right_center + Eigen::Vector3d(0.0, 0.0, up_height),
          right_center - Eigen::Vector3d(0.0, 0.0, down_height)});

      geometry_msgs::msg::Point center_point;
      center_point.x = center.x();
      center_point.y = center.y();
      center_point.z = center.z();
      centerline_marker.points.push_back(center_point);
    }

    const auto add_line = [&boundary_marker](const Eigen::Vector3d &start, const Eigen::Vector3d &end) {
      geometry_msgs::msg::Point start_point;
      geometry_msgs::msg::Point end_point;
      start_point.x = start.x();
      start_point.y = start.y();
      start_point.z = start.z();
      end_point.x = end.x();
      end_point.y = end.y();
      end_point.z = end.z();
      boundary_marker.points.push_back(start_point);
      boundary_marker.points.push_back(end_point);
    };

    for (std::size_t section_index = 0; section_index < corridor_sections.size(); ++section_index)
    {
      const auto &section = corridor_sections[section_index];
      for (std::size_t corner = 0; corner < section.size(); ++corner)
      {
        add_line(section[corner], section[(corner + 1) % section.size()]);
        if (section_index > 0)
        {
          add_line(corridor_sections[section_index - 1][corner], section[corner]);
        }
      }
    }

    if (!boundary_marker.points.empty())
    {
      direct_corridor_pub->publish(boundary_marker);
    }
    if (!centerline_marker.points.empty())
    {
      direct_corridor_pub->publish(centerline_marker);
    }
  }

  void PlanningVisualization::displayCollisionReferenceIntervals(
      const vector<vector<Eigen::Vector3d>> &intervals, const std::string &frame_id)
  {
    // 红色粗线：局部参考段中实际检测到的连续碰撞区间。
    displayDebugIntervals(collision_reference_intervals_pub, intervals,
                          Eigen::Vector4d(1.0, 0.05, 0.05, 1.0), 0.11,
                          "collision_reference_intervals", frame_id);
  }

  void PlanningVisualization::displayAStarSearchIntervals(
      const vector<vector<Eigen::Vector3d>> &intervals, const std::string &frame_id)
  {
    // 紫色粗线：送给A*搜索的入口到出口区间；与实际A*搜索结果话题分开显示。
    displayDebugIntervals(a_star_search_intervals_pub, intervals,
                          Eigen::Vector4d(0.7, 0.15, 1.0, 1.0), 0.085,
                          "a_star_search_intervals", frame_id);
  }

  void PlanningVisualization::displayPlanningStatusText(const Eigen::Vector3d &anchor,
                                                        const std::string &text,
                                                        const std::string &frame_id)
  {
    clearMarkers(planning_status_pub, frame_id);
    if (!anchor.allFinite() || text.empty())
    {
      return;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = node_->now();
    marker.ns = "planning_status";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = anchor.x();
    marker.pose.position.y = anchor.y();
    marker.pose.position.z = anchor.z() + 0.7;
    marker.scale.z = 0.32;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;
    marker.text = text;
    planning_status_pub->publish(marker);
  }

  void PlanningVisualization::displayArrowList(const MarkerArrayPublisher::SharedPtr &pub,
                                                const vector<Eigen::Vector3d> &list,
                                                double scale, Eigen::Vector4d color, int id)
  {
    visualization_msgs::msg::MarkerArray array;
    // clear
    pub->publish(array);

    generateArrowDisplayArray(array, list, scale, color, id);

    pub->publish(array);
  }

  // PlanningVisualization::
} // namespace codegroup_scanplanner
