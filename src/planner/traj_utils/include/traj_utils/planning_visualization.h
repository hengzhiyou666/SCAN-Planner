#ifndef _PLANNING_VISUALIZATION_H_
#define _PLANNING_VISUALIZATION_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <bspline_opt/uniform_bspline.h>
#include <geometry_msgs/msg/point.hpp>
#include <iostream>
#include <traj_utils/polynomial_traj.h>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <stdlib.h>

using std::vector;
namespace codegroup_scanplanner
{
  class PlanningVisualization
  {
  private:
    using MarkerPublisher = rclcpp::Publisher<visualization_msgs::msg::Marker>;
    using MarkerArrayPublisher = rclcpp::Publisher<visualization_msgs::msg::MarkerArray>;
    rclcpp::Node *node_{nullptr};

    MarkerPublisher::SharedPtr goal_point_pub;
    MarkerPublisher::SharedPtr global_list_pub;
    MarkerPublisher::SharedPtr init_list_pub;
    MarkerPublisher::SharedPtr initial_control_points_pub;
    MarkerPublisher::SharedPtr rebound_control_points_pub;
    MarkerPublisher::SharedPtr optimized_control_points_pub;
    MarkerPublisher::SharedPtr a_star_list_pub;
    MarkerPublisher::SharedPtr complete_global_path_pub;
    MarkerPublisher::SharedPtr unfinished_global_path_pub;
    MarkerPublisher::SharedPtr global_path_progress_pub;
    MarkerPublisher::SharedPtr local_reference_segment_pub;
    MarkerPublisher::SharedPtr local_target_pub;
    MarkerPublisher::SharedPtr direct_corridor_pub;
    MarkerPublisher::SharedPtr collision_reference_intervals_pub;
    MarkerPublisher::SharedPtr a_star_search_intervals_pub;
    MarkerPublisher::SharedPtr planning_status_pub;

    void clearMarkers(const MarkerPublisher::SharedPtr &pub, const std::string &frame_id);
    void displayDebugPath(const MarkerPublisher::SharedPtr &pub,
                          const vector<Eigen::Vector3d> &points,
                          const Eigen::Vector4d &color,
                          double point_scale,
                          double line_width,
                          const std::string &marker_namespace,
                          const std::string &frame_id);
    void displayDebugPoint(const MarkerPublisher::SharedPtr &pub,
                           const Eigen::Vector3d &point,
                           const Eigen::Vector4d &color,
                           double scale,
                           const std::string &marker_namespace,
                           const std::string &frame_id);
    void displayDebugIntervals(const MarkerPublisher::SharedPtr &pub,
                               const vector<vector<Eigen::Vector3d>> &intervals,
                               const Eigen::Vector4d &color,
                               double line_width,
                               const std::string &marker_namespace,
                               const std::string &frame_id);

  public:
    PlanningVisualization(/* args */) {}
    ~PlanningVisualization() {}
    explicit PlanningVisualization(rclcpp::Node *node);

    typedef std::shared_ptr<PlanningVisualization> Ptr;

    void displayMarkerList(const MarkerPublisher::SharedPtr &pub, const vector<Eigen::Vector3d> &list, double scale,
                           Eigen::Vector4d color, int id, const std::string &frame_id = "world");
    void generatePathDisplayArray(visualization_msgs::msg::MarkerArray &array,
                                  const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id);
    void generateArrowDisplayArray(visualization_msgs::msg::MarkerArray &array,
                                   const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id);
    void displayGoalPoint(Eigen::Vector3d goal_point, Eigen::Vector4d color, const double scale, int id);
    void displayGlobalPathList(vector<Eigen::Vector3d> global_pts, const double scale, int id);
    void displayInitPathList(vector<Eigen::Vector3d> init_pts, const double scale, int id);
    void displayInitialControlPoints(const Eigen::MatrixXd &control_points, int id);
    void displayReboundControlPoints(const Eigen::MatrixXd &control_points, int id);
    void displayOptimizedControlPoints(const Eigen::MatrixXd &control_points, int id);
    void displayAStarList(std::vector<std::vector<Eigen::Vector3d>> a_star_paths, int id);
    void displayArrowList(const MarkerArrayPublisher::SharedPtr &pub, const vector<Eigen::Vector3d> &list,
                          double scale, Eigen::Vector4d color, int id);

    /** 显示收到并永久保存的完整全局路径。 */
    void displayCompleteGlobalPath(const vector<Eigen::Vector3d> &points,
                                   const std::string &frame_id = "map_frame");

    /** 显示从当前贪吃蛇进度开始、仍未完成的全局路径。 */
    void displayUnfinishedGlobalPath(const vector<Eigen::Vector3d> &points,
                                     const std::string &frame_id = "map_frame");

    /** 显示当前位置在全局路径上的受约束进度投影点。 */
    void displayGlobalPathProgressPoint(const Eigen::Vector3d &point,
                                        const std::string &frame_id = "map_frame");

    /** 显示本轮从全局参考轨迹中按弧长截取的有序局部参考段。 */
    void displayLocalReferenceSegment(const vector<Eigen::Vector3d> &points,
                                      const std::string &frame_id = "map_frame");

    /** 显示自适应回退检查后最终采用的局部目标点。 */
    void displayLocalTargetPoint(const Eigen::Vector3d &point,
                                 const std::string &frame_id = "map_frame");

    /**
     * 显示沿中心线构造的独立矩形直通走廊边界。
     *
     * left/right 为水平方向到中心线的距离，up/down 为竖直方向到中心线的距离。
     * sample_distance 只控制显示密度，不改变实际碰撞检查分辨率。
     */
    void displayDirectCorridor(const vector<Eigen::Vector3d> &centerline,
                               double left_width,
                               double right_width,
                               double up_height,
                               double down_height,
                               double sample_distance = 0.5,
                               const std::string &frame_id = "map_frame");

    /** 显示参考段上检测出的碰撞区间。每个内层 vector 是一个连续区间。 */
    void displayCollisionReferenceIntervals(const vector<vector<Eigen::Vector3d>> &intervals,
                                            const std::string &frame_id = "map_frame");

    /** 显示交给 A* 搜索的入口—出口区间。每个内层 vector 是一个区间。 */
    void displayAStarSearchIntervals(const vector<vector<Eigen::Vector3d>> &intervals,
                                     const std::string &frame_id = "map_frame");

    /**
     * 在指定位置显示一行面向相机的规划状态文本。
     * 调用方可写入 progress_s、下一个未完成点、实际前视距离和当前规划分支。
     */
    void displayPlanningStatusText(const Eigen::Vector3d &anchor,
                                   const std::string &text,
                                   const std::string &frame_id = "map_frame");
    // void displayIntermediateState(ros::Publisher& intermediate_pub, codegroup_scanplanner::BsplineOptimizer::Ptr optimizer, double sleep_time, const int start_iteration);
    // void displayNewArrow(ros::Publisher& guide_vector_pub, codegroup_scanplanner::BsplineOptimizer::Ptr optimizer);
  };
} // namespace codegroup_scanplanner
#endif
