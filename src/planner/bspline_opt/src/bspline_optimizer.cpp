#include "bspline_opt/bspline_optimizer.h"
#include "bspline_opt/gradient_descent_optimizer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
// using namespace std;

namespace codegroup_scanplanner
{

  void BsplineOptimizer::setParam(rclcpp::Node *node)
  {
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<double>(name, default_value);
      return node->get_parameter(name).as_double();
    };
    lambda1_ = get_double("optimization.lambda_smooth", -1.0);
    lambda2_ = get_double("optimization.lambda_collision", -1.0);
    lambda3_ = get_double("optimization.lambda_feasibility", -1.0);
    lambda4_ = get_double("optimization.lambda_fitness", -1.0);
    lambda_reference_path_ = get_double("optimization.lambda_reference_path", 1.0);
    a_star_search_resolution_ =
        get_double("avoidance.a_star_search_resolution", 0.10);
    if (!std::isfinite(lambda_reference_path_) || lambda_reference_path_ < 0.0)
    {
      RCLCPP_WARN(node->get_logger(),
                  "Invalid optimization.lambda_reference_path; disabling ordered reference cost");
      lambda_reference_path_ = 0.0;
    }
    base_lambda_smooth_ = lambda1_;
    base_lambda_reference_path_ = lambda_reference_path_;
    if (!std::isfinite(a_star_search_resolution_) ||
        a_star_search_resolution_ <= 1e-6)
    {
      RCLCPP_WARN(node->get_logger(),
                  "Invalid avoidance.a_star_search_resolution; using 0.10 m");
      a_star_search_resolution_ = 0.10;
    }
    dist0_ = get_double("optimization.dist0", -1.0);
    max_vel_ = get_double("optimization.max_vel", -1.0);
    max_acc_ = get_double("optimization.max_acc", -1.0);
    if (!node->has_parameter("optimization.order")) node->declare_parameter<int>("optimization.order", 3);
    order_ = static_cast<int>(node->get_parameter("optimization.order").as_int());
  }

  void BsplineOptimizer::setEnvironment(const class4_GridMap3D::Ptr &env)
  {
    this->grid_map_ = env;
  }

  double BsplineOptimizer::estimateSegmentYaw(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(diff(1), diff(0));
  }

  double BsplineOptimizer::estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const
  {
    if (q.cols() <= 1)
      return 0.0;

    int prev_id = std::max(0, id - 1);
    int next_id = std::min(static_cast<int>(q.cols()) - 1, id + 1);
    return estimateSegmentYaw(q.col(prev_id), q.col(next_id));
  }

  void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd &points)
  {
    cps_.points = points;
  }

  void BsplineOptimizer::setAvoidanceCostMultipliers(
      const double smoothness_multiplier,
      const double reference_multiplier)
  {
    const double safe_smoothness_multiplier =
        std::isfinite(smoothness_multiplier) && smoothness_multiplier >= 0.0
            ? smoothness_multiplier
            : 1.0;
    const double safe_reference_multiplier =
        std::isfinite(reference_multiplier) && reference_multiplier >= 0.0
            ? reference_multiplier
            : 1.0;
    lambda1_ = base_lambda_smooth_ * safe_smoothness_multiplier;
    lambda_reference_path_ =
        base_lambda_reference_path_ * safe_reference_multiplier;
  }

  void BsplineOptimizer::setOrderedReferencePoints(
      const std::vector<Eigen::Vector3d> &reference_points)
  {
    ordered_reference_points_.clear();
    ordered_reference_arc_lengths_.clear();
    ordered_reference_length_ = 0.0;

    ordered_reference_points_.reserve(reference_points.size());
    for (const Eigen::Vector3d &point : reference_points)
    {
      if (!point.allFinite())
      {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Discard ordered reference path containing a non-finite point");
        ordered_reference_points_.clear();
        return;
      }

      if (ordered_reference_points_.empty() ||
          (point - ordered_reference_points_.back()).squaredNorm() > 1e-12)
      {
        ordered_reference_points_.push_back(point);
      }
    }

    if (ordered_reference_points_.empty())
      return;

    ordered_reference_arc_lengths_.reserve(ordered_reference_points_.size());
    ordered_reference_arc_lengths_.push_back(0.0);
    for (std::size_t index = 1; index < ordered_reference_points_.size(); ++index)
    {
      ordered_reference_length_ +=
          (ordered_reference_points_[index] - ordered_reference_points_[index - 1]).norm();
      if (!std::isfinite(ordered_reference_length_))
      {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Discard ordered reference path with invalid arc length");
        ordered_reference_points_.clear();
        ordered_reference_arc_lengths_.clear();
        ordered_reference_length_ = 0.0;
        return;
      }
      ordered_reference_arc_lengths_.push_back(ordered_reference_length_);
    }
  }

  void BsplineOptimizer::setOptimizeAllReboundControlPoints(bool enabled)
  {
    optimize_all_rebound_control_points_ = enabled;
  }

  void BsplineOptimizer::setForcedCollisionIntervals(
      const std::vector<std::pair<double, double>> &normalized_intervals)
  {
    forced_collision_intervals_normalized_.clear();
    forced_collision_interval_anchors_.clear();
    forced_collision_interval_input_valid_ = true;
    resetAStarResultForAttempt();
    for (const auto &interval : normalized_intervals)
    {
      if (!std::isfinite(interval.first) || !std::isfinite(interval.second))
        continue;
      double begin = std::clamp(interval.first, 0.0, 1.0);
      double end = std::clamp(interval.second, 0.0, 1.0);
      if (end < begin)
        std::swap(begin, end);
      if (end - begin <= 1e-6)
        continue;
      forced_collision_intervals_normalized_.emplace_back(begin, end);
    }
    std::sort(forced_collision_intervals_normalized_.begin(),
              forced_collision_intervals_normalized_.end());
    std::vector<std::pair<double, double>> merged;
    for (const auto &interval : forced_collision_intervals_normalized_)
    {
      if (merged.empty() || interval.first > merged.back().second + 1e-6)
        merged.push_back(interval);
      else
        merged.back().second = std::max(merged.back().second,
                                        interval.second);
    }
    forced_collision_intervals_normalized_ = std::move(merged);
    forced_collision_interval_anchors_.resize(
        forced_collision_intervals_normalized_.size());
  }

  void BsplineOptimizer::setForcedCollisionIntervalsWithAnchors(
      const std::vector<ForcedCollisionInterval> &intervals)
  {
    forced_collision_intervals_normalized_.clear();
    forced_collision_interval_anchors_.clear();
    forced_collision_interval_input_valid_ = true;
    resetAStarResultForAttempt();

    std::vector<ForcedCollisionInterval> normalized;
    normalized.reserve(intervals.size());
    for (const auto &input : intervals)
    {
      if (!std::isfinite(input.begin_normalized) ||
          !std::isfinite(input.end_normalized) ||
          !input.entry_anchor.allFinite() || !input.exit_anchor.allFinite())
      {
        forced_collision_interval_input_valid_ = false;
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Reject forced collision interval with non-finite progress or anchor");
        continue;
      }

      ForcedCollisionInterval interval = input;
      if (interval.end_normalized < interval.begin_normalized)
      {
        std::swap(interval.begin_normalized, interval.end_normalized);
        std::swap(interval.entry_anchor, interval.exit_anchor);
      }
      interval.begin_normalized =
          std::clamp(interval.begin_normalized, 0.0, 1.0);
      interval.end_normalized =
          std::clamp(interval.end_normalized, 0.0, 1.0);
      if (interval.end_normalized - interval.begin_normalized <= 1e-6 ||
          (interval.exit_anchor - interval.entry_anchor).norm() <= 1e-6)
      {
        forced_collision_interval_input_valid_ = false;
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Reject degenerate forced collision interval or coincident anchors");
        continue;
      }
      normalized.push_back(interval);
    }

    std::sort(normalized.begin(), normalized.end(),
              [](const ForcedCollisionInterval &lhs,
                 const ForcedCollisionInterval &rhs) {
                if (lhs.begin_normalized != rhs.begin_normalized)
                  return lhs.begin_normalized < rhs.begin_normalized;
                return lhs.end_normalized < rhs.end_normalized;
              });

    std::vector<ForcedCollisionInterval> merged;
    for (const auto &interval : normalized)
    {
      if (merged.empty() ||
          interval.begin_normalized >= merged.back().end_normalized)
      {
        merged.push_back(interval);
        continue;
      }

      if (interval.end_normalized > merged.back().end_normalized)
      {
        merged.back().end_normalized = interval.end_normalized;
        merged.back().exit_anchor = interval.exit_anchor;
      }
    }

    forced_collision_intervals_normalized_.reserve(merged.size());
    forced_collision_interval_anchors_.reserve(merged.size());
    for (const auto &interval : merged)
    {
      forced_collision_intervals_normalized_.emplace_back(
          interval.begin_normalized, interval.end_normalized);
      ForcedCollisionAnchors anchors;
      anchors.available = true;
      anchors.entry = interval.entry_anchor;
      anchors.exit = interval.exit_anchor;
      forced_collision_interval_anchors_.push_back(anchors);
    }
  }

  void BsplineOptimizer::setForcedCurvePointConstraints(
      const std::vector<ForcedCurvePointConstraint> &constraints)
  {
    forced_curve_point_constraints_.clear();
    forced_curve_point_constraints_valid_ = true;
    for (const auto &constraint : constraints)
    {
      if (constraint.sample_index < 0 || !constraint.point.allFinite())
      {
        forced_curve_point_constraints_valid_ = false;
        continue;
      }
      forced_curve_point_constraints_.push_back(constraint);
    }
    std::sort(forced_curve_point_constraints_.begin(),
              forced_curve_point_constraints_.end(),
              [](const ForcedCurvePointConstraint &lhs,
                 const ForcedCurvePointConstraint &rhs) {
                return lhs.sample_index < rhs.sample_index;
              });
    for (std::size_t index = 1;
         index < forced_curve_point_constraints_.size(); ++index)
    {
      if (forced_curve_point_constraints_[index - 1].sample_index ==
          forced_curve_point_constraints_[index].sample_index)
      {
        forced_curve_point_constraints_valid_ = false;
      }
    }
  }

  void BsplineOptimizer::resetAStarResultForAttempt()
  {
    last_a_star_search_succeeded_ = true;
    last_collision_intervals_normalized_.clear();
    latest_a_star_paths_.clear();
    latest_a_star_interval_metadata_.clear();
  }

  void BsplineOptimizer::clearAStarResultOnFailure()
  {
    last_a_star_search_succeeded_ = false;
    last_collision_intervals_normalized_.clear();
    latest_a_star_paths_.clear();
    latest_a_star_interval_metadata_.clear();
  }

  void BsplineOptimizer::recordSuccessfulAStarResult(
      const std::vector<std::vector<Eigen::Vector3d>> &paths,
      const std::vector<AStarSearchIntervalMetadata> &metadata)
  {
    if (paths.size() != metadata.size())
    {
      clearAStarResultOnFailure();
      return;
    }
    for (const auto &interval : metadata)
    {
      if (!std::isfinite(interval.begin_normalized) ||
          !std::isfinite(interval.end_normalized) ||
          interval.begin_normalized < 0.0 ||
          interval.end_normalized > 1.0 ||
          interval.end_normalized < interval.begin_normalized ||
          !interval.entry.allFinite() || !interval.exit.allFinite())
      {
        clearAStarResultOnFailure();
        return;
      }
    }
    last_a_star_search_succeeded_ = true;
    latest_a_star_paths_ = paths;
    latest_a_star_interval_metadata_ = metadata;
    last_collision_intervals_normalized_.clear();
    last_collision_intervals_normalized_.reserve(metadata.size());
    for (const auto &interval : metadata)
    {
      last_collision_intervals_normalized_.emplace_back(
          interval.begin_normalized, interval.end_normalized);
    }
  }

  bool BsplineOptimizer::validateAndPinAStarPath(
      std::vector<Eigen::Vector3d> &path,
      const Eigen::Vector3d &requested_start,
      const Eigen::Vector3d &requested_end,
      double map_resolution)
  {
    if (path.size() < 2 || !requested_start.allFinite() ||
        !requested_end.allFinite() || !std::isfinite(map_resolution) ||
        map_resolution <= 1e-9)
      return false;
    for (const auto &point : path)
      if (!point.allFinite())
        return false;

    // AStar 会先按“搜索中点 + 网格索引”量化端点。这里按其当前公式
    // 精确复算应得到的网格中心；若返回端点不是这个网格中心，说明 AStar
    // 曾因占据状态移动过入口或出口，不能再宣称使用了上游安全锚点。
    const Eigen::Vector3d center = 0.5 * (requested_start + requested_end);
    const auto quantized_point = [&](const Eigen::Vector3d &point) -> Eigen::Vector3d {
      Eigen::Vector3i relative_index;
      const Eigen::Vector3d relative = (point - center) / map_resolution;
      for (int axis = 0; axis < 3; ++axis)
        relative_index(axis) = static_cast<int>(std::lround(relative(axis)));
      return (center + relative_index.cast<double>() * map_resolution).eval();
    };
    const Eigen::Vector3d expected_grid_start = quantized_point(requested_start);
    const Eigen::Vector3d expected_grid_end = quantized_point(requested_end);
    const double endpoint_tolerance =
        1e-5 * std::max(1.0, map_resolution);
    if ((path.front() - expected_grid_start).norm() > endpoint_tolerance ||
        (path.back() - expected_grid_end).norm() > endpoint_tolerance)
    {
      if (accept_adjusted_a_star_endpoints_)
      {
        RCLCPP_WARN(
            rclcpp::get_logger("bspline_opt"),
            "A-star adjusted the two-point-mode search endpoints to free grid cells; accepting actual endpoints [%.3f %.3f %.3f]->[%.3f %.3f %.3f]",
            path.front().x(), path.front().y(), path.front().z(),
            path.back().x(), path.back().y(), path.back().z());
        return true;
      }
      RCLCPP_ERROR(
          rclcpp::get_logger("bspline_opt"),
          "A-star endpoint mismatch: requested=[%.6f %.6f %.6f]->[%.6f %.6f %.6f], expected-grid=[%.6f %.6f %.6f]->[%.6f %.6f %.6f], actual=[%.6f %.6f %.6f]->[%.6f %.6f %.6f]",
          requested_start.x(), requested_start.y(), requested_start.z(),
          requested_end.x(), requested_end.y(), requested_end.z(),
          expected_grid_start.x(), expected_grid_start.y(),
          expected_grid_start.z(), expected_grid_end.x(),
          expected_grid_end.y(), expected_grid_end.z(), path.front().x(),
          path.front().y(), path.front().z(), path.back().x(), path.back().y(),
          path.back().z());
      return false;
    }

    // 校验通过后把安全锚点补回离散路径，确保后续回弹方向、可视化和
    // 全局进度映射都使用走廊检测给出的精确边界。
    path.front() = requested_start;
    path.back() = requested_end;

    // 将量化网格中心替换为真实锚点会新生成两条很短的连接边。它们并未
    // 参与原A*搜索，必须使用与搜索完全相同的inflate、unknown和方向无关
    // 扫掠包络重新验证；否则不足半个网格的端点偏移也可能让最终曲线在
    // 安全锚点附近扫入障碍物。
    if (a_star_)
    {
      if (!a_star_->checkSearchEdgeSafety(path.front(), path[1]) ||
          !a_star_->checkSearchEdgeSafety(path[path.size() - 2], path.back()))
      {
        RCLCPP_ERROR(
            rclcpp::get_logger("bspline_opt"),
            "Pinned A-star anchor connector failed the active search safety envelope");
        return false;
      }
    }
    return true;
  }

  bool BsplineOptimizer::collisionSearchEndpoints(
      const CollisionSearchSegment &segment,
      const Eigen::MatrixXd &control_points,
      Eigen::Vector3d &start, Eigen::Vector3d &end)
  {
    if (segment.has_forced_anchors)
    {
      start = segment.entry_anchor;
      end = segment.exit_anchor;
    }
    else
    {
      if (control_points.rows() != 3 ||
          segment.first_control_index < 0 ||
          segment.last_control_index < 0 ||
          segment.first_control_index >= control_points.cols() ||
          segment.last_control_index >= control_points.cols())
        return false;
      start = control_points.col(segment.first_control_index);
      end = control_points.col(segment.last_control_index);
    }
    return start.allFinite() && end.allFinite() &&
           (end - start).norm() > 1e-6;
  }

  bool BsplineOptimizer::buildCollisionSearchSegments(
      const std::vector<std::pair<int, int>> &self_detected_segments,
      int supported_begin, int supported_end,
      std::vector<CollisionSearchSegment> &segments) const
  {
    segments.clear();
    if (!forced_collision_interval_input_valid_ ||
        forced_collision_intervals_normalized_.size() !=
            forced_collision_interval_anchors_.size() ||
        supported_end <= supported_begin)
      return false;

    const int supported_span = supported_end - supported_begin;
    const auto index_progress = [&](int index) {
      return static_cast<double>(index - supported_begin) /
             static_cast<double>(supported_span);
    };

    std::vector<CollisionSearchSegment> anchored_segments;
    std::vector<CollisionSearchSegment> unanchored_segments;
    unanchored_segments.reserve(self_detected_segments.size() +
                                forced_collision_intervals_normalized_.size());

    for (const auto &self_segment : self_detected_segments)
    {
      const int first = std::clamp(self_segment.first,
                                   supported_begin, supported_end);
      const int last = std::clamp(self_segment.second,
                                  supported_begin, supported_end);
      if (last <= first)
        continue;
      CollisionSearchSegment segment;
      segment.first_control_index = first;
      segment.last_control_index = last;
      segment.begin_normalized = index_progress(first);
      segment.end_normalized = index_progress(last);
      unanchored_segments.push_back(segment);
    }

    for (std::size_t index = 0;
         index < forced_collision_intervals_normalized_.size(); ++index)
    {
      const auto &interval = forced_collision_intervals_normalized_[index];
      int first = supported_begin + static_cast<int>(std::floor(
          interval.first * supported_span));
      int last = supported_begin + static_cast<int>(std::ceil(
          interval.second * supported_span));
      // A degree-N B-spline position is influenced by N control points on
      // either side of the physical interval.  Padding by only one point left
      // self-detected collision slivers just outside a forced corridor interval;
      // those slivers then launched an unanchored A-star search and discarded
      // the corridor's verified safe endpoints.
      const int support_padding = std::max(1, order_);
      first = std::max(supported_begin, first - support_padding);
      last = std::min(supported_end, last + support_padding);
      if (last <= first)
        return false;

      CollisionSearchSegment segment;
      segment.first_control_index = first;
      segment.last_control_index = last;
      if (forced_collision_interval_anchors_[index].available)
      {
        segment.begin_normalized = interval.first;
        segment.end_normalized = interval.second;
        segment.has_forced_anchors = true;
        segment.entry_anchor = forced_collision_interval_anchors_[index].entry;
        segment.exit_anchor = forced_collision_interval_anchors_[index].exit;
        anchored_segments.push_back(segment);
      }
      else
      {
        // 兼容旧 pair 接口时仍保持原行为：A* 起终点来自映射后的控制点。
        segment.begin_normalized = index_progress(first);
        segment.end_normalized = index_progress(last);
        unanchored_segments.push_back(segment);
      }
    }

    std::sort(anchored_segments.begin(), anchored_segments.end(),
              [](const CollisionSearchSegment &lhs,
                 const CollisionSearchSegment &rhs) {
                if (lhs.begin_normalized != rhs.begin_normalized)
                  return lhs.begin_normalized < rhs.begin_normalized;
                return lhs.end_normalized < rhs.end_normalized;
              });
    std::vector<CollisionSearchSegment> merged_anchored;
    for (const auto &segment : anchored_segments)
    {
      // 扩张后的控制点影响范围可以相邻甚至重叠，但它们不代表参考路径上的
      // 碰撞区间连续。只有原始 normalized 区间有正长度重叠时，才允许使用
      // 最外侧锚点合成一条 A*；相离或仅接触的区间必须分别搜索，保留中间
      // 已由走廊检测确认的安全参考段。
      if (merged_anchored.empty() ||
          segment.begin_normalized >=
              merged_anchored.back().end_normalized)
      {
        merged_anchored.push_back(segment);
        continue;
      }

      auto &back = merged_anchored.back();
      if (segment.begin_normalized < back.begin_normalized)
      {
        back.begin_normalized = segment.begin_normalized;
        back.entry_anchor = segment.entry_anchor;
      }
      if (segment.end_normalized > back.end_normalized)
      {
        back.end_normalized = segment.end_normalized;
        back.exit_anchor = segment.exit_anchor;
      }
      back.first_control_index =
          std::min(back.first_control_index, segment.first_control_index);
      back.last_control_index =
          std::max(back.last_control_index, segment.last_control_index);
    }

    if (!merged_anchored.empty())
    {
      // In corridor-forced mode every A-star result must remain in one-to-one
      // correspondence with a pair of externally verified safe anchors.
      // Self detection still determines collision directions and optimization
      // costs, but it must not create extra unanchored searches from B-spline
      // support slivers outside the normalized corridor mask.  Such searches
      // cannot be mapped back to true global progress and may silently move
      // their occupied control-point endpoints.  The final trajectory collision
      // checks remain responsible for rejecting any obstacle not covered by the
      // authoritative corridor intervals.
      segments = std::move(merged_anchored);
      std::sort(segments.begin(), segments.end(),
                [](const CollisionSearchSegment &lhs,
                   const CollisionSearchSegment &rhs) {
                  if (lhs.first_control_index != rhs.first_control_index)
                    return lhs.first_control_index < rhs.first_control_index;
                  return lhs.begin_normalized < rhs.begin_normalized;
                });
      return true;
    }

    // 自检区间与强制区间重叠时，强制区间拥有更可靠的安全锚点。只从
    // 自检区间中保留强制锚点覆盖范围之外的残余段，避免合并时丢掉锚点。
    std::vector<CollisionSearchSegment> residual_unanchored;
    for (const auto &source : unanchored_segments)
    {
      std::vector<CollisionSearchSegment> pieces{source};
      for (const auto &anchored : merged_anchored)
      {
        std::vector<CollisionSearchSegment> next_pieces;
        for (const auto &piece : pieces)
        {
          if (piece.last_control_index < anchored.first_control_index ||
              piece.first_control_index > anchored.last_control_index)
          {
            next_pieces.push_back(piece);
            continue;
          }

          const int left_last = anchored.first_control_index - 1;
          if (left_last > piece.first_control_index)
          {
            CollisionSearchSegment left = piece;
            left.last_control_index = left_last;
            left.begin_normalized = index_progress(left.first_control_index);
            left.end_normalized = index_progress(left.last_control_index);
            next_pieces.push_back(left);
          }
          const int right_first = anchored.last_control_index + 1;
          if (piece.last_control_index > right_first)
          {
            CollisionSearchSegment right = piece;
            right.first_control_index = right_first;
            right.begin_normalized = index_progress(right.first_control_index);
            right.end_normalized = index_progress(right.last_control_index);
            next_pieces.push_back(right);
          }
        }
        pieces = std::move(next_pieces);
        if (pieces.empty())
          break;
      }
      residual_unanchored.insert(residual_unanchored.end(),
                                 pieces.begin(), pieces.end());
    }

    std::sort(residual_unanchored.begin(), residual_unanchored.end(),
              [](const CollisionSearchSegment &lhs,
                 const CollisionSearchSegment &rhs) {
                return lhs.first_control_index < rhs.first_control_index;
              });
    std::vector<CollisionSearchSegment> merged_unanchored;
    for (const auto &segment : residual_unanchored)
    {
      if (merged_unanchored.empty() ||
          segment.first_control_index >
              merged_unanchored.back().last_control_index + 1)
      {
        merged_unanchored.push_back(segment);
      }
      else
      {
        auto &back = merged_unanchored.back();
        back.first_control_index =
            std::min(back.first_control_index, segment.first_control_index);
        back.last_control_index =
            std::max(back.last_control_index, segment.last_control_index);
        back.begin_normalized = index_progress(back.first_control_index);
        back.end_normalized = index_progress(back.last_control_index);
      }
    }

    segments = std::move(merged_anchored);
    segments.insert(segments.end(), merged_unanchored.begin(),
                    merged_unanchored.end());
    std::sort(segments.begin(), segments.end(),
              [](const CollisionSearchSegment &lhs,
                 const CollisionSearchSegment &rhs) {
                if (lhs.first_control_index != rhs.first_control_index)
                  return lhs.first_control_index < rhs.first_control_index;
                if (lhs.begin_normalized != rhs.begin_normalized)
                  return lhs.begin_normalized < rhs.begin_normalized;
                return lhs.end_normalized < rhs.end_normalized;
              });
    return true;
  }

  Eigen::Vector3d BsplineOptimizer::orderedReferencePoint(double progress) const
  {
    if (ordered_reference_points_.empty())
      return Eigen::Vector3d::Zero();
    if (ordered_reference_points_.size() == 1 || ordered_reference_length_ <= 1e-9)
      return ordered_reference_points_.front();

    const double target_length =
        std::clamp(progress, 0.0, 1.0) * ordered_reference_length_;
    const auto upper = std::lower_bound(ordered_reference_arc_lengths_.begin() + 1,
                                        ordered_reference_arc_lengths_.end(), target_length);
    if (upper == ordered_reference_arc_lengths_.end())
      return ordered_reference_points_.back();

    const std::size_t upper_index =
        static_cast<std::size_t>(std::distance(ordered_reference_arc_lengths_.begin(), upper));
    const std::size_t lower_index = upper_index - 1;
    const double segment_length =
        ordered_reference_arc_lengths_[upper_index] - ordered_reference_arc_lengths_[lower_index];
    if (segment_length <= 1e-9)
      return ordered_reference_points_[upper_index];

    const double ratio =
        (target_length - ordered_reference_arc_lengths_[lower_index]) / segment_length;
    return ordered_reference_points_[lower_index] +
           ratio * (ordered_reference_points_[upper_index] - ordered_reference_points_[lower_index]);
  }

  void BsplineOptimizer::setBsplineInterval(const double &ts) { bspline_interval_ = ts; }

  void BsplineOptimizer::refreshReboundOptimizationMask()
  {
    rebound_optimization_mask_.assign(std::max(0, cps_.size), false);
    if (cps_.size <= 2 * order_ ||
        cps_.direction.size() != static_cast<std::size_t>(cps_.size))
    {
      restoreFrozenReboundControlPoints();
      return;
    }

    const int first_variable = order_;
    const int last_variable = cps_.size - order_ - 1;
    if (optimize_all_rebound_control_points_)
    {
      for (int index = first_variable; index <= last_variable; ++index)
        rebound_optimization_mask_[index] = true;
    }
    for (int index = 0; index < cps_.size; ++index)
    {
      if (cps_.direction[index].empty())
        continue;

      const int first_affected = std::max(first_variable, index - order_);
      const int last_affected = std::min(last_variable, index + order_);
      for (int affected = first_affected; affected <= last_affected; ++affected)
        rebound_optimization_mask_[affected] = true;
    }

    // 安全锚点已经由严格插值初始曲线经过。锚点位置约束为
    // (Q_i + 4Q_{i+1} + Q_{i+2}) / 6 = P。旧实现冻结这三个支撑点，
    // 同时把锚点处的切向和曲率也锁死，A*的直角因而直接传到最终路径。
    // 现在允许三个支撑点参与平滑优化，并在每次代价计算前把它们整体
    // 投影回上述线性等式；这样锚点位置保持严格不变，切向和曲率可调整。
    for (const auto &constraint : forced_curve_point_constraints_)
    {
      for (int control_index = constraint.sample_index;
           control_index <= constraint.sample_index + 2; ++control_index)
      {
        if (control_index >= first_variable &&
            control_index <= last_variable)
          rebound_optimization_mask_[control_index] = true;
      }
    }

    restoreFrozenReboundControlPoints();
  }

  void BsplineOptimizer::applyReboundVariables(const double *x, int n)
  {
    if (x == nullptr || n <= 0 || cps_.points.rows() != 3)
      return;

    const int variable_count =
        std::min(n / 3, std::max(0, static_cast<int>(cps_.points.cols()) - 2 * order_));
    const bool have_initial_snapshot =
        rebound_initial_points_.rows() == cps_.points.rows() &&
        rebound_initial_points_.cols() == cps_.points.cols();

    for (int offset = 0; offset < variable_count; ++offset)
    {
      const int control_index = order_ + offset;
      const bool optimizable =
          control_index >= 0 &&
          control_index < static_cast<int>(rebound_optimization_mask_.size()) &&
          rebound_optimization_mask_[control_index];
      if (optimizable)
      {
        cps_.points.col(control_index) =
            Eigen::Map<const Eigen::Vector3d>(x + 3 * offset);
      }
      else if (have_initial_snapshot)
      {
        cps_.points.col(control_index) = rebound_initial_points_.col(control_index);
      }
    }

    if (!projectForcedCurvePointConstraints(cps_.points))
      cps_.points = rebound_initial_points_;
  }

  void BsplineOptimizer::restoreFrozenReboundControlPoints()
  {
    if (rebound_initial_points_.rows() != cps_.points.rows() ||
        rebound_initial_points_.cols() != cps_.points.cols())
    {
      return;
    }

    const int first_variable = order_;
    const int last_variable = static_cast<int>(cps_.points.cols()) - order_ - 1;
    for (int control_index = first_variable; control_index <= last_variable; ++control_index)
    {
      if (control_index < 0 ||
          control_index >= static_cast<int>(rebound_optimization_mask_.size()) ||
          !rebound_optimization_mask_[control_index])
      {
        cps_.points.col(control_index) = rebound_initial_points_.col(control_index);
      }
    }

    if (!projectForcedCurvePointConstraints(cps_.points))
      cps_.points = rebound_initial_points_;
  }

  bool BsplineOptimizer::projectForcedCurvePointConstraints(
      Eigen::MatrixXd &points) const
  {
    if (forced_curve_point_constraints_.empty())
      return true;
    if (points.rows() != 3 || points.cols() <= 2 * order_)
      return false;

    const int first_variable = order_;
    const int last_variable = static_cast<int>(points.cols()) - order_ - 1;
    const int variable_count = last_variable - first_variable + 1;
    if (variable_count <= 0)
      return false;

    const int constraint_count =
        static_cast<int>(forced_curve_point_constraints_.size());
    Eigen::MatrixXd constraint_matrix =
        Eigen::MatrixXd::Zero(constraint_count, variable_count);
    Eigen::MatrixXd target = Eigen::MatrixXd::Zero(constraint_count, 3);
    constexpr double coefficients[3]{1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0};

    for (int row = 0; row < constraint_count; ++row)
    {
      const auto &constraint = forced_curve_point_constraints_[row];
      if (!constraint.point.allFinite() || constraint.sample_index < 0 ||
          constraint.sample_index + 2 >= points.cols())
        return false;
      target.row(row) = constraint.point.transpose();
      for (int support = 0; support < 3; ++support)
      {
        const int control_index = constraint.sample_index + support;
        const double coefficient = coefficients[support];
        if (control_index >= first_variable && control_index <= last_variable)
          constraint_matrix(row, control_index - first_variable) = coefficient;
        else
          target.row(row) -= coefficient * points.col(control_index).transpose();
      }
    }

    const Eigen::MatrixXd gram =
        constraint_matrix * constraint_matrix.transpose();
    const Eigen::FullPivLU<Eigen::MatrixXd> decomposition(gram);
    if (decomposition.rank() != constraint_count)
      return false;

    Eigen::MatrixXd variable_points =
        points.middleCols(first_variable, variable_count).transpose();
    const Eigen::MatrixXd residual =
        constraint_matrix * variable_points - target;
    variable_points -= constraint_matrix.transpose() *
                       decomposition.solve(residual);
    if (!variable_points.allFinite())
      return false;

    const double residual_scale =
        std::max(1.0, target.cwiseAbs().maxCoeff());
    const double projected_residual =
        (constraint_matrix * variable_points - target)
            .cwiseAbs()
            .maxCoeff();
    if (!std::isfinite(projected_residual) ||
        projected_residual > 1e-8 * residual_scale)
      return false;

    points.middleCols(first_variable, variable_count) =
        variable_points.transpose();
    return true;
  }

  void BsplineOptimizer::projectForcedCurvePointGradients(
      Eigen::MatrixXd &gradient) const
  {
    if (forced_curve_point_constraints_.empty())
      return;
    if (gradient.rows() != 3 || gradient.cols() <= 2 * order_)
    {
      gradient.setZero();
      return;
    }

    const int first_variable = order_;
    const int last_variable = static_cast<int>(gradient.cols()) - order_ - 1;
    const int variable_count = last_variable - first_variable + 1;
    const int constraint_count =
        static_cast<int>(forced_curve_point_constraints_.size());
    Eigen::MatrixXd constraint_matrix =
        Eigen::MatrixXd::Zero(constraint_count, variable_count);
    constexpr double coefficients[3]{1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0};
    for (int row = 0; row < constraint_count; ++row)
    {
      const int sample_index =
          forced_curve_point_constraints_[row].sample_index;
      if (sample_index < 0 || sample_index + 2 >= gradient.cols())
      {
        gradient.setZero();
        return;
      }
      for (int support = 0; support < 3; ++support)
      {
        const int control_index = sample_index + support;
        if (control_index >= first_variable && control_index <= last_variable)
          constraint_matrix(row, control_index - first_variable) =
              coefficients[support];
      }
    }

    const Eigen::MatrixXd gram =
        constraint_matrix * constraint_matrix.transpose();
    const Eigen::FullPivLU<Eigen::MatrixXd> decomposition(gram);
    if (decomposition.rank() != constraint_count)
    {
      gradient.setZero();
      return;
    }
    Eigen::MatrixXd variable_gradient =
        gradient.middleCols(first_variable, variable_count).transpose();
    variable_gradient -= constraint_matrix.transpose() *
                         decomposition.solve(
                             constraint_matrix * variable_gradient);
    gradient.middleCols(first_variable, variable_count) =
        variable_gradient.transpose();
  }

  void BsplineOptimizer::zeroFrozenReboundGradients(Eigen::MatrixXd &gradient) const
  {
    projectForcedCurvePointGradients(gradient);
    const int first_variable = order_;
    const int last_variable = std::min(
        static_cast<int>(gradient.cols()) - order_ - 1, cps_.size - order_ - 1);
    for (int control_index = first_variable; control_index <= last_variable; ++control_index)
    {
      if (control_index < 0 ||
          control_index >= static_cast<int>(rebound_optimization_mask_.size()) ||
          !rebound_optimization_mask_[control_index])
      {
        gradient.col(control_index).setZero();
      }
    }
  }

  /* This function is very similar to check_collision_and_rebound().
   * It was written separately, just because I did it once and it has been running stably since March 2020.
   * But I will merge then someday.*/
  std::vector<std::vector<Eigen::Vector3d>> BsplineOptimizer::initControlPoints(
      Eigen::MatrixXd &init_points, bool flag_first_init /*= true*/)
  {
    return initControlPointsImpl(init_points, flag_first_init, nullptr,
                                 nullptr);
  }

  std::vector<std::vector<Eigen::Vector3d>>
  BsplineOptimizer::initControlPointsFromKnownAStarPaths(
      Eigen::MatrixXd &init_points,
      const std::vector<std::vector<Eigen::Vector3d>> &known_paths,
      const std::vector<AStarSearchIntervalMetadata> &known_metadata,
      bool flag_first_init /*= true*/)
  {
    return initControlPointsImpl(init_points, flag_first_init, &known_paths,
                                 &known_metadata);
  }

  std::vector<std::vector<Eigen::Vector3d>>
  BsplineOptimizer::initControlPointsImpl(
      Eigen::MatrixXd &init_points, bool flag_first_init,
      const std::vector<std::vector<Eigen::Vector3d>> *known_paths,
      const std::vector<AStarSearchIntervalMetadata> *known_metadata)
  {
    resetAStarResultForAttempt();

    const bool reuse_known_paths = known_paths != nullptr;
    if (reuse_known_paths != (known_metadata != nullptr))
    {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "Known A-star paths and metadata must be supplied together");
      clearAStarResultOnFailure();
      return {};
    }

    if (!grid_map_ || !forced_curve_point_constraints_valid_ ||
        init_points.rows() != 3 || !init_points.allFinite() ||
        init_points.cols() <= 2 * order_)
    {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "Cannot initialize control points from invalid optimizer input");
      clearAStarResultOnFailure();
      return {};
    }

    if (flag_first_init || cps_.size != init_points.cols())
    {
      cps_.clearance = dist0_;
      cps_.resize(init_points.cols());
      cps_.points = init_points;
    }
    else
    {
      cps_.points = init_points;
      for (int index = 0; index < cps_.size; ++index)
      {
        cps_.base_point[index].clear();
        cps_.direction[index].clear();
        cps_.flag_temp[index] = false;
      }
    }
    if (flag_first_init ||
        rebound_initial_points_.rows() != cps_.points.rows() ||
        rebound_initial_points_.cols() != cps_.points.cols())
    {
      rebound_initial_points_ = cps_.points;
    }
    rebound_optimization_mask_.assign(cps_.size, false);

    // 在开始优化前证明每个强制节点确实位于初始曲线上。后续冻结其三个
    // 支撑控制点，因此这个性质会一直保持到最终轨迹验收。
    constexpr double kForcedPointTolerance = 1e-6;
    for (const auto &constraint : forced_curve_point_constraints_)
    {
      if (constraint.sample_index + 2 >= cps_.size)
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Forced B-spline point index is outside the control-point support");
        clearAStarResultOnFailure();
        return {};
      }
      const Eigen::Vector3d curve_point =
          (cps_.points.col(constraint.sample_index) +
           4.0 * cps_.points.col(constraint.sample_index + 1) +
           cps_.points.col(constraint.sample_index + 2)) /
          6.0;
      if (!curve_point.allFinite() ||
          (curve_point - constraint.point).norm() > kForcedPointTolerance)
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Initial B-spline does not pass a required safe anchor");
        clearAStarResultOnFailure();
        return {};
      }
    }

    /*** Segment the initial trajectory according to obstacles ***/
    constexpr int ENOUGH_INTERVAL = 2;
    constexpr std::size_t MAX_COLLISION_CHECK_SAMPLES = 1000000;
    const double map_resolution = grid_map_->getResolution();
    if (!std::isfinite(map_resolution) || map_resolution <= 1e-9)
    {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "Cannot initialize control points with invalid map resolution");
      clearAStarResultOnFailure();
      return {};
    }
    const double a_star_search_resolution =
        std::max(map_resolution, a_star_search_resolution_);
    const double sample_spacing = 0.5 * map_resolution;
    int in_id = -1, out_id = -1;
    vector<std::pair<int, int>> segment_ids;
    int same_occ_state_times = ENOUGH_INTERVAL + 1;
    bool occ, last_occ = false;
    bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
    const int i_end = static_cast<int>(init_points.cols()) - order_;
    for (int i = order_; i <= i_end; ++i)
    {
      const double segment_length = (init_points.col(i) - init_points.col(i - 1)).norm();
      const double required_samples = std::ceil(segment_length / sample_spacing);
      if (!std::isfinite(required_samples) ||
          required_samples > static_cast<double>(MAX_COLLISION_CHECK_SAMPLES))
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Control-point segment is invalid or too large to collision-check");
        clearAStarResultOnFailure();
        return {};
      }
      const std::size_t sample_count =
          std::max<std::size_t>(1, static_cast<std::size_t>(required_samples));
      for (std::size_t sample_index = 0; sample_index <= sample_count; ++sample_index)
      {
        const double a = 1.0 - static_cast<double>(sample_index) / sample_count;
        Eigen::Vector3d sample_pt = a * init_points.col(i - 1) + (1 - a) * init_points.col(i);
        double sample_yaw = estimateSegmentYaw(init_points.col(i - 1), init_points.col(i));
        occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);
        // cout << setprecision(5);
        // cout << (a * init_points.col(i-1) + (1-a) * init_points.col(i)).transpose() << " occ1=" << occ << endl;

        if (occ && !last_occ)
        {
          if (same_occ_state_times > ENOUGH_INTERVAL || i == order_)
          {
            in_id = i - 1;
            flag_got_start = true;
          }
          same_occ_state_times = 0;
          flag_got_end_maybe = false; // terminate in advance
        }
        else if (!occ && last_occ)
        {
          out_id = i;
          flag_got_end_maybe = true;
          same_occ_state_times = 0;
        }
        else
        {
          ++same_occ_state_times;
        }

        if (flag_got_end_maybe && (same_occ_state_times > ENOUGH_INTERVAL || i == i_end))
        {
          flag_got_end_maybe = false;
          flag_got_end = true;
        }

        last_occ = occ;

        if (flag_got_start && flag_got_end)
        {
          flag_got_start = false;
          flag_got_end = false;
          if (in_id >= 0 && out_id >= in_id && out_id < init_points.cols())
            segment_ids.push_back(std::pair<int, int>(in_id, out_id));
          else
            RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                        "Skip invalid collision segment: in_id=%d, out_id=%d", in_id, out_id);
        }
      }
    }

    if (flag_got_start && last_occ)
    {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "Collision segment has no free exit within the supported trajectory");
      clearAStarResultOnFailure();
      return {};
    }

    const int supported_begin = order_ - 1;
    const int supported_end = i_end;
    std::vector<CollisionSearchSegment> search_segments;
    if (!buildCollisionSearchSegments(segment_ids, supported_begin,
                                      supported_end, search_segments))
    {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "Cannot merge forced and self-detected collision intervals safely");
      clearAStarResultOnFailure();
      return {};
    }
    segment_ids.clear();
    segment_ids.reserve(search_segments.size());
    std::vector<AStarSearchIntervalMetadata> search_metadata;
    search_metadata.reserve(search_segments.size());
    for (const auto &segment : search_segments)
    {
      segment_ids.emplace_back(segment.first_control_index,
                               segment.last_control_index);
    }

    /*** a star search ***/
    vector<vector<Eigen::Vector3d>> a_star_paths;
    if (!segment_ids.empty() && !a_star_)
    {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "A-star is not configured for requested collision segments");
      clearAStarResultOnFailure();
      return {};
    }
    if (reuse_known_paths &&
        (known_paths->size() != segment_ids.size() ||
         known_metadata->size() != segment_ids.size()))
    {
      RCLCPP_ERROR(
          rclcpp::get_logger("bspline_opt"),
          "Known A-star results are not one-to-one with the current forced intervals");
      clearAStarResultOnFailure();
      return {};
    }
    for (size_t i = 0; i < segment_ids.size(); ++i)
    {
      //cout << "in=" << in.transpose() << " out=" << out.transpose() << endl;
      Eigen::Vector3d in;
      Eigen::Vector3d out;
      if (!collisionSearchEndpoints(search_segments[i], init_points, in, out))
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Collision interval has invalid A-star search endpoints");
        clearAStarResultOnFailure();
        a_star_paths.clear();
        return a_star_paths;
      }

      if (reuse_known_paths)
      {
        const auto &known_path = (*known_paths)[i];
        const auto &known_interval = (*known_metadata)[i];
        constexpr double kAnchorTolerance = 1e-5;
        bool path_valid = search_segments[i].has_forced_anchors &&
                          known_interval.has_forced_anchors &&
                          known_path.size() >= 2 &&
                          known_interval.entry.allFinite() &&
                          known_interval.exit.allFinite() &&
                          (known_interval.entry - in).norm() <=
                              kAnchorTolerance &&
                          (known_interval.exit - out).norm() <=
                              kAnchorTolerance &&
                          (known_path.front() - in).norm() <=
                              kAnchorTolerance &&
                          (known_path.back() - out).norm() <=
                              kAnchorTolerance;
        for (const auto &point : known_path)
          path_valid = path_valid && point.allFinite();
        if (path_valid)
        {
          for (std::size_t edge = 1; edge < known_path.size(); ++edge)
          {
            if (!a_star_->checkSearchEdgeSafety(known_path[edge - 1],
                                                known_path[edge]))
            {
              path_valid = false;
              break;
            }
          }
        }
        if (!path_valid)
        {
          RCLCPP_ERROR(
              rclcpp::get_logger("bspline_opt"),
              "Known A-star path no longer matches or satisfies the current forced interval");
          clearAStarResultOnFailure();
          a_star_paths.clear();
          return a_star_paths;
        }

        a_star_paths.push_back(known_path);
        // 复用的是相同的安全几何路径，但控制点数量已经改变；因此必须
        // 使用本轮新区间的归一化进度重建元数据，不能沿用第一遍的比例。
        search_metadata.push_back({search_segments[i].begin_normalized,
                                   search_segments[i].end_normalized, true,
                                   in, out});
        continue;
      }

      ASTAR_RET ret =
          a_star_->AstarSearch(a_star_search_resolution, in, out);
      if (ret == ASTAR_RET::SUCCESS)
      {
        vector<Eigen::Vector3d> path = a_star_->getPath();
        if (!validateAndPinAStarPath(path, in, out,
                                    a_star_search_resolution))
        {
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                       "A-star path endpoints do not match requested safe anchors");
          clearAStarResultOnFailure();
          a_star_paths.clear();
          return a_star_paths;
        }
        const Eigen::Vector3d actual_entry = path.front();
        const Eigen::Vector3d actual_exit = path.back();
        a_star_paths.push_back(path);
        search_metadata.push_back({search_segments[i].begin_normalized,
                                   search_segments[i].end_normalized,
                                   search_segments[i].has_forced_anchors,
                                   actual_entry, actual_exit});
      }
      else
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "A-star failed; aborting optimization");
        clearAStarResultOnFailure();
        a_star_paths.clear();
        return a_star_paths;
      }
    }

    /*** calculate bounds ***/
    int id_low_bound, id_up_bound;
    vector<std::pair<int, int>> bounds(segment_ids.size());
    for (size_t i = 0; i < segment_ids.size(); i++)
    {

      if (i == 0) // first segment
      {
        id_low_bound = order_;
        if (segment_ids.size() > 1)
        {
          id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) / 2); // id_up_bound : -1.0f fix()
        }
        else
        {
          id_up_bound = init_points.cols() - order_ - 1;
        }
      }
      else if (i == segment_ids.size() - 1) // last segment, i != 0 here
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = init_points.cols() - order_ - 1;
      }
      else
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) / 2);  // id_up_bound : -1.0f fix()
      }

      bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
    }

    // cout << "+++++++++" << endl;
    // for ( int j=0; j<bounds.size(); ++j )
    // {
    //   cout << bounds[j].first << "  " << bounds[j].second << endl;
    // }

    /*** Adjust segment length ***/
    vector<std::pair<int, int>> final_segment_ids(segment_ids.size());
    constexpr double MINIMUM_PERCENT = 0.0; // Each segment is guaranteed to have sufficient points to generate sufficient thrust
    int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      /*** Adjust segment length ***/
      num_points = segment_ids[i].second - segment_ids[i].first + 1;
      //cout << "i = " << i << " first = " << segment_ids[i].first << " second = " << segment_ids[i].second << endl;
      if (num_points < minimum_points)
      {
        double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

        final_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first ? segment_ids[i].first - add_points_each_side : bounds[i].first;

        final_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second ? segment_ids[i].second + add_points_each_side : bounds[i].second;
      }
      else
      {
        final_segment_ids[i].first = segment_ids[i].first;
        final_segment_ids[i].second = segment_ids[i].second;
      }

      //cout << "final:" << "i = " << i << " first = " << final_segment_ids[i].first << " second = " << final_segment_ids[i].second << endl;
    }

    /*** Assign data to each segment ***/
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      if (i >= a_star_paths.size() || a_star_paths[i].size() < 2)
      {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Skip invalid A-star path while assigning control point directions");
        continue;
      }

      // step 1
      for (int j = final_segment_ids[i].first; j <= final_segment_ids[i].second; ++j)
        cps_.flag_temp[j] = false;

      // step 2
      int got_intersection_id = -1;
      for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
      {
        Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)), intersection_point;
        int Astar_id = a_star_paths[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law), last_val = val;
        while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size())
        {
          last_Astar_id = Astar_id;

          if (val >= 0)
            --Astar_id;
          else
            ++Astar_id;

          if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
            break;

          val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

          if (val * last_val <= 0 && (abs(val) > 0 || abs(last_val) > 0)) // val = last_val = 0.0 is not allowed
          {
            const double denom = ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
            if (std::abs(denom) < 1e-8)
              break;

            intersection_point =
                a_star_paths[i][Astar_id] +
                ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(cps_.points.col(j) - a_star_paths[i][Astar_id]) / denom) // = t
                );

            //cout << "i=" << i << " j=" << j << " Astar_id=" << Astar_id << " last_Astar_id=" << last_Astar_id << " intersection_point = " << intersection_point.transpose() << endl;

            got_intersection_id = j;
            break;
          }
        }

        if (got_intersection_id >= 0)
        {
          cps_.flag_temp[j] = true;
          double length = (intersection_point - cps_.points.col(j)).norm();
          if (length > 1e-5)
          {
            for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
            {
              Eigen::Vector3d sample_pt = (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
              double sample_yaw = estimateControlPointYaw(cps_.points, j);
              occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);

              if (occ || a < grid_map_->getResolution())
              {
                if (occ)
                  a += grid_map_->getResolution();
                cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
                cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
                break;
              }
            }
          }
        }
      }

      /* Corner case: the segment length is too short. Here the control points may outside the A* path, leading to opposite gradient direction. So I have to take special care of it */
      if (segment_ids[i].second - segment_ids[i].first == 1)
      {
        Eigen::Vector3d ctrl_pts_law(cps_.points.col(segment_ids[i].second) - cps_.points.col(segment_ids[i].first)), intersection_point;
        Eigen::Vector3d middle_point = (cps_.points.col(segment_ids[i].second) + cps_.points.col(segment_ids[i].first)) / 2;
        int Astar_id = a_star_paths[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law), last_val = val;
        while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size())
        {
          last_Astar_id = Astar_id;

          if (val >= 0)
            --Astar_id;
          else
            ++Astar_id;

          if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
            break;

          val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law);

          if (val * last_val <= 0 && (abs(val) > 0 || abs(last_val) > 0)) // val = last_val = 0.0 is not allowed
          {
            const double denom = ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
            if (std::abs(denom) < 1e-8)
              break;

            intersection_point =
                a_star_paths[i][Astar_id] +
                ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(middle_point - a_star_paths[i][Astar_id]) / denom) // = t
                );

            if ((intersection_point - middle_point).norm() > 0.01) // 1cm.
            {
              cps_.flag_temp[segment_ids[i].first] = true;
              cps_.base_point[segment_ids[i].first].push_back(cps_.points.col(segment_ids[i].first));
              cps_.direction[segment_ids[i].first].push_back((intersection_point - middle_point).normalized());

              got_intersection_id = segment_ids[i].first;
            }
            break;
          }
        }
      }

      //step 3
      if (got_intersection_id >= 0)
      {
        for (int j = got_intersection_id + 1; j <= final_segment_ids[i].second; ++j)
          if (!cps_.flag_temp[j])
          {
            cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
            cps_.direction[j].push_back(cps_.direction[j - 1].back());
          }

        for (int j = got_intersection_id - 1; j >= final_segment_ids[i].first; --j)
          if (!cps_.flag_temp[j])
          {
            cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
            cps_.direction[j].push_back(cps_.direction[j + 1].back());
          }
      }
      else
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "A-star path did not produce a rebound direction for collision segment %zu",
                     i);
        clearAStarResultOnFailure();
        a_star_paths.clear();
        return a_star_paths;
      }
    }

    refreshReboundOptimizationMask();
    recordSuccessfulAStarResult(a_star_paths, search_metadata);
    return a_star_paths;
  }

  int BsplineOptimizer::earlyExit(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);
    // cout << "k=" << k << endl;
    // cout << "opt->flag_continue_to_optimize_=" << opt->flag_continue_to_optimize_ << endl;
    return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
  }

  double BsplineOptimizer::costFunctionRebound(void *func_data, const double *x, double *grad, const int n)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

    double cost;
    opt->combineCostRebound(x, grad, cost, n);

    opt->iter_num_ += 1;
    return cost;
  }

  double BsplineOptimizer::costFunctionRefine(void *func_data, const double *x, double *grad, const int n)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

    double cost;
    opt->combineCostRefine(x, grad, cost, n);

    opt->iter_num_ += 1;
    return cost;
  }

  void BsplineOptimizer::calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost,
                                                 Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost)
  {
    cost = 0.0;
    int end_idx = q.cols() - order_;
    double demarcation = cps_.clearance;
    double a = 3 * demarcation, b = -3 * pow(demarcation, 2), c = pow(demarcation, 3);

    force_stop_type_ = DONT_STOP;
    if (iter_num > 3 && smoothness_cost / (cps_.size - 2 * order_) < 0.1) // 0.1 is an experimental value that indicates the trajectory is smooth enough.
    {
      check_collision_and_rebound();
    }

    /*** calculate distance cost and gradient ***/
    for (auto i = order_; i < end_idx; ++i)
    {
      for (size_t j = 0; j < cps_.direction[i].size(); ++j)
      {
        double dist = (cps_.points.col(i) - cps_.base_point[i][j]).dot(cps_.direction[i][j]);
        double dist_err = cps_.clearance - dist;
        Eigen::Vector3d dist_grad = cps_.direction[i][j];

        if (dist_err < 0)
        {
          /* do nothing */
        }
        else if (dist_err < demarcation)
        {
          cost += pow(dist_err, 3);
          gradient.col(i) += -3.0 * dist_err * dist_err * dist_grad;
        }
        else
        {
          cost += a * dist_err * dist_err + b * dist_err + c;
          gradient.col(i) += -(2.0 * a * dist_err + b) * dist_grad;
        }
      }
    }
  }

  void BsplineOptimizer::calcOrderedReferenceCost(const Eigen::MatrixXd &q, double &cost,
                                                  Eigen::MatrixXd &gradient) const
  {
    cost = 0.0;
    if (lambda_reference_path_ <= 0.0 || ordered_reference_points_.size() < 2 ||
        ordered_reference_arc_lengths_.size() != ordered_reference_points_.size() ||
        q.rows() != 3 || q.cols() < 4)
    {
      return;
    }

    // The optimizer is cubic: each knot point is a convex combination of three
    // neighboring control points. Penalizing these curve points avoids treating
    // control vertices as if they lay on the actual trajectory.
    const int first_center = std::max(1, order_ - 1);
    const int last_center =
        std::min(static_cast<int>(q.cols()) - 2, static_cast<int>(q.cols()) - order_);
    const double progress_denominator = static_cast<double>(q.cols()) - 3.0;
    if (first_center > last_center || progress_denominator <= 0.0)
      return;

    const double nominal_spacing =
        ordered_reference_length_ / static_cast<double>(ordered_reference_points_.size() - 1);
    const double robust_delta = std::clamp(nominal_spacing, 0.1, 0.5);
    const double robust_delta_squared = robust_delta * robust_delta;

    for (int center = first_center; center <= last_center; ++center)
    {
      const double progress =
          std::clamp((static_cast<double>(center) - 1.0) / progress_denominator, 0.0, 1.0);
      const Eigen::Vector3d curve_point =
          (q.col(center - 1) + 4.0 * q.col(center) + q.col(center + 1)) / 6.0;
      Eigen::Vector3d error = curve_point - orderedReferencePoint(progress);

      // Rebound optimization intentionally keeps z fixed (combineCostRebound
      // zeros its z gradient), so exclude z from this cost as well.
      error.z() = 0.0;
      bool collision_affected = false;
      for (int control_index = center - 1; control_index <= center + 1; ++control_index)
      {
        if (control_index >= 0 &&
            control_index < static_cast<int>(rebound_optimization_mask_.size()) &&
            rebound_optimization_mask_[control_index])
        {
          collision_affected = true;
          break;
        }
      }

      Eigen::Vector3d point_gradient;
      double local_reference_scale = 1.0;
      if (collision_affected)
      {
        // Bound the restoring gradient where A* explicitly needs a detour.
        // 低丝滑度会提高全局参考权重，用于让无障碍区更贴近原路径；但在
        // A*明确标记的障碍区内，参考恢复力最多保持基准1倍，否则8倍参考
        // 权重会把已经绕开的曲线重新拉回障碍物。
        local_reference_scale =
            lambda_reference_path_ > 1.0
                ? 1.0 / lambda_reference_path_
                : 1.0;
        const double scale =
            std::sqrt(1.0 + error.squaredNorm() / robust_delta_squared);
        cost += local_reference_scale * robust_delta_squared *
                (scale - 1.0);
        point_gradient = local_reference_scale * error / scale;
      }
      else
      {
        // Outside collision intervals, retain a stronger quadratic attachment
        // to prevent smoothness from shortcutting bends in the ordered path.
        cost += 0.5 * error.squaredNorm();
        point_gradient = error;
      }

      gradient.col(center - 1) += point_gradient / 6.0;
      gradient.col(center) += 4.0 * point_gradient / 6.0;
      gradient.col(center + 1) += point_gradient / 6.0;
    }
  }

  void BsplineOptimizer::calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient)
  {

    cost = 0.0;

    int end_idx = q.cols() - order_;

    // def: f = |x*v|^2/a^2 + |x×v|^2/b^2
    double a2 = 25, b2 = 1;
    for (auto i = order_ - 1; i < end_idx + 1; ++i)
    {
      Eigen::Vector3d x = (q.col(i - 1) + 4 * q.col(i) + q.col(i + 1)) / 6.0 - ref_pts_[i - 1];
      Eigen::Vector3d v = (ref_pts_[i] - ref_pts_[i - 2]).normalized();

      double xdotv = x.dot(v);
      Eigen::Vector3d xcrossv = x.cross(v);

      double f = pow((xdotv), 2) / a2 + pow(xcrossv.norm(), 2) / b2;
      cost += f;

      Eigen::Matrix3d m;
      m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
      Eigen::Vector3d df_dx = 2 * xdotv / a2 * v + 2 / b2 * m * xcrossv;

      gradient.col(i - 1) += df_dx / 6;
      gradient.col(i) += 4 * df_dx / 6;
      gradient.col(i + 1) += df_dx / 6;
    }
  }

  void BsplineOptimizer::calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                                            Eigen::MatrixXd &gradient, bool falg_use_jerk /* = true*/)
  {

    cost = 0.0;

    if (falg_use_jerk)
    {
      Eigen::Vector3d jerk, temp_j;

      for (int i = 0; i < q.cols() - 3; i++)
      {
        /* evaluate jerk */
        jerk = q.col(i + 3) - 3 * q.col(i + 2) + 3 * q.col(i + 1) - q.col(i);
        cost += jerk.squaredNorm();
        temp_j = 2.0 * jerk;
        /* jerk gradient */
        gradient.col(i + 0) += -temp_j;
        gradient.col(i + 1) += 3.0 * temp_j;
        gradient.col(i + 2) += -3.0 * temp_j;
        gradient.col(i + 3) += temp_j;
      }
    }
    else
    {
      Eigen::Vector3d acc, temp_acc;

      for (int i = 0; i < q.cols() - 2; i++)
      {
        /* evaluate acc */
        acc = q.col(i + 2) - 2 * q.col(i + 1) + q.col(i);
        cost += acc.squaredNorm();
        temp_acc = 2.0 * acc;
        /* acc gradient */
        gradient.col(i + 0) += temp_acc;
        gradient.col(i + 1) += -2.0 * temp_acc;
        gradient.col(i + 2) += temp_acc;
      }
    }
  }

  void BsplineOptimizer::calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                                             Eigen::MatrixXd &gradient)
  {

    //#define SECOND_DERIVATIVE_CONTINOUS

#ifdef SECOND_DERIVATIVE_CONTINOUS

    cost = 0.0;
    double demarcation = 1.0; // 1m/s, 1m/s/s
    double ar = 3 * demarcation, br = -3 * pow(demarcation, 2), cr = pow(demarcation, 3);
    double al = ar, bl = -br, cl = cr;

    /* abbreviation */
    double ts, ts_inv2, ts_inv3;
    ts = bspline_interval_;
    ts_inv2 = 1 / ts / ts;
    ts_inv3 = 1 / ts / ts / ts;

    /* velocity feasibility */
    for (int i = 0; i < q.cols() - 1; i++)
    {
      Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

      for (int j = 0; j < 3; j++)
      {
        if (vi(j) > max_vel_ + demarcation)
        {
          double diff = vi(j) - max_vel_;
          cost += (ar * diff * diff + br * diff + cr) * ts_inv3; // multiply ts_inv3 to make vel and acc has similar magnitude

          double grad = (2.0 * ar * diff + br) / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) > max_vel_)
        {
          double diff = vi(j) - max_vel_;
          cost += pow(diff, 3) * ts_inv3;
          ;

          double grad = 3 * diff * diff / ts * ts_inv3;
          ;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) < -(max_vel_ + demarcation))
        {
          double diff = vi(j) + max_vel_;
          cost += (al * diff * diff + bl * diff + cl) * ts_inv3;

          double grad = (2.0 * al * diff + bl) / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) < -max_vel_)
        {
          double diff = vi(j) + max_vel_;
          cost += -pow(diff, 3) * ts_inv3;

          double grad = -3 * diff * diff / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else
        {
          /* nothing happened */
        }
      }
    }

    /* acceleration feasibility */
    for (int i = 0; i < q.cols() - 2; i++)
    {
      Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

      for (int j = 0; j < 3; j++)
      {
        if (ai(j) > max_acc_ + demarcation)
        {
          double diff = ai(j) - max_acc_;
          cost += ar * diff * diff + br * diff + cr;

          double grad = (2.0 * ar * diff + br) * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) > max_acc_)
        {
          double diff = ai(j) - max_acc_;
          cost += pow(diff, 3);

          double grad = 3 * diff * diff * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) < -(max_acc_ + demarcation))
        {
          double diff = ai(j) + max_acc_;
          cost += al * diff * diff + bl * diff + cl;

          double grad = (2.0 * al * diff + bl) * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) < -max_acc_)
        {
          double diff = ai(j) + max_acc_;
          cost += -pow(diff, 3);

          double grad = -3 * diff * diff * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else
        {
          /* nothing happened */
        }
      }
    }

#else

    cost = 0.0;
    /* abbreviation */
    double ts, /*vm2, am2, */ ts_inv2;
    // vm2 = max_vel_ * max_vel_;
    // am2 = max_acc_ * max_acc_;

    ts = bspline_interval_;
    ts_inv2 = 1 / ts / ts;

    /* velocity feasibility */
    for (int i = 0; i < q.cols() - 1; i++)
    {
      Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

      //cout << "temp_v * vi=" ;
      for (int j = 0; j < 3; j++)
      {
        if (vi(j) > max_vel_)
        {
          // cout << "fuck VEL" << endl;
          // cout << vi(j) << endl;
          cost += pow(vi(j) - max_vel_, 2) * ts_inv2; // multiply ts_inv3 to make vel and acc has similar magnitude

          gradient(j, i + 0) += -2 * (vi(j) - max_vel_) / ts * ts_inv2;
          gradient(j, i + 1) += 2 * (vi(j) - max_vel_) / ts * ts_inv2;
        }
        else if (vi(j) < -max_vel_)
        {
          cost += pow(vi(j) + max_vel_, 2) * ts_inv2;

          gradient(j, i + 0) += -2 * (vi(j) + max_vel_) / ts * ts_inv2;
          gradient(j, i + 1) += 2 * (vi(j) + max_vel_) / ts * ts_inv2;
        }
        else
        {
          /* code */
        }
      }
    }

    /* acceleration feasibility */
    for (int i = 0; i < q.cols() - 2; i++)
    {
      Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

      //cout << "temp_a * ai=" ;
      for (int j = 0; j < 3; j++)
      {
        if (ai(j) > max_acc_)
        {
          // cout << "fuck ACC" << endl;
          // cout << ai(j) << endl;
          cost += pow(ai(j) - max_acc_, 2);

          gradient(j, i + 0) += 2 * (ai(j) - max_acc_) * ts_inv2;
          gradient(j, i + 1) += -4 * (ai(j) - max_acc_) * ts_inv2;
          gradient(j, i + 2) += 2 * (ai(j) - max_acc_) * ts_inv2;
        }
        else if (ai(j) < -max_acc_)
        {
          cost += pow(ai(j) + max_acc_, 2);

          gradient(j, i + 0) += 2 * (ai(j) + max_acc_) * ts_inv2;
          gradient(j, i + 1) += -4 * (ai(j) + max_acc_) * ts_inv2;
          gradient(j, i + 2) += 2 * (ai(j) + max_acc_) * ts_inv2;
        }
        else
        {
          /* code */
        }
      }
      //cout << endl;
    }

#endif
  }

  bool BsplineOptimizer::check_collision_and_rebound(void)
  {

    int end_idx = cps_.size - order_;

    /*** Check and segment the initial trajectory according to obstacles ***/
    int in_id, out_id;
    vector<std::pair<int, int>> segment_ids;
    bool flag_new_obs_valid = false;
    const int i_end = end_idx;
    for (int i = order_ - 1; i <= i_end; ++i)
    {

      bool occ = grid_map_->getInflateOccupancy(cps_.points.col(i), estimateControlPointYaw(cps_.points, i));

      /*** check if the new collision will be valid ***/
      if (occ)
      {
        for (size_t k = 0; k < cps_.direction[i].size(); ++k)
        {
          cout.precision(2);
          if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) < 1 * grid_map_->getResolution()) // current point is outside all the collision_points.
          {
            occ = false; // Not really takes effect, just for better hunman understanding.
            break;
          }
        }
      }

      if (occ)
      {
        flag_new_obs_valid = true;

        int j;
        for (j = i - 1; j >= 0; --j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j), estimateControlPointYaw(cps_.points, j));
          if (!occ)
          {
            in_id = j;
            break;
          }
        }
        if (j < 0) // fail to get the obs free point
        {
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "The robot is inside an obstacle");
          clearAStarResultOnFailure();
          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }

        for (j = i + 1; j < cps_.size; ++j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j), estimateControlPointYaw(cps_.points, j));

          if (!occ)
          {
            out_id = j;
            break;
          }
        }
        if (j >= cps_.size) // fail to get the obs free point
        {
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                      "Trajectory terminal point is in an obstacle; skip this plan");

          force_stop_type_ = STOP_FOR_ERROR;
          clearAStarResultOnFailure();
          return false;
        }

        i = j + 1;

        segment_ids.push_back(std::pair<int, int>(in_id, out_id));
      }
    }

    if (flag_new_obs_valid)
    {
      vector<vector<Eigen::Vector3d>> a_star_paths;
      std::vector<AStarSearchIntervalMetadata> search_metadata;
      const int supported_begin = order_ - 1;
      const int supported_end = end_idx;
      const int supported_span = supported_end - supported_begin;
      if (supported_span <= 0)
      {
        clearAStarResultOnFailure();
        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }
      std::vector<CollisionSearchSegment> rebound_search_segments;
      if (!buildCollisionSearchSegments(segment_ids, supported_begin,
                                        supported_end,
                                        rebound_search_segments))
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Cannot bind rebound collisions to forced safe anchors");
        clearAStarResultOnFailure();
        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }
      segment_ids.clear();
      segment_ids.reserve(rebound_search_segments.size());
      for (const auto &segment : rebound_search_segments)
        segment_ids.emplace_back(segment.first_control_index,
                                 segment.last_control_index);
      search_metadata.reserve(rebound_search_segments.size());
      if (!a_star_)
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "A-star is not configured for rebound collision handling");
        clearAStarResultOnFailure();
        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }
      for (size_t i = 0; i < rebound_search_segments.size(); ++i)
      {
        /*** a star search ***/
        Eigen::Vector3d in;
        Eigen::Vector3d out;
        if (!collisionSearchEndpoints(rebound_search_segments[i],
                                      cps_.points, in, out))
        {
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                       "Rebound collision has invalid forced search endpoints");
          clearAStarResultOnFailure();
          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }
        const double map_resolution = grid_map_->getResolution();
        const double a_star_search_resolution =
            std::max(map_resolution, a_star_search_resolution_);
        ASTAR_RET ret =
            a_star_->AstarSearch(a_star_search_resolution, in, out);
        if (ret == ASTAR_RET::SUCCESS)
        {
          vector<Eigen::Vector3d> path = a_star_->getPath();
          if (!validateAndPinAStarPath(path, in, out,
                                      a_star_search_resolution))
          {
            RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                         "A-star path endpoints do not match the requested rebound anchors");
            clearAStarResultOnFailure();
            force_stop_type_ = STOP_FOR_ERROR;
            return false;
          }
          const Eigen::Vector3d actual_entry = path.front();
          const Eigen::Vector3d actual_exit = path.back();
          a_star_paths.push_back(path);
          search_metadata.push_back({
              rebound_search_segments[i].begin_normalized,
              rebound_search_segments[i].end_normalized,
              rebound_search_segments[i].has_forced_anchors,
              actual_entry,
              actual_exit});
        }
        else
        {
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                       "A-star failed during rebound collision handling");
          clearAStarResultOnFailure();
          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }
      }

      /*** Assign parameters to each segment ***/
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        if (i >= a_star_paths.size() || a_star_paths[i].size() < 2)
        {
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                       "Missing A-star path while assigning rebound directions");
          clearAStarResultOnFailure();
          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }

        // step 1
        for (int j = segment_ids[i].first; j <= segment_ids[i].second; ++j)
          cps_.flag_temp[j] = false;

        // step 2
        int got_intersection_id = -1;
        for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
        {
          Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)), intersection_point;
          int Astar_id = a_star_paths[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
          double val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law), last_val = val;
          while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size())
          {
            last_Astar_id = Astar_id;

            if (val >= 0)
              --Astar_id;
            else
              ++Astar_id;

            if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
              break;

            val = (a_star_paths[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

            // cout << val << endl;

            if (val * last_val <= 0 && (abs(val) > 0 || abs(last_val) > 0)) // val = last_val = 0.0 is not allowed
            {
              const double denom = ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
              if (std::abs(denom) < 1e-8)
                break;

              intersection_point =
                  a_star_paths[i][Astar_id] +
                  ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
                   (ctrl_pts_law.dot(cps_.points.col(j) - a_star_paths[i][Astar_id]) / denom) // = t
                  );

              got_intersection_id = j;
              break;
            }
          }

          if (got_intersection_id >= 0)
          {
            cps_.flag_temp[j] = true;
            double length = (intersection_point - cps_.points.col(j)).norm();
            if (length > 1e-5)
            {
              for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
              {
                Eigen::Vector3d sample_pt = (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
                double sample_yaw = estimateControlPointYaw(cps_.points, j);
                bool occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);

                if (occ || a < grid_map_->getResolution())
                {
                  if (occ)
                    a += grid_map_->getResolution();
                  cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
                  cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
                  break;
                }
              }
            }
            else
            {
              got_intersection_id = -1;
            }
          }
        }

        //step 3
        if (got_intersection_id >= 0)
        {
          for (int j = got_intersection_id + 1; j <= segment_ids[i].second; ++j)
            if (!cps_.flag_temp[j])
            {
              cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
              cps_.direction[j].push_back(cps_.direction[j - 1].back());
            }

          for (int j = got_intersection_id - 1; j >= segment_ids[i].first; --j)
            if (!cps_.flag_temp[j])
            {
              cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
              cps_.direction[j].push_back(cps_.direction[j + 1].back());
            }
        }
        else
        {
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                       "Failed to generate rebound direction during optimization");
          clearAStarResultOnFailure();
          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }
      }

      refreshReboundOptimizationMask();
      recordSuccessfulAStarResult(a_star_paths, search_metadata);
      force_stop_type_ = STOP_FOR_REBOUND;
      return true;
    }

    return false;
  }

  bool BsplineOptimizer::isTrajectoryCollisionFree(
      UniformBspline &trajectory, double *first_collision_time) const
  {
    if (first_collision_time != nullptr)
      *first_collision_time = std::numeric_limits<double>::quiet_NaN();
    if (!grid_map_)
      return false;

    double start_time, end_time;
    if (!trajectory.getTimeSpan(start_time, end_time) ||
        !std::isfinite(start_time) || !std::isfinite(end_time) ||
        end_time < start_time)
    {
      return false;
    }

    const double duration = end_time - start_time;
    const double map_resolution = grid_map_->getResolution();
    if (!std::isfinite(map_resolution) || map_resolution <= 1e-9 ||
        !std::isfinite(bspline_interval_) || bspline_interval_ <= 1e-9)
    {
      return false;
    }

    const Eigen::MatrixXd control_points = trajectory.getControlPoint();
    if (control_points.rows() != 3 || control_points.cols() < 2 ||
        !control_points.allFinite())
    {
      return false;
    }

    double max_control_edge = 0.0;
    for (int index = 0; index + 1 < control_points.cols(); ++index)
    {
      max_control_edge = std::max(
          max_control_edge,
          (control_points.col(index + 1) - control_points.col(index)).norm());
    }

    // For a uniform B-spline, max_control_edge / interval bounds curve
    // speed. This remains valid when the endpoints coincide, unlike a
    // start-to-end chord estimate.
    constexpr std::size_t MAX_COLLISION_CHECK_SAMPLES = 1000000;
    const double motion_bound = duration * max_control_edge / bspline_interval_;
    const double required_samples = std::ceil(motion_bound / (0.5 * map_resolution));
    if (!std::isfinite(required_samples) ||
        required_samples > static_cast<double>(MAX_COLLISION_CHECK_SAMPLES))
    {
      return false;
    }
    const std::size_t sample_count =
        std::max<std::size_t>(1, static_cast<std::size_t>(required_samples));
    const double sample_time = duration / static_cast<double>(sample_count);
    double last_yaw = 0.0;

    for (std::size_t sample_index = 0; sample_index <= sample_count; ++sample_index)
    {
      const double ratio = static_cast<double>(sample_index) / sample_count;
      const double time = start_time + ratio * duration;
      const Eigen::Vector3d position = trajectory.evaluateDeBoorT(time);
      if (!position.allFinite())
        return false;

      Eigen::Vector3d tangent_from = position;
      Eigen::Vector3d tangent_to = position;
      if (sample_index < sample_count)
      {
        tangent_to = trajectory.evaluateDeBoorT(std::min(time + sample_time, end_time));
      }
      else if (sample_index > 0)
      {
        tangent_from = trajectory.evaluateDeBoorT(std::max(time - sample_time, start_time));
      }
      if (!tangent_from.allFinite() || !tangent_to.allFinite())
        return false;
      if ((tangent_to - tangent_from).head<2>().squaredNorm() > 1e-10)
        last_yaw = estimateSegmentYaw(tangent_from, tangent_to);

      if (grid_map_->getInflateOccupancy(position, last_yaw))
      {
        if (first_collision_time != nullptr)
          *first_collision_time = time;
        return false;
      }
    }

    return true;
  }

  bool BsplineOptimizer::BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts)
  {
    setBsplineInterval(ts);

    bool flag_success = rebound_optimize();

    optimal_points = cps_.points;

    if (!flag_success)
      clearAStarResultOnFailure();

    return flag_success;
  }

  bool BsplineOptimizer::BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points)
  {

    setControlPoints(init_points);
    setBsplineInterval(ts);

    bool flag_success = refine_optimize();

    optimal_points = cps_.points;

    return flag_success;
  }

  bool BsplineOptimizer::rebound_optimize()
  {
    iter_num_ = 0;
    int start_id = order_;
    int end_id = this->cps_.size - order_;
    variable_num_ = 3 * (end_id - start_id);
    double final_cost;

    auto t0 = std::chrono::steady_clock::now();
    auto t1 = t0;
    auto t2 = t0;
    int restart_nums = 0, rebound_times = 0;
    ;
    bool flag_force_return, flag_occ, success;
    new_lambda2_ = lambda2_;
    constexpr int MAX_RESART_NUMS_SET = 3;
    do
    {
      /* ---------- prepare ---------- */
      min_cost_ = std::numeric_limits<double>::max();
      iter_num_ = 0;
      flag_force_return = false;
      flag_occ = false;
      success = false;

      double q[variable_num_];
      memcpy(q, cps_.points.data() + 3 * start_id, variable_num_ * sizeof(q[0]));

      lbfgs::lbfgs_parameter_t lbfgs_params;
      lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
      lbfgs_params.mem_size = 16;
      lbfgs_params.max_iterations = 200;
      lbfgs_params.g_epsilon = 0.01;

      /* ---------- optimize ---------- */
      t1 = std::chrono::steady_clock::now();
      int result = lbfgs::lbfgs_optimize(variable_num_, q, &final_cost, BsplineOptimizer::costFunctionRebound, NULL, BsplineOptimizer::earlyExit, this, &lbfgs_params);
      t2 = std::chrono::steady_clock::now();
      double time_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
      double total_time_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();

      /* ---------- success temporary, check collision again ---------- */
      if (result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP)
      {
        //ROS_WARN("Solver error in planning!, return = %s", lbfgs::lbfgs_strerror(result));
        flag_force_return = false;

        UniformBspline traj = UniformBspline(cps_.points, 3, bspline_interval_);
        double first_collision_time;
        flag_occ = !isTrajectoryCollisionFree(traj, &first_collision_time);
        if (flag_occ && std::isfinite(first_collision_time))
        {
          if (first_collision_time <= bspline_interval_) // First 3 control points in obstacles!
          {
            cout << cps_.points.col(1).transpose() << "\n"
                 << cps_.points.col(2).transpose() << "\n"
                 << cps_.points.col(3).transpose() << "\n"
                 << cps_.points.col(4).transpose() << endl;
            RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                        "First three control points are in obstacles; t=%f",
                        first_collision_time);
            return false;
          }
        }

        if (!flag_occ)
        {
          printf("\033[32miter(+1)=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms, total_time_ms, final_cost);
          success = true;
        }
        else // restart
        {
          restart_nums++;
          initControlPoints(cps_.points, false);
          if (!lastAStarSearchSucceeded())
          {
            force_stop_type_ = STOP_FOR_ERROR;
            return false;
          }
          new_lambda2_ *= 2;

          printf("\033[32miter(+1)=%d,time(ms)=%5.3f,keep optimizing\n\033[0m", iter_num_, time_ms);
        }
      }
      else if (result == lbfgs::LBFGSERR_CANCELED)
      {
        flag_force_return = true;
        rebound_times++;
        cout << "iter=" << iter_num_ << ",time(ms)=" << time_ms << ",rebound." << endl;
      }
      else
      {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Solver error. Return=%d, %s; skip this plan", result, lbfgs::lbfgs_strerror(result));
        // while (ros::ok());
      }

    } while ((flag_occ && restart_nums < MAX_RESART_NUMS_SET) ||
             (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

    restoreFrozenReboundControlPoints();
    return success;
  }

  bool BsplineOptimizer::refine_optimize()
  {
    iter_num_ = 0;
    int start_id = order_;
    int end_id = this->cps_.points.cols() - order_;
    variable_num_ = 3 * (end_id - start_id);

    double q[variable_num_];
    double final_cost;

    memcpy(q, cps_.points.data() + 3 * start_id, variable_num_ * sizeof(q[0]));

    double origin_lambda4 = lambda4_;
    bool flag_safe = true;
    int iter_count = 0;
    do
    {
      lbfgs::lbfgs_parameter_t lbfgs_params;
      lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
      lbfgs_params.mem_size = 16;
      lbfgs_params.max_iterations = 200;
      lbfgs_params.g_epsilon = 0.001;

      int result = lbfgs::lbfgs_optimize(variable_num_, q, &final_cost, BsplineOptimizer::costFunctionRefine, NULL, NULL, this, &lbfgs_params);
      if (result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP)
      {
        //pass
      }
      else
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                     "Solver error while refining: return=%d, %s", result, lbfgs::lbfgs_strerror(result));
      }

      UniformBspline traj = UniformBspline(cps_.points, 3, bspline_interval_);
      flag_safe = isTrajectoryCollisionFree(traj);

      if (!flag_safe)
        lambda4_ *= 2;

      iter_count++;
    } while (!flag_safe && iter_count <= 0);

    lambda4_ = origin_lambda4;

    //cout << "iter_num_=" << iter_num_ << endl;

    return flag_safe;
  }

  void BsplineOptimizer::combineCostRebound(const double *x, double *grad, double &f_combine, const int n)
  {

    applyReboundVariables(x, n);

    /* ---------- evaluate cost and gradient ---------- */
    double f_smoothness, f_distance, f_feasibility, f_reference;

    Eigen::MatrixXd g_smoothness = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_distance = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_feasibility = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_reference = Eigen::MatrixXd::Zero(3, cps_.size);

    calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
    calcDistanceCostRebound(cps_.points, f_distance, g_distance, iter_num_, f_smoothness);
    calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);
    calcOrderedReferenceCost(cps_.points, f_reference, g_reference);

    f_combine = lambda1_ * f_smoothness + new_lambda2_ * f_distance +
                lambda3_ * f_feasibility + lambda_reference_path_ * f_reference;
    //printf("origin %f %f %f %f\n", f_smoothness, f_distance, f_feasibility, f_combine);

    Eigen::MatrixXd grad_3D = lambda1_ * g_smoothness + new_lambda2_ * g_distance +
                              lambda3_ * g_feasibility +
                              lambda_reference_path_ * g_reference;
    grad_3D.row(2).setZero();
    zeroFrozenReboundGradients(grad_3D);
    memcpy(grad, grad_3D.data() + 3 * order_, n * sizeof(grad[0]));
  }

  void BsplineOptimizer::combineCostRefine(const double *x, double *grad, double &f_combine, const int n)
  {

    memcpy(cps_.points.data() + 3 * order_, x, n * sizeof(x[0]));

    /* ---------- evaluate cost and gradient ---------- */
    double f_smoothness, f_fitness, f_feasibility;

    Eigen::MatrixXd g_smoothness = Eigen::MatrixXd::Zero(3, cps_.points.cols());
    Eigen::MatrixXd g_fitness = Eigen::MatrixXd::Zero(3, cps_.points.cols());
    Eigen::MatrixXd g_feasibility = Eigen::MatrixXd::Zero(3, cps_.points.cols());

    //time_satrt = ros::Time::now();

    calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
    calcFitnessCost(cps_.points, f_fitness, g_fitness);
    calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

    /* ---------- convert to solver format...---------- */
    f_combine = lambda1_ * f_smoothness + lambda4_ * f_fitness + lambda3_ * f_feasibility;
    // printf("origin %f %f %f %f\n", f_smoothness, f_fitness, f_feasibility, f_combine);

    Eigen::MatrixXd grad_3D = lambda1_ * g_smoothness + lambda4_ * g_fitness +
                              lambda3_ * g_feasibility;
    grad_3D.row(2).setZero();
    memcpy(grad, grad_3D.data() + 3 * order_, n * sizeof(grad[0]));
  }

} // namespace codegroup_scanplanner
