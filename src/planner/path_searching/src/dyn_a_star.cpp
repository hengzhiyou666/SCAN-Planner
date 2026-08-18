#include "path_searching/dyn_a_star.h"
#include <algorithm>
#include <chrono>
#include <cmath>

using namespace std;
using namespace Eigen;

AStar::~AStar()
{
    releaseGridNodeMap();
}

void AStar::releaseGridNodeMap()
{
    if (GridNodeMap_ == nullptr)
        return;

    for (int i = 0; i < POOL_SIZE_(0); ++i)
    {
        for (int j = 0; j < POOL_SIZE_(1); ++j)
        {
            for (int k = 0; k < POOL_SIZE_(2); ++k)
                delete GridNodeMap_[i][j][k];
            delete[] GridNodeMap_[i][j];
        }
        delete[] GridNodeMap_[i];
    }
    delete[] GridNodeMap_;
    GridNodeMap_ = nullptr;
    CENTER_IDX_.setZero();
    POOL_SIZE_.setZero();
}

void AStar::initGridMap(class4_GridMap3D::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    releaseGridNodeMap();
    grid_map_ = occ_map;

    if ((pool_size.array() < 3).any())
    {
        RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
                     "Invalid A-star node-pool size: %d %d %d",
                     pool_size(0), pool_size(1), pool_size(2));
        return;
    }

    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;

    GridNodeMap_ = new GridNodePtr **[POOL_SIZE_(0)];
    for (int i = 0; i < POOL_SIZE_(0); i++)
    {
        GridNodeMap_[i] = new GridNodePtr *[POOL_SIZE_(1)];
        for (int j = 0; j < POOL_SIZE_(1); j++)
        {
            GridNodeMap_[i][j] = new GridNodePtr[POOL_SIZE_(2)];
            for (int k = 0; k < POOL_SIZE_(2); k++)
            {
                GridNodeMap_[i][j][k] = new GridNode;
            }
        }
    }

}

void AStar::setVirtualCorridorObstacles(
    const std::vector<Eigen::Vector3d> &obstacles,
    const class4_GridMap3D::DirectCorridorParams &params)
{
    virtual_corridor_obstacles_.clear();
    virtual_corridor_obstacles_.reserve(obstacles.size());
    for (const auto &obstacle : obstacles)
    {
        if (obstacle.allFinite())
            virtual_corridor_obstacles_.push_back(obstacle);
    }
    virtual_corridor_params_ = params;
    use_virtual_corridor_obstacles_ = !virtual_corridor_obstacles_.empty();
}

void AStar::clearVirtualCorridorObstacles()
{
    virtual_corridor_obstacles_.clear();
    use_virtual_corridor_obstacles_ = false;
}

int AStar::checkOccupancy(const Eigen::Vector3d &pos, const double yaw) const
{
    if (!grid_map_ || !pos.allFinite() || !std::isfinite(yaw))
        return 1;

    const int inflated_occupancy = grid_map_->getInflateOccupancy(pos, yaw);
    if (inflated_occupancy != 0)
        return inflated_occupancy;

    if (unknown_is_obstacle_)
    {
        const auto state = grid_map_->queryRawVoxel(pos);
        if (state == class4_GridMap3D::RawVoxelState::UNKNOWN ||
            state == class4_GridMap3D::RawVoxelState::OUTSIDE ||
            state == class4_GridMap3D::RawVoxelState::OCCUPIED)
        {
            return 1;
        }
    }

    if (enforce_direct_corridor_)
    {
        // The final cubic B-spline may rotate continuously between the eight
        // discrete A-star headings.  A footprint that is clear only for the
        // current edge yaw therefore does not provide a safe smoothing tube.
        // Search with a yaw-independent horizontal disk and an explicit
        // planning-only centerline deviation margin.  Final trajectory checks
        // continue to use the original configured oriented corridor.
        double spatial_resolution = grid_map_->getResolution();
        if (std::isfinite(direct_corridor_params_.resolution) &&
            direct_corridor_params_.resolution > 0.0)
        {
            spatial_resolution =
                std::min(spatial_resolution, direct_corridor_params_.resolution);
        }
        // edgeIsSafe samples at no more than half this resolution. Any point
        // on the edge is therefore within one half of that sample spacing.
        // Include that distance independently of the optimizer-deviation
        // margin supplied by the manager.
        const double discretization_epsilon = 0.25 * spatial_resolution;
        bool envelope_clear = false;
        bool cache_hit = false;
        EnvelopePositionKey cache_key;
        if (cache_direct_corridor_envelope_)
        {
            constexpr double kPositionKeyScale = 1e9;
            cache_key = EnvelopePositionKey{
                static_cast<std::int64_t>(std::llround(pos.x() * kPositionKeyScale)),
                static_cast<std::int64_t>(std::llround(pos.y() * kPositionKeyScale)),
                static_cast<std::int64_t>(std::llround(pos.z() * kPositionKeyScale))};
            const auto cached = direct_corridor_envelope_cache_.find(cache_key);
            if (cached != direct_corridor_envelope_cache_.end())
            {
                envelope_clear = cached->second;
                cache_hit = true;
            }
        }
        if (!cache_hit)
        {
            const auto envelope = grid_map_->checkDirectCorridorSafetyEnvelope(
                pos, direct_corridor_params_, direct_corridor_clearance_margin_,
                discretization_epsilon);
            envelope_clear = envelope.valid && envelope.clear;
            if (cache_direct_corridor_envelope_)
                direct_corridor_envelope_cache_.emplace(cache_key, envelope_clear);
        }
        if (!envelope_clear)
            return 1;
    }

    if (!use_virtual_corridor_obstacles_)
        return 0;

    const Eigen::Vector3d forward(std::cos(yaw), std::sin(yaw), 0.0);
    const Eigen::Vector3d left(-std::sin(yaw), std::cos(yaw), 0.0);
    // Direct-corridor blocked samples are no farther apart than its sampling
    // resolution.  Each virtual obstacle therefore owns half a discrete
    // sampling cell in the longitudinal direction.  The previous 1.5-cell
    // dilation necessarily swallowed the immediately adjacent raw-safe entry
    // and exit samples and made A-star silently move those requested anchors.
    const double longitudinal_half_extent =
        0.5 * std::max(step_size_, virtual_corridor_params_.resolution);
    for (const auto &obstacle : virtual_corridor_obstacles_)
    {
        const Eigen::Vector3d relative = obstacle - pos;
        const double longitudinal = relative.dot(forward);
        const double lateral = relative.dot(left);
        if (std::abs(longitudinal) <= longitudinal_half_extent &&
            lateral <= virtual_corridor_params_.left_width + 1e-9 &&
            lateral >= -virtual_corridor_params_.right_width - 1e-9 &&
            relative.z() <= virtual_corridor_params_.up_height + 1e-9 &&
            relative.z() >= -virtual_corridor_params_.down_height - 1e-9)
        {
            return 1;
        }
    }
    return 0;
}

bool AStar::edgeIsSafe(const Eigen::Vector3d &from,
                       const Eigen::Vector3d &to,
                       const double yaw) const
{
    if (!grid_map_ || !from.allFinite() || !to.allFinite() ||
        !std::isfinite(yaw))
        return false;

    const Eigen::Vector3d delta = to - from;
    const double length = delta.norm();
    if (!std::isfinite(length))
        return false;

    double spatial_resolution = grid_map_->getResolution();
    if (enforce_direct_corridor_ &&
        std::isfinite(direct_corridor_params_.resolution) &&
        direct_corridor_params_.resolution > 0.0)
    {
        spatial_resolution =
            std::min(spatial_resolution, direct_corridor_params_.resolution);
    }
    if (!std::isfinite(spatial_resolution) || spatial_resolution <= 0.0)
        return false;

    // The full corridor validator samples every polyline segment, whereas the
    // old search checked only destination grid nodes.  A diagonal 0.05 m grid
    // edge is 0.0707 m long and can therefore cross a raw voxel that neither
    // endpoint observes.  Half-resolution sampling is conservative enough to
    // cover the same swept edge semantics while reusing the exact node test.
    const double maximum_sample_step = 0.5 * spatial_resolution;
    const std::size_t segment_count = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(length / maximum_sample_step)));
    for (std::size_t sample = 0; sample <= segment_count; ++sample)
    {
        const double ratio = static_cast<double>(sample) /
                             static_cast<double>(segment_count);
        if (checkOccupancy(from + ratio * delta, yaw) != 0)
            return false;
    }
    return true;
}

bool AStar::checkSearchEdgeSafety(const Eigen::Vector3d &from,
                                  const Eigen::Vector3d &to) const
{
    if (!from.allFinite() || !to.allFinite())
        return false;
    const Eigen::Vector3d delta = to - from;
    if (!delta.allFinite() || delta.norm() <= 1e-9)
        return false;
    const double yaw = std::atan2(delta.y(), delta.x());
    return edgeIsSafe(from, to, yaw);
}

bool AStar::checkSearchEndpointSafety(
    const double step_size,
    const Eigen::Vector3d &start_pt,
    const Eigen::Vector3d &end_pt,
    bool &start_safe,
    bool &end_safe)
{
    start_safe = false;
    end_safe = false;
    if (GridNodeMap_ == nullptr || !grid_map_ ||
        !std::isfinite(step_size) || step_size <= 0.0 ||
        !start_pt.allFinite() || !end_pt.allFinite())
        return false;

    Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.norm() < 1e-6)
        return false;

    step_size_ = step_size;
    inv_step_size_ = 1.0 / step_size_;
    center_ = 0.5 * (start_pt + end_pt);
    Eigen::Vector3i start_idx;
    Eigen::Vector3i end_idx;
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    const double path_yaw = std::atan2(start_to_end.y(), start_to_end.x());
    start_safe = checkOccupancy(Index2Coord(start_idx), path_yaw) == 0;
    end_safe = checkOccupancy(Index2Coord(end_idx), path_yaw) == 0;
    return true;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current)
{
    vector<GridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != NULL)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i &start_idx, Vector3i &end_idx)
{
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.norm() < 1e-6)
        return false;
    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    start_to_end.normalize();

    int occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("Start point is insdide an obstacle.");
        do
        {
            start_pt -= start_to_end * step_size_;
            if (!Coord2Index(start_pt, start_idx))
                return false;

            occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("path_searching"), "[Astar] Start point outside the map region.");
                return false;
            }
        } while (occ);
    }

    occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
    if (occ)
    {
        //ROS_WARN("End point is insdide an obstacle.");
        do
        {
            end_pt += start_to_end * step_size_;
            if (!Coord2Index(end_pt, end_idx))
                return false;

            occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("path_searching"), "[Astar] End point outside the map region.");
                return false;
            }
        } while (occ);
    }

    return true;
}

ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    const auto time_1 = std::chrono::steady_clock::now();
    gridPath_.clear();

    std::priority_queue<OpenSetEntry, std::vector<OpenSetEntry>, OpenSetEntryComparator> empty;
    openSet_.swap(empty);
    open_entry_sequence_ = 0;

    if (GridNodeMap_ == nullptr || !grid_map_ ||
        !std::isfinite(step_size) || step_size <= 0.0 ||
        !start_pt.allFinite() || !end_pt.allFinite())
    {
        RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
                     "Invalid A-star initialization, step size, or endpoint");
        return ASTAR_RET::INIT_ERR;
    }

    // The occupancy map is treated as immutable during one synchronous A-star
    // call. Cache only the yaw-independent envelope results for that lifetime;
    // never reuse them across searches, where mapping may have changed.
    direct_corridor_envelope_cache_.clear();
    cache_direct_corridor_envelope_ = enforce_direct_corridor_;
    struct EnvelopeCacheScope
    {
        bool &enabled;
        ~EnvelopeCacheScope() { enabled = false; }
    } envelope_cache_scope{cache_direct_corridor_envelope_};

    ++rounds_;

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2;

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
                     "Unable to handle the initial or end point, force return!");
        return ASTAR_RET::INIT_ERR;
    }

    const Eigen::Vector3d search_start = Index2Coord(start_idx);
    const Eigen::Vector3d search_end = Index2Coord(end_idx);
    const Eigen::Vector2d search_start_xy = search_start.head<2>();
    const Eigen::Vector2d search_xy_delta = search_end.head<2>() - search_start_xy;
    const double search_xy_len2 = search_xy_delta.squaredNorm();

    auto interpolateZIndexOnSearchPlane = [&](const int x_idx, const int y_idx) -> int {
        if (search_xy_len2 < 1e-8)
            return start_idx(2);

        Eigen::Vector3i sample_idx(x_idx, y_idx, start_idx(2));
        const Eigen::Vector2d sample_xy = Index2Coord(sample_idx).head<2>();
        double ratio = (sample_xy - search_start_xy).dot(search_xy_delta) / search_xy_len2;
        ratio = std::max(0.0, std::min(1.0, ratio));

        const double z = search_start(2) + ratio * (search_end(2) - search_start(2));
        return static_cast<int>(std::lround((z - center_(2)) * inv_step_size_)) + CENTER_IDX_(2);
    };

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    GridNodePtr startPtr = GridNodeMap_[start_idx(0)][start_idx(1)][start_idx(2)];
    GridNodePtr endPtr = GridNodeMap_[end_idx(0)][end_idx(1)][end_idx(2)];

    GridNodePtr neighborPtr = NULL;
    GridNodePtr current = NULL;

    endPtr->index = end_idx;

    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = GridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = NULL;
    openSet_.push(OpenSetEntry{startPtr->fScore, startPtr->gScore,
                               open_entry_sequence_++, startPtr});

    double tentative_gScore;

    int num_iter = 0;
    while (!openSet_.empty())
    {
        const auto loop_time = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(loop_time - time_1).count() >
            search_time_limit_seconds_)
        {
            RCLCPP_WARN(
                rclcpp::get_logger("path_searching"),
                "Failed in A-star path search: %.3f second time limit exceeded",
                search_time_limit_seconds_);
            return ASTAR_RET::SEARCH_ERR;
        }

        num_iter++;
        const OpenSetEntry open_entry = openSet_.top();
        openSet_.pop();
        current = open_entry.node;

        // A node may occur in the queue more than once.  Every entry stores an
        // immutable score snapshot, so old entries can be discarded safely
        // after a better route to the same node has been found.
        if (current == nullptr || current->rounds != rounds_ ||
            current->state != GridNode::OPENSET ||
            open_entry.g_score > current->gScore + 1e-12)
        {
            continue;
        }

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) == endPtr->index(2))
        {
            // ros::Time time_2 = ros::Time::now();
            // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
            // if((time_2 - time_1).toSec() > 0.1)
            //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
            gridPath_ = retrievePath(current);
            return ASTAR_RET::SUCCESS;
        }
        current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            {
                if (dx == 0 && dy == 0)
                    continue;

                Vector3i neighborIdx;
                neighborIdx(0) = (current->index)(0) + dx;
                neighborIdx(1) = (current->index)(1) + dy;
                neighborIdx(2) = interpolateZIndexOnSearchPlane(neighborIdx(0), neighborIdx(1));

                if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 || neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) - 1)
                {
                    continue;
                }

                neighborPtr = GridNodeMap_[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];
                neighborPtr->index = neighborIdx;

                const bool flag_explored = neighborPtr->rounds == rounds_;

                const double neighbor_yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));

                // A diagonal grid step must not pass through the corner formed
                // by either of its two cardinally adjacent cells.  The search
                // remains 2.5D: both side-cell heights are interpolated on the
                // same start-to-end search plane as the destination cell.
                if (dx != 0 && dy != 0)
                {
                    Vector3i side_x_idx(current->index(0) + dx,
                                        current->index(1), 0);
                    Vector3i side_y_idx(current->index(0),
                                        current->index(1) + dy, 0);
                    side_x_idx(2) = interpolateZIndexOnSearchPlane(side_x_idx(0), side_x_idx(1));
                    side_y_idx(2) = interpolateZIndexOnSearchPlane(side_y_idx(0), side_y_idx(1));

                    const auto inside_search_pool = [&](const Vector3i &idx) {
                        return idx(0) >= 1 && idx(0) < POOL_SIZE_(0) - 1 &&
                               idx(1) >= 1 && idx(1) < POOL_SIZE_(1) - 1 &&
                               idx(2) >= 1 && idx(2) < POOL_SIZE_(2) - 1;
                    };
                    if (!inside_search_pool(side_x_idx) || !inside_search_pool(side_y_idx) ||
                        checkOccupancy(Index2Coord(side_x_idx), neighbor_yaw) != 0 ||
                        checkOccupancy(Index2Coord(side_y_idx), neighbor_yaw) != 0)
                    {
                        continue;
                    }
                }

                if (!edgeIsSafe(Index2Coord(current->index),
                                Index2Coord(neighborPtr->index),
                                neighbor_yaw))
                {
                    continue;
                }

                const int dz = neighborIdx(2) - current->index(2);
                double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                tentative_gScore = current->gScore + static_cost;

                if (!flag_explored)
                {
                    //discover a new node
                    neighborPtr->rounds = rounds_;
                    neighborPtr->state = GridNode::OPENSET;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push(OpenSetEntry{neighborPtr->fScore, neighborPtr->gScore,
                                               open_entry_sequence_++, neighborPtr});
                }
                else if (tentative_gScore < neighborPtr->gScore)
                {
                    // Reopen a closed node when a lower-cost route is found.
                    // This also makes the search robust to the small heuristic
                    // tie breaker, which is not strictly consistent.
                    neighborPtr->state = GridNode::OPENSET;
                    neighborPtr->cameFrom = current;
                    neighborPtr->gScore = tentative_gScore;
                    neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                    openSet_.push(OpenSetEntry{neighborPtr->fScore, neighborPtr->gScore,
                                               open_entry_sequence_++, neighborPtr});
                }
            }
    }

    const auto time_2 = std::chrono::steady_clock::now();

    const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
    if (elapsed > 0.1)
        RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                    "A-star path search took %.3fs, iter=%d", elapsed, num_iter);

    return ASTAR_RET::SEARCH_ERR;
}

vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;

    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    reverse(path.begin(), path.end());
    return path;
}
