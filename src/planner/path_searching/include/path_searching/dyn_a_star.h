#ifndef _DYN_A_STAR_H_
#define _DYN_A_STAR_H_

#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <plan_env/grid_map.h>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>

constexpr double inf = 1 >> 20;
struct GridNode;
typedef GridNode *GridNodePtr;

enum ASTAR_RET
{
	SUCCESS,
	INIT_ERR,
	SEARCH_ERR
};

struct GridNode
{
	enum enum_state
	{
		OPENSET = 1,
		CLOSEDSET = 2,
		UNDEFINED = 3
	};

	int rounds{0}; // Distinguish every call
	enum enum_state state
	{
		UNDEFINED
	};
	Eigen::Vector3i index;

	double gScore{inf}, fScore{inf};
	GridNodePtr cameFrom{NULL};
};

class AStar
{
private:
	struct OpenSetEntry
	{
		double f_score{inf};
		double g_score{inf};
		std::uint64_t sequence{0};
		GridNodePtr node{nullptr};
	};

	struct OpenSetEntryComparator
	{
		bool operator()(const OpenSetEntry &lhs, const OpenSetEntry &rhs) const
		{
			if (lhs.f_score != rhs.f_score)
				return lhs.f_score > rhs.f_score;
			if (lhs.g_score != rhs.g_score)
				return lhs.g_score > rhs.g_score;
			return lhs.sequence > rhs.sequence;
		}
	};

	struct EnvelopePositionKey
	{
		std::int64_t x{0};
		std::int64_t y{0};
		std::int64_t z{0};

		bool operator==(const EnvelopePositionKey &other) const
		{
			return x == other.x && y == other.y && z == other.z;
		}
	};

	struct EnvelopePositionKeyHash
	{
		std::size_t operator()(const EnvelopePositionKey &key) const
		{
			std::size_t seed = std::hash<std::int64_t>{}(key.x);
			seed ^= std::hash<std::int64_t>{}(key.y) + 0x9e3779b9U +
					(seed << 6U) + (seed >> 2U);
			seed ^= std::hash<std::int64_t>{}(key.z) + 0x9e3779b9U +
					(seed << 6U) + (seed >> 2U);
			return seed;
		}
	};

	class4_GridMap3D::Ptr grid_map_;
	void releaseGridNodeMap();

	inline void coord2gridIndexFast(const double x, const double y, const double z, int &id_x, int &id_y, int &id_z);

	double getDiagHeu(GridNodePtr node1, GridNodePtr node2);
	double getManhHeu(GridNodePtr node1, GridNodePtr node2);
	double getEuclHeu(GridNodePtr node1, GridNodePtr node2);
	inline double getHeu(GridNodePtr node1, GridNodePtr node2);

	bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, Eigen::Vector3i &start_idx, Eigen::Vector3i &end_idx);

	inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i &index) const;
	inline bool Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const;

	//bool (*checkOccupancyPtr)( const Eigen::Vector3d &pos );

	int checkOccupancy(const Eigen::Vector3d &pos, const double yaw) const;
	bool edgeIsSafe(const Eigen::Vector3d &from,
		const Eigen::Vector3d &to,
		double yaw) const;

	std::vector<GridNodePtr> retrievePath(GridNodePtr current);

	double step_size_{0.0}, inv_step_size_{0.0};
	Eigen::Vector3d center_{Eigen::Vector3d::Zero()};
	Eigen::Vector3i CENTER_IDX_{Eigen::Vector3i::Zero()}, POOL_SIZE_{Eigen::Vector3i::Zero()};
	const double tie_breaker_ = 1.0 + 1.0 / 10000;

	std::vector<GridNodePtr> gridPath_;
	std::vector<Eigen::Vector3d> virtual_corridor_obstacles_;
	class4_GridMap3D::DirectCorridorParams virtual_corridor_params_;
	bool use_virtual_corridor_obstacles_{false};
	class4_GridMap3D::DirectCorridorParams direct_corridor_params_;
	bool enforce_direct_corridor_{false};
	double direct_corridor_clearance_margin_{0.0};
	double search_time_limit_seconds_{0.5};
	mutable bool cache_direct_corridor_envelope_{false};
	mutable std::unordered_map<EnvelopePositionKey, bool,
		EnvelopePositionKeyHash> direct_corridor_envelope_cache_;
	bool unknown_is_obstacle_{false};
	GridNodePtr ***GridNodeMap_{nullptr};
	std::priority_queue<OpenSetEntry, std::vector<OpenSetEntry>, OpenSetEntryComparator> openSet_;
	std::uint64_t open_entry_sequence_{0};

	int rounds_{0};

public:
	typedef std::shared_ptr<AStar> Ptr;

	AStar(){};
	~AStar();

	void initGridMap(class4_GridMap3D::Ptr occ_map, const Eigen::Vector3i pool_size);
	void setUnknownAsObstacle(bool enabled) { unknown_is_obstacle_ = enabled; }
	void setVirtualCorridorObstacles(
		const std::vector<Eigen::Vector3d> &obstacles,
		const class4_GridMap3D::DirectCorridorParams &params);
	void clearVirtualCorridorObstacles();
	void setDirectCorridorConstraint(
		const class4_GridMap3D::DirectCorridorParams &params)
	{
		const double default_margin =
			std::isfinite(params.resolution) && params.resolution > 0.0
				? params.resolution
				: 0.0;
		setDirectCorridorConstraint(params, default_margin);
	}
	void setDirectCorridorConstraint(
		const class4_GridMap3D::DirectCorridorParams &params,
		double centerline_deviation_margin)
	{
		direct_corridor_params_ = params;
		// params.enabled 只控制独立 raw 矩形走廊；任意 yaw 的双圆柱
		// inflate 包络必须始终保留，以覆盖后续 B 样条平滑和位置偏差。
		enforce_direct_corridor_ = true;
		direct_corridor_clearance_margin_ = centerline_deviation_margin;
	}
	void clearDirectCorridorConstraint()
	{
		enforce_direct_corridor_ = false;
		direct_corridor_clearance_margin_ = 0.0;
	}
	void setSearchTimeLimit(double seconds)
	{
		search_time_limit_seconds_ =
			std::isfinite(seconds) && seconds > 0.0 ? seconds : 0.5;
	}
	bool checkSearchEndpointSafety(
		const double step_size,
		const Eigen::Vector3d &start_pt,
		const Eigen::Vector3d &end_pt,
		bool &start_safe,
		bool &end_safe);
	/** Revalidates an arbitrary post-processed edge with current A-star semantics. */
	bool checkSearchEdgeSafety(
		const Eigen::Vector3d &from,
		const Eigen::Vector3d &to) const;
	ASTAR_RET AstarSearch(const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt);

	std::vector<Eigen::Vector3d> getPath();
};

inline double AStar::getHeu(GridNodePtr node1, GridNodePtr node2)
{
	return tie_breaker_ * getDiagHeu(node1, node2);
}

inline Eigen::Vector3d AStar::Index2Coord(const Eigen::Vector3i &index) const
{
	return ((index - CENTER_IDX_).cast<double>() * step_size_) + center_;
};

inline bool AStar::Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const
{
	// Quantize to the nearest search-grid cell symmetrically around center_.
	// A plain cast truncates negative values toward zero, which used to move a
	// negative endpoint by as much as one complete A-star step.
	for (int dimension = 0; dimension < 3; ++dimension)
	{
		const double grid_offset = (pt(dimension) - center_(dimension)) * inv_step_size_;
		idx(dimension) = static_cast<int>(std::lround(grid_offset)) + CENTER_IDX_(dimension);
	}

	if (idx(0) < 0 || idx(0) >= POOL_SIZE_(0) || idx(1) < 0 || idx(1) >= POOL_SIZE_(1) || idx(2) < 0 || idx(2) >= POOL_SIZE_(2))
	{
		RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
		             "Ran out of pool, index=%d %d %d", idx(0), idx(1), idx(2));
		return false;
	}

	return true;
};

#endif
