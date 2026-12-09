#pragma once

/**
 * @file
 * @brief Sugiyama layered DAG layout over variable-sized rectangular nodes.
 * @details Pure geometry output (top-left box coordinates + routed polyline points).
 * Does not draw, emit PDF/SVG, or depend on UI toolkits.
 */

#include <glm/vec2.hpp>
#include <vector>

namespace rigkit {
namespace graph {

/** @brief Primary flow axis for layered DAG ranks. */
enum class Direction {
	TopToBottom,
	BottomToTop,
	LeftToRight,
	RightToLeft,
};

/** @brief Input node footprint in caller units (e.g. mm or px). */
struct LayoutNode {
	float width = 40.f;
	float height = 12.f;
};

/** @brief Directed edge between 0-based node indices (`from` -> `to`). */
struct LayoutEdge {
	int from = 0;
	int to = 0;
};

/** @brief Input graph for @ref layoutDag. */
struct GraphLayoutInput {
	std::vector<LayoutNode> nodes;
	std::vector<LayoutEdge> edges;
};

/** @brief Spacing and packing parameters in the same units as node sizes. */
struct LayoutOptions {
	Direction direction = Direction::TopToBottom;
	float nodeSpacing = 8.f;	   ///< Minimum gap between adjacent nodes in the same layer.
	float rankSpacing = 14.f;	   ///< Minimum gap between adjacent layers.
	float componentSpacing = 14.f; ///< Gap between disconnected components.
	float virtualNodeSize = 3.f;   ///< Routing channel width for long-edge bend points.
	/// When > 0, disconnected components wrap into rows up to this width (0 = single row).
	float maxRowWidth = 0.f;
};

/** @brief Placed node rectangle (top-left origin, caller units). */
struct PlacedNode {
	float x = 0.f;
	float y = 0.f;
	float width = 0.f;
	float height = 0.f;
	int rank = 0;
	int order = 0;
	int component = 0;

	glm::vec2 center() const { return {x + width * 0.5f, y + height * 0.5f}; }
};

/** @brief Routed polyline for one input edge, clipped to source and target box borders. */
struct RoutedEdge {
	int from = 0;
	int to = 0;
	bool reversed = false; ///< True if cycle breaking reversed this edge during ranking.
	std::vector<glm::vec2> points;
};

/** @brief Full Sugiyama layout result normalized to start at `(0, 0)`. */
struct GraphLayoutResult {
	std::vector<PlacedNode> nodes;
	std::vector<RoutedEdge> edges;
	float width = 0.f;
	float height = 0.f;
};

/**
 * @brief Compute a layered Sugiyama layout for a directed graph.
 * @details Handles disconnected components, variable node sizes, multi-rank
 * edge bend points, and cycles (via Eades '93 feedback arc reversal).
 * Coordinates use a top-left `(0, 0)` bounding box in the caller's units.
 */
GraphLayoutResult layoutDag(const GraphLayoutInput& input, const LayoutOptions& options = {});

} // namespace graph
} // namespace rigkit
