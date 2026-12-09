#include "GraphLayout.h"

#include "common/graph_def.h"
#include "directed/cross_minimization.h"
#include "directed/feedback_arcs.h"
#include "directed/layer_assignment.h"
#include "directed/vertex_positioning.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

namespace rigkit {
namespace graph {
namespace {

using ::graph_layout::CrossMinimization;
using ::graph_layout::CrossMinimizationMethod;
using ::graph_layout::FeedbackArcsFinder;
using ::graph_layout::FeedbackArcsMethod;
using ::graph_layout::GraphComponentSplitter;
using ::graph_layout::LayerAssignment;
using ::graph_layout::LayerAssignmentMethod;
using ::graph_layout::SPDirectedGraph;
using ::graph_layout::SPLayering;
using ::graph_layout::SPVirtualEdge;
using ::graph_layout::VertexPositioning;
using ::graph_layout::VertexPositioningMethod;

/// Intersect the ray from `box.center()` toward `towards` with the box perimeter.
glm::vec2 clipToBoxBorder(const PlacedNode& box, const glm::vec2& towards) {
	const glm::vec2 c = box.center();
	const glm::vec2 d = towards - c;
	const float hw = std::max(box.width * 0.5f, 0.5f);
	const float hh = std::max(box.height * 0.5f, 0.5f);
	if (std::fabs(d.x) < 1e-4f && std::fabs(d.y) < 1e-4f) {
		return c;
	}
	const float tx = (std::fabs(d.x) > 1e-5f) ? (hw / std::fabs(d.x)) : 1e9f;
	const float ty = (std::fabs(d.y) > 1e-5f) ? (hh / std::fabs(d.y)) : 1e9f;
	const float t = std::min(tx, ty);
	return c + d * t;
}

/// Remove nearly-collinear intermediate polyline vertices to keep paths crisp.
void simplifyPolyline(std::vector<glm::vec2>& pts) {
	if (pts.size() <= 2) {
		return;
	}
	std::vector<glm::vec2> out;
	out.reserve(pts.size());
	out.push_back(pts.front());
	for (size_t i = 1; i + 1 < pts.size(); ++i) {
		const glm::vec2 a = out.back();
		const glm::vec2 b = pts[i];
		const glm::vec2 c = pts[i + 1];
		const glm::vec2 ab = b - a;
		const glm::vec2 bc = c - b;
		const float abLen = std::hypot(ab.x, ab.y);
		const float bcLen = std::hypot(bc.x, bc.y);
		if (abLen < 1e-3f || bcLen < 1e-3f) {
			continue;
		}
		const float cross = std::fabs(ab.x * bc.y - ab.y * bc.x);
		if (cross / (abLen * bcLen) > 0.015f) {
			out.push_back(b);
		}
	}
	out.push_back(pts.back());
	pts = std::move(out);
}

struct ComponentLayout {
	int componentIndex = 0;
	std::vector<int> origNodes;
	std::vector<PlacedNode> nodes; // local coords starting at (0, 0)
	std::vector<int> edgeIndices;  // indices into result.edges
	std::vector<std::vector<glm::vec2>> rawBends;
	float width = 0.f;
	float height = 0.f;
};

} // namespace

GraphLayoutResult layoutDag(const GraphLayoutInput& input, const LayoutOptions& options) {
	GraphLayoutResult result;
	const size_t n = input.nodes.size();
	if (n == 0) {
		return result;
	}

	result.nodes.resize(n);
	for (size_t i = 0; i < n; ++i) {
		result.nodes[i].width = std::max(input.nodes[i].width, 1.f);
		result.nodes[i].height = std::max(input.nodes[i].height, 1.f);
	}

	const bool horizontal =
		options.direction == Direction::LeftToRight || options.direction == Direction::RightToLeft;
	const bool flipRank =
		options.direction == Direction::BottomToTop || options.direction == Direction::RightToLeft;

	const float nodeSpacing = std::max(options.nodeSpacing, 0.f);
	const float rankSpacing = std::max(options.rankSpacing, 0.f);
	const float compSpacing = std::max(options.componentSpacing, 0.f);
	const float virtSize = std::max(options.virtualNodeSize, 0.5f);

	// Build SPDirectedGraph; filter invalid edges and record valid ones with matching ids.
	SPDirectedGraph graph(n);
	struct ValidEdge {
		int origEdgeIdx = 0;
		int u = 0;
		int v = 0;
		bool selfLoop = false;
	};
	std::vector<ValidEdge> validEdges;
	validEdges.reserve(input.edges.size());
	result.edges.reserve(input.edges.size());

	for (size_t i = 0; i < input.edges.size(); ++i) {
		const auto& e = input.edges[i];
		if (e.from < 0 || e.to < 0 || static_cast<size_t>(e.from) >= n ||
			static_cast<size_t>(e.to) >= n) {
			continue;
		}
		const int edgeId = static_cast<int>(result.edges.size());
		RoutedEdge re;
		re.from = e.from;
		re.to = e.to;
		result.edges.push_back(std::move(re));
		const bool selfLoop = (e.from == e.to);
		validEdges.push_back({edgeId, e.from, e.to, selfLoop});
		if (!selfLoop) {
			graph.addEdge({edgeId, e.from, e.to});
		}
	}

	// Break cycles so layering always succeeds.
	FeedbackArcsFinder feedbackFinder(FeedbackArcsMethod::EADES_93);
	const auto feedbackArcs = feedbackFinder.findFeedbackArcs(graph);
	graph.reverseEdges(feedbackArcs);
	for (const int revId : feedbackArcs) {
		if (revId >= 0 && static_cast<size_t>(revId) < result.edges.size()) {
			result.edges[static_cast<size_t>(revId)].reversed = true;
		}
	}

	GraphComponentSplitter splitter;
	auto& subGraphs = splitter.splitGraph(graph);

	LayerAssignment layerAssignment(LayerAssignmentMethod::GANSNER_93);
	CrossMinimization crossMin(CrossMinimizationMethod::BARYCENTER);

	// Map original edge id -> component index & bend points (in component-local coords).
	std::vector<ComponentLayout> components;
	components.reserve(subGraphs.size());

	for (int g = 0; g < static_cast<int>(subGraphs.size()); ++g) {
		auto& subGraph = subGraphs[static_cast<size_t>(g)];
		const int subN = static_cast<int>(subGraph.numVertices());
		if (subN == 0) {
			continue;
		}

		ComponentLayout comp;
		comp.componentIndex = g;
		comp.origNodes.resize(static_cast<size_t>(subN));
		comp.nodes.resize(static_cast<size_t>(subN));
		for (int u = 0; u < subN; ++u) {
			const int orig = splitter.originalVertexId(g, u);
			comp.origNodes[static_cast<size_t>(u)] = orig;
			comp.nodes[static_cast<size_t>(u)] = result.nodes[static_cast<size_t>(orig)];
			comp.nodes[static_cast<size_t>(u)].component = g;
		}

		// Record which original edges belong to this component before reduceNumCross mutates edges.
		for (const auto& edge : subGraph.edges()) {
			comp.edgeIndices.push_back(edge.id);
		}

		auto ranks = layerAssignment.rankVertices(subGraph);
		auto [layering, virtualEdges] = crossMin.reduceNumCross(subGraph, ranks);

		const int totalV = static_cast<int>(subGraph.numVertices());
		std::vector<double> inLayerSizes(static_cast<size_t>(totalV), virtSize);
		for (int u = 0; u < subN; ++u) {
			const auto& box = comp.nodes[static_cast<size_t>(u)];
			inLayerSizes[static_cast<size_t>(u)] =
				static_cast<double>(horizontal ? box.height : box.width);
		}

		VertexPositioning vp(VertexPositioningMethod::BRANDES_KOPF);
		vp.setVertexMargin(static_cast<double>(nodeSpacing));
		vp.setLayerMargin(static_cast<double>(rankSpacing));
		vp.setVertexSizes(std::move(inLayerSizes));

		auto [subXs, unusedYs] = vp.assignCoordinates(subGraph, layering);
		(void)unusedYs;

		// Enforce strict non-overlap within each layer after Brandes-Kopf median blend.
		const int numLayers = static_cast<int>(layering.orders.size());
		for (int l = 0; l < numLayers; ++l) {
			const auto& order = layering.orders[static_cast<size_t>(l)];
			for (size_t idx = 1; idx < order.size(); ++idx) {
				const int prev = order[idx - 1];
				const int curr = order[idx];
				const double prevSize =
					(prev < subN)
						? static_cast<double>(horizontal
												  ? comp.nodes[static_cast<size_t>(prev)].height
												  : comp.nodes[static_cast<size_t>(prev)].width)
						: static_cast<double>(virtSize);
				const double currSize =
					(curr < subN)
						? static_cast<double>(horizontal
												  ? comp.nodes[static_cast<size_t>(curr)].height
												  : comp.nodes[static_cast<size_t>(curr)].width)
						: static_cast<double>(virtSize);
				const double minCenter =
					subXs[static_cast<size_t>(prev)] + (prevSize + currSize) * 0.5 + nodeSpacing;
				if (subXs[static_cast<size_t>(curr)] < minCenter) {
					subXs[static_cast<size_t>(curr)] = minCenter;
				}
			}
		}

		// Compute exact layer center coordinates along the rank axis using real box depths.
		std::vector<double> layerDepth(static_cast<size_t>(numLayers), virtSize);
		for (int l = 0; l < numLayers; ++l) {
			double maxD = virtSize;
			for (const int u : layering.orders[static_cast<size_t>(l)]) {
				if (u < subN) {
					const auto& box = comp.nodes[static_cast<size_t>(u)];
					maxD = std::max(maxD, static_cast<double>(horizontal ? box.width : box.height));
				}
			}
			layerDepth[static_cast<size_t>(l)] = maxD;
		}

		std::vector<double> layerCenter(static_cast<size_t>(numLayers), 0.0);
		if (numLayers > 0) {
			layerCenter[0] = layerDepth[0] * 0.5;
			for (int l = 1; l < numLayers; ++l) {
				layerCenter[static_cast<size_t>(l)] =
					layerCenter[static_cast<size_t>(l - 1)] +
					(layerDepth[static_cast<size_t>(l - 1)] + layerDepth[static_cast<size_t>(l)]) *
						0.5 +
					rankSpacing;
			}
		}

		std::vector<double> subYs(static_cast<size_t>(totalV), 0.0);
		for (int u = 0; u < totalV; ++u) {
			const int l = layering.idToLayer[u];
			subYs[static_cast<size_t>(u)] = layerCenter[static_cast<size_t>(l)];
		}

		if (flipRank && numLayers > 0) {
			const double maxRankExtent = layerCenter.back() + layerDepth.back() * 0.5;
			for (auto& y : subYs) {
				y = maxRankExtent - y;
			}
		}

		// Convert centers to component-local coordinates and normalize bounding box to (0, 0).
		float minX = std::numeric_limits<float>::max();
		float minY = std::numeric_limits<float>::max();
		float maxX = std::numeric_limits<float>::lowest();
		float maxY = std::numeric_limits<float>::lowest();

		auto vertexCenter = [&](int v) -> glm::vec2 {
			const float a = static_cast<float>(subXs[static_cast<size_t>(v)]);
			const float b = static_cast<float>(subYs[static_cast<size_t>(v)]);
			return horizontal ? glm::vec2{b, a} : glm::vec2{a, b};
		};

		for (int u = 0; u < subN; ++u) {
			const glm::vec2 c = vertexCenter(u);
			auto& box = comp.nodes[static_cast<size_t>(u)];
			box.x = c.x - box.width * 0.5f;
			box.y = c.y - box.height * 0.5f;
			box.rank = layering.idToLayer[u];
			const auto itPos = layering.positions[static_cast<size_t>(box.rank)].find(u);
			box.order = (itPos != layering.positions[static_cast<size_t>(box.rank)].end())
							? itPos->second
							: 0;
			minX = std::min(minX, box.x);
			minY = std::min(minY, box.y);
			maxX = std::max(maxX, box.x + box.width);
			maxY = std::max(maxY, box.y + box.height);
		}

		// Extract intermediate bend waypoints for virtual (multi-rank) edges.
		std::unordered_map<int, std::vector<glm::vec2>> bendsByEdgeId;
		for (const auto& ve : virtualEdges) {
			std::vector<glm::vec2> bends;
			bends.reserve(ve.virtualEdgeIds.size());
			for (size_t i = 0; i + 1 < ve.virtualEdgeIds.size(); ++i) {
				const auto& seg = subGraph.getEdge(ve.virtualEdgeIds[i]);
				const glm::vec2 pt = vertexCenter(seg.v);
				bends.push_back(pt);
				minX = std::min(minX, pt.x);
				minY = std::min(minY, pt.y);
				maxX = std::max(maxX, pt.x);
				maxY = std::max(maxY, pt.y);
			}
			const int edgeId = ve.originalEdge.id;
			if (edgeId >= 0 && static_cast<size_t>(edgeId) < result.edges.size() &&
				result.edges[static_cast<size_t>(edgeId)].reversed) {
				std::reverse(bends.begin(), bends.end());
			}
			bendsByEdgeId[edgeId] = std::move(bends);
		}

		// Shift component to (0, 0).
		for (auto& box : comp.nodes) {
			box.x -= minX;
			box.y -= minY;
		}
		comp.rawBends.resize(comp.edgeIndices.size());
		for (size_t i = 0; i < comp.edgeIndices.size(); ++i) {
			auto it = bendsByEdgeId.find(comp.edgeIndices[i]);
			if (it != bendsByEdgeId.end()) {
				for (auto& pt : it->second) {
					pt.x -= minX;
					pt.y -= minY;
				}
				comp.rawBends[i] = std::move(it->second);
			}
		}

		comp.width = std::max(0.f, maxX - minX);
		comp.height = std::max(0.f, maxY - minY);
		components.push_back(std::move(comp));
	}

	// Sort larger multi-node components before isolated singletons for cleaner visual grouping.
	std::stable_sort(components.begin(), components.end(),
					 [](const ComponentLayout& a, const ComponentLayout& b) {
						 if ((a.origNodes.size() > 1) != (b.origNodes.size() > 1)) {
							 return a.origNodes.size() > 1;
						 }
						 if (a.origNodes.size() != b.origNodes.size()) {
							 return a.origNodes.size() > b.origNodes.size();
						 }
						 return a.componentIndex < b.componentIndex;
					 });

	// Pack components left-to-right (with optional shelf wrapping when maxRowWidth > 0).
	float cursorX = 0.f;
	float cursorY = 0.f;
	float rowHeight = 0.f;
	float totalW = 0.f;
	float totalH = 0.f;

	std::unordered_map<int, std::vector<glm::vec2>> placedBends;

	for (size_t ci = 0; ci < components.size(); ++ci) {
		auto& comp = components[ci];
		if (options.maxRowWidth > 0.f && cursorX > 0.f &&
			cursorX + comp.width > options.maxRowWidth) {
			cursorX = 0.f;
			cursorY += rowHeight + compSpacing;
			rowHeight = 0.f;
		}
		const float ox = cursorX;
		const float oy = cursorY;

		for (size_t i = 0; i < comp.origNodes.size(); ++i) {
			const int orig = comp.origNodes[i];
			auto box = comp.nodes[i];
			box.x += ox;
			box.y += oy;
			box.component = static_cast<int>(ci);
			result.nodes[static_cast<size_t>(orig)] = box;
		}

		for (size_t i = 0; i < comp.edgeIndices.size(); ++i) {
			auto& bends = comp.rawBends[i];
			for (auto& pt : bends) {
				pt.x += ox;
				pt.y += oy;
			}
			if (!bends.empty()) {
				placedBends[comp.edgeIndices[i]] = std::move(bends);
			}
		}

		totalW = std::max(totalW, ox + comp.width);
		totalH = std::max(totalH, oy + comp.height);
		cursorX += comp.width + compSpacing;
		rowHeight = std::max(rowHeight, comp.height);
	}

	// Build final border-clipped polylines for every edge.
	for (const auto& ve : validEdges) {
		auto& outEdge = result.edges[static_cast<size_t>(ve.origEdgeIdx)];
		const auto& src = result.nodes[static_cast<size_t>(ve.u)];
		const auto& dst = result.nodes[static_cast<size_t>(ve.v)];

		if (ve.selfLoop) {
			const float rx = src.x + src.width;
			const float cy = src.y + src.height * 0.5f;
			const float loop = std::max(6.f, nodeSpacing * 0.7f);
			outEdge.points = {{rx, cy - src.height * 0.25f},
							  {rx + loop, cy - src.height * 0.25f},
							  {rx + loop, cy + src.height * 0.25f},
							  {rx, cy + src.height * 0.25f}};
			totalW = std::max(totalW, rx + loop);
			continue;
		}

		std::vector<glm::vec2> pts;
		const auto itBends = placedBends.find(ve.origEdgeIdx);
		const bool hasBends = (itBends != placedBends.end() && !itBends->second.empty());

		const glm::vec2 firstTarget = hasBends ? itBends->second.front() : dst.center();
		const glm::vec2 lastSource = hasBends ? itBends->second.back() : src.center();

		pts.push_back(clipToBoxBorder(src, firstTarget));
		if (hasBends) {
			for (const auto& b : itBends->second) {
				pts.push_back(b);
			}
		}
		pts.push_back(clipToBoxBorder(dst, lastSource));
		simplifyPolyline(pts);
		outEdge.points = std::move(pts);
	}

	result.width = totalW;
	result.height = totalH;
	return result;
}

} // namespace graph
} // namespace rigkit
