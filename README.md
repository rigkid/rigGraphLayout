# rigGraphLayout

Layered Sugiyama DAG layout over variable-sized rectangular nodes (`width`, `height`) with routed edge polylines. Zero UI, GPU, or PDF dependencies.

Vendors the MIT Sugiyama core from [CyberZHG/GraphLayout](https://github.com/CyberZHG/GraphLayout) under `third_party/graph_layout/` (cycle breaking via Eades '93, layer assignment via Gansner '93 network simplex, crossing minimization, and Brandes-Kopf coordinate assignment), without its SVG renderer.

## Usage

```cpp
#include "GraphLayout.h"

rigkit::graph::GraphLayoutInput in;
in.nodes = {{44.f, 10.f}, {44.f, 10.f}, {44.f, 10.f}};
in.edges = {{0, 1}, {0, 2}};

rigkit::graph::LayoutOptions opts;
opts.direction = rigkit::graph::Direction::TopToBottom;
opts.nodeSpacing = 6.f;
opts.rankSpacing = 12.f;

const auto out = rigkit::graph::layoutDag(in, opts);
// out.nodes[i] -> x, y (top-left), width, height, rank, order, component
// out.edges[e] -> points (polyline clipped to source/target box borders)
```

Works for pack dependency maps (`examples/example-packTree`), Relay story/frame diagrams, or auto-arranging `CNodeGraph` nodes.

## What it does not do

- Does not draw or emit PDF/SVG/ImGui — callers write the placed boxes and polylines into Rig POD (`CRectangle`, `CText`, `CPath`) or UI coordinates.
- Does not persist its own ECS components (pure layout solver over plain structs).

## Pi / rebuild cost

Pure C++20 (~7 small source files), no external fetch, compiles in seconds on Raspberry Pi arm64 and desktop.

[API/docs](https://rigkid.github.io/rigGraphLayout/)
