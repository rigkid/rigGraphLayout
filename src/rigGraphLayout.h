#pragma once

#include "core/pack/IPack.h"

namespace rigkit {

/**
 * @brief Sugiyama layered DAG layout pack (zero UI / GPU deps).
 * @details Pure layout functions live in `GraphLayout.h` (`rigkit::graph::layoutDag`).
 * Does not draw, emit PDF/SVG, or register ECS components.
 */
class rigGraphLayout : public IPack {
  public:
	rigGraphLayout();
	bool init() override;
	void setup() override;
};

} // namespace rigkit
