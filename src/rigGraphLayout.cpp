#include "rigGraphLayout.h"

#include "core/pack/PackRegistry.h"

#include <memory>
#include <spdlog/spdlog.h>

namespace rigkit {

rigGraphLayout::rigGraphLayout() : IPack("rigGraphLayout") {}

bool rigGraphLayout::init() {
	spdlog::info("[rigGraphLayout] init");
	return true;
}

void rigGraphLayout::setup() {
	spdlog::info("[rigGraphLayout] setup (Sugiyama DAG layout)");
}

} // namespace rigkit

namespace {
struct rigGraphLayoutRegistrar {
	rigGraphLayoutRegistrar() {
		rigkit::PackRegistry::instance().addFactory("rigGraphLayout", []() {
			return std::shared_ptr<rigkit::IPack>(std::make_shared<rigkit::rigGraphLayout>());
		});
	}
};
static rigGraphLayoutRegistrar rigGraphLayout_auto_reg;
} // namespace
