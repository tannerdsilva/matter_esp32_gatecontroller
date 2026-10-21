#pragma once

#include <app/clusters/window-covering-server/window-covering-delegate.h>
#include <app/clusters/window-covering-server/window-covering-server.h>
#include <esp_err.h>

namespace chip {
namespace app {
namespace Clusters {
namespace WindowCovering {

/**
 * Concrete WindowCovering delegate.
 *
 * This is the single command path for the closure: the Matter cluster server
 * decodes UpOrOpen / DownOrClose / StopMotion / GoToLiftPercentage and calls
 * these methods, which drive the momentary motor relay.
 *
 * NOTE: the cluster server only forwards movement requests to the delegate when
 * the PositionAwareLift feature is enabled, so the cluster must be created with
 * Feature::kLift | Feature::kPositionAwareLift.
 */
class MyWindowCoveringManager: public Delegate {
public:
    CHIP_ERROR HandleMovement(WindowCoveringType type) override;
    CHIP_ERROR HandleStopMotion() override;
};

} // namespace WindowCovering
} // namespace Clusters
} // namespace app
} // namespace chip

/* -------------------------------------------------------------------------- */
/* Closure controller                                                          */
/*                                                                             */
/* Every move request - Matter command, local button press - goes through      */
/* wcman.cpp, which owns the relay pulse, the reported operational state, the   */
/* motion watchdog and the learned travel time.                                */
/* -------------------------------------------------------------------------- */

/** Create the motion watchdog timer. Call once before esp_matter::start(). */
esp_err_t gate_controller_init(void);

/** Local (physical) button: pulse the relay and cycle the closure. */
void gate_controller_button_press(void);

/**
 * Feed the bound contact sensor's state in. Owns the closure position truth,
 * the operational state, the motion watchdog and the travel-time estimate.
 */
void gate_controller_on_contact_changed(bool is_closed);

/**
 * Publish a concrete starting position (assumed open) once the window covering
 * endpoint exists, before the node is started.
 *
 * Controllers build their entity model from what the device reports at
 * commissioning time, and Home Assistant skips a schema whose required
 * attribute is null. A null CurrentPositionLiftPercent100ths therefore costs
 * the whole cover entity, so a concrete value is always reported and
 * "unknown" stays internal.
 */
void gate_controller_publish_initial_position(void);

/**
 * Drop all position knowledge and clear the reported position. Called when the
 * contact-sensor subscription is lost. Signature shared with
 * subscription_manager.cpp.
 */
void set_window_covering_to_unknown(uint16_t endpoint_id);