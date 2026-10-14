#pragma once

#include <esp_err.h>
#include <esp_matter.h>
#include <stdint.h> // For PRIu32/PRIx64 if not pulled in automatically

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
#include "esp_openthread_types.h"
#endif

typedef void *app_driver_handle_t;

typedef enum {
	SUBSCRIPTION_STATE_IDLE,				// no binding active
	SUBSCRIPTION_STATE_CONNECTING,			// CASE session being established
	SUBSCRIPTION_STATE_SUBSCRIBING,			// subscribe request sent
	SUBSCRIPTION_STATE_ESTABLISHED,			// subscription active
	SUBSCRIPTION_STATE_FAILED,				// connection/sub failed, waiting for retry
	SUBSCRIPTION_STATE_REVIVING,			// reviving from NVS on startup
} subscription_state_t;

typedef struct {
	chip::NodeId node_id;
	chip::EndpointId endpoint_id;
	chip::FabricIndex fabric_index;			// fabric the binding lives on (needed to handle removal)
	uint32_t cluster_id;
	subscription_state_t state;
	int retry_count;
	uint32_t last_failure_time;
	uint64_t last_state_change_ms;
} subscription_binding_t;

// start the watchdog task
void subscription_manager_start_watchdog(void);

// initialize the subscription manager
void subscription_manager_init(void);

// called when the binding for node_id disappears (bindings-changed or fabric removal).
// Clears the tracked target - not just the state - so that the untracked-binding scan
// can re-arm if the controller binds a replacement sensor, and reports the closure
// position as unknown.
void subscription_manager_on_binding_removed(chip::NodeId node_id);

// called when a fabric is removed: drops the tracked binding if it belongs to that fabric
void subscription_manager_on_fabric_removed(chip::FabricIndex fabric_index);

// copy out the tracked binding target. Returns false when no binding is tracked.
bool subscription_manager_get_tracked(subscription_binding_t *out);

// called to start or revive a subscription.
void subscription_manager_start_or_revive(chip::NodeId node_id, chip::EndpointId endpoint_id, uint32_t cluster_id, chip::FabricIndex fabric_index);
    
// call this from OnError/OnDone callbacks in BooleanStateReadCallback
void subscription_manager_on_subscription_failed(void);

// call this from OnSubscriptionEstablished
void subscription_manager_on_subscription_established(void);

// call periodically (or from a task) to retry failed subscriptions
void subscription_manager_retry_pending(void);
