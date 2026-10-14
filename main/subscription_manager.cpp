#include "subscription_manager.h"
#include <esp_log.h>
#include <esp_timer.h>
#include <app/clusters/bindings/binding-table.h>
#include <app/clusters/boolean-state-server/boolean-state-cluster.h>
#include <app/clusters/window-covering-server/window-covering-server.h>
#include <esp_matter.h> 

#define TAG "SUB_MGR"

#define SUB_RETRY_MIN_MS      5000   // Minimum retry interval
#define SUB_RETRY_MAX_MS      30000  // Maximum retry interval (30s)
#define SUB_RETRY_BACKOFF_MULT 2     // Exponential backoff multiplier
#define SUB_MAX_RETRIES       25     // Fast retries before dropping to the slow cadence (we never give up)
#define SUB_RETRY_SLOW_MS     60000  // Persistent probe interval once the fast retries are exhausted
#define SUB_STALE_TIMEOUT_S   3600   // Reset counter every 1 hour

#define SUB_WATCHDOG_TICK_MS      5000  // Watchdog heartbeat
#define SUB_UNTRACKED_SCAN_TICKS  12    // Rescan the binding table every 60s

extern void set_window_covering_to_unknown(uint16_t endpoint_id);
extern uint16_t wc_endpoint_id;

// Global state
static subscription_binding_t s_current_binding = {
    .node_id = 0,
    .endpoint_id = 0,
    .fabric_index = 0,
    .cluster_id = 0,
    .state = SUBSCRIPTION_STATE_IDLE,
    .retry_count = 0,
    .last_failure_time = 0,
    .last_state_change_ms = 0
};

static uint32_t s_watchdog_ticks = 0;

/**
 * Calculate retry delay with exponential backoff + jitter
 */
static uint32_t calculate_retry_delay(int retry_count) {
    uint32_t delay = SUB_RETRY_MIN_MS;
    
    // Exponential backoff: 2s, 4s, 8s, 16s, ... up to 30s
    for (int i = 0; i < retry_count && i < 5; i++) {
        delay *= SUB_RETRY_BACKOFF_MULT;
        if (delay > SUB_RETRY_MAX_MS) {
            delay = SUB_RETRY_MAX_MS;
            break;
        }
    }
    
    // Add jitter ±25% to avoid thundering herd if multiple devices
    uint32_t jitter = delay / 4;
    delay += (esp_timer_get_time() % (jitter * 2)) - jitter;
    
    return delay;
}


void subscription_manager_start_or_revive(chip::NodeId node_id, chip::EndpointId endpoint_id, uint32_t cluster_id,
                                          chip::FabricIndex fabric_index) {
   if (cluster_id == 0) {
        ESP_LOGI(TAG, "⚠️ No cluster ID saved in binding, defaulting to BooleanState Server (0x45)");
        cluster_id = chip::app::Clusters::BooleanState::Id;
    }

    if (s_current_binding.state == SUBSCRIPTION_STATE_FAILED || s_current_binding.state == SUBSCRIPTION_STATE_REVIVING) {
        ESP_LOGI(TAG, "🔄 New binding arrived, cancelling pending retry");
    }
    
    s_current_binding.node_id = node_id;
    s_current_binding.endpoint_id = endpoint_id;
    s_current_binding.fabric_index = fabric_index;
    s_current_binding.cluster_id = cluster_id; 
    s_current_binding.state = SUBSCRIPTION_STATE_IDLE;
    s_current_binding.last_state_change_ms = esp_timer_get_time() / 1000;

    ESP_LOGI(TAG, "📡 Binding added: Node=0x%" PRIx64 ", Ep=%d, Cluster=0x%" PRIx32 ", Fabric=%u",
             (uint64_t)node_id, endpoint_id, cluster_id, (unsigned)fabric_index);
    
    esp_matter::client::request_handle_t *req_handle = chip::Platform::New<esp_matter::client::request_handle_t>();
    if (!req_handle) {
        ESP_LOGE(TAG, "❌ Failed to allocate request handle");
        return;
    }
    
    req_handle->type = esp_matter::client::SUBSCRIBE_ATTR;
    req_handle->attribute_path.mEndpointId = endpoint_id;
    req_handle->attribute_path.mClusterId = cluster_id; 
    req_handle->attribute_path.mAttributeId = 0x0000;   
    req_handle->request_data = nullptr;

    /* cluster_update() copy-constructs the handle internally, so it is safe to free
       ours as soon as it returns (see esp_matter_client.cpp: cluster_update). */
    esp_err_t err = esp_matter::client::cluster_update(0, req_handle);
	chip::Platform::Delete(req_handle);    
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to trigger cluster_update: %d", err);
        s_current_binding.state = SUBSCRIPTION_STATE_FAILED;
        s_current_binding.last_failure_time = (uint32_t)(esp_timer_get_time() / 1000);
    } else {
        s_current_binding.state = SUBSCRIPTION_STATE_CONNECTING;
        ESP_LOGI(TAG, "✅ Establishing connection for subscription...");
    }
}

static void subscription_manager_retry_callback(intptr_t param) {
    (void)param;
    
    // Now running on the main CHIP event loop thread, safe to call cluster_update
    subscription_manager_start_or_revive(
        s_current_binding.node_id, 
        s_current_binding.endpoint_id, 
        s_current_binding.cluster_id,
        s_current_binding.fabric_index
    );
}

/**
 * Initialize the subscription manager
 */
void subscription_manager_init(void) {
    ESP_LOGI(TAG, "🔧 Subscription manager initialized");
    s_current_binding.state = SUBSCRIPTION_STATE_IDLE;
    s_current_binding.last_state_change_ms = 0;
}


/**
 * Called when the binding is removed: the target is gone for good, so drop it
 * entirely rather than only changing the state. Clearing node_id lets the
 * untracked-binding scan pick up a replacement binding without a reboot.
 */
void subscription_manager_on_binding_removed(chip::NodeId node_id) {
    if (s_current_binding.node_id != node_id) {
        return;
    }

    ESP_LOGI(TAG, "🗑️ Binding removed: Node=0x%" PRIx64 ", dropping tracked subscription", (uint64_t)node_id);

    s_current_binding.node_id = 0;
    s_current_binding.endpoint_id = 0;
    s_current_binding.fabric_index = 0;
    s_current_binding.cluster_id = 0;
    s_current_binding.state = SUBSCRIPTION_STATE_IDLE;
    s_current_binding.retry_count = 0;
    s_current_binding.last_failure_time = 0;
    s_current_binding.last_state_change_ms = esp_timer_get_time() / 1000;

    /* The position source is gone: report the position as unknown instead of
       leaving the last value on the cluster forever. */
    set_window_covering_to_unknown(wc_endpoint_id);
}

/**
 * Called when a fabric is removed. The tracked binding is only valid while its
 * fabric exists, so drop it if it lived on the fabric that went away.
 */
void subscription_manager_on_fabric_removed(chip::FabricIndex fabric_index) {
    if (s_current_binding.node_id == 0 || s_current_binding.fabric_index != fabric_index) {
        return;
    }

    ESP_LOGW(TAG, "🗑️ Fabric %u removed and it held our tracked binding", (unsigned)fabric_index);
    subscription_manager_on_binding_removed(s_current_binding.node_id);
}

/**
 * Copy out the tracked binding target. Returns false when nothing is tracked.
 */
bool subscription_manager_get_tracked(subscription_binding_t *out) {
    if (!out || s_current_binding.node_id == 0) {
        return false;
    }

    *out = s_current_binding;
    return true;
}

/**
 * Called from BooleanStateReadCallback::OnError() or OnDone()
 */
void subscription_manager_on_subscription_failed(void) {
    if (s_current_binding.state == SUBSCRIPTION_STATE_ESTABLISHED ||
        s_current_binding.state == SUBSCRIPTION_STATE_SUBSCRIBING ||
        s_current_binding.state == SUBSCRIPTION_STATE_CONNECTING) {
        
        ESP_LOGW(TAG, "⚠️ Subscription failed, scheduling retry (count=%d)", (int)(s_current_binding.retry_count + 1));
        set_window_covering_to_unknown(wc_endpoint_id);
        s_current_binding.state = SUBSCRIPTION_STATE_FAILED;
        s_current_binding.last_failure_time = (uint32_t)(esp_timer_get_time() / 1000); // ms
        s_current_binding.last_state_change_ms = esp_timer_get_time() / 1000; // ✅ Record timestamp
    }
}

// called from BooleanStateReadCallback::OnSubscriptionEstablished()
void subscription_manager_on_subscription_established(void) {
    ESP_LOGI(TAG, "✅ Subscription established successfully");
    s_current_binding.state = SUBSCRIPTION_STATE_ESTABLISHED;
    s_current_binding.retry_count = 0; // Reset retry counter on success
    s_current_binding.last_state_change_ms = esp_timer_get_time() / 1000; // ✅ Record timestamp
}

// retry pending subscriptions (runs on the Matter task)
void subscription_manager_retry_pending(void) {
    // ✅ FIX 1: Check if we are stuck in CONNECTING state (e.g., DNSSD hung or socket timeout)
    // If the contact sensor is offline at boot, the stack might hang silently waiting for a response.
    if (s_current_binding.state == SUBSCRIPTION_STATE_CONNECTING) {
        uint64_t now_ms = esp_timer_get_time() / 1000;
        
        // If we've been trying to connect for more than 20 seconds, assume it failed and force a retry.
        if (now_ms - s_current_binding.last_state_change_ms > 20000) {
            ESP_LOGW(TAG, "⚠️ Subscription stuck in CONNECTING state for >20s, forcing retry");
            s_current_binding.state = SUBSCRIPTION_STATE_FAILED;
            s_current_binding.last_failure_time = (uint32_t)now_ms;
        } else {
            return; // Still waiting for connection to succeed or fail
        }
    }

    if (s_current_binding.state != SUBSCRIPTION_STATE_FAILED) {
        return;
    }

    // ✅ Check if 1 hour has passed since the last state change to reset retry count
    uint64_t now_ms = esp_timer_get_time() / 1000;
    uint64_t stale_threshold_ms = (uint64_t)SUB_STALE_TIMEOUT_S * 1000;
    
    if (now_ms - s_current_binding.last_state_change_ms > stale_threshold_ms) {
        ESP_LOGI(TAG, "⏳ Stale subscription detected (%" PRIu32 "s ago), resetting retry counter",
                 (uint32_t)((now_ms - s_current_binding.last_state_change_ms) / 1000));
        s_current_binding.retry_count = 0;
    }

    /* Never stop retrying. The fast cadence (5s -> 30s) covers the common case; past
       SUB_MAX_RETRIES we keep probing at a slow fixed interval so a sensor that comes
       back hours later is picked up without a reboot. Giving up here would leave the
       closure with no position source for the rest of the uptime. */
    const bool slow_mode = (s_current_binding.retry_count >= SUB_MAX_RETRIES);

    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t elapsed = now - s_current_binding.last_failure_time;
    uint32_t delay = slow_mode ? SUB_RETRY_SLOW_MS : calculate_retry_delay(s_current_binding.retry_count);
    
    if (elapsed < delay) {
        ESP_LOGD(TAG, "⏳ Next retry in %" PRIu32 "ms (attempt %d)", (uint32_t)(delay - elapsed),
                 (int)(s_current_binding.retry_count + 1));
        return;
    }
    
    // ✅ FIX 2: Increment the retry counter BEFORE scheduling the attempt
    s_current_binding.retry_count++;
    
    // ✅ FIX 3: Set the failure timestamp to NOW. This prevents the watchdog from 
    // calculating a 0ms delay on the next loop iteration.
    s_current_binding.last_failure_time = now;

    if (slow_mode) {
        ESP_LOGW(TAG, "🔄 Slow persistent retry %d for Node=0x%" PRIx64 " (fast retries exhausted, next in %" PRIu32 "ms)",
                 s_current_binding.retry_count, (uint64_t)s_current_binding.node_id, (uint32_t)SUB_RETRY_SLOW_MS);
    } else {
        ESP_LOGI(TAG, "🔄 Attempting retry %d/%d for Node=0x%" PRIx64, 
                 s_current_binding.retry_count,
                 SUB_MAX_RETRIES,
                 (uint64_t)s_current_binding.node_id);
    }
    
    chip::DeviceLayer::PlatformMgr().ScheduleWork(subscription_manager_retry_callback, 0);
}


// ================================================================
// Watchdog - every decision below runs on the Matter task
// ================================================================

/**
 * Revive a persisted binding that we are not tracking (e.g. the controller replaced
 * the sensor while we were down).
 *
 * The binding table belongs to the Matter stack, so this must run on the Matter task.
 */
static void revive_untracked_binding(void) {
    if (s_current_binding.node_id != 0) {
        return; // Something is already tracked
    }

    chip::app::Clusters::Binding::Table &table = chip::app::Clusters::Binding::Table::GetInstance();
    for (size_t i = 0; i < table.Size(); i++) {
        chip::app::Clusters::Binding::TableEntry entry = table.GetAt(i);

        if (entry.type != chip::app::Clusters::Binding::MATTER_UNICAST_BINDING) {
            continue;
        }

        uint32_t target_cluster = entry.clusterId.has_value() ? entry.clusterId.value() : 0;
        bool is_contact_binding = (target_cluster == chip::app::Clusters::BooleanState::Id ||
                                   target_cluster == chip::app::Clusters::OnOff::Id ||
                                   !entry.clusterId.has_value());

        if (is_contact_binding) {
            ESP_LOGI(TAG, "🔍 Found untracked binding, reviving: Node=0x%" PRIx64, (uint64_t)entry.nodeId);
            subscription_manager_start_or_revive(entry.nodeId, entry.remote, target_cluster, entry.fabricIndex);
            return;
        }
    }
}

static void subscription_manager_watchdog_tick(intptr_t param) {
    (void)param;

    subscription_manager_retry_pending();

    /* Re-arm: if nothing is tracked (binding removed, or it was never revived) look
       for a persisted binding every SUB_UNTRACKED_SCAN_TICKS ticks. */
    if (++s_watchdog_ticks % SUB_UNTRACKED_SCAN_TICKS == 0) {
        revive_untracked_binding();
    }
}

static void subscription_watchdog_task(void *pvParameters) {
    (void)pvParameters;
    ESP_LOGI(TAG, "🕐 Subscription watchdog started");
    
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(SUB_WATCHDOG_TICK_MS));
        /* The retry decision and the binding-table walk both touch Matter stack state,
           so they are handed to the Matter task - never run from this one. */
        chip::DeviceLayer::PlatformMgr().ScheduleWork(subscription_manager_watchdog_tick, 0);
    }
}

/**
 * Start the watchdog task (call once from app_main)
 */
void subscription_manager_start_watchdog(void) {
    BaseType_t ret = xTaskCreate(subscription_watchdog_task, "sub_watchdog", 4096, NULL, 5, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "❌ Failed to create subscription watchdog task: %d", ret);
    } else {
        ESP_LOGI(TAG, "🕐 Subscription watchdog task created successfully");
    }
}