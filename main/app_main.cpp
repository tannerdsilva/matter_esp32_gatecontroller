#include <esp_err.h>
#include <esp_log.h>
#include <nvs_flash.h>
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"

#include <esp_matter.h>
#include <esp_matter_client.h>
#include <app/clusters/bindings/binding-table.h>

#include <app/clusters/boolean-state-server/boolean-state-cluster.h>
#include <app/clusters/window-covering-server/window-covering-server.h>

#include <esp_matter_providers.h>
#include <esp_matter_attribute.h>
#include <platform/CHIPDeviceEvent.h>

#include <app/ReadClient.h>
#include <app/ConcreteAttributePath.h>
#include <lib/core/TLVReader.h>
#include <app/server/Server.h>

#include <common_macros.h>
#include <app_priv.h>
#include <app_reset.h>

#include "wcman.h"
#include "subscription_manager.h"

#include "led_indicator.hpp"
led_indicator_subsystem_t led_indicator_subsystem;

#define LED_GPIO		GPIO_NUM_8
#define BLINK_MS		200
#define LED_COUNT		1

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
#include <platform/ESP32/OpenthreadLauncher.h>
#endif

#if CONFIG_DYNAMIC_PASSCODE_COMMISSIONABLE_DATA_PROVIDER
#include <custom_provider/dynamic_commissionable_data_provider.h>
#endif

#if CONFIG_ENABLE_SNTP_TIME_SYNC
#include <app/clusters/time-synchronization-server/DefaultTimeSyncDelegate.h>
#endif

#define TAG "app_main"
static const char *TAG_BIND = "BIND_MGR";
static const char *TAG_EVENT = "APP_EVENT_CB";

static uint16_t event_stage = 0;
uint16_t wc_endpoint_id = 99;

using namespace esp_matter::client;

/* The single command path for the closure. Registered with the cluster below. */
static chip::app::Clusters::WindowCovering::MyWindowCoveringManager s_cover_delegate;

/* Guards every closure-state and data-model mutation (shared with wcman.cpp). */
SemaphoreHandle_t data_model_mux = NULL;

// data model
esp_matter::node_t *data_node = nullptr;
esp_matter::endpoint_t *root_endpoint  = nullptr;
esp_matter::cluster_t *root_binding_cluster = nullptr;

/*
   Configuration Status bits: kOperational (0x01) | kLiftPositionAware (0x08).
   Set explicitly so the value is deterministic at boot; the PositionAwareLift
   feature is what makes the cluster server route commands to the delegate.
*/
static constexpr uint8_t WC_CONFIG_STATUS =
    /* kOperational */ 0x01 | /* kLiftPositionAware */ 0x08;

static const char *TAG_ENDPOINT_INIT = "ENDPOINT_INIT";

static esp_err_t create_window_covering_endpoint(esp_matter::node_t *node) {
	// endpoint creation.
	esp_matter::endpoint_t *wc_endpoint = esp_matter::endpoint::create(node, 0, nullptr);
	if (!wc_endpoint) {
		ESP_LOGE(TAG_ENDPOINT_INIT, "failed to create new endpoint in node.");
		return ESP_FAIL;
	}
	wc_endpoint_id = esp_matter::endpoint::get_id(wc_endpoint);
	ESP_LOGI(TAG_ENDPOINT_INIT, "endpoint created (internal ID: %d)", wc_endpoint_id);

	// set the device type of the new endpoint.
	esp_err_t err = esp_matter::endpoint::add_device_type(wc_endpoint, ESP_MATTER_WINDOW_COVERING_DEVICE_TYPE_ID, ESP_MATTER_WINDOW_COVERING_DEVICE_TYPE_VERSION);
	if (err != ESP_OK) {
		ESP_LOGE(TAG_ENDPOINT_INIT, "failed to add device type: %d", err);
		return err;
	}
	ESP_LOGI(TAG_ENDPOINT_INIT, "device type 0x%04X v%d added", ESP_MATTER_WINDOW_COVERING_DEVICE_TYPE_ID, ESP_MATTER_WINDOW_COVERING_DEVICE_TYPE_VERSION);

	// create the required descriptor cluster.
	esp_matter::cluster::descriptor::config_t descriptor_config;
	if (!esp_matter::cluster::descriptor::create(wc_endpoint, &descriptor_config, esp_matter::CLUSTER_FLAG_SERVER)) {
		ESP_LOGE(TAG_ENDPOINT_INIT, "failed to create descriptor cluster");
		return ESP_FAIL;
	}

	// create the required identify cluster.
	esp_matter::cluster::identify::config_t identify_config;
	identify_config.identify_time = 10;		// 10 seconds
	identify_config.identify_type = chip::to_underlying(chip::app::Clusters::Identify::IdentifyTypeEnum::kActuator);
	if (!esp_matter::cluster::identify::create(wc_endpoint, &identify_config, esp_matter::CLUSTER_FLAG_SERVER)) {
		ESP_LOGE(TAG_ENDPOINT_INIT, "failed to create identify cluster");
		return ESP_FAIL;
	}

	// create the required groups cluster.
	esp_matter::cluster::common::config_t groups_config;
	if (!esp_matter::cluster::groups::create(wc_endpoint, &groups_config, esp_matter::CLUSTER_FLAG_SERVER)) {
		ESP_LOGE(TAG_ENDPOINT_INIT, "failed to create groups cluster");
		return ESP_FAIL;
	}

	/*
	   The window covering cluster, built by esp-matter rather than by hand. This
	   single call registers the cluster server, creates the standard attributes
	   and the UpOrOpen/DownOrClose/StopMotion commands, and hands the cluster
	   server our delegate so movement requests reach it.

	   EndProductType 0 = RollerShade; the spec has no gate / garage-door type.
	*/
	esp_matter::cluster::window_covering::config_t wc_config(0);
	wc_config.type = 0;
	wc_config.config_status = WC_CONFIG_STATUS;
	wc_config.operational_status = 0;
	wc_config.mode = 0;
	wc_config.feature_flags = chip::to_underlying(chip::app::Clusters::WindowCovering::Feature::kLift);
	/*
	   FeatureMap is deliberately Lift only -- *not* PositionAwareLift.

	   esp-matter's position_aware_lift::add() creates the two position attributes
	   and the GoToLiftPercentage command in a single block
	   (components/esp_matter/data_model/esp_matter_feature.cpp:789-812). HA grants its
	   SET_POSITION feature -- the 0-100 slider -- purely on GoToLiftPercentage being in
	   AcceptedCommandList, so advertising the feature is what put a precise-position
	   control onto a gate that only has two positions.

	   So the position attributes are created by hand below instead: the cover still
	   reports Open/Closed, and nothing offers to drive it to 37 %.
	*/
	wc_config.delegate = &s_cover_delegate;

	esp_matter::cluster_t *wc_cluster =
		esp_matter::cluster::window_covering::create(wc_endpoint, &wc_config, esp_matter::CLUSTER_FLAG_SERVER);
	if (!wc_cluster) {
		ESP_LOGE(TAG_ENDPOINT_INIT, "failed to create window covering cluster");
		return ESP_FAIL;
	}

	/* Position reporting without position control: 0 = fully open, which is what the
	   firmware assumes until the contact sensor says otherwise. */
	esp_matter::cluster::window_covering::attribute::create_current_position_lift_percent_100ths(
		wc_cluster, nullable<uint16_t>(WC_PERCENT100THS_MIN_OPEN));
	esp_matter::cluster::window_covering::attribute::create_target_position_lift_percent_100ths(
		wc_cluster, nullable<uint16_t>(WC_PERCENT100THS_MIN_OPEN));

	/*
	   chip's WindowCovering server only hands UpOrOpen/DownOrClose to the delegate
	   when the matching PositionAware bit is in FeatureMap
	   (window-covering-server.cpp:657-675). Without that bit the server answers
	   Success and does nothing at all -- which is why open/close silently did
	   nothing while StopMotion, which has no such gate, still worked.

	   The bit has to be advertised, but esp-matter's position_aware_lift::add() is
	   also what creates GoToLiftPercentage, and that command is what puts HA's
	   0-100 slider on the entity. So raise the bit on the FeatureMap attribute the
	   same way that helper does, without creating the command.
	*/
	{
		esp_matter::attribute_t *feature_map = esp_matter::attribute::get(
			wc_cluster, chip::app::Clusters::Globals::Attributes::FeatureMap::Id);
		esp_matter_attr_val_t val = esp_matter_invalid(NULL);
		if (!feature_map || esp_matter::attribute::get_val(feature_map, &val) != ESP_OK) {
			ESP_LOGE(TAG_ENDPOINT_INIT,
				 "could not read the cluster feature map -- open/close will not reach the delegate");
		} else {
			val.val.u32 |= chip::to_underlying(chip::app::Clusters::WindowCovering::Feature::kPositionAwareLift);
			esp_matter::attribute::set_val(feature_map, &val, false);
		}
	}

	ESP_LOGI(TAG_ENDPOINT_INIT,
		 "window covering cluster created (Lift, position reported, no GoTo command, delegate registered)");

	/* Assert both invariants at boot: the delegate gate (PAL bit) is satisfied and
	   the slider-triggering command (GoToLiftPercentage) is still absent. */
	{
		esp_matter::attribute_t *fm_attr = esp_matter::attribute::get(
			wc_cluster, chip::app::Clusters::Globals::Attributes::FeatureMap::Id);
		esp_matter_attr_val_t fm = esp_matter_invalid(NULL);
		uint32_t feature_map_value = 0;
		if (fm_attr && esp_matter::attribute::get_val(fm_attr, &fm) == ESP_OK) {
			feature_map_value = fm.val.u32;
		}
		esp_matter::command_t *goto_cmd = esp_matter::command::get(
			wc_cluster, chip::app::Clusters::WindowCovering::Commands::GoToLiftPercentage::Id,
			esp_matter::COMMAND_FLAG_ACCEPTED);
		ESP_LOGI(TAG_ENDPOINT_INIT, "FeatureMap=0x%08" PRIx32 ", GoToLiftPercentage advertised: %s",
			 feature_map_value,
			 goto_cmd ? "YES -- HA will show the 0-100 slider" : "no -- open/close/stop only");
	}
	return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/* Bound contact sensor subscription                                          */
/* -------------------------------------------------------------------------- */

class BooleanStateReadCallback : public chip::app::ReadClient::Callback {
public:
	virtual void OnSubscriptionEstablished(chip::SubscriptionId aSubscriptionId) override {
		(void)aSubscriptionId;
		ESP_LOGI(TAG_BIND, "✅ Subscription established to remote contact sensor");
		subscription_manager_on_subscription_established();
		led_indicator_set_color(&led_indicator_subsystem, 0, 32, 0);
	}

	virtual void OnAttributeData(const chip::app::ConcreteDataAttributePath &aPath, chip::TLV::TLVReader *aReader, const chip::app::StatusIB &aStatus) override {
		if (aStatus.mStatus != chip::Protocols::InteractionModel::Status::Success) {
			ESP_LOGE(TAG_BIND, "⚠️ subscription update failed, status: 0x%" PRIx32, static_cast<uint32_t>(aStatus.mStatus));
			subscription_manager_on_subscription_failed();
			led_indicator_set_color(&led_indicator_subsystem, 255, 128, 0);
			return;
		}

		ESP_LOGD(TAG_BIND, "attribute data: ep=%u cluster=0x%08" PRIx32 " attr=0x%08" PRIx32,
			 (unsigned)aPath.mEndpointId, aPath.mClusterId, aPath.mAttributeId);

		/* A removed or replaced binding leaves its ReadClient alive (esp-matter has no
		   cancel API), so only trust reports from the target we currently track. */
		subscription_binding_t tracked;
		if (subscription_manager_get_tracked(&tracked) &&
		    (aPath.mEndpointId != tracked.endpoint_id || aPath.mClusterId != tracked.cluster_id)) {
			ESP_LOGW(TAG_BIND, "ignoring report from ep=%u cluster=0x%08" PRIx32 " (not the tracked target)",
				 (unsigned)aPath.mEndpointId, aPath.mClusterId);
			return;
		}

		bool is_closed = false;
		CHIP_ERROR err_read = aReader->Get(is_closed);
		if (err_read != CHIP_NO_ERROR) {
			ESP_LOGE(TAG_BIND, "⚠️ failed to read attribute value: %s (TLV type: %d)", ErrorStr(err_read), aReader->GetType());
			return;
		}

		/* Position truth, operational state, watchdog and travel-time learning. */
		gate_controller_on_contact_changed(is_closed);

		/* BooleanState StateValue=true means the contact is Closed (magnet engaged) */
		ESP_LOGI(TAG_BIND, "📡 contact sensor: %s (pos=%d%%)", is_closed ? "CLOSED" : "OPEN", is_closed ? 100 : 0);
	}

	virtual void OnError(CHIP_ERROR aError) override {
		ESP_LOGE(TAG_BIND, "❌ Subscription error: %s", ErrorStr(aError));
		subscription_manager_on_subscription_failed();
		led_indicator_set_color(&led_indicator_subsystem, 255, 128, 0);
	}

	virtual void OnDone(chip::app::ReadClient * apReadClient) override {
		(void)apReadClient;
		ESP_LOGI(TAG_BIND, "ℹ️ Subscription ended");
		subscription_manager_on_subscription_failed();
		led_indicator_set_color(&led_indicator_subsystem, 255, 128, 0);
	}
};

static BooleanStateReadCallback s_callback_handler;

static const char *TAG_CLIENT = "CLIENT";

static void app_client_callback(esp_matter::client::peer_device_t *peer_device, esp_matter::client::request_handle_t *req_handle, void *priv_data) {
	(void)priv_data;
	ESP_LOGI(TAG_CLIENT, "✅🔥 app_client_callback FIRED! Starting subscription...");
	if (!peer_device || !req_handle) {
		ESP_LOGE(TAG_CLIENT, "❌ Peer or request handle is null");
		return;
	}

	uint16_t min_interval = 1;
	uint16_t max_interval = 5;
	bool keep_subscription = true;
	bool auto_resubscribe = false;

	esp_err_t err = esp_matter::client::interaction::subscribe::send_request(
		peer_device,
		&req_handle->attribute_path,
		1,
		nullptr,
		0,
		min_interval,
		max_interval,
		keep_subscription,
		auto_resubscribe,
		s_callback_handler
	);

	if (err != ESP_OK) {
		ESP_LOGE(TAG_CLIENT, "❌ Failed to send subscription request: %d", err);
		subscription_manager_on_subscription_failed();
	} else {
		ESP_LOGI(TAG_CLIENT, "📤 Subscribe request sent");
	}
}

// Group callback (required by API signature even if unused)
static void app_client_group_callback(uint8_t fabric_index, esp_matter::client::request_handle_t *req_handle, void *priv_data) {
	(void)fabric_index;
	(void)req_handle;
	(void)priv_data;
}

static void start_contact_subscription(chip::NodeId node_id, chip::EndpointId endpoint_id, uint32_t cluster_id,
				       chip::FabricIndex fabric_index) {
	subscription_manager_start_or_revive(node_id, endpoint_id, cluster_id, fabric_index);
}

/* ------------------------------------------------------------------
 * Helper to revive subscriptions for existing bindings on startup
 * ------------------------------------------------------------------ */
static void revive_existing_bindings(void) {
	ESP_LOGI(TAG_BIND, "🔄 Reviving existing binding subscriptions from NVS...");

	chip::app::Clusters::Binding::Table &table = chip::app::Clusters::Binding::Table::GetInstance();
	size_t count = table.Size();
	ESP_LOGI(TAG_BIND, "🔄 There are %i entries stored in the nvs binding table storage.", (int)count);

	for (size_t i = 0; i < count; i++) {
		chip::app::Clusters::Binding::TableEntry entry = table.GetAt(i);

		if (entry.type != chip::app::Clusters::Binding::MATTER_UNICAST_BINDING) continue;

		uint32_t target_cluster = entry.clusterId.has_value() ? entry.clusterId.value() : 0;

		bool is_contact_binding = (target_cluster == chip::app::Clusters::BooleanState::Id || target_cluster == chip::app::Clusters::OnOff::Id || !entry.clusterId.has_value());
		if (is_contact_binding) {
			ESP_LOGI(TAG_BIND, "   Reviving binding: Node=0x%llX, Ep=%d, Cluster=0x%" PRIx32, (unsigned long long)entry.nodeId, entry.remote, target_cluster);
			start_contact_subscription(entry.nodeId, entry.remote, target_cluster, entry.fabricIndex);
		}
	}
}

/* ------------------------------------------------------------------
 * The tracked subscription is only valid while its binding entry and its fabric
 * still exist. Both bindings-changed and fabric-removal events can invalidate it,
 * and kFabricRemoved carries no payload, so reconcile against the binding table
 * and the fabric table instead of trusting the event.
 * ------------------------------------------------------------------ */
static void reconcile_tracked_binding(void) {
	subscription_binding_t tracked;
	if (!subscription_manager_get_tracked(&tracked)) {
		return;
	}

	if (chip::Server::GetInstance().GetFabricTable().FindFabricWithIndex(tracked.fabric_index) == nullptr) {
		ESP_LOGW(TAG_EVENT, "🗑️ fabric %u is gone, dropping tracked subscription for Node=0x%llX",
			 (unsigned)tracked.fabric_index, (unsigned long long)tracked.node_id);
		subscription_manager_on_fabric_removed(tracked.fabric_index);
		return;
	}

	chip::app::Clusters::Binding::Table &table = chip::app::Clusters::Binding::Table::GetInstance();
	for (auto iter = table.begin(); iter != table.end(); ++iter) {
		if (iter->fabricIndex != tracked.fabric_index) continue;
		if (iter->type != chip::app::Clusters::Binding::MATTER_UNICAST_BINDING) continue;
		if (iter->nodeId == tracked.node_id && iter->remote == tracked.endpoint_id) {
			return; /* still bound */
		}
	}

	ESP_LOGW(TAG_EVENT, "🗑️ binding for Node=0x%llX removed by the controller, dropping tracked subscription",
		 (unsigned long long)tracked.node_id);
	subscription_manager_on_binding_removed(tracked.node_id);
}

/* ================================================================
Event callback with improved binding handling
================================================================ */
static void app_event_cb(const ChipDeviceEvent *event, intptr_t arg) {
	(void)arg;
	switch (event->Type) {
	case chip::DeviceLayer::DeviceEventType::kInterfaceIpAddressChanged:
		ESP_LOGI(TAG_EVENT, "🌐 IP Address Changed");
		break;

	case chip::DeviceLayer::DeviceEventType::kCommissioningComplete:
		ESP_LOGI(TAG_EVENT, "✅ commissioning complete");
		event_stage = 2;
		led_indicator_set_color(&led_indicator_subsystem, 0, 255, 0); // green

		break;

	case chip::DeviceLayer::DeviceEventType::kFailSafeTimerExpired:
		ESP_LOGI(TAG_EVENT, "❌ commissioning failed, fail safe timer expired");
		break;

	case chip::DeviceLayer::DeviceEventType::kCommissioningSessionStarted:
		ESP_LOGI(TAG_EVENT, "🔧 commissioning session started");
		event_stage = 1;
		led_indicator_set_color(&led_indicator_subsystem, 0, 16, 16); // dim blue
		break;

	case chip::DeviceLayer::DeviceEventType::kCommissioningSessionStopped:
		ESP_LOGI(TAG_EVENT, "🔒 commissioning session stopped");
		break;

	case chip::DeviceLayer::DeviceEventType::kCommissioningWindowOpened:
		ESP_LOGI(TAG_EVENT, "🪟 commissioning window opened");
		event_stage = 0;
		led_indicator_set_color(&led_indicator_subsystem, 0, 0, 128); // blue
		break;

	case chip::DeviceLayer::DeviceEventType::kCommissioningWindowClosed:
		ESP_LOGI(TAG_EVENT, "🔒 commissioning window closed");
		if (event_stage == 0) {
			// led_indicator_set_color(&led_indicator_subsystem, 255, 0, 0); // red
		}
		break;

	case chip::DeviceLayer::DeviceEventType::kServerReady:
		ESP_LOGI(TAG_EVENT, "💡 matter stack initialized. scheduling an initialization of the binding subscriptions.");
		/* The binding table belongs to the Matter stack: read it from the platform
		   work queue instead of the event handler. */
		chip::DeviceLayer::PlatformMgr().ScheduleWork([](intptr_t arg) { (void)arg;
			ESP_LOGI(TAG_EVENT, "initializing binding manager and reviving existing bindings...");
			revive_existing_bindings();
		});
		led_indicator_set_color(&led_indicator_subsystem, 255, 0, 0);
		subscription_manager_start_watchdog();
		break;

	case chip::DeviceLayer::DeviceEventType::kBindingsChangedViaCluster: {
		ESP_LOGI(TAG_EVENT, "🔄 bindings changed via cluster");

		/* This fires on removal as well as on addition, so drop a binding we were
		   tracking before looking for new ones. */
		reconcile_tracked_binding();

		chip::app::Clusters::Binding::Table &table = chip::app::Clusters::Binding::Table::GetInstance();
			for (auto iter = table.begin(); iter != table.end(); ++iter) {
				if (iter->fabricIndex != event->BindingsChanged.fabricIndex) continue;
				if (iter->type != chip::app::Clusters::Binding::MATTER_UNICAST_BINDING) continue;

				auto entry = *iter;
				uint32_t target_cluster = entry.clusterId.has_value() ? entry.clusterId.value() : 0;

				// Check for contact sensor clusters
				// Note: If no cluster was specified (0), we accept it as a "bind to all" fallback
				bool is_contact_binding = false;
				if (target_cluster == chip::app::Clusters::BooleanState::Id) {
					is_contact_binding = true;
				} else if (target_cluster == chip::app::Clusters::OnOff::Id) {
					is_contact_binding = true;
				} else if (!entry.clusterId.has_value()) {
					// No cluster specified = accept as fallback for contact sensor
					is_contact_binding = true;
				}

				if (is_contact_binding) {
					ESP_LOGI(TAG_EVENT, "✅ found contact binding. Node=0x%llX, Ep=%d, Cluster=0x%" PRIx32, (unsigned long long)entry.nodeId, entry.remote, target_cluster);
					start_contact_subscription(entry.nodeId, entry.remote, target_cluster, entry.fabricIndex);
				}
			}
			break;
		}
	case chip::DeviceLayer::DeviceEventType::kFabricRemoved:
		ESP_LOGI(TAG_EVENT, "🗑️ fabric removed, clearing bindings");
		/* kFabricRemoved carries no payload (esp_matter_core.cpp posts it bare), so
		   reconcile against the fabric/binding tables instead of reading an index. */
		reconcile_tracked_binding();
		break;
	case chip::DeviceLayer::DeviceEventType::kBLEDeinitialized:
		ESP_LOGI(TAG_EVENT, "BLE deinitialized and memory reclaimed");
		break;
	default:
		ESP_LOGI(TAG_EVENT, "ℹ️ unhandled event %d", static_cast<int>(event->Type));
		break;
	}
}

static esp_err_t app_identification_cb(esp_matter::identification::callback_type_t type, uint16_t endpoint_id, uint8_t effect_id, uint8_t effect_variant, void *priv_data) {
	(void)priv_data;
	ESP_LOGI(TAG, "identification callback: type: %u, effect: %u, variant: %u", type, effect_id, effect_variant);
	return ESP_OK;
}

static esp_err_t app_attribute_update_cb(esp_matter::attribute::callback_type_t type, uint16_t endpoint_id, uint32_t cluster_id, uint32_t attribute_id, esp_matter_attr_val_t *val, void *priv_data) {
	(void)type;
	(void)cluster_id;
	(void)attribute_id;
	(void)val;
	(void)priv_data;
	ESP_LOGD(TAG, "attribute updated: endpoint_id=%d", endpoint_id);
	return ESP_OK;
}

static esp_err_t init_binding_cluster(esp_matter::node_t *node) {
	root_endpoint = esp_matter::endpoint::get_first(node);
	if (!root_endpoint) {
		ESP_LOGE(TAG, "❌ failed to acquire root endpoint from node.");
		return ESP_FAIL;
	}

	esp_matter::cluster::common::config_t binding_config;
	root_binding_cluster = esp_matter::cluster::binding::create(root_endpoint, &binding_config, esp_matter::CLUSTER_FLAG_SERVER);
	if (!root_binding_cluster) {
		ESP_LOGE(TAG, "❌ failed to create binding cluster on root endpoint.");
		return ESP_FAIL;
	}
	ESP_LOGI(TAG, "✅ binding cluster added to root endpoint");
	return ESP_OK;
}

extern "C" void app_main() {
	/* Put the relay in its idle (contact open) state before anything else: from
	   reset until this runs the pin is not driven, and the output latch sits at
	   0, which with an active LOW module holds the gate controller's input
	   closed. Keep this the first statement. Safe to call again later -
	   motor_relay_init() is idempotent. */
	motor_relay_init();

	data_model_mux = xSemaphoreCreateMutex();
	if (!data_model_mux) {
		ESP_LOGE(TAG, "❌ Failed to create data model mutex");
		abort();
	}

	// nvs initialization.
	esp_err_t err = ESP_OK;
	err = nvs_flash_init();
	if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
		ESP_LOGW(TAG, "NVS partition was truncated or old version – erasing");
		ESP_ERROR_CHECK(nvs_flash_erase());
		err = nvs_flash_init();
	}
	ESP_ERROR_CHECK(err);
	ESP_LOGI(TAG, "NVS init OK – ready for Matter");

	// initialize the button driver, the motor relay and the led indicator
	app_driver_handle_t switch_handle = app_driver_switch_init();
	app_reset_button_register(switch_handle);
	led_indicator_init(&led_indicator_subsystem, LED_GPIO);

	// motion watchdog: catches pulses that never moved the closure
	ESP_ERROR_CHECK(gate_controller_init());

	/* ================================================================
	Create root node with standard callbacks
	================================================================ */
	esp_matter::node::config_t node_config;
	data_node = esp_matter::node::create(&node_config, app_attribute_update_cb, app_identification_cb);
	ABORT_APP_ON_FAILURE(data_node != nullptr, ESP_LOGE(TAG, "failed to create Matter node"));
	ESP_LOGI(TAG, "NODE CREATED :: endpoint count %i", esp_matter::endpoint::get_count(data_node));
	err = init_binding_cluster(data_node);
	ABORT_APP_ON_FAILURE(err == ESP_OK, ESP_LOGE(TAG, "failed to initialize binding cluster"));

	/* ================================================================
	Window covering endpoint (gate / garage door)
	================================================================ */
	err = create_window_covering_endpoint(data_node);
	ABORT_APP_ON_FAILURE(err == ESP_OK, ESP_LOGE(TAG, "failed to create window covering endpoint"));

	/* A controller only builds a cover entity from a non-null position, so the
	   endpoint must publish one before the node starts commissioning. */
	gate_controller_publish_initial_position();

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
    /* Set OpenThread platform config */
    esp_openthread_platform_config_t config = {
        .radio_config = ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_OPENTHREAD_DEFAULT_HOST_CONFIG(),
        .port_config = ESP_OPENTHREAD_DEFAULT_PORT_CONFIG(),
    };
    set_openthread_platform_config(&config);
#endif

#if CONFIG_DYNAMIC_PASSCODE_COMMISSIONABLE_DATA_PROVIDER
    /* This should be called before esp_matter::start() */
    esp_matter::set_custom_commissionable_data_provider(&g_dynamic_passcode_provider);
#endif

	// assign the connection success callback for client interactions (e.g. subscriptions)
	err = esp_matter::client::set_request_callback(app_client_callback, app_client_group_callback, nullptr);
	if (err != ESP_OK) {
		ESP_LOGE(TAG, "Failed to set client callback");
	}

	esp_matter::client::binding_manager_init();
	err = esp_matter::start(app_event_cb, (intptr_t)0);
	ABORT_APP_ON_FAILURE(err == ESP_OK, ESP_LOGE(TAG, "failed to start Matter, err:%d", err));
}