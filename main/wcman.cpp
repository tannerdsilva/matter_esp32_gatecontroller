/*
   Window covering (gate / garage door) controller.

   One command path, three entry points:

     Matter controller  ->  WindowCovering cluster server  ->  MyWindowCoveringManager
     local button       ->  gate_controller_button_press()  --+
     contact sensor     ->  gate_controller_on_contact_changed()

   The hardware is an open-loop momentary dry contact: one pulse makes the gate
   controller run, another pulse makes it stop. The ESP32 cannot tell the gate
   which way to go, it can only observe the end-of-travel contact sensor. So:

     - a move request pulses the relay and *predicts* the direction from the last
       known position,
     - the contact sensor is the single source of truth for the position,
     - a watchdog armed with the learned travel time catches pulses that never
       produced a position change (stuck gate, dead sensor, missed command).
*/

#include "wcman.h"

#include <esp_log.h>
#include <esp_timer.h>

#include <app/data-model/Nullable.h>
/* Attribute accessor functions (Get/Set/SetNull). Note: window-covering-server.h
   only declares the attribute *ids*, so the accessors must be included directly. */
#include <app-common/zap-generated/attributes/Accessors.h>

#include "app_priv.h"
#include "close_duration.h"
#include "debounce.h"

using namespace chip;
/* NOTE: no `using namespace chip::app::Clusters` here - it would make the
   OperationalState enum ambiguous with the OperationalState cluster namespace. */
using namespace chip::app::Clusters::WindowCovering;

static const char *TAG = "WC_CTRL";

/* Defined in app_main.cpp. Guards every closure-state and data-model mutation. */
extern SemaphoreHandle_t data_model_mux;
/* Defined in app_main.cpp, set once the window covering endpoint exists. */
extern uint16_t wc_endpoint_id;

/* -------------------------------------------------------------------------- */
/* Closure state                                                               */
/* -------------------------------------------------------------------------- */

/* Position truth. Only the bound contact sensor writes these. A "contact open"
   reading can also mean a missing or dead sensor, so a closed contact is the
   only reading accepted as positive proof of where the closure is. */
static bool s_position_known  = false;
static bool s_position_closed = false;

/* In-flight move bookkeeping (feeds the travelled-time estimate). */
static bool s_move_in_flight = false;
static uint32_t s_move_start_ms = 0;

/* Watchdog: fires when a pulse produced no contact change. */
static esp_timer_handle_t s_motion_watchdog = nullptr;

/* Used until close_duration_get_median_ms() has an accepted measurement. */
static constexpr uint32_t kAssumedTravelMs = 20000;
/* Slack allowed over the learned median travel time. */
static constexpr float kTravelSlack = 1.5f;
/* Never block the Matter stack for long on the shared lock. */
static constexpr uint32_t kLockWaitMs = 100;

/* The debounce window is also a relay guard: it keeps two pulses from collapsing
   into one long pulse. All callers below hold data_model_mux. */

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* How long we allow a pulse to show up as a position change. */
static uint32_t expected_travel_ms(void)
{
    float median_ms = close_duration_get_median_ms();
    if (median_ms <= 0.0f) {
        return kAssumedTravelMs;
    }

    uint32_t budget_ms = (uint32_t)(median_ms * kTravelSlack);
    if (budget_ms < kAssumedTravelMs) {
        budget_ms = kAssumedTravelMs;
    }
    return budget_ms;
}

/* A finished move leaves the target where the closure actually is, so a
   controller never sees a move that never completes. */
static void settle_target_to_position(void)
{
    if (!s_position_known) {
        return;
    }

    uint16_t position = s_position_closed ? WC_PERCENT100THS_MAX_CLOSED : WC_PERCENT100THS_MIN_OPEN;
    Attributes::TargetPositionLiftPercent100ths::Set(wc_endpoint_id, position);
}

/* Controllers build their entity model from the values present when they
   commission the device, and Home Assistant drops a window covering entirely
   when the attribute its discovery schema keys on is null. So a concrete
   position is always published; "position unknown" is internal state only. */
static void publish_assumed_open(chip::EndpointId endpoint_id)
{
    NPercent100ths position;
    position.SetNonNull((uint16_t)WC_PERCENT100THS_MIN_OPEN);
    LiftPositionSet(endpoint_id, position);
    Attributes::TargetPositionLiftPercent100ths::Set(endpoint_id, (uint16_t)WC_PERCENT100THS_MIN_OPEN);
}

static void watchdog_stop(void)
{
    if (s_motion_watchdog) {
        esp_timer_stop(s_motion_watchdog);
    }
}

static void watchdog_arm(uint32_t budget_ms)
{
    if (!s_motion_watchdog) {
        return;
    }
    esp_timer_stop(s_motion_watchdog);
    esp_timer_start_once(s_motion_watchdog, (uint64_t)budget_ms * 1000ULL);
}

static void motion_watchdog_cb(void *arg)
{
    (void)arg;

    if (xSemaphoreTake(data_model_mux, pdMS_TO_TICKS(kLockWaitMs)) != pdTRUE) {
        ESP_LOGE(TAG, "motion watchdog could not take the data model lock");
        return;
    }

    OperationalState state = OperationalStateGet(wc_endpoint_id, OperationalStatus::kLift);
    if (state == OperationalState::MovingUpOrOpen || state == OperationalState::MovingDownOrClose) {
        ESP_LOGW(TAG, "motion watchdog: relay pulsed %u ms ago but the contact never reported a change "
                      "-- declaring Stall (gate stuck, or the pulse did nothing)",
                 (unsigned)(now_ms() - s_move_start_ms));
        OperationalStateSet(wc_endpoint_id, OperationalStatus::kLift, OperationalState::Stall);
    }
    s_move_in_flight = false;

    xSemaphoreGive(data_model_mux);
}

/* -------------------------------------------------------------------------- */
/* The one move path                                                          */
/* -------------------------------------------------------------------------- */

enum class MoveIntent {
    kOpen,   /* controller asked for fully open  */
    kClose,  /* controller asked for fully closed */
    kToggle, /* local button: cycle the closure */
};

static CHIP_ERROR request_move(MoveIntent intent)
{
    if (xSemaphoreTake(data_model_mux, pdMS_TO_TICKS(kLockWaitMs)) != pdTRUE) {
        ESP_LOGE(TAG, "failed to acquire the data model lock -- move request dropped");
        return CHIP_ERROR_INCORRECT_STATE;
    }

    CHIP_ERROR result = CHIP_NO_ERROR;

    bool want_open = (intent == MoveIntent::kOpen);
    if (intent == MoveIntent::kToggle) {
        /* Cycle: a closed closure opens, an open one closes. */
        want_open = s_position_known ? !s_position_closed : true;
    }

    bool already_there = s_position_known && (want_open ? !s_position_closed : s_position_closed);

    /* This closure has two positions. Anything else the cluster server may have
       written into the target (a GoToLiftPercentage for an intermediate value)
       is snapped onto an extreme here, so the reported target never promises a
       position the gate cannot reach. */
    const uint16_t target_extreme =
        want_open ? (uint16_t)WC_PERCENT100THS_MIN_OPEN : (uint16_t)WC_PERCENT100THS_MAX_CLOSED;

    if (intent != MoveIntent::kToggle && already_there) {
        /* Asked to open an open closure (or close a closed one): nothing to do.
           Deliberately does not consume the debounce window, so the opposite
           command right after this one still gets through. */
        Attributes::TargetPositionLiftPercent100ths::Set(wc_endpoint_id, target_extreme);
        ESP_LOGI(TAG, "closure is already %s -- no relay pulse, target snapped to %u",
                 want_open ? "open" : "closed", (unsigned)target_extreme);
    } else if (debounce_check() == false) {
        ESP_LOGW(TAG, "debounce window still open -- move request dropped, relay not pulsed");
        result = CHIP_ERROR_INCORRECT_STATE;
    } else {
        /* The gate controller decides the direction; we only predict it. */
        bool will_open = s_position_known ? s_position_closed : want_open;

        Attributes::TargetPositionLiftPercent100ths::Set(
            wc_endpoint_id, will_open ? (uint16_t)WC_PERCENT100THS_MIN_OPEN : (uint16_t)WC_PERCENT100THS_MAX_CLOSED);

        motor_relay_toggle_async();

        s_move_start_ms  = now_ms();
        s_move_in_flight = true;

        OperationalStateSet(wc_endpoint_id, OperationalStatus::kLift,
                            will_open ? OperationalState::MovingUpOrOpen : OperationalState::MovingDownOrClose);

        uint32_t budget_ms = expected_travel_ms();
        watchdog_arm(budget_ms);

        ESP_LOGI(TAG, "relay pulsed: expecting %s (position before: %s), watchdog in %u ms",
                 will_open ? "open" : "close",
                 s_position_known ? (s_position_closed ? "closed" : "open") : "unknown",
                 (unsigned)budget_ms);
    }

    xSemaphoreGive(data_model_mux);
    return result;
}

/* -------------------------------------------------------------------------- */
/* WindowCovering delegate                                                    */
/* -------------------------------------------------------------------------- */

CHIP_ERROR MyWindowCoveringManager::HandleMovement(WindowCoveringType type)
{
    if (type != WindowCoveringType::Lift) {
        ESP_LOGW(TAG, "ignoring movement request for unsupported type %d", (int)type);
        return CHIP_NO_ERROR;
    }

    /* The cluster server writes TargetPositionLiftPercent100ths before calling
       the delegate: 0 = fully open, 10000 = fully closed. */
    NPercent100ths target;
    Attributes::TargetPositionLiftPercent100ths::Get(wc_endpoint_id, target);

    if (target.IsNull()) {
        ESP_LOGW(TAG, "no target position available -- treating the request as a cycle");
        return request_move(MoveIntent::kToggle);
    }

    /* This device has two positions, so a request for an intermediate position
       is treated as "go to the opposite extreme"; the sensor reports where the
       closure actually ended up and the target is settled there. */
    bool want_open = (target.Value() <= (WC_PERCENT100THS_MAX_CLOSED / 2));
    bool extreme   = (target.Value() == WC_PERCENT100THS_MIN_OPEN ||
                      target.Value() == WC_PERCENT100THS_MAX_CLOSED);

    ESP_LOGI(TAG, "movement request: target %u (%.1f%%)%s -> %s", (unsigned)target.Value(),
             (double)(target.Value() / 100.0),
             extreme ? "" : " (intermediate, snapping to nearest extreme)",
             want_open ? "open" : "close");

    return request_move(want_open ? MoveIntent::kOpen : MoveIntent::kClose);
}

CHIP_ERROR MyWindowCoveringManager::HandleStopMotion(void)
{
    if (xSemaphoreTake(data_model_mux, pdMS_TO_TICKS(kLockWaitMs)) != pdTRUE) {
        ESP_LOGE(TAG, "failed to acquire the data model lock -- stop request dropped");
        return CHIP_ERROR_INCORRECT_STATE;
    }

    CHIP_ERROR result = CHIP_NO_ERROR;

    if (debounce_check() == false) {
        ESP_LOGW(TAG, "debounce window still open -- stop request dropped, relay not pulsed");
        result = CHIP_ERROR_INCORRECT_STATE;
    } else {
        /* For a gate, one more momentary pulse is the stop signal. */
        motor_relay_toggle_async();

        s_move_in_flight = false;
        watchdog_stop();

        OperationalStateSet(wc_endpoint_id, OperationalStatus::kLift, OperationalState::Stall);
        settle_target_to_position();

        ESP_LOGI(TAG, "stop requested: relay pulsed, operational state back to Stall");
    }

    xSemaphoreGive(data_model_mux);
    return result;
}

/* -------------------------------------------------------------------------- */
/* Entry points                                                               */
/* -------------------------------------------------------------------------- */

void gate_controller_publish_initial_position(void)
{
    if (xSemaphoreTake(data_model_mux, pdMS_TO_TICKS(kLockWaitMs)) != pdTRUE) {
        ESP_LOGE(TAG, "failed to acquire the data model lock -- initial position not published");
        return;
    }

    /* Assumed open until the contact sensor says otherwise: the same
       assumption request_move() makes when it has no position. */
    publish_assumed_open(wc_endpoint_id);
    s_position_known  = false;
    s_position_closed = false;

    ESP_LOGI(TAG, "initial position published: open (assumed until the contact sensor reports)");

    xSemaphoreGive(data_model_mux);
}

esp_err_t gate_controller_init(void)
{
    esp_timer_create_args_t timer_cfg = {
        .callback = motion_watchdog_cb,
        .name     = "wc_motion_watchdog",
    };

    esp_err_t err = esp_timer_create(&timer_cfg, &s_motion_watchdog);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to create the motion watchdog timer: %d", err);
        return err;
    }

    ESP_LOGI(TAG, "motion watchdog ready (assuming %u ms of travel until one is learned)", (unsigned)kAssumedTravelMs);
    return ESP_OK;
}

void gate_controller_button_press(void)
{
    ESP_LOGI(TAG, "local button pressed");

    if (request_move(MoveIntent::kToggle) != CHIP_NO_ERROR) {
        ESP_LOGW(TAG, "local button press did not reach the relay");
    }
}

void gate_controller_on_contact_changed(bool is_closed)
{
    if (xSemaphoreTake(data_model_mux, pdMS_TO_TICKS(kLockWaitMs)) != pdTRUE) {
        ESP_LOGE(TAG, "failed to acquire the data model lock -- contact change ignored");
        return;
    }

    bool was_known  = s_position_known;
    bool was_closed = s_position_closed;

    if (is_closed) {
        s_position_known = true;
    }
    s_position_closed = is_closed;

    if (!was_known && s_position_known) {
        ESP_LOGI(TAG, "closure position is now known: %s", is_closed ? "closed" : "open");
    } else if (was_known && was_closed != is_closed) {
        ESP_LOGI(TAG, "closure position changed: %s", is_closed ? "closed" : "open");
    }

    /* The contact is the position truth: publish it and stop claiming movement. */
    NPercent100ths position;
    position.SetNonNull(is_closed ? WC_PERCENT100THS_MAX_CLOSED : WC_PERCENT100THS_MIN_OPEN);
    LiftPositionSet(wc_endpoint_id, position);
    OperationalStateSet(wc_endpoint_id, OperationalStatus::kLift, OperationalState::Stall);
    settle_target_to_position();

    if (s_move_in_flight) {
        uint32_t end_ms     = now_ms();
        uint32_t elapsed_ms = end_ms - s_move_start_ms;

        if (close_duration_add(s_move_start_ms, end_ms)) {
            ESP_LOGI(TAG, "travelled %u ms (median now %.0f ms)", (unsigned)elapsed_ms,
                     (double)close_duration_get_median_ms());
        } else {
            ESP_LOGW(TAG, "travelled %u ms is outside the accepted 5-60 s window -- ignored", (unsigned)elapsed_ms);
        }
        s_move_in_flight = false;
    }

    watchdog_stop();

    xSemaphoreGive(data_model_mux);
}

void set_window_covering_to_unknown(uint16_t endpoint_id)
{
    if (xSemaphoreTake(data_model_mux, pdMS_TO_TICKS(kLockWaitMs)) != pdTRUE) {
        ESP_LOGE(TAG, "failed to acquire the data model lock -- could not clear the position");
        return;
    }

    NPercent100ths current;
    Attributes::CurrentPositionLiftPercent100ths::Get(endpoint_id, current);
    if (current.IsNull()) {
        /* Nothing has ever been published (boot with no sensor yet): a null
           report costs the whole cover entity, so publish a concrete one. */
        publish_assumed_open(endpoint_id);
    }

    s_position_known  = false;
    s_position_closed = false;
    s_move_in_flight  = false;
    watchdog_stop();

    ESP_LOGW(TAG, "contact sensor unavailable -- internal position unknown, last reported position kept");

    xSemaphoreGive(data_model_mux);
}