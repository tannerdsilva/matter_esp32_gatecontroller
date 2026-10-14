/*
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include <esp_log.h>

#include <esp_matter.h>
#include <esp_matter_console.h>

#include "bsp/esp-bsp.h"

#include "driver/gpio.h"

#include <app_priv.h>
#include <app_reset.h>

#include "wcman.h"

static const char *TAG = "DRIVER";
static const char *TAG_APP_DRIVER = "APP_DRIVER";

/* Momentary dry contact that drives the gate controller. */
#define MOTOR_RELAY_GPIO        GPIO_NUM_1
#define MOTOR_RELAY_PULSE_MS    500

/* -------------------------------------------------------------------------- */
/* Motor relay                                                                */
/* -------------------------------------------------------------------------- */

static esp_timer_handle_t s_motor_timer = NULL;

/* timer callback: turns relay OFF after pulse duration */
static void motor_timer_callback(void *arg) {
	(void)arg;
	gpio_set_level(MOTOR_RELAY_GPIO, 0);
}

/* initialize motor relay GPIO and create the timer */
void motor_relay_init(void) {
	// gpio config
	gpio_config_t io_conf = {
		.pin_bit_mask		= (1ULL << MOTOR_RELAY_GPIO),
		.mode				= GPIO_MODE_OUTPUT,
		.pull_up_en			= GPIO_PULLUP_DISABLE,
		.pull_down_en		= GPIO_PULLDOWN_DISABLE,
		.intr_type			= GPIO_INTR_DISABLE,
	};
	ESP_ERROR_CHECK(gpio_config(&io_conf));
	// set the initial gpio level to zero
	gpio_set_level(MOTOR_RELAY_GPIO, 0);
	// create the timer that will enable the nonblocking async relay toggles
	esp_timer_create_args_t timer_cfg = {
		.callback	= motor_timer_callback,
		.name		= "relay_toggle_timer",
	};
	ESP_ERROR_CHECK(esp_timer_create(&timer_cfg, &s_motor_timer));
	ESP_LOGI(TAG_APP_DRIVER, "relay toggle output initialized on GPIO %d (%d ms toggle configured)", MOTOR_RELAY_GPIO, MOTOR_RELAY_PULSE_MS);
}

/*
   Start a non-blocking motor pulse: HIGH now, LOW after the pulse duration.

   Callers must hold data_model_mux and must have passed the debounce check -
   two pulses inside the debounce window would otherwise collapse into one long
   pulse and the gate controller would not see a second edge.
*/
void motor_relay_toggle_async(void) {
	if (!s_motor_timer) {
		ESP_LOGE(TAG_APP_DRIVER, "relay timer not initialized, pulse dropped");
		return;
	}
	gpio_set_level(MOTOR_RELAY_GPIO, 1);
	esp_timer_start_once(s_motor_timer, MOTOR_RELAY_PULSE_MS * 1000ULL);
	ESP_LOGI(TAG_APP_DRIVER, "motor relay pulsed (%d ms)", MOTOR_RELAY_PULSE_MS);
}

/* -------------------------------------------------------------------------- */
/* Button                                                                     */
/* -------------------------------------------------------------------------- */

static void app_driver_button_toggle_cb(void *arg, void *data) {
	(void)arg;
	(void)data;

	/* Same path as a Matter UpOrOpen/DownOrClose: wcman decides, predicts the
	   direction and arms the watchdog. */
	gate_controller_button_press();
}

app_driver_handle_t app_driver_switch_init() {
	motor_relay_init();

	button_handle_t btns[BSP_BUTTON_NUM];
	ESP_ERROR_CHECK(bsp_iot_button_create(btns, NULL, BSP_BUTTON_NUM));
	ESP_ERROR_CHECK(iot_button_register_cb(btns[0], BUTTON_PRESS_DOWN, NULL, app_driver_button_toggle_cb, NULL));

	ESP_LOGI(TAG, "APP DRIVER INITIALIZED");
	return (app_driver_handle_t)btns[0];
}