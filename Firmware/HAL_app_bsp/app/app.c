/*
 * app.c
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */
#include "app.h"

static uint8_t s_current_led = 0;

void app_init(app_t *app) {
	app->last_tick = 0;
	app->SERVO_angle = 0;
	app->ADPS_detectedColor = bsp_APDS9960_getDetectColor();
}

void app_process(app_t *app) {
	uint32_t tick = bsp_get_tick_ms();

	app->ADPS_detectedColor = bsp_APDS9960_getDetectColor();

	uint8_t r = 0;
	uint8_t g = 0;
	uint8_t b = 0;

	// ---------------------
	if (tick - app->last_tick >= 100) {
		app->last_tick = tick;

		// 1. ToF Distance -> Servo | 50mm -> 180 deg, 400mm -> 0 deg
		app->tof_distance_mm = bsp_TOF_getDistance();
		if (app->tof_distance_mm <= 50) {
			app->SERVO_angle = 180;
		} else if (app->tof_distance_mm >= 400) {
			app->SERVO_angle = 0;
		} else {
			app->SERVO_angle = 180 - ((uint32_t)(app->tof_distance_mm - 50) * 180) / (400 - 50);
		}

		// Command servo hardware
		bsp_SERVO_SetAngle((uint8_t)app->SERVO_angle);

		// 2. Color mapping
		switch (app->ADPS_detectedColor) {
			case 1: r = 70; g = 0;  b = 0;  break; // Red
			case 2: r = 0;  g = 70; b = 0;  break; // Green
			case 3: r = 0;  g = 0;  b = 70; break; // Blue
			default: r = 30; g = 30; b = 30; break; // Inconclusive / White
		}

		// 3. Update Neopixels safely without breaking the loop execution
		if (bsp_neopixel_IsReady()) {
			bsp_neopixel_Clear();
			bsp_neopixel_SetLED(s_current_led, r, g, b);
			bsp_neopixel_Send();

			s_current_led++;
			if (s_current_led >= NEOPIXEL_NUM_LEDS) {
				s_current_led = 0;
			}
		}
	}
}
