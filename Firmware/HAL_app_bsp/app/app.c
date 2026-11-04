/*
 * app.c
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */
#include "app.h"


static uint8_t  s_current_led = 0;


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

	if (tick - app->last_tick >=200) {
		app->last_tick = tick;

		switch (app->ADPS_detectedColor) {
		case 1:
			app->SERVO_angle = 45;
			r = 70;
			g = 0;
			b = 0;

			break;
		case 2:
			app->SERVO_angle = 90;
			r = 0;
			g = 70;
			b = 0;

			break;
		case 3:
			app->SERVO_angle = 180;
			r = 0;
			g = 0;
			b = 70;

			break;
		default:
			app->SERVO_angle = 0;
			r = 70;
			g = 70;
			b = 70;
		}
		// Command hardware directly
		bsp_SERVO_SetAngle(app->SERVO_angle);


		if (!bsp_neopixel_IsReady())
		{
			return;
		}

		bsp_neopixel_Clear();
		bsp_neopixel_SetLED(s_current_led, r, g, b);


		bsp_neopixel_Send();
		s_current_led++;
		if (s_current_led >= NEOPIXEL_NUM_LEDS)
		{
			s_current_led = 0;
		}

	}

}


