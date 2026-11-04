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


	    // 1. Proximity -> Servo mapping (0..255 -> 0..180 deg)
	    uint16_t prox = bsp_APDS9960_getProximity();

	    // Scale 0..255 to 0..180
	    app->SERVO_angle = (prox * 180) / 255;
	    bsp_SERVO_SetAngle((uint8_t)app->SERVO_angle);

	    // 2. Color

	    switch (app->ADPS_detectedColor) {
	        case 1: r = 70; g = 0;  b = 0;  break; // Red
	        case 2: r = 0;  g = 70; b = 0;  break; // Green
	        case 3: r = 0;  g = 0;  b = 70; break; // Blue
	        default: r = 30; g = 30; b = 30; break;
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


