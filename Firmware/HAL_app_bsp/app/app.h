/*
 * app.h
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */

#ifndef HAL_APP_BSP_APP_APP_H_
#define HAL_APP_BSP_APP_APP_H_

#include "bsp.h"
#include <stdint.h>
#include <stdbool.h>

// Contains what the app needs to remember
typedef struct {
	// Timer
	uint32_t last_tick;

	// Servo
	uint32_t SERVO_angle;

	// apds9960 Color Sensor
	uint16_t APDS_integrationTimeMs;
	apds9960AGain_t APDS_adcGain;
	uint8_t ADPS_detectedColor;
	color_t myColor;

	// ToF distance
	uint16_t tof_distance_mm;

} app_t;

void app_init(app_t *app);
void app_process(app_t *app);

#endif /* HAL_APP_BSP_APP_APP_H_ */
