/*
 * bsp_servo.h
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */

#ifndef HAL_APP_BSP_BSP_BSP_SERVO_H_
#define HAL_APP_BSP_BSP_BSP_SERVO_H_

#include "main.h"


typedef struct {
	TIM_HandleTypeDef *htim;
	uint32_t channel;
	uint32_t min_pulse; // Minimum pulse width in timer ticks (e.g., 500 for 0.5ms)
	uint32_t max_pulse; // Maximum pulse width in timer ticks (e.g., 2500 for 2.5ms)
} Servo_t;


/*
 * Note: To use a servomotor, the timer must be configured in PWM mode.
 * For a standard 50Hz (20ms) servo signal, the timer should be configured
 * such that its period (ARR) is equivalent to 20ms, and the prescaler (PSC)
 * provides a suitable resolution (e.g., 1us per tick).
 *
 * For example, if system clock is 170MHz:
 * - Prescaler = 170 - 1  (Timer clock = 1MHz, 1 tick = 1us)
 * - Counter Period (ARR) = 20000 - 1 (20ms total period)
 */

/**
 * @brief Initialize the servo motor and start PWM.
 */
void servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel);

/**
 * @brief Set the angle of the servomotor.
 * @param angle Angle in degrees (0 to 180).
 */
void servo_SetAngle(Servo_t *servo, uint8_t angle);

#endif /* HAL_APP_BSP_BSP_BSP_SERVO_H_ */
