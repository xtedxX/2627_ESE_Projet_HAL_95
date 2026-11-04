/*
 * bsp_servo.c
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */

#include "bsp_servo.h"

void servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel) {
    if (servo == NULL || htim == NULL) {
        return;
    }

    servo->htim = htim;
    servo->channel = channel;

    // With Prescaler = 170, the timer ticks every 1us.
    // 1.0ms = 1000 ticks (0 degrees)
    // 2.0ms = 2000 ticks (180 degrees)
    servo->min_pulse = 1000;
    servo->max_pulse = 2000;

    // Start PWM signal
    HAL_TIM_PWM_Start(servo->htim, servo->channel);
}

void servo_SetAngle(Servo_t *servo, uint8_t angle) {
    if (servo == NULL) {
        return;
    }

    // Limit angle to 0 - 180 degrees
    if (angle > 180) {
        angle = 180;
    }

    // Map the angle (0-180) to the pulse width range (min_pulse to max_pulse)
    uint32_t pulse = servo->min_pulse + ((servo->max_pulse - servo->min_pulse) * angle) / 180;

    // Set the compare register for the corresponding channel
    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse);
}
