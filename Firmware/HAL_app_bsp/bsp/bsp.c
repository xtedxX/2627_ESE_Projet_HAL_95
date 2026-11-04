/*
 * bsp.c
 *
 *  Created on: 7/10/2026
 *      Author: juanp
 */
#include "bsp.h"
#include "main.h"

extern TIM_HandleTypeDef htim8;

// Singleton of context struct
bsp_ctx_t bsp_ctx;

void bsp_init(void){

	// Initialize hardware settings
	bsp_ctx.myServo.htim = &htim8;
	bsp_ctx.myServo.channel = TIM_CHANNEL_1;

	bsp_ctx.myColor.blue_val = 0;
	bsp_ctx.myColor.red_val = 0;
	bsp_ctx.myColor.green_val = 0;
	bsp_ctx.myColor.clear_val = 0;
	bsp_ctx.bsp_APDS_integrationTimeMs = 27;
	bsp_ctx.bsp_APDS_adcGain = APDS9960_AGAIN_16X;


	// Servo init
	servo_Init(&bsp_ctx.myServo, bsp_ctx.myServo.htim, bsp_ctx.myServo.channel);
	APDS9960_Init(bsp_ctx.bsp_APDS_integrationTimeMs, bsp_ctx.bsp_APDS_adcGain);
	bsp_neopixel_Init();


}

void bsp_process(void){
	bsp_APDS9960_DetectColor(bsp_ctx.myColor);
	//	bsp_APDS9960_DetectProximity(bsp_ctx.myColor);

}

// Actual direct functions used by the app
uint32_t bsp_get_tick_ms(void) {
	return HAL_GetTick();
}

void bsp_SERVO_SetAngle(uint8_t angle) {
	servo_SetAngle(&bsp_ctx.myServo, angle);
}



void bsp_APDS9960_DetectColor(color_t myColor){

    if(bsp_ctx.myColor.colorReady_flag)
    {
        /* 1. Clear flag IMMEDIATELY so we don't miss new interrupts */
        bsp_ctx.myColor.colorReady_flag = false;

        /* 2. Read Color */
        APDS9960_GetColorData(&bsp_ctx.myColor.red_val, &bsp_ctx.myColor.green_val, &bsp_ctx.myColor.blue_val, &bsp_ctx.myColor.clear_val);
        APDS9960_DetectColor(bsp_ctx.myColor.red_val, bsp_ctx.myColor.green_val, bsp_ctx.myColor.blue_val, &bsp_ctx.bsp_ADPS_detectedColor);

        /* 3. Read Proximity opportunistically */
        APDS9960_ReadProximity(&bsp_ctx.myColor.proximity_val);

        /* 4. Execute Hardware Interrupt Clear (Sends STOP condition) */
        APDS9960_AIClearInterrupt();
    }
}

uint8_t bsp_APDS9960_getDetectColor(void){
	return bsp_ctx.bsp_ADPS_detectedColor;
}

uint16_t bsp_APDS9960_getProximity(void){
	return bsp_ctx.myColor.proximity_val;
}

// Callbacks
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == GPIO_PIN_5) {
		bsp_ctx.myColor.colorReady_flag = true;
	}
}

