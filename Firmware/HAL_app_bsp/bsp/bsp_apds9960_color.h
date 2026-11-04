/*
 * bsp_apds9960_color.h
 *
 *  Created on: 8/10/2026
 *      Author: juanp
 */

#ifndef HAL_APP_BSP_BSP_BSP_APDS9960_COLOR_H_
#define HAL_APP_BSP_BSP_BSP_APDS9960_COLOR_H_

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* I2C Address */
#define APDS9960_ADDRESS (0x39) /**< I2C Address[cite: 1] */
#define APDS9960_I2C_ADDR (APDS9960_ADDRESS << 1) // STM32 8-bit shifted address

/* I2C Registers for Configuration and Color/ALS[cite: 1] */
#define APDS9960_ENABLE  0x80
#define APDS9960_ATIME   0x81
#define APDS9960_WTIME   0x83
#define APDS9960_AILTIL  0x84
#define APDS9960_AILTH   0x85
#define APDS9960_AIHTL   0x86
#define APDS9960_AIHTH   0x87
#define APDS9960_PERS    0x8C
#define APDS9960_CONFIG1 0x8D
#define APDS9960_CONTROL 0x8F
#define APDS9960_CONFIG2 0x90
#define APDS9960_ID      0x92
#define APDS9960_STATUS  0x93
#define APDS9960_CDATAL  0x94
#define APDS9960_CDATAH  0x95
#define APDS9960_RDATAL  0x96
#define APDS9960_RDATAH  0x97
#define APDS9960_GDATAL  0x98
#define APDS9960_GDATAH  0x99
#define APDS9960_BDATAL  0x9A
#define APDS9960_BDATAH  0x9B
#define APDS9960_PCLEAR  0xE5
#define APDS9960_CICLEAR 0xE6
#define APDS9960_AICLEAR 0xE7
#define APDS9960_PICLEAR 0xE5

#define APDS9960_PDATA 	 0x9C // Proximity data register
#define APDS9960_PEN     0x04 // Proximity Enable bit (bit 2)
#define APDS9960_PVALID  0x02 // Proximity Data Valid bit (bit 1)

/* ENABLE Register Bits[cite: 1] */
#define APDS9960_PON  (1 << 0) // Power ON
#define APDS9960_AEN  (1 << 1) // ALS Enable
#define APDS9960_WEN  (1 << 3) // Wait Timer Enable
#define APDS9960_AIEN (1 << 4) // ALS Interrupt Enable
#define APDS9960_PIEN (1 << 5) // proximity Interrupt Enable

/* STATUS Register Bits[cite: 1] */
#define APDS9960_AVALID (1 << 0) // ALS Valid
#define APDS9960_AINT   (1 << 4) // ALS Interrupt
#define APDS9960_CPSAT  (1 << 7) // Clear Photodiode Saturation

/** ADC gain settings[cite: 1] */
typedef enum {
	APDS9960_AGAIN_1X  = 0x00, /**< No gain */
	APDS9960_AGAIN_4X  = 0x01, /**< 4x gain */
	APDS9960_AGAIN_16X = 0x02, /**< 16x gain */
	APDS9960_AGAIN_64X = 0x03  /**< 64x gain */
} apds9960AGain_t;

/** LED drive settings[cite: 1] */
typedef enum {
	APDS9960_LEDDRIVE_100MA = 0x00, /**< 100mA */
	APDS9960_LEDDRIVE_50MA  = 0x01, /**< 50mA */
	APDS9960_LEDDRIVE_25MA  = 0x02, /**< 25mA */
	APDS9960_LEDDRIVE_12MA  = 0x03  /**< 12.5mA */
} apds9960LedDrive_t;

/** LED boost settings[cite: 1] */
typedef enum {
	APDS9960_LEDBOOST_100PCNT = 0x00, /**< 100% */
	APDS9960_LEDBOOST_150PCNT = 0x01, /**< 150% */
	APDS9960_LEDBOOST_200PCNT = 0x02, /**< 200% */
	APDS9960_LEDBOOST_300PCNT = 0x03  /**< 300% */
} apds9960LedBoost_t;

/** COlor struct for color storage */
typedef struct {
	uint16_t red_val;
	uint16_t green_val;
	uint16_t blue_val;
	uint16_t clear_val;
	uint16_t proximity_val;
	volatile bool colorReady_flag;
}color_t;

/* Function Prototypes */
bool APDS9960_Init(uint16_t iTimeMS, apds9960AGain_t aGain);
void APDS9960_Enable(bool en);
void APDS9960_EnableColor(bool en);

/* Configuration Functions */
void APDS9960_SetADCIntegrationTime(uint16_t iTimeMS);
void APDS9960_SetADCGain(apds9960AGain_t gain);
apds9960AGain_t APDS9960_GetADCGain(void);
void APDS9960_SetLED(apds9960LedDrive_t drive, apds9960LedBoost_t boost);

/* Color Reading Functions */
bool APDS9960_ColorDataReady(void);
void APDS9960_GetColorData(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c);
uint16_t APDS9960_CalculateColorTemperature(uint16_t r, uint16_t g, uint16_t b);
uint16_t APDS9960_CalculateLux(uint16_t r, uint16_t g, uint16_t b);
void APDS9960_DetectColor(uint16_t red, uint16_t green, uint16_t blue, volatile uint8_t *color_flag);
/* Interrupt Functions */
void APDS9960_EnableColorInterrupt(void);
void APDS9960_DisableColorInterrupt(void);
void APDS9960_EnableProximityInterrupt(void);
void APDS9960_DisableProximityInterrupt(void);


void APDS9960_AIClearInterrupt(void);
void APDS9960_PClearInterrupt(void);



uint8_t APDS9960_ReadID(void);


void APDS9960_EnableProximity(bool en);
bool APDS9960_ProximityAvailable(void);
uint8_t APDS9960_ReadProximity(uint16_t * proximity);
void APDS9960_SetIntLimits(uint16_t low, uint16_t high);

void APDS9960_SetModeColor(void);
void APDS9960_SetModeProximity(void);
#endif /* HAL_APP_BSP_BSP_BSP_APDS9960_COLOR_H_ */
