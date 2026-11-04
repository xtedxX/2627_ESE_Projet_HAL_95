/*
 * apds9960_color.c
 *
 *  Created on: 28/09/2026
 *      Author: juanp
 */

#include "bsp_apds9960_color.h"
#include "i2c.h" // Include your STM32 HAL I2C header here
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Helper functions for I2C Read/Write */
static void write8(uint8_t reg, uint8_t value) {
	HAL_I2C_Mem_Write(&hi2c1, APDS9960_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

static uint8_t read8(uint8_t reg) {
	uint8_t ret;
	HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &ret, 1, 100);
	return ret;
}

static uint16_t read16R(uint8_t reg) {
	uint8_t ret[2];
	HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, ret, 2, 100);
	return (ret[1] << 8) | ret[0]; // Little endian reconstruction
}

/*
 * Force the color interrupt to trigger on every cycle by violating limits
 */
void APDS9960_SetIntLimits(uint16_t low, uint16_t high) {
    write8(APDS9960_AILTIL, low & 0xFF);
    write8(APDS9960_AILTH, (low >> 8) & 0xFF);
    write8(APDS9960_AIHTL, high & 0xFF);
    write8(APDS9960_AIHTH, (high >> 8) & 0xFF);
}

/*
 * Initializes the device, verifies ID, and sets default color config
 */
bool APDS9960_Init(uint16_t iTimeMS, apds9960AGain_t aGain) {
	uint8_t id = read8(APDS9960_ID);
	if (id != 0xAB) {
		return false;
	}

	APDS9960_Enable(false);
	HAL_Delay(10);

	APDS9960_SetADCIntegrationTime(iTimeMS);
	APDS9960_SetADCGain(aGain);

	/* Force the interrupt to fire on every cycle by crossing thresholds */
	APDS9960_SetIntLimits(0xFFFF, 0x0000);

	APDS9960_EnableProximityInterrupt();
	APDS9960_EnableColorInterrupt();
	APDS9960_AIClearInterrupt();


	APDS9960_Enable(true);
	HAL_Delay(10);

	APDS9960_EnableColor(true);
	APDS9960_EnableProximity(true);


	return true;
}

void APDS9960_Enable(bool en) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	if (en) {
		enable_reg |= APDS9960_PON;
	} else {
		enable_reg &= ~APDS9960_PON;
	}
	write8(APDS9960_ENABLE, enable_reg);
}

void APDS9960_EnableColor(bool en) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	if (en) {
		enable_reg |= APDS9960_AEN;
	} else {
		enable_reg &= ~APDS9960_AEN;
	}
	write8(APDS9960_ENABLE, enable_reg);
}

/*
 * Signal from the photodiode array accumulates for a period of time set by
 * the value in ATIME before the results are placed into the RGBCDATA registers.
 */
void APDS9960_SetADCIntegrationTime(uint16_t iTimeMS) {
	float temp = iTimeMS;
	temp /= 2.78f;
	temp = 256.0f - temp;
	if (temp > 255.0f) temp = 255.0f;
	if (temp < 0.0f) temp = 0.0f;

	write8(APDS9960_ATIME, (uint8_t)temp);
}

/*
 * Gain is adjustable from 1x to 64x, and is determined by the setting of CONTROL<AGAIN>.
 */
void APDS9960_SetADCGain(apds9960AGain_t gain) {
	uint8_t control_reg = read8(APDS9960_CONTROL);
	control_reg &= 0xFC; // Clear the lower 2 bits (AGAIN)
	control_reg |= gain;
	write8(APDS9960_CONTROL, control_reg);
}

apds9960AGain_t APDS9960_GetADCGain(void) {
	return (apds9960AGain_t)(read8(APDS9960_CONTROL) & 0x03);
}

void APDS9960_SetLED(apds9960LedDrive_t drive, apds9960LedBoost_t boost) {
	uint8_t config2_reg = read8(APDS9960_CONFIG2);
	config2_reg &= 0xCF; // Clear LED_BOOST bits (bits 4:5)
	config2_reg |= (boost << 4);
	write8(APDS9960_CONFIG2, config2_reg);

	uint8_t control_reg = read8(APDS9960_CONTROL);
	control_reg &= 0x3F; // Clear LDRIVE bits (bits 6:7)
	control_reg |= (drive << 6);
	write8(APDS9960_CONTROL, control_reg);
}

/*
 * AVALID is automatically reset whenever any of C,R,G,B-DATA registers are read.
 */
bool APDS9960_ColorDataReady(void) {
	return (read8(APDS9960_STATUS) & APDS9960_AVALID) != 0;
}

void APDS9960_GetColorData(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c) {
	uint8_t buf[8];
	// Burst read starting from CDATAL ensures consistency across all channels
	HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, APDS9960_CDATAL, I2C_MEMADD_SIZE_8BIT, buf, 8, 100);

	*c = (buf[1] << 8) | buf[0];
	*r = (buf[3] << 8) | buf[2];
	*g = (buf[5] << 8) | buf[4];
	*b = (buf[7] << 8) | buf[6];
}

/*
 * RGBC results can be used to calculate ambient light levels (i.e. Lux) and color temperature.
 */
uint16_t APDS9960_CalculateColorTemperature(uint16_t r, uint16_t g, uint16_t b) {
	float X, Y, Z;
	float xc, yc;
	float n;
	float cct;

	X = (-0.14282f * r) + (1.54924f * g) + (-0.95641f * b);
	Y = (-0.32466f * r) + (1.57837f * g) + (-0.73191f * b);
	Z = (-0.68202f * r) + (0.77073f * g) + (0.56332f * b);

	if ((X + Y + Z) == 0.0f) return 0;

	xc = X / (X + Y + Z);
	yc = Y / (X + Y + Z);
	n = (xc - 0.3320f) / (0.1858f - yc);

	cct = (449.0f * powf(n, 3)) + (3525.0f * powf(n, 2)) + (6823.3f * n) + 5520.33f;
	return (uint16_t)cct;
}

uint16_t APDS9960_CalculateLux(uint16_t r, uint16_t g, uint16_t b) {
	float illuminance = (-0.32466f * r) + (1.57837f * g) + (-0.73191f * b);
	if (illuminance < 0.0f) illuminance = 0.0f;
	return (uint16_t)illuminance;
}

extern UART_HandleTypeDef hlpuart1;

/* Added volatile to the pointer to fix compiler warnings in FreeRTOS */
void APDS9960_DetectColor(uint16_t red, uint16_t green, uint16_t blue, volatile uint8_t *color_flag) {

	char uart_buf[64];

	if (red > green && red > blue) {
		snprintf(uart_buf, sizeof(uart_buf), "Detected Color: RED\r\n");
		*color_flag = 1;
	} else if (green > red && green > blue) {
		snprintf(uart_buf, sizeof(uart_buf), "Detected Color: GREEN\r\n");
		*color_flag = 2;
	} else if (blue > red && blue > green) {
		snprintf(uart_buf, sizeof(uart_buf), "Detected Color: BLUE\r\n");
		*color_flag = 3;
	} else {
		snprintf(uart_buf, sizeof(uart_buf), "Detected Color: INCONCLUSIVE\r\n");
		*color_flag = 0;
	}

	HAL_UART_Transmit(&hlpuart1, (uint8_t*)uart_buf, strlen(uart_buf), 100);
}


/*
 * The AIEN bit must be set for AINT to assert a hardware interrupt on the INT pin.
 */
void APDS9960_EnableColorInterrupt(void) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	enable_reg |= APDS9960_AIEN;
	write8(APDS9960_ENABLE, enable_reg);
}

void APDS9960_DisableColorInterrupt(void) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	enable_reg &= ~APDS9960_AIEN;
	write8(APDS9960_ENABLE, enable_reg);
}

void APDS9960_EnableProximityInterrupt(void) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	enable_reg |= APDS9960_PIEN;
	write8(APDS9960_ENABLE, enable_reg);
}

void APDS9960_DisableProximityInterrupt(void) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	enable_reg &= ~APDS9960_PIEN;
	write8(APDS9960_ENABLE, enable_reg);
}


/*
 * The Nuclear Clear: 0xE6 (CICLEAR) clears Color, Proximity, and Saturation
 * interrupts simultaneously. Must use Master_Transmit to send exactly 2 bytes.
 */
void APDS9960_AIClearInterrupt(void) {
	uint8_t reg = APDS9960_AICLEAR; // 0xE7: clears ALL non-gesture interrupts (AINT + PINT + CPSAT)
	HAL_I2C_Master_Transmit(&hi2c1, APDS9960_I2C_ADDR, &reg, 1, 100);
}

/*
 * Proximity Clear: 0xE5 (PICLEAR).
 * (Note: If using AIClearInterrupt with 0xE6, this is technically redundant, but fixed here for safety).
 */
void APDS9960_PClearInterrupt(void) {
	uint8_t reg = 0xE5;
	HAL_I2C_Master_Transmit(&hi2c1, APDS9960_I2C_ADDR, &reg, 1, 100);
}


uint8_t APDS9960_ReadID(void) {

	uint8_t id = 0x00; // Default to 0 so we know if the read fails completely

	// Attempt to read the ID register (0x92)
	if (HAL_I2C_Mem_Read(&hi2c1, APDS9960_I2C_ADDR, APDS9960_ID, I2C_MEMADD_SIZE_8BIT, &id, 1, 100) != HAL_OK) {
		return 0xFF; // Return 0xFF to indicate an I2C bus error (NACK or timeout)
	}

	return id;
}


void APDS9960_EnableProximity(bool en) {
	uint8_t enable_reg = read8(APDS9960_ENABLE);
	if (en) {
		enable_reg |= APDS9960_PEN; // Turn on bit 2
	} else {
		enable_reg &= ~APDS9960_PEN; // Turn off bit 2
	}
	write8(APDS9960_ENABLE, enable_reg);
}

bool APDS9960_ProximityAvailable(void) {
	// Check if the PVALID bit is set in the STATUS register
	return (read8(APDS9960_STATUS) & APDS9960_PVALID) != 0;
}


uint8_t APDS9960_ReadProximity(uint16_t * proximity) {

	char uart_buf[64];
	uint8_t r = read8(APDS9960_PDATA);

	*proximity = r;

	snprintf(uart_buf, sizeof(uart_buf), "Proximity: %u\r\n",*proximity);
	HAL_UART_Transmit(&hlpuart1, (uint8_t*)uart_buf, strlen(uart_buf), 100);

	return (r); // Inverts the value so a higher number means the object is closer
}
