/*
 * app_interface.h
 *
 * Interface Homme-Machine embarquée : OLED SBC-OLED01, anneau NeoPixel
 * et gestion du bouton utilisateur PA10.
 */

#ifndef APP_INTERFACE_H_
#define APP_INTERFACE_H_

#include "FreeRTOS.h"
#include "task.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_interface_oled_step(uint8_t anim_tick, TickType_t boot_until);
uint32_t app_interface_neopixel_step(uint8_t *led_idx, uint8_t *color_idx);

void app_interface_handle_btn_click(void);
void app_interface_handle_btn_long(void);
void app_interface_abort_mission_ui(void);
void app_interface_start_prelaunch_mask(uint8_t mask);
void app_interface_set_datetime(uint8_t hour, uint8_t min, uint8_t sec,
                                uint8_t day, uint8_t month, uint16_t year);

typedef enum {
    RING_ANIM_NONE = 0,
    RING_ANIM_CHASE,
    RING_ANIM_RAINBOW,
    RING_ANIM_HAL_PULSE,
    RING_ANIM_GYRO,
    RING_ANIM_SPARKLE,
    RING_ANIM_CYBER,
    RING_ANIM_SMILEY
} app_ring_anim_t;

void app_interface_set_ring_anim(app_ring_anim_t mode, uint8_t r, uint8_t g, uint8_t b);

#ifdef __cplusplus
}
#endif

#endif /* APP_INTERFACE_H_ */
