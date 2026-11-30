/*
 * app_auton.h
 *
 * Navigation autonome sur terrain 2000 x 1020 mm, scan 360°, évitement ToF,
 * blacklist des pièges, livraison en peigne et geofencing virtuel.
 * Couche APP pure : arithmétique 100% entière, zéro float, zéro malloc.
 */

#ifndef APP_AUTON_H_
#define APP_AUTON_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void    app_auton_start_mission(void);
void    app_auton_step(uint32_t dt_ms);
bool    app_auton_is_can_in_perimeter(uint16_t dist_mm, int16_t sensor_offset_deg);
bool    app_auton_is_reject_cooldown_active(void);
void    app_auton_start_cooldown(uint32_t ms);
void    app_auton_set_trap_sidestep(bool pending);
void    app_auton_resume_explore(void);
void    app_auton_start_deliver(void);
void    app_auton_set_field_size(int32_t length_mm, int32_t width_mm);
void    app_auton_get_field_size(int32_t *length_mm, int32_t *width_mm);

int32_t app_auton_cos_10000(int16_t deg);
int32_t app_auton_sin_10000(int16_t deg);

#ifdef __cplusplus
}
#endif

#endif /* APP_AUTON_H_ */
