/*
 * bsp.h
 *
 * Façade publique du Board Support Package (BSP) pour HAL_95.
 * Fournit une interface unifiée et abstraite d'accès au matériel
 * pour la couche applicative (app/), sans exposer aucun type ou registre STM32.
 *
 * Conforme aux règles d'architecture embarquée (EMBEDDED_ARCHITECTURE_SKILL.md) :
 * - Aucune dépendance matérielle STM32 exposée à l'extérieur
 * - Encapsulation stricte
 * - Zéro allocation dynamique
 */

#ifndef BSP_H_
#define BSP_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- Initialisation générale du matériel --- */
bool bsp_init(void);

/* --- Verrouillage Mutex I2C FreeRTOS (bus_id = 1 ou 3) --- */
bool bsp_i2c_lock(uint8_t bus_id, uint32_t timeout_ms);
void bsp_i2c_unlock(uint8_t bus_id);

/* --- Surveillance périodique / Watchdog & Bluetooth --- */
void bsp_process(void);

/* --- LED STATUS / Heartbeat (PC14) --- */
void bsp_led_status_set(bool on);
void bsp_led_status_toggle(void);

/* --- Moteurs DC (DRV8833 - TIM1 PWM 20 kHz) --- */
void bsp_motors_set_speeds(float left_pct, float right_pct);
void bsp_motors_set_speed_int(int16_t left_pct, int16_t right_pct);
void bsp_motors_get_speeds(int16_t *left_pct, int16_t *right_pct);
void bsp_motors_stop(void);
bool bsp_motors_is_braked(void);
bool bsp_motors_is_fault(void);
void bsp_motors_process(void);

/* --- Encodeurs Quadrature (TIM2 gauche 32-bit / TIM3 droit 16-bit) --- */
void    bsp_encoders_process(void);
int32_t bsp_encoders_get_distance_left_mm(void);
int32_t bsp_encoders_get_distance_right_mm(void);
void    bsp_encoders_get_ticks(int32_t *left_ticks, int32_t *right_ticks);
void    bsp_encoders_reset_all(void);

/* --- Ruban NeoPixel WS2812B (12 LEDs sur TIM4_CH1 + DMA1_CH1) --- */
void bsp_neopixel_set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
void bsp_neopixel_fill(uint8_t r, uint8_t g, uint8_t b);
void bsp_neopixel_clear(void);
bool bsp_neopixel_show(void);
void bsp_neopixel_set_max_brightness(uint8_t max_val);

/* --- Télémétrie de Distance (Double ToF VL53L0X sur I2C1 400 kHz) --- */
bool bsp_tof_acquire(void);
void bsp_tof_read_distances(uint16_t *dist_left_mm, uint16_t *dist_right_mm);
uint16_t bsp_tof_read_center(void);
uint32_t bsp_tof_get_sample_seq(uint8_t sensor_id);

/* --- Capteur de Couleur & Proximité (APDS-9960 sur I2C1 400 kHz) --- */
typedef enum {
    BSP_COLOR_UNKNOWN = 0,
    BSP_COLOR_RED     = 1,
    BSP_COLOR_GREEN   = 2,
    BSP_COLOR_BLUE    = 3,
    BSP_COLOR_WHITE   = 4
} bsp_detected_color_t;

bool                 bsp_color_acquire(void);
bsp_detected_color_t bsp_color_get_dominant(void);
const char*          bsp_color_get_name(bsp_detected_color_t col);
uint16_t             bsp_color_get_proximity(void);
bool                 bsp_color_read_raw(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c, uint16_t *prox);
bsp_detected_color_t bsp_color_classify_differential(uint16_t r_on, uint16_t g_on, uint16_t b_on, uint16_t c_on,
                                                    uint16_t r_off, uint16_t g_off, uint16_t b_off, uint16_t c_off);

/* --- Gestion d'Énergie (BQ25896 + BQ27220 sur I2C3 400 kHz) --- */
bool     bsp_power_process(void);
uint8_t  bsp_power_get_soc(void);
uint16_t bsp_power_get_voltage_mv(void);
int16_t  bsp_power_get_current_ma(void);
bool     bsp_power_is_charging(void);
bool     bsp_power_is_fuel_gauge_ready(void);
bool     bsp_power_is_charger_ready(void);
uint8_t  bsp_get_fault_mask(void);
void     bsp_power_off(void);

/* --- Servomoteur Pince (DMS-MG90 sur PC6 - TIM8_CH1) --- */
void bsp_servo_process(void);
void bsp_servo_set_angle(uint8_t angle_deg);
void bsp_servo_open(void);
void bsp_servo_close(void);
void bsp_servo_sweep(void);
void bsp_servo_relax(void);
uint8_t bsp_servo_get_angle(void);

/* --- Avertisseur Sonore Buzzer (TIM15_CH2 sur PB15) --- */
typedef enum {
    BUZZER_MELODY_NONE = 0,
    BUZZER_MELODY_VICTORY,
    BUZZER_MELODY_TARGET,
    BUZZER_MELODY_ERROR,
    BUZZER_MELODY_IMPERIAL_MARCH,
    BUZZER_MELODY_DAISY_BELL,
    BUZZER_MELODY_MERRY_CHRISTMAS,
    BUZZER_MELODY_REVERSE
} buzzer_melody_id_t;

void bsp_buzzer_beep(uint16_t freq_hz, uint32_t duration_ms);
void bsp_buzzer_play_target_detected(void);
void bsp_buzzer_play_error_alert(void);
void bsp_buzzer_play_victory_jingle(void);
void bsp_buzzer_play_reverse_beep(void);
void bsp_buzzer_play_melody(buzzer_melody_id_t melody);
void bsp_buzzer_stop(void);
void bsp_buzzer_process(void);

/* --- Télémétrie Capteurs Globale & Diagnostic Sous-Systèmes (INFO,...) --- */
void bsp_sensors_send_telemetry(void);

typedef enum {
    BSP_INFO_ALL = 0,
    BSP_INFO_FUEL_GAUGE,
    BSP_INFO_CHARGER,
    BSP_INFO_DRIVER,
    BSP_INFO_TOF,
    BSP_INFO_COLOR,
    BSP_INFO_ENCODERS,
    BSP_INFO_SERVO,
    BSP_INFO_SYSTEM,
    BSP_INFO_HELP
} bsp_info_target_t;

void bsp_info_send(bsp_info_target_t target);

/* --- Bluetooth ESP32-C3 (USART1 DMA 460800 bauds) --- */
void bsp_bt_process(void);
bool bsp_bt_send(const char *msg);
void bsp_bt_printf(const char *fmt, ...);
bool bsp_bt_is_connected(void);
void bsp_bt_register_cmd_callback(void (*cb)(const char *line));
void bsp_bt_send_battery(uint8_t soc_pct, uint16_t voltage_mv, int16_t current_ma, bool is_charging, bool is_braked);
bool bsp_bt_is_manual_color_active(void);
void bsp_bt_get_manual_color_rgb(uint8_t *r, uint8_t *g, uint8_t *b, bool *active);

/* --- Bouton Poussoir Utilisateur (PA10) & Bouton Alimentation nQON (PB14) --- */
bool bsp_user_btn_is_pressed(void);
void bsp_user_btn_process(void);
void bsp_nqon_btn_process(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_H_ */
