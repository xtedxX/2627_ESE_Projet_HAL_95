/*
 * bsp.c
 *
 * Implémentation de la façade publique du Board Support Package (BSP) pour HAL_95.
 * Fédère l'ensemble des drivers de périphériques matériels STM32CubeMX HAL.
 */

#include "bsp.h"
#include "main.h"
#include "usart.h"
#include "bsp_drv8833.h"
#include "bsp_encoder.h"
#include "bsp_neopixel.h"
#include "bsp_charger.h"
#include "bsp_fuel_gauge.h"
#include "bsp_tof.h"
#include "bsp_apds9960_color.h"
#include "bsp_esp32_bt.h"
#include "bsp_servo.h"
#include "bsp_buzzer.h"
#include "bsp_oled.h"
#include "app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <stdio.h>
#include <stdarg.h>

/* Mutex pour protéger le bus I2C1 (Double ToF + APDS-9960) */
static SemaphoreHandle_t s_i2c1_mutex = NULL;
/* Mutex pour protéger le bus I2C3 (BQ25896 + BQ27220) */
static SemaphoreHandle_t s_i2c3_mutex = NULL;

bool bsp_init(void) {
    bool ok = true;

    /* 1. Création des Mutex FreeRTOS pour sécuriser les bus I2C partagés */
    s_i2c1_mutex = xSemaphoreCreateMutex();
    s_i2c3_mutex = xSemaphoreCreateMutex();
    configASSERT(s_i2c1_mutex != NULL);
    configASSERT(s_i2c3_mutex != NULL);

    /* 2. Initialisation des moteurs et encodeurs */
    if (!bsp_drv8833_Init()) {
        ok = false;
    }

    if (!bsp_encoder_Init()) {
        ok = false;
    }

    /* 3. Initialisation du ruban NeoPixel */
    bsp_neopixel_Init();

    /* 4. Initialisation de la gestion d'alimentation (I2C3) */
    bsp_charger_Init();
    bsp_fuel_gauge_Init();

    /* 5. Initialisation des capteurs optiques (I2C1) */
    bsp_tof_Init();
    bsp_color_Init();

    /* 6. Initialisation de la communication série Bluetooth ESP32-C3 (USART1 DMA) */
    bsp_esp32_bt_init(&huart1);

    /* 7. Pilotes conditionnels (Servo pince & Buzzer) */
    bsp_servo_Init();
    bsp_buzzer_Init();

    /* 8. Initialisation de l'écran OLED SBC-OLED01 (auto-détection 0x3C/0x3D sur I2C1/I2C3) */
    if (bsp_oled_Init()) {
        bsp_oled_DrawBootSplash();
    }

    return ok;
}

bool bsp_i2c_lock(uint8_t bus_id, uint32_t timeout_ms) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return true;
    }
    SemaphoreHandle_t mtx = (bus_id == 3U) ? s_i2c3_mutex : s_i2c1_mutex;
    if (mtx == NULL) {
        return false;
    }
    return (xSemaphoreTake(mtx, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}

void bsp_i2c_unlock(uint8_t bus_id) {
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return;
    }
    SemaphoreHandle_t mtx = (bus_id == 3U) ? s_i2c3_mutex : s_i2c1_mutex;
    if (mtx != NULL) {
        xSemaphoreGive(mtx);
    }
}

void bsp_process(void) {
    /* Traitement continu du flux Bluetooth (dépilement buffer circulaire DMA) */
    bsp_esp32_bt_process();

    /* Traitement du buzzer piezo (séquenceur musical et extinction minutée) */
    bsp_buzzer_Process();

    /* Rafraîchissement encodeurs et surveillance watchdog moteur */
    bsp_encoder_Process();
    bsp_drv8833_Process();

    /* Rafraîchissement capteurs et jauge */
    bsp_tof_Process();
    bsp_color_Process();
    bsp_charger_Process();
    bsp_fuel_gauge_Process();
}

void bsp_led_status_set(bool on) {
    HAL_GPIO_WritePin(STATUS_GPIO_Port, STATUS_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bsp_led_status_toggle(void) {
    HAL_GPIO_TogglePin(STATUS_GPIO_Port, STATUS_Pin);
}

#define MOTOR_RAMP_STEP_PCT 4

static int16_t s_motor_target_l = 0;
static int16_t s_motor_target_r = 0;
static int16_t s_motor_curr_l   = 0;
static int16_t s_motor_curr_r   = 0;

static int16_t prv_ramp_step(int16_t curr, int16_t target) {
    if (curr < target) {
        int16_t next = (int16_t)(curr + MOTOR_RAMP_STEP_PCT);
        return (next > target) ? target : next;
    } else if (curr > target) {
        int16_t next = (int16_t)(curr - MOTOR_RAMP_STEP_PCT);
        return (next < target) ? target : next;
    }
    return curr;
}

void bsp_motors_set_speeds(float left_pct, float right_pct) {
    bsp_motors_set_speed_int((int16_t)left_pct, (int16_t)right_pct);
}

void bsp_motors_set_speed_int(int16_t left_pct, int16_t right_pct) {
    if (left_pct > 100) left_pct = 100;
    if (left_pct < -100) left_pct = -100;
    if (right_pct > 100) right_pct = 100;
    if (right_pct < -100) right_pct = -100;
    s_motor_target_l = left_pct;
    s_motor_target_r = right_pct;
}

void bsp_motors_get_speeds(int16_t *left_pct, int16_t *right_pct) {
    drv8833_status_t st;
    bsp_drv8833_GetStatus(&st);
    if (left_pct != NULL)  *left_pct  = st.speed_left_pct;
    if (right_pct != NULL) *right_pct = st.speed_right_pct;
}

void bsp_motors_stop(void) {
    s_motor_target_l = 0;
    s_motor_target_r = 0;
    s_motor_curr_l   = 0;
    s_motor_curr_r   = 0;
    bsp_drv8833_StopAll(DRV8833_STOP_BRAKE);
}

bool bsp_motors_is_braked(void) {
    return bsp_drv8833_IsBraked();
}

bool bsp_motors_is_fault(void) {
    return bsp_drv8833_IsFault();
}

void bsp_motors_process(void) {
    if (s_motor_curr_l != s_motor_target_l || s_motor_curr_r != s_motor_target_r) {
        s_motor_curr_l = prv_ramp_step(s_motor_curr_l, s_motor_target_l);
        s_motor_curr_r = prv_ramp_step(s_motor_curr_r, s_motor_target_r);
        bsp_drv8833_SetSpeeds(s_motor_curr_l, s_motor_curr_r);
    }
    bsp_drv8833_Process();
}

void bsp_encoders_process(void) {
    bsp_encoder_Process();
}

int32_t bsp_encoders_get_distance_left_mm(void) {
    return bsp_encoder_GetDistanceMm(ENCODER_LEFT);
}

int32_t bsp_encoders_get_distance_right_mm(void) {
    return bsp_encoder_GetDistanceMm(ENCODER_RIGHT);
}

void bsp_encoders_reset_all(void) {
    bsp_encoder_ResetAll();
}

void bsp_encoders_get_ticks(int32_t *left_ticks, int32_t *right_ticks) {
    if (left_ticks != NULL)  *left_ticks  = (int32_t)bsp_encoder_GetTicks(ENCODER_LEFT);
    if (right_ticks != NULL) *right_ticks = (int32_t)bsp_encoder_GetTicks(ENCODER_RIGHT);
}

void bsp_neopixel_set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b) {
    bsp_neopixel_SetLED(index, r, g, b);
}

void bsp_neopixel_fill(uint8_t r, uint8_t g, uint8_t b) {
    bsp_neopixel_Fill(r, g, b);
}

void bsp_neopixel_clear(void) {
    bsp_neopixel_Clear();
}

bool bsp_neopixel_show(void) {
    return bsp_neopixel_Send();
}

void bsp_neopixel_set_max_brightness(uint8_t max_val) {
    bsp_neopixel_SetMaxBrightness(max_val);
}

bool bsp_tof_acquire(void) {
    bool ok = false;
    if (s_i2c1_mutex != NULL && xSemaphoreTake(s_i2c1_mutex, pdMS_TO_TICKS(45)) == pdTRUE) {
        bsp_tof_Process();
        xSemaphoreGive(s_i2c1_mutex);
        ok = true;
    }
    return ok;
}

void bsp_tof_read_distances(uint16_t *dist_left_mm, uint16_t *dist_right_mm) {
    if (dist_left_mm != NULL) {
        *dist_left_mm = bsp_tof_GetDistanceLeft();
    }
    if (dist_right_mm != NULL) {
        *dist_right_mm = bsp_tof_GetDistanceRight();
    }
}

uint16_t bsp_tof_read_center(void) {
    return bsp_tof_GetDistanceCenter();
}

uint32_t bsp_tof_get_sample_seq(uint8_t sensor_id) {
    return bsp_tof_GetSampleSeq((tof_id_t)sensor_id);
}

bool bsp_color_acquire(void) {
    bool ok = false;
    if (s_i2c1_mutex != NULL && xSemaphoreTake(s_i2c1_mutex, pdMS_TO_TICKS(45)) == pdTRUE) {
        bsp_color_Process();
        xSemaphoreGive(s_i2c1_mutex);
        ok = true;
    }
    return ok;
}

bsp_detected_color_t bsp_color_get_dominant(void) {
    detected_color_t col = bsp_color_GetColor();
    switch (col) {
        case COLOR_RED:   return BSP_COLOR_RED;
        case COLOR_GREEN: return BSP_COLOR_GREEN;
        case COLOR_BLUE:  return BSP_COLOR_BLUE;
        case COLOR_WHITE: return BSP_COLOR_WHITE;
        default:          return BSP_COLOR_UNKNOWN;
    }
}

const char* bsp_color_get_name(bsp_detected_color_t col) {
    switch (col) {
        case BSP_COLOR_RED:   return "ROUGE";
        case BSP_COLOR_GREEN: return "VERT";
        case BSP_COLOR_BLUE:  return "BLEU";
        case BSP_COLOR_WHITE: return "BLANC";
        default:              return "INCONNU";
    }
}

uint16_t bsp_color_get_proximity(void) {
    return bsp_color_GetProximity();
}

bool bsp_color_read_raw(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c, uint16_t *prox) {
    bool ok = false;
    if (s_i2c1_mutex != NULL && xSemaphoreTake(s_i2c1_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        ok = bsp_color_ReadRawDirect(r, g, b, c, prox);
        xSemaphoreGive(s_i2c1_mutex);
    }
    return ok;
}

bsp_detected_color_t bsp_color_classify_differential(uint16_t r_on, uint16_t g_on, uint16_t b_on, uint16_t c_on,
                                                    uint16_t r_off, uint16_t g_off, uint16_t b_off, uint16_t c_off) {
    detected_color_t col = bsp_color_ClassifyDifferential(r_on, g_on, b_on, c_on, r_off, g_off, b_off, c_off);
    switch (col) {
        case COLOR_RED:   return BSP_COLOR_RED;
        case COLOR_GREEN: return BSP_COLOR_GREEN;
        case COLOR_BLUE:  return BSP_COLOR_BLUE;
        case COLOR_WHITE: return BSP_COLOR_WHITE;
        default:          return BSP_COLOR_UNKNOWN;
    }
}

bool bsp_power_process(void) {
    bool ok = false;
    if (s_i2c3_mutex != NULL && xSemaphoreTake(s_i2c3_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        bsp_charger_Process();
        bsp_fuel_gauge_Process();
        xSemaphoreGive(s_i2c3_mutex);
        ok = true;
    }
    return ok;
}

uint8_t bsp_power_get_soc(void) {
    bsp_fuel_gauge_status_t st;
    bsp_fuel_gauge_GetStatus(&st);
    return st.soc_pct;
}

uint16_t bsp_power_get_voltage_mv(void) {
    bsp_fuel_gauge_status_t st;
    bsp_fuel_gauge_GetStatus(&st);
    return st.voltage_mv;
}

int16_t bsp_power_get_current_ma(void) {
    bsp_fuel_gauge_status_t st;
    bsp_fuel_gauge_GetStatus(&st);
    return st.current_ma;
}

bool bsp_power_is_charging(void) {
    bsp_charger_status_t st;
    bsp_charger_GetStatus(&st);
    /* En charge si alimentation externe VBUS présente (câble USB branché au stand),
     * ou cycle de charge actif/terminé, ou courant entrant > 20 mA */
    if (st.vbus_good || st.is_charging || st.is_charge_done) {
        return true;
    }
    return (bsp_power_get_current_ma() > 20);
}

bool bsp_power_is_fuel_gauge_ready(void) {
    return bsp_fuel_gauge_IsReady();
}

bool bsp_power_is_charger_ready(void) {
    return bsp_charger_IsReady();
}

void bsp_power_off(void) {
    /* 3 bips descendants de confirmation d'extinction (880 Hz -> 660 Hz -> 440 Hz) */
    bsp_buzzer_PlayTone(880);
    HAL_Delay(90);
    bsp_buzzer_PlayTone(660);
    HAL_Delay(90);
    bsp_buzzer_PlayTone(440);
    HAL_Delay(120);
    bsp_buzzer_Stop();

    if (s_i2c3_mutex != NULL && xSemaphoreTake(s_i2c3_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        bsp_charger_PowerOff();
        xSemaphoreGive(s_i2c3_mutex);
    } else {
        bsp_charger_PowerOff();
    }
}

bool bsp_user_btn_is_pressed(void) {
    return (HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin) == GPIO_PIN_RESET);
}

void bsp_servo_process(void) {
    bsp_servo_Process();
}

void bsp_servo_set_angle(uint8_t angle_deg) {
    bsp_servo_SetAngle(angle_deg);
}

void bsp_servo_open(void) {
    bsp_servo_GripperOpen();
}

void bsp_servo_close(void) {
    bsp_servo_GripperClose();
}

void bsp_servo_sweep(void) {
    bsp_servo_StartSweep();
}

void bsp_servo_relax(void) {
    bsp_servo_Disable();
}

uint8_t bsp_servo_get_angle(void) {
    return bsp_servo_GetAngle();
}

void bsp_buzzer_beep(uint16_t freq_hz, uint32_t duration_ms) {
    bsp_buzzer_Beep(freq_hz, duration_ms);
}

void bsp_buzzer_play_target_detected(void) {
    bsp_buzzer_PlayTargetDetected();
}

void bsp_buzzer_play_error_alert(void) {
    bsp_buzzer_PlayErrorAlert();
}

void bsp_buzzer_play_victory_jingle(void) {
    bsp_buzzer_PlayVictoryJingle();
}

void bsp_buzzer_play_reverse_beep(void) {
    bsp_buzzer_PlayReverseBeep();
}

void bsp_buzzer_play_melody(buzzer_melody_id_t melody) {
    switch (melody) {
        case BUZZER_MELODY_VICTORY:        bsp_buzzer_PlayVictoryJingle(); break;
        case BUZZER_MELODY_TARGET:         bsp_buzzer_PlayTargetDetected(); break;
        case BUZZER_MELODY_ERROR:          bsp_buzzer_PlayErrorAlert(); break;
        case BUZZER_MELODY_IMPERIAL_MARCH: bsp_buzzer_PlayImperialMarch(); break;
        case BUZZER_MELODY_DAISY_BELL:     bsp_buzzer_PlayDaisyBell(); break;
        case BUZZER_MELODY_MERRY_CHRISTMAS: bsp_buzzer_PlayMerryChristmas(); break;
        case BUZZER_MELODY_REVERSE:        bsp_buzzer_PlayReverseBeep(); break;
        default: break;
    }
}

void bsp_buzzer_stop(void) {
    bsp_buzzer_Stop();
}

void bsp_buzzer_process(void) {
    bsp_buzzer_Process();
}

void bsp_bt_process(void) {
    bsp_esp32_bt_process();
}

void bsp_bt_printf(const char *fmt, ...) {
    if (fmt == NULL) return;
    char buf[128];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (n > 0) {
        bsp_esp32_bt_send(buf);
    }
}

void bsp_bt_register_cmd_callback(void (*cb)(const char *line)) {
    bsp_esp32_bt_register_cmd_callback(cb);
}

void bsp_bt_send_battery(uint8_t soc_pct, uint16_t voltage_mv, int16_t current_ma, bool is_charging, bool is_braked) {
    bsp_esp32_bt_send_battery(soc_pct, voltage_mv, current_ma, is_charging, is_braked);
}

bool bsp_bt_is_manual_color_active(void) {
    return bsp_esp32_bt_is_manual_color_active();
}

void bsp_bt_get_manual_color_rgb(uint8_t *r, uint8_t *g, uint8_t *b, bool *active) {
    bsp_bt_manual_color_t mc;
    bsp_esp32_bt_get_manual_color(&mc);
    if (r != NULL) *r = mc.r;
    if (g != NULL) *g = mc.g;
    if (b != NULL) *b = mc.b;
    if (active != NULL) *active = mc.active;
}

bool bsp_bt_send(const char *msg) {
    return (bsp_esp32_bt_send(msg) == BSP_ESP32_BT_OK);
}

bool bsp_bt_is_connected(void) {
    return (HAL_GPIO_ReadPin(ESP32_C3_STATE_GPIO_Port, ESP32_C3_STATE_Pin) == GPIO_PIN_SET);
}

uint8_t bsp_get_fault_mask(void) {
    uint8_t mask = 0U;
    if (!bsp_fuel_gauge_IsReady() || bsp_power_get_soc() < 15U) {
        mask |= (1U << 0);
    }
    bsp_charger_status_t chg = {0};
    bsp_charger_GetStatus(&chg);
    if (!bsp_charger_IsReady() || chg.fault_reg != 0U) {
        mask |= (1U << 1);
    }
    if (bsp_motors_is_fault()) {
        mask |= (1U << 2);
    }
    if (!bsp_tof_IsReady(TOF_LEFT) || !bsp_tof_IsReady(TOF_CENTER) || !bsp_tof_IsReady(TOF_RIGHT)) {
        mask |= (1U << 3);
    }
    if (!bsp_color_IsReady()) {
        mask |= (1U << 4);
    }
    return mask;
}

void bsp_sensors_send_telemetry(void) {
    uint16_t dist_l = 0, dist_r = 0;
    bsp_tof_read_distances(&dist_l, &dist_r);
    uint16_t dist_c = bsp_tof_read_center();
    uint16_t prox = bsp_color_get_proximity();
    bsp_detected_color_t col = bsp_color_get_dominant();
    const char *col_name = bsp_color_get_name(col);
    color_sensor_data_t cdata;
    bsp_color_GetData(&cdata);
    uint8_t grip_angle = bsp_servo_GetAngle();
    int16_t current_ma = bsp_power_get_current_ma();

    char buf[144];
    snprintf(buf, sizeof(buf), "SENS,D:%u,G:%u,P:%u,C:%s,R:%u,G:%u,B:%u,GRP:%u,I:%d,M:%u\r\n",
             (unsigned int)dist_r, (unsigned int)dist_l,
             (unsigned int)prox, col_name,
             (unsigned int)cdata.red, (unsigned int)cdata.green,
             (unsigned int)cdata.blue,
             (unsigned int)grip_angle,
             (int)current_ma,
             (unsigned int)dist_c);
    bsp_bt_send(buf);
}

void bsp_info_send(bsp_info_target_t target) {
    char buf[160];

    switch (target) {
        case BSP_INFO_FUEL_GAUGE: {
            bsp_fuel_gauge_status_t fg = {0};
            bsp_fuel_gauge_GetStatus(&fg);
            bool rdy = bsp_fuel_gauge_IsReady();
            snprintf(buf, sizeof(buf),
                     "INFO,FG,RDY:%d,SOC:%u,V:%u,I:%d,AVG_I:%d,REM:%u,FULL:%u,T:%d,SOH:%u,CYC:%u,CHG:%d\r\n",
                     rdy ? 1 : 0, (unsigned int)fg.soc_pct, (unsigned int)fg.voltage_mv,
                     (int)fg.current_ma, (int)fg.avg_current_ma,
                     (unsigned int)fg.rem_cap_mah, (unsigned int)fg.full_cap_mah,
                     (int)fg.temp_degc, (unsigned int)fg.soh_pct,
                     (unsigned int)fg.cycle_count, fg.is_charging ? 1 : 0);
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_CHARGER: {
            bsp_charger_status_t chg = {0};
            bsp_charger_GetStatus(&chg);
            bool rdy = bsp_charger_IsReady();
            snprintf(buf, sizeof(buf),
                     "INFO,CHG,RDY:%d,VBAT:%u,VSYS:%u,VBUS:%u,ICHG:%u,VBUS_STAT:%u,CHG_STAT:%u,GOOD:%d,CHG:%d,DONE:%d,FAULT:0x%02X\r\n",
                     rdy ? 1 : 0, (unsigned int)chg.vbat_mv, (unsigned int)chg.vsys_mv,
                     (unsigned int)chg.vbus_mv, (unsigned int)chg.ichg_ma,
                     (unsigned int)chg.vbus_stat, (unsigned int)chg.chrg_stat,
                     chg.vbus_good ? 1 : 0, chg.is_charging ? 1 : 0,
                     chg.is_charge_done ? 1 : 0, (unsigned int)chg.fault_reg);
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_DRIVER: {
            drv8833_status_t drv = {0};
            bsp_drv8833_GetStatus(&drv);
            snprintf(buf, sizeof(buf),
                     "INFO,DRV,EN:%d,FAULT:%d,MOT_L:%d,MOT_R:%d,DECAY:%s,STOP:%s\r\n",
                     drv.enabled ? 1 : 0, drv.fault ? 1 : 0,
                     (int)drv.speed_left_pct, (int)drv.speed_right_pct,
                     (drv.decay_mode == DRV8833_DECAY_SLOW) ? "SLOW" : "FAST",
                     (drv.stop_mode == DRV8833_STOP_BRAKE) ? "BRAKE" : "COAST");
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_TOF: {
            uint16_t dist_l = 0, dist_r = 0;
            bsp_tof_read_distances(&dist_l, &dist_r);
            uint16_t dist_c = bsp_tof_read_center();
            bool rdy_l = bsp_tof_IsReady(TOF_LEFT);
            bool rdy_r = bsp_tof_IsReady(TOF_RIGHT);
            bool rdy_c = bsp_tof_IsReady(TOF_CENTER);
            snprintf(buf, sizeof(buf),
                     "INFO,TOF,L_MM:%u,R_MM:%u,C_MM:%u,L_RDY:%d,R_RDY:%d,C_RDY:%d\r\n",
                     (unsigned int)dist_l, (unsigned int)dist_r, (unsigned int)dist_c,
                     rdy_l ? 1 : 0, rdy_r ? 1 : 0, rdy_c ? 1 : 0);
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_COLOR: {
            color_sensor_data_t cdata = {0};
            bsp_color_GetData(&cdata);
            bsp_detected_color_t col = bsp_color_get_dominant();
            const char *col_name = bsp_color_get_name(col);
            uint16_t prox = bsp_color_get_proximity();
            bool rdy = bsp_color_IsReady();
            snprintf(buf, sizeof(buf),
                     "INFO,COLOR,RDY:%d,PROX:%u,COL:%s,R:%u,G:%u,B:%u,C:%u\r\n",
                     rdy ? 1 : 0, (unsigned int)prox, col_name,
                     (unsigned int)cdata.red, (unsigned int)cdata.green,
                     (unsigned int)cdata.blue, (unsigned int)cdata.clear);
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_ENCODERS: {
            encoder_status_t enc = {0};
            bsp_encoder_GetStatus(&enc);
            snprintf(buf, sizeof(buf),
                     "INFO,ENC,DIST_L:%ld,DIST_R:%ld,TICKS_L:%ld,TICKS_R:%ld,SPD_L:%ld,SPD_R:%ld\r\n",
                     (long)enc.left.distance_mm, (long)enc.right.distance_mm,
                     (long)enc.left.total_ticks, (long)enc.right.total_ticks,
                     (long)enc.left.speed_mm_s, (long)enc.right.speed_mm_s);
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_SERVO: {
            uint8_t angle = bsp_servo_get_angle();
            bool sweep = bsp_servo_IsSweeping();
            snprintf(buf, sizeof(buf),
                     "INFO,SERVO,ANGLE:%u,SWEEP:%d\r\n",
                     (unsigned int)angle, sweep ? 1 : 0);
            bsp_bt_send(buf);
            break;
        }

        case BSP_INFO_HELP:
            bsp_bt_send("INFO,HAL-95,OPTS:FG,CHG,DRV,TOF,COLOR,ENC,SERVO,SYS,ALL\r\n");
            break;

        case BSP_INFO_ALL:
            bsp_info_send(BSP_INFO_HELP);
            bsp_info_send(BSP_INFO_FUEL_GAUGE);
            bsp_info_send(BSP_INFO_CHARGER);
            bsp_info_send(BSP_INFO_DRIVER);
            bsp_info_send(BSP_INFO_TOF);
            bsp_info_send(BSP_INFO_COLOR);
            bsp_info_send(BSP_INFO_ENCODERS);
            bsp_info_send(BSP_INFO_SERVO);
            break;

        default:
            break;
    }
}

void bsp_user_btn_process(void) {
    static uint8_t  s_debounce_cnt       = 0;
    static bool     s_btn_stable_pressed = false;
    static uint32_t s_press_start_tick   = 0;

    bool raw_pressed = (HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin) == GPIO_PIN_RESET);

    if (raw_pressed) {
        if (s_debounce_cnt < 3) {
            s_debounce_cnt++;
            if (s_debounce_cnt == 3) {
                /* Front descendant validé (Appui stable > 30 ms) */
                s_btn_stable_pressed = true;
                s_press_start_tick   = HAL_GetTick();
            }
        }
    } else {
        if (s_debounce_cnt > 0) {
            s_debounce_cnt--;
            if (s_debounce_cnt == 0 && s_btn_stable_pressed) {
                /* Front montant validé (Relâchement stable) */
                s_btn_stable_pressed = false;
                uint32_t press_duration = HAL_GetTick() - s_press_start_tick;

                app_event_t evt = {0};
                if (press_duration < 800) {
                    evt.type = EVT_USER_BTN_CLICK;
                } else if (press_duration < 2500) {
                    evt.type = EVT_USER_BTN_LONG_PRESS_1S;
                } else {
                    evt.type = EVT_USER_BTN_LONG_PRESS_3S;
                }
                evt.param  = press_duration;
                evt.param2 = 0;
                app_post_event(&evt);
            }
        }
    }
}

#define BSP_NQON_POWER_OFF_THRESHOLD_MS  1500U

void bsp_nqon_btn_process(void) {
    static uint8_t  s_press_cnt         = 0;
    static uint8_t  s_release_cnt       = 0;
    static bool     s_btn_held          = false;
    static uint32_t s_press_start_tick  = 0;
    static bool     s_power_off_sent    = false;
    static bool     s_boot_release_done = false;

    bool raw_pressed = (HAL_GPIO_ReadPin(nQON_GPIO_Port, nQON_Pin) == GPIO_PIN_RESET);

    /* Verrou anti-extinction au boot : attendre le relâchement initial après allumage */
    if (!s_boot_release_done) {
        if (!raw_pressed) {
            s_boot_release_done = true;
        }
        return;
    }

    if (raw_pressed) {
        s_release_cnt = 0;
        if (!s_btn_held) {
            s_press_cnt++;
            if (s_press_cnt >= 3) {
                /* Appui franc détecté (> 30 ms) */
                s_btn_held          = true;
                s_press_start_tick  = HAL_GetTick();
                s_power_off_sent    = false;
            }
        } else if (!s_power_off_sent) {
            /* Maintien stable (durée continue sans réinitialisation par micro-rebond) */
            if ((HAL_GetTick() - s_press_start_tick) >= BSP_NQON_POWER_OFF_THRESHOLD_MS) {
                s_power_off_sent = true;
                app_event_t evt = {
                    .type   = EVT_POWER_OFF_REQUEST,
                    .param  = BSP_NQON_POWER_OFF_THRESHOLD_MS,
                    .param2 = 0
                };
                app_post_event(&evt);
            }
        }
    } else {
        s_press_cnt = 0;
        if (s_btn_held) {
            s_release_cnt++;
            if (s_release_cnt >= 5) {
                /* Relâchement franc confirmé (> 50 ms sans rebond) */
                s_btn_held       = false;
                s_power_off_sent = false;
                s_release_cnt    = 0;
            }
        }
    }
}

/* --- Callback d'interruption GPIO EXTI --- */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    /* Protection vitale : ignorer toute interruption survenue avant le lancement de FreeRTOS */
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return;
    }

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (GPIO_Pin == ESP32_C3_STATE_Pin) {
        bool connected = (HAL_GPIO_ReadPin(ESP32_C3_STATE_GPIO_Port, ESP32_C3_STATE_Pin) == GPIO_PIN_SET);
        if (!connected) {
            /* Fail-Safe Matériel : Coupure moteur immédiate par EXTI0 en moins d'1 µs */
            bsp_drv8833_StopAll(DRV8833_STOP_BRAKE);
        }
        app_event_t evt = {
            .type   = connected ? EVT_BT_CONNECTED : EVT_BT_DISCONNECTED,
            .param  = 0,
            .param2 = 0
        };
        app_post_event_from_isr(&evt, &xHigherPriorityTaskWoken);
    } else if (GPIO_Pin == DRV_nFAULT_Pin) {
        if (HAL_GPIO_ReadPin(DRV_nFAULT_GPIO_Port, DRV_nFAULT_Pin) == GPIO_PIN_RESET) {
            bsp_drv8833_OnInterrupt();
        }
    } else if (GPIO_Pin == CHARGER_INT_Pin) {
        bsp_charger_OnInterrupt();
    } else if (GPIO_Pin == FG_GPOUT_Pin) {
        bsp_fuel_gauge_OnInterrupt();
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
