/*
 * app.c
 *
 * Orchestrateur FreeRTOS natif de HAL_95 :
 * - Instanciation des 9 tâches et des 3 timers logiciels
 * - File Active Object et boucles périodiques temps réel
 * - Délégation métier vers app_fsm, app_bt et app_interface
 *
 * Couche APP pure : zéro dépendance HAL/STM32, zéro allocation dynamique.
 */

#include "app.h"
#include "app_auton.h"
#include "app_bt.h"
#include "app_fsm.h"
#include "app_interface.h"
#include "app_odometry.h"
#include "app_pid.h"
#include "bsp.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "timers.h"

#include <stdlib.h>

#define BT_TASK_STACK_WORDS         512
#define BT_TASK_PRIORITY            (tskIDLE_PRIORITY + 4)
#define BT_PERIOD_MS                20

#define TOF_TASK_STACK_WORDS        256
#define TOF_TASK_PRIORITY           (tskIDLE_PRIORITY + 4)
#define TOF_PERIOD_MS               25

#define COLOR_TASK_STACK_WORDS      192
#define COLOR_TASK_PRIORITY         (tskIDLE_PRIORITY + 4)
#define COLOR_PERIOD_MS             50

#define FSM_QUEUE_LENGTH            16
#define FSM_TASK_STACK_WORDS        512
#define FSM_TASK_PRIORITY           (tskIDLE_PRIORITY + 3)

#define MOTOR_TASK_STACK_WORDS      256
#define MOTOR_TASK_PRIORITY         (tskIDLE_PRIORITY + 2)
#define MOTOR_PERIOD_MS             10

#define SERVO_TASK_STACK_WORDS      160
#define SERVO_TASK_PRIORITY         (tskIDLE_PRIORITY + 2)
#define SERVO_PERIOD_MS             20

#define NEOPIXEL_TASK_STACK_WORDS   160
#define NEOPIXEL_TASK_PRIORITY      (tskIDLE_PRIORITY + 2)

#define BATTERY_TASK_STACK_WORDS    256
#define BATTERY_TASK_PRIORITY       (tskIDLE_PRIORITY + 1)
#define BATTERY_PERIOD_MS           2000

#define HEARTBEAT_PERIOD_MS         500

#define OLED_TASK_STACK_WORDS       320
#define OLED_TASK_PRIORITY          (tskIDLE_PRIORITY + 1)
#define OLED_PERIOD_MS              100

static QueueHandle_t s_fsm_queue            = NULL;
static TaskHandle_t  s_bt_task_handle       = NULL;
static TaskHandle_t  s_tof_task_handle      = NULL;
static TaskHandle_t  s_color_task_handle    = NULL;
static TaskHandle_t  s_fsm_task_handle      = NULL;
static TaskHandle_t  s_motor_task_handle    = NULL;
static TaskHandle_t  s_servo_task_handle    = NULL;
static TaskHandle_t  s_neopixel_task_handle = NULL;
static TaskHandle_t  s_battery_task_handle  = NULL;
static TaskHandle_t  s_oled_task_handle     = NULL;

static TimerHandle_t s_menu_idle_timer      = NULL;
static TimerHandle_t s_motor_wd_timer       = NULL;
static TimerHandle_t s_heartbeat_timer      = NULL;

static int16_t s_last_speed_left  = 0;
static int16_t s_last_speed_right = 0;

static void bt_task(void *pvParameters);
static void tof_task(void *pvParameters);
static void color_task(void *pvParameters);
static void fsm_task(void *pvParameters);
static void motor_task(void *pvParameters);
static void servo_task(void *pvParameters);
static void neopixel_task(void *pvParameters);
static void battery_task(void *pvParameters);
static void oled_task(void *pvParameters);
static void prv_menu_idle_timer_cb(TimerHandle_t xTimer);
static void prv_motor_wd_timer_cb(TimerHandle_t xTimer);
static void prv_heartbeat_timer_cb(TimerHandle_t xTimer);

bool app_is_neopixel_locked(void) {
    return (app_fsm_get_state()->can_state != CAN_STATE_IDLE);
}

bool app_init(void) {
    s_fsm_queue = xQueueCreate(FSM_QUEUE_LENGTH, sizeof(app_event_t));
    configASSERT(s_fsm_queue != NULL);

    s_menu_idle_timer = xTimerCreate("menuIdleTmr", pdMS_TO_TICKS(3000), pdFALSE, NULL, prv_menu_idle_timer_cb);
    configASSERT(s_menu_idle_timer != NULL);

    s_motor_wd_timer = xTimerCreate("motorWdTmr", pdMS_TO_TICKS(500), pdFALSE, NULL, prv_motor_wd_timer_cb);
    configASSERT(s_motor_wd_timer != NULL);

    s_heartbeat_timer = xTimerCreate("hbTmr", pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS), pdTRUE, NULL, prv_heartbeat_timer_cb);
    configASSERT(s_heartbeat_timer != NULL);
    xTimerStart(s_heartbeat_timer, 0);

    app_odometry_Init(0);
    app_pid_Init();
    app_fsm_init(s_menu_idle_timer, s_motor_wd_timer);
    app_bt_init();

    configASSERT(xTaskCreate(bt_task,       "btTask",       BT_TASK_STACK_WORDS,       NULL, BT_TASK_PRIORITY,       &s_bt_task_handle)       == pdPASS);
    configASSERT(xTaskCreate(tof_task,      "tofTask",      TOF_TASK_STACK_WORDS,      NULL, TOF_TASK_PRIORITY,      &s_tof_task_handle)      == pdPASS);
    configASSERT(xTaskCreate(color_task,    "colorTask",    COLOR_TASK_STACK_WORDS,    NULL, COLOR_TASK_PRIORITY,    &s_color_task_handle)    == pdPASS);
    configASSERT(xTaskCreate(fsm_task,      "FSMTask",      FSM_TASK_STACK_WORDS,      NULL, FSM_TASK_PRIORITY,      &s_fsm_task_handle)      == pdPASS);
    configASSERT(xTaskCreate(motor_task,    "motorTask",    MOTOR_TASK_STACK_WORDS,    NULL, MOTOR_TASK_PRIORITY,    &s_motor_task_handle)    == pdPASS);
    configASSERT(xTaskCreate(servo_task,    "servoTask",    SERVO_TASK_STACK_WORDS,    NULL, SERVO_TASK_PRIORITY,    &s_servo_task_handle)    == pdPASS);
    configASSERT(xTaskCreate(neopixel_task, "neopixelTask", NEOPIXEL_TASK_STACK_WORDS, NULL, NEOPIXEL_TASK_PRIORITY, &s_neopixel_task_handle) == pdPASS);
    configASSERT(xTaskCreate(battery_task,  "batteryTask",  BATTERY_TASK_STACK_WORDS,  NULL, BATTERY_TASK_PRIORITY,  &s_battery_task_handle)  == pdPASS);
    configASSERT(xTaskCreate(oled_task,     "oledTask",     OLED_TASK_STACK_WORDS,     NULL, OLED_TASK_PRIORITY,     &s_oled_task_handle)     == pdPASS);

    return true;
}

bool app_post_event(const app_event_t *evt) {
    if (s_fsm_queue == NULL || evt == NULL) {
        return false;
    }
    return (xQueueSend(s_fsm_queue, evt, 0) == pdPASS);
}

bool app_post_event_from_isr(const app_event_t *evt, BaseType_t *pxHigherPriorityTaskWoken) {
    if (s_fsm_queue == NULL || evt == NULL) {
        return false;
    }
    return (xQueueSendFromISR(s_fsm_queue, evt, pxHigherPriorityTaskWoken) == pdPASS);
}

static void bt_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(BT_PERIOD_MS);
    bool was_bt_connected = false;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        bsp_bt_process();

        bool is_connected = bsp_bt_is_connected();
        if (is_connected && !was_bt_connected) {
            was_bt_connected = true;
            app_event_t evt = {.type = EVT_BT_CONNECTED, .param = 0, .param2 = 0};
            app_post_event(&evt);
            bsp_bt_send("[HAL-95] Link Ready (Active Object 20ms)\r\n");
        } else if (!is_connected && was_bt_connected) {
            was_bt_connected = false;
            app_event_t evt = {.type = EVT_BT_DISCONNECTED, .param = 0, .param2 = 0};
            app_post_event(&evt);
        }

        app_bt_process_stream();
    }
}

static void tof_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(TOF_PERIOD_MS);
    uint8_t s_tof_center_confirm = 0;
    uint16_t s_tof_center_prev = 0xFFFFU;
    uint8_t s_tof_left_confirm = 0;
    uint8_t s_tof_right_confirm = 0;
    uint32_t prev_seq_r = 0U, prev_seq_l = 0U, prev_seq_c = 0U;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        bsp_tof_acquire();

        uint16_t dist_l = 0, dist_r = 0;
        bsp_tof_read_distances(&dist_l, &dist_r);
        uint16_t dist_c = bsp_tof_read_center();
        uint32_t seq_r = bsp_tof_get_sample_seq(0U);
        uint32_t seq_l = bsp_tof_get_sample_seq(1U);
        uint32_t seq_c = bsp_tof_get_sample_seq(2U);
        bool new_r = (seq_r != prev_seq_r);
        bool new_l = (seq_l != prev_seq_l);
        bool new_c = (seq_c != prev_seq_c);
        prev_seq_r = seq_r;
        prev_seq_l = seq_l;
        prev_seq_c = seq_c;

        app_runtime_state_t *st = app_fsm_get_state();

        if (st->nav_mode == NAV_MODE_AUTO && st->mission_state == MISSION_STATE_PROCESS && st->can_state == CAN_STATE_IDLE) {
            bool in_search = (st->auton_state == AUTON_PATROL_DRIVE) &&
                             !app_auton_is_reject_cooldown_active();
            bool wide_wall = (dist_l > 0U && dist_l < 250U && dist_r > 0U && dist_r < 250U);

            if (in_search && !wide_wall && dist_c >= 40U && dist_c <= 380U &&
                app_auton_is_can_in_perimeter(dist_c, 0)) {
                if (new_c) {
                    int32_t diff_c = (s_tof_center_prev <= 380U) ? ((int32_t)dist_c - (int32_t)s_tof_center_prev) : 0;
                    if (s_tof_center_prev <= 380U && diff_c >= -40 && diff_c <= 40) {
                        if (s_tof_center_confirm < 3U) {
                            s_tof_center_confirm++;
                        }
                    } else {
                        s_tof_center_confirm = 1U;
                    }
                    s_tof_center_prev = dist_c;
                    if (s_tof_center_confirm >= 3U) {
                        s_tof_center_confirm = 0;
                        s_tof_center_prev = 0xFFFFU;
                        s_tof_left_confirm = 0;
                        s_tof_right_confirm = 0;
                        app_event_t evt = {.type = EVT_TOF_CAN_DETECTED_LEFT, .param = dist_c, .param2 = 1};
                        app_post_event(&evt);
                    }
                }
            } else {
                s_tof_center_confirm = 0;
                s_tof_center_prev = 0xFFFFU;
                if (in_search && !wide_wall) {
                    if (new_l) {
                        if (dist_l >= 40U && dist_l <= 380U && app_auton_is_can_in_perimeter(dist_l, 20)) {
                            if (s_tof_left_confirm < 3U) {
                                s_tof_left_confirm++;
                            }
                        } else {
                            s_tof_left_confirm = 0;
                        }
                    }
                    if (new_r) {
                        if (dist_r >= 40U && dist_r <= 380U && app_auton_is_can_in_perimeter(dist_r, -20)) {
                            if (s_tof_right_confirm < 3U) {
                                s_tof_right_confirm++;
                            }
                        } else {
                            s_tof_right_confirm = 0;
                        }
                    }
                    bool l_valid = (s_tof_left_confirm >= 3U);
                    bool r_valid = (s_tof_right_confirm >= 3U);
                    if (l_valid && r_valid) {
                        s_tof_left_confirm = 0;
                        s_tof_right_confirm = 0;
                        app_event_t evt = {.type = (dist_l <= dist_r) ? EVT_TOF_CAN_DETECTED_LEFT : EVT_TOF_CAN_DETECTED_RIGHT,
                                           .param = (dist_l <= dist_r) ? dist_l : dist_r, .param2 = 0};
                        app_post_event(&evt);
                    } else if (l_valid) {
                        s_tof_left_confirm = 0;
                        s_tof_right_confirm = 0;
                        app_event_t evt = {.type = EVT_TOF_CAN_DETECTED_LEFT, .param = dist_l, .param2 = 0};
                        app_post_event(&evt);
                    } else if (r_valid) {
                        s_tof_left_confirm = 0;
                        s_tof_right_confirm = 0;
                        app_event_t evt = {.type = EVT_TOF_CAN_DETECTED_RIGHT, .param = dist_r, .param2 = 0};
                        app_post_event(&evt);
                    }
                } else {
                    s_tof_left_confirm = 0;
                    s_tof_right_confirm = 0;
                }
            }
        } else {
            s_tof_center_confirm = 0;
            s_tof_left_confirm = 0;
            s_tof_right_confirm = 0;
        }
    }
}

static void color_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(COLOR_PERIOD_MS);
    bsp_detected_color_t s_last_col = BSP_COLOR_UNKNOWN;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        bsp_color_acquire();

        app_runtime_state_t *st = app_fsm_get_state();
        if (st->can_state != CAN_STATE_IDLE) {
            continue;
        }

        uint16_t prox = bsp_color_get_proximity();
        bsp_detected_color_t col = bsp_color_get_dominant();
        if (prox >= 220U && col != BSP_COLOR_UNKNOWN && col != s_last_col) {
            s_last_col = col;
            if (st->nav_mode != NAV_MODE_MANUAL) {
                if (col == BSP_COLOR_RED || col == BSP_COLOR_GREEN) {
                    bsp_buzzer_play_target_detected();
                } else if (col == BSP_COLOR_BLUE) {
                    bsp_buzzer_play_error_alert();
                }
            }
            app_event_t evt = {.type = EVT_CAN_DETECTED_IN_GRIPPER, .param = (uint32_t)col, .param2 = 0};
            app_post_event(&evt);
        } else if (prox < 220U || col == BSP_COLOR_UNKNOWN) {
            if (s_last_col != BSP_COLOR_UNKNOWN) {
                s_last_col = BSP_COLOR_UNKNOWN;
                if (st->nav_mode == NAV_MODE_MANUAL) {
                    bsp_neopixel_clear();
                    bsp_neopixel_show();
                }
            }
        }
    }
}

static void fsm_task(void *pvParameters) {
    (void)pvParameters;
    app_event_t evt;
    TickType_t prev_tick = xTaskGetTickCount();

    for (;;) {
        if (xQueueReceive(s_fsm_queue, &evt, pdMS_TO_TICKS(20)) == pdTRUE) {
            app_fsm_handle_event(&evt);
            while (xQueueReceive(s_fsm_queue, &evt, 0) == pdTRUE) {
                app_fsm_handle_event(&evt);
            }
        }
        TickType_t now_tick = xTaskGetTickCount();
        uint32_t dt_ms = (uint32_t)((now_tick - prev_tick) * portTICK_PERIOD_MS);
        prev_tick = now_tick;
        if (dt_ms > 200U) {
            dt_ms = 200U;
        }
        app_fsm_can_approach_step(dt_ms);
        app_auton_step(dt_ms);
    }
}

static void motor_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(MOTOR_PERIOD_MS);
    TickType_t s_last_reverse_tick = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        bsp_user_btn_process();
        bsp_nqon_btn_process();
        bsp_motors_process();
        bsp_encoders_process();
        app_odometry_Process();

        if (app_pid_IsActive()) {
            int16_t pid_l = 0, pid_r = 0;
            app_pid_Process(MOTOR_PERIOD_MS, &pid_l, &pid_r);
            bsp_motors_set_speed_int(pid_l, pid_r);
        }

        bsp_buzzer_process();

        int16_t spd_l = 0, spd_r = 0;
        bsp_motors_get_speeds(&spd_l, &spd_r);
        if (spd_l < 0 && spd_r < 0) {
            TickType_t now = xTaskGetTickCount();
            if ((now - s_last_reverse_tick) >= pdMS_TO_TICKS(750)) {
                s_last_reverse_tick = now;
                bsp_buzzer_play_reverse_beep();
            }
        }

        bool was_moving = (abs(s_last_speed_left) > 5 || abs(s_last_speed_right) > 5);
        bool now_stopped = (spd_l == 0 && spd_r == 0);
        s_last_speed_left  = spd_l;
        s_last_speed_right = spd_r;

        if (was_moving && now_stopped) {
            app_fsm_trigger_brake_pulse();
        }

        app_runtime_state_t *st = app_fsm_get_state();
        if (st->brake_active && (int32_t)(xTaskGetTickCount() - st->brake_until_tick) >= 0) {
            st->brake_active = false;
            bsp_bt_send_battery(bsp_power_get_soc(), bsp_power_get_voltage_mv(),
                                bsp_power_get_current_ma(), bsp_power_is_charging(), false);
        }
    }
}

static void prv_menu_idle_timer_cb(TimerHandle_t xTimer) {
    (void)xTimer;
    app_event_t evt = {.type = EVT_OLED_MENU_TIMEOUT, .param = 0, .param2 = 0};
    app_post_event(&evt);
}

static void prv_motor_wd_timer_cb(TimerHandle_t xTimer) {
    (void)xTimer;
    app_event_t evt = {.type = EVT_MOTOR_WATCHDOG, .param = 0, .param2 = 0};
    app_post_event(&evt);
}

static void prv_heartbeat_timer_cb(TimerHandle_t xTimer) {
    (void)xTimer;
    bsp_led_status_toggle();
}

static void servo_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(SERVO_PERIOD_MS);
    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        bsp_servo_process();
    }
}

static void oled_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(OLED_PERIOD_MS);
    const TickType_t boot_until = xLastWakeTime + pdMS_TO_TICKS(2500);
    uint8_t anim_tick = 0;

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        anim_tick++;
        app_interface_oled_step(anim_tick, boot_until);
    }
}

static void battery_task(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(BATTERY_PERIOD_MS);

    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
        bsp_power_process();

        uint8_t  soc    = bsp_power_get_soc();
        uint16_t v_mv   = bsp_power_get_voltage_mv();
        int16_t  i_ma   = bsp_power_get_current_ma();
        bool     is_chg = bsp_power_is_charging();
        bool     is_brk = app_fsm_get_state()->brake_active;

        bsp_bt_send_battery(soc, v_mv, i_ma, is_chg, is_brk);

        if (!is_chg && ((soc > 0 && soc < 15) || (v_mv > 0 && v_mv < 3300))) {
            app_event_t evt = {.type = EVT_BATTERY_LOW, .param = (uint32_t)v_mv, .param2 = 0};
            app_post_event(&evt);
        }
    }
}

static void neopixel_task(void *pvParameters) {
    (void)pvParameters;
    uint8_t color_idx = 0;
    uint8_t led_idx   = 0;

    for (;;) {
        uint32_t delay_ms = app_interface_neopixel_step(&led_idx, &color_idx);
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }
}
