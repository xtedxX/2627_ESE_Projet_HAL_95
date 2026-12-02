/*
 * app_bt.c
 *
 * Parseur de commandes Bluetooth/UART2 et émission de télémétrie HAL_95.
 * Couche APP pure : zéro dépendance HAL/STM32, zéro allocation dynamique.
 */

#include "app_bt.h"
#include "app_auton.h"
#include "app_fsm.h"
#include "app_interface.h"
#include "app_odometry.h"
#include "app_pid.h"
#include "bsp.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

static bool prv_parse_color_command(const char *cmd, uint8_t *r, uint8_t *g, uint8_t *b, bool *active) {
    if (cmd == NULL || cmd[0] == '\0') {
        return false;
    }

    const char *p = cmd;
    if (strncasecmp(p, "CMD,COLOR,", 10) == 0) p += 10;
    else if (strncasecmp(p, "COLOR,", 6) == 0) p += 6;
    else if (strncasecmp(p, "CMD,LED,", 8) == 0) p += 8;
    else if (strncasecmp(p, "LED,", 4) == 0) p += 4;

    while (*p == ' ') p++;

    typedef struct {
        const char *key;
        uint8_t r, g, b;
    } color_entry_t;

    static const color_entry_t table[] = {
        {"NOIR",    0,  0,  0}, {"BLACK",  0,  0,  0}, {"OFF",   0,  0,  0}, {"ETEINT", 0,  0,  0},
        {"ORANGE", 30, 12,  0}, {"MARRON",24,  8,  2}, {"BROWN",24,  8,  2},
        {"ROSE",   30,  5, 10}, {"PINK",  30,  5, 10},
        {"ROUGE",  30,  0,  0}, {"RED",   30,  0,  0},
        {"VERT",    0, 30,  0}, {"GREEN",  0, 30,  0},
        {"BLEU",    0,  0, 30}, {"BLUE",   0,  0, 30},
        {"JAUNE",  30, 30,  0}, {"YELLOW",30, 30,  0},
        {"CYAN",    0, 30, 30},
        {"MAGENTA",30,  0, 30}, {"VIOLET",30,  0, 30}, {"PURPLE",30,  0, 30},
        {"BLANC",  30, 30, 30}, {"WHITE", 30, 30, 30}
    };

    for (size_t k = 0; k < sizeof(table) / sizeof(table[0]); k++) {
        if (strcasecmp(p, table[k].key) == 0) {
            *r = table[k].r;
            *g = table[k].g;
            *b = table[k].b;
            *active = (table[k].r > 0U || table[k].g > 0U || table[k].b > 0U);
            return true;
        }
    }
    return false;
}

static void prv_bt_cmd_callback(const char *line) {
    if (line == NULL || line[0] == '\0') {
        return;
    }

    app_runtime_state_t *st = app_fsm_get_state();

    /* ---- 1. Commande de vitesse moteur : M,<Vg>,<Vd> ou CMD,MOT,... ou MOT,... ---- */
    if (strncmp(line, "CMD,MOT,", 8) == 0 || strncmp(line, "MOT,", 4) == 0 ||
        strncmp(line, "CMD,M,", 6) == 0   || strncmp(line, "M,", 2) == 0) {
        const char *p;
        if (strncmp(line, "CMD,MOT,", 8) == 0)      p = line + 8;
        else if (strncmp(line, "MOT,", 4) == 0)     p = line + 4;
        else if (strncmp(line, "CMD,M,", 6) == 0)   p = line + 6;
        else                                        p = line + 2;

        int vg = 0, vd = 0;
        if (sscanf(p, "%d,%d", &vg, &vd) == 2) {
            if (vg < -100) vg = -100;
            if (vg > 100)  vg = 100;
            if (vd < -100) vd = -100;
            if (vd > 100)  vd = 100;
            app_event_t evt = {
                .type   = EVT_BT_CMD_MOTORS,
                .param  = (uint32_t)(int32_t)vg,
                .param2 = (int32_t)vd
            };
            app_post_event(&evt);
        }
    }
    /* ---- 2. Commande d'arrêt moteur d'urgence : MOTOR,STOP ou STOP ---- */
    else if (strcmp(line, "MOTOR,STOP") == 0 || strcmp(line, "STOP") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_STOP, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 3. Commande de démarrage de mission : START ---- */
    else if (strcmp(line, "START") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_START_MISSION, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 4. Commande Pince Servomoteur : CMD,GRP,... ou GRP,... ---- */
    else if (strncmp(line, "CMD,GRP,", 8) == 0 || strncmp(line, "GRP,", 4) == 0) {
        const char *p = (strncmp(line, "CMD,GRP,", 8) == 0) ? (line + 8) : (line + 4);
        while (*p == ' ') p++;
        app_event_t evt = {.type = EVT_BT_CMD_GRIPPER, .param = 0, .param2 = 0};

        if (strcasecmp(p, "OPEN") == 0) {
            evt.param = 50;
            app_post_event(&evt);
        } else if (strcasecmp(p, "CLOSE") == 0 || strcasecmp(p, "GRIP") == 0) {
            evt.param = 162;
            app_post_event(&evt);
        } else if (strcasecmp(p, "CENTER") == 0 || strcasecmp(p, "NEUTRAL") == 0) {
            evt.param = 90;
            app_post_event(&evt);
        } else if (strcasecmp(p, "MIN") == 0) {
            evt.param = 0;
            app_post_event(&evt);
        } else if (strcasecmp(p, "MAX") == 0) {
            evt.param = 180;
            app_post_event(&evt);
        } else if (strcasecmp(p, "SWEEP") == 0) {
            evt.param = 254;
            app_post_event(&evt);
        } else if (strcasecmp(p, "RELAX") == 0 || strcasecmp(p, "OFF") == 0) {
            evt.param = 255;
            app_post_event(&evt);
        } else if (strcasecmp(p, "INC") == 0) {
            evt.param = 251;
            app_post_event(&evt);
        } else if (strcasecmp(p, "DEC") == 0) {
            evt.param = 252;
            app_post_event(&evt);
        } else if (strcasecmp(p, "?") == 0 || strcasecmp(p, "GET") == 0 || strcasecmp(p, "ANGLE") == 0) {
            evt.param = 253;
            app_post_event(&evt);
        } else {
            int val = 0;
            if (sscanf(p, "%d", &val) == 1) {
                if (val < 0) val = 0;
                if (val > 180) val = 180;
                evt.param = (uint32_t)val;
                app_post_event(&evt);
            }
        }
    }
    /* ---- 5. Commandes Buzzer (BEEP, BUZZ, JINGLE) ---- */
    else if (strcmp(line, "BEEP") == 0 || strcmp(line, "BUZZ") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_BUZZER_TONE, .param = 440, .param2 = 150};
        app_post_event(&evt);
    } else if (strncmp(line, "BUZZ,", 5) == 0 || strncmp(line, "BEEP,", 5) == 0) {
        const char *p = line + 5;
        while (*p == ' ') p++;

        if (strcasecmp(p, "VICTORY") == 0 || strcasecmp(p, "JINGLE") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_VICTORY, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "ERROR") == 0 || strcasecmp(p, "ALERT") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_ERROR, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "TARGET") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_TARGET, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "REVERSE") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_REVERSE, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "STARWARS") == 0 || strcasecmp(p, "IMPERIAL") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_IMPERIAL_MARCH, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "DAISY") == 0 || strcasecmp(p, "HAL") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_DAISY_BELL, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "XMAS") == 0 || strcasecmp(p, "CHRISTMAS") == 0 || strcasecmp(p, "NOEL") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_MERRY_CHRISTMAS, .param2 = 0};
            app_post_event(&evt);
        } else if (strcasecmp(p, "OFF") == 0 || strcasecmp(p, "STOP") == 0) {
            app_event_t evt = {.type = EVT_BT_CMD_BUZZER_STOP, .param = 0, .param2 = 0};
            app_post_event(&evt);
        } else {
            int freq = 0, dur = 150;
            if (sscanf(p, "%d,%d", &freq, &dur) >= 1 && freq > 0) {
                if (dur <= 0) dur = 150;
                app_event_t evt = {.type = EVT_BT_CMD_BUZZER_TONE, .param = (uint32_t)freq, .param2 = dur};
                app_post_event(&evt);
            }
        }
    } else if (strcmp(line, "JINGLE") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_BUZZER_MELODY, .param = BUZZER_MELODY_VICTORY, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 6. Réinitialisation sécurisée : RESET ---- */
    else if (strcmp(line, "RESET") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_STOP, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 7. Sélection du mode de navigation ---- */
    else if (strcmp(line, "MODE,VISION") == 0 || strcmp(line, "MODE,HSV") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_MODE_VISION, .param = 0, .param2 = 0};
        app_post_event(&evt);
    } else if (strcmp(line, "MODE,AUTO") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_MODE_AUTO, .param = 0, .param2 = 0};
        app_post_event(&evt);
    } else if (strcmp(line, "MODE,MANUAL") == 0 || strcmp(line, "MODE,TELEOP") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_MODE_MANUAL, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 7b. Sélection de la couleur cible (synchronisation Web <-> STM32) ---- */
    else if (strncmp(line, "TARGET,", 7) == 0) {
        const char *t = line + 7;
        uint8_t mask = TARGET_MASK_RED;
        if (strcmp(t, "RED") == 0 || strcmp(t, "ROUGE") == 0) {
            mask = TARGET_MASK_RED;
        } else if (strcmp(t, "GREEN") == 0 || strcmp(t, "VERT") == 0) {
            mask = TARGET_MASK_GREEN;
        } else if (strcmp(t, "BLUE") == 0 || strcmp(t, "BLEU") == 0) {
            mask = TARGET_MASK_BLUE;
        } else if (strcmp(t, "ALL") == 0 || strcmp(t, "TOUTES") == 0) {
            mask = (uint8_t)(TARGET_MASK_RED | TARGET_MASK_GREEN | TARGET_MASK_BLUE);
        } else if (strcmp(t, "NONE") == 0 || strcmp(t, "AUCUNE") == 0) {
            mask = 0U;
        } else if (strncmp(t, "MASK,", 5) == 0) {
            mask = (uint8_t)(atoi(t + 5) & 0x07);
        } else {
            return;
        }
        app_event_t evt = {.type = EVT_BT_CMD_TARGET_MASK, .param = mask, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 8. Streaming télémétrie capteurs ---- */
    else if (strcmp(line, "STREAM,ON") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_STREAM_ON, .param = 0, .param2 = 0};
        app_post_event(&evt);
    } else if (strcmp(line, "STREAM,OFF") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_STREAM_OFF, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 9. Requête télémétrie immédiate : SENS? ou STATUS ---- */
    else if (strcmp(line, "SENS?") == 0 || strcmp(line, "STATUS") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_SENS_QUERY, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 10. Commandes de test spectrométrie & approche ---- */
    else if (strcmp(line, "SPECTRO") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_SPECTRO, .param = 0, .param2 = 0};
        app_post_event(&evt);
    } else if (strcmp(line, "CAN,APPROACH") == 0 || strcmp(line, "APPROACH") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_CAN_APPROACH, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 11. Réinitialisation des encodeurs : ENC,RST ---- */
    else if (strcmp(line, "ENC,RST") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_ENC_RESET, .param = 0, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 11bis. Odométrie, pas encodeurs & test ligne droite ---- */
    else if (strcasecmp(line, "ODO,RESET") == 0 || strcasecmp(line, "RESET,ODO") == 0 ||
             strcasecmp(line, "ODO:RESET") == 0) {
        app_odometry_Reset();
        app_pid_Reset();
        st->test_drive_active = false;
        bsp_bt_send("[HAL-95] ODO RESET OK (0 mm)\r\n");
    } else if (strncasecmp(line, "TEST,", 5) == 0 || strncasecmp(line, "MOVE,", 5) == 0) {
        int32_t dist_mm = 1000;
        if (strncasecmp(line, "MOVE,", 5) == 0) {
            dist_mm = (int32_t)atoi(line + 5);
        } else {
            /* Parse TEST,<meters>M en entier pur (supporte TEST,3M ou TEST,1.5M) */
            const char *p = line + 5;
            int32_t whole = 0, frac = 0, scale = 100;
            bool neg = false;
            if (*p == '-') { neg = true; p++; }
            while (*p >= '0' && *p <= '9') {
                whole = whole * 10 + (*p - '0');
                p++;
            }
            if (*p == '.' || *p == ',') {
                p++;
                while (*p >= '0' && *p <= '9' && scale >= 1) {
                    frac += (*p - '0') * scale;
                    scale /= 10;
                    p++;
                }
            }
            dist_mm = whole * 1000 + frac;
            if (neg) dist_mm = -dist_mm;
        }
        if (dist_mm < -5000) dist_mm = -5000;
        if (dist_mm > 5000)  dist_mm = 5000;
        st->nav_mode = NAV_MODE_MANUAL;
        st->mission_state = MISSION_STATE_SLEEP;
        st->can_state = CAN_STATE_IDLE;
        st->motor_watchdog_active = false;
        app_odometry_Reset();
        app_pid_Reset();
        app_pid_SetTarget(dist_mm, 0, 50);
        st->test_drive_timer_ms = 0;
        st->test_drive_active = true;
        bsp_bt_printf("[HAL-95] TEST LIGNE DROITE %ld mm LANCE\r\n", (long)dist_mm);
    } else if (strcasecmp(line, "TICKS?") == 0 || strcasecmp(line, "PAS?") == 0 || strcasecmp(line, "ENC?") == 0) {
        int32_t tl = 0, tr = 0;
        bsp_encoders_get_ticks(&tl, &tr);
        bsp_bt_printf("[HAL-95] TICKS: G=%ld, D=%ld, DIFF(G-D)=%ld\r\n",
                      (long)tl, (long)tr, (long)(tl - tr));
    } else if (strcmp(line, "DIST?") == 0 || strcmp(line, "DISTANCE?") == 0 ||
             strcmp(line, "ODO?") == 0 || strcmp(line, "CMD,DIST?") == 0 ||
             strcmp(line, "CMD,ODO?") == 0 || strcmp(line, "INFO,ODO") == 0 ||
             strcmp(line, "INFO,DIST") == 0) {
        odometry_pose_t pose;
        app_odometry_GetPose(&pose);
        int32_t d_mm = pose.distance_mm;
        bsp_bt_printf("[HAL-95] ODO: %ld mm (%ld.%02ld m)\r\n",
                      (long)d_mm, (long)(d_mm / 1000), (long)(((d_mm < 0 ? -d_mm : d_mm) % 1000) / 10));
        bsp_bt_printf("ODO,%ld\r\n", (long)d_mm);
    }
    /* ---- 12. Extinction logicielle contrôlée (Ship Mode) ---- */
    else if (strcmp(line, "POWEROFF") == 0 || strcmp(line, "SHUTDOWN") == 0 ||
             strcmp(line, "CMD,POWEROFF") == 0 || strcmp(line, "CMD,SHUTDOWN") == 0) {
        app_event_t evt = {.type = EVT_POWER_OFF_REQUEST, .param = 2500, .param2 = 0};
        app_post_event(&evt);
    }
    /* ---- 13. Commande INFO : diagnostic sous-systèmes ---- */
    else if (strncmp(line, "CMD,INFO", 8) == 0 || strncmp(line, "INFO", 4) == 0) {
        const char *sub = (strncmp(line, "CMD,INFO", 8) == 0) ? (line + 8) : (line + 4);
        while (*sub == ',' || *sub == ' ') sub++;

        app_event_t evt = {.type = EVT_BT_CMD_INFO, .param = BSP_INFO_HELP, .param2 = 0};
        if (*sub == '\0' || strcasecmp(sub, "HELP") == 0) {
            evt.param = BSP_INFO_HELP;
        } else if (strcasecmp(sub, "ALL") == 0) {
            evt.param = BSP_INFO_ALL;
        } else if (strcasecmp(sub, "FG") == 0 || strcasecmp(sub, "FUELGAUGE") == 0 ||
                   strcasecmp(sub, "BAT") == 0 || strcasecmp(sub, "BATTERY") == 0) {
            evt.param = BSP_INFO_FUEL_GAUGE;
        } else if (strcasecmp(sub, "CHG") == 0 || strcasecmp(sub, "CHARGER") == 0 ||
                   strcasecmp(sub, "CHARGEUR") == 0) {
            evt.param = BSP_INFO_CHARGER;
        } else if (strcasecmp(sub, "DRV") == 0 || strcasecmp(sub, "DRIVER") == 0 ||
                   strcasecmp(sub, "MOT") == 0 || strcasecmp(sub, "MOTORS") == 0) {
            evt.param = BSP_INFO_DRIVER;
        } else if (strcasecmp(sub, "TOF") == 0) {
            evt.param = BSP_INFO_TOF;
        } else if (strcasecmp(sub, "COLOR") == 0 || strcasecmp(sub, "APDS") == 0 ||
                   strcasecmp(sub, "COL") == 0) {
            evt.param = BSP_INFO_COLOR;
        } else if (strcasecmp(sub, "ENC") == 0 || strcasecmp(sub, "ENCODER") == 0 ||
                   strcasecmp(sub, "ODOM") == 0) {
            evt.param = BSP_INFO_ENCODERS;
        } else if (strcasecmp(sub, "SERVO") == 0 || strcasecmp(sub, "GRP") == 0 ||
                   strcasecmp(sub, "GRIPPER") == 0 || strcasecmp(sub, "PINCE") == 0) {
            evt.param = BSP_INFO_SERVO;
        } else if (strcasecmp(sub, "SYS") == 0 || strcasecmp(sub, "SYSTEM") == 0) {
            evt.param = BSP_INFO_SYSTEM;
        }
        app_post_event(&evt);
    }
    /* ---- 14. Commandes Écran OLED, Calibration & NeoPixel MAX ---- */
    else if (strcasecmp(line, "OLED:PAGE:AUTO") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_PAGE, .param = OLED_PAGE_AUTO, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:PAGE:TELEM") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_PAGE, .param = OLED_PAGE_TELEM, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:PAGE:SENSORS") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_PAGE, .param = OLED_PAGE_SENSORS, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:PAGE:COLOR") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_PAGE, .param = OLED_PAGE_COLOR, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "PWR?") == 0) {
        bsp_bt_printf("PWR,%u\r\n", (unsigned int)st->manual_power_pct);
    } else if (strncasecmp(line, "PWR,", 4) == 0) {
        int val = atoi(line + 4);
        if (val < 0)   val = 0;
        if (val > 100) val = 100;
        st->manual_power_pct = (uint8_t)val;
        bsp_bt_printf("PWR,%u\r\n", (unsigned int)st->manual_power_pct);
    } else if (strcasecmp(line, "MINPWM?") == 0) {
        bsp_bt_printf("MINPWM,%u\r\n", (unsigned int)app_pid_GetMinPwm());
    } else if (strncasecmp(line, "MINPWM,", 7) == 0) {
        int val = atoi(line + 7);
        if (val < 10) val = 10;
        if (val > 60) val = 60;
        app_pid_SetMinPwm((uint8_t)val);
        bsp_bt_printf("MINPWM,%u\r\n", (unsigned int)app_pid_GetMinPwm());
    } else if (strncasecmp(line, "TRACK,", 6) == 0) {
        int32_t tg = (int32_t)atoi(line + 6);
        app_odometry_SetTrackGauge(tg);
        bsp_bt_printf("TRACK,%ld\r\n", (long)tg);
    } else if (strcasecmp(line, "TRIM?") == 0) {
        bsp_bt_printf("TRIM,L:%ld,R:%ld\r\n", (long)app_odometry_GetLeftTrim(), (long)app_odometry_GetRightTrim());
    } else if (strncasecmp(line, "TRIM_L,", 7) == 0 || strncasecmp(line, "TRIML,", 6) == 0) {
        const char *p = (line[4] == '_') ? (line + 7) : (line + 6);
        app_odometry_SetLeftTrim((int32_t)atoi(p));
        bsp_bt_printf("TRIM,L:%ld,R:%ld\r\n", (long)app_odometry_GetLeftTrim(), (long)app_odometry_GetRightTrim());
    } else if (strncasecmp(line, "TRIM_R,", 7) == 0 || strncasecmp(line, "TRIMR,", 6) == 0) {
        const char *p = (line[4] == '_') ? (line + 7) : (line + 6);
        app_odometry_SetRightTrim((int32_t)atoi(p));
        bsp_bt_printf("TRIM,L:%ld,R:%ld\r\n", (long)app_odometry_GetLeftTrim(), (long)app_odometry_GetRightTrim());
    } else if (strncasecmp(line, "TRIM,", 5) == 0) {
        const char *comma = strchr(line + 5, ',');
        if (comma != NULL) {
            app_odometry_SetLeftTrim((int32_t)atoi(line + 5));
            app_odometry_SetRightTrim((int32_t)atoi(comma + 1));
        } else {
            app_odometry_SetRightTrim((int32_t)atoi(line + 5));
        }
        bsp_bt_printf("TRIM,L:%ld,R:%ld\r\n", (long)app_odometry_GetLeftTrim(), (long)app_odometry_GetRightTrim());
    } else if (strcasecmp(line, "OLED:PAGE:EYE") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_PAGE, .param = OLED_PAGE_EYE, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:EYE:HAL") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_EYE, .param = OLED_EYE_HAL9000, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:EYE:EYES") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_EYE, .param = OLED_EYE_ANIMATED, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:OFF") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_POWER, .param = 0, .param2 = 0};
        app_post_event(&evt);
    } else if (strcasecmp(line, "OLED:ON") == 0) {
        app_event_t evt = {.type = EVT_BT_CMD_OLED_POWER, .param = 1, .param2 = 0};
        app_post_event(&evt);
    } else if (strncasecmp(line, "OLED:MSG:", 9) == 0) {
        strncpy(st->oled_custom_msg, line + 9, 32);
        st->oled_custom_msg[32] = '\0';
        app_event_t evt = {.type = EVT_BT_CMD_OLED_MSG, .param = 0, .param2 = 0};
        app_post_event(&evt);
    } else if (strncasecmp(line, "RING:CHASE:", 11) == 0) {
        uint8_t cr = 0, cg = 0, cb = 0;
        bool cact = false;
        if (prv_parse_color_command(line + 11, &cr, &cg, &cb, &cact) && cact) {
            app_interface_set_ring_anim(RING_ANIM_CHASE, cr, cg, cb);
        } else {
            app_interface_set_ring_anim(RING_ANIM_NONE, 0, 0, 0);
        }
    } else if (strncasecmp(line, "RING:ANIM:", 10) == 0) {
        const char *m = line + 10;
        if (strcasecmp(m, "RAINBOW") == 0) {
            app_interface_set_ring_anim(RING_ANIM_RAINBOW, 0, 0, 0);
        } else if (strcasecmp(m, "HAL") == 0) {
            app_interface_set_ring_anim(RING_ANIM_HAL_PULSE, 0, 0, 0);
        } else if (strcasecmp(m, "GYRO") == 0) {
            app_interface_set_ring_anim(RING_ANIM_GYRO, 0, 0, 0);
        } else if (strcasecmp(m, "SPARKLE") == 0) {
            app_interface_set_ring_anim(RING_ANIM_SPARKLE, 0, 0, 0);
        } else if (strcasecmp(m, "CYBER") == 0) {
            app_interface_set_ring_anim(RING_ANIM_CYBER, 0, 0, 0);
        } else if (strcasecmp(m, "SMILEY") == 0) {
            app_interface_set_ring_anim(RING_ANIM_SMILEY, 0, 0, 0);
        } else {
            app_interface_set_ring_anim(RING_ANIM_NONE, 0, 0, 0);
        }
    } else if (strncasecmp(line, "LED:MAX:", 8) == 0 || strncasecmp(line, "LED,MAX,", 8) == 0) {
        int val = atoi(line + 8);
        if (val < 0)  val = 0;
        if (val > 30) val = 30;
        bsp_neopixel_set_max_brightness((uint8_t)val);
        bsp_bt_printf("[HAL-95] NeoPixel MAX = %d\r\n", val);
    } else if (strncasecmp(line, "TIME,", 5) == 0) {
        /* Format : TIME,HH,MM,SS,DD,MO,YYYY */
        int vals[6] = {0};
        const char *p = line + 5;
        int idx = 0;
        while (idx < 6 && *p != '\0') {
            vals[idx++] = atoi(p);
            const char *comma = strchr(p, ',');
            if (comma == NULL) {
                break;
            }
            p = comma + 1;
        }
        if (idx >= 5) {
            uint16_t yr = (idx >= 6 && vals[5] >= 2020) ? (uint16_t)vals[5] : 2026U;
            app_interface_set_datetime((uint8_t)vals[0], (uint8_t)vals[1], (uint8_t)vals[2],
                                       (uint8_t)vals[3], (uint8_t)vals[4], yr);
        }
    } else if (strcasecmp(line, "FIELD?") == 0 || strcasecmp(line, "TERRAIN?") == 0) {
        int32_t l_mm = 0, w_mm = 0;
        app_auton_get_field_size(&l_mm, &w_mm);
        bsp_bt_printf("FIELD,%ld,%ld\r\n", (long)l_mm, (long)w_mm);
        bsp_bt_printf("[HAL-95] Terrain : %ld x %ld mm\r\n", (long)l_mm, (long)w_mm);
    } else if (strcasecmp(line, "POS?") == 0) {
        odometry_pose_t pose;
        app_odometry_GetPose(&pose);
        bsp_bt_printf("POS,%ld,%ld,%d\r\n",
                      (long)pose.x_mm, (long)pose.y_mm, (int)pose.theta_deg);
    } else if (strncasecmp(line, "FIELD,", 6) == 0 || strncasecmp(line, "FIELD:", 6) == 0 ||
               strncasecmp(line, "TERRAIN,", 8) == 0 || strncasecmp(line, "TERRAIN:", 8) == 0) {
        const char *p = (strncasecmp(line, "FIELD", 5) == 0) ? (line + 6) : (line + 8);
        int32_t l_mm = (int32_t)atoi(p);
        const char *sep = strpbrk(p, ",xX:");
        int32_t w_mm = (sep != NULL) ? (int32_t)atoi(sep + 1) : 0;
        if (l_mm > 0 && w_mm > 0) {
            app_auton_set_field_size(l_mm, w_mm);
            app_auton_get_field_size(&l_mm, &w_mm);
            bsp_bt_printf("FIELD,%ld,%ld\r\n", (long)l_mm, (long)w_mm);
            bsp_bt_printf("[HAL-95] Terrain : %ld x %ld mm (centre %ld, %ld)\r\n",
                          (long)l_mm, (long)w_mm, (long)(l_mm / 2), (long)(w_mm / 2));
        } else {
            bsp_bt_send("[HAL-95] Usage: FIELD,<L_mm>,<W_mm> (ex: FIELD,2000,1020)\r\n");
        }
    }
    /* ---- 15. Commandes locales ESP32 ---- */
    else if (strncmp(line, "CHG_COLOR", 9) == 0 || strncmp(line, "BRAKE_LIGHT", 11) == 0) {
        /* Gérées localement par l'ESP32 */
    }
    /* ---- 16. Commandes couleur LED manuelle ---- */
    else {
        uint8_t cr = 0, cg = 0, cb = 0;
        bool cact = false;
        if (prv_parse_color_command(line, &cr, &cg, &cb, &cact)) {
            app_interface_set_ring_anim(RING_ANIM_NONE, 0, 0, 0);
            uint32_t packed = ((uint32_t)cr << 16) | ((uint32_t)cg << 8) | (uint32_t)cb;
            app_event_t evt = {
                .type   = EVT_BT_CMD_MANUAL_COLOR,
                .param  = packed,
                .param2 = cact ? 1 : 0
            };
            app_post_event(&evt);
        }
    }
}

void app_bt_init(void) {
    bsp_bt_register_cmd_callback(prv_bt_cmd_callback);
}

void app_bt_send_target_mask(uint8_t mask) {
    if (mask == TARGET_MASK_RED) {
        bsp_bt_send("TARGET,RED\r\n");
    } else if (mask == TARGET_MASK_GREEN) {
        bsp_bt_send("TARGET,GREEN\r\n");
    } else if (mask == TARGET_MASK_BLUE) {
        bsp_bt_send("TARGET,BLUE\r\n");
    } else if (mask == (uint8_t)(TARGET_MASK_RED | TARGET_MASK_GREEN | TARGET_MASK_BLUE)) {
        bsp_bt_send("TARGET,ALL\r\n");
    } else if (mask == 0U) {
        bsp_bt_send("TARGET,NONE\r\n");
    } else {
        bsp_bt_printf("TARGET,MASK,%u\r\n", (unsigned int)mask);
    }
}

void app_bt_send_mission_chrono(const char *prefix) {
    app_runtime_state_t *st = app_fsm_get_state();
    uint32_t s_el = st->last_mission_duration_s;
    if (s_el == 0 && st->mission_start_tick != 0) {
        s_el = (uint32_t)((xTaskGetTickCount() - st->mission_start_tick) / configTICK_RATE_HZ);
    }
    odometry_pose_t pose;
    app_odometry_GetPose(&pose);
    int32_t d_mm = (st->last_mission_dist_mm > 0) ? st->last_mission_dist_mm :
                   ((pose.distance_mm >= st->mission_start_dist_mm) ?
                    (pose.distance_mm - st->mission_start_dist_mm) : 0);
    bsp_bt_printf("[HAL-95] %s | CANS:%u | DUREE:%02lu:%02lu | DIST:%ldmm\r\n",
                  prefix,
                  (unsigned int)st->cans_gripped,
                  (unsigned long)(s_el / 60U),
                  (unsigned long)(s_el % 60U),
                  (long)d_mm);
    bsp_bt_printf("MISSION_STATS,CANS:%u,TIME_S:%lu,DIST_MM:%ld\r\n",
                  (unsigned int)st->cans_gripped,
                  (unsigned long)s_el,
                  (long)d_mm);
}

void app_bt_process_stream(void) {
    static TickType_t s_last_fault_tick = 0;
    static uint8_t    s_last_fault_mask = 0;

    app_runtime_state_t *st = app_fsm_get_state();
    bool auto_stream = (st->nav_mode == NAV_MODE_AUTO && st->mission_state == MISSION_STATE_PROCESS);
    TickType_t now = xTaskGetTickCount();

    if (bsp_bt_is_connected() && (now - s_last_fault_tick) >= pdMS_TO_TICKS(1000)) {
        s_last_fault_tick = now;
        uint8_t fault_mask = bsp_get_fault_mask();
        if (fault_mask != 0U || s_last_fault_mask != 0U) {
            bsp_bt_printf("FAULT,MASK,%u\r\n", (unsigned int)fault_mask);
            s_last_fault_mask = fault_mask;
        }
    }

    if (st->telemetry_streaming || auto_stream) {
        if ((now - st->last_stream_tick) >= pdMS_TO_TICKS(100)) {
            st->last_stream_tick = now;
            if (st->telemetry_streaming) {
                bsp_sensors_send_telemetry();
            }
            odometry_pose_t pose;
            app_odometry_GetPose(&pose);
            bsp_bt_printf("POS,%ld,%ld,%d\r\n",
                          (long)pose.x_mm, (long)pose.y_mm, (int)pose.theta_deg);
        }
    } else if (bsp_bt_is_connected()) {
        if ((now - st->last_stream_tick) >= pdMS_TO_TICKS(500)) {
            st->last_stream_tick = now;
            odometry_pose_t pose;
            app_odometry_GetPose(&pose);
            bsp_bt_printf("POS,%ld,%ld,%d\r\n",
                          (long)pose.x_mm, (long)pose.y_mm, (int)pose.theta_deg);
        }
    }
}
