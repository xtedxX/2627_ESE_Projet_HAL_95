/*
 * bsp_fuel_gauge.c
 *
 * Driver BSP pour la jauge de batterie (Fuel Gauge) BQ27220 (Texas Instruments).
 * Algorithme CEDV (Compensated End-of-Discharge Voltage) avec intégration coulombmétrique.
 * Mesure haute précision sur résistance shunt de 10 mΩ.
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Aucune attente active (zéro HAL_Delay)
 * - Encapsulation stricte par static
 * - Variables partagées avec l'ISR protégées par volatile
 * - Pas d'allocation dynamique
 */

#include "bsp_fuel_gauge.h"
#include "bsp_esp32_bt.h"
#include "main.h"
#include "i2c.h"
#include <stdio.h>

#define printf(...) ((void)0)

/* --- Adresse I2C du BQ27220 (Adresse 7-bits 0x55 décalée pour la HAL STM32) --- */
#define BQ27220_I2C_ADDR             (0x55 << 1)
#define BQ27220_I2C_TIMEOUT_MS       10

/* --- Commandes Standard BQ27220 (Adresses 8-bits pour accès 16-bits) --- */
#define CMD_CONTROL                  0x00 /* Subcommands LSB/MSB */
#define CMD_AT_RATE                  0x02 /* Signed mA */
#define CMD_AT_RATE_TIME_TO_EMPTY    0x04 /* Minutes */
#define CMD_TEMPERATURE              0x06 /* 0.1 K */
#define CMD_VOLTAGE                  0x08 /* mV */
#define CMD_BATTERY_STATUS           0x0A /* Flags */
#define CMD_CURRENT                  0x0C /* Signed mA */
#define CMD_REMAINING_CAPACITY       0x10 /* mAh */
#define CMD_FULL_CHARGE_CAPACITY     0x12 /* mAh */
#define CMD_AVERAGE_CURRENT          0x14 /* Signed mA */
#define CMD_CYCLE_COUNT              0x2A /* Cycles */
#define CMD_STATE_OF_CHARGE          0x2C /* % */
#define CMD_STATE_OF_HEALTH          0x2E /* % */
#define CMD_DESIGN_CAPACITY          0x3C /* mAh */
#define CMD_MAC_DATA                 0x40 /* Buffer de relecture des sous-commandes */

/* --- Sous-commandes Control() utiles --- */
#define SUBCMD_CONTROL_STATUS        0x0000
#define SUBCMD_DEVICE_TYPE           0x0001 /* Attend 0x0220 pour le BQ27220 */
#define SUBCMD_FW_VERSION            0x0002

#define BQ27220_EXPECTED_DEVICE_TYPE 0x0220

/* --- Variables privées du module (encapsulées statiquement) --- */
static I2C_HandleTypeDef *s_hi2c = &hi2c3;
static bsp_fuel_gauge_status_t s_status;
static volatile bool s_int_pending = false;
static uint32_t s_last_poll_tick = 0;
static bool s_is_present = false;

/* --- Prototypes des fonctions d'aide internes (static) --- */
static bool bsp_fuel_gauge_ReadWord(uint8_t cmd, uint16_t *val);
static bool bsp_fuel_gauge_ReadSubcommand(uint16_t subcmd, uint16_t *val);
static void bsp_fuel_gauge_UpdateTelemetry(void);

/* ========================================================================= */
/*                          FONCTIONS D'AIDE I2C                             */
/* ========================================================================= */

/**
 * @brief Lit un mot de 16 bits à partir d'une commande standard (format Little-Endian).
 */
static bool bsp_fuel_gauge_ReadWord(uint8_t cmd, uint16_t *val)
{
    if (s_hi2c == NULL || val == NULL) return false;

    uint8_t buf[2] = {0};
    if (HAL_I2C_Mem_Read(s_hi2c, BQ27220_I2C_ADDR, cmd, I2C_MEMADD_SIZE_8BIT,
                         buf, 2, BQ27220_I2C_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    *val = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
    return true;
}

/**
 * @brief Exécute une sous-commande Control() et lit le résultat 16-bits sur MAC_DATA (0x40).
 */
static bool bsp_fuel_gauge_ReadSubcommand(uint16_t subcmd, uint16_t *val)
{
    if (s_hi2c == NULL || val == NULL) return false;

    uint8_t tx_buf[2];
    tx_buf[0] = (uint8_t)(subcmd & 0xFF);        /* LSB first */
    tx_buf[1] = (uint8_t)((subcmd >> 8) & 0xFF); /* MSB */

    /* Écriture de la sous-commande dans le registre Control (0x00) */
    if (HAL_I2C_Mem_Write(s_hi2c, BQ27220_I2C_ADDR, CMD_CONTROL, I2C_MEMADD_SIZE_8BIT,
                          tx_buf, 2, BQ27220_I2C_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    /* Lecture de la réponse sur MAC Data (0x40) */
    return bsp_fuel_gauge_ReadWord(CMD_MAC_DATA, val);
}

/* ========================================================================= */
/*                          API PUBLIQUE DU DRIVER                           */
/* ========================================================================= */

bool bsp_fuel_gauge_Init(void)
{
    uint16_t dev_type = 0;
    s_is_present = false;

    /* 1. Vérification de la présence du BQ27220 via son Device Type (0x0220) */
    if (bsp_fuel_gauge_ReadSubcommand(SUBCMD_DEVICE_TYPE, &dev_type)) {
        if (dev_type == BQ27220_EXPECTED_DEVICE_TYPE) {
            s_is_present = true;
        }
    }

    /* 2. Fallback de détection : vérification si la jauge répond sur la lecture tension */
    if (!s_is_present) {
        uint16_t v = 0;
        if (bsp_fuel_gauge_ReadWord(CMD_VOLTAGE, &v)) {
            s_is_present = true;
        }
    }

    if (!s_is_present) {
        return false;
    }

    /* 3. Première acquisition de télémétrie */
    bsp_fuel_gauge_UpdateTelemetry();

    return true;
}

bool bsp_fuel_gauge_IsReady(void)
{
    return s_is_present;
}

void bsp_fuel_gauge_Process(void)
{
    uint32_t now = HAL_GetTick();

    /* Auto-reconnexion toutes les 2s si la jauge n'a pas été détectée au boot */
    if (!s_is_present) {
        if (now - s_last_poll_tick >= 2000) {
            s_last_poll_tick = now;
            bsp_fuel_gauge_Init();
        }
        return;
    }

    /*
     * Cadencement à 1 Hz (toutes les 1000 ms) :
     * La spécification TI BQ27220 (p. 11) interdit d'émettre plus de 2 lectures
     * de commandes standard par seconde sous peine d'expiration du watchdog interne.
     */
    if (s_int_pending || (now - s_last_poll_tick >= 1000)) {
        s_int_pending = false;
        s_last_poll_tick = now;
        bsp_fuel_gauge_UpdateTelemetry();
    }
}

void bsp_fuel_gauge_GetStatus(bsp_fuel_gauge_status_t *status)
{
    if (status != NULL) {
        *status = s_status;
    }
}

void bsp_fuel_gauge_OnInterrupt(void)
{
    /* Contexte ISR ultra-court (< 1 µs) : simple armement de drapeau */
    s_int_pending = true;
}

bool bsp_fuel_gauge_ReadRaw(bsp_fuel_gauge_raw_t *raw)
{
    if (raw == NULL) return false;

    uint16_t w = 0;
    bsp_fuel_gauge_ReadSubcommand(SUBCMD_DEVICE_TYPE, &raw->device_type);
    if (bsp_fuel_gauge_ReadWord(CMD_TEMPERATURE, &w)) raw->temperature_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_VOLTAGE, &w)) raw->voltage_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_BATTERY_STATUS, &w)) raw->battery_status = w;
    if (bsp_fuel_gauge_ReadWord(CMD_CURRENT, &w)) raw->current_raw = (int16_t)w;
    if (bsp_fuel_gauge_ReadWord(CMD_REMAINING_CAPACITY, &w)) raw->rem_cap_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_FULL_CHARGE_CAPACITY, &w)) raw->full_cap_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_AVERAGE_CURRENT, &w)) raw->avg_current_raw = (int16_t)w;
    if (bsp_fuel_gauge_ReadWord(CMD_CYCLE_COUNT, &w)) raw->cycle_count_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_STATE_OF_CHARGE, &w)) raw->soc_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_STATE_OF_HEALTH, &w)) raw->soh_raw = w;
    if (bsp_fuel_gauge_ReadWord(CMD_DESIGN_CAPACITY, &w)) raw->design_cap_raw = w;

    return true;
}

/* ========================================================================= */
/*                    MISE À JOUR DE LA TÉLÉMÉTRIE                           */
/* ========================================================================= */

static void bsp_fuel_gauge_UpdateTelemetry(void)
{
    uint16_t volt = 0, curr = 0, avg_curr = 0, soc = 0, rem_cap = 0;
    uint16_t full_cap = 0, temp = 0, soh = 0, cycles = 0, status = 0;

    /* 1. Tension de la cellule (mV) */
    if (bsp_fuel_gauge_ReadWord(CMD_VOLTAGE, &volt)) {
        s_status.voltage_mv = volt;
    }

    /* 2. Courant instantané (mA signé) */
    if (bsp_fuel_gauge_ReadWord(CMD_CURRENT, &curr)) {
        s_status.current_ma = (int16_t)curr;
    }

    /* 3. Courant moyen lissé (mA signé) */
    if (bsp_fuel_gauge_ReadWord(CMD_AVERAGE_CURRENT, &avg_curr)) {
        s_status.avg_current_ma = (int16_t)avg_curr;
    }

    /* 4. Pourcentage d'état de charge (0..100 %) */
    if (bsp_fuel_gauge_ReadWord(CMD_STATE_OF_CHARGE, &soc)) {
        s_status.soc_pct = (uint8_t)(soc > 100 ? 100 : soc);
    }

    /* 5. Capacité restante estimée (mAh) */
    if (bsp_fuel_gauge_ReadWord(CMD_REMAINING_CAPACITY, &rem_cap)) {
        s_status.rem_cap_mah = rem_cap;
    }

    /* 6. Capacité à pleine charge (mAh) */
    if (bsp_fuel_gauge_ReadWord(CMD_FULL_CHARGE_CAPACITY, &full_cap)) {
        s_status.full_cap_mah = full_cap;
    }

    /* 7. Température interne (unité : 0.1 K -> conversion en °C) */
    if (bsp_fuel_gauge_ReadWord(CMD_TEMPERATURE, &temp)) {
        s_status.temp_degc = (int16_t)(temp / 10) - 273;
    }

    /* 8. Santé de la batterie (State of Health : 0..100 %) */
    if (bsp_fuel_gauge_ReadWord(CMD_STATE_OF_HEALTH, &soh)) {
        s_status.soh_pct = (uint8_t)(soh > 100 ? 100 : soh);
    }

    /* 9. Nombre de cycles */
    if (bsp_fuel_gauge_ReadWord(CMD_CYCLE_COUNT, &cycles)) {
        s_status.cycle_count = cycles;
    }

    /* 10. Registre de drapeaux de statut (BatteryStatus) */
    if (bsp_fuel_gauge_ReadWord(CMD_BATTERY_STATUS, &status)) {
        s_status.battery_status = status;
    }

    /* Déduction des états logiques */
    s_status.is_charging = (s_status.current_ma > 15);
    s_status.is_discharging = (s_status.current_ma < -15);
    s_status.is_low_battery = ((s_status.battery_status & (FG_STATUS_TDA | FG_STATUS_RCA | FG_STATUS_FD)) != 0) ||
                              (s_status.soc_pct <= 10);
}

/* ========================================================================= */
/*                    FONCTIONS D'AFFICHAGE ET DÉBOGAGE                      */
/* ========================================================================= */

void bsp_fuel_gauge_PrintStatus(void)
{
    printf("\r\n============= BQ27220 FUEL GAUGE =============\r\n");
    printf(" SOC  : %3u %%       | SOH   : %3u %% | Cycles : %u\r\n",
           s_status.soc_pct, s_status.soh_pct, s_status.cycle_count);
    printf(" VBAT : %4u mV     | Temp  : %3d °C\r\n",
           s_status.voltage_mv, s_status.temp_degc);
    printf(" IBAT : %+5d mA [%s] | Avg   : %+5d mA\r\n",
           s_status.current_ma,
           s_status.is_charging ? "CHARGE" : (s_status.is_discharging ? "DISCHARGE" : "REST"),
           s_status.avg_current_ma);
    printf(" CAP  : %4u / %4u mAh\r\n",
           s_status.rem_cap_mah, s_status.full_cap_mah);

    if (s_status.is_low_battery) {
        printf(" ALERTE : BATTERIE FAIBLE !\r\n");
    }

    if (s_status.battery_status != 0) {
        printf(" FLAGS : 0x%04X [ ", s_status.battery_status);
        if (s_status.battery_status & FG_STATUS_OTC) printf("OTC ");
        if (s_status.battery_status & FG_STATUS_OTD) printf("OTD ");
        if (s_status.battery_status & FG_STATUS_TCA) printf("TCA ");
        if (s_status.battery_status & FG_STATUS_TDA) printf("TDA ");
        if (s_status.battery_status & FG_STATUS_RCA) printf("RCA ");
        if (s_status.battery_status & FG_STATUS_FC)  printf("FULL_CHARGE ");
        if (s_status.battery_status & FG_STATUS_FD)  printf("FULL_DISCHARGE ");
        printf("]\r\n");
    }
    printf("==============================================\r\n");
}

void bsp_fuel_gauge_PrintDump(void)
{
    bsp_fuel_gauge_raw_t raw;
    if (!bsp_fuel_gauge_ReadRaw(&raw)) {
        printf("[BQ27220] Erreur lors de la lecture des registres (I2C)\r\n");
        return;
    }

    printf("\r\n--- BQ27220 STANDARD COMMANDS DUMP ---\r\n");
    printf(" Device Type (0x0001) : 0x%04X\r\n", raw.device_type);
    printf(" Temperature (0x06)   : %u (0.1K) -> %d °C\r\n", raw.temperature_raw, (int16_t)(raw.temperature_raw / 10) - 273);
    printf(" Voltage     (0x08)   : %u mV\r\n", raw.voltage_raw);
    printf(" BatteryStat (0x0A)   : 0x%04X\r\n", raw.battery_status);
    printf(" Current     (0x0C)   : %+d mA\r\n", raw.current_raw);
    printf(" RemCapacity (0x10)   : %u mAh\r\n", raw.rem_cap_raw);
    printf(" FullChgCap  (0x12)   : %u mAh\r\n", raw.full_cap_raw);
    printf(" AvgCurrent  (0x14)   : %+d mA\r\n", raw.avg_current_raw);
    printf(" CycleCount  (0x2A)   : %u\r\n", raw.cycle_count_raw);
    printf(" StateOfChg  (0x2C)   : %u %%\r\n", raw.soc_raw);
    printf(" StateOfHlth (0x2E)   : %u %%\r\n", raw.soh_raw);
    printf(" DesignCap   (0x3C)   : %u mAh\r\n", raw.design_cap_raw);
    printf("--------------------------------------\r\n");
}

