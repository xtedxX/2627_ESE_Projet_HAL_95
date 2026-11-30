/*
 * bsp_charger.c
 *
 * Driver BSP pour le chargeur de batterie et gestionnaire d'alimentation BQ25896.
 * Optimisé pour cellule Li-Ion Samsung INR18650-35E et mode Boost 5V (2.15 A).
 *
 * Conforme aux directives d'architecture embarquée :
 * - Aucune attente active (zéro HAL_Delay)
 * - Encapsulation stricte par static
 * - Variables partagées avec l'ISR protégées par volatile
 * - Pas d'allocation dynamique
 */

#include "bsp_charger.h"
#include "bsp_esp32_bt.h"
#include "main.h"
#include "i2c.h"
#include <stdio.h>

#define printf(...) ((void)0)

/* --- Adresse I2C du BQ25896 (Adresse 7-bits 0x6B décalée pour la HAL) --- */
#define BQ25896_I2C_ADDR           (0x6B << 1)
#define BQ25896_I2C_TIMEOUT_MS     10

/* --- Carte des registres BQ25896 --- */
#define REG00_IN_CURRENT_LIM       0x00
#define REG01_VINDPM_OS            0x01
#define REG02_ADC_CTRL             0x02
#define REG03_SYS_MIN_CHG_CFG      0x03
#define REG04_FAST_CHG_CURRENT     0x04
#define REG05_PRECHG_TERM_CURRENT  0x05
#define REG06_CHG_VOLTAGE_LIM      0x06
#define REG07_TIMER_WATCHDOG       0x07
#define REG08_BAT_COMP             0x08
#define REG09_BATFET_CTRL          0x09
#define REG0A_BOOST_CTRL           0x0A
#define REG0B_VBUS_CHG_STAT        0x0B
#define REG0C_FAULT_REG            0x0C
#define REG0D_VINDPM               0x0D
#define REG0E_ADC_BATV             0x0E
#define REG0F_ADC_SYSV             0x0F
#define REG10_ADC_TSPCT            0x10
#define REG11_ADC_VBUSV            0x11
#define REG12_ADC_ICHGR            0x12
#define REG13_DPM_STAT             0x13
#define REG14_PART_REV             0x14

/* --- Constantes de calcul pour les registres cibles --- */
/* REG00 : Limite d'entrée 2.0 A, activation broche ILIM */
#define REG00_VAL                  0x66

/* REG02 : ADC en conversion continue 1 Hz (CONV_RATE = 1), auto-DPDM */
#define REG02_VAL                  0x7D

/* REG03 : OTG_CONFIG=1, CHG_CONFIG=1, SYS_MIN=3.5V (101b) */
#define REG03_VAL                  0x3A

/* REG04 : ICHG = 1664 mA (0.5C standard Samsung 35E) */
#define REG04_VAL                  0x1A

/* REG05 : IPRECHG = 192 mA (0x02 << 4), ITERM = 128 mA (0x01) */
#define REG05_VAL                  0x21

/* REG06 : VREG = 4.208 V (0x17 << 2), BATLOWV = 3.0 V (bit 1 = 1) */
#define REG06_VAL                  0x5E

/* REG07 : Watchdog désactivé (0x8D) ou 40s (0x9D) */
#if (CHARGER_ENABLE_WATCHDOG == 1)
#define REG07_VAL                  0x9D
#else
#define REG07_VAL                  0x8D
#endif

/* REG0A : Boost 5.126 V (1001b = 9), Boost Current Limit = 2.15 A (110b = 6) */
#define REG0A_VAL                  0x96

/* --- Variables privées du module (encapsulées) --- */
static I2C_HandleTypeDef *s_hi2c = &hi2c3;
static bsp_charger_status_t s_status;
static volatile bool s_int_pending = false;
static uint32_t s_last_adc_poll_tick = 0;
static bool s_is_present = false;
#if (CHARGER_ENABLE_WATCHDOG == 1)
static uint32_t s_last_wd_tick = 0;
#endif

/* --- Prototypes des fonctions d'aide internes (static) --- */
static bool bsp_charger_ReadReg(uint8_t reg, uint8_t *val);
static bool bsp_charger_WriteReg(uint8_t reg, uint8_t val);
static bool bsp_charger_UpdateBits(uint8_t reg, uint8_t mask, uint8_t val);
static void bsp_charger_UpdateTelemetry(void);

/* ========================================================================= */
/*                          FONCTIONS D'AIDE I2C                             */
/* ========================================================================= */

static bool bsp_charger_ReadReg(uint8_t reg, uint8_t *val)
{
    if (s_hi2c == NULL || val == NULL) return false;
    return (HAL_I2C_Mem_Read(s_hi2c, BQ25896_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             val, 1, BQ25896_I2C_TIMEOUT_MS) == HAL_OK);
}

static bool bsp_charger_WriteReg(uint8_t reg, uint8_t val)
{
    if (s_hi2c == NULL) return false;
    return (HAL_I2C_Mem_Write(s_hi2c, BQ25896_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                              &val, 1, BQ25896_I2C_TIMEOUT_MS) == HAL_OK);
}

static bool bsp_charger_UpdateBits(uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t current = 0;
    if (!bsp_charger_ReadReg(reg, &current)) return false;
    uint8_t updated = (current & ~mask) | (val & mask);
    if (updated == current) return true;
    return bsp_charger_WriteReg(reg, updated);
}

/* ========================================================================= */
/*                          API PUBLIQUE DU DRIVER                           */
/* ========================================================================= */

bool bsp_charger_Init(void)
{
    uint8_t part_rev = 0;
    s_is_present = false;

    /* 1. Vérification de la présence du composant sur I2C3 */
    if (!bsp_charger_ReadReg(REG14_PART_REV, &part_rev)) {
        return false;
    }

    /* 2. Configuration du Watchdog en priorité (pour éviter un reset intempestif) */
    if (!bsp_charger_WriteReg(REG07_TIMER_WATCHDOG, REG07_VAL)) return false;

    /* 3. Courant d'entrée (IINLIM = 2.0 A, ILIM actif) */
    if (!bsp_charger_WriteReg(REG00_IN_CURRENT_LIM, REG00_VAL)) return false;

    /* 4. Profil de charge spécifique Samsung INR18650-35E */
    if (!bsp_charger_WriteReg(REG04_FAST_CHG_CURRENT, REG04_VAL)) return false;     /* Fast Charge: 1664 mA */
    if (!bsp_charger_WriteReg(REG05_PRECHG_TERM_CURRENT, REG05_VAL)) return false;  /* Precharge: 192 mA, Term: 128 mA */
    if (!bsp_charger_WriteReg(REG06_CHG_VOLTAGE_LIM, REG06_VAL)) return false;      /* VREG: 4.208 V */

    /* 5. Minimum système (3.5 V pour le LDO 3.3V) et activation Boost OTG */
    if (!bsp_charger_WriteReg(REG03_SYS_MIN_CHG_CFG, REG03_VAL)) return false;

    /* 6. Configuration Boost : 5.126 V et limite de courant MAX à 2.15 A */
    if (!bsp_charger_WriteReg(REG0A_BOOST_CTRL, REG0A_VAL)) return false;

    /* 7. Démarrage ADC continu (1 Hz) pour télémétrie autonome */
    if (!bsp_charger_WriteReg(REG02_ADC_CTRL, REG02_VAL)) return false;

    /* 8. Première acquisition d'état */
    s_is_present = true;
    bsp_charger_UpdateTelemetry();

    return true;
}

bool bsp_charger_IsReady(void)
{
    return s_is_present;
}

void bsp_charger_Process(void)
{
    uint32_t now = HAL_GetTick();

    /* Auto-reconnexion toutes les 2s si le chargeur n'a pas été détecté au boot */
    if (!s_is_present) {
        if (now - s_last_adc_poll_tick >= 2000) {
            s_last_adc_poll_tick = now;
            bsp_charger_Init();
        }
        return;
    }

    /* 1. Si une interruption CHARGER_INT est survenue ou si le délai ADC (1s) est écoulé */
    if (s_int_pending || (now - s_last_adc_poll_tick >= 1000)) {
        s_int_pending = false;
        s_last_adc_poll_tick = now;
        bsp_charger_UpdateTelemetry();
    }

    /* 2. Réarmement périodique du Watchdog si activé (toutes les 15 secondes) */
#if (CHARGER_ENABLE_WATCHDOG == 1)
    if (now - s_last_wd_tick >= 15000) {
        s_last_wd_tick = now;
        bsp_charger_KickWatchdog();
    }
#endif
}

void bsp_charger_GetStatus(bsp_charger_status_t *status)
{
    if (status != NULL) {
        *status = s_status;
    }
}

bool bsp_charger_EnableBoost(bool enable)
{
    uint8_t bit_val = enable ? (1 << 5) : 0;
    return bsp_charger_UpdateBits(REG03_SYS_MIN_CHG_CFG, (1 << 5), bit_val);
}

void bsp_charger_PowerOff(void)
{
    /*
     * Mise en Ship Mode (suicide contrôlé) :
     * REG09 bit 5 (BATFET_DIS) = 1, bit 3 (BATFET_DLY) = 0 (immédiat).
     * Le BATFET s'ouvre, SYS tombe à 0 V et le STM32 s'éteint.
     */
    bsp_charger_UpdateBits(REG09_BATFET_CTRL, (1 << 5) | (1 << 3), (1 << 5));
}

bool bsp_charger_KickWatchdog(void)
{
    /* L'écriture de 1 sur WD_RST (REG03 bit 6) remet à zéro le timer du watchdog */
    return bsp_charger_UpdateBits(REG03_SYS_MIN_CHG_CFG, (1 << 6), (1 << 6));
}

bool bsp_charger_VerifyConfig(void)
{
    uint8_t r00 = 0, r03 = 0, r04 = 0, r06 = 0, r07 = 0, r0A = 0;

    if (!bsp_charger_ReadReg(REG00_IN_CURRENT_LIM, &r00)) return false;
    if (!bsp_charger_ReadReg(REG03_SYS_MIN_CHG_CFG, &r03)) return false;
    if (!bsp_charger_ReadReg(REG04_FAST_CHG_CURRENT, &r04)) return false;
    if (!bsp_charger_ReadReg(REG06_CHG_VOLTAGE_LIM, &r06)) return false;
    if (!bsp_charger_ReadReg(REG07_TIMER_WATCHDOG, &r07)) return false;
    if (!bsp_charger_ReadReg(REG0A_BOOST_CTRL, &r0A)) return false;

    /* Vérifications ciblées */
    bool ok = true;
    ok &= (r00 == REG00_VAL);
    ok &= ((r03 & 0x3E) == (REG03_VAL & 0x3E)); /* Vérifie OTG_CONFIG, CHG_CONFIG, SYS_MIN */
    ok &= (r04 == REG04_VAL);
    ok &= ((r06 & 0xFC) == (REG06_VAL & 0xFC)); /* Vérifie VREG */
    ok &= ((r07 & 0x30) == (REG07_VAL & 0x30)); /* Vérifie Watchdog */
    ok &= ((r0A & 0xF7) == (REG0A_VAL & 0xF7)); /* Vérifie BOOSTV et BOOST_LIM */

    return ok;
}

bool bsp_charger_DumpRegisters(bsp_charger_raw_regs_t *raw)
{
    if (raw == NULL || s_hi2c == NULL) return false;

    /* Lecture séquentielle des 21 registres */
    for (uint8_t i = 0; i < BQ25896_NUM_REGS; i++) {
        if (!bsp_charger_ReadReg(i, &raw->regs[i])) {
            return false;
        }
    }
    return true;
}

void bsp_charger_OnInterrupt(void)
{
    s_int_pending = true;
}

/* ========================================================================= */
/*                    MISE À JOUR DE LA TÉLÉMÉTRIE (ADC)                     */
/* ========================================================================= */

static void bsp_charger_UpdateTelemetry(void)
{
    uint8_t reg0b = 0, reg0c_1 = 0, reg0c_2 = 0;
    uint8_t reg0e = 0, reg0f = 0, reg11 = 0, reg12 = 0;

    /* 1. Lecture de l'état VBUS et Charge (REG0B) */
    if (bsp_charger_ReadReg(REG0B_VBUS_CHG_STAT, &reg0b)) {
        s_status.vbus_stat = (bsp_charger_vbus_stat_t)((reg0b >> 5) & 0x07);
        s_status.chrg_stat = (bsp_charger_chrg_stat_t)((reg0b >> 3) & 0x03);
        s_status.vbus_good = ((reg0b & (1 << 2)) != 0); /* PG_STAT */
        s_status.is_charging = (s_status.chrg_stat == CHARGER_CHRG_PRECHARGE ||
                                s_status.chrg_stat == CHARGER_CHRG_FAST_CHARGE);
        s_status.is_charge_done = (s_status.chrg_stat == CHARGER_CHRG_DONE);
        s_status.is_boost_active = (s_status.vbus_stat == CHARGER_VBUS_OTG_BOOST);
    }

    /* 2. Double lecture du registre de défauts REG0C (spécification TI pour acquittement) */
    bsp_charger_ReadReg(REG0C_FAULT_REG, &reg0c_1);
    bsp_charger_ReadReg(REG0C_FAULT_REG, &reg0c_2);
    s_status.fault_reg = reg0c_1 | reg0c_2;

    /* 3. Tension Batterie VBAT (REG0E : offset 2304 mV, pas de 20 mV) */
    if (bsp_charger_ReadReg(REG0E_ADC_BATV, &reg0e)) {
        s_status.vbat_mv = 2304 + (uint16_t)(reg0e & 0x7F) * 20;
    }

    /* 4. Tension Système VSYS (REG0F : offset 2304 mV, pas de 20 mV) */
    if (bsp_charger_ReadReg(REG0F_ADC_SYSV, &reg0f)) {
        s_status.vsys_mv = 2304 + (uint16_t)(reg0f & 0x7F) * 20;
    }

    /* 5. Tension Entrée VBUS (REG11 : offset 2600 mV, pas de 100 mV si VBUS présent) */
    if (bsp_charger_ReadReg(REG11_ADC_VBUSV, &reg11)) {
        if (reg11 & (1 << 7)) { /* Bit VBUS_GD */
            s_status.vbus_mv = 2600 + (uint16_t)(reg11 & 0x7F) * 100;
        } else {
            s_status.vbus_mv = 0;
        }
    }

    /* 6. Courant de charge instantané ICHG (REG12 : pas de 50 mA) */
    if (bsp_charger_ReadReg(REG12_ADC_ICHGR, &reg12)) {
        s_status.ichg_ma = (uint16_t)(reg12 & 0x7F) * 50;
    }
}

/* ========================================================================= */
/*                    FONCTIONS D'AFFICHAGE ET DÉBOGAGE                      */
/* ========================================================================= */

void bsp_charger_PrintStatus(void)
{
    const char *vbus_str[] = { "None", "USB SDP", "Adapter", "Unknown", "Unknown", "Unknown", "Unknown", "OTG Boost" };
    const char *chrg_str[] = { "Not Charging", "Pre-Charge", "Fast Charging", "Charge Done" };
    (void)vbus_str;
    (void)chrg_str;

    printf("\r\n================ BQ25896 STATUS ================\r\n");
    printf(" VBUS : %u mV [%s] | PG: %s\r\n", s_status.vbus_mv,
           (s_status.vbus_stat <= 7) ? vbus_str[s_status.vbus_stat] : "Unknown",
           s_status.vbus_good ? "GOOD" : "NO");
    printf(" VBAT : %u mV | VSYS: %u mV\r\n", s_status.vbat_mv, s_status.vsys_mv);
    printf(" ICHG : %u mA | State: %s\r\n", s_status.ichg_ma,
           (s_status.chrg_stat <= 3) ? chrg_str[s_status.chrg_stat] : "Unknown");
    printf(" 5V Boost : %s\r\n", s_status.is_boost_active ? "ACTIVE (5V ON)" : "INACTIVE");
    if (s_status.fault_reg == 0) {
        printf(" FAULTS   : None (0x00)\r\n");
    } else {
        printf(" FAULTS   : 0x%02X [ ", s_status.fault_reg);
        if (s_status.fault_reg & CHARGER_FAULT_WATCHDOG) printf("WATCHDOG ");
        if (s_status.fault_reg & CHARGER_FAULT_BOOST) printf("BOOST_OVERLOAD ");
        if (s_status.fault_reg & CHARGER_FAULT_CHRG_INPUT) printf("CHRG_INPUT ");
        if (s_status.fault_reg & CHARGER_FAULT_CHRG_THERMAL) printf("THERMAL_SHUTDOWN ");
        if (s_status.fault_reg & CHARGER_FAULT_BAT_OVP) printf("BAT_OVP ");
        if (s_status.fault_reg & CHARGER_FAULT_NTC_MASK) printf("NTC_FAULT ");
        printf("]\r\n");
    }
    printf("================================================\r\n");
}

void bsp_charger_PrintDump(void)
{
    bsp_charger_raw_regs_t raw;
    if (!bsp_charger_DumpRegisters(&raw)) {
        printf("[BQ25896] Dump failed (I2C error)\r\n");
        return;
    }
    printf("\r\n--- BQ25896 REGISTERS DUMP (0x00..0x14) ---\r\n");
    for (uint8_t i = 0; i < BQ25896_NUM_REGS; i++) {
        printf(" REG%02X : 0x%02X\r\n", i, raw.regs[i]);
    }
    printf("-------------------------------------------\r\n");
}
