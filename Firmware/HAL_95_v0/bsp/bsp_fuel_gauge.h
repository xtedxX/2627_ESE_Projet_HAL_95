/*
 * bsp_fuel_gauge.h
 *
 * Driver BSP pour la jauge de batterie (Fuel Gauge) BQ27220 (Texas Instruments).
 * Algorithme CEDV (Compensated End-of-Discharge Voltage) avec intégration coulombmétrique.
 * Mesure haute précision sur résistance shunt de 10 mΩ.
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Aucune dépendance matérielle STM32 / HAL exposée dans ce header (isolation BSP / APP)
 * - Exécution 100% non-bloquante et zéro allocation dynamique
 * - Télémétrie en unités physiques réelles (mV, mA, %, mAh, °C)
 */

#ifndef BSP_FUEL_GAUGE_H_
#define BSP_FUEL_GAUGE_H_

#include <stdint.h>
#include <stdbool.h>

/* --- Masques de bits pour le registre BatteryStatus (Commandes 0x0A / 0x0B) --- */
#define FG_STATUS_OTC               (1U << 15) /* Alarme Surchauffe en charge */
#define FG_STATUS_OTD               (1U << 14) /* Alarme Surchauffe en décharge */
#define FG_STATUS_TCA               (1U << 11) /* Alarme Fin de charge requise */
#define FG_STATUS_TDA               (1U << 10) /* Alarme Fin de décharge requise (seuil critique) */
#define FG_STATUS_RCA               (1U << 7)  /* Alerte Capacité restante faible */
#define FG_STATUS_RTA               (1U << 6)  /* Alerte Temps restant faible */
#define FG_STATUS_INIT              (1U << 5)  /* Jauge en cours d'initialisation */
#define FG_STATUS_DSG               (1U << 4)  /* En décharge ou repos (0 = charge active) */
#define FG_STATUS_FC                (1U << 3)  /* Batterie pleine (Full Charge) */
#define FG_STATUS_FD                (1U << 2)  /* Batterie totalement déchargée (Full Discharge) */

/**
 * @brief Structure de télémétrie complète de la jauge BQ27220
 */
typedef struct {
    uint16_t voltage_mv;       /* Tension de la cellule (mV) */
    int16_t  current_ma;       /* Courant instantané (mA, signé : >0 charge, <0 décharge) */
    int16_t  avg_current_ma;   /* Courant moyen filtré (mA, signé) */
    uint8_t  soc_pct;          /* État de charge relatif (State of Charge : 0 à 100 %) */
    uint16_t rem_cap_mah;      /* Capacité restante estimée (mAh) */
    uint16_t full_cap_mah;     /* Capacité apprise à pleine charge (Full Charge Capacity, mAh) */
    int16_t  temp_degc;        /* Température interne (°C) */
    uint8_t  soh_pct;          /* État de santé relatif de la batterie (State of Health : 0 à 100 %) */
    uint16_t cycle_count;      /* Nombre de cycles de décharge équivalents accumulés */
    uint16_t battery_status;   /* Registre brut des alertes et statuts (BatteryStatus) */
    bool     is_charging;      /* true si un courant de charge significatif entre dans l'accu */
    bool     is_discharging;   /* true si un courant sort de la batterie vers le système */
    bool     is_low_battery;   /* true si le drapeau d'alerte décharge TDA ou RCA est levé */
} bsp_fuel_gauge_status_t;

/**
 * @brief Structure des données brutes des commandes standard pour le débogage
 */
typedef struct {
    uint16_t device_type;      /* Devrait valoir 0x0220 */
    uint16_t temperature_raw;  /* Unité : 0.1 K */
    uint16_t voltage_raw;      /* mV */
    uint16_t battery_status;   /* Flags */
    int16_t  current_raw;      /* mA signé */
    uint16_t rem_cap_raw;      /* mAh */
    uint16_t full_cap_raw;     /* mAh */
    int16_t  avg_current_raw;  /* mA signé */
    uint16_t cycle_count_raw;  /* Cycles */
    uint16_t soc_raw;          /* % */
    uint16_t soh_raw;          /* % */
    uint16_t design_cap_raw;   /* mAh */
} bsp_fuel_gauge_raw_t;

/**
 * @brief Initialise le pilote BQ27220 (vérification de présence sur I2C3, lecture Device ID 0x0220).
 * @return true si la jauge répond correctement sur I2C3, false en cas d'erreur de bus.
 */
bool bsp_fuel_gauge_Init(void);

/**
 * @brief Indique si la jauge BQ27220 est opérationnelle et détectée sur I2C3.
 * @return true si présente et active.
 */
bool bsp_fuel_gauge_IsReady(void);

/**
 * @brief Traitement périodique non-bloquant de la jauge.
 *        À appeler dans la super-boucle principale. Rafraîchit les mesures à 1 Hz.
 */
void bsp_fuel_gauge_Process(void);

/**
 * @brief Récupère une copie instantanée de la télémétrie de la jauge.
 * @param status Pointeur vers la structure de destination.
 */
void bsp_fuel_gauge_GetStatus(bsp_fuel_gauge_status_t *status);

/**
 * @brief Callback à invoquer lors d'une interruption sur PB1 (FG_GPOUT).
 *        Signale un événement d'alerte ou de seuil critique (BAT_LOW).
 * @note  Fonction exécutée en contexte ISR : durée < 1 µs (mise à 1 d'un drapeau atomique).
 */
void bsp_fuel_gauge_OnInterrupt(void);

/**
 * @brief Lit l'ensemble des registres standard de télémétrie pour diagnostic.
 * @param raw Pointeur vers la structure recevant les valeurs 16-bits.
 * @return true si toutes les lectures I2C ont réussi.
 */
bool bsp_fuel_gauge_ReadRaw(bsp_fuel_gauge_raw_t *raw);

/**
 * @brief Affiche sur la console UART (printf / ST-LINK) le statut lisible de la jauge.
 */
void bsp_fuel_gauge_PrintStatus(void);

/**
 * @brief Affiche un dump complet des registres standard de la jauge sur la console.
 */
void bsp_fuel_gauge_PrintDump(void);

#endif /* BSP_FUEL_GAUGE_H_ */

