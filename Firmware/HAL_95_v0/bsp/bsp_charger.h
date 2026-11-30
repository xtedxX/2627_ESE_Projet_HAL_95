/*
 * bsp_charger.h
 *
 * Driver BSP pour le chargeur de batterie et gestionnaire d'alimentation BQ25896.
 * Optimisé pour cellule Li-Ion Samsung INR18650-35E et mode Boost 5V (2.15 A).
 *
 * Conforme à EMBEDDED_ARCHITECTURE_SKILL.md :
 * - Aucune inclusion STM32 / HAL dans ce fichier d'en-tête (isolation BSP / APP)
 * - Exécution non-bloquante et zéro allocation dynamique
 * - Télémétrie en unités réelles (mV, mA) et diagnostic complet
 */

#ifndef BSP_CHARGER_H_
#define BSP_CHARGER_H_

#include <stdint.h>
#include <stdbool.h>

/* --- Options de configuration du pilote --- */
#define CHARGER_ENABLE_WATCHDOG    0   /* 0 = Désactivé (recommandé en dev/debug), 1 = Activé */
#define CHARGER_ICHG_MA            1664 /* Courant de charge rapide standard pour Samsung 35E (0.5C) */
#define CHARGER_VREG_MV            4208 /* Tension de fin de charge (4.208 V) */
#define CHARGER_SYS_MIN_MV         3500 /* Tension min du rail SYS pour garantir le LDO 3.3V */
#define CHARGER_BOOST_LIM_MAX      1    /* 1 = Limite Boost maximale à 2.15 A */

/* --- Nombre total de registres dans le BQ25896 (REG00 à REG14) --- */
#define BQ25896_NUM_REGS           21

/**
 * @brief Statut du bus d'entrée VBUS (REG0B bits [7:5])
 */
typedef enum {
    CHARGER_VBUS_NONE = 0,
    CHARGER_VBUS_USB_SDP = 1,
    CHARGER_VBUS_ADAPTER = 2,
    CHARGER_VBUS_OTG_BOOST = 7
} bsp_charger_vbus_stat_t;

/**
 * @brief État de la charge (REG0B bits [4:3])
 */
typedef enum {
    CHARGER_CHRG_NOT_CHARGING = 0,
    CHARGER_CHRG_PRECHARGE    = 1,
    CHARGER_CHRG_FAST_CHARGE  = 2,
    CHARGER_CHRG_DONE         = 3
} bsp_charger_chrg_stat_t;

/**
 * @brief Drapeaux de défaut (masques de bits pour REG0C)
 */
typedef enum {
    CHARGER_FAULT_NONE           = 0x00,
    CHARGER_FAULT_NTC_MASK       = 0x07,
    CHARGER_FAULT_BAT_OVP        = 0x08,
    CHARGER_FAULT_CHRG_INPUT     = 0x10,
    CHARGER_FAULT_CHRG_THERMAL   = 0x20,
    CHARGER_FAULT_CHRG_TIMER     = 0x30,
    CHARGER_FAULT_BOOST          = 0x40,
    CHARGER_FAULT_WATCHDOG       = 0x80
} bsp_charger_fault_mask_t;

/**
 * @brief Structure de télémétrie complète du chargeur
 */
typedef struct {
    uint16_t vbat_mv;                /* Tension batterie (mV) */
    uint16_t vsys_mv;                /* Tension système SYS (mV) */
    uint16_t vbus_mv;                /* Tension entrée VBUS (mV) */
    uint16_t ichg_ma;                /* Courant de charge instantané (mA) */
    bsp_charger_vbus_stat_t vbus_stat;/* Type de source détectée */
    bsp_charger_chrg_stat_t chrg_stat;/* Statut d'avancement de la charge */
    bool vbus_good;                  /* true si une alimentation externe valide est présente */
    bool is_charging;                /* true si charge active (Pre-charge ou Fast-charge) */
    bool is_charge_done;             /* true si batterie pleine à 100% */
    bool is_boost_active;            /* true si le convertisseur Boost 5V génère la tension */
    uint8_t fault_reg;               /* Valeur brute du registre REG0C (0 = aucun défaut) */
} bsp_charger_status_t;

/**
 * @brief Tableau brut de relecture de tous les registres pour débogage
 */
typedef struct {
    uint8_t regs[BQ25896_NUM_REGS];
} bsp_charger_raw_regs_t;

/**
 * @brief Initialise le BQ25896 (I2C3, profil Samsung 35E, Boost 5V à 2.15A, ADC).
 * @return true si la communication I2C a réussi et les paramètres sont appliqués.
 */
bool bsp_charger_Init(void);

/**
 * @brief Indique si le chargeur BQ25896 est opérationnel et détecté sur I2C3.
 * @return true si présent et initialisé.
 */
bool bsp_charger_IsReady(void);

/**
 * @brief Traitement périodique non-bloquant du chargeur.
 *        À appeler régulièrement dans la boucle principale ou super-boucle.
 *        Gère le rafraîchissement ADC et le watchdog si activé.
 */
void bsp_charger_Process(void);

/**
 * @brief Récupère une copie instantanée de la télémétrie et de l'état du chargeur.
 * @param status Pointeur vers la structure de destination.
 */
void bsp_charger_GetStatus(bsp_charger_status_t *status);

/**
 * @brief Active ou désactive le mode Boost (OTG) via I2C (REG03 bit 5).
 * @param enable true pour autoriser le Boost 5V, false pour le couper.
 * @return true si la commande I2C a été acquittée.
 */
bool bsp_charger_EnableBoost(bool enable);

/**
 * @brief Exécute le "suicide" contrôlé du microcontrôleur :
 *        Active le mode Ship Mode (BATFET_DIS = 1) pour couper le rail SYS.
 *        Le régulateur 3.3V s'éteint et le STM32 perd son alimentation.
 * @note  Pour rallumer le système : appui de ~1 seconde sur le bouton nQON ou branchement USB.
 */
void bsp_charger_PowerOff(void);

/**
 * @brief Réarme le Watchdog I2C du BQ25896 (WD_RST).
 * @return true si le kick a réussi.
 */
bool bsp_charger_KickWatchdog(void);

/**
 * @brief Relecture et vérification bit à bit de la configuration programmée.
 * @return true si les registres en mémoire du composant correspondent aux réglages voulus.
 */
bool bsp_charger_VerifyConfig(void);

/**
 * @brief Lit d'un seul bloc l'intégralité des 21 registres (REG00 à REG14) pour débogage.
 * @param raw Structure recevant les 21 octets.
 * @return true si la lecture I2C s'est déroulée avec succès.
 */
bool bsp_charger_DumpRegisters(bsp_charger_raw_regs_t *raw);

/**
 * @brief Callback à invoquer lors d'une interruption sur PB11 (CHARGER_INT).
 *        Signale au driver qu'un événement ou défaut vient de survenir.
 */
void bsp_charger_OnInterrupt(void);

/**
 * @brief Affiche sur la console ST-LINK (printf / huart3) un résumé lisible de l'état du chargeur.
 */
void bsp_charger_PrintStatus(void);

/**
 * @brief Affiche sur la console ST-LINK le dump hexadécimal des 21 registres (REG00 à REG14).
 */
void bsp_charger_PrintDump(void);

#endif /* BSP_CHARGER_H_ */

