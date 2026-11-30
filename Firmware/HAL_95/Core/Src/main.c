/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Programme principal - Robot Autonome HAL_95
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_odometry.h"
#include "app_pid.h"
#include "bsp_apds9960_color.h"
#include "bsp_charger.h"
#include "bsp_drv8833.h"
#include "bsp_encoder.h"
#include "bsp_esp32_bt.h"
#include "bsp_fuel_gauge.h"
#include "bsp_neopixel.h"
#include "bsp_servo.h"
#include "bsp_tof.h"
#include "bsp_buzzer.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  TEST_CAN_IDLE = 0,        /* Veille : Anneau couleur BT manuelle ou éteint */
  TEST_CAN_APPROACHING,    /* Canette détectée : Anneau allumé en BLANC pour analyse */
  TEST_CAN_COLOR_DETECTED, /* Couleur identifiée : Anneau prend la couleur de la canette */
  TEST_CAN_HOLDING         /* Canette au contact / maintien */
} test_can_state_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static volatile bool s_flag_user_btn = false;
static volatile bool s_flag_qon_btn = false;
static volatile bool s_bt_connected = false;
static volatile bool s_bt_state_changed = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/**
 * @brief  Redirection du printf de la libc vers l'USART3 ST-LINK VCP.
 */
int __io_putchar(int ch) {
  HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, 10);
  return ch;
}

/* ========================================================================= */
/* DIAGNOSTIC D'URGENCE : FUEL GAUGE BQ27220 & CHARGEUR BQ25896 (BUS I2C3)   */
/* ========================================================================= */
static void run_emergency_fuel_gauge_diagnostic(void)
{
    printf("\r\n");
    printf("************************************************************\r\n");
    printf("     DIAGNOSTIC MATERIEL D'URGENCE : JAUGE DE BATTERIE      \r\n");
    printf("************************************************************\r\n");

    /* 1. État électrique physique des lignes I2C3 (PC8 = SCL, PC9 = SDA) */
    GPIO_PinState scl_pin = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8);
    GPIO_PinState sda_pin = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9);

    printf("[1. NIVEAUX PHYSIQUES I2C3]\r\n");
    printf("    -> SCL (PC8) : %s\r\n", (scl_pin == GPIO_PIN_SET) ? "HIGH (3.3V) [OK]" : "LOW (0V) [ALERTE COURT-CIRCUIT / PULL-UP ABSENTE]");
    printf("    -> SDA (PC9) : %s\r\n", (sda_pin == GPIO_PIN_SET) ? "HIGH (3.3V) [OK]" : "LOW (0V) [ALERTE COURT-CIRCUIT / LIGNE BLOQUEE]");

    if (scl_pin == GPIO_PIN_RESET || sda_pin == GPIO_PIN_RESET) {
        printf("    [!] AVERTISSEMENT : Au moins une ligne I2C3 est tiree a la masse !\r\n");
        printf("        Tentative de debloquage par 9 cycles d'horloge SCL...\r\n");

        HAL_I2C_DeInit(&hi2c3);
        GPIO_InitTypeDef g = {0};
        g.Pin = GPIO_PIN_8;
        g.Mode = GPIO_MODE_OUTPUT_OD;
        g.Pull = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOC, &g);

        for (int i = 0; i < 9; i++) {
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_RESET);
            HAL_Delay(1);
            HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8, GPIO_PIN_SET);
            HAL_Delay(1);
        }
        MX_I2C3_Init();

        scl_pin = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8);
        sda_pin = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_9);
        printf("    -> Apres reset bus : SCL=%d, SDA=%d\r\n", scl_pin, sda_pin);
    }

    /* 2. Scan complet du bus I2C3 (adresses 0x01 à 0x77) */
    printf("\r\n[2. SCAN GLOBAL DU BUS I2C3]\r\n");
    uint8_t devices_found = 0;
    for (uint8_t addr = 1; addr < 128; addr++) {
        if (HAL_I2C_IsDeviceReady(&hi2c3, (uint16_t)(addr << 1), 2, 5) == HAL_OK) {
            printf("    -> Peripherique detecte a l'adresse 7-bit : 0x%02X (8-bit: 0x%02X)", addr, (addr << 1));
            if (addr == 0x55) printf(" <=== [BQ27220 FUEL GAUGE]");
            if (addr == 0x6B) printf(" <=== [BQ25896 CHARGER]");
            printf("\r\n");
            devices_found++;
        }
    }
    if (devices_found == 0) {
        printf("    -> AUCUN peripherique n'a repondu (ACK) sur I2C3.\r\n");
    } else {
        printf("    -> Total : %u peripherique(s) actif(s) sur I2C3.\r\n", devices_found);
    }

    /* 3. Test spécifique du BQ27220 (Adresse 0x55 / 0xAA) */
    printf("\r\n[3. TEST CIBLE BQ27220 (FUEL GAUGE - 0x55)]\r\n");
    HAL_StatusTypeDef fg_status = HAL_I2C_IsDeviceReady(&hi2c3, 0x55 << 1, 5, 20);
    if (fg_status == HAL_OK) {
        printf("    -> PING I2C : REUSSI (ACK recu) ! La jauge est VIVANTE sur I2C3 !\r\n");

        uint8_t buf[2] = {0};

        /* Lecture Tension (0x08) */
        if (HAL_I2C_Mem_Read(&hi2c3, 0x55 << 1, 0x08, I2C_MEMADD_SIZE_8BIT, buf, 2, 20) == HAL_OK) {
            uint16_t v = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
            printf("    -> TENSION BATTERIE (Voltage 0x08) : %u mV (%u.%03u V)\r\n", v, v / 1000, v % 1000);
        } else {
            printf("    -> Echec lecture registre Tension (0x08)\r\n");
        }

        /* Lecture Temperature (0x06 - unite : 0.1 K, conversion 100% arithmetique entiere) */
        if (HAL_I2C_Mem_Read(&hi2c3, 0x55 << 1, 0x06, I2C_MEMADD_SIZE_8BIT, buf, 2, 20) == HAL_OK) {
            uint16_t raw_temp = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
            int32_t t_ddeg = (int32_t)raw_temp - 2731; /* Dixiemes de degres Celsius */
            int32_t t_int = t_ddeg / 10;
            int32_t t_dec = (t_ddeg >= 0) ? (t_ddeg % 10) : (-t_ddeg % 10);
            printf("    -> TEMPERATURE (Temp 0x06)        : %ld.%ld deg C\r\n", (long)t_int, (long)t_dec);
        }

        /* Lecture State of Charge (0x2C - commande standard BQ27220 en %) */
        if (HAL_I2C_Mem_Read(&hi2c3, 0x55 << 1, 0x2C, I2C_MEMADD_SIZE_8BIT, buf, 2, 20) == HAL_OK) {
            uint16_t soc = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
            printf("    -> ETAT DE CHARGE (SOC 0x2C)       : %u %%\r\n", soc);
        }

        /* Lecture Capacite Restante (0x10 - en mAh) */
        if (HAL_I2C_Mem_Read(&hi2c3, 0x55 << 1, 0x10, I2C_MEMADD_SIZE_8BIT, buf, 2, 20) == HAL_OK) {
            uint16_t rem_cap = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
            printf("    -> CAPACITE RESTANTE (RemCap 0x10) : %u mAh\r\n", rem_cap);
        }

        /* Lecture Courant (0x0C) */
        if (HAL_I2C_Mem_Read(&hi2c3, 0x55 << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, buf, 2, 20) == HAL_OK) {
            int16_t cur = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
            printf("    -> COURANT INSTANTANE (Current 0x0C): %d mA\r\n", cur);
        }

        /* Device Type via sous-commande Control 0x0001 */
        uint8_t tx_cmd[2] = {0x01, 0x00};
        if (HAL_I2C_Mem_Write(&hi2c3, 0x55 << 1, 0x00, I2C_MEMADD_SIZE_8BIT, tx_cmd, 2, 20) == HAL_OK) {
            HAL_Delay(2);
            if (HAL_I2C_Mem_Read(&hi2c3, 0x55 << 1, 0x40, I2C_MEMADD_SIZE_8BIT, buf, 2, 20) == HAL_OK) {
                uint16_t dt = (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
                printf("    -> DEVICE TYPE (Control 0x0001)   : 0x%04X (Attendu: 0x0220)\r\n", dt);
                if (dt == 0x0220) {
                    printf("       ===> VERDICT : BQ27220 EST EN PARFAITE SANTE ET TOTALEMENT FONCTIONNEL !\r\n");
                }
            }
        }
    } else {
        printf("    -> PING I2C : ECHEC BQ27220 (Statut HAL: %d, ErrorCode: 0x%08lX)\r\n",
               fg_status, (unsigned long)hi2c3.ErrorCode);
        if (hi2c3.ErrorCode & HAL_I2C_ERROR_AF) {
            printf("       => DIAGNOSTIC : NACK (Acknowledge Failure) !\r\n");
            printf("          La jauge BQ27220 ne repond pas sur le bus.\r\n");
            printf("          Causes possibles suite a inversion de polarite :\r\n");
            printf("          1. Le chip BQ27220 a crame (diode substrat interne griffee).\r\n");
            printf("          2. Une resistance de protection ou piste d'alim BAT a fondu.\r\n");
            printf("          3. Le BQ27220 n'est plus alimente (verifier VDD / BAT au multimetre).\r\n");
        } else if (hi2c3.ErrorCode & HAL_I2C_ERROR_TIMEOUT) {
            printf("       => DIAGNOSTIC : TIMEOUT (Bus bloque ou ligne tiree a la masse) !\r\n");
        }
    }

    /* 4. Test spécifique du BQ25896 (Chargeur - 0x6B) */
    printf("\r\n[4. TEST CIBLE BQ25896 (CHARGEUR - 0x6B)]\r\n");
    HAL_StatusTypeDef chg_status = HAL_I2C_IsDeviceReady(&hi2c3, 0x6B << 1, 5, 20);
    if (chg_status == HAL_OK) {
        printf("    -> PING I2C : REUSSI (ACK recu) ! Le chargeur BQ25896 est VIVANT !\r\n");
        uint8_t regval = 0;
        if (HAL_I2C_Mem_Read(&hi2c3, 0x6B << 1, 0x0B, I2C_MEMADD_SIZE_8BIT, &regval, 1, 20) == HAL_OK) {
            printf("    -> REG0B (Part ID / PN)           : 0x%02X (PN: %d, Rev: %d)\r\n", 
                   regval, (regval >> 3) & 0x07, regval & 0x07);
        }
        if (HAL_I2C_Mem_Read(&hi2c3, 0x6B << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, &regval, 1, 20) == HAL_OK) {
            printf("    -> REG0C (Fault Register)         : 0x%02X\r\n", regval);
            if (regval & (1 << 3)) printf("       [!] BAT_FAULT signale par le chargeur !\r\n");
            if (regval & (1 << 5)) printf("       [!] CHRG_FAULT signale par le chargeur !\r\n");
            if (regval & (1 << 6)) printf("       [!] BOOST_FAULT signale par le chargeur !\r\n");
            if (regval == 0)       printf("       [OK] Aucun defaut signale par le chargeur.\r\n");
        }
        if (HAL_I2C_Mem_Read(&hi2c3, 0x6B << 1, 0x0E, I2C_MEMADD_SIZE_8BIT, &regval, 1, 20) == HAL_OK) {
            uint16_t vbat_mv = 2304 + (uint16_t)(regval & 0x7F) * 20;
            printf("    -> REG0E (Tension VBAT mesuree par chargeur) : %u mV (%u.%03u V)\r\n",
                   vbat_mv, vbat_mv / 1000, vbat_mv % 1000);
        }
    } else {
        printf("    -> PING I2C : ECHEC BQ25896 (Statut HAL: %d, ErrorCode: 0x%08lX)\r\n",
               chg_status, (unsigned long)hi2c3.ErrorCode);
    }
    printf("************************************************************\r\n\r\n");
}

/**
 * @brief  Retourne le libellé textuel de l'état de test de la canette.
 */
static const char* can_state_name(test_can_state_t state) {
  switch (state) {
  case TEST_CAN_IDLE:           return "VEILLE";
  case TEST_CAN_APPROACHING:    return "APPROCHE";
  case TEST_CAN_COLOR_DETECTED: return "COULEUR_OK";
  case TEST_CAN_HOLDING:        return "CONTACT";
  default:                      return "INCONNU";
  }
}

/**
 * @brief  Gestionnaire unifié de l'affichage des LEDs NeoPixel avec préemption :
 *         1. PRIORITÉ HAUTE : Détection de canette en cours (Blanc en approche, couleur canette identifiée)
 *         2. PRIORITÉ SECONDAIRE : Couleur manuelle ordonnée par Bluetooth (ex: "ORANGE", reste allumée jusqu'à "NOIR")
 *         3. DÉFAUT : Éteint (Noir)
 */
static void update_neopixel_display(test_can_state_t can_state, detected_color_t locked_color) {
  static uint8_t s_last_r = 255, s_last_g = 255, s_last_b = 255;
  uint8_t target_r = 0, target_g = 0, target_b = 0;

  /* 1. Priorité absolue (Préemption) : Canette détectée par les capteurs */
  if (can_state == TEST_CAN_APPROACHING) {
    /* Éclairage blanc d'approche pour analyse spectrométrique */
    target_r = 30; target_g = 30; target_b = 30;
  }
  else if (can_state == TEST_CAN_COLOR_DETECTED || can_state == TEST_CAN_HOLDING) {
    /* Affichage de la couleur de canette détectée */
    switch (locked_color) {
    case COLOR_RED:   target_r = 30; target_g = 0;  target_b = 0;  break;
    case COLOR_GREEN: target_r = 0;  target_g = 30; target_b = 0;  break;
    case COLOR_BLUE:  target_r = 0;  target_g = 0;  target_b = 30; break;
    case COLOR_WHITE: target_r = 30; target_g = 30; target_b = 30; break;
    default:          target_r = 30; target_g = 30; target_b = 30; break;
    }
  }
  /* 2. Priorité secondaire : Couleur manuelle ordonnée via Bluetooth */
  else {
    bsp_bt_manual_color_t bt_col;
    bsp_esp32_bt_get_manual_color(&bt_col);
    if (bt_col.active) {
      target_r = bt_col.r;
      target_g = bt_col.g;
      target_b = bt_col.b;
    } else {
      target_r = 0;
      target_g = 0;
      target_b = 0;
    }
  }

  /* Rafraîchissement matériel uniquement en cas de changement pour économiser le CPU/DMA */
  if (target_r != s_last_r || target_g != s_last_g || target_b != s_last_b) {
    s_last_r = target_r;
    s_last_g = target_g;
    s_last_b = target_b;
    bsp_neopixel_Fill(target_r, target_g, target_b);
    bsp_neopixel_Send();
  }
}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_USB_PCD_Init();
  MX_I2C3_Init();
  MX_TIM15_Init();
  MX_USART3_UART_Init();

  /* USER CODE BEGIN 2 */
  printf("\r\n\r\n");
  printf("============================================================\r\n");
  printf("   HAL_95 - TELEOPERATION BLUETOOTH & DETECTION CANETTE     \r\n");
  printf("  Moteurs DRV8833 : ACTIFS (Pilotage ZQSD / Terminal PC)    \r\n");
  printf("  Servo Pince TIM8: ACTIF (Point milieu 90 deg, coupure PWM 300 ms) \r\n");
  printf("  Capteurs : APDS-9960 (Couleur & Prox) + 2x VL53L0X (ToFs) \r\n");
  printf("  LEDs NeoPixels : Commande BT ('ORANGE'..'NOIR') + Préemption canette\r\n");
  printf("============================================================\r\n");

  /* Maintien du chargeur pour désactiver son watchdog et activer le Boost 5V */
  if (!bsp_charger_Init()) {
    printf("[CHARGER] AVERTISSEMENT : BQ25896 introuvable sur I2C3\r\n");
  }

  /* Initialisation Moteurs DRV8833 pour pilotage Bluetooth */
  if (bsp_drv8833_Init()) {
    printf("[DRV8833] Moteurs initialises et prets pour pilotage Bluetooth !\r\n");
  } else {
    printf("[DRV8833] AVERTISSEMENT : Echec initialisation DRV8833 !\r\n");
  }

  /* Initialisation Servomoteur Pince (TIM8_CH1) avec protection anti-chauffe */
  if (bsp_servo_Init()) {
    printf("[SERVO] Servomoteur INITIALISE au neutre (90 deg). Protection anti-chauffe active (PWM coupe apres 300 ms).\r\n");
  } else {
    printf("[SERVO] ERREUR : Echec initialisation TIM8 CH1 (PWM)\r\n");
  }

  /* Initialisation NeoPixels */
  bsp_neopixel_Init();
  bsp_neopixel_Clear();
  bsp_neopixel_Send();
  printf("[NEOPIXEL] Anneau 12 LEDs initialise (max 30)\r\n");

  /* Initialisation Capteur Couleur / Proximité APDS-9960 */
  if (bsp_color_Init()) {
    printf("[COLOR] APDS9960 initialise sur I2C1 (0x39)\r\n");
  } else {
    printf("[COLOR] AVERTISSEMENT : APDS9960 non detecte sur I2C1\r\n");
  }

  /* Initialisation Télémètres ToF */
  if (bsp_tof_Init()) {
    printf("[TOF] Telemetres VL53L0X initialises (Droit: 0x30, Gauche: 0x29)\r\n");
  } else {
    printf("[TOF] AVERTISSEMENT : Echec initialisation VL53L0X sur I2C1\r\n");
  }

  /* Initialisation Jauge Batterie BQ27220 (I2C3) */
  if (bsp_fuel_gauge_Init()) {
    printf("[FUEL_GAUGE] BQ27220 initialise sur I2C3\r\n");
  } else {
    printf("[FUEL_GAUGE] AVERTISSEMENT : BQ27220 non detecte sur I2C3\r\n");
  }

  /* Initialisation Passerelle Bluetooth ESP32-C3 (USART1 DMA) */
  if (bsp_esp32_bt_init(&huart1) == BSP_ESP32_BT_OK) {
    printf("[ESP32-BT] Passerelle Bluetooth activee sur USART1 (460800 bauds)\r\n");
  } else {
    printf("[ESP32-BT] ERREUR : Initialisation Bluetooth USART1 echouee\r\n");
  }

  /* Initialisation Buzzer Piezo (TIM15_CH2 sur PB15) */
  bsp_buzzer_Init();
  bsp_buzzer_Beep(BUZZER_NOTE_A4, 150); /* Bip de démarrage 440 Hz (150 ms) */
  printf("[BUZZER] Buzzer piezo initialise sur PB15 (TIM15_CH2)\r\n");

  /* Diagnostic d'urgence Fuel Gauge & Charger dès le boot */
  run_emergency_fuel_gauge_diagnostic();

  printf("\r\n[SYSTEME PRET] Connectez le terminal Quantum pour piloter le robot !\r\n");

  test_can_state_t can_state = TEST_CAN_IDLE;
  detected_color_t locked_color = COLOR_UNKNOWN;
  uint32_t last_telemetry_print = HAL_GetTick();
  uint32_t last_absence_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    uint32_t now = HAL_GetTick();

    /* 0. Heartbeat visuel LED STATUS (PC14) - Clignotement 1 Hz (500 ms) */
    static uint32_t s_last_hb = 0;
    if ((now - s_last_hb) >= 500U) {
      s_last_hb = now;
      HAL_GPIO_TogglePin(STATUS_GPIO_Port, STATUS_Pin);
    }

    /* 1. Traitement non-bloquant des sous-systèmes matériels */
    bsp_charger_Process();
    bsp_fuel_gauge_Process();
    bsp_tof_Process();
    bsp_color_Process();
    bsp_servo_Process();
    bsp_buzzer_Process();
    bsp_esp32_bt_process();

    /* 2. Bouton utilisateur USER_BTN (Diagnostic immediat + Envoi telemetrie) */
    if (s_flag_user_btn) {
      s_flag_user_btn = false;
      bsp_buzzer_Beep(BUZZER_NOTE_C5, 80);
      printf("\r\n[USER_BTN] Appui bouton detecte ! Diagnostic jauge immediat...\r\n");
      run_emergency_fuel_gauge_diagnostic();
      bsp_esp32_bt_send_sensors_telemetry();
    }

    /* 3. Traitement différé de l'appui sur nQON (Ship Mode) */
    if (s_flag_qon_btn) {
      s_flag_qon_btn = false;
      printf("\r\n[nQON] Demande d'arret (Ship Mode / coupure BATFET)...\r\n");
      bsp_charger_PowerOff();
    }

    /* 3bis. Surveillance du lien Bluetooth (Fail-Safe matériel sur EXTI0 / PB0) */
    if (s_bt_state_changed) {
      s_bt_state_changed = false;
      if (s_bt_connected) {
        printf("\r\n[BT] Lien Bluetooth CONNECTE (ESP32 STATE = HIGH)\r\n");
      } else {
        printf("\r\n[BT FAIL-SAFE] Lien Bluetooth ROMPU (ESP32 STATE = LOW) -> Moteurs stoppes !\r\n");
      }
    }

    /* 4. Données capteurs instantanées */
    uint16_t prox = bsp_color_GetProximity();
    uint16_t dist_r = bsp_tof_GetDistanceRight();
    uint16_t dist_l = bsp_tof_GetDistanceLeft();
    detected_color_t current_color = bsp_color_GetColor();

    bool presence   = (prox >= 18) || (dist_r < 250 && dist_r > 15) || (dist_l < 250 && dist_l > 15);
    bool very_close = (prox >= 25) || (dist_r < 130 && dist_r > 15) || (dist_l < 130 && dist_l > 15);
    bool absent     = (prox < 14) && (dist_r > 270 || dist_r == 0) && (dist_l > 270 || dist_l == 0);

    /* 5. Machine à états détection canette */
    switch (can_state) {
    case TEST_CAN_IDLE:
      if (very_close) {
        can_state = TEST_CAN_HOLDING;
        locked_color = (current_color != COLOR_UNKNOWN) ? current_color : COLOR_UNKNOWN;
        if (locked_color == COLOR_RED || locked_color == COLOR_GREEN) {
          bsp_buzzer_PlayTargetDetected();
        } else if (locked_color != COLOR_UNKNOWN) {
          bsp_buzzer_PlayErrorAlert();
        }
        bsp_esp32_bt_send("[HAL-95] CANETTE,CONTACT\r\n");
        printf("\r\n[CANETTE] >>> Canette detectee directement au contact !\r\n");
      } else if (presence) {
        can_state = TEST_CAN_APPROACHING;
        locked_color = COLOR_UNKNOWN;
        last_absence_tick = now;
        printf("\r\n[CANETTE] >>> Approche detectee (Prox: %u, ToF D:%u G:%u mm) ! Eclairage blanc actif.\r\n",
               prox, dist_r, dist_l);
      }
      break;

    case TEST_CAN_APPROACHING:
    case TEST_CAN_COLOR_DETECTED:
      if (absent) {
        if ((now - last_absence_tick) >= 400U) {
          can_state = TEST_CAN_IDLE;
          locked_color = COLOR_UNKNOWN;
          printf("[CANETTE] Champ libre. Retour veille (couleur BT restauree si active).\r\n");
        }
      } else {
        last_absence_tick = now;
        bool close_for_color = (prox >= 10U) || (dist_r < 120U) || (dist_l < 120U);

        if (close_for_color && current_color != COLOR_UNKNOWN && locked_color != current_color) {
          locked_color = current_color;
          can_state = TEST_CAN_COLOR_DETECTED;

          /* Feedback sonore selon statut de la canette : Cible (BEEP joyeux) vs Piège (BUZZ ERROR) */
          if (locked_color == COLOR_RED || locked_color == COLOR_GREEN) {
            bsp_buzzer_PlayTargetDetected();
          } else {
            bsp_buzzer_PlayErrorAlert();
          }

          color_sensor_data_t cdata;
          bsp_color_GetData(&cdata);
          uint32_t s = (uint32_t)cdata.red + cdata.green + cdata.blue;
          uint32_t rp = s ? ((uint32_t)cdata.red * 100U) / s : 0;
          uint32_t gp = s ? ((uint32_t)cdata.green * 100U) / s : 0;
          uint32_t bp = s ? ((uint32_t)cdata.blue * 100U) / s : 0;

          printf("\r\n[CANETTE] >>> COULEUR IDENTIFIEE : %s ! Anneau illumine en %s (preemption sur BT).\r\n",
                 bsp_color_GetColorName(locked_color),
                 bsp_color_GetColorName(locked_color));
          printf("          (R:%u G:%u B:%u C:%u | R:%lu%% G:%lu%% B:%lu%% | Prox:%u)\r\n",
                 cdata.red, cdata.green, cdata.blue, cdata.clear, rp, gp, bp, prox);
        }

        if (very_close) {
          can_state = TEST_CAN_HOLDING;
          bsp_esp32_bt_send("[HAL-95] CANETTE,CONTACT\r\n");
        }
      }
      break;

    case TEST_CAN_HOLDING:
      if (absent) {
        if ((now - last_absence_tick) >= 500U) {
          can_state = TEST_CAN_IDLE;
          locked_color = COLOR_UNKNOWN;
          printf("\r\n[CANETTE] Canette retiree ! Retour veille (couleur BT restauree si active).\r\n");
        }
      } else {
        last_absence_tick = now;
        if (current_color != COLOR_UNKNOWN && locked_color != current_color) {
          locked_color = current_color;
          /* Déclenchement du buzzer même si la canette a été placée directement au contact ! */
          if (locked_color == COLOR_RED || locked_color == COLOR_GREEN) {
            bsp_buzzer_PlayTargetDetected();
          } else {
            bsp_buzzer_PlayErrorAlert();
          }
          printf("[CANETTE] Couleur confirmee : %s\r\n", bsp_color_GetColorName(locked_color));
        }
      }
      break;

    default:
      can_state = TEST_CAN_IDLE;
      break;
    }

    /* 6. Mise à jour de l'anneau NeoPixel selon la règle de préemption */
    update_neopixel_display(can_state, locked_color);

    /* 7. Affichage télémétrique périodique ST-LINK (toutes les 600 ms) */
    if ((now - last_telemetry_print) >= 600U) {
      last_telemetry_print = now;
      color_sensor_data_t cdata;
      bsp_color_GetData(&cdata);
      drv8833_status_t mot_status;
      bsp_drv8833_GetStatus(&mot_status);

      bsp_bt_manual_color_t bt_col;
      bsp_esp32_bt_get_manual_color(&bt_col);

      printf("[CAN] %-10s | Mot G:%3d%% D:%3d%% | Prox:%3u | ToF D:%4u G:%4u | Col:%s | BT_LED:%s\r\n",
             can_state_name(can_state),
             (int)mot_status.speed_left_pct, (int)mot_status.speed_right_pct,
             prox, dist_r, dist_l,
             bsp_color_GetColorName(cdata.color),
             bt_col.active ? bt_col.name : "OFF");
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  RCC_OscInitStruct.OscillatorType =
      RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
 * @brief  Callback d'interruption externe EXTI (contexte ISR ultra-rapide).
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  uint32_t now = HAL_GetTick();

  if (GPIO_Pin == USER_BTN_Pin) {
    static uint32_t last_user_press = 0;
    if ((now - last_user_press) > 150) {
      last_user_press = now;
      HAL_GPIO_TogglePin(STATUS_GPIO_Port, STATUS_Pin);
      s_flag_user_btn = true;
    }
  } else if (GPIO_Pin == CHARGER_INT_Pin) {
    bsp_charger_OnInterrupt();
  } else if (GPIO_Pin == nQON_Pin) {
    static uint32_t last_qon_press = 0;
    if ((now - last_qon_press) > 200) {
      last_qon_press = now;
      s_flag_qon_btn = true;
    }
  } else if (GPIO_Pin == FG_GPOUT_Pin) {
    bsp_fuel_gauge_OnInterrupt();
  } else if (GPIO_Pin == DRV_nFAULT_Pin) {
    bsp_drv8833_OnInterrupt();
  } else if (GPIO_Pin == HC05_STATE_Pin) {
    bool connected = (HAL_GPIO_ReadPin(HC05_STATE_GPIO_Port, HC05_STATE_Pin) == GPIO_PIN_SET);
    s_bt_connected = connected;
    s_bt_state_changed = true;
    if (!connected) {
      /* FAIL-SAFE IMMEDIAT : Moteurs stoppes */
      bsp_drv8833_StopAll(DRV8833_STOP_BRAKE);
    }
  }
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {
}
#endif /* USE_FULL_ASSERT */
