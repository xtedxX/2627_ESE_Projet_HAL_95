---
name: hal95-stm32g4-firmware
description: >-
  Guidelines unifiées pour développer, optimiser et déboguer le firmware C du robot HAL_95 sur STM32G431 (Cortex-M4F @ 170 MHz, CubeMX HAL, CMake, bare-metal et migration FreeRTOS). À utiliser pour créer ou modifier des drivers BSP (bsp_*), modules applicatifs (app/), tâches/queues/mutex FreeRTOS, interruptions/DMA, protocoles (I2C, UART, PWM, encodeurs) ou optimiser RAM/Flash.
---

# HAL_95 — Skill Firmware STM32G431 (Architecture, Temps Réel, FreeRTOS & Mémoire)

Ce skill synthétise les directives pertinentes de l'architecture du projet (`EMBEDDED_ARCHITECTURE_SKILL.md`) et de tous les guides fournis (`SKILL_embed.md`, `SKILL_embar.md`, `rtos-patterns.md`, `memory-optimization.md`, `communication-protocols.md`, `microcontroller-programming.md`), **adaptées au STM32G431RBT6 (Cortex-M4F, LQFP64, 128 KB Flash, 32 KB SRAM + 10 KB CCM RAM, CubeMX HAL)**.

> **Exclusions volontaires** : pas de registres STM32F4 (`SR`/`DR`, `DMA2_StreamX`, I2C v1), pas d'`AVR PROGMEM`, ni de lecture batterie ADC brute (`power-optimization.md` est géré par BQ25896 + BQ27220 sur I2C3).

---

## 1. Architecture Stricte BSP / APP

```text
+--------------------------------------------------------+
|                  APPLICATION (app/)                    |
|  Odométrie, asservissement PID, FSM, commandes BT      |
|  INTERDICTION : #include "stm32g4xx*.h", "main.h", etc.|
+--------------------------------------------------------+
                     ▲ Événements FIFO / API bsp_*.h ▼
+--------------------------------------------------------+
|             BOARD SUPPORT PACKAGE (bsp/)               |
|  bsp_<periph>.h/.c : Drivers STM32CubeMX HAL, DMA, ISR |
|  Moteurs, encodeurs, ToF, I2C power, ESP32-BT, etc.    |
+--------------------------------------------------------+
```

- **Isolation** : `app/` ne manipule jamais de handles HAL (`TIM_HandleTypeDef`, `I2C_HandleTypeDef`, etc.) ni de registres. Tout accès matériel passe par `bsp_*.h`.
- **Encapsulation** : toute variable et fonction interne à un `.c` doit être `static`.
- **Signature des modules** :
  - `bsp_<mod>_Init(...)` / `app_<mod>_Init(mod_t *m, ...)`
  - `bsp_<mod>_Process(...)` / `app_<mod>_Process(mod_t *m)`
  - Passage des structures par **pointeur** (jamais par copie sur la pile).

---

## 2. Exécution Non-Bloquante & Temps Réel (Bare-Metal)

- **Zéro blocage dans la super-boucle** :
  - **Bannir `HAL_Delay()`** et les `while (!cond)` sans sortie dans `*_Process()`.
  - Cadencer via `HAL_GetTick()` (ou timers logiciels à échéance) et rendre la main immédiatement (< quelques µs par appel).
- **Machines à états (FSM)** : modéliser toute séquence (démarrage, manœuvre, protocole, gestion défauts) par un `typedef enum` explicite + `switch (fsm->state)`.
- **Timeouts & récupération d'erreurs systématiques** :
  - Toujours vérifier les retours `HAL_OK` / `HAL_ERROR` / `HAL_TIMEOUT`.
  - Sur **I2C**, borner les timeouts et prévoir une récupération en cas de NACK ou bus bloqué.
  - Sur **UART**, acquitter l'erreur d'Overrun (`ORE` / `HAL_UART_ErrorCallback`) pour éviter de figer la réception.
  - Prévoir une gestion de sécurité / watchdog adaptée (en tenant compte du watchdog I2C déjà présent sur le BQ25896).

---

## 3. Interruptions, NVIC & Sections Critiques (Cortex-M4F)

- **ISR minimalistes (< 1 µs)** : lire le périphérique, pousser dans un ring buffer ou poser un flag `volatile`, puis sortir. Aucun traitement lourd ni appel bloquant (`printf`, I2C polling) dans une ISR.
- **`volatile` obligatoire** sur toute variable modifiée en ISR et lue hors ISR (et sur tout registre MMIO).
- **Priorités NVIC (STM32G4 / Cortex-M4)** : valeur numérique plus faible = priorité plus haute.
  - `0–2` : timers critiques / DMA temps réel
  - `3–7` : périphériques de communication (UART, I2C, SPI, EXTI capteurs/boutons)
  - `8+` : tâches/IT de fond
- **Sections critiques courtes et imbriquables** (ne jamais écraser un masquage déjà actif) :
  ```c
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  /* Copie rapide de données multi-octets partagées avec une ISR */
  __set_PRIMASK(primask);
  ```
- **Écriture GPIO atomique** : préférer `HAL_GPIO_WritePin()` (registre `BSRR`) ; éviter les Read-Modify-Write sur `ODR` si une ISR touche au même port.
- **Registres W1C (Write-1-to-Clear)** : en accès bas niveau, acquitter en écrivant `1` sur le bit cible (`REG = FLAG`), jamais `REG &= ~FLAG`.

---

## 4. Bus, DMA & Périphériques STM32G4

- **UART** : réception par **IT + ring buffer SPSC statique** (`head`/`tail` `volatile`, puissance de 2 ou gestion explicite du plein/vide) ou DMA circulaire + IDLE line. Valider les trames reçues (longueur, délimiteurs/CRC).
- **Encodeurs matériels** : mode matériel `TI12` + filtre d'entrée (`ICxFilter`) configuré dans CubeMX, et delta signé compatible 16 bits (`(int16_t)(now - prev)`) pour gérer le wraparound sans erreur sur `TIM3`.
- **FPU Cortex-M4F** :
  - Utiliser `float` avec suffixe `f` (`1.0f`, `sinf()`, `sqrtf()`) pour exploiter la FPU matérielle simple précision — éviter `double` (émulé en logiciel).
  - Éviter les calculs `float` dans les ISR à cause du *Lazy Stacking* qui augmente la latence et le jitter.
- **Tolérance électrique** : vérifier que les broches 5 V éventuelles sont bien marquées **FT** (*Five-volt Tolerant*) sur STM32G4 avant raccordement.

---

## 5. Gestion Mémoire & Toolchain (`32 KB RAM` / `128 KB Flash`)

- **Zéro allocation dynamique** : **proscrire `malloc()`, `calloc()`, `free()`**. Tout est alloué statiquement (`static`) ou en pool de taille fixe bornée à la compilation.
- **Économie de RAM** :
  - Marquer `const` toutes les tables (LUT), chaînes constantes et configurations immuables (placées en Flash `.rodata`).
  - Utiliser des types ajustés (`uint8_t`, `uint16_t`, `bool`) et des masques de bits (`uint32_t flags`) pour les états booléens.
  - Ne pas allouer de gros buffers (> 128–256 octets) en variables locales sur la pile : les déclarer `static` ou réutiliser un buffer dédié non concurrent.
  - Réserver `__attribute__((packed))` **uniquement** aux structures de trames protocole externe (pénalité d'accès non aligné sinon).
- **Vérifications à la compilation** : utiliser `_Static_assert(...)` pour garantir les tailles de trames, capacités de buffers et bornes d'index.
- **Particularité `newlib-nano`** : `printf` n'affiche pas `%f` par défaut (éviter `-u _printf_float` qui consomme Flash/RAM) ; formater les valeurs décimales en **virgule fixe entière** (ex. dixièmes/centièmes via `%ld.%u`).
- **Suivi Flash/RAM & compilation** : compiler avec `-Wall` (et viser `0 errors, 0 warnings`), `-Os -ffunction-sections -fdata-sections` + `-Wl,--gc-sections`, et surveiller les sections `RAM`/`FLASH` après chaque build (ou via `.map` / `arm-none-eabi-size`).

---

## 6. FreeRTOS (Préparation & Cible STM32G431 — 32 KB RAM)

Tant que le projet reste en bare-metal, concevoir des modules `bsp_*` réentrants et non-bloquants afin de migrer sans réécriture ; une fois FreeRTOS activé (CubeMX / CMSIS-RTOS) :

- **Base de temps HAL & NVIC (critique)** :
  - Déplacer le *Timebase Source* CubeMX de `SysTick` vers un **Timer matériel dédié** (ex. `TIM6`/`TIM7`).
  - Toute ISR appelant une API `...FromISR()` **doit** avoir une priorité NVIC numériquement **>= `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`** (souvent `5` par défaut CubeMX), et terminer par `portYIELD_FROM_ISR(xHigherPriorityTaskWoken)`.
- **Périodicité déterministe (odométrie, PID, ToF)** : utiliser `vTaskDelayUntil()` (zéro dérive) plutôt que `vTaskDelay()`. Jamais de `HAL_Delay()` dans une tâche ; utiliser des attentes bloquantes RTOS (queues, notifications) pour céder le CPU.
- **Synchronisation & bus partagés** :
  - Préférer les **Task Notifications** (`xTaskNotifyFromISR()` / `xTaskNotifyWait()`) aux sémaphores binaires (plus rapides, zéro RAM d'objet noyau).
  - Protéger tout bus partagé entre plusieurs tâches (I2C1, I2C3, UART) par un **Mutex à héritage de priorité** (`xSemaphoreCreateMutex()`) avec timeout borné — jamais pris depuis une ISR.
  - Ne pas confondre sens des priorités : sous FreeRTOS, `0` = priorité la plus **basse** (`tskIDLE_PRIORITY`), à l'inverse des priorités matérielles NVIC !
- **Mémoire & sécurité RTOS sur 32 KB RAM** :
  - Privilégier l'**allocation statique FreeRTOS** (`configSUPPORT_STATIC_ALLOCATION = 1`, `xTaskCreateStatic`/`xQueueCreateStatic`) ou `heap_4` strictement dimensionné (jamais de `malloc()` libc).
  - Les tailles de pile FreeRTOS sont en **mots de 32 bits** (`128 words = 512 B`).
  - Activer `configCHECK_FOR_STACK_OVERFLOW = 2` (`vApplicationStackOverflowHook`), `vApplicationMallocFailedHook`, et surveiller `uxTaskGetStackHighWaterMark()` + `xPortGetMinimumEverFreeHeapSize()`.

---

## 7. Checklist Rapide Avant Validation d'un Module

1. **Architecture** : `app/` ne dépend d'aucun header STM32/HAL ; toute variable/fonction privée est `static`.
2. **Temps réel** : zéro `HAL_Delay()`, zéro boucle bloquante sans timeout ; ISR < 1 µs (`volatile`, priorité NVIC valide si `...FromISR()`).
3. **Concurrence / RTOS** : bus partagés protégés par Mutex (avec timeout), tâches périodiques sous `vTaskDelayUntil()`, stacks dimensionnées et vérifiées par *High Water Mark*.
4. **Mémoire** : zéro `malloc()` libc, pas de gros tableaux sur la pile, LUTs en `const`, `_Static_assert` sur les tailles critiques.
5. **STM32G4 / Build** : constantes matérielles vérifiées dans CubeMX / datasheets (tolérance 3.3 V/FT, fréquences, adresse I2C), compilation propre (`0 warnings`), empreinte Flash/RAM contrôlée.
6. **Debug HardFault Cortex-M4** (si crash) : inspecter `HFSR`, `CFSR`, `MMFAR`/`BFAR` et la frame empilée (`R0–R3, R12, LR, PC, xPSR`).

