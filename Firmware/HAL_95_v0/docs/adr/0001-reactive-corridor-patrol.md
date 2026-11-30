---
status: accepted
---

# Patrouille réactive en couloirs avec recalage mural

Le robot ne dispose ni d'IMU/gyroscope ni de télémètre rotatif : seulement des encodeurs différentiels et 3 ToF VL53L0X (cône ~25°). L'approche précédente combinant scan 360° à 950 mm, projection odométrique en carte 2D, clustering, blacklist de pièges et géofence préemptive cumulait trop de dérive angulaire et de faux positifs sur les murs et les canettes alu.

Nous adoptons une **patrouille réactive en 3 couloirs** avec détection courte portée (`<= 380 mm`), discrimination mur/canette par **Signature ToF étroite** + **Garde odométrique souple**, **Cooldown de rejet** (recul + pivot 90°) en cas de mauvaise couleur, et **Recalage mural** physique sur le mur de dépôt après chaque pose (avec interdiction absolue de lâcher une canette en trajet).

## Considered Options

- **Patrouille réactive en couloirs + recalage mural (retenue)** : réduit la machine d'états autonome à ~7 états déterministes et élimine toute dépendance à une projection odométrique long-distance.
- **Correctifs incrémentaux sur la carte 2D / Scan 360° (rejetée)** : impossible de garantir la précision angulaire sur odométrie différentielle pure après chocs, patinages ou reculs multiples.

## Consequences

- `app_auton.c` abandonne `AUTON_SCAN_360`, le clustering de candidats, la blacklist 2D et les coups d'œil (`PEEK_LEFT/RIGHT`) en livraison.
- L'IHM BLE (`HAL_95_GUI`) ne recevra plus les trames `TOF_C` / `OBS` / `TRAP` issues du scan 360°, mais conserve `POSE` et `DELIVERED`.
