# Robot auto-équilibré (ESP32 + REV HD Hex)

- `test_robot_equilibre/` : code de test (moteurs, encodeurs, MPU) — à flasher en premier.
- `robot_equilibre/` : code complet (équilibre, page web Wi-Fi « Robot-Equilibre », modes, figures).

GitHub compile automatiquement à chaque modification (onglet **Actions**).
Les fichiers prêts à flasher sont dans la release **robot-equilibre** :
`1-test-robot-equilibre-0x0.bin` et `2-robot-equilibre-0x0.bin`, à flasher à l'adresse **0x0**.

## Version 13
- Anti-vibration automatique : la compensation de zone morte se réduit si les moteurs changent de sens trop souvent (simulation : 27-36 inversions/s → 5-7).
- Cap plus calme (erreur < 2,5° ignorée sans rotation demandée, gyro filtré).
- Page : affiche ce que le robot reçoit du joystick. Journal : joystick, compensation, mortG/mortD, temps sans débordement.
- Curseurs limités, réglages remis à neuf, mode Douceur plus vif (0,22 m/s).

## Version 12
- Amortissement 0,9 au lieu de 1,54 : 3 fois moins de tremblement en simulation, même robustesse.
- Réglages remis aux valeurs d'origine (les curseurs étaient au minimum : Kp 12 au lieu de 59).
- 8 nouvelles figures : Oui, Non, Étoile, Valse, Moonwalk, Timide, Fleur, Spectacle.
- Sécurité « bloqué » ; le cap ne s'accumule plus quand il est coincé ; journal avec Kp, Kd, mode, version.

## Version 11
- Fusion capteur : l'accéléromètre est ignoré quand le robot secoue (corrige le balancement ±4° moteurs à fond des journaux 11-12).
- Vitesse filtrée (3 Hz) pour la boucle de position ; réserve de puissance (ralentit si moteurs presque à fond).
- Priorité à l'équilibre quand il tourne ; mode Douceur qui peut freiner davantage s'il s'emballe.
- Un seul encodeur à l'envers : corrigé tout seul. Deux roues sans force : coupure (batterie ?).
- Diagnostic automatique (roues en l'air) : roues, encodeurs, estimation batterie. Version affichée sur la page.
- Simulation (60 robots tirés au hasard, 180 essais) : 6 échecs contre 45 en v10.

## Version 5 (LQR, 1000 Hz)
- Sens des roues d Aboubacar par defaut (G +, D inverse), apprentissage lent du zero, securite toupie plus prudente.
- Commande LQR calculée sur un modèle du robot, 1000 décisions par seconde.
- MPU monté dans n'importe quel sens : page web → « Mise en route » (étape 1 robot droit, étape 2 penché en avant, étape 3 sens des roues).
- Anti-vibration contre le jeu des réducteurs (zone morte douce, filtre gyro, amortissement plus doux à faible puissance).
- Mise à jour par Wi-Fi : http://192.168.4.1/update avec `3-robot-equilibre-OTA-wifi.bin`.
