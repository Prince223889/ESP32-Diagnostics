# Robot auto-équilibré (ESP32 + REV HD Hex)

- `test_robot_equilibre/` : code de test (moteurs, encodeurs, MPU) — à flasher en premier.
- `robot_equilibre/` : code complet (équilibre, page web Wi-Fi « Robot-Equilibre », modes, figures).

GitHub compile automatiquement à chaque modification (onglet **Actions**).
Les fichiers prêts à flasher sont dans la release **robot-equilibre** :
`1-test-robot-equilibre-0x0.bin` et `2-robot-equilibre-0x0.bin`, à flasher à l'adresse **0x0**.
