# ACC simple en AUTOSAR Classic (démo)

Régulateur de vitesse adaptatif (ACC) minimal, découpé en 3 composants logiciels (SWC)
AUTOSAR Classic, testé en MIL (Model-In-the-Loop), avec génération de code C + ARXML.
MATLAB/Simulink R2023a (Embedded Coder, AUTOSAR Blockset, Stateflow). Projet de démonstration
pédagogique : conçu pour être expliqué bloc par bloc, pas pour un véhicule réel.

## Chaîne fonctionnelle

```
 Radar + roue          RadarProc_SWC              AccCtrl_SWC                 LongCmd_SWC
 RadarDistance  ──▶ ┌──────────────────┐ Distance ┌──────────────────┐        ┌───────────────┐
 RadarRelSpeed  ──▶ │ contrôles de     │ LeadSpeed│ ModeLogic (SF)   │ Accel- │ a ≥ 0 : couple│──▶ EngineTorqueReq
 RadarValid     ──▶ │ plage, vitesse   │ Target-  │ ControlLaw       │ Request│ a < 0 : frein │──▶ BrakeDecelReq
 WheelSpeed     ──▶ │ de la cible      │ Valid    │ RequestShaping   │───────▶│               │
                    └──────────────────┘ EgoSpeed └──────────────────┘        └───────────────┘
 Conducteur : SetSpeed, AccSwitch, BrakePedal ──────────▶ AccCtrl_SWC ──▶ AccState
```

Composition AUTOSAR : `ACC_Composition.slx`. Image : `results/ACC_Composition.png`.
ARXML de la composition : `results/ACC_Composition/ACC_Composition/`.

## Les 3 SWC

Toutes les interfaces sont de type sender-receiver, avec un élément de données par port
(même nom). Chaque SWC a deux runnables :
- **Init** (initialisation) ;
- **Step** (TimingEvent périodique **20 ms**, symboles C `<SWC>_Init` / `<SWC>_Step`).

Solveur à pas fixe discret 0,02 s, aucun bloc à temps continu (contrôlé avant la génération de code).

**RadarProc_SWC** : prétraitement radar.

| Port | Sens | Type | Unité | Signification |
|---|---|---|---|---|
| RadarDistance | R (entrée) | double | m | distance radar à la cible |
| RadarRelSpeed | R | double | m/s | vitesse relative (cible − ego) |
| RadarValid | R | boolean | – | le radar déclare sa mesure valide |
| WheelSpeed | R | double | m/s | vitesse ego (roues) |
| Distance | P (sortie) | double | m | distance transmise |
| LeadSpeed | P | double | m/s | vitesse cible = EgoSpeed + RelSpeed |
| TargetValid | P | boolean | – | RadarValid ET distance ∈ [0,2 ; 250] m ET vitesses ∈ [0 ; 70] m/s |
| EgoSpeed | P | double | m/s | vitesse ego transmise |

**AccCtrl_SWC** : régulateur ACC.

| Port | Sens | Type | Unité | Signification |
|---|---|---|---|---|
| EgoSpeed, LeadSpeed | R | double | m/s | vitesses ego et cible |
| Distance | R | double | m | distance à la cible |
| TargetValid | R | boolean | – | cible valide |
| SetSpeed | R | double | m/s | vitesse de consigne conducteur |
| AccSwitch | R | boolean | – | interrupteur ACC |
| BrakePedal | R | boolean | – | pédale de frein appuyée |
| AccelRequest | P | double | m/s² | consigne d'accélération |
| AccState | P | uint8 | – | 0 OFF, 1 STANDBY, 2 ACTIVE |

**ModeLogic (Stateflow)** :
- OFF → STANDBY quand l'interrupteur passe à ON.
- STANDBY → ACTIVE si EgoSpeed > 8,3 m/s et pas de frein.
- Frein → STANDBY.
- Interrupteur OFF → OFF.

**ControlLaw** :
- d_des = 5 + 1,8·v_ego ;
- a_v = 0,4·(v_set − v_ego) ;
- a_d = 0,2·(d − d_des) + 0,6·(v_lead − v_ego) ;
- a = min(a_v, a_d) si TargetValid, sinon a = a_v.

**RequestShaping** : saturation [−3,5 ; +2,0] m/s², limiteur de jerk 2,5 m/s³, AccelRequest = 0 hors ACTIVE.

**LongCmd_SWC** : répartition moteur / frein (m = 1650 kg, r = 0,31 m).

| Port | Sens | Type | Unité | Signification |
|---|---|---|---|---|
| AccelRequest | R | double | m/s² | consigne d'accélération |
| EgoSpeed | R | double | m/s | réservé (non utilisé dans cette version) |
| EngineTorqueReq | P | double | N·m | a ≥ 0 : m·a·r ; sinon 0 |
| BrakeDecelReq | P | double | m/s² | a < 0 : −a ; sinon 0 |

## Choix de conception (validés)

1. **Seuil de 8,3 m/s :** il n'est exigé que pour l'activation. En ACTIVE, l'ACC reste actif jusqu'à l'arrêt, ce qui est nécessaire pour S3.
2. **Après un appui frein, l'ACC reste en STANDBY.** Relâcher le frein ne le réactive pas : il faut recommuter l'interrupteur (variable `armed`).
3. **Consigne et jerk :**
   - à l'activation, la consigne monte au jerk limite ;
   - en quittant ACTIVE, elle passe à 0 immédiatement (le conducteur a la main) ;
   - le jerk n'est donc vérifié que sur les pas où l'état est ACTIVE avant et après.
4. **Calcul du jerk dans les tests :** il est fait sur les échantillons enregistrés. Un ré-échantillonnage sur une grille 0:0,02:T peut sauter un échantillon et doubler artificiellement le jerk.
5. **EgoSpeed de LongCmd_SWC :** l'entrée est réservée et terminée par un bloc « NotUsed ».

## Lancer les scripts (dans MATLAB, dossier `simple/`)

| Script | Rôle | Sorties |
|---|---|---|
| `build_models` | crée les 3 SWC (AUTOSAR) et le banc `ACC_MIL.slx` | `*.slx` |
| `run_tests` | scénarios S1-S4, PASS/FAIL, une figure par scénario | `results/tests/S*.png`, `summary.csv` |
| `build_autosar_simple` | contrôle « pas de temps continu », puis code C + ARXML + rapport HTML (traçabilité modèle ↔ code) | `results/<SWC>/`, rapport `html/index.html` |
| `build_composition` | composition AUTOSAR + export ARXML + image | `ACC_Composition.slx`, `results/ACC_Composition/`, `results/ACC_Composition.png` |

Ordre recommandé : `build_models`, `run_tests`, `build_autosar_simple`, `build_composition`.

`build_composition` ne modifie pas les SWC : `linkToModel` convertit leurs ports en « bus element ports » et les sauvegarde. Le script restaure donc les fichiers d'origine après l'export. Les noms des ports, des interfaces et des éléments de données sont identiques dans les ARXML des SWC et dans celui de la composition (vérifié, 0 écart).

## Résultats des tests (banc ACC_MIL, 19/11/2026)

| Scénario | Description | Résultat | Valeurs clés |
|---|---|---|---|
| S1 | Croisière libre 20 → 30 m/s, pas de cible | PASS | v finale 30,00 m/s ; a ∈ [0 ; 2,00] m/s² ; jerk max 2,50 m/s³ |
| S2 | Suivi d'une cible à 20 m/s (départ 25 m/s, 80 m) | PASS | v finale 20,00 m/s ; d finale 41,0 m (d_des 41) ; a ∈ [−1,06 ; 1,32] |
| S3 | La cible freine à −3 m/s² jusqu'à l'arrêt | PASS | pas de collision, arrêt à 5,0 m ; a min −2,91 m/s² ; jerk max 1,84 |
| S4 | Radar invalide 15-18 s, puis frein 25-26 s | PASS | voir le détail ci-dessous |

Détail de S4 :
- radar invalide : TargetValid = 0, régulation de vitesse seule (a max 2,00) ;
- après le frein : STANDBY et AccelRequest = 0 jusqu'à la fin ;
- distance minimale 20,7 m.

Contrôles communs à tous les scénarios :
- pas de collision ;
- a ∈ [−3,5 ; +2,0] m/s² ;
- jerk ≤ 2,5 m/s³ en ACTIVE ;
- AccelRequest = 0 hors ACTIVE.

Modèle de véhicule du banc : a = couple/(m·r) − frein, retard du 1er ordre 0,3 s, sans résistance à l'avancement. En STANDBY, le véhicule garde donc sa vitesse.

## Code AUTOSAR généré

`results/<SWC>/` contient :
- `<SWC>.c` / `.h` : fonctions `<SWC>_Step` et `<SWC>_Init`, accès RTE `Rte_IRead_...` / `Rte_IWrite_...` ;
- les fichiers `_component.arxml`, `_interface.arxml`, `_datatype.arxml` et `_implementation.arxml` ;
- le rapport `html/index.html` (Traceability Report, Code Interface Report).

Génération de code seule, sans compilation.

## Test SIL (back-to-back)

`run_sil` compare deux exécutions des scénarios S1-S4 dans le banc ACC_MIL :
- **MIL** : les 3 Model Reference en mode Normal ;
- **SIL** : code C AUTOSAR généré, compilé avec MinGW64 et exécuté.

Le mode SIL est imposé seulement pour la simulation (`Simulink.SimulationInput`). ACC_MIL.slx et les 3 SWC ne sont pas modifiés.

Les signaux comparés sont AccelRequest, AccState, EngineTorqueReq et BrakeDecelReq. Critère : écart absolu maximal ≤ 1e-6 sur chaque signal et chaque scénario.

Résultat (19/11/2026) : **16/16 PASS**, écart maximal **0** partout (résultats identiques au bit près). Il y a 2001 échantillons par signal (3001 pour S2). Détail : `results/sil/sil_summary.csv`.

Les scénarios S1-S4 sont définis dans `test_scenarios.m`, commun à `run_tests` et `run_sil`.

## Démo Webots

Une seule exécution de 120 s, en temps réel, montre tous les comportements de l'ACC. Elle se joue dans Webots, avec la caméra qui suit l'ego et 3 lignes de texte à l'écran :
1. la phase ;
2. l'état de l'ACC et le mode (vitesse / suivi) ;
3. la consigne, la vitesse ego, la distance, d_des et AccelRequest.

```
Webots (acc_bridge_simple)  ──ROS 2──▶  ACC_ROS.slx : RadarProc_SWC → AccCtrl_SWC → LongCmd_SWC
  /vehicle/* , /driver/* , /radar/valid      (les 3 SWC inchangés, en Model Reference)
                            ◀──ROS 2──  /acc/command (AccelRequest), /acc/status (AccState)
```

Lancement, dans MATLAB, dossier `simple/`, sans autre Webots ouvert :
1. `build_ros_model`, une seule fois (crée `ACC_ROS.slx`) ;
2. `run_webots_demo` (Webots s'ouvre ; environ 2 min 40 s en tout).

Chemin de Webots (`webots_exe_path.m`) :
- si la variable d'environnement `WEBOTS_HOME` est définie (dossier d'installation, par ex. `C:\Program Files\Webots`), le script utilise `%WEBOTS_HOME%\msys64\mingw64\bin\webots.exe` ;
- sinon, il prend ce même chemin sous `C:\Program Files\Webots` ;
- si `webots.exe` est introuvable, le script s'arrête avec un message clair.

Fichiers :

| Fichier | Rôle |
|---|---|
| `scenarios/demo_full.json` | seule source de la chronologie : vitesse de la cible, conducteur, radar, phases, textes |
| `webots/worlds/acc_simple_demo.wbt` | copie du monde (contrôleur `acc_bridge_simple`) |
| `webots/controllers/acc_bridge_simple/` | copie du pont : publie conducteur et radar, conduit l'ego hors ACTIVE, affiche le texte |
| `ACC_ROS.slx`, `build_ros_model.m` | les 3 SWC en boucle fermée ROS 2 (temps réel) |
| `run_webots_demo.m`, `plot_webots_demo.m` | lancement, contrôles PASS/FAIL, figure `results/webots/demo_full.png` |

Le conducteur simulé agit quand l'ACC n'est pas ACTIVE :
- il garde sa vitesse (a = 0, pas de résistance à l'avancement dans le modèle Webots) ;
- il freine à −3 m/s² tant que la pédale est appuyée.

Le mode affiché (vitesse / suivi) est recalculé par le pont pour l'affichage seulement, avec la loi de commande d'AccCtrl_SWC.

| Phase | Temps (s) | Ce qui se passe | Ce qu'il faut dire |
|---|---|---|---|
| P1 | 0-5 | ACC OFF, le conducteur roule à 15 m/s | AccState = OFF, AccelRequest = 0 ; la cible (20 m/s) est devant, mais l'ACC ne fait rien |
| P2 | 5-14 | interrupteur ON, consigne 25 m/s | OFF → STANDBY → ACTIVE (vitesse > 8,3 m/s). Rampe douce : +2,0 m/s² au plus, jerk 2,5 m/s³. Mode vitesse |
| P3 | 14-30 | l'ego rattrape la cible à 20 m/s | a_d devient plus petit que a_v : passage en suivi, la distance converge vers d_des = 5 + 1,8·v (41 m à 20 m/s) |
| P4 | 30-42 | la cible ralentit à 15 m/s | l'ego suit ; d_des diminue avec la vitesse (32 m à 15 m/s) |
| P5 | 42-54 | la cible accélère à 28 m/s | la cible dépasse la consigne : a_v redevient le minimum, retour en mode vitesse à 25 m/s |
| P6 | 54-86 | la cible se stabilise à 22 m/s, suivi stable ; radar invalide de 71,5 à 78,5 s | RadarValid = 0 → TargetValid = 0 : régulation de vitesse seule (AccelRequest +1,1 m/s²), l'écart diminue sans collision ; radar revenu : freinage limité à −3,5 m/s², puis suivi |
| P7 | 86-93 | la cible ralentit à 15 m/s ; le conducteur freine de 87 à 89 s | frein → STANDBY, AccelRequest = 0, le conducteur a la main ; relâcher le frein ne réactive pas l'ACC |
| P8 | 93-101 | interrupteur OFF (93 s) puis ON (94 s) | le réarmement (variable `armed`) permet OFF → STANDBY → ACTIVE ; reprise du suivi à 15 m/s |
| P9 | 101-120 | la cible freine à −3 m/s² jusqu'à l'arrêt (101 à 106 s) | l'ACC freine (−3,5 m/s² au plus) et s'arrête à environ 5 m derrière la cible (d_des = 5 m à l'arrêt) |

**Résultats (19/11/2026, Webots R2025a, ROS 2 de MATLAB) : 10/10 PASS** (contrôle global + P1-P9).

| Contrôle | Résultat |
|---|---|
| Global | distance minimale 5,2 m (à l'arrêt final) ; jerk max en ACTIVE 2,50 m/s³ (journal Simulink) ; commande ROS fraîche 100 % du temps en ACTIVE |
| P1 / P2 | 15,00 m/s ; 24,65 m/s en fin de P2, mode vitesse |
| P3 / P4 | d 42,2 m pour d_des 41,6 m ; d 32,3 m pour d_des 32,2 m ; mode suivi |
| P5 | 24,90 m/s, mode vitesse |
| P6 | perte radar 7,0 s, AccelRequest max 1,10 m/s², écart minimal 27,7 m, retour au suivi (d 40,1 m pour d_des 42,3 m) |
| P7 / P8 | STANDBY avec le conducteur aux commandes ; de nouveau ACTIVE après la recommutation |
| P9 | ego sous 0,1 m/s à 116,9 s (marge 3,1 s), arrêt à 5,2 m de la cible |

Chronologie réglée au préalable par une simulation hors Webots, avec les mêmes lois que le pont et AccCtrl_SWC. Les valeurs de cette simulation : AccelRequest 1,10 m/s² en P6, ego sous 0,1 m/s à 116,88 s en P9.

Limite connue (normale pour un ACC) : si la cible freine fort alors que l'ego la rattrape encore à grande vitesse, le freinage limité à −3,5 m/s² ne suffit pas. C'est le rôle de l'AEB. La phase P9 part donc d'un suivi stabilisé.
