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
