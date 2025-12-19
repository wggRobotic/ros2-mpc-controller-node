# ROS2 MPC Controller Node

Dieses Repository stellt den Code für einen ROS2 Node bereit, der einen Model Predictive Controller (MPC) implementiert. Der Node berechnet in Echtzeit optimale Steuerbefehle, um den Roboter dynamisch zu regeln.

## Inhalt und Zielsetzung

- **Model Predictive Control:** Einsatz von Optimierungsalgorithmen zur Vorhersage und Steuerung des Roboters.
- **Dynamische Regelung:** Anpassung der Steuerbefehle anhand aktueller Zustandsdaten.
- **Lehrinhalt:** Einführung in fortgeschrittene Regelungstechniken und Optimierungsmethoden.

## Hintergrundwissen

- **MPC:** Grundlagen der prädiktiven Regelung – Vorhersage, Optimierung über einen Zeithorizont und Implementierung.
- **Optimierung:** Mathematische Ansätze zur Lösung von Steuerungsproblemen.
- **ROS2 Integration:** Nutzung von ROS2-Nachrichten für Zustands- und Befehlsdatenaustausch.

## Voraussetzungen

- Fundierte Kenntnisse in ROS2 und den grundlegenden Konzepten der Regelungstechnik.
- Interesse an mathematischen Optimierungsmethoden und deren praktischer Umsetzung.
- Grundkenntnisse in C++ oder Python (je nach Implementierung).

## Aufbau des Codes

- **Abonnieren:** Empfang von Zustandsdaten (z. B. aus dem State Estimator).
- **Optimierung:** Berechnung der optimalen Steuerbefehle mittels MPC.
- **Publizieren:** Übermittlung der berechneten Befehle an nachfolgende Nodes (z. B. Inverse Kinematics).

## Software-Architektur und Funktionsweise

### Übersicht

Der MPC-Node implementiert einen Echtzeit-Controller basierend auf dem Paper "Highly Dynamic Quadruped Locomotion via Whole-Body Impulse Control and Model Predictive Control" (Cheetah 3). Die Software löst in jedem Regelzyklus (typisch 30-50 Hz) ein Quadratic Programming (QP) Problem, um optimale Bodenkontaktkräfte für alle vier Beine zu berechnen.

### Dateistruktur

```
quadruped_mpc/
├── include/quadruped_mpc/
│   └── node.hpp              # Haupt-Header mit Klassendeklaration
├── src/
│   ├── main.cpp              # Entry Point, ROS2 Executor
│   ├── init.cpp              # Node-Initialisierung, Parameter laden
│   ├── timer_callback.cpp    # MPC Hauptschleife (alle 30-50ms)
│   ├── topic_callbacks.cpp   # Callback für /cmd_vel und /odom
│   └── helper.cpp            # MPC-Berechnungen (QP aufbauen & lösen)
├── config/
│   └── robot_params.yaml     # Roboterparameter (Masse, Trägheit, etc.)
└── launch/
    └── mpc.launch.py         # ROS2 Launch-Datei
```

### Funktionsweise im Detail

#### 1. Initialisierung (`init.cpp`)

Bei Start des Nodes werden folgende Schritte durchgeführt:

- **Parameter laden:** Roboterparameter (Masse `m`, Trägheitstensor `I_body`, Reibungskoeffizient `μ`) und MPC-Parameter (Zeithorizont `N`, Zeitschritt `dt`, Gewichtungsmatrizen `Q`, `R`)
- **Timer erstellen:** Periodischer Timer mit Frequenz `1/dt` (z.B. 33ms für 30 Hz)
- **Topics abonnieren:**
  - `/cmd_vel` (geometry_msgs/Twist): Operator-Befehle (Geschwindigkeit, Drehrate)
  - `/odom` (nav_msgs/Odometry): Aktuelle Zustandsschätzung (Position, Orientierung, Geschwindigkeiten)
- **Publisher erstellen:**
  - `/mpc/forces` (Float64MultiArray): Berechnete Bodenkontaktkräfte für alle 4 Beine

#### 2. MPC Hauptschleife (`timer_callback.cpp`)

Wird periodisch (z.B. alle 33ms) aufgerufen und führt folgende Schritte aus:

##### Schritt 1: Aktuellen Zustand lesen
- Liest Odometrie-Daten (Yaw-Winkel ψ, Geschwindigkeiten v_x, v_y)
- Erstellt Zustandsvektor `x_current` (13 Dimensionen):
  - Orientierung: φ (roll), θ (pitch), ψ (yaw)
  - Position: x, y, z
  - Winkelgeschwindigkeiten: ω_x, ω_y, ω_z
  - Lineargeschwindigkeiten: v_x, v_y, v_z
  - Gravitationszustand: g

##### Schritt 2: Referenztrajektorie generieren
- Integriert Operator-Befehle über den Zeithorizont (N Schritte in die Zukunft)
- Für jeden Zeitschritt n:
  - **Yaw-Integration:** ψ(t) = ψ_current + ω_z * t
  - **Geschwindigkeitstransformation:** Body-Frame → World-Frame mit Rotation R_z(ψ)
  - **Positions-Integration:** x(t) = x_current + ∫ v_world dt
  - **Fußpositionen berechnen:** r_i für alle 4 Beine relativ zum Schwerpunkt
  - **B̂[n] Matrizen berechnen:** Diskretisierte Eingangsmatrix für diesen Zeitschritt

##### Schritt 3: Quadratic Program aufbauen (`helper.cpp`)

**Computationen in `computeH()` und `computeg()`:**

- **Matrix A^k vorberechnen:** Diskretisierte Systemdynamik (Euler-Integration)
- **Matrix B_qp aufbauen:** Kondensierte Form der Eingangsdynamik über den Horizont
- **H-Matrix berechnen:** Hesse-Matrix des QP-Problems
  ```
  H = 2 * (B_qp^T * L * B_qp + K)
  ```
  - L: Blockdiagonale Matrix mit Zustandsgewichtungen Q
  - K: Blockdiagonale Matrix mit Kraftgewichtungen R
  - **Optimierung:** Nutzt Diagonalität von Q/R für effiziente Rank-1-Updates

- **g-Vektor berechnen:** Linearer Term des QP-Problems
  ```
  g = 2 * B_qp^T * L * (A_qp * x0 - y_ref)
  ```
  - Fehler zwischen prädiziertem Zustand und Referenz

##### Schritt 4: QP lösen (`solveQP()`)

- **Solver:** qpOASES (optimiert für MPC)
- **Problem:** `min_U  0.5 * U^T * H * U + g^T * U`
- **Variablen:** U = [f_1, f_2, f_3, f_4] (12 Dimensionen: 4 Beine × 3 Kraftkomponenten)
- **Constraints:** Kraft-Limits (f_min, f_max) und Reibungskegel (werden später hinzugefügt)
- **Regularisierung:** Kleine diagonale Terme (+1e-6) für numerische Stabilität
- **Optionen:** MPC-optimierte qpOASES-Settings für schnelle Konvergenz

##### Schritt 5: Kräfte publizieren
- Extrahiert erste 12 Werte von U_opt
- Veröffentlicht auf `/mpc/forces` als 4×3 Matrix
- Wird von nachgelagertem Controller (z.B. Leg Controller) verwendet

#### 3. Performance-Optimierungen

Die Software nutzt mehrere Optimierungen für Echtzeit-Fähigkeit:

- **Puffer-Wiederverwendung:** Statische Allokation von `B_qp_buffer_`, `H_buffer_`, `g_buffer_`
- **Caching:** 
  - `A_hat` wird nur einmal berechnet (konstant für festes dt)
  - Rotationsmatrizen und LDLT-Zerlegungen werden gecacht bei gleichem ψ
- **Diagonal-Ausnutzung:** Q und R sind diagonal → effiziente Multiplikation ohne volle Matrixprodukte
- **Symmetrie:** H ist symmetrisch → nur untere Dreiecksmatrix berechnen
- **Fixed-Size Matrizen:** Kleine Matrizen (13×13, 13×12) mit compile-time Größe für bessere Vektorisierung
- **qpOASES Init-Reuse:** Solver-Instanz wird wiederverwendet (kein Neuaufbau pro Zyklus)

#### 4. Rechenzeit-Breakdown (typisch für N=12, dt=30ms)

- **Referenztrajektorie (15-20%):** Integration, Rotation, B̂-Berechnung
- **H-Matrix Aufbau (30-40%):** B_qp-Aufbau, Rank-1-Updates mit Q
- **g-Vektor (10-15%):** Fehlerberechnung, Multiplikationen
- **QP-Löser (30-40%):** qpOASES Iterations (typisch 40-80 Iterationen)
- **Overhead (5%):** ROS2 Kommunikation, Logging

**Ziel:** Gesamtlaufzeit < 80% von dt (z.B. < 24ms bei dt=30ms)

### Mathematischer Hintergrund

Das System modelliert die Dynamik eines Vierbeiners als:

```
ẋ = A_c(ψ) * x + B_c(ψ, r_i) * u
```

wobei:
- `x`: Zustandsvektor (Orientierung, Position, Winkel-/Lineargeschwindigkeiten)
- `u`: Kontaktkräfte aller Beine
- `A_c`: Kontinuierliche Systemmatrix (abhängig von Yaw ψ)
- `B_c`: Eingangsmatrix (abhängig von ψ und Hebel-Armen r_i)

Die MPC minimiert:
```
J = Σ(||x[n] - x_ref[n]||²_Q + ||u[n]||²_R)
```

über den Horizont N Schritte unter Berücksichtigung der Systemdynamik.

## Wie baue und starte ich den Container?

1. Repository klonen:
   ```bash
   git clone https://github.com/wggRobotic/ros2-mpc-controller-node.git
   cd ros2-mpc-controller-node
2. Docker-Image bauen:
   ```bash
   docker build -t ros2-mpc-controller-node .
3. Container starten:
   ```bash
    docker run --rm ros2-mpc-controller-node