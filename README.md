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

- **Abonnieren:** Empfang von Zustandsdaten (z. B. aus dem State Estimator).
- **Optimierung:** Berechnung der optimalen Steuerbefehle mittels MPC.
- **Publizieren:** Übermittlung der berechneten Befehle an nachfolgende Nodes (z. B. Inverse Kinematics).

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