# Messungen und Tuning

Das Tool trennt Zustandswechsel, passive Aufnahme und Offline-Auswertung strikt.
`record`, `analyse` und `compare` rufen **weder `/running` noch `/idle` auf**.
Auch Zeitablauf, Ctrl-C, SIGTERM oder ein Fehler stoppen nur die Aufnahme, nicht
den Roboter. Nur die expliziten Befehle `running` und `idle` rufen diese Services
auf und pruefen die Antwort. Es gibt keine automatische Parameteruebernahme.

## Einrichtung

Im Verzeichnis `ros2-cyberbot`:

```bash
nix-shell
cyberbot-build --packages-select cyberbot_mcu
alias cbx='ros2 run cyberbot_mcu experiment'
```

Den Alias in jedem verwendeten Terminal setzen. Agent und Bringup muessen bereits
laufen. Als Standardablage dient `docs/lqr_tuning/`; fuer einen anderen Ort steht
`cbx --root /pfad/zu/messungen ...` zur Verfuegung. `latest` und `previous`
beziehen sich auf die neuesten zwei Aufnahmeverzeichnisse in dieser Ablage.

## Ein Versuch

1. Kandidat offline berechnen und als Profil plus Gain-Report aufbewahren:

```bash
ros2 run cyberbot_mcu configure --profile docs/lqr_tuning/candidate.yaml --yaml-output docs/lqr_tuning/candidate_gains.yaml
```

2. Erst nach Freigabe und bei mechanisch gesichertem Roboter in IDLE anwenden:

```bash
ros2 run cyberbot_mcu configure --profile docs/lqr_tuning/candidate.yaml --apply --yaml-output docs/lqr_tuning/candidate_gains.yaml
```

3. In Terminal A passiv aufnehmen. Bei `RECORDING` beginnt das Messfenster:

```bash
cbx record --duration 30 --profile docs/lqr_tuning/candidate.yaml --report docs/lqr_tuning/candidate_gains.yaml --note 'Ebener Boden, gesichert, keine Beruehrung'
```

4. In Terminal B RUNNING und IDLE explizit ausloesen:

```bash
cbx running
```

```bash
cbx idle
```

Diese beiden Befehle entsprechen den manuellen Service-Aufrufen:

```bash
ros2 service call /running std_srvs/srv/Trigger '{}'
ros2 service call /idle std_srvs/srv/Trigger '{}'
```

Es gibt keine automatische Sicherheitsabschaltung im Aufnahmetool. Die Laufzeit
des Hardwareversuchs und das rechtzeitige IDLE liegen beim Bediener. Bei
auffaelligem Verhalten sofort manuell stoppen. Ein fehlgeschlagener oder
zeitlich abgelaufener Service-Aufruf bestaetigt keinen sicheren Roboterzustand.

5. Nach IDLE kurz weiter aufnehmen. Zeitablauf oder Ctrl-C beendet nur die
Aufnahme und schreibt automatisch eine Analyse. Auch eine unvollstaendige
Aufnahme behaelt ihren eigenen Versuchsordner. Bei `kill -9`, Stromausfall oder
vollem Datentraeger ist ein sauberer Abschluss nicht garantiert.

## Kompakte Auswertung

```bash
cbx analyse latest
cbx compare latest previous
```

Die Standardausgabe ist ein kurzer Digest fuer die Zusammenarbeit mit dem
Assistenten. Ausfuehrliche Ergebnisse stehen im Versuchsordner; bei Bedarf:

```bash
cbx analyse latest --full
cbx analyse docs/lqr_tuning/20261101T152433Z_passive.jsonl
```

Alte JSONL-Messungen werden unterstuetzt. Dabei entstehen
`<name>.summary.json` und `<name>.summary.md`; vorhandene gleichnamige
Analyse-Dateien werden neu berechnet, Rohdaten bleiben unveraendert.
Neue Aufnahmen liegen immer in eindeutigen UTC-Zeitstempelverzeichnissen.

Pro Versuch werden gespeichert:

| Datei | Inhalt |
| --- | --- |
| `bag/` | Rosbag2/SQLite3 mit unveraenderten serialisierten ROS-Nachrichten |
| `run.json` | Zustand der Aufnahme, Zeiten, Notiz, Topic-Typen/-Zaehler, MCU-Parameter vorher/nachher, lokale Quellrevisionen |
| `profile.yaml` | Kopie des optional uebergebenen Tuning-Profils mit Q/R und Modellannahmen |
| `gains.yaml` | Kopie des optional uebergebenen `configure`-Reports mit Modell, Gains und Polen |
| `robot.sdf` | Installierter Modellstand, falls verfuegbar |
| `summary.json` / `summary.md` | Datenqualitaet und numerische Auswertung |
| `comparison.json` | Letzter explizit angeforderter Vergleich |

Die 48 Gains, der Pitch-Trim und die nominelle Abtastperiode werden am MCU
**nur gelesen**. Fehlende Snapshots, Parameterwechsel und ein nicht zum MCU
passender Gain-Report werden markiert. Ein passendes Profil allein beweist nicht,
dass diese Parameter auf dem MCU aktiv sind. Deshalb fuer Tuningversuche immer
Profil **und** Gain-Report mitgeben. Git-Revisionen beschreiben den lokalen
Quellstand, nicht notwendigerweise die geflashte Firmware.

Aufgenommen werden verfuegbare Topics aus `/control/telemetry`, `/imu/data`,
`/odom`, `/joint_states` bzw. `/joint_state`, `/diagnostics`, `/battery`,
`/cmd_vel`, `/cmd_vel_stamped`, `/joy`, `/body_pose`, `/parameter_events`,
`/rosout`, `/tf`, `/tf_static` und `/clock`. Weitere Topics mit wiederholtem
`--topic /name` hinzufuegen. Topics werden auch waehrend der Aufnahme entdeckt,
damit RUNNING-exklusive Telemetrie erfasst wird. Sensor-Subscriptions sind
Best-Effort; `/tf_static` nutzt Transient-Local. Ein Rosbag garantiert keine
lueckenlose Uebertragung; Zaehler und Zeitluecken werden ausgewertet.

## Grenzen und Tuning-Zyklus

Die Analyse nutzt das dokumentierte Telemetrieformat v1 und erkennt unbekannte
Formate sowie ungueltige Messwerte. RUNNING-Auswahl folgt der beobachteten
Diagnose-Zustandsfolge; ohne diese dient ausschliesslich die Reglertelemetrie
als RUNNING-Indiz. Diagnosezeiten sind Empfangszeiten, keine exakten
Service-Umschaltzeitpunkte.

Kennzahlen umfassen Lage- und Positionsfehler, Odometrie, Radgeschwindigkeit
und -weg, angeforderte Drehmomente, Begrenzung der Stellgroessen,
Linkage-Nachfuehrfehler, Regler-Intervalle und Feedback-Alter. Diagnosefenster
erhalten Laufzeitspitzen und Saettigungswerte. Spektren werden nur auf ausreichend
langen zusammenhaengenden Abschnitten berechnet. Luecken werden nicht
ueberbrueckt; Sequenzspruenge sind wegen Downsampling nicht automatisch Paketverlust.

Dies liefert Beobachtungen, keinen Nachweis der Hardwarestabilitaet und keine
automatische Identifikation einer Servozeitkonstante. Verschiedene Laufzeiten,
Sollwerte, Untergruende, Eingriffe und Datenqualitaet vor jedem Vergleich beachten.

Fuer den naechsten Schritt reicht beispielsweise: **"Analysiere latest und
bestimme den naechsten Kandidaten gegen previous."** Der Assistent liest zuerst
den Digest, bei Bedarf gezielte Rohdaten, begruendet die Parameteraenderung und
erstellt ein neues Profil samt Offline-Gain-Report. Der Bediener entscheidet
ueber Freigabe und Anwendung und fuehrt den naechsten Versuch manuell aus.
