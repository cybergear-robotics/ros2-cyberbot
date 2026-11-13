# Deutsche Referenz der LQR-Tuner-Parameter

Diese Referenz beschreibt die 21 einstellbaren Reglerparameter des Nodes
`/lqr_tuner` und dessen schreibgeschuetzte Solverperiode. Die angegebenen
Standardwerte sind die Code-Defaults, nicht zwingend die aktuell geladenen
Profilwerte und keine auf Hardware validierte Empfehlung.

## 1. Grundprinzip

Der Tuner berechnet eine gemeinsame `4 x 12`-Gain-Matrix. Es gibt keine zwei
unabhaengigen linken und rechten Roll-Regler. Beide Seiten bewegen dieselbe
Base; der Regler arbeitet mit gemeinsamen und differentiellen Groessen.

```text
Zustaende:
x = [body_position, pitch, body_velocity, pitch_rate,
     mean_offset, mean_offset_rate, yaw, yaw_rate, roll, roll_rate,
     differential_height, differential_height_rate]

Ausgaenge:
u = [torque_mean, torque_differential, offset_mean, height_differential]

Rueckfuehrung:
u = -K x_error

LQR-Kosten:
J = Summe(x_error^T Q x_error + u^T R u)
```

Index 0/2 beschreibt den sagittalen Ursprung des Frames `base`, NICHT den
Schwerpunkt oder die Raeder. Die Firmware nutzt exakte Geometrie. Python nutzt
die Neutral-Linearisierung mit `H_base = 0.12510979 - 0.108809 = 0.01630079 m`:
`body_position = wheel_position - H_base * pitch + mean_offset` und
`body_velocity = wheel_velocity - H_base * pitch_rate + mean_offset_rate`.
Physisch vorwaerts ist Modell -X, `mean_offset` ist Achse +X relativ zu base.
Exakt gilt `p = s + offset*cos(pitch) - H_base*sin(pitch)`. Die `0.108809 m`
sind die Attachment-Hoehe, NICHT CoM (SDF-Base-CoM: `0.102967 m`).
Vor der Diskretisierung gilt `A_neu = T A_alt inv(T)`, `B_neu = T B_alt`.
Q bleibt diagonal in den neuen Koordinaten. Alte `cost.q.forward_*`-Profile
werden abgelehnt, nicht automatisch umbenannt. Die Gain-Namen sind die
Vertragskennung, ohne zusaetzlichen Vertragsparameter. Reports enthalten
`state_names`, `input_names` und `model.neutral_base_height_above_axle_m`.
`body_position` ist nur in HOLDING der Fehler zur gespeicherten Halteposition,
kein integrierter Fahrweg. In Velocity/Settling setzt die Runtime den
Positionsfehler auf null, entsprechend `K[:, 0] = 0`. Der Solver prueft sowohl
den vollen HOLDING-Kreis als auch die reduzierte Matrix
`(Ad - Bd @ K_velocity)[1:, 1:]`: alle elf Pole muessen strikt im Einheitskreis
liegen. Der gewollte Translationspol bei 1 im vollen Velocity-Kreis bleibt
unberuecksichtigt. Auch bei stabilem HOLDING werden instabile Velocity-Gains
abgelehnt. Reports enthalten die elf `velocity_settling_reduced_poles` neben
den zwoelf HOLDING-`closed_loop_poles`. Das ist eine idealisierte lineare
Offline-Pruefung, keine Hardware- oder Saettigungsgarantie.
Telemetrie V2 nutzt Koerperzustandsnamen; historische V1-Radnamen bleiben erhalten.

Die vier Ausgangsnamen bedeuten:

| Ausgang | Bedeutung | Einheit |
| --- | --- | --- |
| `torque_mean` | Gemeinsamer Anteil der beiden Raddrehmomente; hauptsaechlich Vorwaertsbewegung und Pitch-Balance. | Nm |
| `torque_differential` | Unterschiedlicher Anteil der Raddrehmomente; hauptsaechlich Drehen/Yaw. | Nm |
| `offset_mean` | Angeforderte Rate des gemeinsamen Vorwaerts-/Rueckwaerts-Offsets der Linkages. Trotz des Namens ist der Ausgang eine Rate, keine Position. | m/s |
| `height_differential` | Angeforderte Rate der differentiellen Beinhoehe; beeinflusst Roll. | m/s |

Die Firmware bildet daraus:

```text
tau_left  = torque_mean - torque_differential
tau_right = torque_mean + torque_differential

mean_offset = (forward_left + forward_right) / 2
differential_height = (height_right - height_left) / 2

forward_target_left  = common_forward_target
forward_target_right = common_forward_target
height_target_left   = neutral_height - differential_height_target
height_target_right  = neutral_height + differential_height_target
```

Die Differenzhoehe ist die HALBE Hoehendifferenz zwischen den Seiten. Ein Wert
von `0.005 m` bedeutet links 5 mm niedriger und rechts 5 mm hoeher als neutral,
also insgesamt 10 mm Unterschied. Positive Differenzhoehe hebt nach der
verwendeten Koordinatenkonvention die rechte Body-Anbindung und erzeugt
positiven Roll.

## 2. Was eine Aenderung bewirkt

- `model.*`: aendert die angenommene Pflanze und damit die berechneten Gains.
  Der reale Roboter erhaelt dadurch nicht automatisch mehr Reibung, eine
  andere Federsteifigkeit oder einen langsameren Motorservo.
- `cost.q.*`: legt fest, wie teuer ein bestimmter Zustandsfehler ist.
- `cost.r.*`: legt fest, wie teuer ein bestimmter Aktoraufwand ist.
- `balance_pitch_rad`: verschiebt den manuellen Pitch-Sollwinkel. Die
  Gain-Matrix selbst bleibt dabei unveraendert.
- `solver.sample_period_s`: beschreibt die nominale Abtastperiode fuer die
  diskrete Berechnung; sie ist waehrend einer Tuner-Sitzung schreibgeschuetzt.

Die Auswirkungen der Gewichte sind TENDENZEN, keine garantierten einzelnen
Gain-Aenderungen. Der Solver berechnet K gemeinsam: Ein geaendertes Gewicht
kann die Aufteilung der Regelarbeit zwischen Rad und Linkage veraendern.

Ohne `--auto-apply-simulation` berechnet der Tuner nur Kandidaten. Eine
Tuner-Aenderung oder das Speichern eines Profils aendert dann keine Hardware.
Die Simulationsoption erkennt reale Hardware nicht automatisch; sie darf auf
einem physischen Roboter nicht verwendet werden.

## 3. Einstellbare Modellparameter

### `model.rotational_damping_nm_s_per_rad`

- Standard: `0.05`; Einheit: Nm s/rad; Tuner-Bereich: `0.000001` bis `100`.
- Modelliert passive Verluste der Raeder, etwa Reibung, als geschwindigkeits-
  abhaengige Daempfung. Im Modell wird sie durch den Radradius in eine lineare
  Daempfung umgerechnet.
- Groesser: Der Solver nimmt an, dass sich Radbewegungen von selbst staerker
  beruhigen. Er kann sich entsprechend weniger auf aktive Daempfung verlassen.
- Kleiner: Das Modell nimmt weniger passive Beruhigung an; aktive Regelung
  muss mehr davon uebernehmen.
- Achtung: Einen zu grossen Wert einzutragen ist keine Methode, den Roboter
  real zu daempfen. Es kann dazu fuehren, dass der Regler zu wenig daempft.

### `model.body_servo_time_constant_s`

- Standard: `0.30`; Einheit: s; Tuner-Bereich: `0.001` bis `10`.
- Zeitkonstante der angenommenen Reaktion auf angeforderte Linkage-Raten.
  Das aktuelle Modell verwendet denselben Wert fuer gemeinsamen Vorwaerts-
  Offset und differentielle Hoehe.
- Vereinfacht gilt fuer die modellierte Rate:

  ```text
  dv/dt = (requested_rate - v) / time_constant
  ```

- Bei einer konstanten Ratenvorgabe erreicht dieses Modell nach einer
  Zeitkonstante etwa 63 Prozent der neuen Rate.
- Groesser: Das Modell erwartet eine langsamere Linkage-Reaktion. Das kann
  die Verteilung der Regelarbeit und die berechneten Gains stark veraendern.
- Kleiner: Der Solver erwartet eine schnellere Reaktion.
- Achtung: Der Parameter ist weder ein CAN-Timeout noch eine direkte
  Motor-Geschwindigkeitsgrenze. Er muss zur gemessenen, belasteten inneren
  Positionsregelung passen. Ein langsamerer Modellwert macht den Motor nicht
  automatisch langsamer.

### `model.roll_support_stiffness_nm_per_rad`

- Standard: `8.0`; Einheit: Nm/rad; Tuner-Bereich: `0.01` bis `1000`.
- Angenommene Netto-Steifigkeit des abgestuetzten Roll-Modus. Sie beschreibt
  das Moment, das den Body zur durch die Beinhoehen vorgegebenen Lage zieht.
- Im Modell ist die geometrische Bezugslage naeherungsweise:

  ```text
  roll_reference = 2 * differential_height / wheel_track
  ```

- Groesser: Der Body wird im Modell staerker an diese Bezugslage gebunden;
  die ungedaempfte Roll-Eigenfrequenz steigt.
- Kleiner: Das Modell beschreibt eine weichere Abstuetzung.
- Achtung: Dies ist eine zu identifizierende Modellannahme, kein Schreibzugriff
  auf den Positions-Kp eines Motors. Der Default ist keine gemessene Feder-
  steifigkeit. Die Hoehen-Gains muessen nicht monoton mit diesem Wert steigen.

### `model.roll_support_damping_nm_s_per_rad`

- Standard: `0.8`; Einheit: Nm s/rad; Tuner-Bereich: `0.001` bis `100`.
- Angenommene passive Daempfung der Rollbewegung. Im Modell bremst ein Moment
  proportional zur Rollrate die Bewegung.
- Groesser: Das Modell erwartet mehr passive Beruhigung der Rollbewegung.
- Kleiner: Das Modell erwartet weniger passive Beruhigung.
- Achtung: Erhoehen bedeutet nicht, dass die Firmware mehr Motor-Daempfung
  einschaltet. Wenn die echte Daempfung kleiner als angenommen ist, kann der
  berechnete Regler auf der Hardware weiterhin oder staerker schwingen.

## 4. Manueller Pitch-Sollwinkel

### `balance_pitch_rad`

- Standard: `0.0`; Einheit: rad; Bereich: `-0.0872664626` bis `+0.0872664626`,
  entsprechend ungefaehr +/-5 Grad.
- Definiert den manuellen Gleichgewichtswinkel fuer die Pitch-Balance.
- Fuer alle vier LQR-Ausgaenge wird derselbe Fehler verwendet:

  ```text
  pitch_error = measured_pitch - balance_pitch_rad
  ```

- Positiver Wert: Der Sollwinkel wird in die positive IMU-Pitch-Richtung
  verschoben. Negativer Wert: Verschiebung in die entgegengesetzte Richtung.
  Ob das mechanisch vorne oder hinten entspricht, haengt von der verwendeten
  IMU-/Body-Koordinatenkonvention ab.
- Nicht mit einer IMU-Kalibrierung verwechseln. Die gemessene Orientierung,
  die Attitude-Sicherheitspruefung und die Radgehaeuse-Odometrie werden nicht
  um diesen Wert verschoben.
- Auf der MCU werden manuell uebertragene Aenderungen in IDLE oder RUNNING
  akzeptiert. Im naechsten Regelschritt wird der neue Sollwinkel direkt
  verwendet, ohne Rampe. Grosse Spruenge koennen abrupte Stellbefehle ausloesen.
- Live-Aenderungen wirken zunaechst im RAM. Die persistente Speicherung
  erfolgt erst in IDLE, damit Flash-Schreibzugriffe nicht im laufenden
  Regelkreis stattfinden. Bei Neustart/Stromverlust vor dieser Speicherung
  kann der zuletzt gespeicherte Wert wieder geladen werden.
- Der Tuner darf einen Kandidaten offline bearbeiten; das aendert ohne
  Uebertragung nicht den MCU-Wert.
- Keine automatische Anpassung anhand von Drift. Der beobachtete mittlere
  Pitch ist nicht automatisch der passende Trim.

| Winkel | Radiant |
| --- | --- |
| 0.1 Grad | `0.0017453293` |
| 0.5 Grad | `0.0087266463` |
| 1 Grad | `0.0174532925` |
| 5 Grad | `0.0872664626` |

Die TUI verwendet fuer diesen Parameter Schritte von 0.1 Grad.

## 5. Q-Gewichte: Welcher Fehler ist wichtig?

Q gewichtet Zustandsfehler quadratisch. Groessere Q-Werte priorisieren den
jeweiligen Zustand gegenueber Aktoraufwand und anderen Zustaenden. Sie sind
keine direkt eingestellten P-/D-Gains. Alle Q-Werte muessen positiv sein; der
Tuner erlaubt `0.000001` bis `1000000`.

Die Einheit in der Tabelle ist die Einheit des ZUSTANDS. Werden die Kosten
dimensionslos betrachtet, hat dessen Q-Gewicht die inverse quadrierte Einheit.

| Parameter | Standard | Zustandseinheit | Bedeutung und typische Wirkung bei Erhoehung |
| --- | ---: | --- | --- |
| `cost.q.body_position` | 10 | m | Fehler der sagittalen Base-Ursprungsposition zur gespeicherten Halteposition nur in HOLDING, nicht Radposition oder CoM. In Velocity/Settling ist dieser Fehler null; kein integrierter Fahrweg. |
| `cost.q.pitch` | 150 | rad | Pitchfehler gegen `balance_pitch_rad`. Aufrechte bzw. getrimmte Balance wird wichtiger; typischerweise straffere Korrektur und mehr Aktorbedarf. |
| `cost.q.body_velocity` | 10 | m/s | Abweichung der sagittalen Base-Ursprungsgeschwindigkeit von der Fahrvorgabe, nicht Radgeschwindigkeit oder CoM. Staerkere Geschwindigkeitsnachfuehrung. Sprunghafte Vorgaben koennen staerkere Reaktionen ausloesen. |
| `cost.q.pitch_rate` | 20 | rad/s | Pitch-Winkelgeschwindigkeit. Staerkere Beruhigung von Vor-/Rueckwaertsschwingen; hohe Werte koennen Gyro-Rauschen und Verzoegerungen staerker in die Regelung tragen. |
| `cost.q.mean_offset` | 20 | m | Gemeinsamer Vorwaerts-/Rueckwaerts-Offset der Linkages relativ zur Neutralpose. Staerkeres Zurueckfuehren zur Mitte; kann die Nutzung der Beine fuer Pitch-Ausgleich einschraenken. NICHT gemeinsame Beinhoehe. |
| `cost.q.mean_offset_rate` | 5 | m/s | Gemessene, gefilterte Rate dieses gemeinsamen Offsets. Schnelle Vor-/Rueckwaertsbewegungen der Beine werden teurer; typischerweise ruhigere Bewegung, aber mehr Bedeutung von Ratenmessung und Filterverzoegerung. |
| `cost.q.yaw` | 8 | rad | Fehler der Gierlage gegen den integrierten Heading-Sollwert. Staerkeres Fahrtrichtungshalten; Drehen nach Stoerungen wird schneller korrigiert. |
| `cost.q.yaw_rate` | 3 | rad/s | Fehler der Gierrate gegen `Twist.angular.z`. Staerkere Beruhigung von Drehbewegungen und staerkere Raten-Nachfuehrung. |
| `cost.q.roll` | 180 | rad | Seitliche Neigung gegen Roll null. Gerade Lage wird wichtiger; kann staerkere Hoehenkorrekturen und mehr Raten-Saettigung verlangen. Ist kein Roll-Sollwinkel. |
| `cost.q.roll_rate` | 25 | rad/s | Seitliche Winkelgeschwindigkeit. Rollschwingung soll staerker beruhigt werden. Eine zu hohe Gewichtung kann auf Gyro-Rauschen oder verzoegerte Rueckfuehrung reagieren. |
| `cost.q.differential_height` | 30 | m | Halbe Differenz der gemessenen rechten und linken Beinhoehe. Staerkerer Wunsch nach gleichen Beinhoehen; steht ggf. im Konflikt mit einer Hoehendifferenz, die fuer Roll-Ausgleich benoetigt wird. |
| `cost.q.differential_height_rate` | 8 | m/s | Gemessene, gefilterte Rate dieser halben Hoehendifferenz. Schnelle gegensinnige Hoehenbewegungen werden teurer; tendenziell ruhigerer Hoehenausgleich. |

`Twist.linear.x` und `Twist.angular.z` geben Fahrgeschwindigkeit und Gierrate
vor. Ohne wirksamen Fahrbefehl sind diese Ratenvorgaben null; Positions- und
Heading-Sollwerte werden dann nicht weiter integriert. Der Regler haelt den
bisherigen Sollpunkt, nicht automatisch die Position beim Loslassen.

## 6. R-Gewichte: Wie teuer ist Aktorarbeit?

R gewichtet die vier Ausgangsgroessen quadratisch. Groessere R-Werte machen
die jeweilige Aktorarbeit teurer; typischerweise wird sie weniger aggressiv
eingesetzt. Alle R-Werte muessen positiv sein; der Tuner erlaubt ebenfalls
`0.000001` bis `1000000`.

| Parameter | Standard | Ausgangseinheit | Bedeutung und typische Wirkung bei Erhoehung |
| --- | ---: | --- | --- |
| `cost.r.torque_mean` | 10 | Nm | Preis fuer gemeinsamen Raddrehmoment-Anteil. Weniger aggressive Rad-/Pitch-Korrektur; kann Balance und Fahrreaktion verlangsamen oder Arbeit zu den Linkages verschieben. |
| `cost.r.torque_differential` | 10 | Nm | Preis fuer differentiellen Raddrehmoment-Anteil. Sanftere Dreh-/Heading-Korrektur, aber ggf. langsameres Drehen und groessere Yaw-Fehler. |
| `cost.r.offset_mean` | 100 | m/s | Preis fuer angeforderte gemeinsame Vorwaerts-Offsetrate. Die Beine werden fuer Vor-/Rueckwaertskorrekturen zurueckhaltender eingesetzt; die Raeder muessen ggf. mehr uebernehmen. |
| `cost.r.height_differential` | 100 | m/s | Preis fuer angeforderte differentielle Hoehenrate. Zurueckhaltenderer Roll-/Hoehenausgleich; kann Raten-Saettigung reduzieren, aber groessere oder laenger anhaltende Rollfehler zulassen. |

Fuer das beobachtete Hoehenwackeln wurde ein OFFLINE-Kandidat mit
`cost.r.height_differential = 1000` vorbereitet. Dieser aendert nur einen
Gewichtungskompromiss; er ist kein nachgewiesener Hardware-Fix.

### Q und R richtig vergleichen

- Q erhoehen: Der betreffende Fehler wird wichtiger.
- R erhoehen: Die betreffende Aktorarbeit wird teurer.
- Alle Q- und R-Werte mit demselben positiven Faktor multiplizieren:
  Die theoretische Gain-Matrix bleibt gleich, abgesehen von numerischer
  Rundung. Entscheidend sind die Verhaeltnisse.
- Zahlen zwischen verschiedenen Zustaenden nicht ohne Einheiten vergleichen:
  5 mm sind `0.005 m`, 5 Grad sind etwa `0.0873 rad`. Die quadrierten Fehler
  unterscheiden sich bereits stark, bevor ein Gewicht angewendet wird.
- R ist KEIN hartes Limit. Der berechnete Regler kann trotz hohem R noch
  eine Rate oberhalb der Firmwaregrenze verlangen.
- Bei unrealistischen Modellwerten sind auch attraktive Q/R-Kompromisse und
  stabile Modellpole kein Nachweis fuer stabile Hardware.

## 7. Schreibgeschuetzte Solverperiode

### `solver.sample_period_s`

- Standard: `1/225 s`, ungefaehr `0.00444444444 s` bzw. 4.444 ms.
- Gibt die nominale Periode fuer die diskrete LQR-Berechnung an. Der
  Locomotion-Task bleibt IMU-notification-getrieben und reagiert sofort auf
  ein vollstaendiges neues Sample; es wird kein eigener Regeltimer verwendet.
- Waerend der Tuner-Sitzung schreibgeschuetzt. Fuer eine andere konfigurierte
  DMP-Ausgaberate wird beim Start `--sample-period-s` angegeben.
- Konfigurator und Simulations-Auto-Apply pruefen die Solverperiode gegen
  den schreibgeschuetzten MCU-Parameter `lqr.sample_period_s`, bevor sie Gains
  schreiben. Eine abweichende oder fehlende MCU-Periode verhindert den Transfer.
- Die TUI liest diesen Wert fuer ihre Gain-Vorschau. Er gehoert nicht zu den
  editierbaren oder gespeicherten Tuner-Profilparametern.
- Eine andere Periode erfordert neue Gains. Reale Zeitintervalle werden
  weiterhin gemessen und fuer Integration/Filter verwendet; die nominale
  Periode ist keine Garantie fuer jitterfreie Ausfuehrung.

## 8. Standard-ROS-Parameter

Wenn `/lqr_tuner` auch `use_sim_time` anzeigt, ist das ein Standard-ROS-Parameter,
kein zusaetzliches LQR-Gewicht. `true` verwendet ROS-Simulationszeit von
`/clock`; `false` verwendet die normale ROS-Zeit. Der Parameter aendert weder
die MCU-IMU-Rate noch die Solverperiode. Fehlendes `/clock` kann ROS-Zeitgeber
anhalten. Fuer physische Hardware nicht mit der Abtastperiode verwechseln.

Die Startoptionen `--profile`, `--mcu-node` und `--auto-apply-simulation` sind
Kommandozeilenoptionen, keine einstellbaren LQR-Zustaende oder Gewichte.

## 9. Feste physikalische Eingaben

Diese Werte existieren im Berechnungsmodell, werden aber NICHT als einstellbare
Tuner-Parameter veroeffentlicht. Tuner/TUI verwenden dafuer die festgelegten
Modellwerte; der Konfigurator liest Massen und Base-Traegheiten aus dem SDF.
Das aktuelle Modell aggregiert Linkage-Massen und verwendet reduzierte
Neutralposen-Dynamik, keine vollstaendige Mehrkoerper-SDF-Dynamik.

| Modellwert | Code-Default | Einheit | Bedeutung |
| --- | ---: | --- | --- |
| `model.body_mass_kg` | 1.76333 | kg | Masse der starren Base. |
| `model.body_pitch_inertia_kg_m2` | 0.00813179 | kg m^2 | Base-Traegheit gegen Pitch-Drehung am Schwerpunkt. |
| `model.body_roll_inertia_kg_m2` | 0.0141043 | kg m^2 | Base-Traegheit gegen Roll-Drehung am Schwerpunkt. |
| `model.body_yaw_inertia_kg_m2` | 0.0181699 | kg m^2 | Base-Traegheit gegen Yaw-Drehung am Schwerpunkt. |
| `model.left_wheel_mass_kg` | 1.00219 | kg | Masse des linken Rad-Links. |
| `model.right_wheel_mass_kg` | 1.00219 | kg | Masse des rechten Rad-Links. |
| `model.left_linkage_mass_kg` | 0.722 | kg | Aggregierte Masse der vier bewegten linken Linkage-Links. |
| `model.right_linkage_mass_kg` | 0.722 | kg | Aggregierte Masse der vier bewegten rechten Linkage-Links. |
| `model.com_height_above_axle_m` | 0.12510979 | m | Angenommene Schwerpunktshoehe ueber der Radachse; nicht einfach mit einer Gelenk-/Beinhoehe gleichsetzen. |
| `model.wheel_radius_m` | 0.085 | m | Effektiver Abrollradius unter Last. |
| `model.wheel_track_m` | 0.40 | m | Seitlicher Abstand der Radaufstandspunkte; bestimmt auch die Hoehen-/Roll-Umrechnung. |
| `model.gravity_mps2` | 9.81 | m/s^2 | Schwerebeschleunigung. |

Diese Werte beschreiben Mechanik, nicht Geschmack. Bei geaenderter Last,
Geometrie, Neutralpose oder Sensor-/Aktor-Konfiguration muessen Modell und
Gains entsprechend ueberprueft werden.

`model.yaw_damping_nm_s_per_rad = 0.08` ist ein weiterer fester Modellwert,
aber aktuell kein Tuner-/Profilparameter. Gleiches gilt fuer Motor-Positions-
Kp, Motor-Geschwindigkeitsgrenzen und die Firmwarefilter; sie sind nicht
ueber diese Tuner-Tabelle einstellbar.

## 10. Bedienung und Hardwarewirkung

```bash
ros2 run cyberbot_mcu lqr_tuner --profile docs/lqr_tuning/coupled_initial.yaml
ros2 run cyberbot_mcu lqr_tui --profile docs/lqr_tuning/coupled_initial.yaml
```

Die TUI aendert Q/R mit relativen Schritten von etwa 10 Prozent und die
Modellwerte bzw. den Pitch-Trim mit festen linearen Schritten. Mit `e` ist
eine genaue Zahl eintragbar, mit `s` wird das Profil gespeichert. Das Profil
enthaelt Eingaben, keine berechneten oder bereits auf Hardware aktiven Gains.

Beispiel eines kleinen Eingabeprofils:

```yaml
parameters:
  model.body_servo_time_constant_s: 0.30
  balance_pitch_rad: 0.0
  cost.q.roll: 180.0
  cost.r.height_differential: 100.0
```

Nicht enthaltene Eingaben behalten ihren Ausgangs-/Defaultwert. Ein Profil
mit festen physikalischen Eingaben oder Solverperiode wird vom regulaeren
Tuner-Start abgelehnt. Die nominale Periode wird gesondert beim Start gesetzt.

Ein Profil ohne Hardwareaenderung berechnen und dokumentieren:

```bash
ros2 run cyberbot_mcu configure \
  --profile docs/lqr_tuning/coupled_initial.yaml \
  --yaml-output lqr.yaml
```

Erst `--apply` schreibt auf die MCU. Der Konfigurator sendet 48 Gains und
`balance_pitch_rad` gemeinsam. Die MCU aktiviert nur vollstaendige Gainsaetze;
die nominale Periode wird unter `lqr_body_v4` mitgespeichert. Alte
Offset-/50-ms-Gains werden nicht wiederverwendet.

Hardwareaenderungen nur nach ausdruecklicher Freigabe, mit mechanisch
gesichertem Roboter und Preflight; Anwendung im IDLE, anschliessend begrenzter
aufgezeichneter Vergleich. Kein automatisches Closed-Loop-Gain-Tuning auf
physischer Hardware.

### Manuelle Live-Uebernahme in RUNNING

Die Firmware unterstuetzt auf ausdruecklichen Wunsch auch manuell uebertragene
Aenderungen waehrend RUNNING. Das ist eine Softwarefaehigkeit, keine Garantie
fuer einen sicheren oder stabilen Uebergang zwischen beliebigen Gainsaetzen.

- Ein vollstaendiger 48er-Gainsatz kann ohne Neustart oder IDLE-Zwischenschritt
  aktiviert werden. Einzelne Gain-Edits werden nicht aktiviert.
- `balance_pitch_rad` kann separat oder zusammen mit den Gains uebertragen
  werden; die Grenzen von +/-5 Grad gelten weiterhin.
- Enthaltene Gains und Pitch-Trim werden gemeinsam aktiviert. Pro IMU-Zyklus
  wird ein konsistenter Snapshot verwendet, niemals alte Gains mit einem
  gleichzeitig neu uebertragenen Pitch-Trim.
- Fehlerhafte oder unvollstaendige Batches bleiben unwirksam. Bereits
  vorgemerkte oeffentliche Werte werden auf den aktiven Stand zurueckgesetzt.
- Regler-/Odometriezustaende werden durch Live-Uebernahme nicht zurueckgesetzt.
- Flash-Speicherung wird waehrend RUNNING aufgeschoben und in IDLE nachgeholt.
  Fehlgeschlagene Speicherungen werden erneut versucht. Gains und Trim haben
  getrennte NVS-Eintraege und sind nicht gemeinsam stromausfallsicher atomar.
- `lqr.sample_period_s` bleibt schreibgeschuetzt; die Gain-Periode muss passen.
- Tuner-Q/R- und Modellwerte existieren nicht als gleichnamige MCU-Parameter.
  Erst ein expliziter Transfer der neu berechneten vollstaendigen Matrix
  wirkt auf die MCU. Tuner-Edits ohne Transfer bleiben reine Berechnungen.

Kein automatisches Hardware-Tuning einschalten. Manuelle Live-Tests nur mit
ausdruecklich freigegebenem Kandidaten, mechanischer Sicherung, vollstaendiger
Telemetrie und sofortiger Abbruchmoeglichkeit. Die Firmwarefunktion fuehrt
diese Freigabe oder mechanische Sicherung nicht selbst durch.

## 11. Wackeln und Saettigung beurteilen

Die Sollgrenzen der Firmware werden durch Q/R NICHT geaendert:

| Sollgroesse | Grenze |
| --- | --- |
| Raddrehmoment je Rad | +/-4 Nm |
| Gemeinsamer Vorwaertsoffset | +/-0.03 m |
| Gemeinsame Vorwaerts-Offsetrate | +/-0.08 m/s |
| Differentielle Hoehe je Seite um neutral | +/-0.01 m; gesamte Hoehendifferenz bis 0.02 m |
| Differentielle Hoehenrate | +/-0.02 m/s |

Sollgrenzen garantieren nicht, dass die reale Position/Geschwindigkeit ohne
Ueberschwingen innerhalb derselben Werte bleibt. Die innere Motorregelung
und Mechanik koennen verzogert reagieren oder ueberschwingen.

Bei Wackeln zuerst beobachten:

- `control/linkage_mean`: gemeinsamer Vorwaerts-Offsetregler.
- `control/linkage_height`: differentieller Hoehen-/Roll-Regler.
- `position_m` gegen `target_m`: reale Nachfuehrung der Sollbewegung.
- `rate_requested_abs_max_mps` gegen `rate_limit_mps`: verlangt der Regler
  regelmaessig mehr, als die Firmware zulaesst?
- `saturation_fraction`: Anteil der Regelzyklen im vorherigen Diagnosefenster,
  deren angeforderte Rate das Ratenlimit ueberschritt; kein Positionslimit-Anteil.
- `rate_raw_abs_max_mps` gegen `rate_filtered_abs_max_mps`: Messbewegung und
  gefilterte Rueckfuehrung, jeweils Maxima ueber das Diagnosefenster.
- `feedback_age_ms_max`: maximales CAN-Empfangsalter; kein Erfassungszeitstempel
  aus dem Motor und kein Beweis fuer simultane Erfassung aller Gelenke.
- `performance/locomotion` und `transport/can`: Regelfrequenz und CAN-Druck.

Ein gesunder Motorstatus bedeutet nicht, dass der Regler gut abgestimmt ist.
Starke Raten-Saettigung und Soll/Ist-Abweichungen zeigen, dass der ideale,
unbegrenzte LQR-Regelkreis die reale Ausfuehrung nicht ausreichend beschreibt.
Ratenlimits deshalb nicht einfach erhoehen. Ebenso ist mehr angenommene
Modell-Daempfung kein Ersatz fuer gemessene Servo-Dynamik.

Bei einem Vergleich jeweils einen begruendeten Kompromiss aendern, Profil,
Gains und Telemetrie festhalten, und anhand von Roll-/Pitch-Amplitude,
Nachfuehrfehlern, Saettigung und Sicherheit entscheiden. Stabile Modellpole
allein reichen nicht.
