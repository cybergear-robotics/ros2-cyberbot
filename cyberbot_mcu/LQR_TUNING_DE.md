# LQR-Parameterreferenz

Der Regler verwendet den Zustandsvektor

```text
x = [Radposition, Pitch, Radgeschwindigkeit, Pitchrate, Body-Offset, Body-Offsetrate]
u = [Raddrehmoment, angeforderte_Body-Offsetrate]
u = -K x
```

`Raddrehmoment` ist das Drehmomentkommando fuer jedes Rad.
`angeforderte_Body-Offsetrate` wird im MCU zu einem Sollwert fuer die
Bein-/Body-Position integriert. Die Vorzeichen der Gain-Matrix werden
automatisch berechnet. Es sollen Modellwerte und Gewichtungen abgestimmt
werden, nicht die einzelnen zwoelf `lqr.k.*`-Parameter.

## Feste Modellwerte

Diese Werte beschreiben den Roboter oder die Firmware. Sie sind absichtlich
nicht ueber `lqr_tuner`, die TUI oder Tuning-Profile einstellbar. Sie werden
nur bei einer physikalischen Aenderung des Roboters oder einer geaenderten,
festen Regelperiode angepasst; danach wird ein neuer Gainsatz berechnet.

`body_mass_kg` in kg: Masse des starren Bodys. Mehr Masse erfordert mehr
Radkraft und aendert die gekoppelten Balancierdynamiken.

`body_pitch_inertia_kg_m2` in kg m^2: Widerstand gegen Pitch-Drehung. Ein
groesserer Wert macht die Drehung bei gleichem Drehmoment langsamer.

`wheel_mass_kg` in kg: Kombinierte Masse beider Rad-Links. Ein groesserer Wert
erhoeht die translatorische Traegheit.

`com_height_above_axle_m` in m: Abstand zwischen Radachse und
Body-Schwerpunkt. Ein hoeherer Schwerpunkt verstaerkt das kippende
Gravitationsmoment und erschwert das Balancieren.

`wheel_radius_m` in m: Effektiver Abrollradius. Er rechnet Raddrehmoment in
Bodenkraft und rotatorische Daempfung in lineare Daempfung um. Der gemessene,
belastete Radius ist massgeblich.

`gravity_mps2` in m/s^2: Gravitation im Modell; normalerweise der feste lokale
Wert `9.81`.

`sample_period_s` in s: Diskrete LQR-Periode. Sie ist auf `0.05 s` festgelegt;
eine andere reale Regelperiode erfordert einen neuen diskreten Reglerentwurf.

Massen und Pitch-Traegheit stammen aus den SDF-Links `base`, `wheel` und
`wheel_2`. Bewegliche Beine und Gestange werden in dieser planaren
Naeherung nicht einbezogen.

## Laufzeitparameter

Nur die folgenden zehn Werte werden von `/lqr_tuner` veroeffentlicht und
sind mit `lqr_tui` einstellbar.

`model.rotational_damping_nm_s_per_rad` in Nm s/rad: Modelliert mehr passive
Radverluste. Der berechnete Regler verlaesst sich normalerweise weniger auf
aktive Geschwindigkeitsdaempfung. Ein zu hoher Wert kann den echten Roboter
unterdaempfen.

`model.body_servo_time_constant_s` in s: Modelliert einen langsameren
Body-Shift-Aktor. Die Body-Offset-Regelung wird konservativer; ein zu kleiner
Wert nimmt unrealistisch schnelle Beine an.

`cost.q.wheel_position` in 1/m^2: Bestraft eine Abweichung von der
Odometrie-Startposition staerker. Das verbessert die Rueckkehr zum Ursprung,
kann aber gewollter Fahrbewegung entgegenwirken.

`cost.q.wheel_pitch` in 1/rad^2: Priorisiert aufrechten Pitch. Hoehere Werte
machen das Balancieren meist straffer und erhoehen den Bedarf an
Raddrehmoment.

`cost.q.wheel_velocity` in 1/(m/s)^2: Bestraft Rollgeschwindigkeit. Das fuegt
translatorische Daempfung hinzu und verringert Nachrollen.

`cost.q.wheel_pitch_rate` in 1/(rad/s)^2: Bestraft Winkelgeschwindigkeit. Das
daempft Pitch-Oszillationen, kann bei zu hoher Gewichtung aber auf Gyro-Rauschen
reagieren.

`cost.q.body_offset` in 1/m^2: Haelt die Bein-/Body-Verschiebung nahe der
Neutralposition. Hoehere Werte fuehren den Body staerker zur Mitte zurueck.

`cost.q.body_offset_rate` in 1/(m/s)^2: Bestraft gemessene
Body-Shift-Geschwindigkeit. Das glaettet Beinbewegungen.

`cost.r.wheel_torque` in Kosten/(Nm)^2: Macht Raddrehmoment teuer. Hoehere
Werte verringern das Drehmoment und ergeben eine langsamere, weniger aggressive
Balance-Reaktion.

`cost.r.body_offset_rate` in Kosten/(m/s)^2: Macht angeforderte
Body-Shift-Rate teuer. Hoehere Werte verringern und verlangsamen die
Body-Verschiebung.

`Q` gewichtet Zustandsfehler, `R` gewichtet Aktoraufwand. Werden alle Q- und
R-Werte mit demselben positiven Faktor multipliziert, bleibt der LQR-Kompromiss
nahezu unveraendert. Entscheidend sind die Verhaeltnisse der Gewichte.

## Praktische Abstimmreihenfolge

1. Waerend einer Abstimmung bleiben alle festen Modellwerte unveraendert.
   Zuerst die 50-ms-Regelperiode und die physikalische Neutralpose pruefen.
2. Body-Servo-Laufzeit und effektive Raddaempfung aus Messungen bestimmen.
   Das sind Modellparameter, keine Geschmackseinstellungen.
3. `cost.q.wheel_pitch` und `cost.r.wheel_torque` fuer den grundlegenden
   Kompromiss aus Balance und Raddrehmoment einstellen.
4. `cost.q.wheel_pitch_rate` oder `cost.q.wheel_velocity` nur so weit
   erhoehen, wie es zum Unterdruecken beobachteter Oszillationen noetig ist.
5. Erst bei stabiler Radbalance die Q/R-Werte des Body-Offsets abstimmen.
6. Immer nur ein Verhaeltnis aendern sowie YAML-Profil und zugehoerige
   Telemetrie fuer jeden Kandidaten aufbewahren.

Das MCU begrenzt die angeforderte Body-Offsetrate auf `0.08 m/s` und den
Body-Offset auf `+-0.03 m`. Das lineare LQR-Modell beruecksichtigt diese
Saettigungen nicht. Ein nahe der Neutralposition stabiler Kandidat kann sich
deshalb nach Erreichen eines Limits anders verhalten.
