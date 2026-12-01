/*
 * ============================================================================
 *  claude_Fable_custom_advanced  --  Notizbuch-Taktik + eigene Erweiterungen, Variante MIT Dribbler
 * ============================================================================
 *  Bodensee Koalas, RoboCupJunior Soccer 2v2 Infrared.
 *  Zum Flashen nach src/ kopieren (dort darf nur EIN Sketch liegen).
 *  DERSELBE Sketch laeuft auf beiden Robotern.
 *
 *  Die Datei ohne Dribbler (claude_Fable_custom_advanced_NoDribbler.cpp) ist bis auf
 *  TACTIC_USE_DRIBBLER identisch. Aenderungen immer in beiden Dateien nachziehen.
 *
 *  Grundlage ist claude_Fable_custom_tactics.cpp (Punkte 1-5 unten). Dazu kommen diese
 *  Erweiterungen, im Code mit [ADV n] markiert:
 *
 *  [ADV 1] Ball aus dem gegnerischen Strafraum holen
 *          Die meisten Angriffe enden mit einem geblockten Schuss und dem Ball im Strafraum.
 *          Verboten ist nur "komplett drin": liegt der Ball dort, darf die Robotermitte
 *          PEN_ENTER_OPP_CM ueber die Strafraumlinie, langsam (Pushing-Regel). Liegt das Tor
 *          in Blickrichtung, wird sofort geschossen; sonst zieht der Dribbler den Ball heraus
 *          (ohne Dribbler: Richtung Tor weiterschieben). PEN_ENTER_OPP_CM = 0 schaltet das ab.
 *  [ADV 2] Querlauf (nur mit Dribbler): vor dem Strafraum quer laufen und aus der Bewegung in
 *          die Ecke in Laufrichtung schiessen. Ausweichweg, wenn die direkten Wege zu sind.
 *  [ADV 3] Schuss aus der Bewegung: die Geschwindigkeit des Roboters wird beim Zielen und bei
 *          der Frage "trifft der Schuss das Tor?" mitgerechnet.
 *  [ADV 4] Ball laenger als HOLD_MAX_MS am Roboter (alle Wege zu): nach vorne wegschiessen.
 *  [ADV 5] Abfangen: rollt der Ball, zielt die Anfahrt dorthin, wo er beim Ankommen ist.
 *  [ADV 6] Nachsetzen: nach dem eigenen Schuss vor dem Strafraum auf den Abpraller warten.
 *  [ADV 7] Lauern: ist der Ball nicht erreichbar (tief im Strafraum, hinter der Linie), wartet
 *          der Roboter mit Abstand am naechsten erlaubten Punkt, statt gegen die Grenze zu druecken.
 *  [ADV 8] Schusspunkte LINKS/RECHTS weiter aussen: von dort geht der Schuss an einem Torwart
 *          vorbei, der nur die Torbreite abdeckt.
 *  [ADV 9] Im Linien-Backup wird der Dribbler abgeschaltet (Ball nicht mit ins Aus ziehen).
 *  [ADV 10] Wandschuss: der Ball wird ueber die Seitenwand ins Tor gespielt. Er kommt dann
 *          flach von der Seite und geht an einem Torwart vorbei, der vor dem Ball steht.
 *          Genommen wird er, wenn ein direkter Schuss gerade geblockt wurde (ohne Dribbler
 *          auch sonst, siehe WALL_ALWAYS). Der Abprallwinkel haengt von WALL_RESTITUTION ab --
 *          am echten Feld (Keile vor der Wand!) messen, sonst WALL_SHOT_ENABLED = false.
 *
 *  1. Betriebsart (RCJ-Modul + Startschalter)
 *     RCJ-Modul steckt und ist nicht per "Disable" abgeschaltet:
 *       RCJ an  + Startschalter an   -> SPIELEN
 *       RCJ aus + Startschalter an   -> HOMING  (Angreifer hinter den Mittelkreis,
 *                                               Verteidiger vor den eigenen Strafraum)
 *       Startschalter aus            -> STEHEN  (Config/Debug: BTN1 = Linie neu einmessen)
 *     Ohne Modul (oder "Disable"): Startschalter an = SPIELEN, aus = STEHEN.
 *
 *  2. Ballanfahrt ueber Pathfinding (A*) hinter den Ball, das letzte Stueck nach IR-Winkel.
 *
 *  3. Rollen ANGREIFER / VERTEIDIGER, dynamisch verteilt
 *     Grundrolle = ROBO_ID-Pin, SW1 tauscht sie.
 *     VERTEIDIGER steht immer an der Linie VOR dem eigenen Strafraum, zwischen Ball und Tor.
 *     Er kommt raus (wird Angreifer), wenn
 *       - der Ball nah bei ihm in der eigenen Haelfte liegen bleibt (= er ist naeher dran),
 *       - der Ball auf einem neutralen Punkt (LOP-Punkt) der eigenen Haelfte / in der Mitte liegt,
 *       - der Ball irgendwo lange liegen bleibt (Angreifer fehlt, z. B. 1 Minute Strafe),
 *       - er den Ball hat. Mit Ball faehrt er den Angriff zu Ende (Ball ins Tor = oberste Prio).
 *     ANGREIFER versucht immer hinter den Ball zu kommen (blockt damit auch). Liegt der Ball
 *     tief vor dem eigenen Tor und der Angreifer steht weit davor, uebernimmt er die Linie
 *     (Rollentausch), bis der Ball wieder vorne ist.
 *     Die Roboter sprechen (noch) nicht miteinander: "naeher am Ball als der Partner" wird
 *     deshalb geschaetzt. Sobald commlib die Partnerposition liefert, in mateUpdate() eintragen
 *     -- dann entscheidet der echte Abstand.
 *
 *  4. Angriff: mehrere Schusswege wie in der Skizze
 *       MITTE   gerade vor den Strafraum, Schuss in die Ecke (gruen)
 *       LINKS / RECHTS   Schusspunkt neben der Strafraumecke, Schuss schraeg (orange)
 *       FLANKE  an der Seite hoch bis neben das Tor, Ball zurueck vor den Strafraum (gelb,
 *               nur mit Dribbler)
 *     Gewaehlt wird der naechste Weg. Kommt der Roboter nicht weiter (Gegner davor), wird
 *     geschossen, wenn das Tor in Blickrichtung liegt -- sonst gilt der Weg als blockiert
 *     und der naechste wird genommen.
 *
 *  5. Linie: ZUERST ueber die Position (weiche Grenze, bremst vor der Linie), die
 *     Liniensensoren (LineDetector) sind das Backup, falls die Position falsch ist.
 *
 *  Regeln, die hier eingebaut sind (RCJ Soccer Rules 2026 + Field Specification)
 *  ----------------------------------------------------------------------------
 *   - Feld 182 x 243 cm bis zur Wand, weisse Linie 12 cm vor der Wand, Ball 42 mm.
 *   - 2.8 Out of bounds: Wand beruehrt ODER komplett im Strafraum -> 1 Minute raus.
 *     Die Robotermitte bleibt deshalb innerhalb der Linie und vor beiden Strafraeumen.
 *   - 2.6 Multiple defense: beide Roboter (teilweise) im eigenen Strafraum -> einer wird
 *     versetzt. Hier faehrt keiner in den eigenen Strafraum.
 *   - 2.6 Pushing: Kontakt im Strafraum -> Tor zaehlt nicht. Hier faehrt keiner in den
 *     gegnerischen Strafraum.
 *   - 2.5 Ball auf dem naechsten neutralen Punkt muss angefahren und aus der eigenen Haelfte
 *     gespielt werden koennen -> Verteidiger kommt dafuer raus.
 *   - 2.5 / 6.2.1 Ball nicht festhalten, Dribbler erlaubt, Fangzone 1,5 cm.
 *   - 2.11 Unterbricht der Schiedsrichter, muessen alle Roboter STEHEN. Mit HOMING faehrt
 *     der Roboter bei "RCJ aus" aber auf seine Startposition -> im Turnier pruefen, ob das
 *     erwuenscht ist, sonst cfg::HOMING_ENABLED = false.
 *
 *  VOR DEM ERSTEN SPIEL AM ROBOTER PRUEFEN  (alles im Namespace cfg)
 *  ----------------------------------------------------------------
 *   [ ] IR_ANGLE_SIGN   Ball links vom Roboter -> ballRel muss POSITIV sein.
 *   [ ] IR_DIST_TO_CM   giveBallDistance() wird hier als Millimeter angenommen.
 *   [ ] LINE_ANGLE_SIGN giveLineAngle() zaehlt im Uhrzeigersinn -> -1.
 *   [ ] HAS_BALL_DIST_CM / HAS_BALL_ANGLE_DEG       Ball in der Fangzone -> hasBall.
 *   [ ] KICK_PULSE_MS, CROSS_PULSE_MS, DRIBBLER_SPEED (Vorzeichen = Drehrichtung).
 *   [ ] KICK_BALL_CMS (Ballgeschwindigkeit nach dem Schuss) und ROBOT_CMS_PER_PCT (Fahrtempo
 *       je Prozent Speed) messen -- davon haengt der Schuss aus der Bewegung ab.
 *   [ ] WALL_RESTITUTION: Ball schraeg gegen die Seitenwand schiessen und messen, wie viel
 *       von der Geschwindigkeit SENKRECHT zur Wand uebrig bleibt (0.5 = die Haelfte).
 *   [ ] PEN_ENTER_OPP_CM erst freigeben, wenn die Position am gegnerischen Strafraum auf
 *       +-3 cm stimmt. Bis dahin 0.
 *   [ ] DEFENDER_ROBO_ID  welcher Roboter (ROBO_ID-Pin HIGH/LOW) Verteidiger ist.
 *   [ ] TACTIC_DEBUG 1 gibt alle Werte ueber USB-Serial aus.
 *
 *  Winkel: Grad, 0 = Richtung gegnerisches Tor (+Y), positiv = gegen den Uhrzeigersinn
 *  (links), +X (rechts) = -90. Das ist die Konvention von systemlib::moveToPoint().
 * ============================================================================
 */

#include <Arduino.h>
#include <systemlib.h>

#define TACTIC_USE_DRIBBLER 1 // 1 = mit Dribbler, 0 = ohne
#define TACTIC_DEBUG 0        // 1 = Statuszeile ueber USB-Serial (alle 200 ms)

systemlib sys;

/* ============================================================================
 *  Einstellungen
 * ========================================================================== */
namespace cfg
{
    // ---- Feld [cm], Ursprung links unten am eigenen Tor --------------------
    constexpr float FIELD_W = POS_FIELD_X_CM;       // 182
    constexpr float FIELD_H = POS_FIELD_Y_CM;       // 243
    constexpr float LINE_CM = 12.0f;                // Linie -> Wand
    constexpr float GOAL_X = FIELD_W * 0.5f;        // Tormitte
    constexpr float GOAL_HALF_W = 30.0f;            // Tor 60 cm breit
    constexpr float OWN_GOAL_Y = LINE_CM;           // eigene Torlinie
    constexpr float OPP_GOAL_Y = FIELD_H - LINE_CM; // gegnerische Torlinie
    constexpr float PEN_HALF_W = 40.0f;             // Strafraum 80 cm breit
    constexpr float PEN_DEPTH = 25.0f;              // ... und 25 cm tief
    constexpr float ROBOT_R = 11.0f;                // Roboterradius (max. 22 cm Durchmesser)
    constexpr float NEUTRAL_Y_CM = 45.0f;           // neutrale Punkte: so weit vor der Torlinie, auf Hoehe der Strafraumseiten

    // ---- Linie 1: weiche Grenze ueber die Position --------------------------
    constexpr float SOFT_MARGIN = 10.0f;    // Robotermitte bleibt so weit innerhalb der Linie
    constexpr float PEN_KEEPOUT = 12.0f;    // Abstand Robotermitte -> Strafraumlinie (>= Radius: nie drin)
    constexpr float GUARD_KV = 4.0f;        // erlaubter Speed zur Grenze hin [% je cm Restabstand]
    constexpr float GUARD_PUSH_MIN = 10.0f; // Mindest-Speed zurueck, wenn die Grenze ueberschritten ist
    constexpr float GUARD_PUSH_MAX = 45.0f;

    constexpr float X_MIN = LINE_CM + SOFT_MARGIN;
    constexpr float X_MAX = FIELD_W - LINE_CM - SOFT_MARGIN;
    constexpr float Y_MIN = LINE_CM + SOFT_MARGIN;
    constexpr float Y_MAX = FIELD_H - LINE_CM - SOFT_MARGIN;
    constexpr float PEN_X_HALF = PEN_HALF_W + PEN_KEEPOUT;                         // halbe Breite der Sperrzone
    constexpr float PEN_Y_OWN = OWN_GOAL_Y + PEN_DEPTH + PEN_KEEPOUT;              // darunter (vor dem eigenen Tor) gesperrt
    constexpr float PEN_LINE_OPP_Y = OPP_GOAL_Y - PEN_DEPTH;                       // vordere Linie des gegnerischen Strafraums
    constexpr float PEN_Y_OPP = PEN_LINE_OPP_Y - PEN_KEEPOUT;                      // darueber gesperrt

    // ---- [ADV 1] Ball aus dem gegnerischen Strafraum holen ------------------
    // Verboten ist nur "komplett drin" (Robotermitte mehr als ROBOT_R hinter der Linie). Liegt der
    // Ball im Strafraum, darf die Robotermitte so weit ueber die Strafraumlinie (0 = nie).
    // Die Linie wird dort nur ueber die Position gehalten, das Sensor-Backup ist an dieser Linie aus.
    constexpr float PEN_ENTER_OPP_CM = 6.0f;
    constexpr float FISH_ZONE_CM = 3.0f;     // Ball so weit vor / neben dem Strafraum zaehlt schon als "drin"
    constexpr float FISH_SPEED = 28.0f;      // [%] Hoechsttempo am / im Strafraum (Pushing-Regel)
    constexpr uint32_t FISH_HOLD_MS = 500;   // so lange nach dem letzten "Ball im Strafraum" bleibt die Freigabe
    constexpr float FISH_ABORT_CM = 2.5f;    // Robotermitte so viel tiefer als erlaubt ...
    constexpr uint32_t FISH_ABORT_MS = 150;  // ... fuer diese Zeit -> abbrechen (ein Gegner schiebt)
    constexpr uint32_t FISH_LOCK_MS = 3000;  // ... und so lange nicht wieder hinein

    // ---- Linie 2: Backup ueber die Liniensensoren (LineDetector) ------------
    constexpr float LINE_ANGLE_SIGN = -1.0f;    // giveLineAngle() zaehlt im Uhrzeigersinn (Coding_Rules.md)
    constexpr float LINE_ANGLE_OFFSET_DEG = 0.0f;
    constexpr uint32_t LINE_CLEAR_MS = 180;     // so lange nach dem letzten Weiss weiter wegfahren
    constexpr float LINE_ESCAPE_SPEED = 50.0f;  // [%]
    constexpr float LINE_POS_CHECK_CM = 25.0f;  // Position naeher als das an einer Linie -> Fluchtrichtung gegen die Position pruefen

    // ---- Ball (IR-Ring) ----------------------------------------------------
    constexpr float IR_ANGLE_SIGN = 1.0f;        // +1: IR-Winkel positiv = links (wie Fahrtrichtung), -1 = gespiegelt
    constexpr float IR_ANGLE_OFFSET_DEG = 0.0f;  // IR-Winkel, wenn der Ball genau vorne liegt
    constexpr float IR_RAW_MIN = 25.0f;          // Rohdistanz darunter = kein Ball (wie systemlib::readIR)
    constexpr float IR_DIST_TO_CM = 0.1f;        // giveBallDistance() [mm] -> cm
    constexpr uint32_t BALL_MEMORY_MS = 400;     // so lange gilt der Ball nach dem letzten Sehen als bekannt
    constexpr float BALL_FILTER_TAU_S = 0.05f;   // Glaettung der Ballposition
    constexpr float BALL_VEL_TAU_S = 0.15f;      // Glaettung der Geschwindigkeitsschaetzung
    constexpr float BALL_VEL_MAX = 400.0f;       // [cm/s] Begrenzung gegen Ausreisser
    constexpr float BALL_STILL_DEG = 12.0f;      // "Ball liegt": Richtung aendert sich weniger als das ...
    constexpr float BALL_STILL_REL = 0.25f;      // ... und die Distanz weniger als dieser Anteil (mind. 10 cm)

    constexpr float HAS_BALL_ANGLE_DEG = 14.0f;  // Ball in der Fangzone: |Winkel| kleiner ...
    constexpr float HAS_BALL_DIST_CM = 13.5f;    // ... und Abstand Robotermitte -> Ball kleiner
    constexpr uint32_t HAS_BALL_ON_MS = 30;
    constexpr uint32_t HAS_BALL_OFF_MS = 150;
    constexpr bool USE_LIGHT_BARRIER = false;    // Lichtschranke zusaetzlich auswerten (erst Schwelle messen!)
    constexpr int LIGHT_BARRIER_THRESHOLD = 500; // analogRead(LIGHT_BARRIER)
    constexpr bool LIGHT_BARRIER_BALL_IS_LOW = true;

    // ---- Kicker / Dribbler -------------------------------------------------
    constexpr uint32_t KICK_PULSE_MS = 30;       // Einschaltdauer der Spule beim Torschuss
    constexpr uint32_t CROSS_PULSE_MS = 12;      // ... bei der Flanke (kurzer Pass: schwaecher)
    constexpr uint32_t KICK_COOLDOWN_MS = 1200;  // Nachladen
    constexpr int8_t DRIBBLER_SPEED = 60;        // [%], Vorzeichen = Drehrichtung
    constexpr float DRIBBLER_ON_DIST_CM = 35.0f; // Dribbler laeuft, wenn der Ball naeher ist

    // ---- Fahren ------------------------------------------------------------
    constexpr uint8_t SPEED_PATH_FAST = 70; // Pathfinding, Ziel weiter als PATH_FAST_CM
    constexpr uint8_t SPEED_PATH_MID = 50;
    constexpr uint8_t SPEED_PATH_SLOW = 35; // Ziel naeher als PATH_SLOW_CM
    constexpr float PATH_FAST_CM = 60.0f;
    constexpr float PATH_SLOW_CM = 25.0f;
    constexpr float PATH_BALL_ENTER_CM = 32.0f; // Ball naeher als das am Roboter: ohne A* direkt am Ball vorbeifahren
    constexpr float PATH_BALL_EXIT_CM = 40.0f;
    constexpr float PATH_TARGET_HYST_CM = 6.0f; // Ziel wird erst ab dieser Aenderung neu gesetzt (sonst plant A* dauernd neu)
    constexpr uint32_t PATH_TARGET_HOLD_MS = 250;

    constexpr float NEAR_ENTER_CM = 38.0f;   // Ball naeher: Pathfinding -> direktes Umkreisen
    constexpr float NEAR_EXIT_CM = 50.0f;
    constexpr float STAGE_DIST_CM = 22.0f;   // Pathfinding-Ziel: so weit hinter dem Ball
    constexpr float ORBIT_RADIUS_CM = 24.0f; // Abstand beim Umkreisen
    constexpr float ORBIT_GAIN = 2.5f;       // Versatzwinkel je Grad Fehler
    constexpr float ORBIT_BLOCKED_FRAC = 0.4f;    // weiche Grenze laesst weniger als diesen Anteil vom Speed uebrig ...
    constexpr uint32_t ORBIT_BLOCKED_MS = 350;    // ... fuer diese Zeit -> andersherum um den Ball
    constexpr uint32_t ORBIT_FLIP_MS = 3000;      // so lange bleibt die getauschte Seite
    constexpr uint32_t LURK_WAIT_MS = 300;        // [ADV 7] Ball so lange aus keiner Richtung erreichbar -> lauern
    constexpr float LURK_DIST_CM = 18.0f;         // ... mit diesem Abstand Robotermitte -> Ball (nicht anstossen)
    constexpr float SPEED_ORBIT = 45.0f;
    constexpr float SPEED_ORBIT_FAR = 60.0f; // ohne Position, Ball weit weg
    constexpr float SPEED_CAPTURE = TACTIC_USE_DRIBBLER ? 30.0f : 40.0f; // letztes Stueck auf den Ball
    constexpr float CAPTURE_CONE_DEG = 25.0f;
    constexpr float CAPTURE_DIST_CM = 11.6f; // Robotermitte -> Ballmitte, wenn der Ball in der Fangzone liegt
    constexpr float APPROACH_MAX_DEG = TACTIC_USE_DRIBBLER ? 120.0f : 45.0f; // so weit darf die Anfahrrichtung von "Richtung Tor" abweichen
    constexpr float APPROACH_PREF_MAX_DEG = TACTIC_USE_DRIBBLER ? 50.0f : 35.0f;
    // [ADV 5] Abfangen: Vorhalt = Zeit, die der Roboter bis zum Ball braucht (Abstand / Tempo)
    constexpr float LEAD_ROBOT_CMS = 100.0f;   // angenommenes Anfahrtempo [cm/s]
    constexpr float LEAD_MAX_S = 0.7f;         // hoechstens so weit vorausrechnen
    constexpr float LEAD_MIN_BALL_CMS = 25.0f; // langsamer als das: Ball gilt als liegend, kein Vorhalt
    constexpr float TURN_RATE_DPS = 360.0f;  // Drehrate ohne Ball

    // ---- Angriff -----------------------------------------------------------
    constexpr float SPEED_ATTACK = TACTIC_USE_DRIBBLER ? 55.0f : 50.0f;
    constexpr float AIM_MAX_DEG = TACTIC_USE_DRIBBLER ? 60.0f : 45.0f;    // max. Verdrehung zum Tor
    constexpr float AIM_RATE_DPS = TACTIC_USE_DRIBBLER ? 220.0f : 120.0f; // Drehrate mit Ball
    constexpr float BALL_KEEP_GAIN = 1.2f;       // ohne Dribbler: dem Ball seitlich nachsteuern
    constexpr float KICK_RANGE_CM = TACTIC_USE_DRIBBLER ? 75.0f : 110.0f; // Schuss erst naeher als das an der Torlinie
    constexpr float KICK_GOAL_MARGIN_CM = 9.0f;  // Abstand des Schusses zum Pfosten
    constexpr float KICK_HEADING_TOL_DEG = 8.0f;
    constexpr uint32_t BLIND_KICK_MS = 600;      // ohne Position: nach dieser Zeit mit Ball geradeaus schiessen
    constexpr float AIM_CORNER_CM = 17.0f;       // Weg MITTE: Zielpunkt so weit neben der Tormitte
    constexpr float AIM_CENTER_BAND_CM = 12.0f;  // Ball naeher als das an der Feldmitte: Ecke bleibt wie gewaehlt

    constexpr float SPOT_CENTER_Y = PEN_Y_OPP - 2.0f;                         // Schusspunkt MITTE: direkt vor dem Strafraum
    // Schusspunkt LINKS/RECHTS. [ADV 8] Weiter aussen als in der Skizze: von dort geht der Schuss an
    // einem Torwart vorbei, der nur die Torbreite abdeckt. Ohne Dribbler etwas tiefer, damit der Ball
    // beim Schieben schon in Schussrichtung laeuft.
    constexpr float SPOT_SIDE_X_CM = TACTIC_USE_DRIBBLER ? 58.0f : 50.0f;     // so weit neben der Tormitte
    constexpr float SPOT_SIDE_Y = PEN_Y_OPP - (TACTIC_USE_DRIBBLER ? 4.0f : 18.0f);
    constexpr float SIDE_AIM_X_CM = TACTIC_USE_DRIBBLER ? 8.0f : 8.0f;        // Schuss so weit hinter die Tormitte (lange Ecke)
    constexpr float SPOT_FLANK_X_CM = 4.0f;                                   // FLANKE: so weit innerhalb der weichen Grenze
    constexpr float SPOT_FLANK_Y = Y_MAX - 12.0f;
    constexpr float CROSS_AIM_X_CM = 25.0f;                                   // Flanke zielt vor die Strafraumecke
    constexpr float CROSS_TURN_CM = 25.0f;                                    // naeher als das am Flankenpunkt: zur Flanke drehen
    constexpr float SPOT_TOL_CM = 6.0f;

    // ---- [ADV 2] Querlauf: vor dem Strafraum quer laufen und aus der Bewegung schiessen ----
    // Ein Torwart, der dem Ball seitlich folgt, haengt beim Querlauf hinterher -> die Ecke in
    // Laufrichtung ist offen. Nur mit Dribbler (der Ball muss seitlich mitgehen).
    constexpr float SWEEP_Y = PEN_LINE_OPP_Y - 40.0f;  // Abstand zum Strafraum: Platz fuer einen Torwart davor
    constexpr float SWEEP_X_CM = 42.0f;                // Start / Ende so weit neben der Tormitte
    constexpr float SWEEP_AIM_X_CM = 19.0f;            // Zielpunkt: Ecke in Laufrichtung
    constexpr float SWEEP_MIN_CM = 22.0f;              // erst nach dieser Strecke schiessen
    constexpr float SWEEP_KICK_X_CM = 10.0f;           // geplanter Schusspunkt: so weit VOR der Tormitte
    constexpr float SPEED_SWEEP = 80.0f;               // [%]
    constexpr float ROUTE_SWEEP_BIAS_CM = 40.0f;        // Querlauf zaehlt so viel weiter als ein direkter Weg

    // ---- [ADV 3] Schuss aus der Bewegung: Eigengeschwindigkeit des Roboters mitrechnen ----
    constexpr float KICK_BALL_CMS = 220.0f;   // Ballgeschwindigkeit nach dem Schuss [cm/s] -- am Roboter messen!
    constexpr float ROBOT_CMS_PER_PCT = 1.5f; // Fahrtempo je Prozent Speed [cm/s] -- am Roboter messen!
    constexpr float ROBOT_VEL_TAU_S = 0.08f;  // Glaettung der Robotergeschwindigkeit (aus der Position)
    constexpr float ROBOT_VEL_MAX = 250.0f;   // [cm/s] Begrenzung gegen Positionsspruenge

    // ---- [ADV 4] Ball zu lange am Roboter (alle Wege zu): Befreiungsschuss nach vorne ----
    constexpr uint32_t HOLD_MAX_MS = 5000;
    constexpr float RELEASE_MAX_DEG = 70.0f;  // nur schiessen, wenn der Roboter hoechstens so weit vom Gegnertor weg schaut

    // ---- [ADV 6] Nachsetzen: nach dem eigenen Schuss vor dem Strafraum auf den Abpraller warten ----
    constexpr uint32_t REBOUND_WAIT_MS = 2500;
    constexpr float REBOUND_Y = PEN_Y_OPP - 18.0f;

    // ---- [ADV 10] Wandschuss: ueber die Seitenwand ins Tor --------------------------------
    constexpr bool WALL_SHOT_ENABLED = true;
    constexpr float BALL_R = 2.1f;                 // Ballradius (42 mm Ball)
    // Anteil der Geschwindigkeit SENKRECHT zur Wand, der nach dem Abprall uebrig bleibt (1 = Spiegel).
    // Die Geschwindigkeit entlang der Wand bleibt. Wert aus der Simulation -- am Feld messen!
    constexpr float WALL_RESTITUTION = 0.5f;
    constexpr float WALL_GOAL_X_CM = 0.0f;         // Zielpunkt im Tor: so weit von der Tormitte zur Wand hin
    constexpr float WALL_GOAL_MARGIN_CM = 12.0f;   // der berechnete Schuss muss so weit innerhalb der Pfosten landen
    constexpr float WALL_HIT_Y_MAX = OPP_GOAL_Y - 14.0f; // die Wand muss tiefer getroffen werden (sonst Ecke / Torwand)
    constexpr float WALL_HEADING_TOL_DEG = 3.0f;   // Wandschuss ist empfindlich: engere Toleranz als beim direkten Schuss
    constexpr float WALL_AIM_MAX_DEG = 85.0f;      // so weit darf der Roboter dafuer zur Seite schauen
    constexpr uint32_t WALL_TRY_MS = 1200;         // so lange nach der Ballaufnahme / am Schusspunkt wird es versucht
    constexpr float WALL_PUSH_SPEED = 25.0f;       // ohne Dribbler: dabei langsam weiterschieben
    // Ball in diesem Bereich -> schon so anfahren, dass der Roboter danach zur Wand schaut
    constexpr float WALL_ZONE_Y_MIN = 120.0f;
    constexpr float WALL_ZONE_Y_MAX = 195.0f;
    constexpr float WALL_ZONE_X_MIN_CM = 15.0f;    // Ball mindestens so weit neben der Laengsachse (naehere Wand)
    constexpr uint32_t WALL_AFTER_BLOCK_MS = 30000; // so lange nach einem geblockten direkten Schuss wird die Wand bevorzugt
    constexpr bool WALL_ALWAYS = false;            // true: im Bereich immer ueber die Wand (auch ohne geblockten Schuss)
    // Mit Dribbler zusaetzlich als Schussweg (Ball schon am Roboter): Schusspunkt und Kosten
    constexpr float WALL_SPOT_X_CM = 38.0f;
    constexpr float WALL_SPOT_Y = 160.0f;
    constexpr float ROUTE_WALL_BIAS_CM = 30.0f;
    constexpr float ROUTE_FLANK_BIAS_CM = 70.0f;    // Flanke nur, wenn die anderen Wege deutlich weiter / blockiert sind
    constexpr float ROUTE_FAIL_COST_CM = 300.0f;    // blockierter Weg zaehlt so viel weiter ...
    constexpr uint32_t ROUTE_FAIL_MEMORY_MS = 4000; // ... fuer diese Zeit
    constexpr uint32_t SHOT_REBOUND_MS = 1500;      // Ball so kurz nach dem Schuss wieder da -> Schuss wurde geblockt

    constexpr uint32_t STUCK_WINDOW_MS = 600; // Ball am Roboter, aber in dieser Zeit ...
    constexpr float STUCK_MOVE_CM = 4.0f;     // ... weniger als so weit gekommen -> blockiert
    constexpr uint32_t EVADE_MS = 450;        // so lange seitlich ausweichen, bevor der neue Weg gefahren wird
    constexpr float SPEED_EVADE = 55.0f;

    // ---- Startpositionen (Homing, Ball unbekannt) ---------------------------
    constexpr bool HOMING_ENABLED = true;
    constexpr float HOME_ATT_X = GOAL_X;
    constexpr float HOME_ATT_Y = FIELD_H * 0.5f - 30.0f - ROBOT_R - 4.0f; // hinter dem Mittelkreis (30 cm Abstand zum Anstosspunkt)
    constexpr float SEARCH_ATT_Y = FIELD_H * 0.5f - 12.0f;                // im Spiel ohne Ball: nahe der Feldmitte
    constexpr float HOME_TOL_CM = 3.0f;

    // ---- Rollen ------------------------------------------------------------
    constexpr int DEFENDER_ROBO_ID = LOW;      // Roboter mit diesem Pegel am ROBO_ID-Pin ist Verteidiger
    constexpr uint8_t ROLE_SWAP_SWITCH = 0;    // SwitchBoard SW1 (Index 0) tauscht die Grundrolle
    constexpr uint8_t CONFIG_BUTTON = 0;       // SwitchBoard BTN1 (Index 0): im Stand Linie neu einmessen
    constexpr float ROLE_MATE_HYST_CM = 15.0f; // mit Partnerposition: so viel naeher am Ball -> Angreifer

    // ---- Verteidiger -------------------------------------------------------
    constexpr float DEF_Y = PEN_Y_OWN + 1.0f;  // Linie des Verteidigers: knapp vor dem Strafraum
    constexpr float DEF_X_RANGE = 27.0f;       // so weit von der Tormitte nach links/rechts
    constexpr float DEF_KP = 6.0f;             // [% je cm] Abweichung -> Speed
    constexpr float SPEED_DEF = 90.0f;
    constexpr float DEF_PREDICT_VY = -40.0f;   // Ball kommt schneller als das aufs Tor zu -> Schnittpunkt vorausberechnen ...
    constexpr float DEF_PREDICT_MAX_S = 1.0f;  // ... wenn er in weniger als dieser Zeit da ist ...
    constexpr float DEF_PREDICT_DIST_CM = 110.0f; // ... und naeher als das (weiter weg ist die IR-Distanz zu ungenau)

    constexpr float OUT_DIST_CM = 55.0f;       // Rauskommen: Ball naeher als das ...
    constexpr float OUT_MAX_Y = 110.0f;        // ... liegt tiefer als das ...
    constexpr uint32_t OUT_WAIT_MS = 450;      // ... und liegt so lange still
    constexpr float LOP_SPOT_TOL_CM = 14.0f;   // Ball naeher als das an einem neutralen Punkt ...
    constexpr uint32_t LOP_WAIT_MS = 800;      // ... und liegt so lange still
    constexpr uint32_t ALONE_WAIT_MS = 4000;   // Ball liegt irgendwo so lange still: Angreifer fehlt
    constexpr float OUT_END_Y = 135.0f;        // ohne Ball zurueck, wenn Roboter oder Ball weiter vorne sind
    constexpr uint32_t OUT_MAX_MS = 5000;      // ... oder nach dieser Zeit ohne Ball
    constexpr uint32_t ALONE_MAX_MS = 12000;   // dasselbe, wenn der Angreifer fehlt (Weg kann ueber das ganze Feld gehen)
    constexpr uint32_t OUT_LOST_MS = 600;      // Ball so lange weg -> gilt als verloren

    // ---- Angreifer uebernimmt die Linie (Rollentausch) -----------------------
    constexpr float COVER_BALL_Y = 85.0f;      // Ball tiefer als das ...
    constexpr float COVER_BALL_X_CM = 60.0f;   // ... und naeher als das an der Laengsachse ...
    constexpr float COVER_AHEAD_CM = 15.0f;    // ... Angreifer steht so weit VOR dem Ball ...
    constexpr float COVER_DIST_CM = 50.0f;     // ... und weiter weg als das
    constexpr uint32_t COVER_WAIT_MS = 300;
    constexpr uint32_t COVER_MAX_MS = 6000;    // spaetestens dann wieder Angreifer
    constexpr uint32_t COVER_END_MS = 600;     // Ball so lange in der gegnerischen Haelfte -> wieder Angreifer
}

/* ============================================================================
 *  Hilfsfunktionen
 * ========================================================================== */
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }
static inline float wrap180(float a) { return Util.AMap(a); }
/// Richtung [Grad] des Vektors (dx, dy): 0 = +Y, positiv = links
static inline float dirOf(float dx, float dy) { return atan2f(-dx, dy) * RAD_TO_DEG; }
static inline float dirX(float deg) { return -sinf(deg * DEG_TO_RAD); }
static inline float dirY(float deg) { return cosf(deg * DEG_TO_RAD); }
static inline float dist2(float dx, float dy) { return sqrtf(dx * dx + dy * dy); }

/* ============================================================================
 *  Weltmodell: alles, was die Taktik pro Zyklus wissen muss
 * ========================================================================== */
struct World
{
    uint32_t nowMs = 0;
    float dt = 0.001f; // Zykluszeit [s]

    float px = 0, py = 0; // Roboterposition [cm]
    float vx = 0, vy = 0; // Robotergeschwindigkeit im Feld [cm/s], aus der Position geschaetzt
    bool posOk = false;
    float heading = 0; // [Grad]

    bool ballSeen = false;  // in diesem Zyklus gesehen
    bool ballKnown = false; // innerhalb BALL_MEMORY_MS gesehen
    float ballRel = 0;      // Ballwinkel relativ zum Roboter
    float ballField = 0;    // Ballrichtung im Feld
    float ballDist = 999;   // Robotermitte -> Ball [cm]
    uint32_t ballSeenMs = 0;
    uint32_t ballStillMs = 0; // so lange liegt der Ball schon (aus Sicht des Roboters) still

    float bx = 0, by = 0;   // Ballposition im Feld (geglaettet)
    float bvx = 0, bvy = 0; // Ballgeschwindigkeit im Feld [cm/s]
    bool ballPosOk = false;
    uint32_t ballPosMs = 0;

    bool hasBall = false;
    uint32_t hasBallSinceMs = 0;
    uint32_t hasBallLastMs = 0;
    uint32_t hasRawChangeMs = 0;
    bool hasRaw = false;
};
static World W;

/// Partnerroboter. Solange es keine Funkverbindung gibt (commlib / giveOtherRobotData() ist
/// noch TODO), ist er unbekannt und die Rollen werden geschaetzt.
struct Mate
{
    bool known = false;
    float x = 0, y = 0;
};
static Mate M;

static void mateUpdate()
{
    // TODO commlib: M.x / M.y aus den Partnerdaten fuellen und M.known = true setzen.
    M.known = false;
}

static void worldUpdate()
{
    static uint32_t lastUs = 0;
    const uint32_t nowUs = micros();
    W.dt = (lastUs == 0) ? 0.001f : clampf((uint32_t)(nowUs - lastUs) * 1e-6f, 0.0002f, 0.05f);
    lastUs = nowUs;
    W.nowMs = millis();

    W.px = sys.Position.X;
    W.py = sys.Position.Y;
    const bool posWasOk = W.posOk;
    W.posOk = (W.px >= 0.0f && W.py >= 0.0f && isfinite(W.px) && isfinite(W.py));
    {
        // [ADV 3] Robotergeschwindigkeit: Ableitung einer geglaetteten Position
        static float fx = 0, fy = 0;
        if (W.posOk && posWasOk)
        {
            const float a = W.dt / (cfg::ROBOT_VEL_TAU_S + W.dt);
            const float ox = fx, oy = fy;
            fx += (W.px - fx) * a;
            fy += (W.py - fy) * a;
            W.vx += (clampf((fx - ox) / W.dt, -cfg::ROBOT_VEL_MAX, cfg::ROBOT_VEL_MAX) - W.vx) * a;
            W.vy += (clampf((fy - oy) / W.dt, -cfg::ROBOT_VEL_MAX, cfg::ROBOT_VEL_MAX) - W.vy) * a;
        }
        else
        {
            fx = W.px;
            fy = W.py;
            W.vx = W.vy = 0.0f;
        }
    }
    const float h = sys.giveOrbitDir();
    if (isfinite(h))
        W.heading = h;

    // ---- Ball ----------------------------------------------------------------
    // Sichtbarkeit ueber die ROHdistanz: giveBallDistance() ist auch bei sehr nahem Ball 0.
    W.ballSeen = sys.giveRawBallDistance() > cfg::IR_RAW_MIN;
    if (W.ballSeen)
    {
        W.ballRel = wrap180(cfg::IR_ANGLE_SIGN * sys.giveRawBallAngle() - cfg::IR_ANGLE_OFFSET_DEG);
        W.ballDist = clampf(sys.giveBallDistance() * cfg::IR_DIST_TO_CM, 4.0f, 320.0f);
        W.ballSeenMs = W.nowMs;
    }
    W.ballKnown = W.ballSeenMs != 0 && (uint32_t)(W.nowMs - W.ballSeenMs) <= cfg::BALL_MEMORY_MS;
    W.ballField = wrap180(W.ballRel + W.heading);

    if (W.ballSeen && W.posOk)
    {
        const float rx = clampf(W.px + dirX(W.ballField) * W.ballDist, 2.0f, cfg::FIELD_W - 2.0f);
        const float ry = clampf(W.py + dirY(W.ballField) * W.ballDist, 2.0f, cfg::FIELD_H - 2.0f);
        if (!W.ballPosOk || (uint32_t)(W.nowMs - W.ballPosMs) > 300)
        {
            W.bx = rx;
            W.by = ry;
            W.bvx = W.bvy = 0.0f;
        }
        else
        {
            const float a = W.dt / (cfg::BALL_FILTER_TAU_S + W.dt);
            const float ox = W.bx, oy = W.by;
            W.bx += (rx - W.bx) * a;
            W.by += (ry - W.by) * a;
            // Geschwindigkeit = Ableitung der geglaetteten Position, nochmal geglaettet
            const float av = W.dt / (cfg::BALL_VEL_TAU_S + W.dt);
            W.bvx += (clampf((W.bx - ox) / W.dt, -cfg::BALL_VEL_MAX, cfg::BALL_VEL_MAX) - W.bvx) * av;
            W.bvy += (clampf((W.by - oy) / W.dt, -cfg::BALL_VEL_MAX, cfg::BALL_VEL_MAX) - W.bvy) * av;
        }
        W.ballPosOk = true;
        W.ballPosMs = W.nowMs;
    }
    else if (!W.ballKnown || !W.posOk)
    {
        W.ballPosOk = false;
        W.bvx = W.bvy = 0.0f;
    }

    // ---- Liegt der Ball? Richtung und Distanz gegen einen gemerkten Wert pruefen --------
    // (nicht ueber die Geschwindigkeit: die IR-Distanz rauscht bei weitem Ball zu stark)
    static float stillDir = 0, stillDist = 0;
    static uint32_t stillSinceMs = 0;
    if (!W.ballSeen || fabsf(wrap180(W.ballField - stillDir)) > cfg::BALL_STILL_DEG ||
        fabsf(W.ballDist - stillDist) > fmaxf(10.0f, stillDist * cfg::BALL_STILL_REL))
    {
        stillDir = W.ballField;
        stillDist = W.ballDist;
        stillSinceMs = W.nowMs;
    }
    W.ballStillMs = W.nowMs - stillSinceMs;

    // ---- Ball in der Fangzone? (entprellt) ------------------------------------
    bool raw = W.ballSeen && fabsf(W.ballRel) < cfg::HAS_BALL_ANGLE_DEG && W.ballDist < cfg::HAS_BALL_DIST_CM;
    if (cfg::USE_LIGHT_BARRIER)
    {
        const bool low = analogRead(LIGHT_BARRIER) < cfg::LIGHT_BARRIER_THRESHOLD;
        raw = raw || (low == cfg::LIGHT_BARRIER_BALL_IS_LOW);
    }
    if (raw != W.hasRaw)
    {
        W.hasRaw = raw;
        W.hasRawChangeMs = W.nowMs;
    }
    const uint32_t stable = W.nowMs - W.hasRawChangeMs;
    if (!W.hasBall && raw && stable >= cfg::HAS_BALL_ON_MS)
    {
        W.hasBall = true;
        W.hasBallSinceMs = W.nowMs;
    }
    else if (W.hasBall && !raw && stable >= cfg::HAS_BALL_OFF_MS)
    {
        W.hasBall = false;
    }
    if (W.hasBall)
        W.hasBallLastMs = W.nowMs;
}

/* ============================================================================
 *  Kicker und Dribbler
 * ========================================================================== */
static uint32_t kickStartMs = 0;
static uint32_t kickPulseMs = cfg::KICK_PULSE_MS;
static bool kickActive = false;

/// Jeden Zyklus aufrufen (auch im Stopp): schaltet die Spule sicher wieder ab.
static void kickerUpdate()
{
    if (kickActive && (uint32_t)(millis() - kickStartMs) >= kickPulseMs)
    {
        digitalWrite(KICKER_PORT, LOW);
        kickActive = false;
    }
}

static bool kickReady() { return !kickActive && (kickStartMs == 0 || (uint32_t)(millis() - kickStartMs) >= cfg::KICK_COOLDOWN_MS); }

/// Schuss ausloesen. pulseMs = Einschaltdauer der Spule (kuerzer = schwaecher).
static bool kick(uint32_t pulseMs = cfg::KICK_PULSE_MS)
{
    if (!kickReady())
        return false;
    kickStartMs = millis() | 1u;
    kickPulseMs = pulseMs;
    kickActive = true;
    digitalWrite(KICKER_PORT, HIGH);
    return true;
}

static void setDribbler(bool on)
{
#if TACTIC_USE_DRIBBLER
    sys.setMotorData((uint8_t)MotorDR_ID, (int8_t)(on ? cfg::DRIBBLER_SPEED : 0), on, !on);
#else
    (void)on;
    sys.setMotorData((uint8_t)MotorDR_ID, (int8_t)0, false, true);
#endif
}

/* ============================================================================
 *  Linie 1: weiche Grenze ueber die Position
 *  Zielpunkte werden in den erlaubten Bereich gezogen, und jede direkte Fahrt wird so
 *  gebremst, dass die Robotermitte SOFT_MARGIN vor der Linie zum Stehen kommt.
 * ========================================================================== */

// [ADV 1] Sperrzone vor dem gegnerischen Tor. Normal: PEN_KEEPOUT vor der Strafraumlinie.
// Liegt der Ball im Strafraum (fishing), rueckt sie um PEN_ENTER_OPP_CM hinter die Linie.
static bool fishing = false;
static float oppYLim = cfg::PEN_Y_OPP;   // Robotermitte darf nicht darueber ...
static float oppXHalf = cfg::PEN_X_HALF; // ... solange sie naeher als das an der Laengsachse ist

static void setFishing(bool on)
{
    fishing = on && cfg::PEN_ENTER_OPP_CM > 0.0f;
    oppYLim = fishing ? cfg::PEN_LINE_OPP_Y + cfg::PEN_ENTER_OPP_CM : cfg::PEN_Y_OPP;
    oppXHalf = fishing ? cfg::PEN_HALF_W - cfg::PEN_ENTER_OPP_CM : cfg::PEN_X_HALF;
}

/// Zielpunkt in den erlaubten Bereich ziehen (innerhalb der Linie, ausserhalb der Strafraeume).
static void clampToSafe(float &x, float &y)
{
    x = clampf(x, cfg::X_MIN, cfg::X_MAX);
    y = clampf(y, cfg::Y_MIN, cfg::Y_MAX);

    const float ax = fabsf(x - cfg::GOAL_X);
    if (y < cfg::PEN_Y_OWN && ax < cfg::PEN_X_HALF)
    {
        if (cfg::PEN_Y_OWN - y <= cfg::PEN_X_HALF - ax)
            y = cfg::PEN_Y_OWN;
        else
            x = cfg::GOAL_X + signf(x - cfg::GOAL_X) * cfg::PEN_X_HALF;
    }
    else if (y > oppYLim && ax < oppXHalf)
    {
        if (y - oppYLim <= oppXHalf - ax)
            y = oppYLim;
        else
            x = cfg::GOAL_X + signf(x - cfg::GOAL_X) * oppXHalf;
    }
}

static bool inSafeZone(float x, float y, float tol = 0.5f)
{
    float cx = x, cy = y;
    clampToSafe(cx, cy);
    return fabsf(cx - x) <= tol && fabsf(cy - y) <= tol;
}

/// Geschwindigkeitsanteil zur Grenze hin begrenzen. d = Restabstand zur Grenze (negativ = schon drueber).
/// vOut = Anteil zur Grenze hin (positiv = nach aussen). Rueckgabe: neuer Anteil.
static float guardAxis(float vOut, float d)
{
    if (d <= 0.0f)
        return -clampf(cfg::GUARD_PUSH_MIN - d * cfg::GUARD_KV, cfg::GUARD_PUSH_MIN, cfg::GUARD_PUSH_MAX); // zurueck ins Feld
    const float lim = d * cfg::GUARD_KV;
    return vOut > lim ? lim : vOut;
}

/// Feld-Geschwindigkeit (vx, vy) [%] so begrenzen, dass die Robotermitte im erlaubten Bereich bleibt.
static void fieldGuard(float &vx, float &vy)
{
    if (!W.posOk)
        return;

    // Aussenlinien
    vx = -guardAxis(-vx, W.px - cfg::X_MIN);
    vx = guardAxis(vx, cfg::X_MAX - W.px);
    vy = -guardAxis(-vy, W.py - cfg::Y_MIN);
    vy = guardAxis(vy, cfg::Y_MAX - W.py);

    // Strafraeume: own = Sperrzone unterhalb PEN_Y_OWN, opp = oberhalb oppYLim
    const float sgn = signf(W.px - cfg::GOAL_X);
    for (uint8_t k = 0; k < 2; k++)
    {
        const bool own = (k == 0);
        const float side = (own ? cfg::PEN_X_HALF : oppXHalf) - fabsf(W.px - cfg::GOAL_X); // > 0: in der Breite der Sperrzone
        const float depth = own ? (cfg::PEN_Y_OWN - W.py) : (W.py - oppYLim);               // > 0: in der Tiefe der Sperrzone
        const float ys = own ? -1.0f : 1.0f;                                        // Richtung in die Zone hinein
        if (side > 0.0f && depth > 0.0f)
        {
            // schon in der Sperrzone: auf dem kuerzesten Weg hinaus
            if (depth <= side)
                vy = ys * guardAxis(ys * vy, -depth);
            else
                vx = -sgn * guardAxis(-sgn * vx, -side);
        }
        else if (side > 0.0f)
        {
            vy = ys * guardAxis(ys * vy, -depth); // vor der Zone: nicht hineinfahren
        }
        else if (depth > 0.0f)
        {
            vx = -sgn * guardAxis(-sgn * vx, -side); // neben der Zone: nicht seitlich hinein
        }
    }
}

/// Richtung weg von der naechsten weissen Linie und Abstand dorthin (nur mit gueltiger Position).
static float nearestLine(float &inwardDir)
{
    float best = W.px - cfg::LINE_CM;
    inwardDir = -90.0f; // linke Linie -> nach rechts (+X)
    float d = (cfg::FIELD_W - cfg::LINE_CM) - W.px;
    if (d < best) { best = d; inwardDir = 90.0f; }
    d = W.py - cfg::LINE_CM;
    if (d < best) { best = d; inwardDir = 0.0f; }
    d = (cfg::FIELD_H - cfg::LINE_CM) - W.py;
    if (d < best) { best = d; inwardDir = 180.0f; }

    // Strafraumlinien (Rechteck, Eckenradius vernachlaessigt)
    const float ox = fabsf(W.px - cfg::GOAL_X) - cfg::PEN_HALF_W; // > 0: seitlich neben dem Strafraum
    for (uint8_t k = 0; k < 2; k++)
    {
        const bool own = (k == 0);
        const float oy = own ? (W.py - (cfg::OWN_GOAL_Y + cfg::PEN_DEPTH)) : ((cfg::OPP_GOAL_Y - cfg::PEN_DEPTH) - W.py); // > 0: vor dem Strafraum
        float dist, dir;
        if (ox <= 0.0f && oy <= 0.0f) // im Strafraum
        {
            if (-oy < -ox) { dist = -oy; dir = own ? 0.0f : 180.0f; }
            else { dist = -ox; dir = (W.px > cfg::GOAL_X) ? -90.0f : 90.0f; }
        }
        else if (ox <= 0.0f) { dist = oy; dir = own ? 0.0f : 180.0f; }
        else if (oy <= 0.0f) { dist = ox; dir = (W.px > cfg::GOAL_X) ? -90.0f : 90.0f; }
        else
        {
            dist = dist2(ox, oy);
            dir = dirOf((W.px > cfg::GOAL_X) ? ox : -ox, own ? oy : -oy);
        }
        if (dist < best) { best = dist; inwardDir = dir; }
    }
    return best;
}

/* ============================================================================
 *  Fahrbefehle
 *  Alle direkten Fahrten laufen ueber drive(), Pathfinding ueber pathTo().
 *  WICHTIG: systemlib::readSensors() ruft updateArray() auf. Solange das Punkt-Array
 *  des Pathfinders laeuft, ueberschreibt es jeden direkten Motorbefehl -- deshalb
 *  verwirft leavePathMode() die Planung, bevor direkt gefahren wird.
 * ========================================================================== */
static bool pathActive = false;
static float pathTx = -100, pathTy = -100;
static uint32_t pathTargetMs = 0;
static uint8_t pathSpeed = 0;
static float headingSet = 0;   // aktueller Soll-Winkel [Grad], wird mit begrenzter Rate nachgefuehrt
static float lastDriveDir = 0; // letzte kommandierte Fahrtrichtung (Feld)

static void leavePathMode()
{
    if (pathActive)
    {
        sys.resetPathPlan();
        pathActive = false;
    }
}

/// Soll-Winkel mit begrenzter Drehrate auf target nachfuehren.
static void aimHeading(float target, float rateDps)
{
    const float err = wrap180(target - headingSet);
    const float step = rateDps * W.dt;
    headingSet = wrap180(headingSet + clampf(err, -step, step));
}

/// [ADV 1] true, wenn der Roboter (teilweise) im gegnerischen Strafraum steht oder gerade hineinfaehrt.
static bool atOppPenalty()
{
    return W.posOk && fabsf(W.px - cfg::GOAL_X) < cfg::PEN_HALF_W + cfg::ROBOT_R + 1.0f &&
           W.py > cfg::PEN_LINE_OPP_Y - cfg::ROBOT_R - 1.0f;
}

/// Direkt in Feldrichtung dirDeg fahren. guard = weiche Liniengrenze anwenden.
static void drive(float dirDeg, float speed, bool guard = true)
{
    leavePathMode();
    float vx = dirX(dirDeg) * speed;
    float vy = dirY(dirDeg) * speed;
    if (guard)
        fieldGuard(vx, vy);
    float v = clampf(dist2(vx, vy), 0.0f, 100.0f);
    if (v > 0.5f)
        lastDriveDir = dirOf(vx, vy);
    // [ADV 1] am / im gegnerischen Strafraum nur langsam (Pushing-Regel) -- ausser der Roboter ist
    // weiter drin als erlaubt (hineingeschoben): dann mit voller Kraft der weichen Grenze heraus.
    if (atOppPenalty() && !(W.py > oppYLim + 1.5f && fabsf(W.px - cfg::GOAL_X) < oppXHalf))
        v = fminf(v, cfg::FISH_SPEED);
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setOmniWheelDir(lastDriveDir, (uint8_t)(v + 0.5f), sys.giveHeadingController() * 100.0f);
}

/// Direkt zu einem Punkt fahren (ohne Pathfinding), Speed = kp * Abstand, begrenzt auf maxSpeed.
static void driveTo(float x, float y, float maxSpeed, float kp = 3.0f, float stopCm = 1.5f)
{
    clampToSafe(x, y);
    const float dx = x - W.px, dy = y - W.py;
    const float d = dist2(dx, dy);
    drive(dirOf(dx, dy), (d <= stopCm) ? 0.0f : clampf(d * kp, 10.0f, maxSpeed));
}

/// Mit A*-Pathfinding zu einem Punkt fahren. avoidBall = Ball als Hindernis eintragen.
static void pathTo(float x, float y, bool avoidBall)
{
    clampToSafe(x, y);

    // Ball direkt neben dem Roboter: die Sperrflaeche der A*-Karte um den Ball ist schmaler als der
    // Roboter, der geplante Weg wuerde den Ball mitnehmen (im Zweifel Richtung eigenes Tor).
    // Deshalb hier ohne Pathfinding: Fahrtrichtung so weit wegdrehen, dass der Roboter am Ball vorbeikommt.
    static bool passing = false;
    if (avoidBall && W.ballKnown && W.ballDist < (passing ? cfg::PATH_BALL_EXIT_CM : cfg::PATH_BALL_ENTER_CM))
    {
        passing = true;
        const float dxT = x - W.px, dyT = y - W.py;
        const float dT = dist2(dxT, dyT);
        float dir = dirOf(dxT, dyT);
        const float off = wrap180(dir - W.ballField); // Winkel zwischen Fahrtrichtung und Ball
        const float clearance = cfg::ROBOT_R + 9.0f;  // Robotermitte -> Ballmitte beim Vorbeifahren
        const float need = asinf(clampf(clearance / fmaxf(W.ballDist, clearance), 0.0f, 1.0f)) * RAD_TO_DEG + 10.0f;
        if (fabsf(off) < need)
        {
            static float passSide = 1.0f;
            if (fabsf(off) > 8.0f)
                passSide = signf(off);
            dir = wrap180(W.ballField + passSide * need);
        }
        drive(dir, (dT < 2.0f) ? 0.0f : clampf(dT * 3.0f, 12.0f, cfg::SPEED_ORBIT));
        return;
    }
    passing = false;
    const float ex = x - pathTx, ey = y - pathTy;
    const float e2 = ex * ex + ey * ey;
    // Ziel nur bei deutlicher Aenderung neu setzen: jedes neue Ziel verwirft die laufende A*-Suche
    if (!pathActive || e2 > cfg::PATH_TARGET_HYST_CM * cfg::PATH_TARGET_HYST_CM ||
        (e2 > 4.0f && (uint32_t)(W.nowMs - pathTargetMs) > cfg::PATH_TARGET_HOLD_MS))
    {
        pathTx = roundf(x);
        pathTy = roundf(y);
        pathTargetMs = W.nowMs;
    }

    // Tempo in drei Stufen mit Hysterese (auch eine Tempoaenderung loest eine Neuplanung aus)
    const float dx = pathTx - W.px, dy = pathTy - W.py;
    const float d = dist2(dx, dy);
    if (!pathActive)
        pathSpeed = cfg::SPEED_PATH_MID;
    if (d > cfg::PATH_FAST_CM + 6.0f)
        pathSpeed = cfg::SPEED_PATH_FAST;
    else if (d < cfg::PATH_SLOW_CM - 4.0f)
        pathSpeed = cfg::SPEED_PATH_SLOW;
    else if (d > cfg::PATH_SLOW_CM + 4.0f && d < cfg::PATH_FAST_CM - 6.0f)
        pathSpeed = cfg::SPEED_PATH_MID;

    const bool ballObs = avoidBall && W.ballPosOk;
    sys.setPathObstacles(ballObs ? (int16_t)W.bx : -1, ballObs ? (int16_t)W.by : -1,
                         M.known ? (int16_t)M.x : -1, M.known ? (int16_t)M.y : -1);

    pathActive = true;
    lastDriveDir = dirOf(dx, dy);
    sys.moveToPointAvoid((uint16_t)pathTx, (uint16_t)pathTy, SPattern_Constant, pathSpeed, pathSpeed, (int16_t)lroundf(headingSet));
}

static void stopDrive()
{
    leavePathMode();
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setOmniWheelDir(0, 0, sys.giveHeadingController() * 100.0f);
}

/// Alles aus (Spiel angehalten).
static void haltAll()
{
    leavePathMode();
    headingSet = W.heading;
    sys.setHeading(headingSet * DEG_TO_RAD);
    sys.setMotorData((uint8_t)MotorVL_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorVR_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorHL_ID, (int8_t)0, false, true);
    sys.setMotorData((uint8_t)MotorHR_ID, (int8_t)0, false, true);
    setDribbler(false);
}

/* ============================================================================
 *  Linie 2: Backup ueber die Liniensensoren (LineDetector)
 *  Die weiche Grenze haelt den Sensorring normalerweise von jeder Linie fern. Meldet der
 *  LineDetector trotzdem eine Linie, stimmt die Position nicht (oder ein Gegner hat
 *  geschoben): Richtung ZUR Linie merken und in die Gegenrichtung fahren, solange Weiss
 *  gesehen wird (+ LINE_CLEAR_MS). Kippt die gemessene Richtung um mehr als 120 Grad, ist
 *  die Robotermitte ueber die Linie -> gemerkte Richtung bleibt. Zeigt die Fluchtrichtung
 *  laut Position aus dem Feld, gewinnt die Position.
 * ========================================================================== */
static bool lineActive = false;
static float lineToDir = 0; // Richtung zur Linie (Feld)
static uint32_t lineSeenMs = 0;

static bool lineBackupUpdate()
{
    // [ADV 1] Ball wird aus dem gegnerischen Strafraum geholt: dort faehrt der Roboter absichtlich auf
    // die Strafraumlinie, gehalten wird sie ueber die Position. Die Aussenlinie dahinter ist weit genug weg.
    // (Sensorring-Radius + Positionsfehler als Zugabe: 17 cm um den Strafraum.)
    const bool atFishLine = fishing && W.posOk && !lineActive &&
                            fabsf(W.px - cfg::GOAL_X) < cfg::PEN_HALF_W + 17.0f &&
                            W.py > cfg::PEN_LINE_OPP_Y - 17.0f && W.py < oppYLim + 4.0f;
    if (sys.giveLinePresent() && !atFishLine)
    {
        lineSeenMs = W.nowMs;
        const float measured = wrap180(cfg::LINE_ANGLE_SIGN * (float)sys.giveLineAngle() + cfg::LINE_ANGLE_OFFSET_DEG + W.heading);
        if (!lineActive)
        {
            lineActive = true;
            lineToDir = measured;
        }
        else
        {
            // Bis 120 Grad Abweichung ist es eine andere Linie (Ecke: zweite Linie quer zur ersten)
            // -> Richtung nachfuehren. Darueber ist es dieselbe Linie von der anderen Seite.
            const float diff = wrap180(measured - lineToDir);
            if (fabsf(diff) < 120.0f)
                lineToDir = wrap180(lineToDir + 0.2f * diff);
        }
    }
    else if (lineActive && (uint32_t)(W.nowMs - lineSeenMs) > cfg::LINE_CLEAR_MS)
    {
        lineActive = false;
    }
    return lineActive;
}

static void lineBackupDrive()
{
    float escape = wrap180(lineToDir + 180.0f);
    if (W.posOk)
    {
        float inward;
        if (nearestLine(inward) < cfg::LINE_POS_CHECK_CM && fabsf(wrap180(escape - inward)) > 90.0f)
            escape = inward; // Sensoren und Position widersprechen sich -> ins Feld
    }
    drive(escape, cfg::LINE_ESCAPE_SPEED, false);
}

/* ============================================================================
 *  Ballanfahrt (Pathfinding hinter den Ball, dann Umkreisen nach IR-Winkel)
 * ========================================================================== */

/// Anfahrrichtung waehlen: moeglichst pref, aber der Roboter muss den Ball von dort auch erreichen
/// koennen, ohne den erlaubten Bereich zu verlassen (Ball an der Linie / im Aus: schraeg oder frontal anfahren).
static float chooseApproachHeading(float pref, bool &feasible)
{
    feasible = true;
    if (!W.posOk || !W.ballPosOk)
        return pref;
    for (uint8_t k = 0; k * 15.0f <= cfg::APPROACH_MAX_DEG; k++)
    {
        for (int8_t s = 1; s >= -1; s -= 2)
        {
            const float th = wrap180(pref + s * k * 15.0f);
            const float ux = dirX(th), uy = dirY(th);
            if (inSafeZone(W.bx - ux * cfg::CAPTURE_DIST_CM, W.by - uy * cfg::CAPTURE_DIST_CM, 1.5f) &&
                inSafeZone(W.bx - ux * cfg::STAGE_DIST_CM, W.by - uy * cfg::STAGE_DIST_CM, 8.0f))
                return th;
            if (k == 0)
                break;
        }
    }
    feasible = false; // aus keiner Richtung erreichbar (Ball tief im Strafraum / hinter der Linie)
    return pref;
}

static bool ballNear = false;
static bool sideLatched = false;
const char *stateName = "-";

/// Zum Ball fahren und ihn so aufnehmen, dass der Roboter danach in Richtung thetaPref schaut.
static void goForBall(float thetaPref)
{
    static float theta = 0;
    static uint32_t thetaMs = 0;
    bool feasible;
    const float cand = chooseApproachHeading(thetaPref, feasible);
    if (fabsf(wrap180(cand - theta)) > 20.0f || (uint32_t)(W.nowMs - thetaMs) > 400)
    {
        theta = cand; // nicht in jedem Zyklus umentscheiden
        thetaMs = W.nowMs;
    }

    const float d = W.ballDist;

    // ---- [ADV 7] Lauern: der Ball ist nicht erreichbar, ohne eine Grenze zu ueberfahren ----
    // Statt gegen die weiche Grenze zu druecken: an den naechsten erlaubten Punkt, Blick zum Ball,
    // Dribbler an. Rollt der Ball heraus (oder legt ihn der Schiedsrichter um), ist der Roboter sofort dran.
    static uint32_t feasibleMs = 0;
    if (feasible)
        feasibleMs = W.nowMs;
    if ((uint32_t)(W.nowMs - feasibleMs) > cfg::LURK_WAIT_MS)
    {
        stateName = "LAUER";
        ballNear = false;
        float tx = W.bx, ty = W.by;
        clampToSafe(tx, ty);
        // Abstand halten: der Roboter darf den Ball nicht anstossen (vor dem eigenen Tor waere das ein Eigentor)
        float ox = tx - W.bx, oy = ty - W.by;
        float od = dist2(ox, oy);
        if (od < 1.0f)
        {
            ox = W.px - W.bx;
            oy = W.py - W.by;
            od = fmaxf(dist2(ox, oy), 1.0f);
        }
        if (od < cfg::LURK_DIST_CM)
        {
            tx = W.bx + ox / od * cfg::LURK_DIST_CM;
            ty = W.by + oy / od * cfg::LURK_DIST_CM;
            clampToSafe(tx, ty);
        }
        setDribbler(d < cfg::DRIBBLER_ON_DIST_CM);
        aimHeading(clampf(W.ballField, -cfg::APPROACH_MAX_DEG, cfg::APPROACH_MAX_DEG), cfg::TURN_RATE_DPS);
        if (dist2(tx - W.px, ty - W.py) > 35.0f)
            pathTo(tx, ty, false);
        else
            driveTo(tx, ty, cfg::SPEED_ORBIT);
        return;
    }
    if (ballNear)
    {
        if (d > cfg::NEAR_EXIT_CM)
            ballNear = false;
    }
    else if (d < cfg::NEAR_ENTER_CM)
    {
        ballNear = true;
    }

    setDribbler(d < cfg::DRIBBLER_ON_DIST_CM && fabsf(W.ballRel) < 70.0f);
    aimHeading(theta, cfg::TURN_RATE_DPS);

    // ---- weit weg: Pathfinding hinter den Ball -----------------------------------
    if (!ballNear && W.posOk && W.ballPosOk)
    {
        // [ADV 5] Abfangen: dorthin zielen, wo der Ball ist, wenn der Roboter ankommt.
        // Bei liegendem Ball kein Vorhalt (die geschaetzte Geschwindigkeit ist dann nur Rauschen).
        const float lead = (dist2(W.bvx, W.bvy) < cfg::LEAD_MIN_BALL_CMS) ? 0.0f
                               : clampf(d / cfg::LEAD_ROBOT_CMS, 0.0f, cfg::LEAD_MAX_S);
        const float lx = clampf(W.bx + W.bvx * lead, 4.0f, cfg::FIELD_W - 4.0f);
        const float ly = clampf(W.by + W.bvy * lead, 4.0f, cfg::FIELD_H - 4.0f);
        pathTo(lx - dirX(theta) * cfg::STAGE_DIST_CM, ly - dirY(theta) * cfg::STAGE_DIST_CM, true);
        return;
    }

    // ---- nah (oder keine Position): Umkreisen und Aufnehmen nach IR-Winkel -----------
    // e = Winkel zwischen Anfahrrichtung und Ballrichtung. e = 0: Roboter steht genau hinter dem Ball.
    const float e = wrap180(W.ballField - theta);

    // Seite zum Umkreisen. Steht der Roboter VOR dem Ball (|e| gross), ist das Vorzeichen von e
    // Zufall -> Seite festhalten und auf der Seite der Feldmitte vorbeifahren: ein versehentlich
    // angestossener Ball rollt dann nach aussen und nicht vor das eigene Tor.
    static float side = 1.0f;
    if (fabsf(e) < 120.0f)
        side = signf(e);
    else if (!sideLatched)
        side = (W.ballPosOk ? (W.bx < cfg::GOAL_X) : (e > 0.0f)) ? 1.0f : -1.0f;
    sideLatched = fabsf(e) >= 120.0f;

    // Der Weg um den Ball fuehrt durch eine Sperrzone (z. B. Ball neben dem eigenen Strafraum):
    // die weiche Grenze bremst die Fahrt weg -> andersherum um den Ball fahren.
    static float forcedSide = 0.0f;
    static uint32_t forcedMs = 0, freeMs = 0;
    if (forcedSide != 0.0f && ((uint32_t)(W.nowMs - forcedMs) > cfg::ORBIT_FLIP_MS || fabsf(e) < cfg::CAPTURE_CONE_DEG))
        forcedSide = 0.0f;
    if (forcedSide != 0.0f)
        side = forcedSide;

    const float radial = clampf((cfg::ORBIT_RADIUS_CM - d) * 4.0f, -50.0f, 50.0f); // zu nah -> nach aussen
    const float offset = fminf(fabsf(e) * cfg::ORBIT_GAIN, 90.0f + radial);
    const float dir = wrap180(W.ballField + side * offset);

    float v;
    if (fabsf(e) < cfg::CAPTURE_CONE_DEG)
        v = (d > 40.0f) ? cfg::SPEED_ORBIT : cfg::SPEED_CAPTURE;
    else
        v = (d > 60.0f) ? cfg::SPEED_ORBIT_FAR : cfg::SPEED_ORBIT;

    float gx = dirX(dir) * v, gy = dirY(dir) * v;
    fieldGuard(gx, gy);
    if (dist2(gx, gy) > cfg::ORBIT_BLOCKED_FRAC * v || fabsf(e) < cfg::CAPTURE_CONE_DEG)
        freeMs = W.nowMs;
    else if (forcedSide == 0.0f && (uint32_t)(W.nowMs - freeMs) > cfg::ORBIT_BLOCKED_MS)
    {
        forcedSide = -side;
        forcedMs = freeMs = W.nowMs;
    }
    drive(dir, v);
}

/* ============================================================================
 *  ANGRIFF MIT BALL: Schusswege aus der Skizze
 * ========================================================================== */
enum Route : uint8_t
{
    RT_CENTER = 0, // gruen: gerade vor den Strafraum
    RT_LEFT,       // orange: Schusspunkt links neben der Strafraumecke
    RT_RIGHT,      // orange: ... rechts
    RT_FLANK_L,    // gelb: an der linken Seite hoch, Ball zurueck vor den Strafraum
    RT_FLANK_R,
    RT_SWEEP_L, // [ADV 2] Querlauf: links starten, nach rechts laufen, Schuss in die rechte Ecke
    RT_SWEEP_R, //          ... rechts starten, nach links laufen
    RT_WALL_L,  // [ADV 10] Wandschuss ueber die linke Wand
    RT_WALL_R,  //          ... ueber die rechte Wand
    RT_COUNT
};

struct RoutePlan
{
    float sx, sy; // Schusspunkt
    float ax, ay; // dorthin wird geschossen
    bool cross;   // true = Flanke (kein Torschuss)
    bool sweep;   // true = Querlauf: (sx, sy) ist der Startpunkt, geschossen wird aus der Bewegung
};

static float aimSide = 1.0f; // Weg MITTE: +1 = Schuss in die rechte Ecke (+X), -1 = in die linke
static uint8_t route = RT_CENTER;
static bool routeValid = false;
static uint32_t routeFailMs[RT_COUNT] = {0};
static uint32_t lastShotMs = 0;
static uint8_t lastShotRoute = RT_CENTER;
static bool sweepRunning = false; // Querlauf: Startpunkt erreicht, der Lauf laeuft
static float shotXHit = 0;        // von shotOnGoal(): dort kreuzt der Schuss die Torlinie
static const char *const ROUTE_NAME[RT_COUNT] = {"A-MITTE", "A-LINKS", "A-RECHT", "A-FLA-L", "A-FLA-R", "A-QUER>", "A-QUER<", "A-WND-L", "A-WND-R"};
static float wallSide = 0.0f;       // [ADV 10] +1 = Wandschuss ueber die rechte Wand geplant, -1 = linke, 0 = keiner
static uint32_t wallUntilMs = 0;    //          ... bis dahin wird er versucht
static uint32_t directBlockedMs = 0; //         zuletzt wurde ein direkter Schuss geblockt (0 = noch nie)

static RoutePlan routePlan(uint8_t r)
{
    switch (r)
    {
    case RT_LEFT:
        return {cfg::GOAL_X - cfg::SPOT_SIDE_X_CM, cfg::SPOT_SIDE_Y, cfg::GOAL_X + cfg::SIDE_AIM_X_CM, cfg::OPP_GOAL_Y, false, false};
    case RT_RIGHT:
        return {cfg::GOAL_X + cfg::SPOT_SIDE_X_CM, cfg::SPOT_SIDE_Y, cfg::GOAL_X - cfg::SIDE_AIM_X_CM, cfg::OPP_GOAL_Y, false, false};
    case RT_FLANK_L:
        return {cfg::X_MIN + cfg::SPOT_FLANK_X_CM, cfg::SPOT_FLANK_Y, cfg::GOAL_X - cfg::CROSS_AIM_X_CM, cfg::PEN_Y_OPP, true, false};
    case RT_FLANK_R:
        return {cfg::X_MAX - cfg::SPOT_FLANK_X_CM, cfg::SPOT_FLANK_Y, cfg::GOAL_X + cfg::CROSS_AIM_X_CM, cfg::PEN_Y_OPP, true, false};
    case RT_SWEEP_L:
        return {cfg::GOAL_X - cfg::SWEEP_X_CM, cfg::SWEEP_Y, cfg::GOAL_X + cfg::SWEEP_AIM_X_CM, cfg::OPP_GOAL_Y, false, true};
    case RT_SWEEP_R:
        return {cfg::GOAL_X + cfg::SWEEP_X_CM, cfg::SWEEP_Y, cfg::GOAL_X - cfg::SWEEP_AIM_X_CM, cfg::OPP_GOAL_Y, false, true};
    case RT_WALL_L: // Zielpunkt (ax, ay) wird nicht benutzt: geschossen wird ueber wallAimFrom()
        return {cfg::GOAL_X - cfg::WALL_SPOT_X_CM, cfg::WALL_SPOT_Y, cfg::GOAL_X, cfg::OPP_GOAL_Y, false, false};
    case RT_WALL_R:
        return {cfg::GOAL_X + cfg::WALL_SPOT_X_CM, cfg::WALL_SPOT_Y, cfg::GOAL_X, cfg::OPP_GOAL_Y, false, false};
    default:
        return {cfg::GOAL_X, cfg::SPOT_CENTER_Y, cfg::GOAL_X + aimSide * cfg::AIM_CORNER_CM, cfg::OPP_GOAL_Y, false, false};
    }
}

static bool wallShotPreferred();

/// Naechsten Schussweg waehlen. Kuerzlich blockierte Wege zaehlen deutlich weiter.
static void chooseRoute()
{
    float best = 1e9f;
    for (uint8_t r = 0; r < RT_COUNT; r++)
    {
        const RoutePlan p = routePlan(r);
        if ((p.cross || p.sweep) && !TACTIC_USE_DRIBBLER)
            continue; // Flanke und Querlauf gehen nur, wenn der Ball am Roboter bleibt
        float cost = dist2(p.sx - W.px, p.sy - W.py);
        if (p.cross)
            cost += cfg::ROUTE_FLANK_BIAS_CM;
        if (p.sweep)
            cost += cfg::ROUTE_SWEEP_BIAS_CM;
        if (r == RT_WALL_L || r == RT_WALL_R)
        {
            if (!TACTIC_USE_DRIBBLER || !wallShotPreferred())
                continue; // ohne Dribbler wird der Wandschuss schon bei der Anfahrt vorbereitet (attackerRun)
            cost += cfg::ROUTE_WALL_BIAS_CM;
        }
        if (routeFailMs[r] != 0 && (uint32_t)(W.nowMs - routeFailMs[r]) < cfg::ROUTE_FAIL_MEMORY_MS)
            cost += cfg::ROUTE_FAIL_COST_CM;
        if (cost < best)
        {
            best = cost;
            route = r;
        }
    }
    routeValid = true;
    sweepRunning = false;
}

/// Weg MITTE: die LANGE Ecke waehlen (Ball links -> rechte Ecke). Nur ohne Ball aufrufen.
static void chooseAimSide()
{
    if (!W.ballPosOk)
        return;
    if (W.bx < cfg::GOAL_X - cfg::AIM_CENTER_BAND_CM)
        aimSide = 1.0f;
    else if (W.bx > cfg::GOAL_X + cfg::AIM_CENTER_BAND_CM)
        aimSide = -1.0f;
}

/// true, wenn ein Schuss JETZT zwischen den Pfosten landet.
/// [ADV 3] Der Ball bekommt die Geschwindigkeit des Roboters mit: Schuss aus der Bewegung driftet.
static bool shotOnGoal(float halfWidth)
{
    const float sx = dirX(W.heading) * cfg::KICK_BALL_CMS + W.vx;
    const float sy = dirY(W.heading) * cfg::KICK_BALL_CMS + W.vy;
    if (sy < 0.3f * cfg::KICK_BALL_CMS)
        return false;
    shotXHit = W.px + sx * (cfg::OPP_GOAL_Y - W.py) / sy;
    return fabsf(shotXHit - cfg::GOAL_X) < halfWidth;
}

/// [ADV 3] Blickrichtung, mit der ein Schuss aus der Bewegung den Punkt (ax, ay) trifft.
/// Ballgeschwindigkeit = Blickrichtung * KICK_BALL_CMS + Robotergeschwindigkeit; gesucht ist die
/// Blickrichtung, bei der diese Summe zum Zielpunkt zeigt. Im Stand ist das einfach die Richtung zum Ziel.
static float aimWithMotion(float fromX, float fromY, float ax, float ay, float vx, float vy)
{
    float tx = ax - fromX, ty = ay - fromY;
    const float tl = fmaxf(dist2(tx, ty), 1.0f);
    tx /= tl;
    ty /= tl;
    const float k = cfg::KICK_BALL_CMS;
    const float vt = vx * tx + vy * ty;
    const float disc = vt * vt - (vx * vx + vy * vy) + k * k;
    if (disc <= 0.0f)
        return dirOf(tx, ty); // Roboter schneller als der Ball: nicht ausgleichbar
    const float lam = vt + sqrtf(disc);
    return dirOf(lam * tx - vx, lam * ty - vy);
}

/// [ADV 10] Blickrichtung fuer einen Wandschuss von (fx, fy) ueber die Wand side (+1 rechts, -1 links).
/// Abprall: die Geschwindigkeit senkrecht zur Wand wird mit WALL_RESTITUTION multipliziert, die entlang
/// der Wand bleibt. Mit a = Abstand zur Wand und b = Abstand Wand -> Zielpunkt / WALL_RESTITUTION gilt
/// fuer die Steigung der Schussbahn (cm nach vorne je cm zur Seite): s = (Torlinie - fy) / (a + b).
static float wallAimFrom(float fx, float fy, float side, float vx, float vy)
{
    const float xw = (side > 0.0f) ? cfg::FIELD_W - cfg::BALL_R : cfg::BALL_R;
    const float gx = cfg::GOAL_X + side * cfg::WALL_GOAL_X_CM;
    const float a = fabsf(xw - fx);
    const float b = fabsf(xw - gx) / cfg::WALL_RESTITUTION;
    const float yw = fy + (cfg::OPP_GOAL_Y - fy) * a / (a + b); // dort wird die Wand getroffen
    return aimWithMotion(fx, fy, xw, yw, vx, vy);
}

/// [ADV 10] true, wenn ein Schuss JETZT ueber die Wand side zwischen den Pfosten landet.
static bool shotViaWall(float side)
{
    const float sx = dirX(W.heading) * cfg::KICK_BALL_CMS + W.vx;
    const float sy = dirY(W.heading) * cfg::KICK_BALL_CMS + W.vy;
    if (sy <= 0.0f || sx * side < 0.2f * cfg::KICK_BALL_CMS)
        return false; // nicht nach vorne / nicht zur Wand hin
    const float bx0 = W.px + dirX(W.heading) * cfg::CAPTURE_DIST_CM; // der Ball liegt vor dem Roboter
    const float by0 = W.py + dirY(W.heading) * cfg::CAPTURE_DIST_CM;
    const float xw = (side > 0.0f) ? cfg::FIELD_W - cfg::BALL_R : cfg::BALL_R;
    const float yw = by0 + sy * (xw - bx0) / sx;
    if (yw > cfg::WALL_HIT_Y_MAX)
        return false;
    const float xg = xw - cfg::WALL_RESTITUTION * sx * (cfg::OPP_GOAL_Y - yw) / sy; // nach dem Abprall bis zur Torlinie
    return fabsf(xg - cfg::GOAL_X) < cfg::GOAL_HALF_W - cfg::WALL_GOAL_MARGIN_CM;
}

/// [ADV 10] Lohnt sich der Wandschuss gerade? Ja, solange ein direkter Schuss vor Kurzem geblockt
/// wurde (da steht ein Torwart) -- oder immer, wenn WALL_ALWAYS gesetzt ist.
static bool wallShotPreferred()
{
    if (!cfg::WALL_SHOT_ENABLED)
        return false;
    return cfg::WALL_ALWAYS ||
           (directBlockedMs != 0 && (uint32_t)(W.nowMs - directBlockedMs) < cfg::WALL_AFTER_BLOCK_MS);
}

/// [ADV 10] Soll der Ball schon so angefahren werden, dass danach ein Wandschuss moeglich ist?
/// Rueckgabe: Wand (+1 rechts, -1 links) oder 0.
static float wallShotWanted()
{
    if (!wallShotPreferred() || !W.posOk || !W.ballPosOk)
        return 0.0f;
    if (W.by < cfg::WALL_ZONE_Y_MIN || W.by > cfg::WALL_ZONE_Y_MAX || fabsf(W.bx - cfg::GOAL_X) < cfg::WALL_ZONE_X_MIN_CM)
        return 0.0f;
    return signf(W.bx - cfg::GOAL_X); // die naehere Wand
}

// ---- Blockiert-Erkennung ----------------------------------------------------
static float stuckX = 0, stuckY = 0;
static uint32_t stuckMs = 0;
static bool evading = false;
static uint32_t evadeStartMs = 0;
static float evadeDir = 0;

static void stuckReset()
{
    stuckX = W.px;
    stuckY = W.py;
    stuckMs = W.nowMs;
}

/// true, wenn der Roboter seit STUCK_WINDOW_MS kaum vom Fleck gekommen ist.
static bool stuckCheck()
{
    if (dist2(W.px - stuckX, W.py - stuckY) > cfg::STUCK_MOVE_CM)
    {
        stuckReset();
        return false;
    }
    return (uint32_t)(W.nowMs - stuckMs) > cfg::STUCK_WINDOW_MS;
}

static void attackReset()
{
    routeValid = false;
    sweepRunning = false;
    evading = false;
    stuckReset();
}

static void attackWithBall()
{
    setDribbler(true);
    const uint32_t held = W.nowMs - W.hasBallSinceMs;

    if (!W.posOk)
    {
        // ohne Position: geradeaus Richtung Gegnertor, nach kurzer Zeit schiessen
        stateName = "A-BLIND";
        aimHeading(0.0f, cfg::AIM_RATE_DPS);
        drive(0.0f, cfg::SPEED_ATTACK);
        if (held > cfg::BLIND_KICK_MS && fabsf(W.heading) < 12.0f)
            kick();
        return;
    }

    // ---- [ADV 1] Ball im gegnerischen Strafraum aufgenommen ---------------------------
    // Liegt das Tor in Blickrichtung: sofort schiessen. Sonst mit Dribbler rueckwaerts herausziehen,
    // ohne Dribbler weiterschieben (die Anfahrrichtung zeigte schon Richtung Tor).
    if (fishing && W.py > cfg::PEN_Y_OPP + 1.0f && fabsf(W.px - cfg::GOAL_X) < cfg::PEN_X_HALF)
    {
        stateName = "A-ANGEL";
        aimHeading(clampf(dirOf(cfg::GOAL_X - W.px, cfg::OPP_GOAL_Y - W.py), -cfg::AIM_MAX_DEG, cfg::AIM_MAX_DEG), cfg::AIM_RATE_DPS);
        if (shotOnGoal(cfg::GOAL_HALF_W - cfg::KICK_GOAL_MARGIN_CM) && kick())
        {
            lastShotMs = W.nowMs | 1u;
            routeValid = false;
            return;
        }
#if TACTIC_USE_DRIBBLER
        drive(180.0f, cfg::FISH_SPEED);
#else
        drive(W.heading, cfg::FISH_SPEED);
#endif
        stuckReset();
        return;
    }

    // ---- [ADV 10] Wandschuss (bei der Anfahrt vorbereitet oder am Schusspunkt WAND) ------
    if (wallSide != 0.0f)
    {
        if ((int32_t)(wallUntilMs - W.nowMs) > 0)
        {
            stateName = "A-WAND";
            aimHeading(clampf(wallAimFrom(W.px, W.py, wallSide, W.vx, W.vy), -cfg::WALL_AIM_MAX_DEG, cfg::WALL_AIM_MAX_DEG),
                       cfg::AIM_RATE_DPS);
            if (fabsf(wrap180(headingSet - W.heading)) < cfg::WALL_HEADING_TOL_DEG && shotViaWall(wallSide) && kick())
            {
                lastShotMs = W.nowMs | 1u;
                lastShotRoute = (wallSide > 0.0f) ? RT_WALL_R : RT_WALL_L;
                wallSide = 0.0f;
                routeValid = false;
                return;
            }
#if TACTIC_USE_DRIBBLER
            drive(0.0f, 0.0f); // stehen und drehen, der Dribbler haelt den Ball
#else
            drive(W.heading, cfg::WALL_PUSH_SPEED); // weiterschieben, sonst rollt der Ball weg
#endif
            stuckReset();
            return;
        }
        // nicht zum Schuss gekommen: diesen Weg eine Weile nicht mehr
        routeFailMs[(wallSide > 0.0f) ? RT_WALL_R : RT_WALL_L] = W.nowMs | 1u;
        wallSide = 0.0f;
        routeValid = false;
    }

    if (!routeValid)
    {
        // Ball kurz nach dem Schuss wieder am Roboter: abgeprallt / geblockt -> dieser Weg ist zu
        if (lastShotMs != 0 && (uint32_t)(W.nowMs - lastShotMs) < cfg::SHOT_REBOUND_MS)
        {
            routeFailMs[lastShotRoute] = W.nowMs | 1u;
            if (lastShotRoute != RT_WALL_L && lastShotRoute != RT_WALL_R)
                directBlockedMs = W.nowMs | 1u; // [ADV 10] direkter Schuss geblockt: jetzt lieber ueber die Wand
        }
        chooseRoute();
    }
    const RoutePlan p = routePlan(route);
    stateName = ROUTE_NAME[route];
    float dxs = p.sx - W.px, dys = p.sy - W.py;
#if !TACTIC_USE_DRIBBLER
    // Ohne Dribbler bleibt der Ball nur beim Schieben am Roboter: am Schusspunkt nicht anhalten,
    // sondern Richtung Zielpunkt weiterfahren (die weiche Grenze haelt vor dem Strafraum an).
    if (W.py > p.sy - 8.0f)
    {
        dxs = p.ax - W.px;
        dys = p.ay - W.py;
    }
#endif
    const float dSpot = dist2(dxs, dys);
    const bool atSpot = dSpot < cfg::SPOT_TOL_CM;
    const bool wallRoute = (route == RT_WALL_L || route == RT_WALL_R);
    if (wallRoute && dSpot < 12.0f)
    {
        // [ADV 10] am Schusspunkt WAND: ab hier uebernimmt der Wandschuss-Block oben
        wallSide = (route == RT_WALL_R) ? 1.0f : -1.0f;
        wallUntilMs = W.nowMs + cfg::WALL_TRY_MS;
    }

    // ---- Blickrichtung: zum Zielpunkt des Schusses -----------------------------------
    float aim = dirOf(p.ax - W.px, p.ay - W.py);
    if (!p.cross)
    {
        if (p.sweep)
        {
            // Querlauf: EIN fester Winkel fuer den ganzen Lauf, schon am Startpunkt eingenommen (der
            // Roboter kann waehrend des Laufs nicht schnell genug nachdrehen). Er passt fuer das
            // Lauftempo am Schusspunkt kurz vor der Tormitte; geschossen wird, wenn die Schussbahn
            // beim Laufen in die offene Ecke wandert.
            const float ds = (route == RT_SWEEP_L) ? 1.0f : -1.0f;
            aim = aimWithMotion(cfg::GOAL_X - ds * cfg::SWEEP_KICK_X_CM, cfg::SWEEP_Y, p.ax, p.ay,
                                ds * cfg::SPEED_SWEEP * cfg::ROBOT_CMS_PER_PCT, 0.0f);
        }
        else
            aim = aimWithMotion(W.px, W.py, p.ax, p.ay, W.vx, W.vy);
        aim = clampf(aim, -cfg::AIM_MAX_DEG, cfg::AIM_MAX_DEG);
        if (wallRoute) // schon auf dem Weg zum Schusspunkt zur Wand drehen
            aim = clampf(wallAimFrom(p.sx, p.sy, (route == RT_WALL_R) ? 1.0f : -1.0f, 0.0f, 0.0f),
                         -cfg::WALL_AIM_MAX_DEG, cfg::WALL_AIM_MAX_DEG);
    }
    else if (dSpot > cfg::CROSS_TURN_CM)
        aim = 0.0f; // Flanke: erst kurz vor dem Flankenpunkt umdrehen
    aimHeading(aim, cfg::AIM_RATE_DPS);
    const bool steady = fabsf(wrap180(headingSet - W.heading)) < cfg::KICK_HEADING_TOL_DEG; // Roboter folgt dem Soll-Winkel
    const bool turned = steady && fabsf(wrap180(aim - headingSet)) < 1.0f;                  // ... und der ist am Ziel

    // ---- seitlich ausweichen, solange die Ausweichzeit laeuft ---------------------
    if (evading)
    {
        if ((uint32_t)(W.nowMs - evadeStartMs) < cfg::EVADE_MS)
        {
            drive(evadeDir, cfg::SPEED_EVADE);
            stuckReset();
            return;
        }
        evading = false;
    }

    // ---- [ADV 4] Ball zu lange am Roboter: nach vorne wegschiessen ---------------------
    if (held > cfg::HOLD_MAX_MS && fabsf(W.heading) < cfg::RELEASE_MAX_DEG && kick())
    {
        routeValid = false;
        return;
    }

    // ---- [ADV 2] Querlauf ---------------------------------------------------------------
    if (p.sweep)
    {
        if (!sweepRunning && dSpot < 10.0f && turned)
        {
            sweepRunning = true;
            stuckReset();
        }
        if (sweepRunning)
        {
            const float dirSign = (route == RT_SWEEP_L) ? 1.0f : -1.0f; // +1 = Lauf nach rechts (+X)
            const float prog = dirSign * (W.px - p.sx);                 // gelaufene Strecke
            drive(dirOf(cfg::GOAL_X + dirSign * cfg::SWEEP_X_CM - W.px, cfg::SWEEP_Y - W.py), cfg::SPEED_SWEEP);
            // Schuss in die Ecke in Laufrichtung: dort ist ein mitlaufender Torwart noch nicht
            const bool open = shotOnGoal(cfg::GOAL_HALF_W - cfg::KICK_GOAL_MARGIN_CM) && dirSign * (shotXHit - cfg::GOAL_X) > 0.0f;
            if (prog > cfg::SWEEP_MIN_CM && steady && open && kick())
            {
                lastShotMs = W.nowMs | 1u;
                lastShotRoute = route;
                routeValid = false;
                return;
            }
            if (prog > 2.0f * cfg::SWEEP_X_CM - 6.0f || stuckCheck())
            {
                routeFailMs[route] = W.nowMs | 1u; // am Ende angekommen / aufgehalten, ohne Schuss
                routeValid = false;
                stuckReset();
            }
            return;
        }
    }

    // ---- Schusspunkt anfahren ---------------------------------------------------------
    float dir = dirOf(dxs, dys);
#if !TACTIC_USE_DRIBBLER
    dir = wrap180(dir + clampf(W.ballRel * cfg::BALL_KEEP_GAIN, -30.0f, 30.0f)); // Ball rutscht seitlich weg -> nachsteuern
#endif
    drive(dir, atSpot ? 0.0f : clampf(dSpot * 4.0f, TACTIC_USE_DRIBBLER ? 15.0f : cfg::SPEED_ATTACK, cfg::SPEED_ATTACK));

    // ---- Schuss / Flanke ------------------------------------------------------------
    if (p.cross)
    {
        if (atSpot && !turned)
            stuckReset(); // die Drehung am Flankenpunkt ist kein "blockiert"
        if (atSpot && turned && kick(cfg::CROSS_PULSE_MS))
        {
            routeValid = false;
            return;
        }
    }
    else if (!p.sweep && steady && shotOnGoal(cfg::GOAL_HALF_W - cfg::KICK_GOAL_MARGIN_CM) && (cfg::OPP_GOAL_Y - W.py) < cfg::KICK_RANGE_CM)
    {
        if (kick())
        {
            if (route == RT_CENTER)
                aimSide = -aimSide; // naechstes Mal die andere Ecke
            lastShotMs = W.nowMs | 1u;
            lastShotRoute = route;
            routeValid = false;
        }
        return;
    }

    // ---- blockiert (Gegner davor) oder am Schusspunkt ohne freie Schussbahn ----------
    if (held > cfg::STUCK_WINDOW_MS && stuckCheck())
    {
        stuckReset();
        if (!p.cross && !p.sweep && shotOnGoal(cfg::GOAL_HALF_W + 20.0f) && kick())
        {
            routeValid = false;
            return;
        }
        // dieser Weg ist zu: den naechsten nehmen und erst ein Stueck seitlich dorthin ausweichen
        routeFailMs[route] = W.nowMs | 1u;
        chooseRoute();
        const float nx = routePlan(route).sx;
        evadeDir = (fabsf(nx - W.px) < 8.0f) ? ((W.px < cfg::GOAL_X) ? -90.0f : 90.0f) : ((nx < W.px) ? 90.0f : -90.0f);
        evading = true;
        evadeStartMs = W.nowMs;
    }
}

/* ============================================================================
 *  ANGREIFER
 * ========================================================================== */
/// [ADV 1] Liegt der Ball im gegnerischen Strafraum? Dann die Sperrzone dort lockern.
static void fishingUpdate()
{
    static uint32_t lastInMs = 0, okMs = 0, lockMs = 0;
    static bool everIn = false, locked = false;
    if (W.posOk && W.ballPosOk && fabsf(W.bx - cfg::GOAL_X) < cfg::PEN_HALF_W + cfg::FISH_ZONE_CM &&
        W.by > cfg::PEN_LINE_OPP_Y - cfg::FISH_ZONE_CM)
    {
        lastInMs = W.nowMs;
        everIn = true;
        // [ADV 10] eigener direkter Schuss, Ball liegt danach im Strafraum: er wurde geblockt
        if (lastShotMs != 0 && (uint32_t)(W.nowMs - lastShotMs) < 3000 && lastShotRoute != RT_WALL_L && lastShotRoute != RT_WALL_R)
            directBlockedMs = W.nowMs | 1u;
    }

    // Abbruch: steht der Roboter tiefer im Strafraum als erlaubt (ein Gegner schiebt ihn hinein),
    // wird die Freigabe fuer FISH_LOCK_MS gesperrt. Dann gilt wieder die normale Sperrzone und die
    // weiche Grenze drueckt ihn auf dem kuerzesten Weg -- meist seitlich -- hinaus.
    const bool tooDeep = W.posOk && fabsf(W.px - cfg::GOAL_X) < cfg::PEN_HALF_W - cfg::PEN_ENTER_OPP_CM &&
                         W.py > cfg::PEN_LINE_OPP_Y + cfg::PEN_ENTER_OPP_CM + cfg::FISH_ABORT_CM;
    if (!tooDeep)
        okMs = W.nowMs;
    else if ((uint32_t)(W.nowMs - okMs) > cfg::FISH_ABORT_MS)
    {
        locked = true;
        lockMs = W.nowMs;
    }
    if (locked && (uint32_t)(W.nowMs - lockMs) > cfg::FISH_LOCK_MS)
        locked = false;

    setFishing(!locked && everIn && (uint32_t)(W.nowMs - lastInMs) < cfg::FISH_HOLD_MS);
}

static void attackerRun()
{
    fishingUpdate();
    if (W.hasBall)
    {
        attackWithBall(); // Ball ins Tor: oberste Prio
        return;
    }
    attackReset();

    if (!W.ballKnown)
    {
        ballNear = false;
        wallSide = 0.0f;
        setDribbler(false);
        aimHeading(0.0f, cfg::TURN_RATE_DPS);
        if (!W.posOk)
        {
            stateName = "A-SUCH";
            stopDrive();
        }
        else if (lastShotMs != 0 && (uint32_t)(W.nowMs - lastShotMs) < cfg::REBOUND_WAIT_MS)
        {
            // [ADV 6] Nachsetzen: gerade selbst geschossen, Ball verdeckt -> vor dem Strafraum auf den Abpraller warten
            stateName = "A-NACH";
            pathTo(cfg::GOAL_X, cfg::REBOUND_Y, false);
        }
        else
        {
            // Ball weg: nahe der Feldmitte warten (dort landet er nach "lack of progress" am ehesten)
            stateName = "A-SUCH";
            pathTo(cfg::HOME_ATT_X, cfg::SEARCH_ATT_Y, false);
        }
        return;
    }

    // Hinter den Ball kommen, Blick Richtung Zielecke. Liegt der Ball zwischen Roboter und
    // eigenem Tor, fuehrt der Weg um den Ball herum zwischen Ball und Tor -> blockt den Gegner.
    stateName = fishing ? "A-ANGEL" : "A-BALL";
    chooseAimSide();
    float pref = 0.0f;
    if (W.ballPosOk)
        pref = clampf(dirOf(cfg::GOAL_X + aimSide * cfg::AIM_CORNER_CM - W.bx, cfg::OPP_GOAL_Y - W.by),
                      -cfg::APPROACH_PREF_MAX_DEG, cfg::APPROACH_PREF_MAX_DEG);

    // [ADV 10] Wandschuss vorbereiten: den Ball so aufnehmen, dass der Roboter gleich zur Wand schaut.
    // Ohne Dribbler geht es nur so (mit Ball laesst sich nicht mehr drehen), mit Dribbler spart es die Drehung.
    wallSide = wallShotWanted();
    if (wallSide != 0.0f)
    {
        pref = clampf(wallAimFrom(W.bx, W.by, wallSide, 0.0f, 0.0f), -cfg::WALL_AIM_MAX_DEG, cfg::WALL_AIM_MAX_DEG);
        wallUntilMs = W.nowMs + cfg::WALL_TRY_MS;
        if (!fishing)
            stateName = "A-BALL-W";
    }
    goForBall(pref);
}

/* ============================================================================
 *  VERTEIDIGER
 * ========================================================================== */

/// Punkt auf der Verteidigerlinie, der das Tor am besten abdeckt (zwischen Ball und Tor).
static float defenderTargetX()
{
    if (!W.ballPosOk)
        return cfg::GOAL_X;
    float x;
    const float dyBall = W.by - cfg::DEF_Y;
    const float tCross = (W.bvy < -1.0f) ? dyBall / -W.bvy : 99.0f; // Zeit, bis der Ball die Linie kreuzt
    if (W.bvy < cfg::DEF_PREDICT_VY && dyBall > 5.0f && tCross < cfg::DEF_PREDICT_MAX_S &&
        W.ballDist < cfg::DEF_PREDICT_DIST_CM)
    {
        // Ball rollt aufs Tor zu: dort stehen, wo er die Verteidigerlinie kreuzt.
        x = W.bx + W.bvx * tCross;
    }
    else if (W.by > cfg::DEF_Y)
    {
        // Ball ruht / rollt weg: auf der Linie Ball -> Tormitte
        const float k = (cfg::DEF_Y - cfg::OWN_GOAL_Y) / (W.by - cfg::OWN_GOAL_Y);
        x = cfg::GOAL_X + (W.bx - cfg::GOAL_X) * k;
    }
    else
    {
        x = W.bx; // Ball neben / hinter dem Verteidiger: auf gleicher Hoehe bleiben
    }
    return clampf(x, cfg::GOAL_X - cfg::DEF_X_RANGE, cfg::GOAL_X + cfg::DEF_X_RANGE);
}

static void defenderRun()
{
    setFishing(false);
    // ---- ohne Position: nicht vor/zurueck, nur seitlich dem Ball folgen ------------------
    if (!W.posOk)
    {
        stateName = "V-BLIND";
        setDribbler(false);
        aimHeading(0.0f, cfg::TURN_RATE_DPS);
        if (W.hasBall && fabsf(W.heading) < 30.0f)
            kick();
        if (W.ballKnown && fabsf(W.ballField) < 100.0f && fabsf(W.ballField) > 8.0f)
            drive(W.ballField > 0.0f ? 90.0f : -90.0f, clampf(fabsf(W.ballField) * 1.5f, 15.0f, 45.0f));
        else
            stopDrive();
        return;
    }

    // ---- an der Linie zwischen Ball und Tor ------------------------------------------------
    stateName = "V-LINIE";
    ballNear = false;
    setDribbler(false);
    aimHeading(0.0f, cfg::TURN_RATE_DPS);
    const float tx = W.ballKnown ? defenderTargetX() : cfg::GOAL_X;
    // Ball liegt zwischen Verteidiger und eigenem Tor: beim Zurueckfahren NICHT mitnehmen (Eigentor!)
    const bool ballBehind = W.ballKnown && W.ballDist < cfg::PATH_BALL_EXIT_CM && fabsf(W.ballField) > 75.0f;
    if (dist2(tx - W.px, cfg::DEF_Y - W.py) > 45.0f || ballBehind)
    {
        pathTo(tx, cfg::DEF_Y, W.ballKnown); // weit weg von der Linie (z. B. nach dem Rauskommen): mit Pathfinding zurueck
        return;
    }
    driveTo(tx, cfg::DEF_Y, cfg::SPEED_DEF, cfg::DEF_KP);
}

/* ============================================================================
 *  ROLLEN: dynamische Verteilung
 * ========================================================================== */
enum Role : uint8_t { ROLE_ATTACKER = 0, ROLE_DEFENDER };
static Role nominalRole = ROLE_ATTACKER; // Grundrolle (ROBO_ID-Pin, SW1)
static Role role = ROLE_ATTACKER;        // aktuelle Rolle
static uint32_t roleSinceMs = 0;

enum OutReason : uint8_t
{
    OUT_NONE = 0,
    OUT_NEAR, // Ball liegt nah beim Verteidiger (oder er hat ihn)
    OUT_FAR   // Ball auf einem neutralen Punkt / liegt lange: der Angreifer kommt nicht
};
static uint8_t outReason = OUT_NONE;
static bool outHadBall = false; // seit dem Rollenwechsel hatte der Roboter den Ball

static void setRole(Role r)
{
    if (r == role)
        return;
    role = r;
    roleSinceMs = W.nowMs;
    outHadBall = false;
    ballNear = false;
    attackReset();
}

/// Liegt der Ball auf einem neutralen Punkt, fuer den der Verteidiger zustaendig ist
/// (beide in der eigenen Haelfte und der Mittelpunkt)?
static bool ballOnOwnNeutralSpot()
{
    const float ny = cfg::OWN_GOAL_Y + cfg::NEUTRAL_Y_CM;
    const float t = cfg::LOP_SPOT_TOL_CM;
    return dist2(W.bx - (cfg::GOAL_X - cfg::PEN_HALF_W), W.by - ny) < t ||
           dist2(W.bx - (cfg::GOAL_X + cfg::PEN_HALF_W), W.by - ny) < t ||
           dist2(W.bx - cfg::GOAL_X, W.by - cfg::FIELD_H * 0.5f) < t;
}

/// Verteidiger: rauskommen und den Ball selbst holen? Rueckgabe: OutReason.
static uint8_t defenderWantsOut()
{
    if (W.hasBall)
        return OUT_NEAR;
    if (!W.posOk || !W.ballPosOk || !W.ballSeen)
        return OUT_NONE;
    if (!inSafeZone(W.bx, W.by - cfg::CAPTURE_DIST_CM, 14.0f))
        return OUT_NONE; // Ball im eigenen Strafraum / im Aus: nicht erreichbar
    if (W.ballDist < cfg::OUT_DIST_CM && W.by < cfg::OUT_MAX_Y && W.ballStillMs > cfg::OUT_WAIT_MS)
        return OUT_NEAR; // nah und liegt: naeher dran als der Angreifer
    if (ballOnOwnNeutralSpot() && W.ballStillMs > cfg::LOP_WAIT_MS)
        return OUT_FAR; // Ball auf dem LOP-Punkt
    return (W.ballStillMs > cfg::ALONE_WAIT_MS) ? OUT_FAR : OUT_NONE; // liegt schon lange: der Angreifer kommt nicht
}

/// Angreifer: steht weit VOR einem Ball, der tief vor dem eigenen Tor liegt?
static bool attackerShouldCover()
{
    return W.posOk && W.ballPosOk && !W.hasBall && W.by < cfg::COVER_BALL_Y &&
           fabsf(W.bx - cfg::GOAL_X) < cfg::COVER_BALL_X_CM && W.py > W.by + cfg::COVER_AHEAD_CM &&
           W.ballDist > cfg::COVER_DIST_CM;
}

static void roleUpdate(Role nominal)
{
    if (nominal != nominalRole)
    {
        nominalRole = nominal;
        setRole(nominal);
    }
    const uint32_t since = W.nowMs - roleSinceMs;

    // ---- mit Partnerposition: wer naeher am Ball ist, greift an --------------------
    if (M.known && W.posOk && W.ballPosOk)
    {
        const float mateDist = dist2(W.bx - M.x, W.by - M.y);
        if (W.hasBall || W.ballDist + cfg::ROLE_MATE_HYST_CM < mateDist)
            setRole(ROLE_ATTACKER);
        else if (W.ballDist > mateDist + cfg::ROLE_MATE_HYST_CM)
            setRole(ROLE_DEFENDER);
        return;
    }

    // ---- ohne Partnerposition: schaetzen ----------------------------------------------
    static uint32_t coverCandMs = 0, ballFrontMs = 0;
    if (!attackerShouldCover())
        coverCandMs = W.nowMs;
    if (!(W.ballPosOk && W.by > cfg::FIELD_H * 0.5f + 10.0f))
        ballFrontMs = W.nowMs;

    if (role == ROLE_DEFENDER)
    {
        const uint8_t out = defenderWantsOut();
        if (out != OUT_NONE)
        {
            outReason = out;
            setRole(ROLE_ATTACKER);
        }
        else if (nominalRole == ROLE_ATTACKER &&
                 ((uint32_t)(W.nowMs - ballFrontMs) > cfg::COVER_END_MS || since > cfg::COVER_MAX_MS || !W.posOk))
            setRole(ROLE_ATTACKER); // Rollentausch vorbei: Ball ist wieder vorne
        return;
    }

    if (nominalRole == ROLE_DEFENDER)
    {
        // rausgekommen: zurueck an die Linie, sobald der Ball weg ist, gespielt wurde oder
        // (nur wenn er nah geholt werden sollte) weit vorne ist
        if (W.hasBall)
            outHadBall = true;
        const bool lost = !W.ballKnown && (uint32_t)(W.nowMs - W.ballSeenMs) > cfg::OUT_LOST_MS;
        const bool noBall = !W.hasBall && (uint32_t)(W.nowMs - W.hasBallLastMs) > cfg::OUT_LOST_MS;
        const bool front = outReason == OUT_NEAR &&
                           (W.py > cfg::OUT_END_Y || (W.ballPosOk && W.by > cfg::OUT_END_Y + 20.0f));
        const uint32_t maxMs = (outReason == OUT_FAR) ? cfg::ALONE_MAX_MS : cfg::OUT_MAX_MS;
        if (!W.posOk || lost || (noBall && (front || outHadBall || since > maxMs)))
            setRole(ROLE_DEFENDER);
    }
    else if ((uint32_t)(W.nowMs - coverCandMs) > cfg::COVER_WAIT_MS)
    {
        setRole(ROLE_DEFENDER); // Rollentausch: der Verteidiger ist naeher dran, Angreifer uebernimmt die Linie
    }
}

/* ============================================================================
 *  HOMING: auf die Startposition fahren und dort stehen bleiben
 * ========================================================================== */
static void homingRun()
{
    stateName = "HOMING";
    setFishing(false);
    ballNear = false;
    setDribbler(false);
    aimHeading(0.0f, cfg::TURN_RATE_DPS);
    if (!W.posOk)
    {
        stopDrive();
        return;
    }
    const float hx = (nominalRole == ROLE_DEFENDER) ? cfg::GOAL_X : cfg::HOME_ATT_X;
    const float hy = (nominalRole == ROLE_DEFENDER) ? cfg::DEF_Y : cfg::HOME_ATT_Y;
    static bool arrived = false;
    const float d = dist2(hx - W.px, hy - W.py);
    arrived = d < (arrived ? 2.0f * cfg::HOME_TOL_CM : cfg::HOME_TOL_CM);
    if (arrived)
        stopDrive();
    else
        pathTo(hx, hy, true);
}

/* ============================================================================
 *  Betriebsart, Config/Debug
 * ========================================================================== */
enum Mode : uint8_t { MODE_STOP = 0, MODE_HOMING, MODE_PLAY };
static Mode mode = MODE_STOP;

static Mode readMode()
{
    const bool sw = sys.giveExpStartSwitch();
    const bool rcjActive = sys.giveRCJpresent() && !sys.giveRCJDisable();
    if (!rcjActive)
        return sw ? MODE_PLAY : MODE_STOP; // ohne Modul entscheidet der Startschalter allein
    if (!sw)
        return MODE_STOP; // RCJ an oder aus: stehen bleiben (Config/Debug)
    if (sys.giveRCJ())
        return MODE_PLAY;
    return cfg::HOMING_ENABLED ? MODE_HOMING : MODE_STOP;
}

/// Im Stand (Startschalter aus): Einstellungen ueber die Taster.
static void configService()
{
    uint8_t btn[5];
    sys.giveButtonStates(btn);
    if (btn[cfg::CONFIG_BUTTON] == fancy_CLICKED)
        sys.resetLineCalibration(); // Boden neu messen -- der Roboter darf dabei auf keiner Linie stehen
}

static void debugPrint()
{
#if TACTIC_DEBUG
    static uint32_t last = 0;
    if ((uint32_t)(W.nowMs - last) < 200)
        return;
    last = W.nowMs;
    Serial.printf("[%s>%s %s] pos %s %.0f/%.0f  hdg %.0f(soll %.0f)  ball %s rel %.0f dist %.0fcm feld %.0f/%.0f liegt %ums  has %d  line %d (%d Grad, Tiefe %.2f)  rcj %d/%d sw %d  cyc %uus\n",
                  nominalRole == ROLE_DEFENDER ? "VT" : "AN", role == ROLE_DEFENDER ? "VT" : "AN", stateName,
                  W.posOk ? "ok" : "--", W.px, W.py, W.heading, headingSet,
                  W.ballSeen ? "ja" : "nein", W.ballRel, W.ballDist, W.bx, W.by, (unsigned)W.ballStillMs,
                  W.hasBall, lineActive, (int)sys.giveLineAngle(), sys.giveLineDepth(),
                  sys.giveRCJpresent(), sys.giveRCJ(), sys.giveExpStartSwitch(), (unsigned)sys.giveCycleTime_us());
#endif
}

/* ============================================================================
 *  setup / loop
 * ========================================================================== */
static int roboIdLevel = HIGH;

void setup()
{
    sys.initialize();
    sys.enableLIGHTBARRIER(cfg::USE_LIGHT_BARRIER);
    pinMode(LIGHT_BARRIER, INPUT);
    roboIdLevel = digitalRead(ROBO_ID); // initialize() hat den Pin als Eingang gesetzt
}

void loop()
{
    sys.readSensors();
    worldUpdate();
    mateUpdate();
    kickerUpdate();
    debugPrint();

    // ---- Grundrolle: ROBO_ID-Pin, SW1 tauscht ---------------------------------------
    const Role nominal = ((roboIdLevel == cfg::DEFENDER_ROBO_ID) != sys.giveExpSwitch(cfg::ROLE_SWAP_SWITCH))
                             ? ROLE_DEFENDER : ROLE_ATTACKER;

    // ---- Betriebsart: RCJ-Modul + Startschalter ---------------------------------------
    const Mode m = readMode();
    if (m != mode)
    {
        mode = m;
        nominalRole = nominal;
        role = nominal; // jeder (Neu-)Start beginnt mit der Grundrolle
        roleSinceMs = W.nowMs;
        ballNear = false;
        lineActive = false;
        attackReset();
    }

    if (mode == MODE_STOP)
    {
        stateName = "STOP";
        setFishing(false);
        nominalRole = nominal;
        haltAll();
        configService();
        return;
    }

    // ---- Linien-Backup hat Vorrang vor allem (auch beim Homing) -----------------------
    if (lineBackupUpdate())
    {
        stateName = "LINIE";
        setDribbler(false); // [ADV 9] Ball loslassen: nicht mit ins Aus ziehen
        lineBackupDrive();
        return;
    }

    if (mode == MODE_HOMING)
    {
        nominalRole = nominal;
        homingRun();
        return;
    }

    roleUpdate(nominal);
    if (role == ROLE_DEFENDER)
        defenderRun();
    else
        attackerRun();
}
