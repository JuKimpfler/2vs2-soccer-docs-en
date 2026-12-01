#include <Arduino.h>
#include <PDS.h>
#include <systemlib.h>
#include <Adafruit_NeoPixel.h>
#include <ConfigMenu.h>

systemlib sys;
bool identity = false;

const uint8_t minSpeed = 30;
const uint8_t maxSpeed = 100;

uint8_t role = 0;                      // 0 = not in game, 1 Attacker, 2 Verteidiger, 3 Alleine
bool ballFromPartner = false; // nur fuer PDS, in loop() nachgefuehrt

const float AKKU_MIN = 14.5f;   // [V] darunter wird man nicht Angreifer
const float PATH_HYST = 20.0f;  // [cm] so viel kuerzer muss der eigene Weg zum Ball sein, damit die Rolle wechselt
const float BALL_FAR = 9999.0f; // [cm] Ersatz-Pfadlaenge, wenn Ball/Position unbekannt (-1)

Adafruit_NeoPixel pixels(4 + 8, 22, NEO_GRB + NEO_KHZ800);
ConfigMenu config(pixels);




void partnerPos(int16_t &rx, int16_t &ry)
{
  rx = -1;
  ry = -1;
  if (sys.givePartnerLinked())
  {
    rx = (int16_t)lroundf(sys.datasync.PositionX2);
    ry = (int16_t)lroundf(sys.datasync.PositionY2);
  }
}


uint16_t fieldCm(float v, float maxCm)
{
  return (uint16_t)lroundf(constrain(v, 0.0f, maxCm));
}

void BALLANFAHRT()
{
  const float BEHIND_BALL = 11.0f; // [cm] Zielpunkt so weit hinter dem Ball (gegen die Spielrichtung)
  const float FACE_MAX = 30.0f;    // [Grad] liegt der Ball weiter seitlich, bleibt das Heading 0

  int16_t rx, ry;
  partnerPos(rx, ry); // Partner als Hindernis (vorher stand hier die EIGENE Position)

  if (!sys.giveTeamBallValid())
  {
    sys.setPathObstacles(-1, -1, rx, ry);
    sys.moveDir(0, 0, 0); // Ball weder selbst noch vom Partner gesehen: stehen bleiben
    return;
  }

  const float bx = sys.giveTeamBallX();
  const float by = sys.giveTeamBallY();

  // Richtung zum Ball (absolutes Heading), bei Partnerball aus den Positionen gerechnet
  const float dirToBall = sys.giveTeamBallDir();
  const int16_t ballAngle = (fabsf(dirToBall) < FACE_MAX) ? (int16_t)lroundf(dirToBall) : 0;

  sys.setPathObstacles((int16_t)lroundf(bx), (int16_t)lroundf(by), rx, ry);

  sys.moveToPointAvoid(fieldCm(bx, POS_FIELD_X_CM), fieldCm(by - BEHIND_BALL, POS_FIELD_Y_CM),
                       SPattern_LateBrake, maxSpeed, minSpeed, ballAngle); // Ball anfahren
}

void DEFENSE()
{
  const float TorX = POS_FIELD_X_CM * 0.5f;  // 91 cm, Tormitte
  const float TorY = 12.0f;                  // eigene Torlinie (12 cm vor der Wand, gespiegelt zum Gegnertor)
  const float MITTE_Y = POS_FIELD_Y_CM * 0.5f; // 121.5 cm, Mittellinie
  const float MIN_Y = TorY + 40.0f;          // 52 cm: mindestens 40 cm vor dem Tor
  const float MAX_Y = MITTE_Y - 30.0f;       // 91.5 cm: hoechstens bis 30 cm vor die Mittellinie
  const float ATTACK_Y = MITTE_Y - 20.0f;    // 101.5 cm: Ball dahinter -> Ball anfahren
  const float ATTACK_HYST = 5.0f;            // [cm] gegen Hin- und Herschalten an der Grenze

  if (!(sys.Position.XValid && sys.Position.YValid))
  {
    sys.moveDir(0, 0, 0); // Position unbekannt: stehen bleiben (Speed 0, Heading wird gehalten)
    return;
  }

  int16_t rx, ry;
  partnerPos(rx, ry);

  if (!sys.giveTeamBallValid())
  {
    sys.setPathObstacles(-1, -1, rx, ry); // sonst bliebe der alte Ball als Hindernis stehen
    sys.moveToPointAvoid(fieldCm(TorX, POS_FIELD_X_CM), fieldCm(MIN_Y, POS_FIELD_Y_CM), SPattern_LateBrake, maxSpeed, minSpeed, 0); // Ball unbekannt: vors Tor
    return;
  }

  const float bx = sys.giveTeamBallX();
  const float by = sys.giveTeamBallY();

  // Ball im eigenen Bereich (mehr als 20 cm hinter der Mittellinie): Ball anfahren
  static bool attackBall = false;
  if (by < ATTACK_Y - ATTACK_HYST)
    attackBall = true;
  else if (by > ATTACK_Y + ATTACK_HYST)
    attackBall = false;
  if (attackBall)
  {
    BALLANFAHRT();
    return;
  }

  float mx = (bx + TorX) * 0.5f;
  float my = (by + TorY) * 0.5f;

  const float clampedY = constrain(my, MIN_Y, MAX_Y);
  if (clampedY != my && fabsf(by - TorY) > 1.0f)
  {
    const float t = (clampedY - TorY) / (by - TorY); // Anteil der Strecke Tor -> Ball
    mx = TorX + (bx - TorX) * t;
    my = clampedY;
  }

  const float soll = Util.DirOf(bx - mx, by - my);

  sys.setPathObstacles((int16_t)lroundf(bx), (int16_t)lroundf(by), rx, ry);

  sys.moveToPointAvoid(fieldCm(mx, POS_FIELD_X_CM), fieldCm(my, POS_FIELD_Y_CM), SPattern_LateBrake, maxSpeed, minSpeed, (int16_t)lroundf(soll));
}

void AAAAANGRIFF()
{
  if (sys.Position.XValid && sys.Position.YValid)
  {
    int16_t rx, ry;
    partnerPos(rx, ry); // ohne Link -1: kein veralteter Partner als Hindernis

    sys.setPathObstacles(-1, -1, rx, ry);

    if (sys.Position.Y < 60) // weit hinten: Wandschuss
    {
      const float TorX = POS_FIELD_X_CM * 0.5f;  // 91 cm, Tormitte
      const float TorY = POS_FIELD_Y_CM - 12.0f; // 231 cm, gegnerische Torlinie (12 cm vor der Wand)
      const float BALL_R = 2.1f;                 // Ballmitte kommt nur bis Wand - Ballradius
      const float E = 0.5f;                      // Abprall: Anteil der Geschwindigkeit senkrecht zur Wand, der bleibt (kalibrieren!)
      const float AIM_TOL = 5.0f;                // [Grad] so genau muss der Roboter ausgerichtet sein


      const bool ballOk = sys.giveBallPosValid();
      const float bx = ballOk ? sys.giveBallX() : sys.Position.X;
      const float by = ballOk ? sys.giveBallY() : sys.Position.Y;

      const float WALL_DIST = 25.0f; // [cm] Robotermitte -> Wand an der Schussposition
      const float ARRIVE_TOL = 5.0f; // [cm] so nah muss der Roboter an der Schussposition sein

      static uint32_t lastCallMs = 0;
      static bool rightWall = false;
      static uint16_t targetX = 0, targetY = 0;
      if (millis() - lastCallMs > 200)
      {
        rightWall = sys.Position.X > TorX;
        targetX = (uint16_t)lroundf(rightWall ? POS_FIELD_X_CM - WALL_DIST : WALL_DIST);
        targetY = (uint16_t)lroundf(sys.Position.Y);
      }
      lastCallMs = millis();

      const float wallX = rightWall ? POS_FIELD_X_CM - BALL_R : BALL_R;
      const float a = fabsf(wallX - bx);
      const float b = fabsf(wallX - TorX) / E;
      const float wallY = by + (TorY - by) * a / (a + b); // Abprallpunkt an der Wand

      const float soll = Util.DirOf(wallX - bx, wallY - by); // Schussrichtung (Heading), schon waehrend der Fahrt eindrehen

      sys.moveToPointAvoid(targetX, targetY, SPattern_LateBrake, maxSpeed, minSpeed, (int16_t)lroundf(soll));

      const bool arrived = fabsf(sys.Position.X - targetX) < ARRIVE_TOL && fabsf(sys.Position.Y - targetY) < ARRIVE_TOL;
      const bool aligned = fabsf(Util.AMap(soll - sys.giveOrbitDir())) < AIM_TOL;
      const bool wallOk = wallY < TorY - 14.0f;
      if (arrived && aligned && wallOk && sys.giveHasBall())
      {
        sys.schuss();
        PDS.event("Wandschuss");
      }
    }
    else
    {
      sys.moveToPointAvoid((sys.Position.X > 45) ? 70 : 20, 100, SPattern_LateBrake, maxSpeed, minSpeed, Util.DirOf((sys.Position.X > 45) ? -35 : 35, 22));
    }
  }

  else
  {
    sys.moveDir(0, 0, 0); 
  }
}



void singleThread()
{
  // Logik fuer den Roboter, wenn er alleine ist
  if (sys.giveHasBall())
  {
    AAAAANGRIFF();
  }
  else
  {
    BALLANFAHRT();
  }
}

void defenderThread()
{
  DEFENSE();
}

void attackerThread()
{
  if (sys.giveHasBall())
  {
    AAAAANGRIFF();
  }
  else
  {
    BALLANFAHRT();
  }
}

void checkRole()
{
  // Partner weg oder nicht im Spiel -> alleine
  if (!sys.givePartnerLinked() || sys.datasync.Strategie2 == 0)
  {
    role = 3;
    return;
  }


  if (role == 3 || role == 0)
    role = identity ? 1 : 2; // Partner (wieder) da: mit der Startrolle weitermachen

  const bool iHaveBall = sys.giveHasBall();
  const bool otherHasBall = sys.datasync.hasBall2;
  if (iHaveBall && !otherHasBall)
  {
    role = 1;
    return;
  }
  if (otherHasBall && !iHaveBall)
  {
    role = 2;
    return;
  }

  // Sonst entscheidet die A*-Pfadlaenge zum Ball [cm], -1 = Ball/Position unbekannt -> sehr weit
  const float myPath = (sys.giveBallPathCm() >= 0) ? sys.giveBallPathCm() : BALL_FAR;
  const float otherPath = (sys.datasync.BallPath2 >= 0) ? sys.datasync.BallPath2 : BALL_FAR;

  if (role == 2 && myPath < otherPath - PATH_HYST && sys.datasync.BatteryVoltage > AKKU_MIN)
    role = 1; // Verteidiger -> Angreifer
  else if (role == 1 && myPath > otherPath + PATH_HYST && sys.datasync.BatteryVoltage2 > AKKU_MIN)
    role = 2; // Angreifer -> Verteidiger
}

void setup()
{
  // initialize() startet PDS mit und bindet die Systemwerte auf die festen
  // Kanaele 0..25 (siehe systemlib::setupPDS() / docs/PDS_Belegung.md).
  // Telemetrie laeuft danach von allein -- PDS.update() steckt in
  // sys.readSensors() und wird unten in jedem Durchlauf erreicht.
  sys.initialize();
  pinMode(21, INPUT);
  identity = digitalRead(21);
  role = identity ? 1 : 2;

  PDS.track("Identity", &identity);
  PDS.track("Ball_vom_Partner", &ballFromPartner);
  PDS.log(identity ? "Start als Roboter 1" : "Start als Roboter 2");

  config.begin(3); // custom ConfigMenu
}

void loop()
{
  sys.readSensors();
  ballFromPartner = sys.giveTeamBallFromPartner(); // nur Anzeige im PDS
  uint8_t buttons[5];
  sys.giveButtonStates(buttons);

  config.handleButton(buttons[2]); // cycle config

  // if start switch
  const bool inGame = sys.giveStart();
  if (inGame) // Game Loop
  {
    sys.enableVMOT();
    sys.enableVDRIB(config.dribbler());

    checkRole();

    if (role == 1) // Angreifer
    {
      attackerThread();
    }
    else if (role == 2) // Verteidiger
    {
      defenderThread();
    }
    else if (role == 3) // Alleine
    {
      singleThread();
    }
  }
  else if (sys.giveExpStartSwitch()) // wird nur ausgeführt wenn RCJ Modul vorhanden !!!!
  {
    sys.enableVMOT();
    sys.enableVDRIB(config.dribbler());

    if (buttons[0] == fancy_CLICKED) // move to point
    {
      PDS.event("Zielpunkt anfahren");
      if (identity)
        sys.moveToPoint(50, 50, 20, 0);
      else
        sys.moveToPoint(50, 30, 20, 0);
    }

    if (buttons[0] == fancy_DOUBLE_CLICK)
      sys.calibIR(); // ir Calibration

    if (buttons[0] == fancy_LONG_PRESS)
    {
      sys.resetLineCalibration(); // Boden neu messen (300 ms), Roboter dabei nicht auf eine Linie stellen
      PDS.event("Linie kalibrieren");
    }

    if (buttons[1] == fancy_CLICKED)
      ; // Cam CalibrationW

    if (buttons[4] == fancy_CLICKED)
    {
      sys.schuss();
    }
  }
  else // Motor aus
  {
    sys.disableVMOT();
    sys.disableVDRIB();
  }

  sys.datasync.Strategie = inGame ? role : 0; // an den Partner: 0 = nicht im Spiel, sonst eigene Rolle

  if (millis() % 200 < 3)
    config.showLeds(!inGame); // im Spiel alle LEDs aus, danach wieder an
}
