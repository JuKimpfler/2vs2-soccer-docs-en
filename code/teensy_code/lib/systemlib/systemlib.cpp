#include <systemlib.h>

/* -------------- Instanzen -------------- */

Timer timer;

I2C_bus i2cIR(I2C_IR);
Device_handle ir_ring_handle = {i2cIR, I2C_target{IR_ADDRESS}};
IR_ring ir_ring(ir_ring_handle);

INA219 INA219_Main(INA_MAIN_ADDRESS);
INA219 INA219_Motor(INA_MOTOR_ADDRESS);

TCA9534DW SW_EXP(&I2C_SW, SW_SWITCH_ADDRESS);
TCA9534DW Button_EXP(&I2C_SW, SW_BUTTON_ADDRESS);
TCA9534DW Motor12_EXP(&I2C_MAIN, EXP_MO12_ADDRESS); // IC9: ESCON-Bits 0..7
TCA9534DW Motor34_EXP(&I2C_MAIN, EXP_MO34_ADDRESS); // IC7: ESCON-Bits 8..15
TCA9534DW Power_EXP(&I2C_MAIN, EXP_POWER_ADDRESS);  // IC8

// IC8 im Betrieb, wie CheckSystems::hardwareInit(): VMOT, VDRIB, Lichtschranke
// und Linien-LEDs ein; I2C_INTERCON_3V3_EN bleibt LOW (= Intercon versorgt).
constexpr uint8_t POWER_EXP_RUN = (1 << VDRIB_EN) | (1 << VMOT_EN) | (1 << LIGHT_BARRIER_EN) | (1 << LINE_EN);

ADC108S102 ADC_Motor(&SPI, ADC108S102_Motor_CS);
ADC108S102 ADC_Line1(&SPI, SPI2_DEC_A, SPI2_DEC_B, SPI2_DEC_C, 0);
ADC108S102 ADC_Line2(&SPI, SPI2_DEC_A, SPI2_DEC_B, SPI2_DEC_C, 1);
ADC108S102 ADC_Line3(&SPI, SPI2_DEC_A, SPI2_DEC_B, SPI2_DEC_C, 2);
ADC108S102 ADC_Line4(&SPI, SPI2_DEC_A, SPI2_DEC_B, SPI2_DEC_C, 3);
ADC108S102 ADC_Line5(&SPI, SPI2_DEC_A, SPI2_DEC_B, SPI2_DEC_C, 4);
ADC108S102 ADC_Line6(&SPI, SPI2_DEC_A, SPI2_DEC_B, SPI2_DEC_C, 5);

constexpr float TS_NOMINAL = 0.005f; // nur Fallback fuer cfg.Ts, siehe loop()
PID *headingControllerP = nullptr;
ADRC *headingControllerA = nullptr;
PID *headingControllerPSlow = nullptr;  // zweites Dreh-Profil "Slow", siehe setupHeadingController()
ADRC *headingControllerASlow = nullptr;
uint32_t lastMicrosContrl = 0;

// Dreh-Profil "Slow": gleiche Strecke, weniger Bandbreite und Stellrate --
// fuer die ruhige Drehung in der Ecke zum Tor. "Instant" ist das bisherige Verhalten.
#ifndef HEADING_SLOW_WC
#define HEADING_SLOW_WC 6.0f
#endif
#ifndef HEADING_SLOW_WO
#define HEADING_SLOW_WO 30.0f
#endif
#ifndef HEADING_SLOW_KP
#define HEADING_SLOW_KP 0.08f
#endif
#ifndef HEADING_SLOW_RATE
#define HEADING_SLOW_RATE 3.0f
#endif

#ifndef EXP_READ_PERIOD_MS
#define EXP_READ_PERIOD_MS 50 // Leseintervall Switchboard (Schalter, Taster, Start, RCJ)
#endif

// fancyBTN-Schwellen passend zur Abfragezeit. Die Taster werden nur alle EXP_READ_PERIOD_MS
// gelesen (Teensy-I2C bzw. ESP32), feiner als dieses Raster sieht fancyBTN keine Flanke.
//  - Doppelklick-Fenster: 8 Leseperioden (400 ms bei 50 ms). Darin muss der zweite Druck
//    kommen; um genau diese Zeit wird auch ein einfacher Klick verzoegert gemeldet.
//  - Entprellung: knapp unter 1 Leseperiode (40 ms). Damit zaehlt schon ein Loslassen, das
//    nur bei EINER Abfrage zu sehen war (schneller Doppelklick). Preis: erwischt eine Abfrage
//    zufaellig ein Prellen, kann daraus ein Doppelklick werden (selten, Prellen << 50 ms).
//  - Long-Press: 1,5 s (Einheit 500 ms), wird beim Loslassen gemeldet.
constexpr uint16_t BTN_DOUBLE_WINDOW_MS = 8 * EXP_READ_PERIOD_MS;
constexpr uint16_t BTN_DEBOUNCE_MS = EXP_READ_PERIOD_MS - 10;
constexpr uint16_t BTN_LONG_PRESS_MS = 1000;
static_assert(BTN_LONG_PRESS_MS % 500 == 0, "fancyBTN-Long-Press nur in 500-ms-Schritten");
static_assert(BTN_DOUBLE_WINDOW_MS / 2 <= 255 && BTN_DEBOUNCE_MS <= 255, "fancyBTN-Parameter sind uint8_t");
static_assert(BTN_DEBOUNCE_MS < BTN_DOUBLE_WINDOW_MS, "Entprellzeit muss kuerzer als das Doppelklick-Fenster sein");
#define BTN_ARGS (uint8_t)(BTN_DOUBLE_WINDOW_MS / 2), (uint8_t)(BTN_LONG_PRESS_MS / 500), (uint8_t)BTN_DEBOUNCE_MS, false

fancyBTN BTN1(BTN_ARGS);
fancyBTN BTN2(BTN_ARGS);
fancyBTN BTN3(BTN_ARGS);
fancyBTN BTN4(BTN_ARGS);
fancyBTN BTN5(BTN_ARGS);

CamC Cam1;
CamC Cam2;

// Vorwaertsdeklarationen: beide werden weiter oben benutzt, als sie definiert sind
// (initialize() -> buildBallLut(), updateMotors() -> swValid). Ohne sie baut die Datei nicht.
static void buildBallLut();
static bool swValid = false; // SwitchBoard-Bytes gueltig, gesetzt in readExpanders()

/* -------------- System Worker -------------- */

void systemlib::initialize()
{
    // Sollwerte zuerst auf 0, bevor VMOT/VDRIB freigegeben werden
    const uint8_t pwmPins[5] = {MotorVL_PWM, MotorVR_PWM, MotorHL_PWM, MotorHR_PWM, MotorDR_PWM};
    for (uint8_t i = 0; i < 5; i++)
    {
        pinMode(pwmPins[i], OUTPUT);
        analogWrite(pwmPins[i], 0);
    }
    pinMode(KICKER_PORT, OUTPUT);
    digitalWrite(KICKER_PORT, LOW);
    pinMode(SPI_TNS_CS, OUTPUT); // Bottom-Platine waehlt ueber den Decoder, CS bleibt inaktiv
    digitalWrite(SPI_TNS_CS, HIGH);
    pinMode(ROBO_ID, INPUT);

    Wire1.begin();
    Wire1.setClock(1000000);

// Ausgangsregister VOR der Richtung setzen: nach dem Einschalten steht es
// auf 0xFF, ein setup(false) als erstes zoege alle ESCON-Freigaben auf HIGH.
#if SYS_EN_MOTORS
    Motor12_EXP.write(0x00);
    Motor12_EXP.setup(false);
    Motor34_EXP.write(0x00);
    Motor34_EXP.setup(false, false, false, false, false, false, true, true); // P6/P7 = SWITCH1/BUTTON1
#endif
    Power_EXP.write(POWER_EXP_RUN);
    Power_EXP.setup(false);
    enableVMOT();
    enableVDRIB();
    disableLIGHTBARRIER();
    enableLINE();
    enableI2C();
#if SYS_EN_SWITCHBOARD && !SYS_SWITCHBOARD_ON_ESP
    SW_EXP.setup(true);
    Button_EXP.setup(true);
#endif
    readExpanders();

    SPI.begin();

    USBC_UART.begin(115200);

#if SYS_EN_POWER
    INA219_Main.begin(Wire1);
    INA219_Motor.begin(Wire1);

    INA219_Main.setMaxCurrentShunt(25, 0.005);
    INA219_Motor.setMaxCurrentShunt(20, 0.005);
#endif

    buildBallLut(); // einmalig, ~1300 Halbierungen

#if DPDS_Mode == D_Mode_Test
    PDS.init();
    setupPDS();
#endif

    MoDataVL.ID = MotorVL_ID;
    MoDataVR.ID = MotorVR_ID;
    MoDataHL.ID = MotorHL_ID;
    MoDataHR.ID = MotorHR_ID;
    MoDataDR.ID = MotorDR_ID;

    // Hardware-Anbindung der Move-Library (lib/Move): Position, Heading, Raeder
    move.hooks.position = [this](float &x, float &y) -> bool
    {
        x = Position.X;
        y = Position.Y;
        return x >= 0.0f && y >= 0.0f;
    };
    move.hooks.heading = [this]() -> float
    { return BNO_OrbitDir; };
    move.hooks.setHeadingRad = [this](float rad, bool slow)
    { setHeading(rad, slow); };
    move.hooks.headingOutput = [this]() -> float
    { return giveHeadingController(); };
    move.hooks.setWheel = [this](uint8_t wheel, int8_t speed, bool enable, bool brake)
    {
        const uint8_t ids[4] = {MoDataVL.ID, MoDataVR.ID, MoDataHL.ID, MoDataHR.ID};
        setMotorData(ids[wheel & 3], speed, enable, brake);
    };

    // ir_ring.read_gains(IR_Gains);
    // ir_ring.read_offsets(IR_Offsets);

    setDebugTimeout(0);

    // Immer, auch bei SYS_EN_LINE 0: parkt den Decoder auf Adresse 7 (kein Chip).
    // Sonst haengen die Adresspins in der Luft und ein Linien-ADC kann auf dem
    // gemeinsamen SPI-Bus in den Motor-ADC (IC10) hineinfunken.
    ADC_Line1.init();
    ADC_Line2.init();
    ADC_Line3.init();
    ADC_Line4.init();
    ADC_Line5.init();
    ADC_Line6.init();
#if SYS_EN_MOTORS
    ADC_Motor.init();
#endif

    setupHeadingController();

    guards.add(gIR, SB_T_IR);
    guards.add(gLine, SB_T_LINE);
    guards.add(gExp, SB_T_EXP);
    guards.add(gIna, SB_T_INA);

    datasync.begin();

    Cam1.init(UART_CAM1);
    Cam1.setSign(false);
    Cam2.init(UART_CAM2);
    Cam2.setSign(false);
}

float systemlib::giveOrbitDir()
{
    return BNO_OrbitDir;
}

void systemlib::readSensors(void)
{
    // Gesamtzykluszeit (readSensors -> readSensors, inkl. Anwenderlogik und Pathfinder)
    {
        const uint32_t nowUs = micros();
        if (cycStat.lastUs != 0)
        {
            const uint32_t d = nowUs - cycStat.lastUs;
            if (d < cycStat.minUs)
                cycStat.minUs = d;
            if (d > cycStat.maxUs)
                cycStat.maxUs = d;
            cycStat.sumUs += d;
            cycStat.n++;

            // Anzeigewerte aus der echten Zykluszeit (read -> read). Vorher kamen sie aus
            // timer.cycle, das mehrfach mitten im Zyklus auf 0 gesetzt wird -> nur Teilabschnitt.
            cycleTime_us = (d > 65535u) ? 65535u : (uint16_t)d;
            const uint32_t ms = (d + 500u) / 1000u;
            cycleTime = (ms > 65535u) ? 65535u : (uint16_t)ms;

            // Bei zu langem Zyklus Verursacher unter den Sensoren suchen und NUR diesen abschalten
            guards.endCycle(d);
            sensorMask = guards.mask();

            // Deadline-Zaehler: jeder Zyklus ueber CYCLE_WARN_US (Regler rechnet dann mit grossem dt)
            if (d > (uint32_t)CYCLE_WARN_US)
            {
                cycleOverCount++;
                cycStat.overWin++;
                cycleOverLast_us = d;
            }
        }
        cycStat.lastUs = nowUs;
    }

    // Zyklische Messung der Laufzeit in ms (read -> read)
    timer.cycle = 0;
    timer.cycle_us = 0;

    delay(debugTimeout);

    Cam1.Update(BNO_OrbitDir); // <1µs
    Cam2.Update(BNO_OrbitDir); // <1µs

    readIR(); // 260µs

    updateArray(); // <1µs

    updateLine(); // 250µs

    timer.cycle = 0;
    timer.cycle_us = 0;

    readExpanders(); // 200µs

    datasync.update(); // 2-4µs

    Position.X = datasync.PositionX;
    Position.Y = datasync.PositionY;
    Position.XValid = datasync.Position_XVal;
    Position.YValid = datasync.Position_YVal;
    Position.AtGoal = datasync.Position_AtGoal;
    Position.Certainty = datasync.Position_Cert;

    datasync.Motor_SpeedVL = MoDataVL.Speed_real;
    datasync.Motor_SpeedVR = MoDataVR.Speed_real;
    datasync.Motor_SpeedHL = MoDataHL.Speed_real;
    datasync.Motor_SpeedHR = MoDataHR.Speed_real;

    updateBallPath(); // A*-Pfadlaenge zum Ball, hoechstens PF_SLICE_US

    datasync.BallPositionX = Ball_Position.X;
    datasync.BallPositionY = Ball_Position.Y;
    datasync.BallPath = ballPathCm;
    datasync.hasBall = giveHasBall();
    // datasync.Strategie setzt der Sketch (Rolle), siehe src/main.cpp

    updateTeamBall(); // nach dem Senden: an den Partner geht nur der EIGENE Ball

#if DPDS_Mode != D_Mode_Test
    // Im Game-Modus liest sonst niemand den INA219 -- Akkuspannung fuer den
    // anderen Roboter mit 10 Hz nachfuehren (im Test-Modus macht das der Block unten).
    if (timer.power >= 100)
    {
        if (gIna.allow()) // abgeschaltet: alter Wert bleibt stehen
        {
            gIna.begin();
            Akku_V = giveMainVoltage();
            gIna.end();
        }
        timer.power = 0;
    }
#endif
    datasync.BatteryVoltage = Akku_V;

    BNO_OrbitDir = datasync.BNO_Heading;
    sensorMaskEsp = (uint32_t)datasync.sensorMaskEsp;
    BNO_Valid = !(sensorMaskEsp & (1UL << SB_ESP_BNO)); // BNO055 auf dem ESP weg/abgeschaltet

#if DPDS_Mode == D_Mode_Test
    // Werte fuer die PDS-Kanaele nachfuehren. Die INA219 haengen am I2C und
    // kosten je Abfrage spuerbar Zeit -- Akkuspannung aendert sich nicht im
    // 100-Hz-Takt, 10 Hz reichen voellig.
    uptime_s = millis() / 1000.0f;
    if (timer.power >= 100)
    {
        const uint32_t powerMs = timer.power; // Zeit seit der letzten Messung
        timer.power = 0;
        timer.cycle = 0;
        timer.cycle_us = 0;
        if (gIna.allow()) // abgeschaltet: alte Werte bleiben stehen
        {
            gIna.begin();
            Akku_V = giveMainVoltage();
            Akku_I = giveMainCurrent();
            Motor_V = giveMotorVoltage();
            Motor_I = giveMotorCurrent();
            if (Energy_reset == true)
            {
                Energy_reset_t = 0;
                Energy = 0;
                Energy_reset = false;
            }
            if (Akku_V > 0.0f) // -100 V = INA219 antwortet nicht, Leistung waere Muell
                Energy += INA219_Main.getPower() * (powerMs / 3600000.0f); // W * ms -> Wh
            gIna.end();
        }
    }

    updatePDS();
    PDS.update();
#endif

    updateHeadingController();

    updateMotors(); // 70-160µs

    kickUpdate(100); // 100ms Kicker-Impuls

    if ((timer.BNOCalib > 200))
    {
        datasync.BNO_Calib = false;
    }

    // cycleTime / cycleTime_us werden oben aus der Zeit zwischen zwei readSensors()-Aufrufen gesetzt
}

float systemlib::giveCam2Angle()
{
    return Cam2.give_Angle();
}

float systemlib::giveCam1Angle()
{
    return Cam1.give_Angle();
}

/* -------------- PDS (Power Debug System) -------------- */

// Wie oft die langsamen Anzeige-Werte gelesen werden (Chiptemperatur,
// Lichtschranke, ROBO_ID, SWITCH1/BUTTON1 der Main-Platine) [ms].
#ifndef PDS_SLOW_PERIOD_MS
#define PDS_SLOW_PERIOD_MS 100
#endif
// Wie oft die 16 Rohwerte und die 8 TSSP des IR-Rings fuer die Anzeige geholt
// werden [ms]. Das sind zwei zusaetzliche I2C-Zugriffe (~0,5 ms) -- nur im
// Test-Modus, im Spiel liest readIR() weiterhin nur Winkel und Abstand.
// 0 = gar nicht, die Kanaele IR1..IR16 / TSSP1..8 bleiben dann auf 0.
#ifndef PDS_IR_RAW_PERIOD_MS
#define PDS_IR_RAW_PERIOD_MS 50
#endif
// Ball in der Feldansicht der GUI (nur Anzeige, siehe updatePDS()).
#ifndef PDS_BALL_DIST_TO_CM
#define PDS_BALL_DIST_TO_CM 0.1f // IR_Distance [mm] -> cm
#endif
// Vollausschlag von MotorData::Speed_real (ADC108S102::scaleMotorRpm: 0 V / 3,3 V
// am ESCON-Analogausgang = -/+ dieser Wert) -> 100 % in den PDS-Kanaelen Motor_Ist_*.
#ifndef PDS_MOTOR_IST_FULLSCALE
#define PDS_MOTOR_IST_FULLSCALE MOTOR_RPM_FULLSCALE
#endif
#ifndef PDS_BALL_ANGLE_SIGN
#define PDS_BALL_ANGLE_SIGN 1.0f // +1: positiver Ballwinkel = links, -1 = rechts
#endif

#if DPDS_Mode == D_Mode_Test

// Der Kanalplan steht in lib/PDS/pds_channels.h. Passt er nicht zu den
// Feldern hier oder zu den build_flags, faellt das beim Uebersetzen auf und
// nicht erst an einer falschen Anzeige.
static_assert(PDS_AUTO_CHANNEL_BASE >= PDS_CH_SKETCH_ERSTER,
              "PDS_AUTO_CHANNEL_BASE (platformio.ini) liegt in den festen Systemkanaelen -- "
              "PDS.plot()/PDS.track() im Sketch wuerden sie ueberschreiben");
static_assert(ACTIVE_CHANNELS > PDS_CH_SW_GUELTIG,
              "ACTIVE_CHANNELS (platformio.ini) ist kleiner als der Kanalplan");
static_assert(PDS_CH_LINIE_LETZTER - PDS_CH_LINIE_ERSTER + 1 == PDS_LINIE_ANZAHL, "Kanalplan: Linie");
static_assert(PDS_CH_IR_LETZTER - PDS_CH_IR_ERSTER + 1 == PDS_IR_ANZAHL, "Kanalplan: IR");
static_assert(PDS_CH_TSSP_LETZTER - PDS_CH_TSSP_ERSTER + 1 == PDS_TSSP_ANZAHL, "Kanalplan: TSSP");
static_assert(PDS_CH_SW_LETZTER - PDS_CH_SW_ERSTER + 1 == 5, "Kanalplan: Schalter");
static_assert(PDS_CH_BTN_LETZTER - PDS_CH_BTN_ERSTER + 1 == 5, "Kanalplan: Taster");

extern "C" float tempmonGetTemp(void); // Teensy-Core (tempmon.c)

/// Bindet ein Feld gleichartiger Werte an aufeinanderfolgende Kanaele und
/// nennt sie "<praefix>1", "<praefix>2", ... -- die Zaehlung beginnt wie auf
/// den Platinen bei 1. PDS kopiert den Namen, der Puffer hier darf vergehen.
template <typename T, size_t N>
static void pdsBindArray(const char *prefix, T (&values)[N], int firstChannel, const char *unit = nullptr)
{
    char name[CHANNEL_NAME_MAXLEN];
    for (size_t i = 0; i < N; i++)
    {
        snprintf(name, sizeof(name), "%s%u", prefix, (unsigned)(i + 1));
        PDS.bind(name, &values[i], firstChannel + (int)i, unit);
    }
}

#endif // D_Mode_Test

/**
 * Bindet die Systemwerte an FESTE PDS-Kanaele.
 *
 * Die Nummern stehen in lib/PDS/pds_channels.h -- dieselbe Datei benutzt
 * lib/PDS/channel_config.h fuer die Ansichten der GUI. Hier und dort steht
 * deshalb nie eine nackte Zahl. Uebersicht: docs/PDS_Belegung.md.
 *
 * Ab PDS_CH_SKETCH_ERSTER vergibt PDS.plot()/PDS.track() im Sketch
 * automatisch -- dafuer sorgt -DPDS_AUTO_CHANNEL_BASE in platformio.ini.
 *
 * bind() merkt sich nur den Zeiger; die Bibliothek holt die Werte danach
 * selbstaendig 100x/s ab. Im loop() ist dafuer nichts mehr zu tun.
 */
void systemlib::setupPDS(void)
{
#if DPDS_Mode == D_Mode_Test

    // Firmware-Stand, damit in der GUI sichtbar ist, welcher Code auf welchem
    // Roboter laeuft. Die Makros kommen aus den build_flags in platformio.ini.
#if defined(BUILD_VERSION) && defined(BUILD_DATE) && defined(BUILD_TIME)
    // setFirmwareVersion() kopiert in einen eigenen Puffer -- der String hier
    // darf danach wieder verschwinden.
    const String version = "v" + String(BUILD_VERSION) +
                           " (Build " + String(BUILD_DATE) +
                           " " + String(BUILD_TIME) + ")";
    PDS.setFirmwareVersion(version.c_str());
#endif

    /* ---- System -------------------------------------------------------- */
    PDS.bind("Timer", &uptime_s, PDS_CH_TIMER, "s");
    PDS.bind("CPU_Temp", &pds.cpuTemp, PDS_CH_CPU_TEMP, "°C");
    PDS.bind("Zykluszeit", &cycleTime, PDS_CH_ZYKLUS_MS, "ms");
    PDS.bind("Zykluszeit_us", &cycleTime_us, PDS_CH_ZYKLUS_US, "us");
    PDS.bind("Zyklus_zu_lang", &cycleOverCount, PDS_CH_ZYKLUS_ZU_LANG); // Zaehler: Zyklen > CYCLE_WARN_US
    PDS.bind("Sensoren_aus", &sensorMask, PDS_CH_SENSOREN_AUS);         // SensorGuard Teensy: Bit gesetzt = abgeschaltet
    PDS.bind("Sensoren_aus_ESP", &sensorMaskEsp, PDS_CH_SENSOREN_AUS_ESP);
    PDS.bind("ESP_Link", &pds.espLink, PDS_CH_ESP_LINK);
    PDS.bind("ESP_Zyklus", &datasync.cycle_esp, PDS_CH_ESP_ZYKLUS_US, "us");
    PDS.bind("Robo_ID", &pds.roboId, PDS_CH_ROBO_ID);

    /* ---- Versorgung ---------------------------------------------------- */
    PDS.bind("Akku_V", &Akku_V, PDS_CH_AKKU_V, "V");
    PDS.bind("Akku_I", &Akku_I, PDS_CH_AKKU_I, "mA");
    PDS.bind("Motor_V", &Motor_V, PDS_CH_MOTOR_V, "V");
    PDS.bind("Motor_I", &Motor_I, PDS_CH_MOTOR_I, "mA");

    /* ---- Lage und Position --------------------------------------------- */
    PDS.bind("Heading", &BNO_OrbitDir, PDS_CH_HEADING, "°");
    PDS.bind("Pos_X", &Position.X, PDS_CH_POS_X, "cm");
    PDS.bind("Pos_Y", &Position.Y, PDS_CH_POS_Y, "cm");
    PDS.bind("Pos_Guete", &Position.Certainty, PDS_CH_POS_GUETE);
    PDS.bind("Pos_AmTor", &Position.AtGoal, PDS_CH_POS_AM_TOR);
    PDS.bind("Feld_Robo_X", &pds.feldRoboX, PDS_CH_FELD_ROBO_X, "cm");
    PDS.bind("Feld_Robo_Y", &pds.feldRoboY, PDS_CH_FELD_ROBO_Y, "cm");
    PDS.bind("Feld_Ball_X", &pds.feldBallX, PDS_CH_FELD_BALL_X, "cm");
    PDS.bind("Feld_Ball_Y", &pds.feldBallY, PDS_CH_FELD_BALL_Y, "cm");

    /* ---- Motoren ------------------------------------------------------- */
    // Speed_real kommt in der Skala des Motor-ADC (+-PDS_MOTOR_IST_FULLSCALE),
    // die Anzeige (Drehanzeige, Vollausschlag 100) rechnet in % -- deshalb der
    // Umweg ueber pds.ist*, siehe updatePDS().
    PDS.bind("Motor_Ist_VL", &pds.istVL, PDS_CH_MOTOR_IST_VL, "%");
    PDS.bind("Motor_Ist_VR", &pds.istVR, PDS_CH_MOTOR_IST_VR, "%");
    PDS.bind("Motor_Ist_HL", &pds.istHL, PDS_CH_MOTOR_IST_HL, "%");
    PDS.bind("Motor_Ist_HR", &pds.istHR, PDS_CH_MOTOR_IST_HR, "%");
    PDS.bind("Motor_Soll_VL", &pds.sollVL, PDS_CH_MOTOR_SOLL_VL, "%");
    PDS.bind("Motor_Soll_VR", &pds.sollVR, PDS_CH_MOTOR_SOLL_VR, "%");
    PDS.bind("Motor_Soll_HL", &pds.sollHL, PDS_CH_MOTOR_SOLL_HL, "%");
    PDS.bind("Motor_Soll_HR", &pds.sollHR, PDS_CH_MOTOR_SOLL_HR, "%");
    PDS.bind("Dribbler_Soll", &pds.sollDR, PDS_CH_MOTOR_SOLL_DR, "%");
    PDS.bind("Motor_Strom_VL", &MoDataVL.Current, PDS_CH_MOTOR_STROM_VL);
    PDS.bind("Motor_Strom_VR", &MoDataVR.Current, PDS_CH_MOTOR_STROM_VR);
    PDS.bind("Motor_Strom_HL", &MoDataHL.Current, PDS_CH_MOTOR_STROM_HL);
    PDS.bind("Motor_Strom_HR", &MoDataHR.Current, PDS_CH_MOTOR_STROM_HR);
    PDS.bind("Motoren_gesperrt", &pds.gesperrt, PDS_CH_MOTOR_GESPERRT);

    /* ---- Main-Platine: Schalter, Kameras, Lichtschranke ---------------- */
    PDS.bind("Main_SW1", &pds.mainSw1, PDS_CH_MAIN_SW1);
    PDS.bind("Main_BTN1", &pds.mainBtn1, PDS_CH_MAIN_BTN1);
    PDS.bind("Cam1_Winkel", &pds.cam1, PDS_CH_CAM1_WINKEL, "°");
    PDS.bind("Cam2_Winkel", &pds.cam2, PDS_CH_CAM2_WINKEL, "°");
    PDS.bind("Lichtschranke", &pds.lichtschranke, PDS_CH_LICHTSCHRANKE);

    /* ---- Linie --------------------------------------------------------- */
    PDS.bind("Linie_Winkel", &LineWinkel, PDS_CH_LINIE_WINKEL, "°");
    PDS.bind("Linie_Tiefe", &LineDepth, PDS_CH_LINIE_TIEFE);
    PDS.bind("Linie_erkannt", &LinePresent, PDS_CH_LINIE_ERKANNT);
    pdsBindArray("L", line_array, PDS_CH_LINIE_ERSTER); // L1..L48, Rohwerte

    /* ---- Ball (IR-Ring) ------------------------------------------------ */
    PDS.bind("Ball_Winkel", &IR_Angle, PDS_CH_BALL_WINKEL, "°");
    PDS.bind("Ball_Dist", &IR_Distance, PDS_CH_BALL_DIST);
    PDS.bind("Ball_Roh_Winkel", &IR_rawAngle, PDS_CH_BALL_ROH_WINKEL, "°");
    PDS.bind("Ball_Roh_Dist", &IR_rawDistance, PDS_CH_BALL_ROH_DIST);
    PDS.bind("Hat_Ball", &pds.hatBall, PDS_CH_HAT_BALL);
    pdsBindArray("IR", IR_rawSensorData, PDS_CH_IR_ERSTER); // IR1..IR16, siehe PDS_IR_RAW_PERIOD_MS
    pdsBindArray("TSSP", IR_TSSP, PDS_CH_TSSP_ERSTER);      // TSSP1..TSSP8

    /* ---- SwitchBoard --------------------------------------------------- */
    PDS.bind("Start", &startSwitch, PDS_CH_START);
    pdsBindArray("SW", SWI, PDS_CH_SW_ERSTER);              // SW1..SW5
    pdsBindArray("BTN", fancyBTNstates, PDS_CH_BTN_ERSTER); // BTN1..BTN5, fancyBTN-Statuscode
    PDS.bind("RCJ", &RCJ, PDS_CH_RCJ);
    PDS.bind("RCJ_erkannt", &RCJ_present, PDS_CH_RCJ_ERKANNT);
    PDS.bind("RCJ_Disable", &RCJ_Disable, PDS_CH_RCJ_DISABLE);
    PDS.bind("SW_gueltig", &pds.swGueltig, PDS_CH_SW_GUELTIG);

    /* ---- Radar (Messwerte kommen per SerialSync vom ESP32) -------------- */
    // Reihenfolge wie RadarPos in lib/RadarArray auf dem ESP:
    // Vo (vorne), Re (rechts), Hi (hinten), Li (links).
    static const char *const radarPos[4] = {"Vo", "Re", "Hi", "Li"};
    char name[CHANNEL_NAME_MAXLEN];
    for (uint8_t i = 0; i < 4; i++)
    {
        snprintf(name, sizeof(name), "Radar_Dist_%s", radarPos[i]);
        PDS.bind(name, &datasync.Radar_Dist[i], PDS_CH_RADAR_DIST + i, "cts");
        snprintf(name, sizeof(name), "Radar_Staerke_%s", radarPos[i]);
        PDS.bind(name, &datasync.Radar_Strenght[i], PDS_CH_RADAR_STAERKE + i, "mdB");
        snprintf(name, sizeof(name), "Radar_Peaks_%s", radarPos[i]);
        PDS.bind(name, &datasync.Radar_Peaks[i], PDS_CH_RADAR_PEAKS + i);
        snprintf(name, sizeof(name), "Radar_OK_%s", radarPos[i]);
        PDS.bind(name, &datasync.Radar_Con[i], PDS_CH_RADAR_OK + i);
    }

    /* ---- Motor-Diagnose: ESCON-Rueckmeldung roh ------------------------ */
    // Steht Motor_AO_Drehz_* beim Fahren fest (0 mV, 3300 mV oder genau
    // 1650 mV), liefert der ESCON keine Drehzahl -- Analogausgang in ESCON
    // Studio konfigurieren oder Leitung pruefen. Bewegt er sich, aber
    // Motor_Ist_* bleibt 0, passt die Umrechnung (MOTOR_RPM_FULLSCALE) nicht.
    static const char *const motPos[4] = {"VL", "VR", "HL", "HR"};
    MotorData *const mot[4] = {&MoDataVL, &MoDataVR, &MoDataHL, &MoDataHR};
    for (uint8_t i = 0; i < 4; i++)
    {
        snprintf(name, sizeof(name), "Motor_AO_Drehz_%s", motPos[i]);
        PDS.bind(name, &mot[i]->AO_rpm_mV, PDS_CH_MOTOR_AO_DREHZ + i, "mV");
        snprintf(name, sizeof(name), "Motor_AO_Strom_%s", motPos[i]);
        PDS.bind(name, &mot[i]->AO_cur_mV, PDS_CH_MOTOR_AO_STROM + i, "mV");
        snprintf(name, sizeof(name), "Motor_Richtung_%s", motPos[i]);
        PDS.bind(name, &pds.richtung[i], PDS_CH_MOTOR_RICHTUNG + i);
    }

#endif // D_Mode_Test
}

/**
 * Fuehrt die Anzeige-Werte in pds.* nach (siehe PdsMirror in systemlib.h).
 * Laeuft jeden Zyklus direkt vor PDS.update(); alles mit Buszugriff ist
 * gedrosselt (PDS_SLOW_PERIOD_MS, PDS_IR_RAW_PERIOD_MS).
 */
void systemlib::updatePDS(void)
{
#if DPDS_Mode == D_Mode_Test
    // Sollwert mit Vorzeichen: Speed ist der Betrag, die Richtung steht in Dir
    // (siehe setMotorData()). Ein direkt negativ gesetzter Speed bleibt negativ.
    auto signedSpeed = [](const MotorData &m) -> float
    {
        if (m.Speed < 0)
            return m.Speed;
        return m.Dir ? m.Speed : -m.Speed;
    };
    pds.sollVL = signedSpeed(MoDataVL);
    pds.sollVR = signedSpeed(MoDataVR);
    pds.sollHL = signedSpeed(MoDataHL);
    pds.sollHR = signedSpeed(MoDataHR);
    pds.sollDR = signedSpeed(MoDataDR);

    // Ist-Drehzahl (ESCON-Rueckmeldung ueber den Motor-ADC) in %.
    constexpr float istScale = 100.0f / PDS_MOTOR_IST_FULLSCALE;
    pds.istVL = MoDataVL.Speed_real * istScale;
    pds.istVR = MoDataVR.Speed_real * istScale;
    pds.istHL = MoDataHL.Speed_real * istScale;
    pds.istHR = MoDataHR.Speed_real * istScale;
    const MotorData *const mot[4] = {&MoDataVL, &MoDataVR, &MoDataHL, &MoDataHR};
    for (uint8_t i = 0; i < 4; i++)
        pds.richtung[i] = mot[i]->is_running ? (mot[i]->Dir_real ? 1 : -1) : 0;

    pds.cam1 = Cam1.give_Angle();
    pds.cam2 = Cam2.give_Angle();
    pds.espLink = datasync.isConnected();
    pds.swGueltig = swValid;
    pds.hatBall = giveHasBall();

    // Dieselbe Bedingung, mit der updateMotors() alle Motoren stoppt.
    pds.gesperrt = giveExpander(0, 3);
#if SW_FAILSAFE_KILL && SYS_EN_SWITCHBOARD
    if (!swValid)
        pds.gesperrt = true;
#endif

    // Feldansicht der GUI: Querformat, x nach rechts, y nach oben. Der Roboter
    // rechnet im Hochformat (Y = Spielrichtung) -- siehe pds_channels.h.
    pds.feldRoboX = Position.Y;
    pds.feldRoboY = feld_x - Position.X;
    if (IR_Distance > 1)
    {
        // Ballposition aus readIR() (Ball_Position, Annahmen siehe dort).
        pds.feldBallX = Ball_Position.Y;
        pds.feldBallY = feld_x - Ball_Position.X;
    }
    else
    {
        // Kein Ball gesehen: NaN, die Feldansicht blendet das Objekt dann aus,
        // statt es in eine Ecke zu zeichnen.
        pds.feldBallX = NAN;
        pds.feldBallY = NAN;
    }

    const uint32_t now = millis();

    static uint32_t lastSlowMs = 0;
    if ((uint32_t)(now - lastSlowMs) >= PDS_SLOW_PERIOD_MS)
    {
        lastSlowMs = now;
        pds.cpuTemp = tempmonGetTemp();
        pds.roboId = digitalRead(ROBO_ID);
        pds.lichtschranke = analogRead(LIGHT_BARRIER);
#if SYS_EN_MOTORS
        // SWITCH1/BUTTON1 haengen als Eingaenge am Motor-Expander IC7 (P6/P7).
        if (gExp.allow())
        {
            const uint8_t in = Motor34_EXP.read();
            pds.mainSw1 = (in >> (MAIN_SWITCH1 - 8)) & 1;
            pds.mainBtn1 = !((in >> (MAIN_BUTTON1 - 8)) & 1);
        }
#endif
    }

#if PDS_IR_RAW_PERIOD_MS > 0
    static uint32_t lastIrMs = 0;
    if (gIR.allow() && (uint32_t)(now - lastIrMs) >= PDS_IR_RAW_PERIOD_MS)
    {
        lastIrMs = now;
        ir_ring.read_raw_values(IR_rawSensorData);
        ir_ring.read_tssp(IR_TSSP);
    }
#endif

    updateDiagnose();
#endif // D_Mode_Test
}

#if DPDS_Mode == D_Mode_Test
/// Namen der gesetzten Bits mit Leerzeichen getrennt in buf schreiben, z.B. "Vo Li".
static const char *bitNamen(char *buf, size_t len, uint8_t maske, const char *const *namen, uint8_t n)
{
    size_t pos = 0;
    buf[0] = '\0';
    for (uint8_t i = 0; i < n; i++)
        if ((maske >> i) & 1)
        {
            const int w = snprintf(buf + pos, len - pos, "%s%s", pos ? " " : "", namen[i]);
            if (w < 0 || (size_t)w >= len - pos)
                break;
            pos += (size_t)w;
        }
    return buf;
}

/// Antwortet der I2C-Teilnehmer? Nur Adresse senden, kein Registerzugriff.
static bool i2cDa(TwoWire &bus, uint8_t adresse)
{
    bus.beginTransmission(adresse);
    return bus.endTransmission() == 0;
}
#endif

/**
 * Meldungen fuer das Logbuch der GUI (docs/PDS_Belegung.md, "Meldungen"):
 *   Fehler  = Sensor/Baustein ausgefallen, alle DIAG_FEHLER_MS wiederholt
 *   Warnung = unplausibler Wert, alle DIAG_WARN_MS wiederholt
 *   Info    = wieder OK, Zustandswechsel, Telemetrie alle DIAG_INFO_MS
 * Laeuft alle DIAG_PRUEF_MS und schickt je Durchlauf hoechstens EINE Meldung: so laeuft
 * die PDS-Warteschlange (8 Eintraege) nie voll. Texte: max. 48 Zeichen, sonst abgeschnitten.
 */
void systemlib::updateDiagnose(void)
{
#if DPDS_Mode == D_Mode_Test
    const uint32_t now = millis();
    static uint32_t lastMs = 0;
    if (now < DIAG_START_MS || (uint32_t)(now - lastMs) < DIAG_PRUEF_MS)
        return; // beim Hochfahren sind ESP, Radar und Kameras noch nicht bereit
    lastMs = now;

    char namen[32];
    bool frei = true; // in diesem Durchlauf noch nichts gemeldet

    // ── Fehler: ausgefallene Sensoren ───────────────────────────────────────
    auto fehler = [&](DiagMeldung &m, uint8_t maske, const char *name, const char *const *teile, uint8_t n)
    {
        if (!frei)
            return;
        const DiagMeldung::Ergebnis e = m.pruefe(maske, now, DIAG_ENTPRELL_MS, DIAG_FEHLER_MS);
        if (e == DiagMeldung::NICHTS)
            return;
        frei = false;
        if (e == DiagMeldung::WIEDER_OK)
            PDS.logf("%s wieder OK", name);
        else if (n > 0)
            PDS.error("%s ausgefallen: %s", name, bitNamen(namen, sizeof(namen), maske, teile, n));
        else
            PDS.error("%s ausgefallen", name);
    };

    // Ohne ESP-Link sind BNO, Radar und SwitchBoard zwangslaeufig weg: nur die Ursache melden.
    static DiagMeldung mEsp, mBno, mSwitch, mRadar;
    const bool espLink = datasync.isConnected();
    fehler(mEsp, !espLink, "ESP-Link (BNO, Radar, SwitchBoard)", nullptr, 0);
    if (espLink)
    {
        fehler(mBno, !BNO_Valid, "BNO055", nullptr, 0);
#if SYS_EN_SWITCHBOARD
        fehler(mSwitch, !swValid, "SwitchBoard", nullptr, 0);
#endif
        static const char *const radarNamen[4] = {"Vo", "Re", "Hi", "Li"};
        uint8_t radarWeg = 0;
        for (uint8_t i = 0; i < 4; i++)
            if (!datasync.Radar_Con[i] || (sensorMaskEsp & (1UL << (SB_ESP_RADAR0 + i))))
                radarWeg |= (uint8_t)(1u << i);
        fehler(mRadar, radarWeg, "Radar", radarNamen, 4);
    }

    // Antwortet der IR-Ring nicht, liefert Wire 0xFF-Bytes -> Rohabstand 65535.
    static DiagMeldung mIr;
    fehler(mIr, gIR.disabled() || IR_rawDistance >= 65535.0f, "IR-Ring", nullptr, 0);

#if SYS_EN_LINE
    // Ein fehlender Linien-ADC liefert auf allen 8 Kanaelen genau 0 mV (updateLine()).
    // Nur mit eingeschalteten LEDs pruefen, im Dunkeln koennen 0 mV echt sein.
    static const char *const lineNamen[6] = {"1", "2", "3", "4", "5", "6"};
    static DiagMeldung mLinie;
    uint8_t linieWeg = 0;
    if (gLine.disabled())
        linieWeg = 0x3F;
    else if (lineLedsAn)
        for (uint8_t i = 0; i < 6; i++)
        {
            bool alleNull = true;
            for (uint8_t j = 0; j < 8 && alleNull; j++)
                alleNull = line_array[i * 8 + j] == 0;
            if (alleNull)
                linieWeg |= (uint8_t)(1u << i);
        }
    fehler(mLinie, linieWeg, "Linien-ADC", lineNamen, 6);
#endif

#if SYS_EN_POWER
    // Antwortet ein INA219 nicht, meldet getBusVoltage() -100 V.
    static const char *const inaNamen[2] = {"Akku", "VMOT"};
    static DiagMeldung mIna;
    const uint8_t inaWeg = gIna.disabled() ? 3 : (uint8_t)((Akku_V < -50.0f ? 1 : 0) | (Motor_V < -50.0f ? 2 : 0));
    fehler(mIna, inaWeg, "INA219", inaNamen, 2);
#endif

    // Port-Expander der Main-Platine: haben keine eigene Rueckmeldung, deshalb alle
    // DIAG_FEHLER_MS kurz anpingen (3 x Adressbyte bei 1 MHz).
    static const char *const expNamen[3] = {"IC8", "IC9", "IC7"}; // Freigaben, MO1+MO2, MO3+MO4
    static DiagMeldung mExp;
    static uint32_t lastPingMs = 0;
    static uint8_t expWeg = 0;
    if (lastPingMs == 0 || (uint32_t)(now - lastPingMs) >= DIAG_FEHLER_MS)
    {
        lastPingMs = now;
        expWeg = i2cDa(I2C_MAIN, EXP_POWER_ADDRESS) ? 0 : 1;
#if SYS_EN_MOTORS
        expWeg |= i2cDa(I2C_MAIN, EXP_MO12_ADDRESS) ? 0 : 2;
        expWeg |= i2cDa(I2C_MAIN, EXP_MO34_ADDRESS) ? 0 : 4;
#endif
    }
    fehler(mExp, expWeg, "Expander", expNamen, 3);

    // Kameras: Fehler nur, wenn schon einmal Daten kamen. Eine nie gesehene Kamera ist
    // evtl. nicht eingebaut und wird unten nur einmal gemeldet.
    static const char *const camNamen[2] = {"1", "2"};
    static DiagMeldung mCam;
    const uint8_t camNie = (uint8_t)((Cam1.everReceived() ? 0 : 1) | (Cam2.everReceived() ? 0 : 2));
    const uint8_t camStumm = (uint8_t)((Cam1.isAlive() ? 0 : 1) | (Cam2.isAlive() ? 0 : 2));
    fehler(mCam, camStumm & (uint8_t)~camNie, "Kamera", camNamen, 2);

    // Einmalige Meldungen
    static bool regGemeldet = false, startGemeldet = false, camNieGemeldet = false;
    if (frei && !regGemeldet && datasync.regFailed() > 0)
    {
        regGemeldet = true;
        frei = false;
        PDS.error("SerialSync: %u Werte fehlen (MAX_VARS)", (unsigned)datasync.regFailed());
    }
    if (frei && !camNieGemeldet && camNie && now >= 2 * DIAG_START_MS)
    {
        camNieGemeldet = true;
        frei = false;
        PDS.warn("Kamera %s: noch nie Daten empfangen", bitNamen(namen, sizeof(namen), camNie, camNamen, 2));
    }
    if (frei && !startGemeldet && now >= DIAG_START_MS + 2 * DIAG_ENTPRELL_MS)
    {
        startGemeldet = true;
        uint8_t weg = mEsp.gemeldet() | mBno.gemeldet() | mSwitch.gemeldet() | mRadar.gemeldet() |
                      mIr.gemeldet() | mExp.gemeldet() | mCam.gemeldet();
#if SYS_EN_LINE
        weg |= mLinie.gemeldet();
#endif
#if SYS_EN_POWER
        weg |= mIna.gemeldet();
#endif
        if (!weg)
        {
            frei = false;
            PDS.log("Sensorcheck: alle Sensoren antworten");
        }
    }

    // ── Warnungen: unplausible Werte ────────────────────────────────────────
    // true = jetzt warnen. Das Ende einer Warnung wird nicht gemeldet.
    auto warnung = [&](DiagMeldung &m, uint8_t maske, uint32_t entprellMs) -> bool
    {
        if (!frei || m.pruefe(maske, now, entprellMs, DIAG_WARN_MS) != DiagMeldung::MELDEN)
            return false;
        frei = false;
        return true;
    };

#if SYS_EN_POWER
    // Unter DIAG_AKKU_DA_V haengt kein Akku dran (Betrieb am USB): keine Warnung.
    static DiagMeldung wAkku;
    const uint8_t akku = Akku_V > DIAG_AKKU_MAX_V                                   ? 2
                         : (Akku_V > DIAG_AKKU_DA_V && Akku_V < DIAG_AKKU_MIN_V) ? 1
                                                                                    : 0;
    if (warnung(wAkku, akku, 2000)) // 2 s: Einbrueche beim Anfahren sind normal
        PDS.warn("Akku %.1f V: %s", Akku_V, akku == 1 ? "fast leer, bald laden" : "unplausibel hoch (4S)");
#endif

    static DiagMeldung wTemp;
    if (warnung(wTemp, pds.cpuTemp > DIAG_CPU_TEMP_C, 1000))
        PDS.warn("CPU %.0f C: zu heiss (Abschaltung bei 90)", pds.cpuTemp);

    if (espLink)
    {
        static DiagMeldung wHeading, wPos;
        if (warnung(wHeading, BNO_Valid && !(fabsf(BNO_OrbitDir) <= 180.5f), DIAG_ENTPRELL_MS)) // auch NaN
            PDS.warn("Heading unplausibel: %.1f Grad", BNO_OrbitDir);

        auto ausserhalb = [](float v, float max)
        { return !(v >= -DIAG_POS_TOL_CM && v <= max + DIAG_POS_TOL_CM); }; // auch NaN
        const bool posFalsch = (Position.XValid && ausserhalb(Position.X, feld_x)) ||
                               (Position.YValid && ausserhalb(Position.Y, feld_y));
        if (warnung(wPos, posFalsch, DIAG_ENTPRELL_MS))
            PDS.warn("Position ausserhalb Feld: X=%.0f Y=%.0f cm", Position.X, Position.Y);
    }

#if SYS_EN_MOTORS
    // Nur waehrend der Fahrt: im Stand (VMOT aus, Kill) waere die Meldung Dauerrauschen.
    static const char *const motNamen[4] = {"VL", "VR", "HL", "HR"};
    static DiagMeldung wFb, wSteht;
    const MotorData *const mot[4] = {&MoDataVL, &MoDataVR, &MoDataHL, &MoDataHR};
    uint8_t fbFalsch = 0, steht = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        if (pds.gesperrt || !mot[i]->Enable || fabsf((float)mot[i]->Speed) < DIAG_MOTOR_MIN_PCT)
            continue;
        if (!mot[i]->fb_ok)
            fbFalsch |= (uint8_t)(1u << i);
        else if (!mot[i]->is_running)
            steht |= (uint8_t)(1u << i);
    }
    if (warnung(wFb, fbFalsch, 1000))
        PDS.warn("Motor %s: Drehzahlsignal ungueltig", bitNamen(namen, sizeof(namen), fbFalsch, motNamen, 4));
    if (warnung(wSteht, steht, 1000))
        PDS.warn("Motor %s: angesteuert, dreht nicht", bitNamen(namen, sizeof(namen), steht, motNamen, 4));
#endif

    // Zu lange Zyklen: gesammelt, nicht einzeln. Die Zyklen vor dem Start-Fenster zaehlen nicht.
    static bool zyklusInit = false;
    static uint32_t zyklusAlt = 0, lastZyklusMs = 0;
    if (!zyklusInit)
    {
        zyklusInit = true;
        zyklusAlt = cycleOverCount;
    }
    if (frei && cycleOverCount != zyklusAlt && (uint32_t)(now - lastZyklusMs) >= DIAG_WARN_MS)
    {
        PDS.warn("%lu Zyklen zu lang, zuletzt %.1f ms", (unsigned long)(cycleOverCount - zyklusAlt),
                 cycleOverLast_us / 1000.0f);
        zyklusAlt = cycleOverCount;
        lastZyklusMs = now;
        frei = false;
    }

    // ── Info: Zustandswechsel und Telemetrie ────────────────────────────────
    static int8_t lastGesperrt = -1, lastPartner = -1;
    if (frei && lastGesperrt != (int8_t)pds.gesperrt)
    {
        lastGesperrt = pds.gesperrt;
        frei = false;
        PDS.logf("Motoren: %s", pds.gesperrt ? "gesperrt" : "freigegeben");
    }
    const bool partner = givePartnerLinked();
    if (frei && lastPartner != (int8_t)partner)
    {
        lastPartner = partner;
        frei = false;
        PDS.logf("Partner-Roboter: %s", partner ? "verbunden" : "nicht verbunden");
    }

    static uint32_t lastInfoMs = 0;
    static bool zeile2 = false;
    if (frei && zeile2)
    {
        zeile2 = false;
        if (Position.XValid && Position.YValid)
            PDS.logf("Pos %.0f/%.0f cm, Heading %.0f, Ball %.0f cm", Position.X, Position.Y, BNO_OrbitDir,
                     IR_Distance * PDS_BALL_DIST_TO_CM);
        else
            PDS.logf("Pos --, Heading %.0f, Ball %.0f cm", BNO_OrbitDir, IR_Distance * PDS_BALL_DIST_TO_CM);
    }
    else if (frei && (uint32_t)(now - lastInfoMs) >= DIAG_INFO_MS)
    {
        lastInfoMs = now;
        zeile2 = true;
        PDS.logf("Akku %.1fV %.1fA %.2fWh CPU %.0fC Zyklus %.1fms", Akku_V, Akku_I / 1000.0f, Energy,
                 pds.cpuTemp, cycleTime_us / 1000.0f);
    }
#endif // D_Mode_Test
}

/* -------------- ADC/Line -------------- */

uint16_t systemlib::giveADC(uint8_t Port, uint8_t Pin)
{
#if !SYS_EN_LINE
    return 0;
#endif
    if (Port == 0)
    {
        return ADC_Line1.read(Pin);
    }
    else if (Port == 1)
    {
        return ADC_Line2.read(Pin);
    }
    else if (Port == 2)
    {
        return ADC_Line3.read(Pin);
    }
    else if (Port == 3)
    {
        return ADC_Line4.read(Pin);
    }
    else if (Port == 4)
    {
        return ADC_Line5.read(Pin);
    }
    else if (Port == 5)
    {
        return ADC_Line6.read(Pin);
    }
    else
    {
        return 0;
    }
}

void systemlib::updateLine()
{
    bool haveData = false;

// Ohne Linienplatinen bleibt line_array auf 0 -> keine Linie erkannt
#if SYS_EN_LINE
    if (!gLine.allow())
    {
        // SensorGuard hat die Linien-ADCs abgeschaltet: "keine Linie erkannt". Der Detektor
        // pausiert und behaelt seine gelernte Boden-Referenz.
        for (int i = 0; i < 48; i++)
            line_array[i] = 0;
    }
    else
    {
        gLine.begin();
#if SYS_LINE_ADC_BURST
        // Je ADC ein Burst Kanal 0..7 (Reihenfolge ist durch die ADC-Pipeline vorgegeben und entspricht
        // der bisherigen read(j)-Schleife -> identische Werte).
        {
            int16_t b[8];
            ADC108S102 *const adcs[6] = {&ADC_Line1, &ADC_Line2, &ADC_Line3, &ADC_Line4, &ADC_Line5, &ADC_Line6};
            for (int i = 0; i < 6; i++)
            {
                adcs[i]->readBurst(b);
                for (int j = 0; j < 8; j++)
                    line_array[i * 8 + j] = b[j] < 0 ? 0 : b[j]; // negative Werte nicht als uint16 umlaufen lassen
            }
        }
#else
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 8; j++)
            {
                if (i == 0)
                    line_array[j] = ADC_Line1.read(j);
                else if (i == 1)
                    line_array[8 + j] = ADC_Line2.read(j);
                else if (i == 2)
                    line_array[16 + j] = ADC_Line3.read(j);
                else if (i == 3)
                    line_array[24 + j] = ADC_Line4.read(j);
                else if (i == 4)
                    line_array[32 + j] = ADC_Line5.read(j);
                else if (i == 5)
                    line_array[40 + j] = ADC_Line6.read(j);
            }
        }
#endif
        gLine.end();
        haveData = true;
    }
#endif

    if (!haveData)
    {
        // keine Messwerte (SYS_EN_LINE=0 oder SensorGuard): keine Linie melden
        for (int i = 0; i < 48; i++)
            line_bool_array[i] = false;
        LinePresent = false;
        LineDepth = 0.0f;
        return;
    }

    // Dynamische Schwellen je Sensor (Boden + Linienkontrast), Winkel und Tiefe: lib/LineDetector.
    // Annahme: beim Start / nach resetLineCalibration() liegt keine Linie unter dem Roboter.
    lineDet.update(line_array, micros());
    for (int i = 0; i < 48; i++)
        line_bool_array[i] = lineDet.active(i);

    const LineResult &r = lineDet.result();
    LineDepth = r.depth;                    // 0..1 (0 = Beruehrung, 0.5 = Mitte, 1 = Linie hinter dem Gegenueber)
    LineWinkel = (int16_t)lroundf(r.angle); // +-180, 0 = vorne, CW
    LinePresent = r.present;
}

// Ball Modell: y = a1*exp(-k1*x) + a2*exp(-k2*x)
float yVonX(float x)
{
    return 467.19 * exp(-0.0136558 * x) + 833.60 * exp(-0.00260057 * x);
}

// Ball Umkehrung: gibt zu einem y-Wert das passende x zurück
static float xAusY_slow(float y);

// Tabelle fuer den Bereich y > 53: ganzzahlige Stuetzstellen, Werte kommen aus der unveraenderten
// Halbierung -> bei ganzzahligem y (IR-Rohwert ist ganzzahlig) exakt gleiches Ergebnis, sonst lineare
// Interpolation. Spart ~30 exp()-Paare je Zyklus.
static constexpr int BALL_LUT_MAX = 1301;
static float ballLut[BALL_LUT_MAX + 2];
static bool ballLutReady = false;

static void buildBallLut()
{
    for (int i = 0; i <= BALL_LUT_MAX + 1; i++)
        ballLut[i] = xAusY_slow((float)i < 54.0f ? 54.0f : (float)i);
    ballLutReady = true;
}

float xAusY(float y)
{
    if (y > 53 && ballLutReady)
    {
        if (y >= (float)BALL_LUT_MAX)
            return 0.0f; // ueber yVonX(0)=1300.8 -> x = 0
        const int i = (int)y;
        const float f = y - (float)i;
        return f == 0.0f ? ballLut[i] : ballLut[i] + (ballLut[i + 1] - ballLut[i]) * f;
    }
    return xAusY_slow(y);
}

static float xAusY_slow(float y)
{
    if (y > 53)
    {
        float lo = 0;
        float hi = 4000;

        if (y >= yVonX(lo))
            return lo; // über dem Startwert (ca. 1301)
        if (y <= yVonX(hi))
            return hi; // praktisch 0

        for (int i = 0; i < 30; i++)
        { // 30 Halbierungen reichen locker
            float mid = (lo + hi) / 2;
            if (yVonX(mid) > y)
                lo = mid;
            else
                hi = mid;
        }
        return (lo + hi) / 2;
    }
    else if (y > 1)
    {
        return logf(164.14f / y) * 943.4f;
    }
    else
    {
        return 0;
    }
}

/* -------------- IR -------------- */
void systemlib::readIR(void)
{
    if (gIR.allow())
    {
        float a;
        uint16_t d;
        gIR.begin();
        ir_ring.read_ball(a, d); // 1 Transaktion statt 2
        gIR.end();
        IR_rawAngle = a;
        IR_rawDistance = d;
    }
    else
    {
        IR_rawDistance = 0; // IR-Ring vom SensorGuard abgeschaltet -> "Ball nicht gesehen"
    }

#if false
    ir_ring.read_raw_values(IR_rawSensorData);
    ir_ring.read_tssp(IR_TSSP);
#endif

    if (IR_rawDistance > IR_BALL_SEEN_RAW)
    {
        IR_Angle = Util.AMap(IR_rawAngle + BNO_OrbitDir);
        IR_Distance = xAusY(IR_rawDistance - 25);
    }
    else
    {
        IR_Distance = 0;
    }

    // Ballposition im Feld-KS des Roboters (Hochformat, Y = Spielrichtung) in cm.
    // Annahmen, AM ROBOTER PRUEFEN: IR_Angle 0° = Spielrichtung (+Y), positiver
    // Winkel = links (PDS_BALL_ANGLE_SIGN), IR_Distance in mm (PDS_BALL_DIST_TO_CM).
    // Position ist hier noch vom letzten Zyklus (wird erst nach readIR() aktualisiert).
    {
        const float a = DEG_TO_RAD * PDS_BALL_ANGLE_SIGN * IR_Angle;
        const float d = IR_Distance * PDS_BALL_DIST_TO_CM;
        Ball_Position.X = Position.X - d * sinf(a);
        Ball_Position.Y = Position.Y + d * cosf(a);
    }
    if (IR_Distance > 1)
    {
        Ball_Position.Certainty = Position.Certainty;
        Ball_Position.XValid = Position.XValid;
        Ball_Position.YValid = Position.YValid;
    }
    else
    {
        Ball_Position.Certainty = 0;
        Ball_Position.XValid = 0;
        Ball_Position.YValid = 0;
    }
}

void systemlib::writeIRCalibration(uint8_t sensorNumber, int16_t offset, int16_t gain)
{
    ir_ring.write_offset(sensorNumber, offset);
    ir_ring.write_gain(sensorNumber, gain);
}

void systemlib::writeIRCalibration(const int16_t (&offsets)[16], const uint16_t (&gains)[16])
{
    ir_ring.write_offsets(offsets);
    ir_ring.write_gains(gains);
}

void systemlib::calibIR(void)
{
    ir_ring.read_raw_values(IR_rawSensorData); // only needed if disabled in readIR()

    for (int i = 0; i < 16; i++)
    {
        if (IR_rawSensorData[i] > IR_Gains[i])
            IR_Gains[i] = IR_rawSensorData[i];

        if (IR_rawSensorData[i] < IR_Offsets[i])
            IR_Offsets[i] = IR_rawSensorData[i];
    }

    ir_ring.write_offsets(IR_Offsets);
    ir_ring.write_gains(IR_Gains);
}

void systemlib::calibBNO(void)
{
    datasync.BNO_Calib = true;
    timer.BNOCalib = 0;
}

/* -------------- Aktor --------------*/

float systemlib::giveMainVoltage(void)
{
#if !SYS_EN_POWER
    return 0.0f;
#endif
    return (float)INA219_Main.getBusVoltage();
}

float systemlib::giveMotorVoltage(void)
{
#if !SYS_EN_POWER
    return 0.0f;
#endif
    return (float)INA219_Motor.getBusVoltage();
}

float systemlib::giveMainCurrent(void)
{
#if !SYS_EN_POWER
    return 0.0f;
#endif
    return (float)INA219_Main.getCurrent_mA();
}

float systemlib::giveMotorCurrent(void)
{
#if !SYS_EN_POWER
    return 0.0f;
#endif
    INA_filter[0] = INA_filter[1];
    INA_filter[1] = INA_filter[2];
    INA_filter[2] = INA_filter[3];
    INA_filter[3] = INA_filter[4];
    INA_filter[4] = INA_filter[5];
    INA_filter[5] = INA219_Motor.getCurrent_mA();

    int Summe = 0;
    for (int i = 0; i < 6; i++)
    {
        Summe += INA_filter[i];
    }
    Summe = Summe / 6;
    return Summe;
}

void systemlib::setMotorData(uint8_t ID, uint8_t Speed, bool Dir, bool Enable, bool Break)
{
    if (ID == MoDataVR.ID)
    {
        MoDataVR.Break = Break;
        MoDataVR.Speed = Speed;
        MoDataVR.Enable = Enable;
        MoDataVR.Dir = Dir;
    }
    else if (ID == MoDataHR.ID)
    {
        MoDataHR.Break = Break;
        MoDataHR.Speed = Speed;
        MoDataHR.Enable = Enable;
        MoDataHR.Dir = Dir;
    }
    else if (ID == MoDataVL.ID)
    {
        MoDataVL.Break = Break;
        MoDataVL.Speed = Speed;
        MoDataVL.Enable = Enable;
        MoDataVL.Dir = Dir;
    }
    else if (ID == MoDataHL.ID)
    {
        MoDataHL.Break = Break;
        MoDataHL.Speed = Speed;
        MoDataHL.Enable = Enable;
        MoDataHL.Dir = Dir;
    }
    else if (ID == MoDataDR.ID)
    {
        MoDataDR.Break = Break;
        MoDataDR.Speed = Speed;
        MoDataDR.Enable = Enable;
        MoDataDR.Dir = Dir;
    }
}

void systemlib::setMotorData(uint8_t ID, int8_t Speed, bool Enable, bool Break)
{
    bool Dir;

    if (Speed < 0)
    {
        Dir = false;
    }
    else
    {
        Dir = true;
    }

    Speed = abs(Speed);

    if (ID == MoDataVR.ID)
    {
        MoDataVR.Break = Break;
        MoDataVR.Speed = Speed;
        MoDataVR.Enable = Enable;
        MoDataVR.Dir = Dir;
    }
    else if (ID == MoDataHR.ID)
    {
        MoDataHR.Break = Break;
        MoDataHR.Speed = Speed;
        MoDataHR.Enable = Enable;
        MoDataHR.Dir = Dir;
    }
    else if (ID == MoDataVL.ID)
    {
        MoDataVL.Break = Break;
        MoDataVL.Speed = Speed;
        MoDataVL.Enable = Enable;
        MoDataVL.Dir = Dir;
    }
    else if (ID == MoDataHL.ID)
    {
        MoDataHL.Break = Break;
        MoDataHL.Speed = Speed;
        MoDataHL.Enable = Enable;
        MoDataHL.Dir = Dir;
    }
    else if (ID == MoDataDR.ID)
    {
        MoDataDR.Break = Break;
        MoDataDR.Speed = Speed;
        MoDataDR.Enable = Enable;
        MoDataDR.Dir = Dir;
    }
}

/// Freigabe- und Richtungsbit eines ESCON im Expanderwort setzen (Bitnummern aus enum.h).
static void setEsconBits(uint16_t &out, const MotorData &m, uint8_t enBit, uint8_t dirBit)
{
    if (m.Enable)
        out |= (1u << enBit);
    if (!m.Dir)
        out |= (1u << dirBit);
}

int motorSampleUs = 0;

void systemlib::updateMotors(void)
{
// Ohne Motorplatine bleiben PWM (in initialize() auf 0 gesetzt) und
// Speed_real/Current auf 0 -- MoData* koennen trotzdem beschrieben werden.
#if !SYS_EN_MOTORS
    return;
#endif
    uint16_t out = 0;
    // Kill-Schalter aus dem Cache von readExpanders() (alle EXP_READ_PERIOD_MS aktualisiert; vorher bis zu 5 I2C-Lesezugriffe je Zyklus)
    bool killSw = giveExpander(0, 3);
#if SW_FAILSAFE_KILL && SYS_EN_SWITCHBOARD
    if (!swValid)
        killSw = true; // Kill-Schalter nicht verfuegbar (ESP-Link weg / I2C-Fehler am ESP) -> Motoren aus
#endif
    if (MoDataVL.Speed == 0 || killSw)
    {
        MoDataVL.Speed = 0;
        MoDataVL.Enable = false;
        MoDataVL.Break = true;
    }
    if (MoDataVR.Speed == 0 || killSw)
    {
        MoDataVR.Speed = 0;
        MoDataVR.Enable = false;
        MoDataVR.Break = true;
    }
    if (MoDataHL.Speed == 0 || killSw)
    {
        MoDataHL.Speed = 0;
        MoDataHL.Enable = false;
        MoDataHL.Break = true;
    }
    if (MoDataHR.Speed == 0 || killSw)
    {
        MoDataHR.Speed = 0;
        MoDataHR.Enable = false;
        MoDataHR.Break = true;
    }
    if (MoDataDR.Speed == 0 || killSw)
    {
        MoDataDR.Speed = 0;
        MoDataDR.Enable = false;
        MoDataDR.Break = true;
    }

    analogWrite(MotorVL_PWM, abs(MoDataVL.Speed) * 2.55);
    analogWrite(MotorVR_PWM, abs(MoDataVR.Speed) * 2.55);
    analogWrite(MotorHR_PWM, abs(MoDataHR.Speed) * 2.55);
    analogWrite(MotorHL_PWM, abs(MoDataHL.Speed) * 2.55);
    analogWrite(MotorDR_PWM, abs(MoDataDR.Speed) * 2.55);

    // ESCON-Steuerleitungen: Bit 0..7 -> IC9, Bit 8..15 -> IC7 (siehe enum.h).
    // Dir true -> Richtungsleitung LOW, Break -> Stopp-Leitung HIGH.
    setEsconBits(out, MoDataVL, MotorVL_EN, MotorVL_DIR);
    setEsconBits(out, MoDataVR, MotorVR_EN, MotorVR_DIR);
    setEsconBits(out, MoDataHL, MotorHL_EN, MotorHL_DIR);
    setEsconBits(out, MoDataHR, MotorHR_EN, MotorHR_DIR);
    setEsconBits(out, MoDataDR, MotorDR_EN, MotorDR_DIR);

    if (MoDataVL.Break)
        out |= (1u << MotorVL_STOP);
    if (MoDataVR.Break)
        out |= (1u << MotorVR_STOP);
    if (MoDataHL.Break)
        out |= (1u << MotorHL_STOP);
    if (MoDataHR.Break)
        out |= (1u << MotorHR_STOP);

    // Motor-Expander werden jeden Zyklus geschrieben (bewusst unveraendert).
    Motor12_EXP.write(out & 0xFF);
    Motor34_EXP.write(out >> 8);

    ADC_Line1.deselect(); // Decoder parken: kein Linien-ADC darf in den Motor-ADC hineinsenden

    motorSampleUs = micros(); // Zeitstempel der Drehzahlmessung (fuer Totzeitausgleich in calculatePosition)
#if SYS_MOTOR_ADC_INORDER
    // Ein Burst in Reihenfolge 0..7 (8 Frames) statt 8 Einzelzugriffe in Kanalreihenfolge
    // VL,VL,VR,.. (RPM=7,CUR=6,RPM=1,..). Der ADC ist gepipelinet, daher passte die Zuordnung
    // bei den Einzelzugriffen nur zufaellig -- siehe ADC108S102::readBurst.
    int16_t adc[8];
    ADC_Motor.readBurst(adc);
    MoDataVL.Speed_real = ADC108S102::scaleMotorRpm(adc[MotorVL_RPM]);
    MoDataVL.Current = ADC108S102::scaleMotorCur(adc[MotorVL_CUR]);
    MoDataVR.Speed_real = ADC108S102::scaleMotorRpm(adc[MotorVR_RPM]);
    MoDataVR.Current = ADC108S102::scaleMotorCur(adc[MotorVR_CUR]);
    MoDataHL.Speed_real = ADC108S102::scaleMotorRpm(adc[MotorHL_RPM]);
    MoDataHL.Current = ADC108S102::scaleMotorCur(adc[MotorHL_CUR]);
    MoDataHR.Speed_real = ADC108S102::scaleMotorRpm(adc[MotorHR_RPM]);
    MoDataHR.Current = ADC108S102::scaleMotorCur(adc[MotorHR_CUR]);
    // Rohspannungen fuer die Diagnose im PDS (Motor_AO_*): stehen sie fest auf
    // 0 mV bzw. 3300 mV oder bewegen sich beim Fahren nicht, liefert der ESCON
    // nichts (Analogausgang in ESCON Studio nicht konfiguriert / Leitung offen).
    MoDataVL.AO_rpm_mV = adc[MotorVL_RPM];
    MoDataVL.AO_cur_mV = adc[MotorVL_CUR];
    MoDataVR.AO_rpm_mV = adc[MotorVR_RPM];
    MoDataVR.AO_cur_mV = adc[MotorVR_CUR];
    MoDataHL.AO_rpm_mV = adc[MotorHL_RPM];
    MoDataHL.AO_cur_mV = adc[MotorHL_CUR];
    MoDataHR.AO_rpm_mV = adc[MotorHR_RPM];
    MoDataHR.AO_cur_mV = adc[MotorHR_CUR];

    // Plausibilitaet: Ausgang am Anschlag = ESCON liefert nichts. Dann NICHT
    // -6000 (volle Drehzahl rueckwaerts) melden, sondern 0 -- sonst zeigt das
    // PDS -100 % und die Odometrie am ESP faehrt mit -6000 rpm davon.
    auto aoGueltig = [](int16_t mV)
    { return mV >= MOTOR_AO_VALID_MIN_MV && mV <= MOTOR_AO_VALID_MAX_MV; };
    MotorData *const motAo[4] = {&MoDataVL, &MoDataVR, &MoDataHL, &MoDataHR};
    for (uint8_t i = 0; i < 4; i++)
    {
        MotorData &m = *motAo[i];
        m.fb_ok = aoGueltig(m.AO_rpm_mV);
        if (!m.fb_ok)
            m.Speed_real = 0.0f;
        if (!aoGueltig(m.AO_cur_mV))
            m.Current = 0;
    }
#else
    MoDataVL.fb_ok = MoDataVR.fb_ok = MoDataHL.fb_ok = MoDataHR.fb_ok = true; // ohne Rohwerte nicht pruefbar
    MoDataVL.Speed_real = ADC_Motor.read(MotorVL_RPM, true, true);
    MoDataVL.Current = ADC_Motor.read(MotorVL_CUR, true, false);
    MoDataVR.Speed_real = ADC_Motor.read(MotorVR_RPM, true, true);
    MoDataVR.Current = ADC_Motor.read(MotorVR_CUR, true, false);
    MoDataHL.Speed_real = ADC_Motor.read(MotorHL_RPM, true, true);
    MoDataHL.Current = ADC_Motor.read(MotorHL_CUR, true, false);
    MoDataHR.Speed_real = ADC_Motor.read(MotorHR_RPM, true, true);
    MoDataHR.Current = ADC_Motor.read(MotorHR_CUR, true, false);
#endif

    // Rueckmeldung auswerten: Richtung, laeuft, Abweichung Soll - Ist.
    // Vorher wurden Dir_real / is_running / Speed_diff nie gesetzt.
    auto auswerten = [](MotorData &m)
    {
        const float ist = m.Speed_real;
        m.is_running = fabsf(ist) > MOTOR_RUN_THRESHOLD;
        if (m.is_running)
            m.Dir_real = ist > 0.0f; // im Stillstand letzte Richtung behalten
        const float sollPct = m.Dir ? m.Speed : -m.Speed;
        m.Speed_diff = sollPct - ist * (100.0f / MOTOR_RPM_FULLSCALE);
    };
    auswerten(MoDataVL);
    auswerten(MoDataVR);
    auswerten(MoDataHL);
    auswerten(MoDataHR);
}

MotorData systemlib::giveMotorData(uint8_t ID)
{
    MotorData Error_Data;
    Error_Data.ID = 100;

    if (ID == MoDataVR.ID)
    {
        return MoDataVR;
    }
    else if (ID == MoDataHR.ID)
    {
        return MoDataHR;
    }
    else if (ID == MoDataVL.ID)
    {
        return MoDataVL;
    }
    else if (ID == MoDataHL.ID)
    {
        return MoDataHL;
    }
    else if (ID == MoDataDR.ID)
    {
        return MoDataDR;
    }
    else
    {
        return Error_Data;
    }
}

/* -------------- Expanders -------------- */
void systemlib::enableVMOT(bool enable)
{
    Power_EXP.writePin(VMOT_EN, enable);
}

void systemlib::enableVDRIB(bool enable)
{
    Power_EXP.writePin(VDRIB_EN, enable);
}

void systemlib::enableLIGHTBARRIER(bool enable)
{
    Power_EXP.writePin(LIGHT_BARRIER_EN, !enable); // Pulldown um zu aktivieren
}

void systemlib::enableLINE(bool enable)
{
    lineLedsAn = enable;
    Power_EXP.writePin(LINE_EN, enable);
}

void systemlib::enableI2C(bool enable)
{
    Power_EXP.writePin(I2C_INTERCON_3V3_EN, !enable); // Pulldown um zu aktivieren
}

// EXP_READ_PERIOD_MS steht oben bei den fancyBTN-Instanzen (die Taster-Schwellen haengen davon ab)

// Zwischengespeicherte Rohbytes des SwitchBoards (IC1 = Schalter/Start/RCJ, IC2 = Taster)
static uint8_t swByte = 0;
static uint8_t btnByte = 0;
// swValid steht oben bei den Vorwaertsdeklarationen (wird schon in updateMotors() gebraucht)

void systemlib::readExpanders(void)
{
// Ohne SwitchBoard bleiben Schalter, Start, RCJ und Taster auf false
#if !SYS_EN_SWITCHBOARD
    return;
#endif
#if SYS_SWITCHBOARD_ON_ESP
    // Der ESP32 liest das SwitchBoard (alle 50 ms) und schickt beide Bytes in einer Variable.
    // Hier kein I2C-Zugriff, nur Entpacken -> kostet praktisch nichts.
    const uint32_t bits = (uint32_t)datasync.SW_Bits;
    swByte = bits & 0xFF;
    btnByte = (bits >> 8) & 0xFF;
    swValid = ((bits >> 16) & 1) && datasync.isConnected();
#else
    // Schalter/Taster/RCJ aendern sich nur durch Menschenhand: nur alle EXP_READ_PERIOD_MS lesen.
    // Gedrosselt wird NUR der I2C-Zugriff. Das Auswerten unten (fancyBTN.update) muss jeden
    // Zyklus laufen, sonst bleibt z.B. fancy_CLICKED bis zum naechsten Lesen (50 ms) stehen
    // und wird im Sketch in vielen Durchlaeufen hintereinander als neuer Klick gesehen.
    static bool first = true;
    static uint32_t lastMs = 0;
    const uint32_t now = millis();
    if (first || (uint32_t)(now - lastMs) >= EXP_READ_PERIOD_MS)
    {
        first = false;
        lastMs = now;

        // Je Expander ein Buszugriff. SensorGuard abgeschaltet: letzte Bytes bleiben stehen
        // (swValid unveraendert true -> der SensorGuard loest NIE den Motor-Failsafe aus).
        if (gExp.allow())
        {
            gExp.begin();
            swByte = SW_EXP.read();      // SwitchBoard IC1: P0 SW5 ... P4 SW1, P5 Start, P6 RCJ-Disable, P7 RCJ erkannt
            btnByte = Button_EXP.read(); // SwitchBoard IC2: P0 BTN1 ... P4 BTN5, P5 RCJ-Out1, P6 RCJ-Out2, P7 PX2_DIO
            gExp.end();
        }
        swValid = true;
    }
#endif

    auto swPin = [](uint8_t p)
    { return (bool)((swByte >> p) & 1); };
    auto btnPin = [](uint8_t p)
    { return (bool)((btnByte >> p) & 1); };

    SWI[0] = swPin(4);
    SWI[1] = swPin(3);
    SWI[2] = swPin(2);
    SWI[3] = swPin(1);
    SWI[4] = swPin(0);

    startSwitch = !swPin(5);
    RCJ = btnPin(5);
    RCJ_Disable = swPin(6);
    RCJ_present = swPin(7);

    BTN1.update(btnPin(0));
    BTN2.update(btnPin(1));
    BTN3.update(btnPin(2));
    BTN4.update(btnPin(3));
    BTN5.update(btnPin(4));

    fancyBTNstates[0] = BTN1.getStatusCode();
    fancyBTNstates[1] = BTN2.getStatusCode();
    fancyBTNstates[2] = BTN3.getStatusCode();
    fancyBTNstates[3] = BTN4.getStatusCode();
    fancyBTNstates[4] = BTN5.getStatusCode();
}

bool systemlib::giveSwitchBoardValid(void) const
{
    return swValid;
}

bool systemlib::giveExpander(uint8_t expnum, uint8_t portnum)
{
#if !SYS_EN_SWITCHBOARD
    return false;
#endif
    if (expnum == 0)
    {
        return (swByte >> portnum) & 1; // aus dem Cache von readExpanders()
    }
    else if (expnum == 1)
    {
        return (btnByte >> portnum) & 1; // aus dem Cache von readExpanders()
    }
    else
    {
        return false;
    }
}

void systemlib::setupHeadingController(bool useADRC)
{
    // Mehrfacher Aufruf (z.B. Umschalten PID <-> ADRC): alte Instanzen freigeben, sonst Leck,
    // und der jeweils andere Zeiger bleibt sicher nullptr.
    delete headingControllerA;
    delete headingControllerP;
    delete headingControllerASlow;
    delete headingControllerPSlow;
    headingControllerA = nullptr;
    headingControllerP = nullptr;
    headingControllerASlow = nullptr;
    headingControllerPSlow = nullptr;

    _useADRC = useADRC;
    if (_useADRC)
    {
        cfgA.order = ADRCOrder::SECOND; // Winkel = Strecke 2. Ordnung
        cfgA.Ts = TS_NOMINAL;           // nur Fallback, siehe loop()
        cfgA.dtMin = 1e-5f;             // 10 us -- gegen dt=0
        cfgA.dtMax = 0.03f;             // 30 ms -- deckelt Ausreisser, falls das
                                        // Hauptprogramm mal laenger braucht
        cfgA.wc = 15.0f;                // Reglerbandbreite: wie schnell ausgerichtet wird
        cfgA.wo = 80.0f;                // Beobachterbandbreite: ca. 5x wc als Startwert
        cfgA.b0 = 8.0f;                 // grobe Schaetzung: wie stark omega_cmd auf
                                        // die Winkelbeschleunigung wirkt -> per Test anpassen
        cfgA.uMin = -1.0f;
        cfgA.uMax = 1.0f;
        cfgA.angleMode = true;       // WICHTIG: sorgt fuer kuerzesten Drehweg (kein +-pi Sprung)
        cfgA.outputRateLimit = 6.0f; // begrenzt Stellgroessen-Aenderungsrate (sanfter Anlauf)

        headingControllerA = new ADRC(cfgA);

        cfgASlow = cfgA;
        cfgASlow.wc = HEADING_SLOW_WC;
        cfgASlow.wo = HEADING_SLOW_WO;
        cfgASlow.outputRateLimit = HEADING_SLOW_RATE;
        headingControllerASlow = new ADRC(cfgASlow);
    }
    else
    {
        cfgP.Ts = TS_NOMINAL; // nur Fallback, siehe loop()
        cfgP.dtMin = 1e-5f;   // 10 us -- gegen dt=0
        cfgP.dtMax = 0.03f;   // 30 ms -- deckelt Ausreisser, falls das
                              // Hauptprogramm mal laenger braucht

        cfgP.Kp = 0.6f; // Am Roboter abgestimmt (11.12.): Kp=0.6 mit Kd=0 regelt den
                        // Sollwinkel sauber ohne Schwingen; die Werte stehen auch in den
                        // GUI-Defaults (lib/PDS/param_config.json). Mehr Kp = strenger,
                        // mehr Kd = ruhiger.
        cfgP.Ki = 0;
        cfgP.Kd = 0.0f;

        cfgP.uMin = -1.0f;
        cfgP.uMax = 1.0f;
        cfgP.angleMode = true;               // WICHTIG: kuerzester Drehweg, kein +-pi Sprung
        cfgP.derivativeOnMeasurement = true; // kein Kick bei Sollwinkel-Spruengen
        cfgP.dSign = HEADING_PID_D_SIGN;     // am Roboter: D war falsch herum, siehe params.h
        cfgP.Tf = 0.02f;                     // D-Anteil filtern (Winkelmessung ist meist verrauscht)
        cfgP.sampleHoldDerivative = true;    // Heading kommt mit <=100 Hz vom ESP, Regler laeuft schneller
        cfgP.derivHoldMax = 0.05f;           // 5 BNO-Perioden ohne neuen Wert -> D = 0
        cfgP.outputRateLimit = 6.0f;         // sanfter Anlauf / Ruckbegrenzung

        headingControllerP = new PID(cfgP);

        cfgPSlow = cfgP;
        cfgPSlow.Kp = HEADING_SLOW_KP;
        cfgPSlow.outputRateLimit = HEADING_SLOW_RATE;
        headingControllerPSlow = new PID(cfgPSlow);
    }

    resetHeadingController();
}

void systemlib::setHeadingControllerConfig()
{
    if (_useADRC)
    {
        if (headingControllerA)
            headingControllerA->setConfig(cfgA);
        if (headingControllerASlow)
            headingControllerASlow->setConfig(cfgASlow);
    }
    else
    {
        if (headingControllerP)
            headingControllerP->setConfig(cfgP);
        if (headingControllerPSlow)
            headingControllerPSlow->setConfig(cfgPSlow);
    }
}

float systemlib::giveHeadingController()
{
    if (_useADRC)
    {
        return _headingSlow ? ADRC_Slow_Out : ADRC_Out;
    }
    else
    {
        return _headingSlow ? PID_Slow_Out : PID_Out;
    }
}

void systemlib::setHeading(float Heading, bool Slow)
{
    _OrbitHeading = Heading;
    _headingSlow = Slow;
}

void systemlib::resetHeadingController()
{
    // Vorher: immer headingControllerA -> im Standardbetrieb (PID) nullptr-Zugriff.
    const float y0 = DEG_TO_RAD * BNO_OrbitDir;
    if (_useADRC)
    {
        if (headingControllerA)
            headingControllerA->reset(y0);
        if (headingControllerASlow)
            headingControllerASlow->reset(y0);
    }
    else
    {
        if (headingControllerP)
            headingControllerP->reset(y0);
        if (headingControllerPSlow)
            headingControllerPSlow->reset(y0);
    }
    // Sonst bekommt der erste Zyklus nach einer Pause ein riesiges dt (wird nur von dtMax gedeckelt)
    lastMicrosContrl = micros();
}

void systemlib::updateHeadingController()
{
    const uint32_t nowUs = micros();
    const float dt = (uint32_t)(nowUs - lastMicrosContrl) * 1e-6f; // us -> s
    lastMicrosContrl = nowUs;

    // Noch kein Heading vom ESP bzw. ungueltiger Wert: Regler nicht mit Muell fuettern
    if (!isfinite(BNO_OrbitDir))
        return;

    // BNO055 fehlt oder wurde vom SensorGuard (ESP) abgeschaltet: Heading ist veraltet. Auf einem alten
    // Winkel weiterzuregeln wuerde den Roboter ungebremst drehen lassen -> Drehanteil 0.
    // Die Motoren selbst werden NICHT abgeschaltet (Translation laeuft weiter).
    if (!BNO_Valid)
    {
        ADRC_Out = 0;
        PID_Out = 0;
        ADRC_Slow_Out = 0;
        PID_Slow_Out = 0;
        _headingWasInvalid = true;
        return;
    }
    if (_headingWasInvalid)
    {
        _headingWasInvalid = false;
        resetHeadingController(); // BNO wieder da: Reglerzustand neu auf den aktuellen Winkel setzen
        return;                   // diesen Zyklus nur zuruecksetzen
    }

    const float meas = DEG_TO_RAD * BNO_OrbitDir;
    if (_useADRC)
    {
        if (headingControllerA)
            ADRC_Out = headingControllerA->update(_OrbitHeading, meas, dt);
        if (headingControllerASlow)
            ADRC_Slow_Out = headingControllerASlow->update(_OrbitHeading, meas, dt);
    }
    else
    {
        if (headingControllerP)
            PID_Out = headingControllerP->update(_OrbitHeading, meas, dt);
        if (headingControllerPSlow)
            PID_Slow_Out = headingControllerPSlow->update(_OrbitHeading, meas, dt);
    }
}

bool systemlib::giveStart(void)
{
    if (RCJ_present)
    {
        return RCJ && !RCJ_Disable;
    }
    else
    {
        return startSwitch;
    }
}

/* ========================================================================
 * Bewegung: duenner Wrapper auf die Library lib/Move (Klasse Move).
 *
 * Die komplette Fahrlogik lebt jetzt in lib/Move/Move.cpp: moveToPoint mit
 * Speed-Pattern, Punkt-Array, Pfadplanung (movePath, A*) und OmniDrive.
 * systemlib::initialize() verdrahtet move.hooks mit Position, Heading und
 * den Radbefehlen. Die oeffentliche API von systemlib bleibt gleich,
 * moveToPointAvoid() heisst jetzt movePath().
 * ===================================================================== */

void systemlib::setOmniWheelVek(float vx, float vy, float omega) { move.setOmniWheelVek(vx, vy, omega); }

void systemlib::setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega) { move.setOmniWheelDir(directionDeg, speedPercent, omega); }

void systemlib::moveDir(int16_t Dir, uint8_t Speed, float Andrehwinkel, bool Slow) { move.moveDir(Dir, Speed, Andrehwinkel, Slow); }

void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel, bool Slow) { move.moveToPoint(X, Y, Speed, Andrehwinkel, Slow); }

void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow) { move.moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow); }

void systemlib::resetMoveProfile(void) { move.resetMoveProfile(); }

bool systemlib::giveMoveArrived(void) const { return move.giveMoveArrived(); }

float systemlib::giveMoveProgress(void) const { return move.giveMoveProgress(); }

bool systemlib::setPointArray(const ArrayPoint *points, uint8_t count, bool loop) { return move.setPointArray(points, count, loop); }

bool systemlib::addPointToArray(uint16_t X, uint16_t Y, int16_t Andrehwinkel, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, uint16_t HoldMs) { return move.addPointToArray(X, Y, Andrehwinkel, SpeedPattern, MaxSpeed, MinSpeed, HoldMs); }

bool systemlib::addPointToArray(const ArrayPoint &point) { return move.addPointToArray(point); }

void systemlib::resetArray(void) { move.resetArray(); }

void systemlib::startArray(bool restart) { move.startArray(restart); }

void systemlib::pauseArray(void) { move.pauseArray(); }

void systemlib::resumeArray(void) { move.resumeArray(); }

void systemlib::updateArray(void) { move.updateArray(); }

ArrayState systemlib::giveArrayState(void) const { return move.giveArrayState(); }

uint8_t systemlib::giveArrayIndex(void) const { return move.giveArrayIndex(); }

uint8_t systemlib::giveArrayCount(void) const { return move.giveArrayCount(); }

void systemlib::setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY) { move.setPathObstacles(ballX, ballY, robotX, robotY); }

void systemlib::movePath(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel, bool Slow) { move.movePath(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, Slow); }

void systemlib::resetPathPlan(void) { move.resetPathPlan(); }

bool systemlib::givePathFound(void) const { return move.givePathFound(); }

uint8_t systemlib::givePathWaypoints(void) const { return move.givePathWaypoints(); }

uint32_t systemlib::givePathTimeUs(void) const { return move.givePathTimeUs(); }

void systemlib::updateBallPath(void)
{
    ballPathCm = move.updateBallPath(giveBallPosValid(), Ball_Position.X, Ball_Position.Y,
                                     givePartnerLinked(), datasync.PositionX2, datasync.PositionY2);
}

/**
 * Ballposition fuer die Taktik (giveTeamBall*()). Laeuft in readSensors() nach dem Senden.
 * Eigener Ball gueltig -> der. Sonst der Ball des Partners, wenn
 *  - der Partner frisch ist (givePartnerLinked()),
 *  - der Partner den Ball sieht: datasync.BallPath2 >= 0. Der Partner setzt BallPath = -1, sobald
 *    sein Ball oder seine Position ungueltig ist (updateBallPath()); ein eigenes Flag gibt es nicht,
 *  - die eigene Position gueltig ist (sonst nuetzt eine Feldkoordinate nichts).
 * An den Partner geht weiter nur der EIGENE Ball (BallPositionX/Y, BallPath). Wuerde der Teamball
 * gesendet, spiegelten sich die beiden Roboter einen alten Ball endlos gegenseitig zu.
 * Latenz: BallPath wird erst nach der A*-Suche des Partners >= 0 (~100 ms). Geht das Paket mit -1
 * verloren, bleibt der alte Partnerball bis zum naechsten Refresh (SerialSync, 1 s) stehen.
 */
void systemlib::updateTeamBall(void)
{
    if (giveBallPosValid())
    {
        TeamBall_Position = Ball_Position;
        teamBallFromPartner = false;
        teamBallDir = IR_Angle; // IR-Winkel, schon mit dem Heading verrechnet
        return;
    }

    const bool ownPosOk = Position.XValid && Position.YValid;
    if (ownPosOk && givePartnerLinked() && datasync.BallPath2 >= 0.0f)
    {
        TeamBall_Position.X = datasync.BallPositionX2;
        TeamBall_Position.Y = datasync.BallPositionY2;
        TeamBall_Position.Certainty = 0.0f; // wird vom Partner nicht uebertragen
        TeamBall_Position.XValid = true;
        TeamBall_Position.YValid = true;
        TeamBall_Position.AtGoal = false;
        teamBallFromPartner = true;
        // eigener IR-Winkel ist hier veraltet -> Richtung aus den Positionen
        teamBallDir = Util.DirOf(TeamBall_Position.X - Position.X, TeamBall_Position.Y - Position.Y);
        return;
    }

    TeamBall_Position.Certainty = 0.0f;
    TeamBall_Position.XValid = false;
    TeamBall_Position.YValid = false;
    TeamBall_Position.AtGoal = false;
    teamBallFromPartner = false;
}

/**
 * Gibt einmal je intervalMs Minimum / Mittelwert / Maximum der Zykluszeit von Teensy und ESP aus.
 * Teensy: Zeit zwischen zwei readSensors()-Aufrufen. ESP: komplette loop()-Dauer, auf dem ESP ueber
 * dasselbe Fenster berechnet und per SerialSync uebertragen. Ein Aufruf in loop() genuegt.
 */
void systemlib::printCycleStats(Print &out, uint32_t intervalMs)
{
    const uint32_t now = millis();
    if ((uint32_t)(now - cycStat.lastPrintMs) < intervalMs)
        return;
    cycStat.lastPrintMs = now;

    if (cycStat.n == 0)
        return;

    out.print("[Zyklus] Teensy us min/avg/max = ");
    out.print(cycStat.minUs);
    out.print('/');
    out.print((uint32_t)(cycStat.sumUs / cycStat.n));
    out.print('/');
    out.print(cycStat.maxUs);
    out.print(" (n=");
    out.print(cycStat.n);
    out.print(", >");
    out.print((uint32_t)CYCLE_WARN_US);
    out.print("us: ");
    out.print(cycStat.overWin);
    out.print(" im Fenster / ");
    out.print(cycleOverCount);
    out.print(" gesamt)  |  ESP us min/avg/max = ");
    if (datasync.isConnected() && datasync.cycle_esp_max > 0)
    {
        out.print(datasync.cycle_esp_min);
        out.print('/');
        out.print(datasync.cycle_esp_avg);
        out.print('/');
        out.println(datasync.cycle_esp_max);
    }
    else
        out.println("n/a");

    if (sensorMask || sensorMaskEsp)
    {
        out.print("[Sensoren] Teensy: ");
        guards.printStatus(out);
        out.print(" | ESP-Maske=0x");
        out.println(sensorMaskEsp, HEX);
    }

    cycStat.minUs = 0xFFFFFFFFu;
    cycStat.maxUs = 0;
    cycStat.sumUs = 0;
    cycStat.n = 0;
    cycStat.overWin = 0;
}

void systemlib::schuss()
{
    digitalWriteFast(KICKER_PORT, HIGH);
    millisKick = millis();
}

void systemlib::kickUpdate(uint32_t delay)
{
    if (millis() - millisKick >= delay)
    {
        digitalWriteFast(KICKER_PORT, LOW);
    }
}