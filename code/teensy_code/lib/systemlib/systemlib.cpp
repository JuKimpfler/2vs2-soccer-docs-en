#include <systemlib.h>

// A*-Pathfinder (lib/pathfinder). Fehlt die Bibliothek, faehrt moveToPointAvoid() geradeaus.
#ifndef PF_AVAILABLE // kann auch per build_flags gesetzt werden: -DPF_AVAILABLE=1 / 0
#if __has_include(<pathfinder.h>)
#define PF_AVAILABLE 1
#else
#define PF_AVAILABLE 0
#endif
#endif
#if PF_AVAILABLE
#include <pathfinder.h>
#endif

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
uint32_t lastMicrosContrl = 0;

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

    // ir_ring.read_gains(IR_Gains);
    // ir_ring.read_offsets(IR_Offsets);

    setDebugTimeout(0);

#if SYS_EN_MOTORS
    ADC_Motor.init();
#endif
#if SYS_EN_LINE
    ADC_Line1.init();
    ADC_Line2.init();
    ADC_Line3.init();
    ADC_Line4.init();
    ADC_Line5.init();
    ADC_Line6.init();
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
    if ((timer.power >= 5))
    {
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
            Energy = (INA219_Main.getPower() * ((timer.power / 1000))) + Energy;
            gIna.end();
        }
        timer.power = 0;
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
    PDS.bind("Motor_Ist_VL", &MoDataVL.Speed_real, PDS_CH_MOTOR_IST_VL, "%");
    PDS.bind("Motor_Ist_VR", &MoDataVR.Speed_real, PDS_CH_MOTOR_IST_VR, "%");
    PDS.bind("Motor_Ist_HL", &MoDataHL.Speed_real, PDS_CH_MOTOR_IST_HL, "%");
    PDS.bind("Motor_Ist_HR", &MoDataHR.Speed_real, PDS_CH_MOTOR_IST_HR, "%");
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

    /*for(int i = 0 ; i<8 ; i++){
        Serial.print("channel ");
        Serial.print(i);
        Serial.print(" : ");
        Serial.println(ADC_Motor.read(i));
    }

    Serial.println(ADC_Motor.read(0)-ADC_Motor.read(1));
    */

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
#else
    MoDataVL.Speed_real = ADC_Motor.read(MotorVL_RPM, true, true);
    MoDataVL.Current = ADC_Motor.read(MotorVL_CUR, true, false);
    MoDataVR.Speed_real = ADC_Motor.read(MotorVR_RPM, true, true);
    MoDataVR.Current = ADC_Motor.read(MotorVR_CUR, true, false);
    MoDataHL.Speed_real = ADC_Motor.read(MotorHL_RPM, true, true);
    MoDataHL.Current = ADC_Motor.read(MotorHL_CUR, true, false);
    MoDataHR.Speed_real = ADC_Motor.read(MotorHR_RPM, true, true);
    MoDataHR.Current = ADC_Motor.read(MotorHR_CUR, true, false);
#endif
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
    headingControllerA = nullptr;
    headingControllerP = nullptr;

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
        headingControllerA->reset(DEG_TO_RAD * BNO_OrbitDir);
        lastMicrosContrl = micros();
    }
    else
    {
        cfgP.Ts = TS_NOMINAL; // nur Fallback, siehe loop()
        cfgP.dtMin = 1e-5f;   // 10 us -- gegen dt=0
        cfgP.dtMax = 0.03f;   // 30 ms -- deckelt Ausreisser, falls das
                              // Hauptprogramm mal laenger braucht

        cfgP.Kp = 0.2; // Start: nur P, dann I/D schrittweise zuschalten
        cfgP.Ki = 0;
        cfgP.Kd = 0.016f;

        cfgP.uMin = -1.0f;
        cfgP.uMax = 1.0f;
        cfgP.angleMode = true;               // WICHTIG: kuerzester Drehweg, kein +-pi Sprung
        cfgP.derivativeOnMeasurement = true; // kein Kick bei Sollwinkel-Spruengen
        cfgP.Tf = 0.02f;                     // D-Anteil filtern (Winkelmessung ist meist verrauscht)
        cfgP.sampleHoldDerivative = true;    // Heading kommt mit <=100 Hz vom ESP, Regler laeuft schneller
        cfgP.derivHoldMax = 0.05f;           // 5 BNO-Perioden ohne neuen Wert -> D = 0
        cfgP.outputRateLimit = 6.0f;         // sanfter Anlauf / Ruckbegrenzung

        headingControllerP = new PID(cfgP);
        headingControllerP->reset(DEG_TO_RAD * BNO_OrbitDir);
        lastMicrosContrl = micros();
    }
}

void systemlib::setHeadingControllerConfig()
{
    if (_useADRC)
    {
        if (headingControllerA)
            headingControllerA->setConfig(cfgA);
    }
    else
    {
        if (headingControllerP)
            headingControllerP->setConfig(cfgP);
    }
}

float systemlib::giveHeadingController()
{
    if (_useADRC)
    {
        return ADRC_Out;
    }
    else
    {
        return PID_Out;
    }
}

void systemlib::setHeading(float Heading)
{
    _OrbitHeading = Heading;
}

void systemlib::resetHeadingController()
{
    // Vorher: immer headingControllerA -> im Standardbetrieb (PID) nullptr-Zugriff.
    const float y0 = DEG_TO_RAD * BNO_OrbitDir;
    if (_useADRC)
    {
        if (headingControllerA)
            headingControllerA->reset(y0);
    }
    else
    {
        if (headingControllerP)
            headingControllerP->reset(y0);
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
    }
    else
    {
        if (headingControllerP)
            PID_Out = headingControllerP->update(_OrbitHeading, meas, dt);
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

void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel)
{

    float dx = X - Position.X;
    float dy = Y - Position.Y;

    float distanzCm = sqrtf(dy * dy + dx * dx);
    Speed = Speed * constrain(distanzCm / 40.0f, 0.0f, 1.0f); // 0 = am Ziel, 1 = 40cm oder mehr entfernt

    if (abs(distanzCm) < 5)
    {
        Speed = 0;
    }

    setHeading(Andrehwinkel * DEG_TO_RAD);
    setOmniWheelDir(Util.AMap(atan2f(-dx, dy) * (180.0f / PI)), Speed, giveHeadingController() * 100);
}

namespace
{
    struct MoveState
    {
        bool active = false;
        bool arrived = false;
        bool correcting = false; // nach dem Wegschieben: Feinkorrektur mit MinSpeed
        float tx = 0.0f, ty = 0.0f;
        uint8_t pattern = 0, maxS = 0, minS = 0;
        float dist0 = 0.0f; // Abstand beim Start des Patterns
        float progress = 0.0f;
        float lastSpeed = 0.0f;
        uint32_t lastCallMs = 0;
        uint32_t lastUs = 0;
    };
    MoveState mv;

    inline float smoothstep01(float x)
    {
        x = constrain(x, 0.0f, 1.0f);
        return x * x * (3.0f - 2.0f * x);
    }

    /// Verlauf f(p) in 0..1 (p = Fortschritt 0..1)
    float speedPatternValue(uint8_t pattern, float p)
    {
        p = constrain(p, 0.0f, 1.0f);
        float f;
        switch (pattern)
        {
        case SPattern_Linear:
            f = 1.0f - p;
            break;
        case SPattern_LinearUp:
            f = p;
            break;
        case SPattern_Constant:
            f = 1.0f;
            break;
        case SPattern_Trapezoid:
            f = min(min(p / 0.2f, 1.0f), (1.0f - p) / 0.4f);
            break;
        case SPattern_Triangle:
            f = 1.0f - fabsf(1.0f - 2.0f * p);
            break;
        case SPattern_QuadDecel:
            f = (1.0f - p) * (1.0f - p);
            break;
        case SPattern_ConstDecel:
            f = sqrtf(1.0f - p);
            break;
        case SPattern_SmoothStep:
            f = 1.0f - smoothstep01(p);
            break;
        case SPattern_Cosine:
            f = 0.5f * (1.0f + cosf(PI * p));
            break;
        case SPattern_Sine:
            f = sinf(PI * p);
            break;
        case SPattern_SCurve:
            f = min(smoothstep01(p / 0.25f), 1.0f - smoothstep01((p - 0.6f) / 0.4f));
            break;
        case SPattern_LateBrake:
            f = (p < 0.7f) ? 1.0f : 0.5f * (1.0f + cosf(PI * (p - 0.7f) / 0.3f));
            break;
        case SPattern_FastThenCrawl:
            f = (p < 0.5f) ? 1.0f : ((p < 0.7f) ? 1.0f - (p - 0.5f) / 0.2f : 0.0f);
            break;
        case SPattern_QuadUp:
            f = p * p;
            break;
        case SPattern_CubicUp:
            f = p * p * p;
            break;
        case SPattern_Expo:
            f = (expf(-3.0f * p) - expf(-3.0f)) / (1.0f - expf(-3.0f));
            break;
        case SPattern_Stairs:
            f = 1.0f - min(floorf(p * 4.0f), 3.0f) / 3.0f;
            break;
        case SPattern_Wave:
            f = (1.0f - p) * (0.6f + 0.4f * sinf(2.0f * PI * 3.0f * p));
            break;
        case SPattern_Pulse:
            f = (fmodf(p * 5.0f, 1.0f) < 0.6f) ? 1.0f : 0.0f;
            break;
        default:
            f = 1.0f;
            break; // unbekanntes Pattern: konstant
        }
        return constrain(f, 0.0f, 1.0f);
    }
}

void systemlib::resetMoveProfile(void)
{
    mv.active = false; // lastSpeed bleibt: rollt der Roboter weiter, steigt der Speed stetig statt von 0
}

bool systemlib::giveMoveArrived(void) const { return mv.active && mv.arrived; }

float systemlib::giveMoveProgress(void) const { return mv.progress; }

/**
 * Faehrt zum Punkt (X, Y) [cm, Feldkoordinaten] und dreht dabei auf Andrehwinkel [Grad].
 *
 * @param SpeedPattern SPattern_* aus params.h (Verlauf ueber den Fahrweg)
 * @param MaxSpeed     Speed [%] bei f = 1
 * @param MinSpeed     Speed [%] bei f = 0 (Mindestfahrt, damit der Roboter nicht stehen bleibt)
 * @param Andrehwinkel Soll-Heading [Grad], wird waehrend der ganzen Fahrt geregelt
 *
 * Zyklisch aufrufen. Position ungueltig (-1) -> Roboter haelt an, Heading wird weiter geregelt.
 * Zielkreis MOVE_ARRIVE_CM: darin Speed 0; wird der Roboter weggeschoben, faehrt er
 * nach MOVE_ARRIVE_HYST_CM mit MinSpeed zurueck. Status: giveMoveArrived().
 * Der Speed darf hoechstens mit MOVE_MAX_ACCEL_PCT_S ansteigen (weicher Anlauf, Bremsen nie begrenzt).
 */
void systemlib::moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel)
{
    // Heading wird immer geregelt, auch wenn der Roboter steht
    setHeading(Andrehwinkel * DEG_TO_RAD);
    const float omega = giveHeadingController() * 100;

    if (MaxSpeed > 100)
        MaxSpeed = 100;
    if (MinSpeed > MaxSpeed)
        MinSpeed = MaxSpeed;

    const uint32_t nowMs = millis();
    const uint32_t nowUs = micros();
    float dt = (mv.lastUs != 0) ? (nowUs - mv.lastUs) * 1e-6f : 0.0f;
    if (dt > 0.1f)
        dt = 0.0f; // lange Aufrufpause: Anlaufbegrenzung beginnt von vorn statt sofort 60 % freizugeben
    mv.lastUs = nowUs;

    // Position verloren: anhalten, Profil verwerfen
    if (Position.X < 0.0f || Position.Y < 0.0f)
    {
        resetMoveProfile();
        mv.lastSpeed = 0.0f;
        mv.lastCallMs = nowMs;
        setOmniWheelDir(0, 0, omega);
        return;
    }

    const float tx = constrain((float)X, 0.0f, feld_x);
    const float ty = constrain((float)Y, 0.0f, feld_y);
    const float dx = tx - Position.X;
    const float dy = ty - Position.Y;
    const float dist = sqrtf(dx * dx + dy * dy);

    // ---- Neustart des Patterns? -----------------------------------------
    const bool sameTarget = (fabsf(tx - mv.tx) <= MOVE_TARGET_TOL_CM) && (fabsf(ty - mv.ty) <= MOVE_TARGET_TOL_CM);
    const bool restart = !mv.active || !sameTarget || (SpeedPattern != mv.pattern) || (MaxSpeed != mv.maxS) || (MinSpeed != mv.minS) || ((nowMs - mv.lastCallMs) > (uint32_t)MOVE_RESTART_GAP_MS);
    mv.lastCallMs = nowMs;

    if (restart)
    {
        mv.active = true;
        mv.tx = tx;
        mv.ty = ty;
        mv.pattern = SpeedPattern;
        mv.maxS = MaxSpeed;
        mv.minS = MinSpeed;
        mv.dist0 = dist;
        mv.progress = 0.0f;
        mv.arrived = (dist <= MOVE_ARRIVE_CM);
        mv.correcting = false;
        // lastSpeed bleibt: rollt der Roboter noch, wird der Speed nicht ruckartig umgesetzt
    }

    // ---- Zielkreis mit Hysterese -----------------------------------------
    if (mv.arrived)
    {
        if (dist > MOVE_ARRIVE_CM + MOVE_ARRIVE_HYST_CM) // weggeschoben -> Feinkorrektur
        {
            mv.arrived = false;
            mv.correcting = true;
            mv.dist0 = dist;
            mv.progress = 0.0f;
        }
    }
    else if (dist <= MOVE_ARRIVE_CM)
    {
        mv.arrived = true;
    }

    // ---- Geschwindigkeit ----------------------------------------------------
    float speed = 0.0f;
    if (!mv.arrived)
    {
        mv.progress = (mv.dist0 > MOVE_ARRIVE_CM) ? constrain(1.0f - dist / mv.dist0, 0.0f, 1.0f) : 1.0f;

        const float f = mv.correcting ? 0.0f : speedPatternValue(mv.pattern, mv.progress);
        speed = MinSpeed + (MaxSpeed - MinSpeed) * f;

        // weicher Anlauf: Zunahme begrenzen, Abnahme (Bremsen) nie
        if (MOVE_MAX_ACCEL_PCT_S > 0.0f && speed > mv.lastSpeed + MOVE_MAX_ACCEL_PCT_S * dt)
            speed = mv.lastSpeed + MOVE_MAX_ACCEL_PCT_S * dt;
    }
    else
    {
        mv.progress = 1.0f;
    }
    mv.lastSpeed = speed;

    setOmniWheelDir(Util.AMap(atan2f(-dx, dy) * (180.0f / PI)),
                    (uint8_t)constrain(speed + 0.5f, 0.0f, 100.0f), omega);
}

/* ========================================================================
 * Punkt-Array: Liste von Zielpunkten, die nacheinander angefahren werden
 *
 * Jeder Punkt hat Ziel (X, Y), Andrehwinkel, Speed-Pattern, Max-/MinSpeed und
 * optional eine Wartezeit. Gefahren wird mit moveToPoint(), der Verlauf des
 * Speed-Patterns startet also an jedem Punkt neu.
 *
 *   ArrayPoint route[] = {
 *       // X    Y    Winkel  Pattern             Max  Min  Wartezeit
 *       {  60,  80,    0,    SPattern_Linear,     80,  25,    0 },
 *       { 120, 160,   90,    SPattern_Trapezoid,  70,  25,  500 },
 *   };
 *   Robot.setPointArray(route, 2);   // zyklisch aufrufbar: unveraendert = kein Neustart
 *   Robot.startArray();              // zyklisch aufrufbar: laeuft schon = kein Neustart
 *   Robot.updateArray();             // JEDEN Zyklus: faehrt, schaltet beim Erreichen weiter
 *
 * Ein Punkt gilt als erreicht, wenn der Zielkreis (MOVE_ARRIVE_CM) erreicht ist,
 * der Roboter auf Andrehwinkel +-ARRAY_HEADING_TOL_DEG steht und die Wartezeit
 * abgelaufen ist.
 * ===================================================================== */
#ifndef ARRAY_MAX_POINTS
#define ARRAY_MAX_POINTS 16
#endif
#ifndef ARRAY_HEADING_TOL_DEG
#define ARRAY_HEADING_TOL_DEG 5.0f // 0 = Winkel wird beim Weiterschalten nicht geprueft
#endif

namespace
{
    struct ArrayData
    {
        ArrayPoint pts[ARRAY_MAX_POINTS];
        uint8_t count = 0;
        uint8_t index = 0; // aktueller Zielpunkt
        bool loop = false;
        ArrayState state = ArrayIdle;
        bool holding = false; // Punkt erreicht, Wartezeit laeuft
        uint32_t holdStartMs = 0;
    };
    ArrayData pa;

    bool samePoint(const ArrayPoint &a, const ArrayPoint &b)
    {
        return a.X == b.X && a.Y == b.Y && a.Andrehwinkel == b.Andrehwinkel && a.SpeedPattern == b.SpeedPattern && a.MaxSpeed == b.MaxSpeed && a.MinSpeed == b.MinSpeed && a.HoldMs == b.HoldMs && a.PassCm == b.PassCm;
    }
}

/**
 * Ersetzt die komplette Liste. Zyklisch aufrufbar: sind Punkte und loop unveraendert,
 * passiert nichts (Fortschritt bleibt). Bei jeder Aenderung beginnt die Liste wieder
 * beim ersten Punkt (ein laufender oder pausierter Zustand bleibt erhalten,
 * ein beendeter/ruhender wird zu Idle -> startArray()).
 *
 * @param loop true = nach dem letzten Punkt wieder beim ersten weitermachen
 * @return false, wenn die Liste laenger als ARRAY_MAX_POINTS ist (dann unveraendert)
 */
bool systemlib::setPointArray(const ArrayPoint *points, uint8_t count, bool loop)
{
    if (count > ARRAY_MAX_POINTS || (points == nullptr && count > 0))
    {
        return false;
    }

    bool same = (count == pa.count) && (loop == pa.loop);
    for (uint8_t i = 0; same && i < count; i++)
    {
        same = samePoint(points[i], pa.pts[i]);
    }
    if (same)
    {
        return true;
    }

    for (uint8_t i = 0; i < count; i++)
    {
        pa.pts[i] = points[i];
    }
    pa.count = count;
    pa.loop = loop;
    pa.index = 0;
    pa.holding = false;
    resetMoveProfile();

    if (count == 0 || pa.state == ArrayFinished)
    {
        pa.state = ArrayIdle;
    }
    return true;
}

/**
 * Haengt einen Punkt hinten an. Eine laufende Fahrt wird dadurch nicht unterbrochen;
 * war die Liste schon beendet, faehrt der Roboter zum neuen Punkt weiter.
 *
 * @param HoldMs Wartezeit nach Erreichen des Punkts [ms], bevor der naechste folgt
 * @return false, wenn die Liste voll ist (ARRAY_MAX_POINTS)
 */
bool systemlib::addPointToArray(uint16_t X, uint16_t Y, int16_t Andrehwinkel, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, uint16_t HoldMs)
{
    ArrayPoint p;
    p.X = X;
    p.Y = Y;
    p.Andrehwinkel = Andrehwinkel;
    p.SpeedPattern = SpeedPattern;
    p.MaxSpeed = MaxSpeed;
    p.MinSpeed = MinSpeed;
    p.HoldMs = HoldMs;
    p.PassCm = 0;
    return addPointToArray(p);
}

bool systemlib::addPointToArray(const ArrayPoint &point)
{
    if (pa.count >= ARRAY_MAX_POINTS)
    {
        return false;
    }

    pa.pts[pa.count] = point;
    pa.count++;

    if (pa.state == ArrayFinished) // Liste war fertig -> zum neuen Punkt weiterfahren
    {
        pa.index = pa.count - 1;
        pa.state = ArrayRunning;
        pa.holding = false;
        resetMoveProfile();
    }
    return true;
}

/** Loescht alle Punkte und setzt den Zustand auf Idle. updateArray() sendet dann keine Motorbefehle mehr. */
void systemlib::resetArray(void)
{
    pa.count = 0;
    pa.index = 0;
    pa.loop = false;
    pa.state = ArrayIdle;
    pa.holding = false;
    resetMoveProfile();
}

/**
 * Startet die Liste beim ersten Punkt. Zyklisch aufrufbar: laeuft sie schon, ist sie
 * pausiert (-> resumeArray()) oder beendet, passiert nichts.
 *
 * @param restart true = in jedem Zustand von vorn beginnen
 */
void systemlib::startArray(bool restart)
{
    if (pa.count == 0)
    {
        return;
    }
    if (pa.state != ArrayIdle && !restart)
    {
        return;
    }

    pa.index = 0;
    pa.holding = false;
    pa.state = ArrayRunning;
    resetMoveProfile();
}

/** Haelt den Roboter an (Heading wird weiter geregelt). Der Fortschritt bleibt erhalten. */
void systemlib::pauseArray(void)
{
    if (pa.state == ArrayRunning)
    {
        pa.state = ArrayPaused;
        pa.holding = false;
        resetMoveProfile();
        mv.lastSpeed = 0.0f; // Roboter steht -> Anlauf nach resumeArray() wieder begrenzt
    }
}

/** Setzt eine pausierte Liste am aktuellen Punkt fort (das Speed-Pattern startet fuer diesen Punkt neu). */
void systemlib::resumeArray(void)
{
    if (pa.state == ArrayPaused)
    {
        pa.state = ArrayRunning;
        pa.holding = false;
        resetMoveProfile();
    }
}

/**
 * Jeden Zyklus aufrufen (wie moveToPoint). Faehrt den aktuellen Punkt an und schaltet
 * weiter, sobald er erreicht ist.
 *
 *  Idle      -> keine Motorbefehle
 *  Running   -> faehrt / wartet am Punkt
 *  Paused    -> steht, haelt Andrehwinkel des aktuellen Punkts
 *  Finished  -> haelt Position und Winkel des letzten Punkts
 */
void systemlib::updateArray(void)
{
    if (pa.count == 0)
    {
        return;
    }

    const ArrayPoint &p = pa.pts[pa.index];

    switch (pa.state)
    {
    case ArrayRunning:
        break;

    case ArrayFinished:
        moveToPoint(p.X, p.Y, p.SpeedPattern, p.MaxSpeed, p.MinSpeed, p.Andrehwinkel);
        return;

    case ArrayPaused:
        setHeading(p.Andrehwinkel * DEG_TO_RAD);
        setOmniWheelDir(0, 0, giveHeadingController() * 100);
        return;

    default: // ArrayIdle
        return;
    }

    moveToPoint(p.X, p.Y, p.SpeedPattern, p.MaxSpeed, p.MinSpeed, p.Andrehwinkel);

    // ---- Durchfahrpunkt: weiterschalten, ohne anzuhalten ------------------------
    // Zielkreis, Winkel und Wartezeit gelten nur fuer Haltepunkte (PassCm = 0) und den letzten Punkt.
    if (p.PassCm > 0 && !(pa.index + 1 >= pa.count && !pa.loop))
    {
        pa.holding = false;
        const float dx = p.X - Position.X;
        const float dy = p.Y - Position.Y;
        if (Position.X >= 0.0f && Position.Y >= 0.0f && sqrtf(dx * dx + dy * dy) <= p.PassCm)
        {
            pa.index = (pa.index + 1 < pa.count) ? (pa.index + 1) : 0;
            resetMoveProfile(); // Pattern fuer den naechsten Punkt von vorn, Speed laeuft stetig weiter
        }
        return;
    }

    // ---- Punkt erreicht? ----------------------------------------------------
    const float headingErr = fabsf(Util.AMap(p.Andrehwinkel - BNO_OrbitDir));
    const bool reached = giveMoveArrived() && (ARRAY_HEADING_TOL_DEG <= 0.0f || headingErr <= ARRAY_HEADING_TOL_DEG);

    if (!reached)
    {
        pa.holding = false;
        return;
    }

    const uint32_t nowMs = millis();
    if (!pa.holding)
    {
        pa.holding = true;
        pa.holdStartMs = nowMs;
    }
    if ((uint32_t)(nowMs - pa.holdStartMs) < p.HoldMs)
    {
        return; // Wartezeit laeuft
    }

    // ---- weiterschalten ---------------------------------------------------------
    pa.holding = false;
    if (pa.index + 1 < pa.count)
    {
        pa.index++;
        resetMoveProfile(); // Pattern fuer den neuen Punkt von vorn, auch bei gleichem Ziel
    }
    else if (pa.loop)
    {
        pa.index = 0;
        resetMoveProfile();
    }
    else
    {
        pa.state = ArrayFinished;
    }
}

ArrayState systemlib::giveArrayState(void) const { return pa.state; }
uint8_t systemlib::giveArrayIndex(void) const { return pa.index; }
uint8_t systemlib::giveArrayCount(void) const { return pa.count; }

/* ========================================================================
 * Pfadplanung: moveToPointAvoid()
 *
 * Verknuepft den A*-Pathfinder (lib/pathfinder) mit dem Punkt-Array:
 *
 *   Position, Ziel, Ball, Partner  ->  pathfinder::findPath()  (Raster 90 x 120)
 *     ->  Zellpfad  ->  Linie-fuer-Linie vereinfachen (wenige Wegpunkte, in cm)
 *     ->  Wegpunkte als ArrayPoints  ->  setPointArray() / updateArray()
 *
 * Das Speed-Pattern gilt fuer die GANZE Strecke: Zwischenpunkte bekommen je
 * ein konstantes Tempo, das aus dem Pattern an der Stelle des Teilstuecks
 * berechnet wird; sie werden ohne Halt durchfahren (PassCm). Das letzte
 * Teilstueck faehrt das Pattern selbst, inkl. Zielkreis und Andrehwinkel.
 *
 * Neu geplant wird bei: neuem Ziel / Pattern / Speed, bewegtem Hindernis
 * (> PF_OBST_MOVE_CM) und zyklisch alle PF_REPLAN_MS (nur wenn noch unterwegs).
 *
 * Ohne die Bibliothek (kein <pathfinder.h>) faehrt moveToPointAvoid() einfach
 * geradeaus per moveToPoint().
 *
 * ACHTUNG: Waehrend moveToPointAvoid() benutzt wird, gehoert ihm das Punkt-Array.
 * ===================================================================== */
#ifndef PF_REPLAN_MS
#define PF_REPLAN_MS 300 // Neuplanung alle ... ms, solange der Roboter unterwegs ist
#endif
#ifndef PF_REPLAN_FAIL_MS
#define PF_REPLAN_FAIL_MS 1000 // nach einer gescheiterten Planung seltener erneut versuchen
#endif
#ifndef PF_OBST_MOVE_CM
#define PF_OBST_MOVE_CM 8.0f // Hindernis hat sich so weit bewegt -> sofort neu planen
#endif
#ifndef PF_PASS_CM
#define PF_PASS_CM 12 // Zwischenpunkte gelten ab diesem Abstand als durchfahren
#endif
#ifndef PF_LOS_MAX_CELLS
#define PF_LOS_MAX_CELLS 80 // so weit (in Zellen) wird beim Vereinfachen vorausgeschaut
#endif
#ifndef PF_SLICE_US
#define PF_SLICE_US 150 // Rechenzeit der Pfadsuche je Zyklus [us]. Die Suche laeuft ueber mehrere Zyklen, der Roboter faehrt dabei den alten Weg weiter
#endif
#ifndef PF_REPLAN_MIN_MS
#define PF_REPLAN_MIN_MS 50 // frueheste Neuplanung nach einem bewegten Hindernis (Ball rollt -> sonst Dauerplanung)
#endif
#ifndef PF_SNAP_RADIUS
#define PF_SNAP_RADIUS 6 // Ziel in gesperrter Zone (Ball an der Wand): naechste freie Zelle in dieser Naehe ansteuern, 0 = aus
#endif
#ifndef PF_FALLBACK_DIRECT
#define PF_FALLBACK_DIRECT 1 // 1 = ohne Weg geradeaus fahren, 0 = stehen bleiben
#endif

#if PF_AVAILABLE

// Gewichtskarte (weights.cpp): enthaelt nach findPath() auch die Masken von Ball und Partner
extern uint8_t field[pathfinder::kFieldWidth][pathfinder::kFieldHeight];

namespace
{
    constexpr uint8_t PF_NO_OBSTACLE = 255; // Zelle ausserhalb des Rasters: Maske wird nicht gesetzt

    struct PathPlan
    {
        bool valid = false; // es gibt eine Planung fuer das aktuelle Ziel
        bool found = false; // A* hat einen Weg gefunden
        uint16_t tx = 0, ty = 0;
        uint8_t pattern = 0, maxS = 0, minS = 0;
        int16_t ballIn[2] = {-1, -1}; // aktuelle Eingabe [cm], -1 = kein Hindernis
        int16_t robIn[2] = {-1, -1};
        int16_t ballUsed[2] = {-1, -1}; // beim letzten Planen verwendet
        int16_t robUsed[2] = {-1, -1};
        uint32_t lastPlanMs = 0;
        uint32_t planUs = 0; // Rechenzeit der letzten Planung, ueber alle Zeitscheiben summiert
        uint16_t slices = 0; // so viele Zyklen hat die letzte Planung gebraucht

        // ---- laufender Planungsauftrag (Suche ueber mehrere Zyklen) ----
        bool searching = false;
        uint8_t attempt = 0;
        bool jRestart = false;
        bool jHasBall = false, jHasRob = false;
        uint8_t jSc[2] = {0, 0}, jTc[2] = {0, 0}, jBc[2] = {0, 0}, jRc[2] = {0, 0};
        float jSx = 0.0f, jSy = 0.0f, jFieldX = 0.0f, jFieldY = 0.0f;
        uint16_t jTx = 0, jTy = 0;
        uint8_t jPattern = 0, jMaxS = 0, jMinS = 0;
        int16_t jAngle = 0;
        uint8_t wpCount = 0;
        float total0 = 1.0f; // Streckenlaenge [cm], auf die sich der Pattern-Fortschritt bezieht
        uint8_t path[pathfinder::kPathMaxLength][2];
    };
    PathPlan pf;

    /// Zweite Suche: Pfadlaenge Roboter -> Ball (updateBallPath()). Teilt sich den
    /// Pathfinder mit moveToPointAvoid(); die Fahrplanung hat Vorrang und bricht sie ab.
    struct BallProbe
    {
        bool searching = false; // diese Suche belegt gerade den Pathfinder
        uint8_t attempt = 0;    // 0 = mit Partner als Hindernis, 1 = ohne
        bool hasRob = false;
        uint8_t sc[2] = {0, 0}, tc[2] = {0, 0}, rc[2] = {0, 0};
        float sx = 0.0f, sy = 0.0f, bx = 0.0f, by = 0.0f; // Start / Ball [cm], fuer den Rueckfall auf Luftlinie
        uint32_t lastMs = 0;
        uint8_t path[pathfinder::kPathMaxLength][2];
    };
    BallProbe bp;

    uint8_t cmToCell(float cm, float fieldCm, uint8_t cells)
    {
        const int c = (int)(cm / fieldCm * cells);
        return (uint8_t)constrain(c, 0, (int)cells - 1);
    }

    float cellToCm(uint8_t cell, float fieldCm, uint8_t cells)
    {
        return (cell + 0.5f) * fieldCm / cells;
    }

    /// true, wenn auf der Linie (Bresenham) nichts blockiert ist und keine Zelle teurer als costLimit ist
    bool lineClear(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t costLimit)
    {
        int x = x0;
        int y = y0;
        const int dx = abs((int)x1 - (int)x0);
        const int dy = abs((int)y1 - (int)y0);
        const int sx = (x0 < x1) ? 1 : -1;
        const int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;

        while (true)
        {
            const uint8_t w = field[x][y];
            if (w >= 255 || w > costLimit)
            {
                return false;
            }
            if (x == x1 && y == y1)
            {
                return true;
            }
            const int e2 = 2 * err;
            if (e2 > -dy)
            {
                err -= dy;
                x += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y += sy;
            }
        }
    }

    /**
     * Zellpfad auf wenige Wegpunkte reduzieren: von jedem Ankerpunkt so weit voraus,
     * wie eine freie Gerade moeglich ist. Die Gerade darf nie durch teurere Zellen laufen
     * als der A*-Weg selbst (die Gewichte der Karte bleiben also wirksam).
     *
     * @return Anzahl der Wegpunkte in wp (ohne Startzelle, der letzte ist die Zielzelle)
     */
    uint8_t simplifyPath(uint16_t len, uint8_t (&wp)[ARRAY_MAX_POINTS][2])
    {
        uint8_t runMax[PF_LOS_MAX_CELLS + 1];
        uint8_t n = 0;
        uint16_t i = 0;

        while (i + 1 < len && n < ARRAY_MAX_POINTS)
        {
            const uint16_t jMax = (i + PF_LOS_MAX_CELLS < len - 1) ? (i + PF_LOS_MAX_CELLS) : (len - 1);

            uint8_t m = 0;
            for (uint16_t j = i + 1; j <= jMax; j++)
            {
                const uint8_t w = field[pf.path[j][0]][pf.path[j][1]];
                if (w > m)
                    m = w;
                runMax[j - i] = m;
            }

            uint16_t best = i + 1; // mindestens ein Schritt: der A*-Weg ist begehbar
            for (uint16_t j = jMax; j > i + 1; j--)
            {
                if (lineClear(pf.path[i][0], pf.path[i][1], pf.path[j][0], pf.path[j][1], runMax[j - i]))
                {
                    best = j;
                    break;
                }
            }

            wp[n][0] = pf.path[best][0];
            wp[n][1] = pf.path[best][1];
            n++;
            i = best;
        }
        return n;
    }

    /// true, wenn sich ein Hindernis gegenueber der letzten Planung bewegt hat (oder neu/weg ist)
    bool obstacleMoved(const int16_t (&now)[2], const int16_t (&used)[2])
    {
        const bool a = (now[0] >= 0 && now[1] >= 0);
        const bool b = (used[0] >= 0 && used[1] >= 0);
        if (a != b)
            return true;
        if (!a)
            return false;
        const float dx = now[0] - used[0];
        const float dy = now[1] - used[1];
        return sqrtf(dx * dx + dy * dy) > PF_OBST_MOVE_CM;
    }

    /**
     * Zeitscheibenplanung: A* + Vereinfachung + Tempo je Teilstueck -> ArrayPoints.
     *
     * startPlan() merkt sich den Auftrag, nextAttempt() startet die naechste Suche:
     *   1) mit Ball und Partner, 2) ohne Ball (Ziel liegt oft im Ballbereich),
     *   3) ohne Hindernisse (Startzelle im Sperrbereich).
     * servicePlan() rechnet je Zyklus hoechstens PF_SLICE_US weiter; blockiert wird nie laenger.
     * Ist ein Weg da, macht finishRoute() daraus die ArrayPoints.
     */
    bool nextAttempt()
    {
        while (pf.attempt < 3)
        {
            const uint8_t attempt = pf.attempt++;
            if (attempt == 1 && !pf.jHasBall)
                continue;
            if (attempt == 2 && !pf.jHasRob)
                continue;

            const bool useBall = (attempt == 0);
            const bool useRob = (attempt <= 1);
            if (pathfinder::beginSearch(pf.jSc[0], pf.jSc[1], pf.jTc[0], pf.jTc[1],
                                        useBall ? pf.jBc[0] : PF_NO_OBSTACLE, useBall ? pf.jBc[1] : PF_NO_OBSTACLE,
                                        useRob ? pf.jRc[0] : PF_NO_OBSTACLE, useRob ? pf.jRc[1] : PF_NO_OBSTACLE,
                                        PF_SNAP_RADIUS))
            {
                pf.searching = true;
                return true;
            }
            // sofort aussichtslos (Ziel/Start eingemauert) -> naechster Versuch ohne Rechenzeit
        }
        pf.searching = false;
        return false;
    }

    bool startPlan(float sx, float sy, float fieldX, float fieldY, uint16_t tx, uint16_t ty,
                   uint8_t pattern, uint8_t maxS, uint8_t minS, int16_t angle, bool restartPattern)
    {
        const uint8_t W = pathfinder::kFieldWidth;
        const uint8_t H = pathfinder::kFieldHeight;

        pathfinder::abortSearch();
        bp.searching = false; // Fahrplanung hat Vorrang, Ball-Pfadsuche startet spaeter neu
        pf.jSx = sx;
        pf.jSy = sy;
        pf.jFieldX = fieldX;
        pf.jFieldY = fieldY;
        pf.jTx = tx;
        pf.jTy = ty;
        pf.jPattern = pattern;
        pf.jMaxS = maxS;
        pf.jMinS = minS;
        pf.jAngle = angle;
        pf.jRestart = restartPattern;

        pf.jSc[0] = cmToCell(sx, fieldX, W);
        pf.jSc[1] = cmToCell(sy, fieldY, H);
        pf.jTc[0] = cmToCell(tx, fieldX, W);
        pf.jTc[1] = cmToCell(ty, fieldY, H);

        pf.jHasBall = (pf.ballIn[0] >= 0 && pf.ballIn[1] >= 0);
        pf.jHasRob = (pf.robIn[0] >= 0 && pf.robIn[1] >= 0);
        pf.jBc[0] = pf.jHasBall ? cmToCell(pf.ballIn[0], fieldX, W) : PF_NO_OBSTACLE;
        pf.jBc[1] = pf.jHasBall ? cmToCell(pf.ballIn[1], fieldY, H) : PF_NO_OBSTACLE;
        pf.jRc[0] = pf.jHasRob ? cmToCell(pf.robIn[0], fieldX, W) : PF_NO_OBSTACLE;
        pf.jRc[1] = pf.jHasRob ? cmToCell(pf.robIn[1], fieldY, H) : PF_NO_OBSTACLE;

        pf.attempt = 0;
        pf.planUs = 0;
        pf.slices = 0;
        return nextAttempt();
    }

    /// Zellpfad der fertigen Suche -> Wegpunkte, Tempo je Teilstueck
    bool finishRoute(ArrayPoint (&route)[ARRAY_MAX_POINTS], uint8_t &count)
    {
        const float sx = pf.jSx, sy = pf.jSy, fieldX = pf.jFieldX, fieldY = pf.jFieldY;
        const uint16_t tx = pf.jTx, ty = pf.jTy;
        const uint8_t pattern = pf.jPattern, maxS = pf.jMaxS, minS = pf.jMinS;
        const int16_t angle = pf.jAngle;
        const uint8_t W = pathfinder::kFieldWidth;
        const uint8_t H = pathfinder::kFieldHeight;

        uint16_t len = 0;
        if (!pathfinder::takePath(pf.path, len))
        {
            return false;
        }

        // ---- Wegpunkte (cm) -------------------------------------------------
        uint8_t wp[ARRAY_MAX_POINTS][2];
        uint8_t n = (len >= 2) ? simplifyPath(len, wp) : 0;

        float px[ARRAY_MAX_POINTS + 1];
        float py[ARRAY_MAX_POINTS + 1];
        px[0] = sx;
        py[0] = sy;
        for (uint8_t i = 0; i < n; i++)
        {
            px[i + 1] = cellToCm(wp[i][0], fieldX, W);
            py[i + 1] = cellToCm(wp[i][1], fieldY, H);
        }
        if (n == 0)
            n = 1;  // Start und Ziel in derselben Zelle: nur das Ziel
        px[n] = tx; // letzter Punkt = exaktes Ziel, nicht Zellmitte
        py[n] = ty;

        // ---- Tempo: Pattern ueber die ganze Strecke --------------------------------
        float total = 0.0f;
        float seg[ARRAY_MAX_POINTS];
        for (uint8_t i = 0; i < n; i++)
        {
            const float dx = px[i + 1] - px[i];
            const float dy = py[i + 1] - py[i];
            seg[i] = sqrtf(dx * dx + dy * dy);
            total += seg[i];
        }
        if (total < 1.0f)
            total = 1.0f;

        // Der Pattern-Fortschritt bezieht sich auf die Strecke bei Fahrtbeginn (neues Ziel / Pattern / Speed).
        // Periodische Neuplanungen aendern das nicht, sonst wuerde das Tempo bei jeder Neuplanung neu anlaufen.
        if (pf.jRestart || total > pf.total0)
            pf.total0 = total;

        float cum = 0.0f;
        for (uint8_t i = 0; i < n; i++)
        {
            const float pStart = constrain(1.0f - (total - cum) / pf.total0, 0.0f, 1.0f);
            const float pMid = constrain(1.0f - (total - cum - 0.5f * seg[i]) / pf.total0, 0.0f, 1.0f);
            cum += seg[i];

            ArrayPoint &a = route[i];
            a.X = (uint16_t)constrain(px[i + 1] + 0.5f, 0.0f, fieldX);
            a.Y = (uint16_t)constrain(py[i + 1] + 0.5f, 0.0f, fieldY);
            a.Andrehwinkel = angle;
            a.HoldMs = 0;

            if (i + 1 < n) // Zwischenpunkt: konstantes Tempo, ohne Halt durchfahren
            {
                const float v = minS + (maxS - minS) * speedPatternValue(pattern, pMid);
                a.SpeedPattern = SPattern_Constant;
                a.MaxSpeed = (uint8_t)(v + 0.5f);
                a.MinSpeed = a.MaxSpeed;
                a.PassCm = PF_PASS_CM;
            }
            else // letztes Teilstueck: Pattern bis zum Ziel
            {
                const float v0 = minS + (maxS - minS) * speedPatternValue(pattern, pStart);
                a.SpeedPattern = pattern;
                a.MaxSpeed = (uint8_t)(v0 + 0.5f);
                a.MinSpeed = minS;
                a.PassCm = 0;
            }
        }
        count = n;
        return true;
    }

    enum PlanResult : uint8_t
    {
        PlanIdle,    // keine Suche aktiv
        PlanRunning, // Suche laeuft, naechster Zyklus rechnet weiter
        PlanDone,    // Weg da, route/count gueltig
        PlanFailed   // alle Versuche ohne Weg
    };

    /// Pro Zyklus aufrufen: rechnet hoechstens PF_SLICE_US weiter
    PlanResult servicePlan(ArrayPoint (&route)[ARRAY_MAX_POINTS], uint8_t &count)
    {
        if (!pf.searching)
            return PlanIdle;

        const uint32_t t0 = micros();
        const pathfinder::Status st = pathfinder::stepSearch(PF_SLICE_US);
        pf.slices++;

        PlanResult r;
        if (st == pathfinder::Status::Running)
        {
            r = PlanRunning;
        }
        else if (st == pathfinder::Status::Found)
        {
            pf.searching = false;
            r = finishRoute(route, count) ? PlanDone : PlanFailed;
        }
        else if (nextAttempt()) // ohne Ergebnis -> naechster Versuch (beginSearch kostet ~30 us)
        {
            r = PlanRunning;
        }
        else
        {
            pf.searching = false;
            r = PlanFailed;
        }

        pf.planUs += micros() - t0;
        return r;
    }

    /// Naechster Versuch der Ball-Pfadsuche: 1) mit Partner, 2) ohne (Ball liegt im Partner-Bereich)
    bool bpNextAttempt()
    {
        while (bp.attempt < 2)
        {
            const uint8_t attempt = bp.attempt++;
            if (attempt == 1 && !bp.hasRob)
                continue;
            const bool useRob = (attempt == 0) && bp.hasRob;
            if (pathfinder::beginSearch(bp.sc[0], bp.sc[1], bp.tc[0], bp.tc[1],
                                        PF_NO_OBSTACLE, PF_NO_OBSTACLE, // Ball ist das Ziel, kein Hindernis
                                        useRob ? bp.rc[0] : PF_NO_OBSTACLE, useRob ? bp.rc[1] : PF_NO_OBSTACLE,
                                        PF_SNAP_RADIUS))
            {
                bp.searching = true;
                return true;
            }
        }
        bp.searching = false;
        return false;
    }

    /// Laenge des gefundenen Zellpfads [cm]
    float bpPathLengthCm(float fieldX, float fieldY)
    {
        uint16_t len = 0;
        if (!pathfinder::takePath(bp.path, len) || len < 2)
            return 0.0f;
        const float cw = fieldX / pathfinder::kFieldWidth;
        const float ch = fieldY / pathfinder::kFieldHeight;
        float sum = 0.0f;
        for (uint16_t i = 1; i < len; i++)
        {
            const float dx = ((int)bp.path[i][0] - (int)bp.path[i - 1][0]) * cw;
            const float dy = ((int)bp.path[i][1] - (int)bp.path[i - 1][1]) * ch;
            sum += sqrtf(dx * dx + dy * dy);
        }
        return sum;
    }
}

#endif // PF_AVAILABLE

#ifndef BP_PERIOD_MS
#define BP_PERIOD_MS 100 // Pfadlaenge zum Ball hoechstens so oft neu berechnen [ms]
#endif

/**
 * Pfadlaenge Roboter -> Ball [cm] per A*, Partner (datasync.PositionX2/Y2) als Hindernis.
 * Laeuft in readSensors(). Rechnet hoechstens PF_SLICE_US je Zyklus und nur, wenn
 * moveToPointAvoid() den Pathfinder gerade nicht braucht.
 * Ergebnis: ballPathCm, -1 = Ball oder Position unbekannt. Kein Weg -> Luftlinie.
 */
void systemlib::updateBallPath(void)
{
    if (!(Ball_Position.XValid && Ball_Position.YValid))
    {
#if PF_AVAILABLE
        if (bp.searching)
        {
            pathfinder::abortSearch();
            bp.searching = false;
        }
#endif
        ballPathCm = -1.0f;
        return;
    }

#if PF_AVAILABLE
    if (!bp.searching)
    {
        if (pf.searching || (uint32_t)(millis() - bp.lastMs) < BP_PERIOD_MS)
            return; // Fahrplanung rechnet gerade oder Ergebnis noch frisch: alter Wert bleibt
        bp.lastMs = millis();

        const uint8_t W = pathfinder::kFieldWidth;
        const uint8_t H = pathfinder::kFieldHeight;
        bp.sx = Position.X;
        bp.sy = Position.Y;
        bp.bx = Ball_Position.X;
        bp.by = Ball_Position.Y;
        bp.sc[0] = cmToCell(bp.sx, feld_x, W);
        bp.sc[1] = cmToCell(bp.sy, feld_y, H);
        bp.tc[0] = cmToCell(bp.bx, feld_x, W);
        bp.tc[1] = cmToCell(bp.by, feld_y, H);
        bp.hasRob = givePartnerLinked() && datasync.PositionX2 >= 0.0f && datasync.PositionY2 >= 0.0f;
        bp.rc[0] = bp.hasRob ? cmToCell(datasync.PositionX2, feld_x, W) : PF_NO_OBSTACLE;
        bp.rc[1] = bp.hasRob ? cmToCell(datasync.PositionY2, feld_y, H) : PF_NO_OBSTACLE;
        bp.attempt = 0;
        if (!bpNextAttempt())
        {
            ballPathCm = hypotf(bp.bx - bp.sx, bp.by - bp.sy); // eingemauert: Luftlinie
            return;
        }
    }

    const pathfinder::Status st = pathfinder::stepSearch(PF_SLICE_US);
    if (st == pathfinder::Status::Running)
        return;
    if (st == pathfinder::Status::Found)
    {
        ballPathCm = bpPathLengthCm(feld_x, feld_y);
        bp.searching = false;
        return;
    }
    if (bpNextAttempt())
        return;
    ballPathCm = hypotf(bp.bx - bp.sx, bp.by - bp.sy); // kein Weg: Luftlinie
#else
    ballPathCm = hypotf(Ball_Position.X - Position.X, Ball_Position.Y - Position.Y);
#endif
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
 * Hindernisse fuer die Pfadplanung [cm, Feldkoordinaten]. -1 = kein Hindernis.
 * Zyklisch aufrufbar, vor moveToPointAvoid(). Ball = Ball, Roboter = Partner (oder Gegner).
 */
void systemlib::setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY)
{
#if PF_AVAILABLE
    pf.ballIn[0] = ballX;
    pf.ballIn[1] = ballY;
    pf.robIn[0] = robotX;
    pf.robIn[1] = robotY;
#endif
}

/**
 * Wie moveToPoint(), aber um Hindernisse herum. Zyklisch aufrufen.
 * Alle Parameter wie bei moveToPoint(); das Speed-Pattern gilt fuer die ganze Strecke.
 *
 * Kein Weg gefunden: PF_FALLBACK_DIRECT = 1 faehrt geradeaus per moveToPoint(),
 * sonst bleibt der Roboter stehen und haelt den Winkel. Status: givePathFound().
 */
void systemlib::moveToPointAvoid(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel)
{
#if PF_AVAILABLE
    // Position unbekannt: moveToPoint() haelt an und regelt den Winkel
    if (Position.X < 0.0f || Position.Y < 0.0f)
    {
        moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel);
        return;
    }

    const uint32_t nowMs = millis();

    const bool settingsChanged = !pf.valid || X != pf.tx || Y != pf.ty || SpeedPattern != pf.pattern || MaxSpeed != pf.maxS || MinSpeed != pf.minS;
    const bool moved = obstacleMoved(pf.ballIn, pf.ballUsed) || obstacleMoved(pf.robIn, pf.robUsed);
    const bool settled = pf.found && giveMoveArrived(); // am Ziel: nicht dauernd neu planen
    const uint32_t interval = pf.found ? PF_REPLAN_MS : PF_REPLAN_FAIL_MS;
    const bool due = !settled && (uint32_t)(nowMs - pf.lastPlanMs) >= interval;
    const bool movedDue = moved && (uint32_t)(nowMs - pf.lastPlanMs) >= PF_REPLAN_MIN_MS;

    // Neue Einstellungen verwerfen eine laufende Suche; sonst laeuft die begonnene Suche zu Ende
    const bool wantPlan = settingsChanged || ((movedDue || due) && !pf.searching);

    PlanResult plan = PlanIdle;
    ArrayPoint route[ARRAY_MAX_POINTS];
    uint8_t count = 0;

    if (wantPlan)
    {
        pf.lastPlanMs = nowMs;
        pf.valid = true;
        pf.tx = X;
        pf.ty = Y;
        pf.pattern = SpeedPattern;
        pf.maxS = MaxSpeed;
        pf.minS = MinSpeed;
        for (uint8_t i = 0; i < 2; i++)
        {
            pf.ballUsed[i] = pf.ballIn[i];
            pf.robUsed[i] = pf.robIn[i];
        }

        const uint32_t t0 = micros();
        if (!startPlan(Position.X, Position.Y, feld_x, feld_y, X, Y,
                       SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel, settingsChanged))
        {
            plan = PlanFailed; // Start oder Ziel eingemauert: gar nicht erst suchen
        }
        pf.planUs += micros() - t0;
    }

    if (plan == PlanIdle)
        plan = servicePlan(route, count); // hoechstens PF_SLICE_US Rechenzeit in diesem Zyklus

    if (plan == PlanDone)
    {
        pf.found = true;
        pf.wpCount = count;
        setPointArray(route, count); // unveraenderte Wegpunkte: kein Neustart
    }
    else if (plan == PlanFailed)
    {
        pf.found = false;
        pf.wpCount = 0;
        resetArray();
    }

    if (pf.found)
    {
        // Winkel darf sich waehrend der Fahrt aendern, ohne dass neu geplant wird
        for (uint8_t i = 0; i < pa.count; i++)
        {
            pa.pts[i].Andrehwinkel = Andrehwinkel;
        }
        startArray();
        updateArray();
    }
    else
    {
#if PF_FALLBACK_DIRECT
        moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel);
#else
        setHeading(Andrehwinkel * DEG_TO_RAD);
        setOmniWheelDir(0, 0, giveHeadingController() * 100);
#endif
    }
#else
    moveToPoint(X, Y, SpeedPattern, MaxSpeed, MinSpeed, Andrehwinkel);
#endif
}

/**
 * Verwirft Planung, Punkt-Array und Fahrprofil (Speed 0). Aufrufen beim Wechsel in einen anderen
 * Modus, damit die naechste Fahrt ohne Reste der vorigen beginnt.
 */
void systemlib::resetPathPlan(void)
{
#if PF_AVAILABLE
    pf.searching = false;
    bp.searching = false;
    pathfinder::abortSearch();
    pf.valid = false;
    pf.found = false;
    pf.wpCount = 0;
    pf.total0 = 1.0f;
#endif
    resetArray();
    mv.lastSpeed = 0.0f;
}

#if PF_AVAILABLE
bool systemlib::givePathFound(void) const { return pf.found; }
uint8_t systemlib::givePathWaypoints(void) const { return pf.wpCount; }
uint32_t systemlib::givePathTimeUs(void) const { return pf.planUs; }
#else
bool systemlib::givePathFound(void) const { return false; }
uint8_t systemlib::givePathWaypoints(void) const { return 0; }
uint32_t systemlib::givePathTimeUs(void) const { return 0; }
#endif

void systemlib::setOmniWheelVek(float vx, float vy, float omega)
{
    float w[4];
    static const float wheelAngles[4] = {45, 315, 135, 225};
    for (int i = 0; i < 4; ++i)
    {
        w[i] = -sinf(wheelAngles[i] * DEG_TO_RAD) * -vx + cosf(wheelAngles[i] * DEG_TO_RAD) * vy + omega;
        w[i] = constrain(w[i], -100, 100);
    }
    setMotorData(MoDataVL.ID, w[0], true, false);
    setMotorData(MoDataVR.ID, w[1], true, false);
    setMotorData(MoDataHL.ID, w[2], true, false);
    setMotorData(MoDataHR.ID, w[3], true, false);
}

void systemlib::setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega)
{
    directionDeg = directionDeg - BNO_OrbitDir;

    directionDeg = Util.AMap(directionDeg);

    float w[4];
    static const float wheelAngles[4] = {45, 315, 135, 225};
    // Serial.println("omega : "+String(omega));  // deaktiviert: blockierendes USB-Serial im 100-Hz-Takt verfaelscht dt

    float directionRad = directionDeg * DEG_TO_RAD;
    float speedNorm = speedPercent / 100.0f; // 0..1

    float vx = cosf(directionRad) * speedNorm * 100;
    float vy = sinf(directionRad) * speedNorm * 100;

    for (int i = 0; i < 4; ++i)
    {
        w[i] = -sinf(wheelAngles[i] * DEG_TO_RAD) * -vx + cosf(wheelAngles[i] * DEG_TO_RAD) * vy + omega;
        w[i] = constrain(w[i], -100, 100);
    }

    setMotorData(MoDataVL.ID, w[0], true, false);
    setMotorData(MoDataVR.ID, w[1], true, false);
    setMotorData(MoDataHL.ID, w[2], true, false);
    setMotorData(MoDataHR.ID, w[3], true, false);
}

int checkWallDistance(float posX, float posY)
{
    const float MARGIN_CM = 20.0f;
    const float FIELD_X_CM = 183.0f;
    const float FIELD_Y_CM = 243.0f;

    // Ungültige Positionen (z. B. -1 aus der Fallback-Logik) direkt abfangen
    if (posX < 0.0f || posY < 0.0f)
    {
        return -1;
    }

    // Prüfen, ob eine der 4 Wände unterschritten wird
    if (posX < MARGIN_CM || posX > (FIELD_X_CM - MARGIN_CM) ||
        posY < MARGIN_CM || posY > (FIELD_Y_CM - MARGIN_CM))
    {
        return 1; // Näher als 10 cm an der Wand
    }

    return 0; // Sicherer Bereich
}

void systemlib::moveDir(int16_t Dir, uint8_t Speed, float Andrehwinkel)
{
    setHeading(Andrehwinkel * DEG_TO_RAD);
    if (checkWallDistance(Position.X, Position.Y) == 1)
    {
        setOmniWheelDir(Dir, 5, giveHeadingController() * 100);
    }
    else
    {
        setOmniWheelDir(Dir, Speed, giveHeadingController() * 100);
    }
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