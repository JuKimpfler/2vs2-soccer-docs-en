#include <Arduino.h>
#include "systemlib.h"
#include "ConfigMenu.h"
#include <PDS.h>

systemlib sys;
bool identity = false;
Adafruit_NeoPixel pixels(4 + 8, 22, NEO_GRB + NEO_KHZ800);
ConfigMenu config(pixels);

void setup()
{
    // initialize() startet PDS mit und bindet die Systemwerte auf die festen
    // Kanaele 0..25 (siehe systemlib::setupPDS() / docs/PDS_Belegung.md).
    // Telemetrie laeuft danach von allein -- PDS.update() steckt in
    // sys.readSensors() und wird unten in jedem Durchlauf erreicht.
    sys.initialize();
    pinMode(21, INPUT);
    identity = digitalRead(21);

    PDS.track("Identity", &identity);
    PDS.log(identity ? "Start als Roboter 1" : "Start als Roboter 2");

    config.begin(3); // custom ConfigMenu
}

void loop()
{
    sys.readSensors();
    uint8_t buttons[5];
    sys.giveButtonStates(buttons);

    config.handleButton(buttons[2]); // cycle config

    if (sys.giveExpStartSwitch())
    {
        sys.enableVMOT();
        sys.enableVDRIB(config.dribbler());

        sys.moveDir(0,20,0);
    }
    else // Motor aus
    {
        // sys.disableVMOT();
        // sys.disableVDRIB();

        sys.setMotorData(MotorHL_ID, 0, false, false);
        sys.setMotorData(MotorVL_ID, 0, false, false);
        sys.setMotorData(MotorHR_ID, 0, false, false);
        sys.setMotorData(MotorVR_ID, 0, false, false);


        if (buttons[1] == fancy_LONG_PRESS)
            sys.calibBNO(); // Cam Calibration

        if (buttons[0] == fancy_DOUBLE_CLICK)
            sys.calibIR(); // ir Calibration

        if (buttons[0] == fancy_LONG_PRESS)
        {
            sys.resetLineCalibration(); // Boden neu messen (300 ms), Roboter dabei nicht auf eine Linie stellen
            PDS.event("Linie kalibrieren");
        }
    }

    if (millis() % 200 < 3)
        config.showLeds(true);
}
