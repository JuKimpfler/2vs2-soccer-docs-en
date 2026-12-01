#include <Arduino.h>
#include "comProtokoll.h"
#include "systemlib.h"

systemlib sys;
elapsedMillis debug;
elapsedMillis drive_tim;
elapsedMicros debug2;

void setup() {
    Serial.begin(250000);
    sys.initialize();
}

void loop() {

    if(sys.giveExpSwitch(0)==true){
        sys.Energy_reset=true;
    }
    
    sys.readSensors();
    sys.enableVMOT();
    
    if(drive_tim>0 && drive_tim<500){
        sys.moveDir(0,100,0);
    }
    else if (drive_tim>500){
        sys.moveDir(180,100,0);
        drive_tim = 0;
    }

    if(debug > 1000){
        Serial.print("Energy: ");
        Serial.println(sys.Energy);
        Serial.print("Energy_Time: ");
        Serial.println(sys.Energy_reset_t);
        debug  = 0;
    }
}