#pragma once
// SIM-Mock von lib/systemlib/systemlib.h (nur die von den Taktiken benutzte API)
#include <Arduino.h>
#include "enum.h"
#include "params.h"
#include <Utils.h>

struct MotorData { uint8_t ID; float Speed; bool Dir; bool Enable; bool Break; uint16_t Current; float Speed_real; bool Dir_real; float Speed_diff; bool is_running; };
struct PositionData { float X; float Y; float Certainty; bool XValid; bool YValid; bool AtGoal; };
struct ArrayPoint { uint16_t X; uint16_t Y; int16_t Andrehwinkel; uint8_t SpeedPattern; uint8_t MaxSpeed; uint8_t MinSpeed; uint16_t HoldMs; uint8_t PassCm; };
enum ArrayState : uint8_t { ArrayIdle = 0, ArrayRunning, ArrayPaused, ArrayFinished };
enum fancyBTNStatusCode { NOT_PRESSED = 0, NEW_PRESSED = 1, PRESSED = 2, NEW_RELEASED = 3, fancy_CLICKED = 4, fancy_DOUBLE_CLICK = 5, fancy_LONG_PRESS = 6 };

class systemlib
{
public:
    PositionData Position{};
    MotorData MoDataVL{}, MoDataVR{}, MoDataHL{}, MoDataHR{}, MoDataDR{};
    uint16_t line_array[48] = {0};
    bool line_bool_array[48] = {false};
    float BNO_OrbitDir = 0, _OrbitHeading = 0, PID_Out = 0;
    float IR_rawAngle = 0, IR_rawDistance = 0, IR_Distance = 0, IR_Angle = 0;
    float feld_x = POS_FIELD_X_CM, feld_y = POS_FIELD_Y_CM;
    bool startFlag = true, startSwitchFlag = true;
    bool SWI[5] = {false};
    uint8_t btn[5] = {0};

    void initialize();
    void readSensors();
    void enableLIGHTBARRIER(bool = true) {}
    void enableVMOT(bool = true) {}
    void enableVDRIB(bool = true) {}
    void disableVMOT() {}
    void disableVDRIB() {}
    void calibIR() {}
    void calibBNO() {}
    void setSensorProbes(bool) {}
    void resetHeadingController() {}

    void moveToPoint(uint16_t X, uint16_t Y, uint8_t Speed, int16_t Andrehwinkel);
    void moveToPoint(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel);
    void resetMoveProfile(void);
    bool giveMoveArrived(void) const;
    float giveMoveProgress(void) const;
    bool setPointArray(const ArrayPoint *points, uint8_t count, bool loop = false);
    bool addPointToArray(uint16_t X, uint16_t Y, int16_t Andrehwinkel, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, uint16_t HoldMs = 0);
    bool addPointToArray(const ArrayPoint &point);
    void resetArray(void);
    void startArray(bool restart = false);
    void pauseArray(void);
    void resumeArray(void);
    void updateArray(void);
    ArrayState giveArrayState(void) const;
    uint8_t giveArrayIndex(void) const;
    uint8_t giveArrayCount(void) const;
    void setPathObstacles(int16_t ballX, int16_t ballY, int16_t robotX, int16_t robotY);
    void moveToPointAvoid(uint16_t X, uint16_t Y, uint8_t SpeedPattern, uint8_t MaxSpeed, uint8_t MinSpeed, int16_t Andrehwinkel);
    void resetPathPlan(void);
    bool givePathFound(void) const;
    uint8_t givePathWaypoints(void) const;
    uint32_t givePathTimeUs(void) const;
    void moveDir(int16_t Dir, uint8_t Speed, float Andrehwinkel);
    void setMotorData(uint8_t ID, int8_t Speed, bool Enable, bool Break);
    void setOmniWheelVek(float vx, float vy, float omega);
    void setOmniWheelDir(float directionDeg, uint8_t speedPercent, float omega);

    float giveOrbitDir() { return BNO_OrbitDir; }
    float giveBallAngle() const { return IR_Angle; }
    float giveBallDistance() const { return IR_Distance; }
    float giveRawBallAngle() const { return IR_rawAngle; }
    float giveRawBallDistance() const { return IR_rawDistance; }
    float giveHeadingController() { return PID_Out; }
    void setHeading(float h) { _OrbitHeading = h; }
    bool giveStart() { return startFlag; }
    bool giveExpStartSwitch() const { return startSwitchFlag; }
    bool rcjFlag = false, rcjPresentFlag = false, rcjDisableFlag = false;
    bool giveRCJ() const { return rcjFlag; }
    bool giveRCJpresent() const { return rcjPresentFlag; }
    bool giveRCJDisable() const { return rcjDisableFlag; }
    // Linie wie lib/LineDetector: Winkel +-180, 0 = vorne, im Uhrzeigersinn, zeigt zur Linie
    int16_t LineWinkel = 0;
    float LineDepth = 0;
    bool LinePresent = false;
    int16_t giveLineAngle() { return LineWinkel; }
    float giveLineDepth() const { return LineDepth; }
    bool giveLinePresent() { return LinePresent; }
    void resetLineCalibration(bool = true) {}
    bool giveExpSwitch(uint8_t n) const { return SWI[n]; }
    void giveButtonStates(uint8_t (&b)[5]) const { for (int i = 0; i < 5; i++) b[i] = btn[i]; }
    uint16_t giveCycleTime_us() const { return 1000; }
};
