#include <Arduino.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_now.h>

#define DEVICE 1

// MAC1: 0xDE 0xAD 0xBE 0xEF 0xCA 0xFE
// MAC2: 0xDE 0xAD 0xBE 0xEF 0xFE 0xED

#if DEVICE == 1
uint8_t baseMac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
uint8_t rcvrMac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
#else
uint8_t baseMac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED};
uint8_t rcvrMac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
#endif

struct robotData_t
{
    uint8_t x;
    uint8_t y;
    uint8_t certainty;
    uint8_t dXBall;
    uint8_t dYBall;
    uint8_t flags; // Bit 0: Ball visible, Bit 1: Robot has Ball, Bit 2: Role (0=Goalie)
};

struct commandData_t
{
    uint8_t command;
    uint8_t param1;
    uint8_t param2;
};

robotData_t recievedData;
robotData_t sendData;
commandData_t commandData;

uint8_t lineBuffer[8];
uint8_t bufferIndex = 0;
uint16_t consecutiveFailures = 0;

void handleData(robotData_t data)
{
    Serial1.write(0xAA);
    Serial1.write(data.x);
    Serial1.write(data.y);
    Serial1.write(data.certainty);
    Serial1.write(data.dXBall);
    Serial1.write(data.dYBall);
    Serial1.write(data.flags);
    Serial1.write(0xEE);
    Serial1.write(0xFF);
}
void handleCommand(commandData_t cmd)
{
    // Handle commands based on cmd.command, cmd.param1, cmd.param2
    // For example:
    switch (cmd.command)
    {
    case 0x01: // Example command
        Serial.print("Received command 0x01 with params: ");
        Serial.print(cmd.param1);
        Serial.print(", ");
        Serial.println(cmd.param2);
        break;
    default:
        Serial.print("Unknown command: ");
        Serial.println(cmd.command);
        break;
    }
}

void OnDataRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    if (len == sizeof(robotData_t))
    {
        memcpy(&recievedData, data, sizeof(robotData_t));
        handleData(recievedData);
    }
    else if (len == sizeof(commandData_t))
    {
        memcpy(&commandData, data, sizeof(commandData_t));
        handleCommand(commandData);
    }
}

void onDataSent(const uint8_t *mac, esp_now_send_status_t status)
{
    if (status == ESP_NOW_SEND_SUCCESS)
        consecutiveFailures = 0;
    else
        consecutiveFailures++;
}

void SetupWIFI()
{
    esp_base_mac_addr_set(baseMac);
    WiFi.mode(WIFI_STA); // WLAN-Modus nötig, aber keine Verbindung
    WiFi.disconnect();

    esp_now_init();

    esp_now_peer_info_t peerInfo = {};

    memcpy(peerInfo.peer_addr, rcvrMac, 6);
    peerInfo.channel = 0; // 0 = aktueller Kanal übernehmen
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);

    esp_now_register_recv_cb(OnDataRecv);
    esp_now_register_send_cb(onDataSent);
}



void handleLine()
{
    if (lineBuffer[0] == 0xAA && lineBuffer[7] == 0xEE)
    {
        sendData.x = lineBuffer[1];
        sendData.y = lineBuffer[2];
        sendData.certainty = lineBuffer[3];
        sendData.dXBall = lineBuffer[4];
        sendData.dYBall = lineBuffer[5];
        sendData.flags = lineBuffer[6];
        esp_now_send(rcvrMac, (uint8_t *)&sendData, sizeof(robotData_t));
    }
    if (lineBuffer[0] == 0xBB && lineBuffer[4] == 0xEE)
    {
        // Command received, handle accordingly
        commandData.command = lineBuffer[1];
        commandData.param1 = lineBuffer[2];
        commandData.param2 = lineBuffer[3];
        handleCommand(commandData);
    }
}

void handleBridge()
{
    while (Serial1.available())
    {
        uint8_t c = Serial1.read();

        if (c == 0xFF)
        {
            handleLine();
            bufferIndex = 0;
            memset(lineBuffer, 0, sizeof(lineBuffer));
        }
        else
        {
            if (bufferIndex < sizeof(lineBuffer))
                lineBuffer[bufferIndex++] = c;
            else
                bufferIndex = 0, memset(lineBuffer, 0, sizeof(lineBuffer));
        }
    }
}

void setup()
{
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, D7, D6);

    SetupWIFI();
}

void loop()
{
    handleBridge();
}