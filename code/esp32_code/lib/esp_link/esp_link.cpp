#include <esp_link.h>

esp_link *esp_link::instance = nullptr;

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void esp_link::begin() {
    instance = this;

    pinMode(LINK_LED_PIN, OUTPUT);
    setLed(false);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    // Kanal auf beiden Boards identisch erzwingen
    esp_wifi_set_channel(LINK_CHANNEL, WIFI_SECOND_CHAN_NONE);

    //Serial.print("Meine MAC: ");
    // KEINE serielle Ausgabe: der XIAO ESP32-S3 startet sonst erst mit offenem seriellen Monitor.
    //Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        //Serial.println("ESP-NOW Init fehlgeschlagen");
        return;
    }

    // Broadcast-Peer fuer die Suche
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = 0;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        //Serial.println("Broadcast-Peer konnte nicht hinzugefuegt werden");
        return;
    }

    esp_now_register_recv_cb(esp_link::recvCallback);
    esp_now_register_send_cb([](const uint8_t *mac, esp_now_send_status_t status) {
        //Serial.printf("TX-Status: %s\n", status == ESP_NOW_SEND_SUCCESS ? "ok" : "FEHLER");
    });

    //Serial.println("ESP-NOW bereit");
}

void esp_link::update() {
    // 1) Empfangenes Paket verarbeiten
    if (rxPending) {
        uint8_t mac[6];
        LinkPacket p;
        portENTER_CRITICAL(&rxMux);
        memcpy(mac, rxMac, 6);
        memcpy(&p, &rxPacket, sizeof(p));
        rxPending = false;
        portEXIT_CRITICAL(&rxMux);
        handlePacket(mac, p);
    }

    // 2) Timeout pruefen
    if (Connected && last_rx > LINK_TIMEOUT_MS) {
        //Serial.println("Verbindung verloren, suche neu...");
        disconnect();
    }
    lastConnectionMs = (last_rx > 65535) ? 65535 : (uint16_t)last_rx;

    // 3) Suchen oder Daten senden
    if (!Connected) {
        if (last_hello > LINK_HELLO_INTERVAL_MS) {
            last_hello = 0;
            sendPacket(BROADCAST_MAC, MSG_HELLO);
        }
    } else {
        if (last_send > LINK_SEND_INTERVAL_MS) {
            last_send = 0;
            send();
        }
    }

    // LED: an = verbunden, blinkend = suche
    updateLed();
}

void esp_link::send() {
    if (!Connected || !havePeer) return;
    sendPacket(peerMac, MSG_DATA);
}

void esp_link::sendPacket(const uint8_t *dest, uint8_t type) {
    LinkPacket p;
    p.magic     = LINK_MAGIC;
    p.type      = type;
    p.x         = x;
    p.y         = y;
    p.ball_x    = Ball_x;
    p.ball_y    = Ball_y;
    p.hasBall   = hasBall ? 1 : 0;
    p.battery   = Battery;
    p.ballPath  = BallPath;
    p.strategie = Strategie;

    esp_err_t r = esp_now_send(dest, (uint8_t *)&p, sizeof(p));
    //if (r != ESP_OK) Serial.printf("esp_now_send Fehler: %d\n", r);
}

void esp_link::handlePacket(const uint8_t *mac, const LinkPacket &p) {
    bool samePeer = havePeer && memcmp(mac, peerMac, 6) == 0;

    // Bei bestehender Verbindung nur den eigenen Partner akzeptieren
    if (Connected && !samePeer) return;

    if (!samePeer) {
        if (!addPeer(mac)) return;
        memcpy(peerMac, mac, 6);
        havePeer = true;
    }

    last_rx = 0;

    if (!Connected) {
        Connected = true;
        last_send = LINK_SEND_INTERVAL_MS + 1;  // sofort senden
        //Serial.printf("[%s] Verbunden mit %02X:%02X:%02X:%02X:%02X:%02X\n",
                      //DEVICE_NAME, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }

    switch (p.type) {
        case MSG_HELLO:
            // Gegenseite sucht noch -> direkt bestaetigen
            sendPacket(peerMac, MSG_ACK);
            break;
        case MSG_ACK:
            break;
        case MSG_DATA:
            x2         = p.x;
            y2         = p.y;
            Ball_x2    = p.ball_x;
            Ball_y2    = p.ball_y;
            Battery2   = p.battery;
            BallPath2  = p.ballPath;
            hasBall2   = p.hasBall != 0;
            Strategie2 = p.strategie;
            break;
    }
}

bool esp_link::addPeer(const uint8_t *mac) {
    if (esp_now_is_peer_exist(mac)) return true;

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        //Serial.println("Failed to add peer");
        return false;
    }
    return true;
}

void esp_link::disconnect() {
    if (havePeer) esp_now_del_peer(peerMac);
    havePeer = false;
    Connected = false;
    // Partnerdaten verwerfen, damit der Teensy keine veralteten Werte nutzt
    x2 = y2 = Ball_x2 = Ball_y2 = BallPath2 = -1;
    Battery2 = 0;
    hasBall2 = false;
    Strategie2 = 0;
    last_hello = LINK_HELLO_INTERVAL_MS + 1;  // sofort wieder suchen
}

// Statischer Callback (WLAN-Task): nur Paket puffern
void esp_link::recvCallback(const uint8_t *mac, const uint8_t *data, int len) {
    //Serial.printf("RX: %d Byte\n", len);   // nur zum Debuggen

    if (!instance) return;
    if (len != sizeof(LinkPacket)) return;

    LinkPacket p;
    memcpy(&p, data, sizeof(p));
    if (p.magic != LINK_MAGIC) return;

    portENTER_CRITICAL(&instance->rxMux);
    memcpy(instance->rxMac, mac, 6);
    memcpy(&instance->rxPacket, &p, sizeof(p));
    instance->rxPending = true;
    portEXIT_CRITICAL(&instance->rxMux);
}

void esp_link::setLed(bool on) {
    ledState = on;
    #if LINK_LED_ACTIVE_LOW
        digitalWrite(LINK_LED_PIN, on ? LOW : HIGH);
    #else
        digitalWrite(LINK_LED_PIN, on ? HIGH : LOW);
    #endif
}

void esp_link::updateLed() {
    if (Connected) {
        if (!ledState) setLed(true);          // Dauerlicht
    } else if (last_led > LINK_LED_BLINK_MS) {
        last_led = 0;
        setLed(!ledState);                    // blinken
    }
}