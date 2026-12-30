#include <Arduino.h>
#include <SPI.h>

struct DecoderAddress {
    bool A2; // true = H, false = L
    bool A1;
    bool A0;
};

class ADC108S102 {
    private:
        SPIClass *_spi;
        uint8_t csPin;
        uint8_t csPort;
        uint8_t csPinBin1;
        uint8_t csPinBin2;
        uint8_t csPinBin3;
        bool useBinExp = false;
        int16_t lastValue[8]; // Store the last read value for each channel
        uint16_t comandlist[8] = {2048,4096,6144,8192,10240,12288,14336,16384};
        DecoderAddress getAddressForLowPin(uint8_t pin);
    public:
        ADC108S102(SPIClass *spi_port, uint8_t chipSelectPin, bool useBinExpander = false) : _spi(spi_port), csPin(chipSelectPin), useBinExp(useBinExpander) {}
        ADC108S102(SPIClass *spi_port, uint8_t chipSelectPinBin1, uint8_t chipSelectPinBin2, uint8_t chipSelectPinBin3,uint8_t chipSelectPort, bool useBinExpander = true) : _spi(spi_port), csPort(chipSelectPort), csPinBin1(chipSelectPinBin1), csPinBin2(chipSelectPinBin2), csPinBin3(chipSelectPinBin3), useBinExp(useBinExpander) {}
        void init();
        // Chip abwaehlen: CS HIGH bzw. Decoder auf Adresse 7 (kein Chip). Den Decoder kann nur ein
        // Objekt parken, das ihn auch benutzt (Linien-ADC) -- der Motor-ADC kennt dessen Pins nicht.
        void deselect();
        void read(uint16_t (&values)[8]);
        int16_t read(uint8_t channel,bool MOT_ADC = false,bool ADC_Mode = false); // Mot_ADC -> Enable if Motor ADC is used / ADC_Mode -> I = false - RPM = true
        int16_t getLastValue(uint8_t channel) const { return lastValue[channel]; }
        // Alle 8 Kanaele in korrekter Reihenfolge 0..7 lesen (CS je 16-Bit-Frame neu). Der ADC ist
        // gepipelinet: das Ergebnis von Frame k gehoert zu dem Kanal, der mit Frame k-1 gewaehlt
        // wurde (comandlist[k-1] waehlt Kanal k). Nur in dieser Reihenfolge stimmt die Zuordnung.
        // raw_mV[k] = Kanal k in mV (0..3300), unskaliert.
        void readBurst(int16_t (&raw_mV)[8]);
        static int16_t scaleMotorRpm(int16_t raw_mV);
        static int16_t scaleMotorCur(int16_t raw_mV);
};