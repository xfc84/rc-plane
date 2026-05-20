#ifndef LORA_RADIO_H
#define LORA_RADIO_H

#include <Arduino.h>
#include "LoRaPacket.h"

class LoRaRadio {
public:
    LoRaRadio();
    bool begin(long frequencyHz);

    /** Send a command packet. Fills header + CRC for you. */
    bool sendCommand(CommandPacket &pkt);

    /** Poll for incoming telemetry. */
    bool tryReceiveTelemetry(TelemetryPacket &out);

    int      lastRssi()  const { return last_rssi_; }
    uint32_t rxCount()   const { return rx_count_; }
    uint32_t crcErrors() const { return crc_errors_; }

private:
    bool initialised_;
    uint8_t tx_seq_;
    int last_rssi_;
    uint32_t rx_count_, crc_errors_;
};

#endif
