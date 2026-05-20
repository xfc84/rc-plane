#include "LoRaRadio.h"
#include "config.h"
#include "pins.h"
#include <SPI.h>
#include <LoRa.h>

LoRaRadio::LoRaRadio()
: initialised_(false), tx_seq_(0), last_rssi_(-127),
  rx_count_(0), crc_errors_(0) {}

bool LoRaRadio::begin(long frequencyHz) {
    SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_SS);
    LoRa.setPins(PIN_LORA_SS, PIN_LORA_RST, PIN_LORA_DIO0);

    if (!LoRa.begin(frequencyHz)) return false;

    LoRa.setSpreadingFactor(LORA_SPREADING);
    LoRa.setSignalBandwidth(LORA_BANDWIDTH);
    LoRa.setCodingRate4(LORA_CODING_RATE);
    LoRa.setSyncWord(LORA_SYNC_WORD);
    LoRa.setTxPower(LORA_TX_POWER_DBM);
    LoRa.enableCrc();

    initialised_ = true;
    return true;
}

bool LoRaRadio::sendCommand(CommandPacket &pkt) {
    if (!initialised_) return false;
    pkt.hdr.magic   = LORA_MAGIC;
    pkt.hdr.version = LORA_PROTOCOL_VERSION;
    pkt.hdr.type    = PKT_COMMAND;
    pkt.hdr.seq     = tx_seq_++;
    lora_set_crc(&pkt, sizeof(pkt));

    LoRa.beginPacket();
    LoRa.write((const uint8_t*)&pkt, sizeof(pkt));
    LoRa.endPacket(true);   /* async TX */
    return true;
}

bool LoRaRadio::tryReceiveTelemetry(TelemetryPacket &out) {
    if (!initialised_) return false;

    int sz = LoRa.parsePacket();
    if (sz <= 0) return false;
    if (sz != (int)sizeof(TelemetryPacket)) {
        while (LoRa.available()) LoRa.read();
        return false;
    }

    uint8_t *p = (uint8_t*)&out;
    for (int i = 0; i < sz; i++) p[i] = (uint8_t)LoRa.read();

    if (out.hdr.magic != LORA_MAGIC || out.hdr.version != LORA_PROTOCOL_VERSION) {
        crc_errors_++;
        return false;
    }
    if (!lora_check_crc(&out, sizeof(out))) {
        crc_errors_++;
        return false;
    }
    if (out.hdr.type != PKT_TELEMETRY) return false;

    last_rssi_ = LoRa.packetRssi();
    rx_count_++;
    return true;
}
