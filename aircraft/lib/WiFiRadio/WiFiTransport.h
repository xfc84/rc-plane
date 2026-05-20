/**
 * @file WiFiTransport.h
 * @brief WiFi/UDP ITransport — Aircraft side (Access Point).
 *
 *  The aircraft boots as a WiFi AP.  The ground station connects
 *  as a STA and sends UDP datagrams to WIFI_AP_IP:WIFI_CMD_PORT.
 *  Telemetry goes back to WIFI_GND_IP:WIFI_TEL_PORT.
 *
 *  Latency:  typically 1–5 ms vs LoRa's ~50 ms.
 *  Range:    ~100–200 m line-of-sight with stock ESP32 antenna.
 *            Upgrade to an external 2.4 GHz antenna for more.
 *
 *  No changes to LoRaPacket structs — the same bytes go over UDP.
 *  Header filling and CRC are handled here, identical to LoRaRadio.
 */
#ifndef WIFI_TRANSPORT_H
#define WIFI_TRANSPORT_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "ITransport.h"
#include "wifi_config.h"
#include <esp_wifi.h>

class WiFiTransport final : public ITransport {
public:
    WiFiTransport()
        : ready_(false), tx_seq_(0),
          rx_count_(0), crc_errors_(0) {}

    /* ── ITransport ── */

    bool begin() override {
        Serial.println(F("[wifi-ac] Starting AP..."));

        WiFi.mode(WIFI_AP);

        IPAddress apIP, gndIP, subnet;
        apIP.fromString(WIFI_AP_IP);
        gndIP.fromString(WIFI_GND_IP);
        subnet.fromString(WIFI_SUBNET);

        /* Static address config must come before softAP(). */
        WiFi.softAPConfig(apIP, apIP, subnet);

        if (!WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {
            Serial.println(F("[wifi-ac] softAP() failed"));
            return false;
        }

        Serial.printf("[wifi-ac] AP up  SSID=%s  IP=%s\n",
                      WIFI_SSID, WiFi.softAPIP().toString().c_str());

        /* Open UDP socket for incoming commands. */
        if (!udp_.begin(WIFI_CMD_PORT)) {
            Serial.println(F("[wifi-ac] UDP bind failed"));
            WiFi.softAPdisconnect(true);
            return false;
        }

        gndIP_ = gndIP;
        ready_ = true;
        return true;
    }

    void end() override {
        udp_.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        ready_ = false;
        Serial.println(F("[wifi-ac] WiFi stopped"));
    }

    bool            ready()  const override { return ready_; }
    TransportMedium medium() const override { return TransportMedium::WIFI; }

    /* ── Aircraft side ── */

    bool sendTelemetry(TelemetryPacket &pkt) override {
        if (!ready_) return false;
        /* Don't send until:
         *   1. at least one STA is associated (softAPgetStationNum > 0), AND
         *   2. we've received at least one valid command (rx_count_ > 0).
         * Condition 2 is the important one: ARP for 192.168.4.2 is only
         * populated once the ground's first UDP packet has arrived.
         * Sending before that causes the ERR_MEM / error-12 flood. */
        if (WiFi.softAPgetStationNum() == 0 || rx_count_ == 0) return false;
        pkt.hdr.magic   = LORA_MAGIC;
        pkt.hdr.version = LORA_PROTOCOL_VERSION;
        pkt.hdr.type    = PKT_TELEMETRY;
        pkt.hdr.seq     = tx_seq_++;
        lora_set_crc(&pkt, sizeof(pkt));

        udp_.beginPacket(gndIP_, WIFI_TEL_PORT);
        udp_.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
        return udp_.endPacket() == 1;
    }

    bool tryReceiveCommand(CommandPacket &out) override {
        if (!ready_) return false;
        int sz = udp_.parsePacket();
        if (sz <= 0) return false;
        if (sz != static_cast<int>(sizeof(CommandPacket))) {
            udp_.flush();
            return false;
        }
        udp_.read(reinterpret_cast<uint8_t*>(&out), sizeof(out));
        return validateCommand(out);
    }

    /* Ground-side stubs (unused on aircraft). */
    bool sendCommand(CommandPacket &)             override { return false; }
    bool tryReceiveTelemetry(TelemetryPacket &)   override { return false; }

    /* ── Stats ── */
    uint32_t rxCount()   const override { return rx_count_;   }
    uint32_t crcErrors() const override { return crc_errors_; }

    /** Approximate RSSI from the last associated station (-127 if none). */
    int lastRssi() const override {
        wifi_sta_list_t stalist;
        if (esp_wifi_ap_get_sta_list(&stalist) != ESP_OK) return -127;
        if (stalist.num == 0) return -127;
        return stalist.sta[0].rssi;
    }

private:
    WiFiUDP   udp_;
    IPAddress gndIP_;
    bool      ready_;
    uint8_t   tx_seq_;
    uint32_t  rx_count_;
    uint32_t  crc_errors_;

    bool validateCommand(CommandPacket &pkt) {
        if (pkt.hdr.magic   != LORA_MAGIC            ||
            pkt.hdr.version != LORA_PROTOCOL_VERSION  ||
            pkt.hdr.type    != PKT_COMMAND) {
            crc_errors_++;
            return false;
        }
        if (!lora_check_crc(&pkt, sizeof(pkt))) {
            crc_errors_++;
            return false;
        }
        rx_count_++;
        return true;
    }
};

#endif /* WIFI_TRANSPORT_H */
