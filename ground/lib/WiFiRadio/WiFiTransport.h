/**
 * @file WiFiTransport.h
 * @brief WiFi/UDP ITransport — Ground station side (Station).
 *
 *  Connects to the aircraft's AP (WIFI_SSID / WIFI_PASSWORD).
 *  Requests a static IP of WIFI_GND_IP so the aircraft always
 *  knows where to send telemetry without DHCP guesswork.
 *
 *  Commands go to WIFI_AP_IP:WIFI_CMD_PORT (aircraft).
 *  Telemetry arrives on WIFI_TEL_PORT (we listen here).
 */
#ifndef WIFI_TRANSPORT_H
#define WIFI_TRANSPORT_H

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "ITransport.h"
#include "wifi_config.h"

class WiFiTransport final : public ITransport {
public:
    WiFiTransport()
        : ready_(false), tx_seq_(0),
          rx_count_(0), crc_errors_(0),
          last_rssi_(-127), last_reconnect_ms_(0) {}

    /* ── ITransport ── */

    bool begin() override {
        Serial.println(F("[wifi-gnd] Starting WiFi — will keep searching for aircraft..."));

        IPAddress gndIP, apIP, subnet, gw;
        gndIP.fromString(WIFI_GND_IP);
        apIP.fromString(WIFI_AP_IP);
        subnet.fromString(WIFI_SUBNET);
        gw = apIP;   /* gateway = aircraft */

        apIP_ = apIP;   /* store so ensureReady() can use it on any later connect */

        WiFi.mode(WIFI_STA);
        /* Request static IP so aircraft always knows our address. */
        WiFi.config(gndIP, gw, subnet);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

        /* Give it a quick first shot — but don't give up if it misses. */
        uint32_t deadline = millis() + WIFI_CONNECT_TIMEOUT_MS;
        while (WiFi.status() != WL_CONNECTED && millis() < deadline) {
            delay(200);
            Serial.print('.');
        }
        Serial.println();

        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("[wifi-gnd] Connected  IP=%s  RSSI=%d dBm\n",
                          WiFi.localIP().toString().c_str(),
                          WiFi.RSSI());

            if (!udp_.begin(WIFI_TEL_PORT)) {
                Serial.println(F("[wifi-gnd] UDP bind failed"));
                /* WiFi stays up — ensureReady() will rebind on next call */
                return true;
            }
            ready_ = true;
        } else {
            /* Aircraft not on air yet — WiFi stays in STA mode.
               ensureReady() will retry every WIFI_RECONNECT_INTERVAL_MS. */
            Serial.println(F("[wifi-gnd] Aircraft not found — retrying in background..."));
        }

        return true;   /* hardware set up OK; connection will follow when aircraft is up */
    }

    void end() override {
        udp_.stop();
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        ready_ = false;
        Serial.println(F("[wifi-gnd] WiFi stopped"));
    }

    bool            ready()  const override { return ready_; }
    TransportMedium medium() const override { return TransportMedium::WIFI; }

    /* ── Ground side ── */

    bool sendCommand(CommandPacket &pkt) override {
        if (!ensureReady()) return false;
        pkt.hdr.magic   = LORA_MAGIC;
        pkt.hdr.version = LORA_PROTOCOL_VERSION;
        pkt.hdr.type    = PKT_COMMAND;
        pkt.hdr.seq     = tx_seq_++;
        lora_set_crc(&pkt, sizeof(pkt));

        udp_.beginPacket(apIP_, WIFI_CMD_PORT);
        udp_.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(pkt));
        return udp_.endPacket() == 1;
    }

    bool tryReceiveTelemetry(TelemetryPacket &out) override {
        if (!ensureReady()) return false;
        int sz = udp_.parsePacket();
        if (sz <= 0) return false;
        if (sz != static_cast<int>(sizeof(TelemetryPacket))) {
            udp_.flush();
            return false;
        }
        udp_.read(reinterpret_cast<uint8_t*>(&out), sizeof(out));

        /* Update RSSI from underlying WiFi connection. */
        last_rssi_ = WiFi.RSSI();

        return validateTelemetry(out);
    }

    /* Aircraft-side stubs (unused on ground). */
    bool sendTelemetry(TelemetryPacket &)         override { return false; }
    bool tryReceiveCommand(CommandPacket &)        override { return false; }

    /* ── Stats ── */
    int      lastRssi()  const override { return last_rssi_;  }
    uint32_t rxCount()   const override { return rx_count_;   }
    uint32_t crcErrors() const override { return crc_errors_; }

private:
    WiFiUDP   udp_;
    IPAddress apIP_;
    bool      ready_;
    uint8_t   tx_seq_;
    uint32_t  rx_count_;
    uint32_t  crc_errors_;
    int       last_rssi_;
    uint32_t  last_reconnect_ms_;

    /**
     * Called before every send/receive.
     * Returns true if WiFi is up and the UDP socket is bound.
     * Silently triggers a reconnect attempt every WIFI_RECONNECT_INTERVAL_MS
     * when the link is down — no blocking, no manual intervention needed.
     */
    bool ensureReady() {
        if (WiFi.status() == WL_CONNECTED) {
            if (!ready_) {
                /* Just (re)connected — rebind the telemetry UDP socket. */
                udp_.stop();
                ready_ = udp_.begin(WIFI_TEL_PORT);
                if (ready_) Serial.println(F("[wifi-gnd] Link up"));
            }
            return ready_;
        }

        /* Not connected. */
        if (ready_) {
            ready_ = false;
            Serial.println(F("[wifi-gnd] Link lost — retrying..."));
        }
        uint32_t now = millis();
        if (now - last_reconnect_ms_ >= WIFI_RECONNECT_INTERVAL_MS) {
            last_reconnect_ms_ = now;
            Serial.println(F("[wifi-gnd] Searching for aircraft..."));
            /* Full reset before each attempt.
               Calling WiFi.begin() alone after a drop often leaves the
               ESP32 WiFi state machine stuck in WL_DISCONNECTED.
               disconnect(false) + mode() + config() + begin() is the
               reliable sequence for reconnection. */
            WiFi.disconnect(false);
            WiFi.mode(WIFI_STA);
            IPAddress gndIP, subnet;
            gndIP.fromString(WIFI_GND_IP);
            subnet.fromString(WIFI_SUBNET);
            WiFi.config(gndIP, apIP_, subnet);
            WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        }
        return false;
    }

    bool validateTelemetry(TelemetryPacket &pkt) {
        if (pkt.hdr.magic   != LORA_MAGIC            ||
            pkt.hdr.version != LORA_PROTOCOL_VERSION  ||
            pkt.hdr.type    != PKT_TELEMETRY) {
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
