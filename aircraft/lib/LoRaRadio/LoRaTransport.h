/**
 * @file LoRaTransport.h
 * @brief ITransport adapter around the existing LoRaRadio driver (aircraft).
 *
 *  This is a thin wrapper.  All real work stays in LoRaRadio.cpp.
 *  Adding this file is the only change needed to LoRaRadio from v1.
 */
#ifndef LORA_TRANSPORT_H
#define LORA_TRANSPORT_H

#include "ITransport.h"
#include "LoRaRadio.h"
#include "config.h"

class LoRaTransport final : public ITransport {
public:
    bool begin() override {
        bool ok = radio_.begin(LORA_FREQ_HZ);
        ready_  = ok;
        return ok;
    }

    void end() override {
        /* LoRa library has no explicit stop; put radio to sleep. */
        extern void LoRa_sleep();   /* declared below */
        lora_sleep_();
        ready_ = false;
    }

    bool            ready()  const override { return ready_; }
    TransportMedium medium() const override { return TransportMedium::LORA; }

    bool sendTelemetry(TelemetryPacket &p)   override { return radio_.sendTelemetry(p);   }
    bool tryReceiveCommand(CommandPacket &o) override { return radio_.tryReceiveCommand(o);}

    /* Ground-side methods — not used on aircraft but must be implemented. */
    bool sendCommand(CommandPacket &)               override { return false; }
    bool tryReceiveTelemetry(TelemetryPacket &)     override { return false; }

    int      lastRssi()  const override { return radio_.lastRssi();  }
    uint32_t rxCount()   const override { return radio_.rxCount();   }
    uint32_t crcErrors() const override { return radio_.crcErrors(); }

private:
    LoRaRadio radio_;
    bool      ready_ = false;

    static void lora_sleep_() {
#include <LoRa.h>
        LoRa.sleep();
    }
};

#endif /* LORA_TRANSPORT_H */
