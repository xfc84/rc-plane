/**
 * @file LoRaTransport.h
 * @brief ITransport adapter around the existing LoRaRadio driver (ground).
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
#include <LoRa.h>
        LoRa.sleep();
        ready_ = false;
    }

    bool            ready()  const override { return ready_; }
    TransportMedium medium() const override { return TransportMedium::LORA; }

    /* Ground-side methods. */
    bool sendCommand(CommandPacket &p)             override { return radio_.sendCommand(p);          }
    bool tryReceiveTelemetry(TelemetryPacket &o)   override { return radio_.tryReceiveTelemetry(o);  }

    /* Aircraft-side — unused on ground. */
    bool sendTelemetry(TelemetryPacket &)          override { return false; }
    bool tryReceiveCommand(CommandPacket &)        override { return false; }

    int      lastRssi()  const override { return radio_.lastRssi();  }
    uint32_t rxCount()   const override { return radio_.rxCount();   }
    uint32_t crcErrors() const override { return radio_.crcErrors(); }

private:
    LoRaRadio radio_;
    bool      ready_ = false;
};

#endif /* LORA_TRANSPORT_H */
