/**
 * @file ITransport.h
 * @brief Abstract transport interface for the RC link.
 *
 *  Both the aircraft and ground station send/receive the same
 *  LoRaPacket structs regardless of the underlying medium.
 *  Concrete implementations: LoRaTransport, WiFiTransport.
 *
 *  Thread safety: implementations must be safe to call from a
 *  single task only.  The comm task owns all transport calls.
 */
#ifndef ITRANSPORT_H
#define ITRANSPORT_H

#include <stdint.h>
#include "LoRaPacket.h"

/* Which medium is currently active. */
enum class TransportMedium : uint8_t {
    LORA = 0,
    WIFI = 1,
};

class ITransport {
public:
    virtual ~ITransport() = default;

    /** One-time hardware init.  Returns true on success. */
    virtual bool begin() = 0;

    /** Release hardware so the other transport can take over.
     *  Must be callable even if begin() failed. */
    virtual void end() = 0;

    /** True after a successful begin() and before end(). */
    virtual bool ready() const = 0;

    /** Which medium this object represents. */
    virtual TransportMedium medium() const = 0;

    /* ── Aircraft side ──────────────────────────── */

    /**
     * Send a telemetry packet (aircraft → ground).
     * Fills header magic/version/type/seq and CRC before sending.
     * @return true if handed off to the hardware TX buffer.
     */
    virtual bool sendTelemetry(TelemetryPacket &pkt) = 0;

    /**
     * Poll for an incoming command packet (ground → aircraft).
     * Non-blocking.  Returns true and fills @p out on success.
     */
    virtual bool tryReceiveCommand(CommandPacket &out) = 0;

    /* ── Ground side ────────────────────────────── */

    /**
     * Send a command packet (ground → aircraft).
     * Fills header + CRC before sending.
     */
    virtual bool sendCommand(CommandPacket &pkt) = 0;

    /**
     * Poll for an incoming telemetry packet (aircraft → ground).
     * Non-blocking.  Returns true and fills @p out on success.
     */
    virtual bool tryReceiveTelemetry(TelemetryPacket &out) = 0;

    /* ── Stats (optional, return 0 if unsupported) ── */
    virtual int      lastRssi()  const { return 0; }
    virtual uint32_t rxCount()   const { return 0; }
    virtual uint32_t crcErrors() const { return 0; }
};

#endif /* ITRANSPORT_H */
