#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "types.h"
#include "LoRaPacket.h"

class Telemetry {
public:
    static TelemetryPacket build(const FlightState &s, int rssi);
};

#endif
