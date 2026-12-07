/* Receives the route packet from the ESP. See PROTOCOL.md for the byte layout. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <robot/path.h>
#include <timebase.h>
#include <uart/protocol.h>
#include <uart/uart.h>

_Static_assert(sizeof(float) == 4, "UART heading requires a 32-bit float");

// The ESP32 writes a whole packet in one burst, one byte about every 87 us at 115200 baud.
// If no byte arrives for this long after the sync marker, the packet was cut short. It is discarded
// and the receiver searches for the next sync marker. A packet that starts at least this long after the
// truncation is therefore never read as the rest of the truncated one.
// 20 ticks is 200 ms. With the 10 ms tick the actual limit is between 190 and 200 ms.
#define ROUTE_BYTE_TIMEOUT_CS 20U

static GoToCommand receivedPath[PATH_CAPACITY];
static const uint8_t routeSync[] = {0xA5, 0x5A, 0xC3, 0x3D};

// Waits for the sync marker with no timeout, since the robot idles here between routes.
static void
receiveRouteSync(void) {
    uint8_t matched = 0;
    while (matched < sizeof(routeSync)) {
        uint8_t byte = uart_receive();
        if (byte == routeSync[matched]) {
            matched++;
        } else {
            matched = byte == routeSync[0] ? 1 : 0;
        }
    }
}

// Returns false if no byte arrives within ROUTE_BYTE_TIMEOUT_CS.
static bool
receiveByte(uint8_t *value) {
    const uint16_t start_cs = read_time_cs();
    while (!uart_byte_available()) {
        if ((uint16_t) (read_time_cs() - start_cs) >= ROUTE_BYTE_TIMEOUT_CS)
            return false;
    }
    *value = uart_receive();
    return true;
}

// Little endian, like every multi-byte field in the packet.
static bool
receiveUint16(uint16_t *value) {
    uint8_t low, high;
    if (!receiveByte(&low) || !receiveByte(&high))
        return false;
    *value = (uint16_t) (low | ((uint16_t) high << 8));
    return true;
}

static bool
receiveFloat32(float *value) {
    uint32_t bits = 0;
    for (uint8_t byte = 0; byte < 4; byte++) {
        uint8_t part;
        if (!receiveByte(&part))
            return false;
        bits |= (uint32_t) part << (8 * byte);
    }
    memcpy(value, &bits, sizeof(*value));
    return true;
}

// Reads the count and commands that follow the sync marker. Returns false if the packet was cut short.
static bool
receiveRouteBody(void) {
    uint16_t num_coords;
    if (!receiveUint16(&num_coords))
        return false;

    setPath(NULL, 0);
    for (uint16_t i = 0; i < num_coords; i++) {
        float xCm, yCm;
        uint8_t eventType;
        if (!receiveFloat32(&xCm) || !receiveFloat32(&yCm) || !receiveByte(&eventType))
            return false;

        if (i < PATH_CAPACITY) {
            receivedPath[i].xCm = xCm;
            receivedPath[i].yCm = yCm;
            receivedPath[i].eventType = (EventType) eventType;
        }
    }

    // Consume oversized messages without making a partial path available.
    bool valid = num_coords <= PATH_CAPACITY;
    for (uint16_t i = 0; valid && i < num_coords; i++) {
        valid = isfinite(receivedPath[i].xCm) && isfinite(receivedPath[i].yCm) && receivedPath[i].eventType <= EVENT_RELEASE;
    }
    if (valid) {
        setPath(receivedPath, num_coords);
    }
    return true;
}

// Returns after one complete packet. The route is empty unless that packet was valid.
// A packet cut short is discarded and the search for a sync marker starts again.
void
receivePath(void) {
    while (1) {
        receiveRouteSync();
        if (receiveRouteBody())
            return;
        printf("Route packet truncated, discarded\n");
    }
}
