/* ESP link route packet receiver. */
#ifndef PROTOCOL_H
#define PROTOCOL_H

// Blocks until a complete route packet arrives, then stores it as the active route if it is valid.
// A packet that stops arriving partway is discarded after ROUTE_BYTE_TIMEOUT_CS without a byte.
void receivePath(void);

#endif
