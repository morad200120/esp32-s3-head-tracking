#pragma once
// link.hpp — the PC link: binary frames on UART0 (USB-UART bridge, 115200 8N1).
// Replaces the old ASCII REPL (console.cpp): the PC and the ESP now exchange
// CRC-checked frames with sequence numbers, ACKs and a 10 Hz STATUS heartbeat.

class HeadTracker;

// Starts the RX/TX task. The tracker stays owned by the caller.
void link_start(HeadTracker &tracker);
