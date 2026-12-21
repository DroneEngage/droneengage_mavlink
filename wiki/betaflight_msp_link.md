# Betaflight MSP link (MV-0072)

This document describes the standard MSP v1 link in the Betaflight module.

## Purpose

The module keeps two independent connections to the flight controller:

1. MAVLink uses `fcb_connection_uri`.
2. MSP uses `betaflight_msp`.

The MSP connection does not replace the MAVLink connection.
It gives the adapter a standard MSP path for identity, status and later
Betaflight-specific control work.

## Supported endpoints

The link supports serial and TCP.

Serial is the hardware path.
The stock SPEEDYBEEF405V4 contract uses UART4 for MSP at 115200 baud.
Set `serial_port` to the companion-computer device that connects to UART4.
Set `baudrate` to the same rate as the Betaflight MSP port.

TCP is the network and test path.
Set `ip` and `tcp_port` to the MSP TCP endpoint.

Example:

```json
"betaflight_msp": {
  "enabled": true,
  "type": "serial",
  "serial_port": "/dev/ttyUSB1",
  "baudrate": 115200,
  "connect_timeout_ms": 200,
  "reconnect_ms": 500,
  "identity_poll_ms": 1000,
  "status_poll_ms": 100,
  "request_timeout_ms": 200,
  "control_deadline_ms": 20
}
```

For TCP, use this form:

```json
"betaflight_msp": {
  "enabled": true,
  "type": "tcp",
  "ip": "127.0.0.1",
  "tcp_port": 5761
}
```

Missing time fields use the defaults in `fcb_betaflight_msp_link.hpp`.

## Protocol use

The link uses MSP v1 frames.
It permits only these commands in this task:

| Command | Use |
|---|---|
| MSP_API_VERSION (1) | identity poll |
| MSP_FC_VARIANT (2) | identity poll |
| MSP_FC_VERSION (3) | identity poll |
| MSP_STATUS (101) | status poll |
| MSP_SET_RAW_RC (200) | bounded RC control write path |

The link does not use private sensor-injection MSP2 commands.
It does not use truth data, UDP pilot data or fault ports.

## Runtime behaviour

A worker thread owns the connection.
The same worker does these steps:

1. Open the serial or TCP endpoint.
2. Poll identity and status.
3. Read bytes in bounded chunks.
4. Parse fragmented and joined frames with one MSP parser.
5. Discard corrupt frames and continue at the next candidate frame.
6. Expire stale status data.
7. Close the endpoint after a read or write failure.
8. Clear identity and status state after disconnect.
9. Connect again after `reconnect_ms`.

`MSP_SET_RAW_RC` writes use `control_deadline_ms` as the write deadline.
The parser and poll path are transport-independent.
Therefore the same MSP bytes give the same result on serial and TCP.

## Tests

`src/test/test_betaflight_msp.cpp` uses two local fixtures:

- a pseudo-terminal serial responder;
- a loopback TCP responder.

The test covers these cases:

- complete, fragmented, joined, short and corrupt frames;
- bounded input with noise;
- identity and status decode on both transports;
- timeout, state clear and reconnect;
- control writes during silent polling;
- the forbidden-interface source scan.
