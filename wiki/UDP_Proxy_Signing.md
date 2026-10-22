# UDP Proxy MAVLink 2 Signing (MV-0018)

`de_mavlink` can enforce MAVLink 2 packet signing on the UDP proxy channel —
the link an external GCS (Mission Planner / QGroundControl / pymavlink script)
uses through either the built-in server proxy or the standalone
`droneengage_udp_proxy` relay.

When enabled, **only MAVLink 2 frames carrying a valid signature** may cross
the proxy in either direction. Unsigned MAVLink 2 frames, MAVLink 1 frames,
wrong-key frames, and replays are dropped before reaching the flight
controller, and FC telemetry is re-signed so the GCS accepts it.

## Configuration (`de_mavlink.config.module.json`)

```json
"udp_proxy_require_signing": true,
"udp_proxy_signing_key": "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff"
```

- `udp_proxy_require_signing` (bool, default `false`) — when `false`
  behaviour is identical to before: no signing, no filtering.
- `udp_proxy_signing_key` — the shared 32-byte secret as **64 hex chars**.

If `udp_proxy_require_signing` is `true` but the key is missing or invalid,
the module logs an error and **fails closed**: every inbound proxy frame is
dropped.

## The shared key

All MAVLink 2 signing tools derive the same 32-byte key by SHA-256 hashing a
passphrase. Set `udp_proxy_signing_key` to the hex of that hash:

```bash
echo -n "my-secret-passphrase" | sha256sum
```

Then use `my-secret-passphrase` (or the raw key, where supported) on the GCS
side.

## GCS setup

### Mission Planner

SETUP → Advanced → **Mavlink Signing** → `ADD` a key (the passphrase is
SHA-256 hashed to the same 32-byte key). Connect to the UDP proxy endpoint
with that key active. Non-signed links stop responding once the unit
requires signatures — verify with “Stats…” under the port drop-down.

### QGroundControl

App Settings → Telemetry → **MAVLink 2 Signing** → `Add Key` with a name and
the passphrase. QGC SHA-256-hashes the passphrase into the same key and
auto-detects signed links.

### MAVProxy / pymavlink

For MAVProxy: `module load signing`, then `signing key PASSPHRASE`.
For pymavlink scripts:

```python
import hashlib, time
mav.mav.signing.secret_key = hashlib.sha256(b"my-secret-passphrase").digest()
mav.mav.signing.link_id = 0
mav.mav.signing.timestamp = int((time.time() - 1420070400) * 1e5)  # 10us since 1-Jan-2015
mav.mav.signing.sign_outgoing = True
```

## Behaviour notes

- Only **MAVLink 2** frames are signed/verified; MAVLink 1 frames have no
  signature field and are always rejected inbound when signing is required.
- Timestamps are replay-protected: a captured signed frame cannot be
  re-sent later.
- Dropped frames are counted and logged at most once every 10 seconds.
- Signing applies to whichever proxy path is active (built-in server proxy
  or standalone relay) — it is end-to-end between the unit and the GCS,
  transparent to the transport.
