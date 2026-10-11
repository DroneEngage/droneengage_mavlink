################################################################################
#
# Author: M. Hefny  (mohammad.hefny@gmail.com)
# Date: Oct 2026
#
# Description:
# Sniffs de_mavlink's outbound module bus traffic by binding the de_comm port
# (default 60000). Prints each TYPE_AndruavModule_Location_Info (9102) payload
# once and decodes any COMMAND_ACK frames carried over
# TYPE_AndruavMessage_MAVLINK (6502) - e.g. the progress frames de_mavlink
# forwards when the FC reports MAV_RESULT_IN_PROGRESS.
#
# Packet format (andruav BMSG): 0xffff chunk marker + JSON header + NUL +
# binary payload (mavlink frames for 6502, empty for JSON messages).
#
# Usage:
# python andruav_bus_sniff.py [seconds] [port]
#
# Example:
# python andruav_bus_sniff.py 20
#
################################################################################

import socket, json, sys, time
from pymavlink.dialects.v20 import ardupilotmega as mav

dur = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
port = int(sys.argv[2]) if len(sys.argv) > 2 else 60000

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("127.0.0.1", port))
s.settimeout(0.5)
# announce ourselves so de_mavlink's udp client learns a peer
s.sendto(b'\xff\xff{"mt":1000,"ty":"uv","sd":"sniff","k":"x"}\x00', ("127.0.0.1", 61003))

m = mav.MAVLink(None)
end = time.time() + dur
seen_loc = False
while time.time() < end:
    try:
        data, _ = s.recvfrom(65535)
    except socket.timeout:
        continue
    if not data.startswith(b"\xff\xff"):
        continue
    body = data[2:]
    hdr_end = body.find(b"\x00")
    if hdr_end < 0:
        continue
    try:
        hdr = json.loads(body[:hdr_end])
    except Exception:
        continue
    payload = body[hdr_end + 1:]
    mt = hdr.get("mt")
    if mt == 9102 and not seen_loc:
        seen_loc = True
        print("9102 ms:", json.dumps(hdr.get("ms"), sort_keys=True))
    elif mt == 6502 and payload:
        i = 0
        while i < len(payload):
            try:
                msg = m.parse_char(payload[i:i + 1])
            except Exception:
                msg = None
            i += 1
            if msg and msg.get_type() == "COMMAND_ACK":
                print("6502 COMMAND_ACK: command=%s result=%s progress=%s" %
                      (msg.command, msg.result, msg.progress))
print("done")
