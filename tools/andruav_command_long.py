################################################################################
#
# Author: M. Hefny  (mohammad.hefny@gmail.com)
# Date: Oct 2026
#
# Description:
# Injects a MAVLink COMMAND_LONG into de_mavlink's module UDP socket, wrapped in
# a TYPE_AndruavMessage_MAVLINK (6502) packet, exactly as a message arriving
# from the de_comm broker would look. de_mavlink unpacks it and forwards the
# command to the flight controller - useful for driving a SITL vehicle through
# de_mavlink without a real webclient/broker.
#
# Packet format (andruav BMSG): 0xffff chunk marker + JSON header + NUL +
# raw mavlink frame. The JSON sender "_SYS_" makes the parser treat it as a
# system message.
#
# Usage:
# python andruav_command_long.py <mav_cmd> [p1 p2 p3 p4 p5 p6 p7]
#
# Example (start magnetometer calibration on SITL):
# python andruav_command_long.py 42424
# Example (gyro calibration):
# python andruav_command_long.py 241 1
#
################################################################################

import sys, socket, json
from pymavlink.dialects.v20 import ardupilotmega as mav

if len(sys.argv) < 2:
    print(__doc__)
    sys.exit(1)

cmd = int(sys.argv[1])
params = [float(x) for x in sys.argv[2:8]] + [0.0] * 7
params = params[:7]

link = mav.MAVLink(None, srcSystem=255, srcComponent=190)
msg = link.command_long_encode(1, 1, cmd, 0, *params)
raw = msg.pack(link)

header = {"k": "test", "sd": "_SYS_", "tg": "", "ty": "uv", "mt": 6502, "ms": {}}
pkt = b"\xff\xff" + json.dumps(header).encode() + b"\x00" + raw

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.sendto(pkt, ("127.0.0.1", 61003))
print("sent cmd", cmd, "params", params)
