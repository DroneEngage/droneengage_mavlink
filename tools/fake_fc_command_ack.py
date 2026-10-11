################################################################################
#
# Author: M. Hefny  (mohammad.hefny@gmail.com)
# Date: Oct 2026
#
# Description:
# Sends a MAVLink COMMAND_ACK straight into de_mavlink's flight-controller UDP
# port (default 14550), as if it came from the vehicle itself (sysid 1 /
# compid 1). Used to exercise de_mavlink's COMMAND_ACK handling - e.g.
# MAV_RESULT_IN_PROGRESS routing and progress forwarding - without needing an
# FC firmware that actually emits progress ACKs.
#
# Usage:
# python fake_fc_command_ack.py <command> <result> [progress] [port]
#
# Example (in-progress update at 42%, then a terminal ACCEPTED):
# python fake_fc_command_ack.py 42424 5 42
# python fake_fc_command_ack.py 42424 0
#
################################################################################

import sys, socket
from pymavlink.dialects.v20 import ardupilotmega as mav

if len(sys.argv) < 3:
    print(__doc__)
    sys.exit(1)

command = int(sys.argv[1]); result = int(sys.argv[2])
progress = int(sys.argv[3]) if len(sys.argv) > 3 else 255
port = int(sys.argv[4]) if len(sys.argv) > 4 else 14550

link = mav.MAVLink(None, srcSystem=1, srcComponent=1)
msg = link.command_ack_encode(command, result, progress, 0, 0, 0)
raw = msg.pack(link)

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.sendto(raw, ("127.0.0.1", port))
print("ack sent command=%d result=%d progress=%d -> 127.0.0.1:%d" % (command, result, progress, port))
