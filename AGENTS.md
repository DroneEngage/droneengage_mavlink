# AGENTS.md — droneengage_mavlink

DroneEngage MAVLink bridge (`de_mavlink`, binary `de_ardupilot`). Bridges
ArduPilot/PX4 flight controllers to the DroneEngage bus via MAVLink. C++17.

## Quickstart

    ./build.sh                 # DEBUG -> bin/de_ardupilot
    ./bin/de_ardupilot -c ./de_mavlink.config.module.json
    ./sim_drone.sh             # SITL drone

## Index — `.agents/wiki/`

| File | What it covers |
|---|---|
| [`agents_overview.md`](.agents/wiki/agents_overview.md) | build/CMake options, run & SITL sim scripts, config files, source layout |

See `../AGENTS.md` for the workspace architecture, `de_common` vendoring
and config conventions.
