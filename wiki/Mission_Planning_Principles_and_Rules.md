# DroneEngage Mission Planning v2 — Principles & Rules

## Overview

This document summarizes the design principles and engineering rules of the
DroneEngage (DE) mission system v2, as defined in the mission planner roadmap
(`de_code/Tasks/mission_planner/README.md` and the `PHASE-N-*.md` files it
references).

Where [Mission_Planning_Mechanism.md](Mission_Planning_Mechanism.md) describes
how the **current (v1)** system works — servo-channel events, `de_plan` files,
the two-layer planner — this document describes the **target (v2)** system:
what it must look like, and the invariants every implementation slice must
respect.

## 1. Vision

DroneEngage builds a mission layer **over** ArduPilot missions. ArduPilot
remains the flight-critical navigator; DE adds:

- **Multi-vehicle operations.** Plans are written for *roles*, not for
  specific drones.
- **Several missions per vehicle**, each **activated by an event** from this
  or another vehicle.
- **Payload-driven behaviour.** Camera, visual tracker, SDR, gripper, GPIO
  and sound modules are first-class plan actions and can raise events.
- **Dynamic missions.** Geometry can be generated at runtime from an event —
  e.g. "scan the square around the phone signal, split between N drones".
- **Safety by construction.** Every wait has a timeout, every mission ends in
  a defined state, and plans are verified before flight.

## 2. Reference Scenario — Forest Search & Rescue

Every design decision and phase is judged against this scenario:

```
 cam_scout  [wide_search] ──detect──► person.candidate ─┐
            └─ (own detection) ► [orbit_track]          │
 sdr_scout  [wide_search_rf] ──signal──► phone.signal ──┤
                                                        ▼
                         allocator: square around pos → k sectors
 searcher×k [standby] ─► [sector_scan(sector_i)] ──detect──► person.candidate
                                                        ▼
                     confirm policy (operator / 2 sources / auto+veto)
                                                        ▼
 ambulance  [standby, on ground] ─► [deliver(pos)] ─► payload.dropped ─► op RECOVER
 all        op.complete ─► [rtl]
```

## 3. Architecture Principles

1. **The FC is a navigation actuator. DE owns the mission logic.** The
   companion computer knows the full mission. It maps `MISSION_CURRENT` and
   `MISSION_ITEM_REACHED` to its own step manifest. Servo PWM is no longer
   used as a data channel (it *is* the v1 mechanism — see
   [Mission_Planning_Mechanism.md](Mission_Planning_Mechanism.md)).
2. **Plans are data, compiled once.** The GCS compiles an operation into a
   versioned, hashed package per vehicle. Vehicles validate the package;
   they never reinterpret the UI's intent.
3. **One active mission per vehicle, many in its library.** Missions are
   activated by triggers and can be preempted and resumed.
4. **Decentralised by default.** Each vehicle decides from its local copy of
   the roster, the world model and the event log. A coordinator (GCS or
   leader) improves decisions but is never required for safety.
5. **Every wait has a timeout. Every mission has an end state.** The FC-side
   backstop still ends the flight safely if the companion computer dies.
6. **Capabilities are advertised, not hard-coded.** A module that advertises
   a schema becomes plannable without web-client code.
7. **Keep v1 working.** Existing `de_plan` v1 files load through an importer
   until v1 is retired.
8. **The cloud plans, the vehicle flies.** The storage server keeps
   operations, archived packages and journals per account, but nothing
   reaches a flight controller from the cloud without an operator action;
   deploy messages are never queued offline.

## 4. Target Architecture

```
┌──────────── GCS (webclient) ───────────────┐
│ Operation editor (swimlanes + map)          │
│ Compiler + generators + static verifier (TS)│──► per-vehicle Package {hash}
│ Live run view · approvals · replay          │
└─────────────────────────────────────────────┘
          │ two-phase deploy · events · roster · world model
┌──────── Vehicle ─────────────────────────────────────────────┐
│ de_comm: Mission Supervisor (mission library, state machine) │
│   ├─ Event bus client (scoped, acked, deduped; server + P2P) │
│   ├─ Roster + world model (targets)                          │
│   ├─ Allocator participant                                   │
│   └─ Capability registry ◄── module adverts                  │
│ de_mavlink: Nav adapter (upload-on-activate · segments ·     │
│             guided) ──► ArduPilot                            │
│ camera · visual_tracker · sdr · gpio/gripper · sound ·       │
│ precision_landing                                            │
└──────────────────────────────────────────────────────────────┘
```

Role split versus v1: the Supervisor lives in **de_comm** (the broker that
already owns module routing), while **de_mavlink** shrinks to a navigation
adapter that executes missions on ArduPilot through one of three backends —
full upload-on-activate, segment upload, or guided-mode streaming.

## 5. Glossary

| Term | Meaning |
|---|---|
| Operation | The whole multi-vehicle plan: roles, events, mission library, phases, end conditions. |
| Role | A slot with required capabilities and a count, e.g. `searcher: 2..6`. Bound to real vehicles at deploy. |
| Mission | A named behaviour in a role's library: trigger, parameters, body, outcomes, priority. |
| Step | An element of a mission body: `nav`, `action`, `gate`, `emit`, `branch`. |
| Trigger | An event plus an optional condition that activates a mission. |
| Gate | A step that waits for a condition. It always has a timeout and an `on_timeout` policy. |
| Package | The compiled per-vehicle output: FC items + step manifest + mission library + hash. |
| Manifest | The map from FC `seq` to `(mission, step, phase)`. |
| Supervisor | The onboard executor in de_comm that runs the mission library. |
| Nav adapter | The de_mavlink component that runs a mission on ArduPilot through one of three backends. |
| Capability | An action, event or state that a module advertises with a typed schema. |
| Roster | The replicated view of which vehicles exist, their role, state, battery and position. |
| Target | A world-model entity (e.g. "person") that detections are merged into. |
| Generator | A function that builds geometry from parameters (lawnmower, sector split, orbit, deliver). |
| Allocation | Choosing which vehicles respond to a trigger and how the work is split. |

## 6. Rules for Every Slice

These rules apply to every implementation task derived from the roadmap:

- **Behaviour-preserving** outside the slice's scope. v1 plans keep working
  until a slice explicitly retires them.
- **The build stays green** in every touched repo. Commit once per task.
- **Every behavioural slice has a SITL scenario** with expected, observable
  results.
- **Webclient:** `fn_`/`m_`/`p_` naming. Never edit `js_mavlink_v2.js` or
  `mavlink_generated/`. New typed code goes under `src/js/core/`
  (type-checked).
- **Protocol changes are additive** — new optional fields or new message
  types. Old peers must ignore them safely.
- **Safety-relevant timers and failsafes are never weakened** to make a
  feature work.

## 7. Roadmap at a Glance

| Phase | Deliverable | SAR coverage |
|---|---|---|
| 0 | v1 correct and safe | fixes only |
| 1 | Operation schema v2, TS compiler, manifest, v1 importer | plans expressible |
| 1F | Cloud storage of operations, saved-task guard, `guided` backstop | before P2-03 |
| 2 | Mission library + Supervisor + nav adapter (one vehicle) | cam_scout: search → orbit → resume |
| 3 | Capability registry, geo-referenced detections | detections as events |
| 4A | Event bus, roster, world model, roles, two-phase deploy, barriers | static multi-drone chains |
| 4B | Templates, generators, allocator, approvals, deconfliction | **full SAR scenario** |
| 5 | Static verifier, multi-SITL runner | SAR rehearsed on desk |
| 6 | Operation editor, live run view, approvals UI, replay | operator-ready |
| 7 | Replanning, auctions, leader failover, RF localisation | beyond |

**Dependency order:** 0 → 1 → 1F → 2 → 3 → 4A → 4B → 5 → 6 → 7.
Phase 3 can overlap Phase 2 once the Phase 1 schema is frozen; Phase 5's
verifier can start after Phase 1; Phase 6 editor parts can grow
incrementally from Phase 1 onward.

See `de_code/Tasks/mission_planner/PHASE-N-*.md` for the per-phase scope,
design decisions, exit criteria and slice lists.

## Related Documents

- [Mission_Planning_Mechanism.md](Mission_Planning_Mechanism.md) — the current
  v1 mechanism (servo-channel events, `de_plan` format, `CMissionManager*`).
- [External_GCS_Mission_Upload.md](External_GCS_Mission_Upload.md) — what
  happens when an external GCS writes a mission past the DE system (v2
  package ownership drop included).
- Source roadmap: `de_code/Tasks/mission_planner/README.md`.
