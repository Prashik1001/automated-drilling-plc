# FluidSIM Pneumatic, Electrical & Ladder Implementation Guide

This document maps the **IEC 61131-3 PLC program** (`plc/drilling_clamping_plc.st`) directly to a **Festo FluidSIM (Pneumatics / Hydraulics)** simulation circuit so the workflow can be reproduced, demonstrated, and exported cleanly.

---

## 1. Pneumatic Circuit Bill of Materials (FluidSIM-P)

| Tag | Component | FluidSIM Part | Notes |
| --- | --- | --- | --- |
| `0Z1` | Air Service Unit (FRL) + Gauge | Compressed air supply + Air service unit | Set regulator to **6.0 bar** |
| `B_P` | Pressure Switch | Pneumatic-electrical converter | Trips `< 5.5 bar` -> `%IX1.3` |
| `1A` | Clamping Cylinder | Double-acting cylinder (Ø25 × 50 mm) | With magnetic piston + reed switches `1B1` (ret), `1B2` (ext) |
| `1V1` | Clamp Control Valve | 5/2-way double solenoid valve (`Y1` / `Y2`) | Bistable: retains clamp force on power loss |
| `1V2`, `1V3` | One-way Flow Control | Throttle-check valve (exhaust throttling) | Set opening to **45%** for smooth clamping |
| `2A` | Drill Feed Cylinder / Z-Actuator | Double-acting cylinder (Ø32 × 80 mm) + linear pot | In FluidSIM, use proportional 5/3 valve or DC servo model |
| `2V1` | Feed Control Valve | 5/3-way proportional directional valve (`Y3_FWD`/`Y3_REV`) | Spring-centered closed center for safe hold on E-Stop |
| `3V1` | Coolant / Air-Blast Valve | 3/2-way single solenoid NC valve (`Y4`) | Active during drilling pass |
| `M1` | Spindle Drive Motor | 3-phase AC motor + VFD / Contactor `K1` | Ramp time `1.0 s`, nominal `1800 RPM` |

> **Tip for FluidSIM-P:** FluidSIM does not include a native closed-loop PID block in basic Pneumatics mode. Use **FluidSIM 5/6 Continuous Control (Closed-Loop)** library with the PID controller module (`Kp = 6.5`, `Ki = 1.4`, `Kd = 0.45`) driven by the Z-axis displacement transducer (`0–10 V` = `0–80 mm`), OR link FluidSIM to **OpenPLC Runtime** via **EasyPort / OPC** so OpenPLC runs the PID loop while FluidSIM simulates the cylinders.

---

## 2. Complete PLC I/O Mapping Table

### Digital Inputs (`%IX`)

| Address | Symbol | Sensor / Device | Contact Type | Description |
| --- | --- | --- | --- | --- |
| `%IX0.0` | `I_ESTOP_OK` | Emergency Stop Mushroom | **NC** (Fail-safe) | `TRUE` = Healthy, `FALSE` = E-Stop pressed |
| `%IX0.1` | `I_START_L` | Left Pushbutton | NO | Two-hand anti-tie-down start (Left) |
| `%IX0.2` | `I_START_R` | Right Pushbutton | NO | Two-hand anti-tie-down start (Right) |
| `%IX0.3` | `I_RESET_PB` | Reset Pushbutton (Blue) | NO | Clears latched safety faults |
| `%IX0.4` | `I_GUARD_CLOSED` | Guard Door Switch | NC (to PLC HIGH) | Safety enclosure closed permissive |
| `%IX0.5` | `I_LIGHT_CURTAIN` | Optical Light Curtain | OSSD (HIGH = Clear) | Active protection during cycle |
| `%IX0.6` | `I_PART_PRESENT` | Inductive Proximity Sensor | NO | Detects workpiece seated in fixture |
| `%IX0.7` | `I_CLAMP_EXT` | Reed Switch `1B2` | NO | Confirms workpiece clamped |
| `%IX1.0` | `I_CLAMP_RET` | Reed Switch `1B1` | NO | Confirms clamp fully retracted |
| `%IX1.1` | `I_Z_HOME` | Upper Limit Switch `2B1` | NO | Drill head at safe home (`0.0 mm`) |
| `%IX1.2` | `I_Z_MAX_LIM` | Hard Over-Travel Switch `2B2` | NO | Triggers `FAULT_SAFE` if exceeded |
| `%IX1.3` | `I_AIR_PRESS_OK` | Pressure Switch `B_P` | NO | Pneumatic supply `>= 5.5 bar` |
| `%IX1.4` | `I_SPINDLE_OL_OK` | Thermal Overload Relay `F1` | **NC** (Fail-safe) | `TRUE` = Motor current normal |
| `%IX1.5` | `I_AUTO_MODE` | Selector Switch | NO | `TRUE` = Auto Cycle enabled |

### Analog Inputs (`%IW`)

| Address | Symbol | Range | Engineering Unit |
| --- | --- | --- | --- |
| `%IW0` | `IW_Z_POS_RAW` | `0 .. 10000` | `0.00 .. 100.00 mm` linear encoder |
| `%IW1` | `IW_TARGET_RAW` | `500 .. 6500` | `5.00 .. 65.00 mm` target drill depth |
| `%IW2` | `IW_CURRENT_RAW` | `0 .. 10000` | `0.00 .. 10.00 A` spindle current |

### Digital Outputs (`%QX`)

| Address | Symbol | Actuator | Action |
| --- | --- | --- | --- |
| `%QX0.0` | `Q_CLAMP_EXT` | Solenoid `Y1` | Extend clamping cylinder `1A` |
| `%QX0.1` | `Q_CLAMP_RET` | Solenoid `Y2` | Retract clamping cylinder `1A` |
| `%QX0.2` | `Q_SPINDLE_ON` | Contactor `K1` | Energize spindle motor `M1` |
| `%QX0.3` | `Q_COOLANT_ON` | Solenoid `Y4` | Coolant / chip air-blast ON |
| `%QX0.4` | `Q_LAMP_READY` | Green Stack Light | Machine safe & ready |
| `%QX0.5` | `Q_LAMP_RUN` | Amber Stack Light | Automated cycle running |
| `%QX0.6` | `Q_LAMP_FAULT` | Red Stack Light | Safety fault / E-Stop active |
| `%QX0.7` | `Q_BUZZER` | Audible Horn | Active on E-Stop or overload |
| `%QX1.0` | `Q_PART_DONE` | White Indicator | Cycle complete |

### Analog Outputs (`%QW`)

| Address | Symbol | Range | Meaning |
| --- | --- | --- | --- |
| `%QW0` | `QW_FEED_CMD_RAW` | `-10000 .. +10000` | Z-axis feed valve / servo command (`-100..+100%`) |
| `%QW1` | `QW_SPINDLE_RPM` | `0 .. 3000` | VFD speed reference (RPM) |
| `%QW2` | `QW_STATE_ID` | `0..6, 99` | Active SFC state ID (for HMI/FUXA) |
| `%QW3` | `QW_FAULT_CODE` | `0..5` | Active safety fault code (for HMI/FUXA) |

---

## 3. Sequential Function Chart (GRAFCET) Summary

```text
[S0: IDLE_READY]
   │  Transition: TWO_HAND_TRIG (<= 500 ms sync) AND I_AUTO_MODE
   │              AND I_PART_PRESENT AND I_Z_HOME AND I_CLAMP_RET AND SAFETY_OK
   ▼
[S1: CLAMPING]       ── Y1=1 (Extend Clamp)   [3 s Watchdog -> S99]
   │  Transition: I_CLAMP_EXT (1B2)
   ▼
[S2: SPINDLE_SPINUP] ── K1=1 (1800 RPM), Y4=1 (Coolant ON)
   │  Transition: TON 1.0 s elapsed
   ▼
[S3: PID_DRILL_DOWN] ── Closed-loop PID depth tracking to SP_MM (Clamp monitored!)
   │  Transition: |SP_MM - PV_MM| <= 0.10 mm
   ▼
[S4: BOTTOM_DWELL]   ── Hold PID at SP_MM for 0.6 s (hole finish & repeatability)
   │  Transition: TON 0.6 s elapsed
   ▼
[S5: RETRACT_Z]      ── Rapid retract (-75% feed), Y4=0, K1=1 (no bit binding)
   │  Transition: I_Z_HOME (2B1)
   ▼
[S6: UNCLAMP_DONE]   ── K1=0, Y2=1 (Retract Clamp), Part Done Lamp=1
   │  Transition: I_CLAMP_RET (1B1) AND TON 0.8 s -> parts_completed += 1 -> S0

[ANY STATE] ── (NOT SAFETY_OK) OR I_Z_MAX_LIM ──▶ [S99: FAULT_SAFE]
   - Immediate K1=0, Y4=0, PID reset
   - Controlled retract if E-Stop & Air OK
   - Keep clamp closed until safe reset + I_Z_HOME + I_RESET_PB
```

---

## 4. Safety Interlock Fault Codes

| Code | Fault | Cause | Safe Response |
| --- | --- | --- | --- |
| `0` | `OK` | All interlocks healthy | Normal operation permitted |
| `1` | `ESTOP` | Emergency Stop pressed (`%IX0.0 = 0`) | Immediate spindle/feed stop, clamp holds, buzzer ON |
| `2` | `GUARD` | Enclosure door opened (`%IX0.4 = 0`) | Immediate spindle off, controlled retract |
| `3` | `CURTAIN` | Light curtain broken during cycle | Immediate spindle off, controlled retract |
| `4` | `AIR` | Supply pressure `< 5.5 bar` | Immediate spindle/feed stop, clamp holds |
| `5` | `OVERLOAD` | Spindle thermal overload tripped | Immediate spindle off, controlled retract, buzzer ON |

---

## 5. FluidSIM Electrical Ladder Notes

1. Wire **24 V DC** across the control rails with `I_ESTOP_OK` and `I_SPINDLE_OL_OK` as **normally closed** physical inputs so wire-break faults trigger safe shutdown automatically (fail-safe design).
2. Group the two-hand start relay logic using two **on-delay timers (0.5 s)** in anti-parallel so taping down either button prevents a second cycle start.
3. Add a **24 V DC safety relay (Category 3 / PL d)** in hardware parallel to the PLC's software interlocks so safety does not depend solely on software execution.
