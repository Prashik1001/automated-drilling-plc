# Automated Precision Drilling & Clamping System (PLC-Based)

An industrial automation project implementing **IEC 61131-3 PLC sequencing logic**, **closed-loop PID depth control**, **fail-safe safety interlocks**, a **Festo FluidSIM implementation guide**, and a **real-time web-based PLC digital twin HMI**.

## Project Structure

```text
automated-drilling-plc/
├── plc/
│   └── drilling_clamping_plc.st    # IEC 61131-3 Structured Text (OpenPLC / Beremiz)
├── simulator/
│   └── index.html                  # Offline interactive SCADA/HMI & digital twin (20 ms scan)
├── tests/
│   └── verify_pid_and_logic.py     # Python verification for PID, anti-tie-down & interlocks
├── FLUIDSIM_DESIGN.md              # Pneumatic BOM, I/O mapping, GRAFCET & wiring notes
└── README.md
```

## Key Engineering Highlights

- **Sequential Function Chart (S0–S6 + S99):** Deterministic 20 ms scan state machine covering `IDLE_READY → CLAMPING (with 3 s watchdog) → SPINDLE_SPINUP → PID_DRILL_DOWN → BOTTOM_DWELL (0.6 s) → RETRACT_Z → UNCLAMP_DONE`.
- **PID Depth Controller (`FB_PID_Depth`):** Discrete PID with **derivative-on-measurement** (no derivative kick), low-pass derivative filtering (`α = 0.25`), **conditional anti-windup**, and safe feed-rate saturation (`MAX_FEED = 85%`).
- **Safety Interlocks (`FB_SafetyInterlocks`):** Fail-safe NC E-Stop & spindle overload, enclosure guard switch, active-cycle light curtain, pneumatic pressure interlock (`≥ 5.5 bar`), lower over-travel limit, and **latched two-hand anti-tie-down start** (`≤ 500 ms` skew; stays locked until both buttons are released).
- **Industrial I/O Mapping:** OpenPLC Modbus-aligned tags (`%IX0.0–%IX1.5`, `%QX0.0–%QX1.0`, `%IW0–%IW2`, `%QW0–%QW3`).

## Quick Start

1. **Interactive Digital Twin HMI (No install required):** Open `simulator/index.html` in any browser.
   - Click **Start Cycle (L+R Sync)** to run a full automated drilling cycle.
   - Toggle **Auto Repeat** to track cycle-to-cycle repeatability (`σ`).
   - Tune `Target Depth`, `Kp`, `Ki`, `Kd` live on the oscilloscope.
   - Inject faults (`E-Stop`, `Guard Door`, `Light Curtain`, `Air Pressure`, `Spindle OL`) and verify safe-state responses.
2. **Run with OpenPLC (GitHub Open-Source PLC):**
   - Import `plc/drilling_clamping_plc.st` into **OpenPLC Editor** (`Autonomy-Logic/openplc-editor` or `thiagoralves/OpenPLC_Editor`) and run it on **OpenPLC Runtime** (`Autonomy-Logic/openplc-runtime` or `thiagoralves/OpenPLC_v3`).
   - Optionally connect **FUXA** (`frangoteam/FUXA`) via Modbus TCP to visualize `%IX`, `%QX`, `%IW`, and `%QW` registers as a live SCADA dashboard.
3. **Run Python Verification Script:**
   ```bash
   python tests/verify_pid_and_logic.py
   ```
4. **Build in Festo FluidSIM:** Follow [FLUIDSIM_DESIGN.md](FLUIDSIM_DESIGN.md) for the pneumatic circuit, solenoid valves, reed switches, pressure switch, and ladder safety circuit.

## Best Open-Source PLC Apps on GitHub

| Project | GitHub Repository | Role |
| --- | --- | --- |
| **OpenPLC Editor** | https://github.com/Autonomy-Logic/openplc-editor | Modern IEC 61131-3 IDE (LD, ST, FBD, SFC) with built-in simulator |
| **OpenPLC Runtime** | https://github.com/Autonomy-Logic/openplc-runtime | Soft-PLC runtime (v4) for Linux, Windows, Docker, Raspberry Pi, ESP32 |
| **OpenPLC v3 (Classic)** | https://github.com/thiagoralves/OpenPLC_v3 | Widely used classic OpenPLC runtime (Modbus/DNP3) |
| **Beremiz** | https://github.com/beremiz/beremiz | Open-source IEC 61131-3 IDE & runtime targeting x86/ARM/Linux |
| **FUXA** | https://github.com/frangoteam/FUXA | Web-based SCADA / HMI connecting via Modbus, OPC-UA, S7, MQTT |
| **RuSTy** | https://github.com/PLC-lang/rusty | Fast LLVM-based Structured Text (IEC 61131-3) compiler |
| **LDmicro** | https://github.com/LDmicro/LDmicro | Lightweight Ladder Logic simulator & compiler for microcontrollers |
