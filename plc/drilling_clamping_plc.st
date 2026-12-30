(* ============================================================================
 * Automated Precision Drilling and Clamping System (PLC-Based)
 * Standard : IEC 61131-3 Structured Text (OpenPLC / Beremiz Compatible)
 * Target   : OpenPLC Runtime v3/v4, Beremiz Soft-PLC, ESP32/Raspberry Pi
 * Scan Time: 20 ms (Cyclic Task)
 *
 * Modules included:
 *   1. FB_PID_Depth        - Discrete PID with anti-windup, derivative filter,
 *                            and output clamping for Z-axis depth control.
 *   2. FB_SafetyInterlocks - Hard-priority safety chain (E-Stop, guard door,
 *                            light curtain, low air pressure, spindle overload,
 *                            two-hand anti-tie-down start).
 *   3. PRG_DrillClampMain  - Sequential state machine (S0..S6 + FAULT/ESTOP),
 *                            I/O mapping (%IX/%QX/%IW/%QW), cycle metrics,
 *                            and dwell/peck-drilling precision sequence.
 * ============================================================================ *)

FUNCTION_BLOCK FB_PID_Depth
    VAR_INPUT
        EN_PID      : BOOL;       (* Enable closed-loop PID *)
        RESET       : BOOL;       (* Clear integral and previous error *)
        SP_MM       : REAL;       (* Target drill depth setpoint (mm) *)
        PV_MM       : REAL;       (* Measured drill depth from encoder (mm) *)
        KP          : REAL;       (* Proportional gain *)
        KI          : REAL;       (* Integral gain (1/s) *)
        KD          : REAL;       (* Derivative gain (s) *)
        DT_S        : REAL;       (* Scan period in seconds (e.g. 0.02) *)
        OUT_MIN     : REAL;       (* Minimum feed command (%) *)
        OUT_MAX     : REAL;       (* Maximum feed command (%) *)
        MAX_FEED    : REAL;       (* Safe feed-rate limit (%) *)
    END_VAR
    VAR_OUTPUT
        OUT_PCT     : REAL;       (* Output command (-100.0 .. +100.0 %) *)
        ERR_MM      : REAL;       (* Tracking error (SP - PV) *)
        AT_DEPTH    : BOOL;       (* True when within +/-0.10 mm tolerance *)
    END_VAR
    VAR
        integral    : REAL := 0.0;
        prev_pv     : REAL := 0.0;
        deriv_filt  : REAL := 0.0;
        raw_out     : REAL := 0.0;
        d_pv        : REAL := 0.0;
        alpha       : REAL := 0.25;  (* Derivative low-pass smoothing factor *)
        int_limit   : REAL := 50.0;  (* Anti-windup clamp *)
    END_VAR

    IF RESET OR NOT EN_PID THEN
        integral   := 0.0;
        prev_pv    := PV_MM;
        deriv_filt := 0.0;
        OUT_PCT    := 0.0;
        ERR_MM     := SP_MM - PV_MM;
        AT_DEPTH   := FALSE;
        RETURN;
    END_IF;

    ERR_MM := SP_MM - PV_MM;

    (* Derivative-on-measurement to prevent derivative kick on setpoint steps *)
    IF DT_S > 0.0001 THEN
        d_pv := (PV_MM - prev_pv) / DT_S;
    ELSE
        d_pv := 0.0;
    END_IF;
    deriv_filt := alpha * d_pv + (1.0 - alpha) * deriv_filt;

    (* Conditional integration (anti-windup) against effective upper limit *)
    IF (raw_out > OUT_MIN) AND (raw_out < OUT_MAX) AND (raw_out < MAX_FEED) THEN
        integral := integral + ERR_MM * DT_S;
        IF integral > int_limit THEN
            integral := int_limit;
        ELSIF integral < -int_limit THEN
            integral := -int_limit;
        END_IF;
    END_IF;

    raw_out := (KP * ERR_MM) + (KI * integral) - (KD * deriv_filt);

    (* Saturate output to safe actuator feed limits *)
    IF raw_out > MAX_FEED THEN
        OUT_PCT := MAX_FEED;
    ELSIF raw_out > OUT_MAX THEN
        OUT_PCT := OUT_MAX;
    ELSIF raw_out < OUT_MIN THEN
        OUT_PCT := OUT_MIN;
    ELSE
        OUT_PCT := raw_out;
    END_IF;

    prev_pv  := PV_MM;
    AT_DEPTH := ABS(ERR_MM) <= 0.10;
END_FUNCTION_BLOCK


FUNCTION_BLOCK FB_SafetyInterlocks
    VAR_INPUT
        ESTOP_OK        : BOOL;   (* NC contact: TRUE = healthy, FALSE = pressed *)
        GUARD_CLOSED    : BOOL;   (* Safety guard interlock switch *)
        LIGHT_CURTAIN   : BOOL;   (* Optical curtain clear = TRUE *)
        AIR_PRESS_OK    : BOOL;   (* Pneumatic pressure >= 5.5 bar *)
        SPINDLE_OL_OK   : BOOL;   (* Thermal overload relay NC: TRUE = healthy *)
        START_L         : BOOL;   (* Two-hand left pushbutton *)
        START_R         : BOOL;   (* Two-hand right pushbutton *)
        RESET_PB        : BOOL;   (* Manual fault reset pushbutton *)
        CYCLE_ACTIVE    : BOOL;   (* True while machine is in active cycle *)
    END_VAR
    VAR_OUTPUT
        SAFETY_OK       : BOOL;   (* Global permissive to run motion *)
        TWO_HAND_TRIG   : BOOL;   (* Valid simultaneous two-hand start pulse *)
        FAULT_LATCHED   : BOOL;   (* Latched fault requiring manual reset *)
        FAULT_CODE      : INT;    (* 0=OK,1=ESTOP,2=GUARD,3=CURTAIN,4=AIR,5=OL *)
    END_VAR
    VAR
        ton_sync_l      : TON;    (* Max 0.5 s skew allowed between L & R *)
        ton_sync_r      : TON;
        skew_locked     : BOOL := FALSE; (* Latches until both buttons released *)
        prev_both       : BOOL := FALSE;
        both_pressed    : BOOL;
        curr_fault      : INT;
    END_VAR

    (* Priority-ordered fault evaluation *)
    curr_fault := 0;
    IF NOT ESTOP_OK THEN
        curr_fault := 1;
    ELSIF NOT AIR_PRESS_OK THEN
        curr_fault := 4;
    ELSIF NOT SPINDLE_OL_OK THEN
        curr_fault := 5;
    ELSIF NOT GUARD_CLOSED THEN
        curr_fault := 2;
    ELSIF (NOT LIGHT_CURTAIN) AND CYCLE_ACTIVE THEN
        curr_fault := 3;
    END_IF;

    IF curr_fault <> 0 THEN
        FAULT_LATCHED := TRUE;
        FAULT_CODE    := curr_fault;
    ELSIF RESET_PB AND ESTOP_OK AND GUARD_CLOSED AND LIGHT_CURTAIN
          AND AIR_PRESS_OK AND SPINDLE_OL_OK THEN
        FAULT_LATCHED := FALSE;
        FAULT_CODE    := 0;
    END_IF;

    SAFETY_OK := (curr_fault = 0) AND (NOT FAULT_LATCHED);

    (* Two-hand anti-tie-down logic: both buttons pressed within 500 ms *)
    ton_sync_l(IN := START_L AND NOT START_R, PT := T#500MS);
    ton_sync_r(IN := START_R AND NOT START_L, PT := T#500MS);

    IF ton_sync_l.Q OR ton_sync_r.Q THEN
        skew_locked := TRUE;
    ELSIF (NOT START_L) AND (NOT START_R) THEN
        skew_locked := FALSE;
    END_IF;

    both_pressed  := START_L AND START_R AND (NOT skew_locked);
    TWO_HAND_TRIG := both_pressed AND (NOT prev_both) AND SAFETY_OK;
    prev_both     := both_pressed;
END_FUNCTION_BLOCK


PROGRAM PRG_DrillClampMain
    VAR
        (* ---- Digital Inputs (OpenPLC Modbus Mapping) ---- *)
        I_ESTOP_OK      AT %IX0.0 : BOOL := TRUE;   (* NC E-Stop mushroom *)
        I_START_L       AT %IX0.1 : BOOL := FALSE;  (* Two-hand start left *)
        I_START_R       AT %IX0.2 : BOOL := FALSE;  (* Two-hand start right *)
        I_RESET_PB      AT %IX0.3 : BOOL := FALSE;  (* Fault reset button *)
        I_GUARD_CLOSED  AT %IX0.4 : BOOL := TRUE;   (* Enclosure door switch *)
        I_LIGHT_CURTAIN AT %IX0.5 : BOOL := TRUE;   (* Safety curtain clear *)
        I_PART_PRESENT  AT %IX0.6 : BOOL := TRUE;   (* Inductive workpiece sensor *)
        I_CLAMP_EXT     AT %IX0.7 : BOOL := FALSE;  (* Reed switch: Clamp extended *)
        I_CLAMP_RET     AT %IX1.0 : BOOL := TRUE;   (* Reed switch: Clamp retracted *)
        I_Z_HOME        AT %IX1.1 : BOOL := TRUE;   (* Upper Z-axis home limit *)
        I_Z_MAX_LIM     AT %IX1.2 : BOOL := FALSE;  (* Hard lower over-travel limit *)
        I_AIR_PRESS_OK  AT %IX1.3 : BOOL := TRUE;   (* Pressure switch >= 5.5 bar *)
        I_SPINDLE_OL_OK AT %IX1.4 : BOOL := TRUE;   (* Spindle overload NC *)
        I_AUTO_MODE     AT %IX1.5 : BOOL := TRUE;   (* Selector: Auto/Manual *)

        (* ---- Analog Inputs (0..10000 = 0.00..100.00 mm / %) ---- *)
        IW_Z_POS_RAW    AT %IW0 : INT := 0;         (* Linear encoder (0.01 mm/cnt) *)
        IW_TARGET_RAW   AT %IW1 : INT := 3000;      (* HMI setpoint = 30.00 mm *)
        IW_CURRENT_RAW  AT %IW2 : INT := 0;         (* Spindle current feedback *)

        (* ---- Digital Outputs ---- *)
        Q_CLAMP_EXT     AT %QX0.0 : BOOL := FALSE;  (* 5/2 solenoid Y1: Extend clamp *)
        Q_CLAMP_RET     AT %QX0.1 : BOOL := TRUE;   (* 5/2 solenoid Y2: Retract clamp *)
        Q_SPINDLE_ON    AT %QX0.2 : BOOL := FALSE;  (* Contactor K1: Drill motor *)
        Q_COOLANT_ON    AT %QX0.3 : BOOL := FALSE;  (* Coolant/air-blast valve Y3 *)
        Q_LAMP_READY    AT %QX0.4 : BOOL := TRUE;   (* Stack light: Green *)
        Q_LAMP_RUN      AT %QX0.5 : BOOL := FALSE;  (* Stack light: Amber *)
        Q_LAMP_FAULT    AT %QX0.6 : BOOL := FALSE;  (* Stack light: Red *)
        Q_BUZZER        AT %QX0.7 : BOOL := FALSE;  (* Audible alarm *)
        Q_PART_DONE     AT %QX1.0 : BOOL := FALSE;  (* Cycle complete indicator *)

        (* ---- Analog Outputs ---- *)
        QW_FEED_CMD_RAW AT %QW0 : INT := 0;         (* -10000..+10000 (-100..+100%) *)
        QW_SPINDLE_RPM  AT %QW1 : INT := 0;         (* VFD speed reference (RPM) *)
        QW_STATE_ID     AT %QW2 : INT := 0;         (* Active SFC step for HMI *)
        QW_FAULT_CODE   AT %QW3 : INT := 0;         (* Active fault code for HMI *)

        (* ---- Internal Instances & Process Variables ---- *)
        Safety          : FB_SafetyInterlocks;
        DepthPID        : FB_PID_Depth;

        ton_spindle     : TON;
        ton_dwell       : TON;
        ton_done        : TON;
        ton_clamp_wd    : TON;

        state           : INT := 0;
        (* States:
           0 = IDLE_READY      (Home, safe, awaiting two-hand start + part)
           1 = CLAMPING        (Extend clamp solenoid Y1, confirm I_CLAMP_EXT)
           2 = SPINDLE_SPINUP  (Start spindle K1 + coolant Y3, ramp 1.0 s)
           3 = PID_DRILL_DOWN  (Closed-loop PID depth tracking to setpoint)
           4 = BOTTOM_DWELL    (Hold setpoint 0.6 s to clean hole bottom)
           5 = RETRACT_Z       (Rapid return to Z_HOME, spindle kept running)
           6 = UNCLAMP_DONE    (Stop spindle/coolant, retract clamp, signal OK)
           99 = FAULT_SAFE     (Immediate spindle off, retract Z, latch fault)
        *)

        z_pos_mm        : REAL := 0.0;
        target_mm       : REAL := 30.0;
        kp              : REAL := 6.5;
        ki              : REAL := 1.4;
        kd              : REAL := 0.45;
        feed_cmd_pct    : REAL := 0.0;
        cycle_active    : BOOL := FALSE;
        parts_completed : DINT := 0;
    END_VAR

    (* Scale raw integer I/O *)
    z_pos_mm  := INT_TO_REAL(IW_Z_POS_RAW) / 100.0;
    target_mm := INT_TO_REAL(IW_TARGET_RAW) / 100.0;
    IF target_mm < 5.0 THEN
        target_mm := 5.0;
    ELSIF target_mm > 65.0 THEN
        target_mm := 65.0;
    END_IF;

    cycle_active := (state >= 1) AND (state <= 6);

    (* 1. Always execute hard-priority safety interlocks first *)
    Safety(
        ESTOP_OK      := I_ESTOP_OK,
        GUARD_CLOSED  := I_GUARD_CLOSED,
        LIGHT_CURTAIN := I_LIGHT_CURTAIN,
        AIR_PRESS_OK  := I_AIR_PRESS_OK,
        SPINDLE_OL_OK := I_SPINDLE_OL_OK,
        START_L       := I_START_L,
        START_R       := I_START_R,
        RESET_PB      := I_RESET_PB,
        CYCLE_ACTIVE  := cycle_active
    );

    (* Force safe state on any latched safety fault or lower over-travel *)
    IF (NOT Safety.SAFETY_OK) OR I_Z_MAX_LIM THEN
        state := 99;
    END_IF;

    (* 2. Sequential Function Chart (SFC) State Machine *)
    CASE state OF

        0: (* IDLE_READY *)
            Q_CLAMP_EXT  := FALSE;
            Q_CLAMP_RET  := TRUE;
            Q_SPINDLE_ON := FALSE;
            Q_COOLANT_ON := FALSE;
            Q_PART_DONE  := FALSE;
            QW_SPINDLE_RPM := 0;
            feed_cmd_pct := 0.0;

            IF Safety.TWO_HAND_TRIG AND I_AUTO_MODE AND I_PART_PRESENT
               AND I_Z_HOME AND I_CLAMP_RET THEN
                state := 1;
            END_IF;

        1: (* CLAMPING *)
            Q_CLAMP_EXT := TRUE;
            Q_CLAMP_RET := FALSE;
            ton_clamp_wd(IN := NOT I_CLAMP_EXT, PT := T#3S);

            IF I_CLAMP_EXT THEN
                ton_clamp_wd(IN := FALSE, PT := T#3S);
                state := 2;
            ELSIF ton_clamp_wd.Q THEN
                (* Clamp actuation timeout -> safe fault *)
                state := 99;
            END_IF;

        2: (* SPINDLE_SPINUP *)
            Q_SPINDLE_ON   := TRUE;
            Q_COOLANT_ON   := TRUE;
            QW_SPINDLE_RPM := 1800;
            feed_cmd_pct   := 0.0;
            ton_spindle(IN := TRUE, PT := T#1000MS);

            IF ton_spindle.Q THEN
                ton_spindle(IN := FALSE, PT := T#1000MS);
                state := 3;
            END_IF;

        3: (* PID_DRILL_DOWN *)
            (* Keep workpiece securely clamped before allowing feed *)
            IF NOT I_CLAMP_EXT THEN
                state := 99;
            ELSE
                DepthPID(
                    EN_PID   := TRUE,
                    RESET    := FALSE,
                    SP_MM    := target_mm,
                    PV_MM    := z_pos_mm,
                    KP       := kp,
                    KI       := ki,
                    KD       := kd,
                    DT_S     := 0.02,
                    OUT_MIN  := -40.0,
                    OUT_MAX  := 100.0,
                    MAX_FEED := 85.0
                );
                feed_cmd_pct := DepthPID.OUT_PCT;

                IF DepthPID.AT_DEPTH THEN
                    state := 4;
                END_IF;
            END_IF;

        4: (* BOTTOM_DWELL *)
            (* Hold target depth with PID active to improve hole finish/repeatability *)
            DepthPID(
                EN_PID   := TRUE,
                RESET    := FALSE,
                SP_MM    := target_mm,
                PV_MM    := z_pos_mm,
                KP       := kp,
                KI       := ki,
                KD       := kd,
                DT_S     := 0.02,
                OUT_MIN  := -40.0,
                OUT_MAX  := 100.0,
                MAX_FEED := 85.0
            );
            feed_cmd_pct := DepthPID.OUT_PCT;
            ton_dwell(IN := TRUE, PT := T#600MS);

            IF ton_dwell.Q THEN
                ton_dwell(IN := FALSE, PT := T#600MS);
                DepthPID(
                    EN_PID := FALSE, RESET := TRUE,
                    SP_MM := target_mm, PV_MM := z_pos_mm,
                    KP := kp, KI := ki, KD := kd, DT_S := 0.02,
                    OUT_MIN := -40.0, OUT_MAX := 100.0, MAX_FEED := 85.0
                );
                state := 5;
            END_IF;

        5: (* RETRACT_Z *)
            (* Rapid controlled retract with spindle running to prevent bit binding *)
            feed_cmd_pct := -75.0;
            Q_COOLANT_ON := FALSE;
            IF I_Z_HOME THEN
                feed_cmd_pct := 0.0;
                Q_SPINDLE_ON := FALSE;
                QW_SPINDLE_RPM := 0;
                state := 6;
            END_IF;

        6: (* UNCLAMP_DONE *)
            Q_CLAMP_EXT := FALSE;
            Q_CLAMP_RET := TRUE;
            Q_PART_DONE := TRUE;
            ton_done(IN := I_CLAMP_RET, PT := T#800MS);

            IF ton_done.Q THEN
                ton_done(IN := FALSE, PT := T#800MS);
                parts_completed := parts_completed + 1;
                Q_PART_DONE := FALSE;
                state := 0;
            END_IF;

        99: (* FAULT_SAFE *)
            Q_SPINDLE_ON   := FALSE;
            Q_COOLANT_ON   := FALSE;
            QW_SPINDLE_RPM := 0;
            DepthPID(
                EN_PID := FALSE, RESET := TRUE,
                SP_MM := 0.0, PV_MM := z_pos_mm,
                KP := kp, KI := ki, KD := kd, DT_S := 0.02,
                OUT_MIN := -40.0, OUT_MAX := 100.0, MAX_FEED := 85.0
            );

            (* Controlled retract only if air pressure & E-Stop allow safe motion *)
            IF (NOT I_Z_HOME) AND I_ESTOP_OK AND I_AIR_PRESS_OK THEN
                feed_cmd_pct := -65.0;
            ELSE
                feed_cmd_pct := 0.0;
            END_IF;

            (* Keep workpiece clamped on fault until operator resets & clears *)
            IF Safety.SAFETY_OK AND I_Z_HOME AND I_RESET_PB THEN
                Q_CLAMP_EXT := FALSE;
                Q_CLAMP_RET := TRUE;
                state := 0;
            END_IF;
    END_CASE;

    (* 3. Stack Light & Alarm Annunciation *)
    Q_LAMP_READY := (state = 0) AND Safety.SAFETY_OK;
    Q_LAMP_RUN   := (state >= 1) AND (state <= 6);
    Q_LAMP_FAULT := (state = 99);
    Q_BUZZER     := (state = 99) AND (Safety.FAULT_CODE = 1 OR Safety.FAULT_CODE = 5);

    (* 4. Scale Analog Outputs *)
    QW_FEED_CMD_RAW := REAL_TO_INT(feed_cmd_pct * 100.0);
    QW_STATE_ID     := state;
    QW_FAULT_CODE   := Safety.FAULT_CODE;
END_PROGRAM


CONFIGURATION Config0
    RESOURCE Res0 ON PLC
        TASK task0(INTERVAL := T#20ms, PRIORITY := 0);
        PROGRAM instance0 WITH task0 : PRG_DrillClampMain;
    END_RESOURCE
END_CONFIGURATION
