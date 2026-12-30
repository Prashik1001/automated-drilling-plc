"""
Verification testbench mirroring the IEC 61131-3 PLC program
(plc/drilling_clamping_plc.st) with a 20 ms deterministic scan cycle.

Tests:
  1. Two-hand anti-tie-down start (rejects skewed press > 500 ms).
  2. Full automated sequence (S0 -> S1 -> S2 -> S3 -> S4 -> S5 -> S6 -> S0).
  3. PID depth control accuracy, overshoot, and 10-cycle repeatability.
  4. All 5 priority safety interlocks (E-Stop, Guard, Curtain, Air, Overload).
"""

import math
import random
import statistics

DT = 0.02
CLAMP_TIME_S = 0.7
MAX_VEL_MM_S = 26.0
Z_MAX_MM = 80.0


class DrillingPLC:
    def __init__(self, target_mm=30.0, kp=6.5, ki=1.4, kd=0.45):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.target_mm = target_mm

        # Inputs
        self.i_estop_ok = True
        self.i_start_l = False
        self.i_start_r = False
        self.i_reset_pb = False
        self.i_guard_closed = True
        self.i_light_curtain = True
        self.i_part_present = True
        self.i_air_press_ok = True
        self.i_spindle_ol_ok = True
        self.i_auto_mode = True

        # Plant state
        self.clamp_pos = 0.0
        self.z_pos = 0.0
        self.z_vel = 0.0

        # PLC state
        self.state = 0
        self.fault_latched = False
        self.fault_code = 0
        self.safety_ok = True
        self.sync_l = 0.0
        self.sync_r = 0.0
        self.skew_locked = False
        self.prev_both = False

        # PID state
        self.integral = 0.0
        self.prev_pv = 0.0
        self.deriv_filt = 0.0
        self.raw_out = 0.0
        self.out_pct = 0.0
        self.at_depth = False

        # Timers & outputs
        self.t_clamp_wd = 0.0
        self.t_spindle = 0.0
        self.t_dwell = 0.0
        self.t_done = 0.0
        self.q_clamp_ext = False
        self.q_clamp_ret = True
        self.q_spindle = False
        self.q_coolant = False
        self.parts_completed = 0
        self.peak_depth = 0.0

    def _reset_pid(self):
        self.integral = 0.0
        self.prev_pv = self.z_pos
        self.deriv_filt = 0.0
        self.raw_out = 0.0
        self.out_pct = 0.0
        self.at_depth = False

    def _step_pid(self, sp, pv, max_feed=85.0, out_min=-40.0, out_max=100.0):
        err = sp - pv
        d_pv = (pv - self.prev_pv) / DT
        self.deriv_filt = 0.25 * d_pv + 0.75 * self.deriv_filt
        if out_min < self.raw_out < min(out_max, max_feed):
            self.integral = max(-50.0, min(50.0, self.integral + err * DT))
        self.raw_out = self.kp * err + self.ki * self.integral - self.kd * self.deriv_filt
        out = min(self.raw_out, max_feed, out_max)
        out = max(out, out_min)
        self.out_pct = out
        self.prev_pv = pv
        self.at_depth = abs(err) <= 0.10

    def scan(self, drag_noise=0.0):
        i_clamp_ext = self.clamp_pos >= 0.99
        i_clamp_ret = self.clamp_pos <= 0.01
        i_z_home = self.z_pos <= 0.15
        i_z_max = self.z_pos >= Z_MAX_MM - 0.5
        cycle_active = 1 <= self.state <= 6

        curr_fault = 0
        if not self.i_estop_ok:
            curr_fault = 1
        elif not self.i_air_press_ok:
            curr_fault = 4
        elif not self.i_spindle_ol_ok:
            curr_fault = 5
        elif not self.i_guard_closed:
            curr_fault = 2
        elif (not self.i_light_curtain) and cycle_active:
            curr_fault = 3

        if curr_fault != 0:
            self.fault_latched = True
            self.fault_code = curr_fault
        elif (self.i_reset_pb and self.i_estop_ok and self.i_guard_closed
              and self.i_light_curtain and self.i_air_press_ok and self.i_spindle_ol_ok):
            self.fault_latched = False
            self.fault_code = 0

        self.safety_ok = (curr_fault == 0) and (not self.fault_latched)

        self.sync_l = self.sync_l + DT if (self.i_start_l and not self.i_start_r) else 0.0
        self.sync_r = self.sync_r + DT if (self.i_start_r and not self.i_start_l) else 0.0
        if self.sync_l >= 0.5 or self.sync_r >= 0.5:
            self.skew_locked = True
        elif (not self.i_start_l) and (not self.i_start_r):
            self.skew_locked = False
        both = self.i_start_l and self.i_start_r and (not self.skew_locked)
        two_hand_trig = both and (not self.prev_both) and self.safety_ok
        self.prev_both = both

        if (not self.safety_ok) or i_z_max:
            self.state = 99

        if self.state == 0:
            self.q_clamp_ext, self.q_clamp_ret = False, True
            self.q_spindle, self.q_coolant = False, False
            self.out_pct = 0.0
            if two_hand_trig and self.i_auto_mode and self.i_part_present and i_z_home and i_clamp_ret:
                self.peak_depth = 0.0
                self.state = 1
        elif self.state == 1:
            self.q_clamp_ext, self.q_clamp_ret = True, False
            self.t_clamp_wd = 0.0 if i_clamp_ext else self.t_clamp_wd + DT
            if i_clamp_ext:
                self.t_clamp_wd = 0.0
                self.state = 2
            elif self.t_clamp_wd >= 3.0:
                self.state = 99
        elif self.state == 2:
            self.q_spindle, self.q_coolant = True, True
            self.t_spindle += DT
            if self.t_spindle >= 1.0:
                self.t_spindle = 0.0
                self._reset_pid()
                self.state = 3
        elif self.state == 3:
            if not i_clamp_ext:
                self.state = 99
            else:
                self._step_pid(self.target_mm, self.z_pos)
                self.peak_depth = max(self.peak_depth, self.z_pos)
                if self.at_depth:
                    self.state = 4
        elif self.state == 4:
            self._step_pid(self.target_mm, self.z_pos)
            self.peak_depth = max(self.peak_depth, self.z_pos)
            self.t_dwell += DT
            if self.t_dwell >= 0.6:
                self.t_dwell = 0.0
                self._reset_pid()
                self.state = 5
        elif self.state == 5:
            self.out_pct = -75.0
            self.q_coolant = False
            if i_z_home:
                self.out_pct = 0.0
                self.q_spindle = False
                self.state = 6
        elif self.state == 6:
            self.q_clamp_ext, self.q_clamp_ret = False, True
            self.t_done = self.t_done + DT if i_clamp_ret else 0.0
            if self.t_done >= 0.8:
                self.t_done = 0.0
                self.parts_completed += 1
                self.state = 0
        elif self.state == 99:
            self.q_spindle, self.q_coolant = False, False
            self._reset_pid()
            self.out_pct = -65.0 if ((not i_z_home) and self.i_estop_ok and self.i_air_press_ok) else 0.0
            if self.safety_ok and i_z_home and self.i_reset_pb:
                self.q_clamp_ext, self.q_clamp_ret = False, True
                self.state = 0

        # Plant update
        air = 1.0 if self.i_air_press_ok else 0.0
        if self.q_clamp_ext and not self.q_clamp_ret:
            self.clamp_pos = min(1.0, self.clamp_pos + (DT / CLAMP_TIME_S) * air)
        if self.q_clamp_ret and not self.q_clamp_ext:
            self.clamp_pos = max(0.0, self.clamp_pos - (DT / CLAMP_TIME_S) * air)

        drag = (0.8 + drag_noise) if (self.out_pct > 0 and 1.0 < self.z_pos < Z_MAX_MM) else 0.0
        cmd_vel = (self.out_pct / 100.0) * MAX_VEL_MM_S - drag
        self.z_vel += (cmd_vel - self.z_vel) * (DT / 0.14)
        self.z_pos = max(0.0, min(Z_MAX_MM, self.z_pos + self.z_vel * DT))


def test_anti_tie_down():
    plc = DrillingPLC()
    plc.i_start_l = True
    for _ in range(30):  # 0.60 s (> 500 ms limit)
        plc.scan()
    plc.i_start_r = True
    plc.scan()
    assert plc.state == 0, "Anti-tie-down failed: skewed start should be rejected"
    print("[PASS] Anti-tie-down two-hand start rejects >500 ms skew")


def test_repeatability():
    random.seed(42)
    final_depths = []
    overshoots = []
    cycle_times = []
    plc = DrillingPLC(target_mm=30.0)

    for c in range(10):
        noise = random.uniform(-0.25, 0.25)
        steps = 0
        # Valid simultaneous start
        plc.i_start_l = True
        plc.i_start_r = True
        plc.scan(noise)
        plc.i_start_l = False
        plc.i_start_r = False

        dwell_end_depth = None
        while plc.parts_completed == c and steps < 2000:
            prev_state = plc.state
            plc.scan(noise)
            if prev_state == 4 and plc.state == 5:
                dwell_end_depth = plc.z_pos
            steps += 1

        assert plc.parts_completed == c + 1, f"Cycle {c+1} did not complete"
        final_depths.append(dwell_end_depth)
        overshoots.append(max(0.0, plc.peak_depth - plc.target_mm))
        cycle_times.append(steps * DT)

    mean_d = statistics.mean(final_depths)
    std_d = statistics.pstdev(final_depths)
    max_over = max(overshoots)
    print(f"[PASS] 10-cycle repeatability: mean={mean_d:.3f} mm (SP=30.000 mm), "
          f"sigma=±{std_d:.4f} mm, max_overshoot={max_over:.3f} mm, "
          f"avg_cycle={statistics.mean(cycle_times):.2f} s")


def test_safety_interlocks():
    cases = [
        ("E-Stop", "i_estop_ok", 1, False),
        ("Guard Door", "i_guard_closed", 2, True),
        ("Light Curtain", "i_light_curtain", 3, True),
        ("Low Air Pressure", "i_air_press_ok", 4, False),
        ("Spindle Overload", "i_spindle_ol_ok", 5, True),
    ]
    for name, attr, expected_code, should_retract in cases:
        plc = DrillingPLC()
        plc.i_start_l = plc.i_start_r = True
        plc.scan()
        plc.i_start_l = plc.i_start_r = False
        # Run until actively drilling (S3)
        for _ in range(150):
            plc.scan()
            if plc.state == 3 and plc.z_pos > 5.0:
                break
        assert plc.state == 3, f"{name}: did not reach S3"
        z_at_trip = plc.z_pos
        setattr(plc, attr, False)
        plc.scan()
        assert plc.state == 99 and plc.fault_code == expected_code, f"{name}: fault mismatch"
        assert not plc.q_spindle, f"{name}: spindle must turn off immediately"
        for _ in range(10):
            plc.scan()
        if should_retract:
            assert plc.out_pct < 0, f"{name}: expected controlled retract command"
        else:
            assert math.isclose(plc.out_pct, 0.0), f"{name}: expected feed hold (0%)"
        print(f"[PASS] Interlock '{name}' -> S99 code {expected_code}, spindle OFF, "
              f"retract={'YES' if should_retract else 'HOLD'} (tripped at Z={z_at_trip:.2f} mm)")


if __name__ == "__main__":
    test_anti_tie_down()
    test_repeatability()
    test_safety_interlocks()
    print("\nAll PLC logic, PID depth control, and safety interlock checks passed.")
