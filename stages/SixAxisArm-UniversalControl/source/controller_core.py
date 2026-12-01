"""Standalone Python 500 Hz Control Core mirroring C++17 SixAxisControllerCore."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from kinematics_dynamics import SixAxisURDFModel


@dataclass
class ProtectionConfig:
    undervoltage_v: float = 18.0
    undervoltage_samples: int = 5
    full_torque_v: float = 19.0
    brownout_brake_v: float = 22.0
    brownout_samples: int = 3
    brake_hold_off_s: float = 0.060
    dt: float = 0.002
    fail_safe: bool = True
    recovery_bus_v: float = 22.5
    recovery_samples: int = 15
    pre_torque_hold_s: float = 0.060


@dataclass
class SupervisorConfig:
    dt: float = 0.002
    home_motion_s: float = 1.15
    home_angle_tol_rad: float = math.radians(0.35)
    home_rate_tol_rads: float = math.radians(2.5)
    stable_dwell_s: float = 0.08
    home_timeout_s: float = 3.0
    grip_normal_each_n: float = 2.0
    released_normal_each_n: float = 0.25
    supported_table_normal_n: float = 0.65
    contact_confirm_timeout_s: float = 0.55
    lost_grip_tol_s: float = 0.02
    power_cut_task_time_s: float = 4.05
    healthy_bus_v: float = 22.5
    marks: tuple[float, ...] = (1.65, 2.65, 3.85, 5.35, 7.15, 7.78, 8.90)
    brake_release_settle_s: float = 0.040
    blend_to_path_s: float = 0.40
    recovery_speed_scale: float = 0.75
    return_home_s: float = 1.30
    recovery_bus_v: float = 22.5
    payload_kg: float = 0.120
    use_realizable_contact: bool = False
    grip_pos_min_m: float = 0.004
    grip_pos_max_m: float = 0.013
    grip_torque_min_nm: float = 0.006
    grip_open_pos_m: float = 0.0015


class DriverProtection:
    def __init__(self, cfg: ProtectionConfig | None = None) -> None:
        self.cfg = cfg or ProtectionConfig()
        self.reset()

    def reset(self) -> None:
        self.low_count = 0
        self.brownout_count = 0
        self.good_bus_count = 0
        self.bus_fault = False
        self.brownout_latched = False
        self.hold_timer = 0.0
        self.reenergizing = False
        self.pre_torque_timer = 0.0
        self.encoder_fault = [False] * 7
        self.enc_hold_latched = False
        self.enc_hold_timer = 0.0
        self.enc_cutoff = False
        self.estop_latched = False
        self.estop_hold_timer = 0.0
        self.estop_cutoff = False

    def step(
        self,
        voltage: float,
        requests: list[bool],
        healthy: list[bool],
        fault_reset: bool,
        estop: bool = False,
    ) -> dict:
        c = self.cfg
        v_valid = math.isfinite(voltage)
        v_eff = voltage if v_valid else 0.0

        if not v_valid:
            self.low_count = c.undervoltage_samples
            self.good_bus_count = 0
            self.brownout_count = c.brownout_samples
            self.brownout_latched = c.fail_safe
            self.bus_fault = True
            self.reenergizing = False
            self.pre_torque_timer = 0.0
        else:
            self.low_count = min(self.low_count + 1, c.undervoltage_samples) if v_eff < c.undervoltage_v else 0

            if c.fail_safe:
                self.good_bus_count = min(self.good_bus_count + 1, c.recovery_samples) if v_eff >= c.recovery_bus_v else 0
                self.brownout_count = min(self.brownout_count + 1, c.brownout_samples) if v_eff < c.brownout_brake_v else 0
                if not self.brownout_latched and self.brownout_count >= c.brownout_samples:
                    self.brownout_latched = True
                    self.hold_timer = 0.0
                elif self.brownout_latched:
                    self.hold_timer += c.dt
                self.bus_fault = (
                    self.bus_fault
                    or (self.low_count >= c.undervoltage_samples)
                    or (self.brownout_latched and self.hold_timer + 1e-10 >= c.brake_hold_off_s)
                )
            else:
                self.brownout_latched = False
                self.hold_timer = 0.0
                self.good_bus_count = 0
                self.reenergizing = False
                self.pre_torque_timer = 0.0
                self.bus_fault = self.bus_fault or (self.low_count >= c.undervoltage_samples)

        for i in range(7):
            if not healthy[i]:
                self.encoder_fault[i] = True

        any_enc = any(self.encoder_fault)
        if c.fail_safe:
            if any_enc:
                if not self.enc_hold_latched:
                    self.enc_hold_latched = True
                    self.enc_hold_timer = 0.0
                else:
                    self.enc_hold_timer += c.dt
                self.enc_cutoff = self.enc_cutoff or (self.enc_hold_timer + 1e-10 >= c.brake_hold_off_s)
            else:
                self.enc_hold_latched = False
                self.enc_hold_timer = 0.0
                self.enc_cutoff = False

            if not self.estop_latched and estop:
                self.estop_latched = True
                self.estop_hold_timer = 0.0
            elif self.estop_latched:
                self.estop_hold_timer += c.dt
            self.estop_cutoff = self.estop_cutoff or (self.estop_latched and self.estop_hold_timer + 1e-10 >= c.brake_hold_off_s)
        else:
            self.enc_hold_latched = False
            self.enc_hold_timer = 0.0
            self.enc_cutoff = False
            self.estop_latched = False
            self.estop_hold_timer = 0.0
            self.estop_cutoff = False

        just_reenergized = False
        if c.fail_safe and fault_reset and (self.bus_fault or self.brownout_latched or any_enc or self.estop_latched):
            if v_valid and self.good_bus_count >= c.recovery_samples and all(healthy) and all(requests) and not estop:
                self.bus_fault = False
                self.brownout_latched = False
                self.brownout_count = 0
                self.low_count = 0
                self.hold_timer = 0.0
                self.encoder_fault = [False] * 7
                any_enc = False
                self.enc_hold_latched = False
                self.enc_hold_timer = 0.0
                self.enc_cutoff = False
                self.estop_latched = False
                self.estop_hold_timer = 0.0
                self.estop_cutoff = False
                self.reenergizing = True
                self.pre_torque_timer = 0.0
                just_reenergized = True

        if c.fail_safe and self.reenergizing and not just_reenergized:
            if self.brownout_latched or self.bus_fault or any_enc or self.estop_latched or not all(requests):
                self.reenergizing = False
                self.pre_torque_timer = 0.0
            else:
                self.pre_torque_timer += c.dt
                if self.pre_torque_timer + 1e-10 >= c.pre_torque_hold_s:
                    self.reenergizing = False

        enabled = [
            bool(requests[i] and not self.encoder_fault[i] and not self.bus_fault and not self.enc_cutoff and not self.estop_cutoff)
            for i in range(7)
        ]
        denom = max(c.full_torque_v - c.undervoltage_v, 1e-6)
        derate = min(1.0, max(0.0, (v_eff - c.undervoltage_v) / denom)) if v_valid else 0.0
        brake_release = (
            (not self.brownout_latched and not self.bus_fault and not any_enc and not self.estop_latched and not self.reenergizing and all(requests))
            if c.fail_safe
            else enabled[1]
        )
        return {
            "enabled": enabled,
            "derate": derate,
            "undervoltage": self.bus_fault,
            "encoder_latched": list(self.encoder_fault),
            "brake_release": brake_release,
            "brownout": self.brownout_latched,
        }


@dataclass
class ControlConfig:
    kp: tuple[float, ...] = (100.0, 170.0, 130.0, 40.0, 42.0, 24.0)
    kd: tuple[float, ...] = (2.8, 4.5, 3.0, 0.65, 0.75, 0.40)
    tau_limit_nm: tuple[float, ...] = (2.128, 5.985, 3.000, 0.261, 1.218, 0.220)
    grip_close_n: float = 7.0
    grip_open_n: float = 3.0
    enable_droop_comp: bool = True
    nominal_reach_m: float = 0.278


def quintic_spline(q_start: np.ndarray, q_goal: np.ndarray, s: float, dur: float) -> tuple[np.ndarray, np.ndarray]:
    sc = min(1.0, max(0.0, float(s)))
    u = sc * sc * sc * (10.0 + sc * (-15.0 + 6.0 * sc))
    du = (30.0 * sc * sc * (1.0 - sc) * (1.0 - sc) / dur) if dur > 1e-6 else 0.0
    diff = q_goal - q_start
    return q_start + u * diff, du * diff


def b2_droop_z_comp_m(reach_m: float, payload_kg: float) -> float:
    slope_m_per_kg = 0.0004233 / 0.120
    return slope_m_per_kg * payload_kg * (max(0.0, float(reach_m)) / 0.355)


class SafetySupervisor:
    def __init__(self, cfg: SupervisorConfig | None = None) -> None:
        self.cfg = cfg or SupervisorConfig()
        self.home = np.zeros(6, dtype=np.float64)
        self.home_start = np.zeros(6, dtype=np.float64)
        self.has_home_start = False
        self.task_t = np.zeros(0, dtype=np.float64)
        self.task_q = np.zeros((0, 6), dtype=np.float64)
        self.reset()

    def set_home(self, home: np.ndarray) -> None:
        self.home = np.asarray(home, dtype=np.float64).reshape(6)

    def set_home_start(self, start: np.ndarray) -> None:
        self.home_start = np.asarray(start, dtype=np.float64).reshape(6)
        self.has_home_start = True

    def set_task_path(self, task_t: np.ndarray, task_q: np.ndarray) -> None:
        self.task_t = np.asarray(task_t, dtype=np.float64)
        self.task_q = np.asarray(task_q, dtype=np.float64)

    def sample_q_dq(self, tc: float) -> tuple[np.ndarray, np.ndarray]:
        n = len(self.task_t)
        if n == 0:
            return np.zeros(6), np.zeros(6)
        if n == 1 or tc <= self.task_t[0]:
            return self.task_q[0].copy(), np.zeros(6)
        if tc >= self.task_t[-1]:
            return self.task_q[-1].copy(), np.zeros(6)
        hi = int(np.searchsorted(self.task_t, tc, side="left"))
        if hi == 0:
            hi = 1
        lo = hi - 1
        span = float(self.task_t[hi] - self.task_t[lo])
        alpha = ((tc - float(self.task_t[lo])) / span) if span > 1e-12 else 0.0
        diff = self.task_q[hi] - self.task_q[lo]
        q_out = self.task_q[lo] + alpha * diff
        dq_out = (diff / span) if span > 1e-12 else np.zeros(6)
        return q_out, dq_out

    def reset(self) -> None:
        self.phase = 0
        self.h = 0.0
        self.t = 0.0
        self.use_task = False
        self.full_grip = False
        self.ready_code = False
        self.failure = 0
        self.cut = False
        self.prev = [False] * 5
        self.dwell = 0.0
        self.timeout = 0.0
        self.lost = 0.0
        self.r_mode = 0
        self.r_start = np.zeros(6)
        self.r_goal = np.zeros(6)
        self.r_s = 0.0
        self.r_dur = 0.0
        self.r_ff = 0.0
        self.clear_elec_active = False

    def step(
        self,
        keys: list[bool],
        actual: np.ndarray,
        speed: np.ndarray,
        hand1_n: float,
        hand2_n: float,
        table_n: float,
        prot: dict,
        voltage: float,
        enc_healthy: list[bool],
        grip_pos_m: float = 0.0,
        grip_torque_nm: float = 0.0,
    ) -> dict:
        c = self.cfg
        dt = c.dt
        rise = [keys[i] and not self.prev[i] for i in range(5)]
        self.prev = list(keys)
        if not keys[4]:
            self.cut = False

        actual_finite = bool(np.all(np.isfinite(actual)))
        all_finite = bool(
            actual_finite
            and np.all(np.isfinite(speed))
            and math.isfinite(voltage)
            and math.isfinite(hand1_n)
            and math.isfinite(hand2_n)
            and math.isfinite(table_n)
            and math.isfinite(grip_pos_m)
            and math.isfinite(grip_torque_nm)
        )
        safe_actual = actual.copy() if actual_finite else np.zeros(6, dtype=np.float64)

        def latch_fault_200(code: int) -> None:
            self.failure = code
            self.phase = 200
            self.ready_code = False
            self.clear_elec_active = False
            self.r_mode = 2
            self.r_start = safe_actual.copy()
            self.r_goal = safe_actual.copy()
            self.r_s = 0.0
            self.r_dur = 0.0

        on = all(prot["enabled"])
        enc_ok = all(enc_healthy)
        power_ok = all_finite and on and (voltage >= c.healthy_bus_v) and not prot["undervoltage"] and not prot["brownout"] and enc_ok
        if c.use_realizable_contact:
            part_held = (c.grip_pos_min_m <= grip_pos_m <= c.grip_pos_max_m) and (abs(grip_torque_nm) >= c.grip_torque_min_nm)
            part_released = grip_pos_m <= c.grip_open_pos_m
        else:
            part_held = min(hand1_n, hand2_n) >= c.grip_normal_each_n
            part_released = max(hand1_n, hand2_n) <= c.released_normal_each_n and table_n >= c.supported_table_normal_n
        stationary = bool(all_finite and np.all(np.abs(actual - self.home) <= c.home_angle_tol_rad) and np.all(np.abs(speed) <= c.home_rate_tol_rads))

        reset_accepted = False
        rejected_cycle = bool(rise[1] and (self.phase != 20 or not power_ok or keys[2]))

        if not all_finite:
            if self.phase != 200:
                latch_fault_200(4)
        elif self.phase not in (200, 210) and (not on or prot["brownout"] or not enc_ok):
            latch_fault_200(4)
        elif self.phase != 200 and keys[2]:
            latch_fault_200(1)
        elif self.phase == 0:
            self.r_mode = 0
            self.r_ff = 0.0
            self.clear_elec_active = False
            if rise[0] and power_ok:
                self.phase = 10
                self.dwell = 0.0
                self.timeout = 0.0
        elif self.phase == 10:
            self.r_mode = 0
            self.r_ff = 0.0
            self.h = min(c.home_motion_s, self.h + dt)
            self.timeout += dt
            self.dwell = (self.dwell + dt) if (self.h >= c.home_motion_s and stationary) else 0.0
            if self.dwell >= c.stable_dwell_s:
                self.phase = 20
                self.ready_code = True
            elif self.timeout >= c.home_timeout_s:
                latch_fault_200(6)
        elif self.phase == 20:
            self.r_mode = 0
            self.r_ff = 0.0
            if rise[1] and power_ok:
                self.phase = 30
                self.use_task = True
                self.r_mode = 1
                self.t = 0.0
                self.dwell = 0.0
                self.timeout = 0.0
        elif self.phase == 30:
            self.r_mode = 1
            self.r_ff = 0.0
            self.t = min(c.marks[0], self.t + dt)
            if self.t >= c.marks[0]:
                self.phase = 40
                self.full_grip = True
        elif self.phase == 40:
            self.r_mode = 1
            self.r_ff = 0.0
            self.t = min(c.marks[1], self.t + dt)
            self.dwell = (self.dwell + dt) if part_held else 0.0
            if self.t >= c.marks[1]:
                self.timeout += dt
                if self.dwell >= c.stable_dwell_s:
                    self.phase = 50
                    self.dwell = 0.0
                    self.timeout = 0.0
                    self.lost = 0.0
                elif self.timeout >= c.contact_confirm_timeout_s:
                    self.full_grip = not part_released
                    latch_fault_200(2)
        elif 50 <= self.phase <= 70:
            self.r_mode = 1
            self.r_ff = 1.0 if part_held else 0.0
            self.lost = 0.0 if part_held else (self.lost + dt)
            if self.lost >= c.lost_grip_tol_s:
                latch_fault_200(3)
            elif self.phase == 50:
                self.t = min(c.marks[2], self.t + dt)
                if self.t >= c.marks[2]:
                    self.phase = 60
            elif self.phase == 60:
                self.t = min(c.marks[3], self.t + dt)
                if keys[4] and self.t >= c.power_cut_task_time_s:
                    self.cut = True
                if self.t >= c.marks[3]:
                    self.phase = 70
            else:
                self.t = min(c.marks[4], self.t + dt)
                if self.t >= c.marks[4]:
                    self.phase = 80
                    self.dwell = 0.0
                    self.timeout = 0.0
        elif self.phase == 80:
            self.r_mode = 1
            self.r_ff = 0.0
            self.t = min(c.marks[5], self.t + dt)
            self.dwell = (self.dwell + dt) if part_released else 0.0
            if self.t >= c.marks[5]:
                self.timeout += dt
                if self.dwell >= c.stable_dwell_s:
                    self.phase = 90
                elif self.timeout >= c.contact_confirm_timeout_s:
                    latch_fault_200(5)
        elif self.phase == 90:
            self.r_mode = 1
            self.r_ff = 0.0
            self.t = min(c.marks[6], self.t + dt)
            if self.t >= c.marks[6]:
                self.phase = 100
        elif self.phase == 100:
            self.r_mode = 1
            self.r_ff = 0.0
        elif self.phase == 200:
            if self.r_mode != 2 or self.r_dur > 0.0:
                self.r_mode = 2
                self.r_start = safe_actual.copy()
                self.r_goal = safe_actual.copy()
                self.r_s = 0.0
                self.r_dur = 0.0
            self.r_ff = 1.0 if part_held else 0.0
            if rise[3] and not any(keys[:3]) and all_finite:
                bus_healthy = voltage >= c.recovery_bus_v and enc_ok
                needs_clear = (
                    not on or prot["undervoltage"] or prot["brownout"] or (self.failure == 4) or not prot["brake_release"]
                )
                if self.failure == 1 and power_ok and stationary and part_released and prot["brake_release"]:
                    self.phase = 0
                    self.failure = 0
                    self.ready_code = False
                    self.use_task = False
                    self.full_grip = False
                    self.h = c.home_motion_s
                    self.t = 0.0
                    self.r_mode = 0
                    self.r_ff = 0.0
                    reset_accepted = True
                elif bus_healthy:
                    reset_accepted = True
                    self.ready_code = False
                    self.dwell = 0.0
                    self.timeout = 0.0
                    self.lost = 0.0
                    if needs_clear:
                        self.clear_elec_active = True
                        self.r_mode = 2
                        self.r_start = actual.copy()
                        self.r_goal = actual.copy()
                        self.r_s = 0.0
                        self.r_dur = 0.0
                        self.full_grip = part_held
                        self.r_ff = 1.0 if part_held else 0.0
                        self.phase = 210
                    elif part_held and self.use_task and c.marks[1] <= self.t < c.marks[4]:
                        self.r_mode = 2
                        self.r_start = actual.copy()
                        self.r_goal = np.array([np.interp(self.t, self.task_t, self.task_q[:, k]) for k in range(6)])
                        self.r_s = 0.0
                        self.r_dur = c.blend_to_path_s
                        self.full_grip = True
                        self.r_ff = 1.0
                        self.phase = 215
                    else:
                        self.r_mode = 2
                        self.r_start = actual.copy()
                        self.r_goal = self.home.copy()
                        self.r_s = 0.0
                        self.r_dur = c.return_home_s
                        self.full_grip = False
                        self.r_ff = 0.0
                        self.timeout = 0.0
                        self.phase = 240
        elif self.phase == 210:
            self.timeout += dt
            if not enc_ok or voltage < c.recovery_bus_v - 1.5:
                self.clear_elec_active = False
                latch_fault_200(4)
            else:
                if on and not prot["undervoltage"] and not prot["brownout"] and prot["brake_release"]:
                    self.clear_elec_active = False
                    self.dwell += dt
                else:
                    self.dwell = 0.0
                if self.dwell >= c.brake_release_settle_s:
                    self.dwell = 0.0
                    self.timeout = 0.0
                    self.lost = 0.0
                    if part_held and self.use_task and c.marks[1] <= self.t < c.marks[4]:
                        self.r_mode = 2
                        self.r_start = actual.copy()
                        self.r_goal = np.array([np.interp(self.t, self.task_t, self.task_q[:, k]) for k in range(6)])
                        self.r_s = 0.0
                        self.r_dur = c.blend_to_path_s
                        self.full_grip = True
                        self.r_ff = 1.0
                        self.phase = 215
                    elif stationary and part_released:
                        self.phase = 0
                        self.failure = 0
                        self.use_task = False
                        self.full_grip = False
                        self.h = c.home_motion_s
                        self.t = 0.0
                        self.r_mode = 0
                        self.r_ff = 0.0
                    else:
                        self.r_mode = 2
                        self.r_start = actual.copy()
                        self.r_goal = self.home.copy()
                        self.r_s = 0.0
                        self.r_dur = c.return_home_s
                        self.full_grip = False
                        self.r_ff = 0.0
                        self.timeout = 0.0
                        self.phase = 240
                elif self.timeout >= 0.60:
                    self.clear_elec_active = False
                    latch_fault_200(4)
        elif self.phase == 215:
            self.r_mode = 2
            self.r_ff = 1.0
            self.r_s = min(1.0, self.r_s + dt / self.r_dur) if self.r_dur > 1e-6 else 1.0
            self.lost = 0.0 if part_held else (self.lost + dt)
            if self.lost >= max(c.lost_grip_tol_s, 0.04):
                latch_fault_200(3)
            elif self.r_s >= 1.0:
                self.r_mode = 3
                self.r_ff = 1.0
                self.lost = 0.0
                self.phase = 220
        elif self.phase == 220:
            self.r_mode = 3
            self.r_ff = 1.0
            self.lost = 0.0 if part_held else (self.lost + dt)
            if self.lost >= max(c.lost_grip_tol_s, 0.04):
                latch_fault_200(3)
            else:
                self.t = min(c.marks[4], self.t + c.recovery_speed_scale * dt)
                if self.t >= c.marks[4]:
                    self.phase = 230
                    self.dwell = 0.0
                    self.timeout = 0.0
        elif self.phase == 230:
            self.r_mode = 3
            self.r_ff = 0.0
            self.full_grip = False
            self.t = min(c.marks[5], self.t + c.recovery_speed_scale * dt)
            self.dwell = (self.dwell + dt) if part_released else 0.0
            if self.t >= c.marks[5]:
                self.timeout += dt
                if self.dwell >= c.stable_dwell_s:
                    self.phase = 235
                elif self.timeout >= c.contact_confirm_timeout_s:
                    latch_fault_200(5)
        elif self.phase == 235:
            self.r_mode = 3
            self.r_ff = 0.0
            self.t = min(c.marks[6], self.t + c.recovery_speed_scale * dt)
            if self.t >= c.marks[6]:
                self.r_mode = 2
                self.r_start = actual.copy()
                self.r_goal = self.home.copy()
                self.r_s = 0.0
                self.r_dur = c.return_home_s
                self.dwell = 0.0
                self.timeout = 0.0
                self.phase = 240
        elif self.phase == 240:
            self.r_mode = 2
            self.r_ff = 0.0
            self.full_grip = False
            self.r_s = min(1.0, self.r_s + dt / self.r_dur) if self.r_dur > 1e-6 else 1.0
            self.timeout += dt
            self.dwell = (self.dwell + dt) if (self.r_s >= 1.0 and stationary) else 0.0
            if self.dwell >= c.stable_dwell_s:
                self.phase = 0
                self.failure = 0
                self.ready_code = False
                self.use_task = False
                self.full_grip = False
                self.h = c.home_motion_s
                self.t = 0.0
                self.r_mode = 0
                self.r_s = 0.0
                self.r_dur = 0.0
                self.r_ff = 0.0
                self.timeout = 0.0
            elif self.timeout >= c.home_timeout_s:
                latch_fault_200(6)

        release_active = bool(
            self.phase in (80, 90, 100, 230, 235, 240)
            or (self.phase == 200 and self.failure == 2 and not self.full_grip)
            or (self.phase == 210 and not self.full_grip and self.use_task)
        )
        return {
            "state": self.phase,
            "home_clock": self.h,
            "task_clock": self.t,
            "disconnect": self.cut,
            "fault": self.failure,
            "homed": self.ready_code,
            "rejected_cycle": rejected_cycle,
            "reset_accepted": reset_accepted,
            "release_active": release_active,
            "grip_allowed": self.full_grip,
            "clear_electrical": self.clear_elec_active,
            "ref_mode": self.r_mode,
            "q_start": self.r_start.copy(),
            "q_goal": self.r_goal.copy(),
            "spline_s": self.r_s,
            "spline_dur": self.r_dur,
            "held_for_ff": self.r_ff,
        }


class SixAxisControllerCore:
    def __init__(self, urdf_path: str | Path, sup_cfg: SupervisorConfig | None = None, ctrl_cfg: ControlConfig | None = None) -> None:
        self.urdf = SixAxisURDFModel(urdf_path)
        self.prot = DriverProtection()
        self.sup = SafetySupervisor(sup_cfg)
        self.ctrl = ctrl_cfg or ControlConfig()
        self.clear_elec_delayed = False
        self.payload_kg = self.sup.cfg.payload_kg

    def configure(self, home: np.ndarray, task_t: np.ndarray, task_q: np.ndarray) -> None:
        self.sup.set_home(home)
        self.sup.set_task_path(task_t, task_q)

    def set_home_start(self, start: np.ndarray) -> None:
        self.sup.set_home_start(start)

    def set_payload_kg(self, payload_kg: float) -> None:
        self.payload_kg = max(0.0, float(payload_kg))

    def set_track_b_40to1(self) -> None:
        lims = list(self.ctrl.tau_limit_nm)
        lims[1] = 7.661
        self.ctrl.tau_limit_nm = tuple(lims)

    def reset(self) -> None:
        self.prot.reset()
        self.sup.reset()
        self.clear_elec_delayed = False

    def step(
        self,
        commands: list[bool],
        actual_q: np.ndarray,
        actual_dq: np.ndarray,
        jaw1_n: float,
        jaw2_n: float,
        table_n: float,
        bus_v: float,
        enc_healthy: list[bool],
        grip_pos_m: float = 0.0,
        grip_torque_nm: float = 0.0,
        inject_power_cut: bool = False,
    ) -> dict:
        eff_cmds = list(commands)
        if inject_power_cut:
            eff_cmds[4] = True
        p_out = self.prot.step(bus_v, [True] * 7, enc_healthy, self.clear_elec_delayed, bool(eff_cmds[2]))
        s_out = self.sup.step(
            eff_cmds, actual_q, actual_dq, jaw1_n, jaw2_n, table_n,
            p_out, bus_v, enc_healthy, grip_pos_m, grip_torque_nm,
        )
        self.clear_elec_delayed = s_out["clear_electrical"]
        en_mask = sum((1 << j) for j in range(7) if p_out["enabled"][j])

        if s_out["ref_mode"] == 1:
            q_ref, dq_ref = self.sup.sample_q_dq(s_out["task_clock"])
        elif s_out["ref_mode"] == 2:
            q_ref, dq_ref = quintic_spline(s_out["q_start"], s_out["q_goal"], s_out["spline_s"], s_out["spline_dur"])
        elif s_out["ref_mode"] == 3:
            q_ref, dq_ref = self.sup.sample_q_dq(s_out["task_clock"])
            dq_ref = dq_ref * self.sup.cfg.recovery_speed_scale
        else:
            h_dur = max(self.sup.cfg.home_motion_s, 1e-6)
            h_start = self.sup.home_start if self.sup.has_home_start else self.sup.home
            q_ref, dq_ref = quintic_spline(h_start, self.sup.home, s_out["home_clock"] / h_dur, h_dur)

        droop_z_comp_m = (
            b2_droop_z_comp_m(self.ctrl.nominal_reach_m, self.payload_kg * s_out["held_for_ff"])
            if self.ctrl.enable_droop_comp else 0.0
        )
        grav_ff = self.urdf.gravity_torque(actual_q, payload_kg=self.payload_kg * s_out["held_for_ff"])
        tau_cmd = np.zeros(6, dtype=np.float64)
        for j in range(6):
            if p_out["enabled"][j] and math.isfinite(float(actual_q[j])) and math.isfinite(float(actual_dq[j])):
                raw = float(grav_ff[j]) + self.ctrl.kp[j] * (float(q_ref[j]) - float(actual_q[j])) + self.ctrl.kd[j] * (float(dq_ref[j]) - float(actual_dq[j]))
                lim = self.ctrl.tau_limit_nm[j]
                tau_cmd[j] = min(lim, max(-lim, raw))
        grip_cmd = (
            (-self.ctrl.grip_open_n if s_out["release_active"] else (self.ctrl.grip_close_n if s_out["grip_allowed"] else 0.0))
            if p_out["enabled"][6] else 0.0
        )
        return {
            "prot": p_out,
            "sup": s_out,
            "enabled_mask": en_mask,
            "gravity_ff_nm": grav_ff,
            "q_ref_rad": q_ref,
            "dq_ref_rad_s": dq_ref,
            "tau_cmd_nm": tau_cmd,
            "grip_cmd_n": grip_cmd,
            "droop_z_comp_m": droop_z_comp_m,
        }
