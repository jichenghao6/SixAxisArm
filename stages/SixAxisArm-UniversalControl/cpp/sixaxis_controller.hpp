#pragma once
/**
 * @file sixaxis_controller.hpp
 * @brief Standalone, zero-dependency 500 Hz C++17 real-time control & safety core for SixAxisArm.
 *
 * Consolidates Phase 1 (Route B) safety thresholds & elastic compliance compensation with
 * Phase 2 (Route C) DriverProtection, 18-state SafetySupervisor, and analytical 6-DOF gravity FF.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace sixaxis {

using Vec3 = std::array<double, 3>;
using Vec6 = std::array<double, 6>;
using Vec7 = std::array<double, 7>;
using Vec5b = std::array<bool, 5>;
using Vec7b = std::array<bool, 7>;
using Mat3 = std::array<std::array<double, 3>, 3>;

struct ProtectionConfig {
    double undervoltage_v = 18.0;
    int undervoltage_samples = 5;
    double full_torque_v = 19.0;
    double brownout_brake_v = 22.0;
    int brownout_samples = 3;
    double brake_hold_off_s = 0.060;
    double dt = 0.002;
    bool fail_safe = true;
    double recovery_bus_v = 22.5;
    int recovery_samples = 15;
    double pre_torque_hold_s = 0.060;
};

struct ProtectionState {
    Vec7b enabled{true, true, true, true, true, true, true};
    double derate = 1.0;
    bool undervoltage = false;
    Vec7b encoder_latched{false, false, false, false, false, false, false};
    bool brake_release = true;
    bool brownout = false;
};

class DriverProtection {
public:
    explicit DriverProtection(const ProtectionConfig& cfg = ProtectionConfig()) : cfg_(cfg) {}

    void reset() {
        low_count_ = 0;
        brownout_count_ = 0;
        good_bus_count_ = 0;
        bus_fault_ = false;
        brownout_latched_ = false;
        hold_timer_ = 0.0;
        reenergizing_ = false;
        pre_torque_timer_ = 0.0;
        encoder_fault_.fill(false);
        enc_hold_latched_ = false;
        enc_hold_timer_ = 0.0;
        enc_cutoff_ = false;
        estop_latched_ = false;
        estop_hold_timer_ = 0.0;
        estop_cutoff_ = false;
    }

    ProtectionState step(double voltage, const Vec7b& requests, const Vec7b& healthy, bool fault_reset, bool estop = false) {
        const bool v_valid = std::isfinite(voltage);
        const double v_eff = v_valid ? voltage : 0.0;

        if (!v_valid) {
            low_count_ = cfg_.undervoltage_samples;
            good_bus_count_ = 0;
            brownout_count_ = cfg_.brownout_samples;
            brownout_latched_ = cfg_.fail_safe;
            bus_fault_ = true;
            reenergizing_ = false;
            pre_torque_timer_ = 0.0;
        } else {
            if (v_eff < cfg_.undervoltage_v) {
                low_count_ = std::min(low_count_ + 1, cfg_.undervoltage_samples);
            } else {
                low_count_ = 0;
            }

            if (cfg_.fail_safe) {
                if (v_eff >= cfg_.recovery_bus_v) {
                    good_bus_count_ = std::min(good_bus_count_ + 1, cfg_.recovery_samples);
                } else {
                    good_bus_count_ = 0;
                }

                if (v_eff < cfg_.brownout_brake_v) {
                    brownout_count_ = std::min(brownout_count_ + 1, cfg_.brownout_samples);
                } else {
                    brownout_count_ = 0;
                }

                if (!brownout_latched_ && brownout_count_ >= cfg_.brownout_samples) {
                    brownout_latched_ = true;
                    hold_timer_ = 0.0;
                } else if (brownout_latched_) {
                    hold_timer_ += cfg_.dt;
                }
                bus_fault_ = bus_fault_ || (low_count_ >= cfg_.undervoltage_samples) ||
                             (brownout_latched_ && hold_timer_ + 1e-10 >= cfg_.brake_hold_off_s);
            } else {
                brownout_latched_ = false;
                hold_timer_ = 0.0;
                good_bus_count_ = 0;
                reenergizing_ = false;
                pre_torque_timer_ = 0.0;
                bus_fault_ = bus_fault_ || (low_count_ >= cfg_.undervoltage_samples);
            }
        }

        bool any_enc_fault = false;
        bool all_healthy = true;
        bool all_requests = true;
        for (int i = 0; i < 7; ++i) {
            if (!healthy[i]) encoder_fault_[i] = true;
            if (encoder_fault_[i]) any_enc_fault = true;
            if (!healthy[i]) all_healthy = false;
            if (!requests[i]) all_requests = false;
        }

        if (cfg_.fail_safe) {
            if (any_enc_fault) {
                if (!enc_hold_latched_) {
                    enc_hold_latched_ = true;
                    enc_hold_timer_ = 0.0;
                } else {
                    enc_hold_timer_ += cfg_.dt;
                }
                enc_cutoff_ = enc_cutoff_ || (enc_hold_timer_ + 1e-10 >= cfg_.brake_hold_off_s);
            } else {
                enc_hold_latched_ = false;
                enc_hold_timer_ = 0.0;
                enc_cutoff_ = false;
            }

            if (!estop_latched_ && estop) {
                estop_latched_ = true;
                estop_hold_timer_ = 0.0;
            } else if (estop_latched_) {
                estop_hold_timer_ += cfg_.dt;
            }
            estop_cutoff_ = estop_cutoff_ || (estop_latched_ && estop_hold_timer_ + 1e-10 >= cfg_.brake_hold_off_s);
        } else {
            enc_hold_latched_ = false;
            enc_hold_timer_ = 0.0;
            enc_cutoff_ = false;
            estop_latched_ = false;
            estop_hold_timer_ = 0.0;
            estop_cutoff_ = false;
        }

        bool just_reenergized = false;
        if (cfg_.fail_safe && fault_reset && (bus_fault_ || brownout_latched_ || any_enc_fault || estop_latched_)) {
            if (v_valid && good_bus_count_ >= cfg_.recovery_samples && all_healthy && all_requests && !estop) {
                bus_fault_ = false;
                brownout_latched_ = false;
                brownout_count_ = 0;
                low_count_ = 0;
                hold_timer_ = 0.0;
                encoder_fault_.fill(false);
                any_enc_fault = false;
                enc_hold_latched_ = false;
                enc_hold_timer_ = 0.0;
                enc_cutoff_ = false;
                estop_latched_ = false;
                estop_hold_timer_ = 0.0;
                estop_cutoff_ = false;
                reenergizing_ = true;
                pre_torque_timer_ = 0.0;
                just_reenergized = true;
            }
        }

        if (cfg_.fail_safe && reenergizing_ && !just_reenergized) {
            if (brownout_latched_ || bus_fault_ || any_enc_fault || estop_latched_ || !all_requests) {
                reenergizing_ = false;
                pre_torque_timer_ = 0.0;
            } else {
                pre_torque_timer_ += cfg_.dt;
                if (pre_torque_timer_ + 1e-10 >= cfg_.pre_torque_hold_s) {
                    reenergizing_ = false;
                }
            }
        }

        ProtectionState out;
        for (int i = 0; i < 7; ++i) {
            out.enabled[i] = requests[i] && !encoder_fault_[i] && !bus_fault_ && !enc_cutoff_ && !estop_cutoff_;
        }
        const double denom = std::max(cfg_.full_torque_v - cfg_.undervoltage_v, 1e-6);
        out.derate = v_valid ? std::min(1.0, std::max(0.0, (v_eff - cfg_.undervoltage_v) / denom)) : 0.0;
        out.undervoltage = bus_fault_;
        out.encoder_latched = encoder_fault_;
        if (cfg_.fail_safe) {
            out.brake_release =
                !brownout_latched_ && !bus_fault_ && !any_enc_fault && !estop_latched_ && !reenergizing_ && all_requests;
        } else {
            out.brake_release = out.enabled[1];
        }
        out.brownout = brownout_latched_;
        return out;
    }

private:
    ProtectionConfig cfg_;
    int low_count_ = 0;
    int brownout_count_ = 0;
    int good_bus_count_ = 0;
    bool bus_fault_ = false;
    bool brownout_latched_ = false;
    double hold_timer_ = 0.0;
    bool reenergizing_ = false;
    double pre_torque_timer_ = 0.0;
    Vec7b encoder_fault_{false, false, false, false, false, false, false};
    bool enc_hold_latched_ = false;
    double enc_hold_timer_ = 0.0;
    bool enc_cutoff_ = false;
    bool estop_latched_ = false;
    double estop_hold_timer_ = 0.0;
    bool estop_cutoff_ = false;
};

struct SupervisorConfig {
    double dt = 0.002;
    double home_motion_s = 1.15;
    double home_angle_tol_rad = 0.35 * 3.14159265358979323846 / 180.0;
    double home_rate_tol_rads = 2.5 * 3.14159265358979323846 / 180.0;
    double stable_dwell_s = 0.08;
    double home_timeout_s = 3.0;
    double grip_normal_each_n = 2.0;
    double released_normal_each_n = 0.25;
    double supported_table_normal_n = 0.65;
    double contact_confirm_timeout_s = 0.55;
    double lost_grip_tol_s = 0.02;
    double power_cut_task_time_s = 4.05;
    double healthy_bus_v = 22.5;
    // Task timing marks: Close(1), Lift(1), Transfer(2), Release(1), RetractStart, Stop
    std::array<double, 7> marks{1.65, 2.65, 3.85, 5.35, 7.15, 7.78, 8.90};
    // Recovery parameters
    double brake_release_settle_s = 0.040;
    double blend_to_path_s = 0.40;
    double recovery_speed_scale = 0.75;
    double return_home_s = 1.30;
    double recovery_bus_v = 22.5;
    double payload_kg = 0.120;
    bool use_realizable_contact = false;
    double grip_pos_min_m = 0.004;
    double grip_pos_max_m = 0.013;
    double grip_torque_min_nm = 0.006;
    double grip_open_pos_m = 0.0015;
};

struct TaskPathTable {
    std::vector<double> t;
    std::vector<Vec6> q;

    Vec6 sample_q(double tc) const {
        Vec6 q_out{}, dq_out{};
        sample_q_dq(tc, q_out, dq_out);
        return q_out;
    }

    void sample_q_dq(double tc, Vec6& q_out, Vec6& dq_out) const {
        if (t.empty()) {
            q_out.fill(0.0);
            dq_out.fill(0.0);
            return;
        }
        if (t.size() == 1 || tc <= t.front()) {
            q_out = q.front();
            dq_out.fill(0.0);
            return;
        }
        if (tc >= t.back()) {
            q_out = q.back();
            dq_out.fill(0.0);
            return;
        }
        auto it = std::lower_bound(t.begin(), t.end(), tc);
        std::size_t hi = static_cast<std::size_t>(it - t.begin());
        if (hi == 0) hi = 1;
        std::size_t lo = hi - 1;
        double span = t[hi] - t[lo];
        double alpha = (span > 1e-12) ? (tc - t[lo]) / span : 0.0;
        for (int j = 0; j < 6; ++j) {
            double diff = q[hi][j] - q[lo][j];
            q_out[j] = q[lo][j] + alpha * diff;
            dq_out[j] = (span > 1e-12) ? (diff / span) : 0.0;
        }
    }
};

struct SupervisorOutput {
    int state = 0;
    double home_clock = 0.0;
    double task_clock = 0.0;
    bool task_reference = false;
    bool grip_allowed = false;
    bool disconnect = false;
    bool reset_accepted = false;
    int fault = 0;
    bool homed = false;
    bool rejected_cycle = false;
    bool release_active = false;
    bool clear_electrical = false;
    int ref_mode = 0;
    Vec6 q_start{};
    Vec6 q_goal{};
    double spline_s = 0.0;
    double spline_dur = 0.0;
    double held_for_ff = 0.0;
};

class SafetySupervisor {
public:
    explicit SafetySupervisor(const SupervisorConfig& cfg = SupervisorConfig()) : cfg_(cfg) {}

    void set_home(const Vec6& home) { home_ = home; }
    void set_home_start(const Vec6& start) {
        home_start_ = start;
        has_home_start_ = true;
    }
    void set_task_path(const TaskPathTable& path) { path_ = path; }
    void set_task_marks(const std::array<double, 7>& marks) { cfg_.marks = marks; }
    const SupervisorConfig& config() const { return cfg_; }
    const Vec6& home() const { return home_; }
    Vec6 home_start() const { return has_home_start_ ? home_start_ : home_; }
    const TaskPathTable& path() const { return path_; }

    void reset() {
        phase_ = 0;
        h_ = 0.0;
        t_ = 0.0;
        use_task_ = false;
        full_grip_ = false;
        ready_code_ = false;
        failure_ = 0;
        cut_ = false;
        prev_ = Vec5b{false, false, false, false, false};
        dwell_ = 0.0;
        timeout_ = 0.0;
        lost_ = 0.0;
        r_mode_ = 0;
        r_start_.fill(0.0);
        r_goal_.fill(0.0);
        r_s_ = 0.0;
        r_dur_ = 0.0;
        r_ff_ = 0.0;
        clear_elec_active_ = false;
    }

    SupervisorOutput step(
        const Vec5b& keys,
        const Vec6& actual,
        const Vec6& speed,
        double hand1_n,
        double hand2_n,
        double table_n,
        const ProtectionState& prot,
        double voltage,
        const Vec7b& enc_healthy,
        double grip_pos_m = 0.0,
        double grip_torque_nm = 0.0) {
        const double dt = cfg_.dt;
        Vec5b rise{};
        for (int i = 0; i < 5; ++i) {
            rise[i] = keys[i] && !prev_[i];
            prev_[i] = keys[i];
        }
        if (!keys[4]) cut_ = false;

        bool actual_finite = true;
        bool all_finite = std::isfinite(voltage) && std::isfinite(hand1_n) && std::isfinite(hand2_n) &&
                          std::isfinite(table_n) && std::isfinite(grip_pos_m) && std::isfinite(grip_torque_nm);
        for (int j = 0; j < 6; ++j) {
            if (!std::isfinite(actual[j])) {
                actual_finite = false;
                all_finite = false;
            }
            if (!std::isfinite(speed[j])) {
                all_finite = false;
            }
        }

        bool on = true;
        bool enc_ok = true;
        for (int i = 0; i < 7; ++i) {
            if (!prot.enabled[i]) on = false;
            if (!enc_healthy[i]) enc_ok = false;
        }
        const bool power_ok =
            all_finite && on && (voltage >= cfg_.healthy_bus_v) && !prot.undervoltage && !prot.brownout && enc_ok;
        const bool part_held = cfg_.use_realizable_contact
                                   ? (grip_pos_m >= cfg_.grip_pos_min_m && grip_pos_m <= cfg_.grip_pos_max_m &&
                                      std::abs(grip_torque_nm) >= cfg_.grip_torque_min_nm)
                                   : (std::min(hand1_n, hand2_n) >= cfg_.grip_normal_each_n);
        const bool part_released = cfg_.use_realizable_contact
                                       ? (grip_pos_m <= cfg_.grip_open_pos_m)
                                       : ((std::max(hand1_n, hand2_n) <= cfg_.released_normal_each_n) &&
                                          (table_n >= cfg_.supported_table_normal_n));

        bool stationary = all_finite;
        if (all_finite) {
            for (int j = 0; j < 6; ++j) {
                if (std::abs(actual[j] - home_[j]) > cfg_.home_angle_tol_rad) stationary = false;
                if (std::abs(speed[j]) > cfg_.home_rate_tol_rads) stationary = false;
            }
        }

        bool reset_accepted = false;
        const bool rejected_cycle = rise[1] && (phase_ != 20 || !power_ok || keys[2]);

        const Vec6 safe_actual = actual_finite ? actual : Vec6{0, 0, 0, 0, 0, 0};
        auto latch_fault_200 = [&](int code) {
            failure_ = code;
            phase_ = 200;
            ready_code_ = false;
            clear_elec_active_ = false;
            r_mode_ = 2;
            r_start_ = safe_actual;
            r_goal_ = safe_actual;
            r_s_ = 0.0;
            r_dur_ = 0.0;
        };

        if (!all_finite) {
            if (phase_ != 200) {
                latch_fault_200(4);
            }
        } else if (phase_ != 200 && phase_ != 210 && (!on || prot.brownout || !enc_ok)) {
            latch_fault_200(4);
        } else if (phase_ != 200 && keys[2]) {
            latch_fault_200(1);
        } else if (phase_ == 0) {
            r_mode_ = 0;
            r_ff_ = 0.0;
            clear_elec_active_ = false;
            if (rise[0] && power_ok) {
                phase_ = 10;
                dwell_ = 0.0;
                timeout_ = 0.0;
            }
        } else if (phase_ == 10) {
            r_mode_ = 0;
            r_ff_ = 0.0;
            h_ = std::min(cfg_.home_motion_s, h_ + dt);
            timeout_ += dt;
            dwell_ = (h_ >= cfg_.home_motion_s && stationary) ? (dwell_ + dt) : 0.0;
            if (dwell_ >= cfg_.stable_dwell_s) {
                phase_ = 20;
                ready_code_ = true;
            } else if (timeout_ >= cfg_.home_timeout_s) {
                latch_fault_200(6);
            }
        } else if (phase_ == 20) {
            r_mode_ = 0;
            r_ff_ = 0.0;
            if (rise[1] && power_ok) {
                phase_ = 30;
                use_task_ = true;
                r_mode_ = 1;
                t_ = 0.0;
                dwell_ = 0.0;
                timeout_ = 0.0;
            }
        } else if (phase_ == 30) {
            r_mode_ = 1;
            r_ff_ = 0.0;
            t_ = std::min(cfg_.marks[0], t_ + dt);
            if (t_ >= cfg_.marks[0]) {
                phase_ = 40;
                full_grip_ = true;
            }
        } else if (phase_ == 40) {
            r_mode_ = 1;
            r_ff_ = 0.0;
            t_ = std::min(cfg_.marks[1], t_ + dt);
            dwell_ = part_held ? (dwell_ + dt) : 0.0;
            if (t_ >= cfg_.marks[1]) {
                timeout_ += dt;
                if (dwell_ >= cfg_.stable_dwell_s) {
                    phase_ = 50;
                    dwell_ = 0.0;
                    timeout_ = 0.0;
                    lost_ = 0.0;
                } else if (timeout_ >= cfg_.contact_confirm_timeout_s) {
                    full_grip_ = !part_released;
                    latch_fault_200(2);
                }
            }
        } else if (phase_ >= 50 && phase_ <= 70) {
            r_mode_ = 1;
            r_ff_ = part_held ? 1.0 : 0.0;
            lost_ = part_held ? 0.0 : (lost_ + dt);
            if (lost_ >= cfg_.lost_grip_tol_s) {
                latch_fault_200(3);
            } else if (phase_ == 50) {
                t_ = std::min(cfg_.marks[2], t_ + dt);
                if (t_ >= cfg_.marks[2]) phase_ = 60;
            } else if (phase_ == 60) {
                t_ = std::min(cfg_.marks[3], t_ + dt);
                if (keys[4] && t_ >= cfg_.power_cut_task_time_s) cut_ = true;
                if (t_ >= cfg_.marks[3]) phase_ = 70;
            } else {
                t_ = std::min(cfg_.marks[4], t_ + dt);
                if (t_ >= cfg_.marks[4]) {
                    phase_ = 80;
                    dwell_ = 0.0;
                    timeout_ = 0.0;
                }
            }
        } else if (phase_ == 80) {
            r_mode_ = 1;
            r_ff_ = 0.0;
            t_ = std::min(cfg_.marks[5], t_ + dt);
            dwell_ = part_released ? (dwell_ + dt) : 0.0;
            if (t_ >= cfg_.marks[5]) {
                timeout_ += dt;
                if (dwell_ >= cfg_.stable_dwell_s) {
                    phase_ = 90;
                } else if (timeout_ >= cfg_.contact_confirm_timeout_s) {
                    latch_fault_200(5);
                }
            }
        } else if (phase_ == 90) {
            r_mode_ = 1;
            r_ff_ = 0.0;
            t_ = std::min(cfg_.marks[6], t_ + dt);
            if (t_ >= cfg_.marks[6]) phase_ = 100;
        } else if (phase_ == 100) {
            r_mode_ = 1;
            r_ff_ = 0.0;
        } else if (phase_ == 200) {
            if (r_mode_ != 2 || r_dur_ > 0.0) {
                r_mode_ = 2;
                r_start_ = safe_actual;
                r_goal_ = safe_actual;
                r_s_ = 0.0;
                r_dur_ = 0.0;
            }
            r_ff_ = part_held ? 1.0 : 0.0;
            if (rise[3] && !keys[0] && !keys[1] && !keys[2] && all_finite) {
                const bool bus_healthy = (voltage >= cfg_.recovery_bus_v) && enc_ok;
                const bool needs_clear =
                    !on || prot.undervoltage || prot.brownout || (failure_ == 4) || !prot.brake_release;
                if (failure_ == 1 && power_ok && stationary && part_released && prot.brake_release) {
                    phase_ = 0;
                    failure_ = 0;
                    ready_code_ = false;
                    use_task_ = false;
                    full_grip_ = false;
                    h_ = cfg_.home_motion_s;
                    t_ = 0.0;
                    r_mode_ = 0;
                    r_ff_ = 0.0;
                    reset_accepted = true;
                } else if (bus_healthy) {
                    reset_accepted = true;
                    ready_code_ = false;
                    dwell_ = 0.0;
                    timeout_ = 0.0;
                    lost_ = 0.0;
                    if (needs_clear) {
                        clear_elec_active_ = true;
                        r_mode_ = 2;
                        r_start_ = actual;
                        r_goal_ = actual;
                        r_s_ = 0.0;
                        r_dur_ = 0.0;
                        full_grip_ = part_held;
                        r_ff_ = part_held ? 1.0 : 0.0;
                        phase_ = 210;
                    } else if (part_held && use_task_ && t_ >= cfg_.marks[1] && t_ < cfg_.marks[4]) {
                        r_mode_ = 2;
                        r_start_ = actual;
                        r_goal_ = path_.sample_q(t_);
                        r_s_ = 0.0;
                        r_dur_ = cfg_.blend_to_path_s;
                        full_grip_ = true;
                        r_ff_ = 1.0;
                        phase_ = 215;
                    } else {
                        r_mode_ = 2;
                        r_start_ = actual;
                        r_goal_ = home_;
                        r_s_ = 0.0;
                        r_dur_ = cfg_.return_home_s;
                        full_grip_ = false;
                        r_ff_ = 0.0;
                        timeout_ = 0.0;
                        phase_ = 240;
                    }
                }
            }
        } else if (phase_ == 210) {
            timeout_ += dt;
            if (!enc_ok || voltage < cfg_.recovery_bus_v - 1.5) {
                clear_elec_active_ = false;
                latch_fault_200(4);
            } else {
                if (on && !prot.undervoltage && !prot.brownout && prot.brake_release) {
                    clear_elec_active_ = false;
                    dwell_ += dt;
                } else {
                    dwell_ = 0.0;
                }
                if (dwell_ >= cfg_.brake_release_settle_s) {
                    dwell_ = 0.0;
                    timeout_ = 0.0;
                    lost_ = 0.0;
                    if (part_held && use_task_ && t_ >= cfg_.marks[1] && t_ < cfg_.marks[4]) {
                        r_mode_ = 2;
                        r_start_ = actual;
                        r_goal_ = path_.sample_q(t_);
                        r_s_ = 0.0;
                        r_dur_ = cfg_.blend_to_path_s;
                        full_grip_ = true;
                        r_ff_ = 1.0;
                        phase_ = 215;
                    } else if (stationary && part_released) {
                        phase_ = 0;
                        failure_ = 0;
                        use_task_ = false;
                        full_grip_ = false;
                        h_ = cfg_.home_motion_s;
                        t_ = 0.0;
                        r_mode_ = 0;
                        r_ff_ = 0.0;
                    } else {
                        r_mode_ = 2;
                        r_start_ = actual;
                        r_goal_ = home_;
                        r_s_ = 0.0;
                        r_dur_ = cfg_.return_home_s;
                        full_grip_ = false;
                        r_ff_ = 0.0;
                        timeout_ = 0.0;
                        phase_ = 240;
                    }
                } else if (timeout_ >= 0.60) {
                    clear_elec_active_ = false;
                    latch_fault_200(4);
                }
            }
        } else if (phase_ == 215) {
            r_mode_ = 2;
            r_ff_ = 1.0;
            r_s_ = (r_dur_ > 1e-6) ? std::min(1.0, r_s_ + dt / r_dur_) : 1.0;
            lost_ = part_held ? 0.0 : (lost_ + dt);
            if (lost_ >= std::max(cfg_.lost_grip_tol_s, 0.04)) {
                latch_fault_200(3);
            } else if (r_s_ >= 1.0) {
                r_mode_ = 3;
                r_ff_ = 1.0;
                lost_ = 0.0;
                phase_ = 220;
            }
        } else if (phase_ == 220) {
            r_mode_ = 3;
            r_ff_ = 1.0;
            lost_ = part_held ? 0.0 : (lost_ + dt);
            if (lost_ >= std::max(cfg_.lost_grip_tol_s, 0.04)) {
                latch_fault_200(3);
            } else {
                t_ = std::min(cfg_.marks[4], t_ + cfg_.recovery_speed_scale * dt);
                if (t_ >= cfg_.marks[4]) {
                    phase_ = 230;
                    dwell_ = 0.0;
                    timeout_ = 0.0;
                }
            }
        } else if (phase_ == 230) {
            r_mode_ = 3;
            r_ff_ = 0.0;
            full_grip_ = false;
            t_ = std::min(cfg_.marks[5], t_ + cfg_.recovery_speed_scale * dt);
            dwell_ = part_released ? (dwell_ + dt) : 0.0;
            if (t_ >= cfg_.marks[5]) {
                timeout_ += dt;
                if (dwell_ >= cfg_.stable_dwell_s) {
                    phase_ = 235;
                } else if (timeout_ >= cfg_.contact_confirm_timeout_s) {
                    latch_fault_200(5);
                }
            }
        } else if (phase_ == 235) {
            r_mode_ = 3;
            r_ff_ = 0.0;
            t_ = std::min(cfg_.marks[6], t_ + cfg_.recovery_speed_scale * dt);
            if (t_ >= cfg_.marks[6]) {
                r_mode_ = 2;
                r_start_ = actual;
                r_goal_ = home_;
                r_s_ = 0.0;
                r_dur_ = cfg_.return_home_s;
                dwell_ = 0.0;
                timeout_ = 0.0;
                phase_ = 240;
            }
        } else if (phase_ == 240) {
            r_mode_ = 2;
            r_ff_ = 0.0;
            full_grip_ = false;
            r_s_ = (r_dur_ > 1e-6) ? std::min(1.0, r_s_ + dt / r_dur_) : 1.0;
            timeout_ += dt;
            dwell_ = (r_s_ >= 1.0 && stationary) ? (dwell_ + dt) : 0.0;
            if (dwell_ >= cfg_.stable_dwell_s) {
                phase_ = 0;
                failure_ = 0;
                ready_code_ = false;
                use_task_ = false;
                full_grip_ = false;
                h_ = cfg_.home_motion_s;
                t_ = 0.0;
                r_mode_ = 0;
                r_s_ = 0.0;
                r_dur_ = 0.0;
                r_ff_ = 0.0;
                timeout_ = 0.0;
            } else if (timeout_ >= cfg_.home_timeout_s) {
                latch_fault_200(6);
            }
        }

        SupervisorOutput out;
        out.state = phase_;
        out.home_clock = h_;
        out.task_clock = t_;
        out.task_reference = use_task_;
        out.grip_allowed = full_grip_;
        out.disconnect = cut_;
        out.reset_accepted = reset_accepted;
        out.fault = failure_;
        out.homed = ready_code_;
        out.rejected_cycle = rejected_cycle;
        out.release_active =
            (phase_ == 80 || phase_ == 90 || phase_ == 100 || phase_ == 230 || phase_ == 235 || phase_ == 240 ||
             (phase_ == 200 && failure_ == 2 && !full_grip_) ||
             (phase_ == 210 && !full_grip_ && use_task_));
        out.clear_electrical = clear_elec_active_;
        out.ref_mode = r_mode_;
        out.q_start = r_start_;
        out.q_goal = r_goal_;
        out.spline_s = r_s_;
        out.spline_dur = r_dur_;
        out.held_for_ff = r_ff_;
        return out;
    }

private:
    SupervisorConfig cfg_;
    Vec6 home_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    Vec6 home_start_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    bool has_home_start_ = false;
    TaskPathTable path_;

    int phase_ = 0;
    double h_ = 0.0;
    double t_ = 0.0;
    bool use_task_ = false;
    bool full_grip_ = false;
    bool ready_code_ = false;
    int failure_ = 0;
    bool cut_ = false;
    Vec5b prev_{false, false, false, false, false};
    double dwell_ = 0.0;
    double timeout_ = 0.0;
    double lost_ = 0.0;
    int r_mode_ = 0;
    Vec6 r_start_{0, 0, 0, 0, 0, 0};
    Vec6 r_goal_{0, 0, 0, 0, 0, 0};
    double r_s_ = 0.0;
    double r_dur_ = 0.0;
    double r_ff_ = 0.0;
    bool clear_elec_active_ = false;
};

class GravityAndReferenceCore {
public:
    static Vec6 gravity_ff(const Vec6& q, double payload_kg = 0.0) {
        // Exact link origins, lumped ToolCarrier+Jaws CoM, and rigid-group masses matching SixAxisArm.urdf
        static constexpr std::array<int, 6> kAxis{2, 1, 1, 0, 1, 0};  // 0:X, 1:Y, 2:Z
        static constexpr std::array<Vec3, 6> kRel{{
            {0.0, 0.0, 0.042},
            {0.0, 0.025, 0.083},
            {0.0, 0.024, 0.170},
            {0.155, 0.012, 0.0},
            {0.033, 0.021, 0.0},
            {0.044, 0.010, 0.0},
        }};
        // ToolCarrier(0.2769889008688557) + JawLeft(0.04533885832749243) + JawRight(0.04533885832749243)
        static constexpr std::array<Vec3, 6> kCom{{
            {1.7334415268948376e-5, -0.10189993101825505, 0.033705764710705376},
            {-1.4980270947318304e-19, -0.03141804338520033, 0.10167007290619728},
            {0.0709133201913643, 0.01349093675318527, -3.7587639229800826e-7},
            {0.029665998056929953, -0.036618741946228495, -5.441953898370992e-7},
            {0.013109603497543776, 0.01022184100916943, 0.01925088979168641},
            {0.03725263932987069, -0.03362231055701029, 3.925450476991168e-19},
        }};
        static constexpr std::array<double, 6> kMass{
            2.2528060650739543,
            1.0856300693408951,
            0.34351161333318847,
            0.2701579563750009,
            0.16265278849364043,
            0.36766661752384056,
        };
        static constexpr Vec3 kTool0{0.059, 0.0, 0.0};

        std::array<Mat3, 6> r_world{};
        std::array<Vec3, 6> p_world{};
        Mat3 r_prev{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
        Vec3 p_prev{0.0, 0.0, 0.0};

        for (int j = 0; j < 6; ++j) {
            Vec3 pj = add3(p_prev, mat_vec(r_prev, kRel[j]));
            Mat3 rj = mat_mul(r_prev, rot_ax(kAxis[j], q[j]));
            p_world[j] = pj;
            r_world[j] = rj;
            r_prev = rj;
            p_prev = pj;
        }

        std::array<Vec3, 7> com_w{};
        std::array<double, 7> masses{};
        for (int j = 0; j < 6; ++j) {
            com_w[j] = add3(p_world[j], mat_vec(r_world[j], kCom[j]));
            masses[j] = kMass[j];
        }
        com_w[6] = add3(p_world[5], mat_vec(r_world[5], kTool0));
        masses[6] = payload_kg;

        const Vec3 up_g{0.0, 0.0, 9.81};
        Vec6 tau{};
        for (int j = 0; j < 6; ++j) {
            const int ax = kAxis[j];
            const Vec3 ax_w{r_world[j][0][ax], r_world[j][1][ax], r_world[j][2][ax]};
            double acc = 0.0;
            for (int i = j; i < 7; ++i) {
                if (masses[i] > 0.0) {
                    const Vec3 r = sub3(com_w[i], p_world[j]);
                    const Vec3 fg{0.0, 0.0, masses[i] * up_g[2]};
                    acc += dot3(ax_w, cross3(r, fg));
                }
            }
            tau[j] = acc;
        }
        return tau;
    }

    static double b2_droop_z_comp_m(double reach_m, double payload_kg) {
        // B2 calibrated compliance slope: +0.4233 mm per 0.120 kg at 355 mm horizontal reach
        constexpr double kDroopSlopeMPerKg = 0.0004233 / 0.120;
        return kDroopSlopeMPerKg * payload_kg * (std::max(0.0, reach_m) / 0.355);
    }

    static void quintic_spline(const Vec6& q_start, const Vec6& q_goal, double s, double dur, Vec6& q_out, Vec6& dq_out) {
        const double sc = std::min(1.0, std::max(0.0, s));
        const double u = sc * sc * sc * (10.0 + sc * (-15.0 + 6.0 * sc));
        const double du = (dur > 1e-6) ? (30.0 * sc * sc * (1.0 - sc) * (1.0 - sc) / dur) : 0.0;
        for (int j = 0; j < 6; ++j) {
            const double diff = q_goal[j] - q_start[j];
            q_out[j] = q_start[j] + u * diff;
            dq_out[j] = du * diff;
        }
    }

private:
    static Vec3 add3(const Vec3& a, const Vec3& b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
    static Vec3 sub3(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
    static double dot3(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
    static Vec3 cross3(const Vec3& a, const Vec3& b) {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }
    static Vec3 mat_vec(const Mat3& m, const Vec3& v) {
        return {
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        };
    }
    static Mat3 mat_mul(const Mat3& a, const Mat3& b) {
        Mat3 c{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        return c;
    }
    static Mat3 rot_ax(int ax, double ang) {
        const double c = std::cos(ang);
        const double s = std::sin(ang);
        if (ax == 0) return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
        if (ax == 1) return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
        return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
    }
};

struct ControlConfig {
    Vec6 kp{100.0, 170.0, 130.0, 40.0, 42.0, 24.0};
    Vec6 kd{2.8, 4.5, 3.0, 0.65, 0.75, 0.40};
    // Motor-limited joint efforts from HardwareAlignmentAudit & URDF (Track A 20:1 default)
    Vec6 tau_limit_nm{2.128, 5.985, 3.000, 0.261, 1.218, 0.220};
    double grip_close_n = 7.0;
    double grip_open_n = 3.0;
    bool enable_droop_comp = true;
    double nominal_reach_m = 0.278;
};

struct SensorFrame {
    Vec5b commands{};
    Vec6 actual_q{};
    Vec6 actual_dq{};
    double jaw1_n = 0.0;
    double jaw2_n = 0.0;
    double table_n = 0.0;
    double bus_v = 24.0;
    Vec7b encoder_healthy{true, true, true, true, true, true, true};
    double grip_pos_m = 0.0;
    double grip_torque_nm = 0.0;
    // Simulation-only bus disconnect test hook (hardware deployment leaves this false)
    bool inject_power_cut = false;
};

struct ControllerTickResult {
    ProtectionState prot;
    SupervisorOutput sup;
    Vec6 gravity_ff_nm{};
    Vec6 q_ref_rad{};
    Vec6 dq_ref_rad_s{};
    Vec6 tau_cmd_nm{};
    double grip_cmd_n = 0.0;
    double droop_z_comp_m = 0.0;
};

class SixAxisControllerCore {
public:
    SixAxisControllerCore(const ProtectionConfig& p_cfg = ProtectionConfig(),
                          const SupervisorConfig& s_cfg = SupervisorConfig(),
                          const ControlConfig& c_cfg = ControlConfig())
        : prot_(p_cfg), sup_(s_cfg), ctrl_(c_cfg), payload_kg_(s_cfg.payload_kg) {}

    void configure(const Vec6& home, const TaskPathTable& path) {
        sup_.set_home(home);
        sup_.set_task_path(path);
    }

    void set_home_start(const Vec6& start) { sup_.set_home_start(start); }
    void set_task_marks(const std::array<double, 7>& marks) { sup_.set_task_marks(marks); }
    void set_payload_kg(double payload_kg) { payload_kg_ = std::max(0.0, payload_kg); }
    void set_control_config(const ControlConfig& c_cfg) { ctrl_ = c_cfg; }
    void set_track_b_40to1() { ctrl_.tau_limit_nm[1] = 7.661; }

    void reset() {
        prot_.reset();
        sup_.reset();
        clear_elec_delayed_ = false;
    }

    ControllerTickResult step(const SensorFrame& in) {
        static constexpr Vec7b kAllReq{true, true, true, true, true, true, true};
        ControllerTickResult res;
        Vec5b eff_cmds = in.commands;
        if (in.inject_power_cut) {
            eff_cmds[4] = true;
        }
        res.prot = prot_.step(in.bus_v, kAllReq, in.encoder_healthy, clear_elec_delayed_, eff_cmds[2]);
        res.sup = sup_.step(eff_cmds, in.actual_q, in.actual_dq,
                            in.jaw1_n, in.jaw2_n, in.table_n,
                            res.prot, in.bus_v, in.encoder_healthy,
                            in.grip_pos_m, in.grip_torque_nm);
        clear_elec_delayed_ = res.sup.clear_electrical;

        // Wire reference interpolation / quintic spline into closed-loop PD + Gravity FF output
        if (res.sup.ref_mode == 1) {
            sup_.path().sample_q_dq(res.sup.task_clock, res.q_ref_rad, res.dq_ref_rad_s);
        } else if (res.sup.ref_mode == 2) {
            GravityAndReferenceCore::quintic_spline(
                res.sup.q_start, res.sup.q_goal, res.sup.spline_s, res.sup.spline_dur,
                res.q_ref_rad, res.dq_ref_rad_s);
        } else if (res.sup.ref_mode == 3) {
            sup_.path().sample_q_dq(res.sup.task_clock, res.q_ref_rad, res.dq_ref_rad_s);
            const double scale = sup_.config().recovery_speed_scale;
            for (int j = 0; j < 6; ++j) {
                res.dq_ref_rad_s[j] *= scale;
            }
        } else {
            const double h_dur = std::max(sup_.config().home_motion_s, 1e-6);
            GravityAndReferenceCore::quintic_spline(
                sup_.home_start(), sup_.home(), res.sup.home_clock / h_dur, h_dur,
                res.q_ref_rad, res.dq_ref_rad_s);
        }

        res.droop_z_comp_m = ctrl_.enable_droop_comp
                                 ? GravityAndReferenceCore::b2_droop_z_comp_m(
                                       ctrl_.nominal_reach_m, payload_kg_ * res.sup.held_for_ff)
                                 : 0.0;
        res.gravity_ff_nm = GravityAndReferenceCore::gravity_ff(in.actual_q, payload_kg_ * res.sup.held_for_ff);

        for (int j = 0; j < 6; ++j) {
            if (res.prot.enabled[j] && std::isfinite(in.actual_q[j]) && std::isfinite(in.actual_dq[j])) {
                const double raw = res.gravity_ff_nm[j] +
                                   ctrl_.kp[j] * (res.q_ref_rad[j] - in.actual_q[j]) +
                                   ctrl_.kd[j] * (res.dq_ref_rad_s[j] - in.actual_dq[j]);
                res.tau_cmd_nm[j] = std::min(ctrl_.tau_limit_nm[j], std::max(-ctrl_.tau_limit_nm[j], raw));
            } else {
                res.tau_cmd_nm[j] = 0.0;
            }
        }
        if (res.prot.enabled[6]) {
            res.grip_cmd_n = res.sup.release_active ? -ctrl_.grip_open_n
                                                    : (res.sup.grip_allowed ? ctrl_.grip_close_n : 0.0);
        } else {
            res.grip_cmd_n = 0.0;
        }
        return res;
    }

private:
    DriverProtection prot_;
    SafetySupervisor sup_;
    ControlConfig ctrl_;
    bool clear_elec_delayed_ = false;
    double payload_kg_ = 0.120;
};

}  // namespace sixaxis
