// Native C++17 SIL verification runner for SixAxisControllerCore
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "sixaxis_controller.hpp"

using namespace sixaxis;

namespace {

std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string tok;
    while (std::getline(ss, tok, ',')) out.push_back(tok);
    return out;
}

double check_gravity_54(const std::string& csv_path) {
    std::ifstream ifs(csv_path);
    if (!ifs) throw std::runtime_error("Cannot open " + csv_path);
    std::string line;
    std::getline(ifs, line);  // header
    double max_err = 0.0;
    int count = 0;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        auto cols = split_csv(line);
        Vec6 q{}, ref{};
        for (int j = 0; j < 6; ++j) q[j] = std::stod(cols[1 + j]);
        for (int j = 0; j < 6; ++j) ref[j] = std::stod(cols[7 + j]);
        Vec6 tau = GravityAndReferenceCore::gravity_ff(q, 0.0);
        for (int j = 0; j < 6; ++j) {
            max_err = std::max(max_err, std::abs(tau[j] - ref[j]));
        }
        ++count;
    }
    if (count < 50) throw std::runtime_error("Expected >=50 gravity test vectors");
    return max_err;
}

TaskPathTable load_task_path(const std::string& csv_path) {
    std::ifstream ifs(csv_path);
    if (!ifs) throw std::runtime_error("Cannot open " + csv_path);
    std::string line;
    std::getline(ifs, line);
    TaskPathTable tbl;
    while (std::getline(ifs, line)) {
        if (line.empty()) continue;
        auto cols = split_csv(line);
        tbl.t.push_back(std::stod(cols[0]));
        Vec6 q{};
        for (int j = 0; j < 6; ++j) q[j] = std::stod(cols[1 + j]);
        tbl.q.push_back(q);
    }
    return tbl;
}

void run_unit_tests(const Vec6& home, const TaskPathTable& path) {
    // 1. NaN bus voltage must fail-safe immediately
    {
        SixAxisControllerCore c;
        c.configure(home, path);
        SensorFrame f;
        f.bus_v = std::numeric_limits<double>::quiet_NaN();
        auto res = c.step(f);
        if (!res.prot.undervoltage || !res.prot.brownout || res.prot.brake_release) {
            throw std::runtime_error("UnitTest 1 failed: NaN bus voltage did not trip fail-safe");
        }
        for (bool en : res.prot.enabled) {
            if (en) throw std::runtime_error("UnitTest 1 failed: drives stayed enabled on NaN voltage");
        }
    }
    // 2. NaN joint angle must latch state=200, fault=4, ref_mode=2
    {
        SixAxisControllerCore c;
        c.configure(home, path);
        SensorFrame f;
        f.actual_q[1] = std::numeric_limits<double>::quiet_NaN();
        auto res = c.step(f);
        if (res.sup.state != 200 || res.sup.fault != 4 || res.sup.ref_mode != 2) {
            throw std::runtime_error("UnitTest 2 failed: NaN actual_q did not latch fault 4 / ref_mode 2");
        }
    }
    // 3. State 240 stall timeout must trip fault=6 after home_timeout_s (3.0 s)
    {
        SixAxisControllerCore c;
        c.configure(home, path);
        SensorFrame f;
        f.actual_q = {0.0, 0.5, 0.0, 0.0, 0.0, 0.0};  // stalled away from home
        // E-Stop then Reset to enter phase 240 (via 210 -> 240)
        f.commands[2] = true;
        c.step(f);
        for (int k = 0; k < 35; ++k) { f.commands[2] = false; c.step(f); }  // wait > 60ms STO
        f.commands[3] = true;
        c.step(f);  // enters 210
        f.commands[3] = false;
        bool reached_240 = false;
        bool timed_out_240 = false;
        for (int k = 0; k < 2000; ++k) {
            auto r = c.step(f);
            if (r.sup.state == 240) reached_240 = true;
            if (reached_240 && r.sup.state == 200 && r.sup.fault == 6) {
                timed_out_240 = true;
                break;
            }
        }
        if (!reached_240 || !timed_out_240) {
            throw std::runtime_error("UnitTest 3 failed: State 240 did not reach timeout fault 6");
        }
    }
    // 4. Realizable sensorless-contact mode (jaw1_n=jaw2_n=table_n=0)
    {
        SupervisorConfig sc;
        sc.use_realizable_contact = true;
        SixAxisControllerCore c(ProtectionConfig(), sc);
        c.configure(home, path);
        SensorFrame f;
        f.actual_q = home;
        f.commands[0] = true;
        for (int k = 0; k < 700; ++k) {
            auto r = c.step(f);
            f.commands[0] = false;
            if (r.sup.state == 20) break;
        }
        f.commands[1] = true;
        bool entered_carry = false;
        bool completed = false;
        for (int k = 0; k < 5000; ++k) {
            auto r = c.step(f);
            f.commands[1] = false;
            if (r.sup.state >= 30 && r.sup.state < 80) {
                f.grip_pos_m = 0.010;
                f.grip_torque_nm = 0.015;
            } else {
                f.grip_pos_m = 0.0005;
                f.grip_torque_nm = 0.0;
            }
            if (r.sup.state == 50) entered_carry = true;
            if (r.sup.state == 100) {
                completed = true;
                break;
            }
        }
        if (!entered_carry || !completed) {
            throw std::runtime_error("UnitTest 4 failed: realizable sensorless contact mode did not complete");
        }
    }
    // 5. Dynamic payload setter check (200 g vs 120 g)
    {
        Vec6 q_test{0.0, 0.6, 0.2, 0.0, 0.7, 0.0};
        Vec6 g120 = GravityAndReferenceCore::gravity_ff(q_test, 0.120);
        Vec6 g200 = GravityAndReferenceCore::gravity_ff(q_test, 0.200);
        if (std::abs(g200[1] - g120[1]) < 0.05) {
            throw std::runtime_error("UnitTest 5 failed: gravity_ff payload sensitivity too small");
        }
    }
    std::cout << "[C3 C++17 UnitTests] 5/5 passed (NaN bus, NaN pose, State240 timeout, Sensorless contact, Payload FF).\n";
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const std::string out_dir = (argc > 1 && argv[1] && argv[1][0] != '\0') ? std::string(argv[1]) : std::string("output");
        const double max_grav_err = check_gravity_54(out_dir + "/c3_grav_test_vectors.csv");
        TaskPathTable path = load_task_path(out_dir + "/c3_task_path.csv");
        const Vec6 home = path.q.empty() ? Vec6{0, 0, 0, 0, 0, 0} : path.q.front();
        run_unit_tests(home, path);

        std::ifstream ifs(out_dir + "/c3_sil_inputs.csv");
        if (!ifs) throw std::runtime_error("Cannot open " + out_dir + "/c3_sil_inputs.csv");
        std::ofstream ofs(out_dir + "/c3_cpp_sil_trace.csv");
        ofs << "Scenario,Time_s,State,FaultCode,Homed,CycleRejected,ResetAccepted,"
               "Brownout,Undervoltage,BrakeRelease,ClearElectrical,RefMode,EnabledMask,"
               "GravityFfJ2,QRefJ2,TauCmdJ2,GripCmdN,StepUs\n";

        std::string line;
        std::getline(ifs, line);  // skip header

        SixAxisControllerCore ctrl;
        ctrl.configure(home, path);

        std::string cur_scen;
        std::vector<double> step_us_list;
        step_us_list.reserve(30000);
        Vec6 prev_q{};
        bool first_in_scen = true;

        while (std::getline(ifs, line)) {
            if (line.empty()) continue;
            auto cols = split_csv(line);
            const std::string& scen = cols[0];
            if (scen != cur_scen) {
                ctrl.reset();
                cur_scen = scen;
                first_in_scen = true;
            }

            SensorFrame frame;
            const double time_s = std::stod(cols[1]);
            for (int i = 0; i < 5; ++i) frame.commands[i] = (std::stoi(cols[2 + i]) != 0);
            frame.bus_v = std::stod(cols[7]);
            frame.jaw1_n = std::stod(cols[8]);
            frame.jaw2_n = std::stod(cols[9]);
            frame.table_n = std::stod(cols[10]);
            for (int j = 0; j < 6; ++j) frame.actual_q[j] = std::stod(cols[11 + j]);
            for (int j = 0; j < 7; ++j) frame.encoder_healthy[j] = (std::stoi(cols[17 + j]) != 0);

            if (first_in_scen) {
                frame.actual_dq.fill(0.0);
                first_in_scen = false;
            } else {
                for (int j = 0; j < 6; ++j) frame.actual_dq[j] = (frame.actual_q[j] - prev_q[j]) / 0.002;
            }
            prev_q = frame.actual_q;

            auto t0 = std::chrono::steady_clock::now();
            ControllerTickResult res = ctrl.step(frame);
            auto t1 = std::chrono::steady_clock::now();
            double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
            step_us_list.push_back(us);

            int en_mask = 0;
            for (int j = 0; j < 7; ++j) {
                if (res.prot.enabled[j]) en_mask |= (1 << j);
            }

            ofs << scen << "," << std::fixed << std::setprecision(4) << time_s << ","
                << res.sup.state << "," << res.sup.fault << ","
                << (res.sup.homed ? 1 : 0) << "," << (res.sup.rejected_cycle ? 1 : 0) << ","
                << (res.sup.reset_accepted ? 1 : 0) << ","
                << (res.prot.brownout ? 1 : 0) << "," << (res.prot.undervoltage ? 1 : 0) << ","
                << (res.prot.brake_release ? 1 : 0) << "," << (res.sup.clear_electrical ? 1 : 0) << ","
                << res.sup.ref_mode << "," << en_mask << ","
                << std::setprecision(9) << res.gravity_ff_nm[1] << ","
                << res.q_ref_rad[1] << "," << res.tau_cmd_nm[1] << "," << res.grip_cmd_n << ","
                << std::setprecision(3) << us << "\n";
        }

        // Closed-loop dynamical 6-DOF + gripper + 24 V bus SIL scenarios
        auto run_closed_loop = [&](const std::string& cl_name, double stop_s, bool inject_outage, std::ofstream& cl_ofs) {
            static constexpr std::array<double, 6> kJeff{0.06, 0.25, 0.08, 0.015, 0.015, 0.008};
            static constexpr std::array<double, 6> kBvis{0.18, 0.45, 0.22, 0.04, 0.04, 0.02};
            static constexpr double kDeg = 3.14159265358979323846 / 180.0;
            Vec6 start_q{home[0] + 4.0 * kDeg, home[1] - 4.0 * kDeg, home[2] + 4.0 * kDeg,
                         home[3] + 2.0 * kDeg, home[4] - 3.0 * kDeg, home[5] + 4.0 * kDeg};
            Vec6 q = inject_outage ? home : start_q;
            Vec6 dq{};
            Vec6 q_latch = q;
            bool brake_latched = false;
            double v_bus = 24.0;
            bool prev_disc = false;
            bool precharge = false;
            double pre_t = 0.0;
            double grip_n = 0.0;
            bool part_lifted = false;

            SixAxisControllerCore cl_ctrl;
            cl_ctrl.configure(home, path);
            if (!inject_outage) cl_ctrl.set_home_start(start_q);

            const int steps = static_cast<int>(std::llround(stop_s / 0.002));
            bool saw_100 = false;
            bool saw_fresh_30 = false;
            double max_track_deg = 0.0;
            double peak_reconnect_a = 0.0;
            double re_en_t = -1.0;
            double brk_rel_t = -1.0;

            for (int k = 0; k <= steps; ++k) {
                const double t = static_cast<double>(k) * 0.002;
                SensorFrame sf;
                sf.actual_q = q;
                sf.actual_dq = dq;
                sf.bus_v = v_bus;
                sf.jaw1_n = grip_n;
                sf.jaw2_n = grip_n;
                sf.table_n = part_lifted ? 0.0 : 1.1772;
                if (!inject_outage) {
                    sf.commands[0] = (t >= 0.08 && t < 0.22);
                    sf.commands[1] = (t >= 1.58 && t < 1.74);
                } else {
                    sf.commands[0] = (t >= 0.08 && t < 0.22) || (t >= 15.20 && t < 15.32);
                    sf.commands[1] = (t >= 1.58 && t < 1.74) || (t >= 15.60 && t < 15.72);
                    sf.commands[3] = (t >= 6.60 && t < 6.68);
                    sf.inject_power_cut = (t >= 4.00 && t < 6.35);
                }

                ControllerTickResult out = cl_ctrl.step(sf);
                if (out.sup.state == 100) saw_100 = true;
                if (inject_outage && t >= 15.60 && out.sup.state == 30) saw_fresh_30 = true;
                if (out.sup.task_reference && out.prot.enabled[1]) {
                    const double err_deg = std::abs(out.q_ref_rad[1] - q[1]) / kDeg;
                    max_track_deg = std::max(max_track_deg, err_deg);
                }
                if (inject_outage && t >= 6.55 && t <= 6.80) {
                    bool all_en = true;
                    for (bool e : out.prot.enabled) all_en = all_en && e;
                    if (all_en && re_en_t < 0.0) re_en_t = t;
                    if (out.prot.brake_release && brk_rel_t < 0.0) brk_rel_t = t;
                }

                // Update workpiece state from supervisor grip/lift phase
                if (out.sup.state >= 50 && out.sup.state <= 70) part_lifted = true;
                if (out.sup.state == 80 || out.sup.state == 90 || out.sup.state == 100 ||
                    out.sup.state == 230 || out.sup.state == 235 || out.sup.state == 240 || out.sup.state == 0) {
                    part_lifted = false;
                }

                cl_ofs << cl_name << "," << std::fixed << std::setprecision(4) << t << ","
                       << out.sup.state << "," << (out.prot.brake_release ? 1 : 0) << ","
                       << std::setprecision(9) << v_bus << "," << q[1] << "," << out.q_ref_rad[1] << ","
                       << out.tau_cmd_nm[1] << "," << out.grip_cmd_n << "\n";

                // 24 V bus dynamics with 2.5 Ohm soft-start precharge
                if (out.sup.disconnect) {
                    prev_disc = true;
                    precharge = false;
                    pre_t = 0.0;
                } else if (prev_disc) {
                    prev_disc = false;
                    precharge = true;
                    pre_t = 0.0;
                }
                double r_feed = 0.22;
                double v_src = 24.0;
                if (out.sup.disconnect) {
                    r_feed = 1e6;
                    v_src = 0.0;
                } else if (precharge) {
                    r_feed = 2.5;
                    pre_t += 0.002;
                    if (v_bus >= 22.8 || pre_t + 1e-10 >= 0.150) precharge = false;
                }
                const double i_feed = (v_src - v_bus) / r_feed;
                if (inject_outage && t >= 6.34 && t <= 6.60) peak_reconnect_a = std::max(peak_reconnect_a, i_feed);
                const double i_load = out.sup.disconnect ? 1.5 : 0.65;
                v_bus = std::min(24.5, std::max(0.0, v_bus + 0.002 * (i_feed - i_load) / 0.015));

                // Gripper first-order contact closure
                double grip_tgt = 0.0;
                if (out.prot.enabled[6] && out.grip_cmd_n > 0.0 && (out.sup.state >= 35)) grip_tgt = out.grip_cmd_n;
                else if (out.prot.enabled[6] && out.grip_cmd_n < 0.0) grip_tgt = 0.0;
                else if (!out.prot.enabled[6]) grip_tgt = grip_n;  // passive self-lock retains grip
                grip_n += (0.002 / 0.06) * (grip_tgt - grip_n);

                // Brake state & 6-DOF plant integration (2x 1 ms substeps)
                if (!out.prot.brake_release) {
                    if (!brake_latched) {
                        q_latch = q;
                        brake_latched = true;
                    }
                } else {
                    brake_latched = false;
                }
                const Vec6 g_load = GravityAndReferenceCore::gravity_ff(q, part_lifted ? 0.120 : 0.0);
                for (int sub = 0; sub < 2; ++sub) {
                    for (int j = 0; j < 6; ++j) {
                        double tau_brk = 0.0;
                        if (brake_latched && (j >= 1 && j <= 4)) {
                            tau_brk = -120.0 * (q[j] - q_latch[j]) - 4.0 * dq[j];
                        }
                        const double ddq = (out.tau_cmd_nm[j] - g_load[j] - kBvis[j] * dq[j] + tau_brk) / kJeff[j];
                        dq[j] += 0.001 * ddq;
                        q[j] += 0.001 * dq[j];
                    }
                }
            }

            if (!inject_outage && (!saw_100 || max_track_deg > 2.0)) {
                throw std::runtime_error("Closed-loop SIL CL_NominalPickPlace failed state 100 or tracking gate");
            }
            if (inject_outage) {
                const double lead_ms = (re_en_t >= 0.0 && brk_rel_t >= 0.0) ? 1000.0 * (brk_rel_t - re_en_t) : -1.0;
                if (!saw_fresh_30 || std::abs(lead_ms - 60.0) > 0.1 || peak_reconnect_a >= 12.0) {
                    throw std::runtime_error("Closed-loop SIL CL_PowerLossAndRecovery failed recovery/pretorque/inrush gate");
                }
            }
        };

        std::ofstream cl_ofs(out_dir + "/c3_cpp_closed_loop.csv");
        cl_ofs << "Scenario,Time_s,State,BrakeRelease,Bus_V,Q2_rad,QRef2_rad,TauCmd2_Nm,GripCmd_N\n";
        run_closed_loop("CL_NominalPickPlace", 10.9, false, cl_ofs);
        run_closed_loop("CL_PowerLossAndRecovery", 16.2, true, cl_ofs);
        std::cout << "[C3 C++17 ClosedLoop SIL] 2/2 closed-loop dynamical plant tests PASSED.\n";

        std::sort(step_us_list.begin(), step_us_list.end());
        double sum_us = 0.0;
        for (double v : step_us_list) sum_us += v;
        const double mean_us = sum_us / static_cast<double>(step_us_list.size());
        const double p99_us = step_us_list[static_cast<std::size_t>(0.99 * static_cast<double>(step_us_list.size() - 1))];
        const double max_us = step_us_list.back();

        std::ofstream jfs(out_dir + "/c3_cpp_bench.json");
        jfs << "{\n"
            << "  \"TotalTicks\": " << step_us_list.size() << ",\n"
            << "  \"MaxGravityFfErrVsMatlabNm\": " << std::scientific << std::setprecision(6) << max_grav_err << ",\n"
            << "  \"MeanStepUs\": " << std::fixed << std::setprecision(3) << mean_us << ",\n"
            << "  \"P99StepUs\": " << p99_us << ",\n"
            << "  \"MaxStepUs\": " << max_us << ",\n"
            << "  \"Budget500HzUs\": 2000.0\n"
            << "}\n";

        std::cout << "[C3 C++17 SIL] Ticks=" << step_us_list.size()
                  << " | MaxGravErr=" << std::scientific << std::setprecision(3) << max_grav_err
                  << " Nm | StepLatency mean=" << std::fixed << std::setprecision(2) << mean_us
                  << " us, p99=" << p99_us << " us (budget 2000 us)\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[C3 C++17 SIL ERROR] " << ex.what() << "\n";
        return 1;
    }
}
