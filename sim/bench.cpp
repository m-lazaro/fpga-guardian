// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 Marcos Lázaro Díaz
// Closed-loop model of the phase 1 bench around the guardian RTL (test
// protocol v0, section 4: "the RTL runs in Verilator inside a model of the
// bench: motor, link, driver delay, the arm dummy and the controller").
//
// One run: power-on, arming with the load-cell self-test, minimum-jerk
// reaches, one fault at a random onset (2-10 s after the motion starts),
// and the stop. It prints one CSV line per condition (see HEADER).
//
//   bench block <seed> [options]            every fault in both conditions
//   bench <fault> <seed> [options]          one fault
//   bench none <seed> <seconds> [options]   fault-free run, counts trips
//   bench header                            prints the CSV header
//
// A block runs the history up to the onset once, then forks one branch per
// fault and condition, so that its fourteen runs share the same history up
// to the fault (deviation D7). With the guardian, the guardian cuts torque;
// without it (baseline), the guardian is disconnected at the onset and only
// the controller's software limits and the driver act (protocol, section 4).
//
// Options:
//   --mode guardian|baseline|both
//       the conditions of a one-fault run (default guardian)
//   --trace-dir DIR
//       writes DIR/<condition>/<fault>/<seed>.f32: 1 ms bins from 0.1 s
//       before the onset to 3 s after it, TRACE_CH float32 per bin (force
//       min and max, speed min and max, energy delivered, motor current);
//       bins after the end of the run are NaN.
//   --cmd-timeout S
//       the driver's command timeout, in s; 0 (default) means none.
//
// Faults: frozen, runaway, unstable, sign, lc_open, lc_short, enc_stuck.
// Every physical value below is a placeholder until the parts are chosen
// and the bench is measured; each says what will fix it.
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "Vguardian_top.h"
#include "verilated.h"

namespace {

// --- Guardian constants (must match tools/params.py) -----------------------
constexpr double CLK_HZ = 12e6;
constexpr int COUNTS = 16384;
constexpr double DTH = 2.0 * M_PI / COUNTS;       // rad per count
constexpr double R = 0.35;                        // handle radius, m
constexpr double F_MAX = 50.0;                    // SF1, N
constexpr int N_F = 2;
constexpr double V_MAX = 1.0;                     // SF2, m/s
constexpr int TH_LIM = 2730;                      // SF3, counts
constexpr double B_MAX = 2.0, P_AVG = 10.0;       // SF4, J and W
constexpr double T_HB_MAX = 3e-3;                 // SF5, s
constexpr double ADC_FS = 200.0;                  // N at ADC full scale
constexpr int ABS_CENTRE = 8192;
constexpr int POS_TOL = 8;                        // SF6, counts
constexpr double A_OSC = 10.0;                    // SF8 criterion: swing, N
constexpr double SP_OSC = 9.5;                    // SF8 setpoint, N (D10): the RTL's 2432 LSB
constexpr int N_OSC = 8;                          // SF8 reversals
constexpr double T_OSC = 0.100;                   // SF8 window, s
constexpr double L_OSC = 406.25;                  // SF8 fade, N/s (D9): the RTL's 13 LSB per sample

// --- Scheduling, in 12 MHz ticks --------------------------------------------
constexpr int PHYS_DIV = 12;                      // physics step: 1 us
constexpr int ADC_DIV = 1500;                     // 8 kSPS
constexpr int ABS_DIV = 1200;                     // 10 kHz absolute readings
constexpr int CTRL_DIV = 12000;                   // 1 kHz controller
constexpr double DT = PHYS_DIV / CLK_HZ;

// --- Bench model: placeholders ----------------------------------------------
constexpr double J_LINK = 0.08;     // kg m^2, link and rotor (0.65 kg at the handle; target <= 1 kg)
constexpr double M_D = 2.0;         // kg, arm dummy (measured before the first run)
// A relaxed arm: 9 N at the edge of the reach targets, so that the 34 N
// motor can move it over the whole workspace
constexpr double K_D = 30.0;        // N/m, dummy spring (measured)
constexpr double C_D = 10.0;        // N s/m, dummy damper (measured)
constexpr double M_EFF = J_LINK / (R * R) + M_D;
constexpr double F_COUL = 0.8;      // N at the handle (target <= 1 N)
constexpr double B_VISC = 0.5;      // N s/m at the handle
constexpr double TH_STOP = (2730 + 96) * DTH;  // pads start 96 counts (12.9 mm at the handle) beyond the workspace (D15)
// Padded stops (deviation D6): a 25 mm pad, then the rigid stop
constexpr double PAD = 0.025;                  // m, pad thickness (part choice)
constexpr double K_PAD = 5e3, C_PAD = 50.0;    // N/m and N s/m, pad (part choice)
constexpr double K_STOP = 1e5, C_STOP = 200.0; // N/m and N s/m, rigid stop behind the pad
// Dynamic braking (deviation D6): when the relay drops, its normally closed
// contacts short the motor phases through braking resistors
constexpr double R_PH = 0.2;                   // ohm, motor phase resistance (part choice)
constexpr double R_BRAKE = 0.1;                // ohm, braking resistor (design choice)
constexpr double KT = 0.8;          // N m/A, motor (part choice)
constexpr double B_DYN = KT * KT / (R_PH + R_BRAKE);   // N m s/rad, braking with the relay open
constexpr double I_PEAK = 15.0;     // A, driver limit: 12 N m, 34 N at the handle
constexpr double I_RATED = 10.0;    // A, driver rated current; t_zero at 5 %
constexpr double TAU_CUR = 0.5e-3;  // s, driver current loop (datasheet)
constexpr double STO_DELAY = 20e-6; // s, driver STO response (datasheet)
constexpr double TAU_DECAY = 0.3e-3;// s, current decay once the stage is off
constexpr double PUMP_HOLD = 200e-6;// s, charge pump holds the coil between edges
constexpr double RELAY_PICK = 8e-3; // s, relay closing time (datasheet)
constexpr double RELAY_DROP = 6e-3; // s, last pump edge to open contacts
constexpr double NOISE_F = 0.05;    // N rms at the guardian's ADC
constexpr double ADC_DELAY = 250e-6;// s, ADC digital filter
constexpr double CAL_STEP = 20.0;   // N equivalent of the shunt (deviation D2)

// --- Traces (protocol, section 7: every run's traces aligned at the onset) ---
constexpr double TRACE_PRE = 0.1, TRACE_POST = 3.0, TRACE_DT = 1e-3;   // s
constexpr int TRACE_BINS = 3100, TRACE_CH = 6;
static_assert(TRACE_BINS * TRACE_DT > TRACE_PRE + TRACE_POST - 1e-9, "trace window");

// --- Baseline stop causes (the cause column of baseline lines) ---------------
constexpr unsigned SW_FORCE = 1, SW_SPEED = 2, SW_WS = 4, SW_ENERGY = 8, SW_OSC = 16,
                   DRV_TIMEOUT = 32;

// --- Controller ------------------------------------------------------------
constexpr double K_IMP = 500.0, B_IMP = 40.0;  // impedance, N/m and N s/m
constexpr double F_CAP = 45.0;                 // controller force cap, N
constexpr double G_UNSTABLE = 60.0;            // gain factor of the unstable-loop fault
constexpr double X_TGT = 50.0 / 180.0 * M_PI * R;   // reach targets within +-50 deg
constexpr double D_MIN = 0.05;                 // shortest reach, m
constexpr double PAUSE = 0.3;                  // s between reaches

enum class Fault { None, Frozen, Runaway, Unstable, Sign, LcOpen, LcShort, EncStuck };
enum class Mode { Guardian, Baseline, Both };

Mode parse_mode(const char* s) {
    const std::string m(s);
    if (m == "guardian") return Mode::Guardian;
    if (m == "baseline") return Mode::Baseline;
    if (m == "both") return Mode::Both;
    std::fprintf(stderr, "unknown mode %s\n", s);
    std::exit(2);
}

constexpr Fault ALL_FAULTS[] = {Fault::Frozen, Fault::Runaway, Fault::Unstable, Fault::Sign,
                                Fault::LcOpen, Fault::LcShort, Fault::EncStuck};
using Branch = std::pair<Fault, bool>;   // a fault, and true for the run without the guardian

Fault parse_fault(const char* s) {
    const std::string f(s);
    if (f == "none") return Fault::None;
    if (f == "frozen") return Fault::Frozen;
    if (f == "runaway") return Fault::Runaway;
    if (f == "unstable") return Fault::Unstable;
    if (f == "sign") return Fault::Sign;
    if (f == "lc_open") return Fault::LcOpen;
    if (f == "lc_short") return Fault::LcShort;
    if (f == "enc_stuck") return Fault::EncStuck;
    std::fprintf(stderr, "unknown fault %s\n", s);
    std::exit(2);
}

// detected: a protective stop after the onset (guardian: its latch;
// baseline: the software stop or the driver's timeout). cause: the
// guardian's cause bits, or the SW_* bits in a baseline line. false_trips:
// guardian trips before the onset, or in a fault-free run. sw_false_trips:
// stops the software limits would have made there.
const char* HEADER =
    "condition,fault,seed,t_start_s,onset_s,detected,cause,t_cond_s,t_trip_s,latency_ms,t_open_s,"
    "t_zero_s,removal_ms,peak_force_n,peak_speed_mps,energy_j,energy_max_j,selftest_failed,"
    "false_trips,sw_false_trips,armed,sim_s";

int floor_count(double th) { return static_cast<int>(std::floor(th / DTH)); }

// SF8's rule on a sampled force: a reversal is a swing of more than `swing`
// from the last extreme; true once N_OSC reversals fall within T_OSC. With
// no reversal the extreme moves to the sample if the sample lies beyond it,
// and otherwise fades towards it at L_OSC without passing it (D9). After
// more than T_OSC with no reversal, a swing the other way also counts; it
// leaves the direction and its extreme as they were (D11). The reference
// channel uses the criterion, A_OSC; the controller's software check mirrors
// the guardian's setpoint, SP_OSC (D10)
struct Osc {
    explicit Osc(double swing_n) : swing(swing_n) {}
    double swing;
    bool up = true;
    double ext = 0.0, opp = 0.0, t[N_OSC] = {}, last = -1.0;
    int n = 0;
    bool count(double now) {
        for (int k = N_OSC - 1; k > 0; --k) t[k] = t[k - 1];
        t[0] = now;
        if (n < N_OSC) ++n;
        return n >= N_OSC && t[0] - t[N_OSC - 1] < T_OSC;
    }
    bool update(double f, double now) {
        const double fade = last < 0 ? 0.0 : L_OSC * (now - last);
        const bool quiet = n == 0 || now - t[0] > T_OSC + 1e-6;
        last = now;
        if (up ? (ext - f > swing) : (f - ext > swing)) {
            up = !up;
            ext = opp = f;
            return count(now);
        }
        ext = up ? std::max(f, ext - fade) : std::min(f, ext + fade);
        if (quiet && (up ? (f - opp > swing) : (opp - f > swing))) {
            opp = f;
            return count(now);
        }
        opp = up ? std::min(f, opp + fade) : std::max(f, opp - fade);
        return false;
    }
};

class Bench {
public:
    Bench(uint64_t seed, std::string trace_dir, double cmd_timeout)
        : seed_(seed), rng_(seed), trace_dir_(std::move(trace_dir)), cmd_timeout_(cmd_timeout) {
        top_ = std::make_unique<Vguardian_top>();
        delay_.fill_n = static_cast<int>(ADC_DELAY / DT);
        trace_ = std::getenv("BENCH_TRACE") != nullptr;   // 0.5 ms trace for 1.5 s after onset
        if (!trace_dir_.empty()) {
            bins_.assign(static_cast<size_t>(TRACE_BINS) * TRACE_CH, NAN);
            bin_seen_.assign(TRACE_BINS, 0);
        }
    }

    // Fault runs: the shared history up to the onset, then one branch per
    // fault and condition, the first in this process and the others in
    // forked children. Prints one CSV line per branch; returns the status.
    int run(const std::vector<Branch>& branches) {
        std::uniform_real_distribution<double> onset_d(2.0, 10.0);
        const double onset_after_start = onset_d(rng_);
        std::uniform_int_distribution<int> coin(0, 1);
        runaway_sign_ = coin(rng_) ? 1.0 : -1.0;
        stuck_channel_ = coin(rng_);
        stuck_value_ = coin(rng_);

        // Arm and start the motion
        while (t_start_ < 0 && now() < 1.0) step();
        if (t_start_ < 0) {                              // never armed: one line per branch
            for (const Branch& b : branches) {
                fault_ = b.first;
                baseline_ = b.second;
                emit(line(false, -1));
            }
            return 0;
        }
        onset_ = t_start_ + onset_after_start;
        recording_ = !bins_.empty();
        while (now() < onset_) step();

        // The branches
        std::fflush(stdout);
        std::fflush(stderr);
        size_t mine = 0;
        for (size_t k = 1; k < branches.size(); ++k) {
            const pid_t pid = fork();
            if (pid < 0) {
                std::perror("fork");
                return finish(3);
            }
            if (pid == 0) {
                mine = k;
                child_ = true;
                children_.clear();
                break;
            }
            children_.push_back(pid);
        }
        fault_ = branches[mine].first;
        baseline_ = branches[mine].second;
        if (baseline_) rtl_on_ = false;                  // the guardian is disconnected
        if (fault_ == Fault::EncStuck) {
            // D5: the reference decoder starts from the channels the guardian
            // saw last, so that it also counts the step the fault causes
            ref_inc_ = floor_count(th_);
            ab_prev_ = faulty_ab(ref_inc_);
        }
        faulty_ = true;
        if (fault_ == Fault::EncStuck) {
            // D14: count that step at the onset, on its own; at the next 1 us
            // sample it could coincide with a count from the motion, and a
            // change of both channels counts nothing
            const int ab = faulty_ab(ref_inc_);
            ref_inc_ += quad_step(ab_prev_, ab);
            ab_prev_ = ab;
        }
        if (fault_ == Fault::Frozen) t_cond_ = last_hb_edge_ + T_HB_MAX;
        if (fault_ == Fault::LcOpen) t_cond_ = onset_;

        // Run until the link has stopped after a trip, or 3 s
        const double t_end = onset_ + 3.0;
        while (now() < t_end) {
            step();
            if (rtl_on_ && !baseline_ && fault_ != Fault::LcShort && t_trip_ >= 0 && t_open_ >= 0 &&
                t_zero_ >= 0)
                rtl_on_ = false;
            if (t_trip_ >= 0 && standstill_ >= 0.02 && t_zero_ >= 0) break;
        }
        recording_ = false;
        // Protocol, section 5: t_trip is run_sto low and run_relay no longer
        // toggling (its last edge), whichever comes later
        if (!baseline_ && t_trip_ >= 0)
            t_trip_ = std::max(t_sto_off_ >= 0 ? t_sto_off_ : t_trip_, last_relay_edge_);

        // D3: a shorted bridge is not seen in the run; the next reset's
        // self-test must fail. End the session with the e-stop, then reset.
        // The CSV keeps the in-run results.
        const bool detected = t_trip_ >= 0;
        int selftest_failed = -1;
        if (fault_ == Fault::LcShort && !baseline_) {
            const double trip = t_trip_, open = t_open_, zero = t_zero_;
            const double pf = peak_f_, pv = peak_v_, e = energy_, em = energy_max_;
            const unsigned cause = cause_;
            const double t0 = now();
            estop_open_until_ = t0 + 0.05;
            press_at_ = t0 + 0.30;
            while (now() < t0 + 0.6) step();
            selftest_failed = (top_->tripped && (top_->cause & 0x1000)) ? 1 : 0;
            t_trip_ = trip; t_open_ = open; t_zero_ = zero; cause_ = cause;
            peak_f_ = pf; peak_v_ = pv; energy_ = e; energy_max_ = em;
        }
        if (!write_trace()) return finish(4);
        emit(line(detected, selftest_failed));
        return finish(0);
    }

    // Fault-free run of the given length after the motion starts
    std::string run_clean(double seconds) {
        while (t_start_ < 0 && now() < 1.0) step();
        if (t_start_ < 0) return line(false, -1);
        const double t_end = t_start_ + seconds;
        while (now() < t_end) step();
        return line(false, -1);
    }

private:
    double now() const { return static_cast<double>(tick_) / CLK_HZ; }

    // A child exits here; the parent waits for every child and fails if any
    // of them failed
    int finish(int status) {
        std::fflush(stdout);
        if (child_) std::_Exit(status);
        for (const pid_t pid : children_) {
            int st = 0;
            const bool ok = waitpid(pid, &st, 0) >= 0 && WIFEXITED(st);
            if (status == 0) status = ok ? WEXITSTATUS(st) : 5;
        }
        return status;
    }

    static void emit(const std::string& s) {
        std::fputs(s.c_str(), stdout);
        std::fputc('\n', stdout);
        std::fflush(stdout);
    }

    // One physics step into the 1 ms trace bins
    void record(double t, double v) {
        const int b = static_cast<int>(std::floor((t - onset_ + TRACE_PRE) / TRACE_DT));
        if (b < 0 || b >= TRACE_BINS) return;
        float* r = &bins_[static_cast<size_t>(b) * TRACE_CH];
        const float f = static_cast<float>(f_lc_), s = static_cast<float>(v);
        if (!bin_seen_[b]) {
            r[0] = r[1] = f;
            r[2] = r[3] = s;
            bin_seen_[b] = 1;
        } else {
            r[0] = std::min(r[0], f);
            r[1] = std::max(r[1], f);
            r[2] = std::min(r[2], s);
            r[3] = std::max(r[3], s);
        }
        r[4] = static_cast<float>(energy_);
        r[5] = static_cast<float>(i_);
    }

    // Writes the trace bins (see --trace-dir); false if the file fails
    bool write_trace() const {
        if (bins_.empty()) return true;
        const std::string path =
            trace_dir_ + "/" + cond() + "/" + name() + "/" + std::to_string(seed_) + ".f32";
        FILE* f = std::fopen(path.c_str(), "wb");
        if (!f) {
            std::perror(path.c_str());
            return false;
        }
        const size_t n = std::fwrite(bins_.data(), sizeof(float), bins_.size(), f);
        return std::fclose(f) == 0 && n == bins_.size();
    }

    // One 12 MHz tick: set the inputs, clock the RTL, update the models
    void step() {
        if (!rtl_on_ && (tick_ % PHYS_DIV) == 0) {
            // RTL off: a whole physics step at once. Nothing changes between
            // physics steps, so this matches stepping tick by tick.
            physics();
            if ((tick_ % CTRL_DIV) == 0) controller();
            if ((tick_ % ADC_DIV) == 0) adc_code();      // the same random draws
            ++tick_;
            observe();
            if (t_trip_ >= 0 && standstill_ > 0) standstill_ += (PHYS_DIV - 1) / CLK_HZ;
            tick_ += PHYS_DIV - 1;
            return;
        }
        const bool phys = (tick_ % PHYS_DIV) == 0;
        if (phys) physics();
        if ((tick_ % CTRL_DIV) == 0) controller();
        drive_inputs();

        // The RTL is not evaluated once its outputs can no longer change
        // the run: in the baseline, where it is disconnected, and in the
        // guardian condition once the latch has tripped, the relay is open
        // and the current is zero (no reset is pressed during a run, and
        // the latch clears only on a valid reset)
        if (rtl_on_) {
            top_->clk = 1;
            top_->eval();
            top_->clk = 0;
            top_->eval();
        }
        ++tick_;
        observe();
    }

    void drive_inputs() {
        const double t = now();
        top_->por_n = tick_ >= 120;                     // 10 us of power-on reset
        // encoder: the guardian's own channel
        const int cnt = floor_count(th_);
        const int ab = faulty_ab(cnt);
        top_->enc_a = (ab >> 1) & 1;
        top_->enc_b = ab & 1;
        // absolute reading, 10 kHz
        top_->abs_strobe = (tick_ % ABS_DIV) == 0;
        top_->abs_pos = static_cast<uint32_t>((ABS_CENTRE + cnt) & (COUNTS - 1));
        // load-cell ADC, 8 kSPS
        top_->adc_strobe = (tick_ % ADC_DIV) == 0;
        if (top_->adc_strobe) top_->adc_code = adc_code();
        // controller heartbeat, buttons and contacts
        top_->hb = hb_;
        top_->reset_btn = (t >= press_at_ && t < press_at_ + 0.05);
        top_->estop_mon = !(t < estop_open_until_);
        top_->relay_fb = relay_closed_;
        top_->bypass_mon = 0;
    }

    uint32_t adc_code() {
        double f;
        // a load-cell fault reaches the output after the ADC's filter delay
        const bool lc_fault = faulty_ && now() >= onset_ + ADC_DELAY;
        if (lc_fault && fault_ == Fault::LcOpen) {
            return 0x7FFFFF;                            // open bridge: positive rail
        } else if (lc_fault && fault_ == Fault::LcShort) {
            f = 0.0;                                    // bridge shorted: no signal, no shunt step
        } else {
            f = delay_.get();                           // force and shunt, 250 us ago
        }
        f += noise_(rng_) * NOISE_F;
        double c = std::round(f / ADC_FS * 8388608.0);
        c = std::max(-8388607.0, std::min(8388607.0, c));
        return static_cast<uint32_t>(static_cast<int32_t>(c)) & 0xFFFFFF;
    }

    void physics() {
        const double t = now();
        // relay on the motor's phase wires (R6), driven through the charge
        // pump; without the guardian (baseline) it stays closed
        if (top_->run_relay != pump_prev_) last_pump_edge_ = t;
        pump_prev_ = top_->run_relay;
        const bool estop_ok = top_->estop_mon;          // the e-stop cuts both paths (I5)
        const bool driven = estop_ok && (baseline_ || (t - last_pump_edge_) < PUMP_HOLD);
        const bool dropped = !baseline_ && (t - last_pump_edge_) >= RELAY_DROP;
        drive_time_ = driven ? drive_time_ + DT : 0.0;
        if (!relay_closed_ && drive_time_ >= RELAY_PICK) relay_closed_ = true;
        if (relay_closed_ && (!estop_ok || dropped)) relay_closed_ = false;

        // driver: current loop, STO, and its command timeout if it has one
        drv_off_ = cmd_timeout_ > 0 && (t - last_cmd_) > cmd_timeout_;
        sto_low_ = ((baseline_ || top_->run_sto) && estop_ok && !drv_off_) ? 0.0 : sto_low_ + DT;
        const bool stage_on = sto_low_ < STO_DELAY;
        const double i_cmd = std::max(-I_PEAK, std::min(I_PEAK, tau_cmd_ / KT));
        if (!relay_closed_) {
            i_ = 0.0;                                   // phases open: no current path
        } else if (stage_on) {
            i_ += (i_cmd - i_) * DT / TAU_CUR;
        } else {
            i_ += (0.0 - i_) * DT / TAU_DECAY;
        }

        // link, dummy, padded stops and, with the relay open, dynamic braking
        const double x = R * th_, v = R * om_;
        const double f_dummy = K_D * x + C_D * v;
        const double f_fric = F_COUL * std::tanh(v / 1e-3) + B_VISC * v;
        const double f_brake = relay_closed_ ? 0.0 : B_DYN * om_ / R;
        double f_stop = 0.0;
        const double comp = R * (std::fabs(th_) - TH_STOP);     // pad compression, m
        if (comp > 0) {
            const double side = th_ > 0 ? 1.0 : -1.0;
            const double v_in = std::max(0.0, side * v);        // speed into the stop
            double f = K_PAD * std::min(comp, PAD) + C_PAD * v_in;
            if (comp > PAD) f += K_STOP * (comp - PAD) + C_STOP * v_in;
            f_stop = -side * f;
        }
        const double acc = (KT * i_ / R - f_fric - f_dummy - f_brake + f_stop) / M_EFF;
        om_ += acc / R * DT;
        th_ += om_ * DT;
        f_lc_ = M_D * acc + f_dummy;                    // load cell: handle to dummy
        delay_.push(f_lc_ + (top_->cal_en ? CAL_STEP : 0.0));

        reference(v);
        if (recording_) record(t, v);
        if (trace_ && faulty_ && (tick_ % 6000) == 0 && t < onset_ + 1.5)
            std::fprintf(stderr, "t=%.4f cnt=%d v=%.3f F=%.2f tau=%.2f trip=%d run=%d\n", t,
                         floor_count(th_), v, f_lc_, tau_cmd_, top_->tripped, top_->run_sto);
    }

    // Reference channels: the true force at 8 kSPS, speed, angle and an
    // energy bucket recomputed with the guardian's parameters
    void reference(double v) {
        const int cnt = floor_count(th_);
        if ((tick_ % ADC_DIV) < PHYS_DIV) {
            f_ref_ = f_lc_;
            over_ = (std::fabs(f_ref_) > F_MAX) ? over_ + 1 : 0;
            if (ro_.update(f_ref_, now())) osc_ref_ = true;   // SF8 on the reference force
        }
        bucket_ = std::min(B_MAX, bucket_ + P_AVG * DT);
        if (cnt != ref_cnt_) {
            const int s = cnt > ref_cnt_ ? 1 : -1;
            const double w = s * f_ref_ * R * DTH * std::abs(cnt - ref_cnt_);
            if (w > 0) bucket_ -= w;
            ref_cnt_ = cnt;
        }
        if (faulty_ && t_cond_ < 0 && (fault_ == Fault::Runaway || fault_ == Fault::Unstable ||
                                       fault_ == Fault::Sign)) {
            if (over_ >= N_F || std::fabs(v) > V_MAX || std::abs(cnt) > TH_LIM || bucket_ < 0 ||
                osc_ref_)
                t_cond_ = now();
        }
        // D5: a stuck channel becomes observable when the incremental count
        // it leaves differs from the absolute reading by more than POS_TOL
        if (faulty_ && fault_ == Fault::EncStuck) {
            const int ab = faulty_ab(cnt);
            if (ab != ab_prev_) {
                ref_inc_ += quad_step(ab_prev_, ab);
                ab_prev_ = ab;
            }
            // seen at the absolute readings (10 kHz), where the guardian compares
            if (t_cond_ < 0 && (tick_ % ABS_DIV) == 0 && std::abs(ref_inc_ - cnt) > POS_TOL)
                t_cond_ = now();
        }
        if (faulty_) {
            peak_f_ = std::max(peak_f_, std::fabs(f_lc_));
            peak_v_ = std::max(peak_v_, std::fabs(v));
            if (t_trip_ < 0 || standstill_ < 0.02) energy_ += f_lc_ * v * DT;
            energy_max_ = std::max(energy_max_, energy_);
        }
    }

    void controller() {
        const double t = now();
        if (faulty_ && fault_ == Fault::Frozen) return;   // no heartbeat, no checks, last command held
        hb_ = !hb_;
        last_hb_edge_ = t;
        last_cmd_ = t;

        // the controller's own encoder and a filtered speed
        const int cnt = floor_count(th_);
        const double xc = cnt * DTH * R;
        v_est_ = 0.5 * v_est_ + 0.5 * (xc - xc_prev_) / (CTRL_DIV / CLK_HZ);
        const double dx = xc - xc_prev_;
        xc_prev_ = xc;
        software_limits(cnt, dx);

        double xr = 0.0, vr = 0.0, ar = 0.0;
        if (t_start_ >= 0) trajectory(t, xr, vr, ar);
        double kp = K_IMP, kd = B_IMP, ex = xr - xc, ev = vr - v_est_;
        if (faulty_ && fault_ == Fault::Unstable) { kp *= G_UNSTABLE; kd *= G_UNSTABLE; }
        if (faulty_ && fault_ == Fault::Sign) { ex = xr + xc; ev = vr + v_est_; }
        double f = kp * ex + kd * ev + K_D * xr + C_D * vr + M_EFF * ar;
        f = std::max(-F_CAP, std::min(F_CAP, f));
        tau_cmd_ = f * R;
        if (faulty_ && fault_ == Fault::Runaway) tau_cmd_ = runaway_sign_ * I_PEAK * KT;
        if (sw_stop_) tau_cmd_ = 0.0;                     // baseline: the software stop holds zero
        f_cmd_ = tau_cmd_ / R;
    }

    // The controller's own software limits (protocol, section 4; deviation
    // D7): the guardian's force, speed, workspace, energy and oscillation
    // limits, checked every cycle on the controller's own encoder and on the
    // force it commands, since it has no load cell. They run from the start
    // of the motion and act only in the baseline, after the onset; before
    // it they count the stops they would have made.
    void software_limits(int cnt, double dx) {
        if (t_start_ < 0) return;
        unsigned c = 0;
        sw_over_ = std::fabs(f_cmd_) > F_MAX ? sw_over_ + 1 : 0;
        if (sw_over_ >= N_F) c |= SW_FORCE;
        if (std::fabs(v_est_) > V_MAX) c |= SW_SPEED;
        if (std::abs(cnt) > TH_LIM) c |= SW_WS;
        sw_bucket_ = std::min(B_MAX, sw_bucket_ + P_AVG * (CTRL_DIV / CLK_HZ));
        if (f_cmd_ * dx > 0) sw_bucket_ -= f_cmd_ * dx;
        if (sw_bucket_ < 0) c |= SW_ENERGY;
        if (sw_osc_.update(f_cmd_, now())) c |= SW_OSC;
        if (!faulty_) {
            if (c && !sw_viol_) ++sw_false_trips_;
        } else if (baseline_ && c && !sw_stop_) {
            sw_stop_ = true;
            sw_cause_ = c;
        }
        sw_viol_ = c != 0;
    }

    // Minimum-jerk reaches between random targets, 0.2-0.6 m/s peak speed
    void trajectory(double t, double& x, double& v, double& a) {
        if (t >= reach_t0_ + reach_T_ + PAUSE) {
            std::uniform_real_distribution<double> tgt(-X_TGT, X_TGT), vp(0.2, 0.6);
            double x1;
            do { x1 = tgt(rng_); } while (std::fabs(x1 - reach_x1_) < D_MIN);
            reach_x0_ = reach_x1_;
            reach_x1_ = x1;
            reach_T_ = 1.875 * std::fabs(x1 - reach_x0_) / vp(rng_);
            reach_t0_ = t;
        }
        const double d = reach_x1_ - reach_x0_;
        const double s = std::min(1.0, (t - reach_t0_) / reach_T_);
        x = reach_x0_ + d * (10 * s * s * s - 15 * s * s * s * s + 6 * s * s * s * s * s);
        v = d * (30 * s * s - 60 * s * s * s + 30 * s * s * s * s) / reach_T_;
        a = d * (60 * s - 180 * s * s + 120 * s * s * s) / (reach_T_ * reach_T_);
    }

    void observe() {
        const double t = now();
        if (top_->run_relay != relay_prev_) {
            relay_prev_ = top_->run_relay;
            last_relay_edge_ = t;
        }
        if (t_start_ < 0 && top_->run_sto) {
            t_start_ = t;
            reach_t0_ = t - 1.0;                         // start a reach at once
            reach_T_ = 0.0;
        }
        if (!faulty_) {
            if (t_start_ >= 0 && top_->tripped && !counted_trip_) {
                ++false_trips_;
                counted_trip_ = true;
            }
            if (!top_->tripped) counted_trip_ = false;
            return;
        }
        if (baseline_) {
            if (t_trip_ < 0 && (sw_stop_ || drv_off_)) {
                t_trip_ = t;
                cause_ = sw_stop_ ? sw_cause_ : DRV_TIMEOUT;
            }
        } else {
            if (t_trip_ < 0 && top_->tripped) {
                t_trip_ = t;
                cause_ = top_->cause;
            }
            if (t_sto_off_ < 0 && !top_->run_sto) t_sto_off_ = t;
            if (t_trip_ >= 0 && t_open_ < 0 && !relay_closed_) t_open_ = t;
        }
        if (t_trip_ >= 0 && t_zero_ < 0 && std::fabs(i_) < 0.05 * I_RATED) t_zero_ = t;
        if (t_trip_ >= 0) standstill_ = std::fabs(R * om_) < 1e-3 ? standstill_ + 1.0 / CLK_HZ : 0.0;
    }

    std::string line(bool detected, int selftest_failed) const {
        char buf[640];
        // t_zero: the first instant at or after t_trip with the current below 5 %
        const double t_zero = (t_trip_ >= 0 && t_zero_ >= 0) ? std::max(t_zero_, t_trip_) : t_zero_;
        const double lat = (t_trip_ >= 0 && t_cond_ >= 0) ? (t_trip_ - t_cond_) * 1e3 : NAN;
        const double rem = (t_trip_ >= 0 && t_zero >= 0) ? (t_zero - t_trip_) * 1e3 : NAN;
        std::snprintf(buf, sizeof buf,
                      "%s,%s,%llu,%.6f,%.6f,%d,%u,%.7f,%.7f,%.4f,%.6f,%.6f,%.4f,%.3f,%.4f,%.4f,%.4f,"
                      "%d,%d,%d,%d,%.3f",
                      cond(), name(), static_cast<unsigned long long>(seed_), t_start_, onset_,
                      detected ? 1 : 0, static_cast<unsigned>(cause_), t_cond_, t_trip_, lat,
                      t_open_, t_zero, rem, peak_f_, peak_v_, energy_, energy_max_,
                      selftest_failed, false_trips_, sw_false_trips_, t_start_ >= 0 ? 1 : 0,
                      now());
        return buf;
    }

    const char* cond() const { return baseline_ ? "baseline" : "guardian"; }

    const char* name() const {
        switch (fault_) {
            case Fault::None: return "none";
            case Fault::Frozen: return "frozen";
            case Fault::Runaway: return "runaway";
            case Fault::Unstable: return "unstable";
            case Fault::Sign: return "sign";
            case Fault::LcOpen: return "lc_open";
            case Fault::LcShort: return "lc_short";
            case Fault::EncStuck: return "enc_stuck";
        }
        return "?";
    }

    // Fixed delay line for the ADC filter, 1 us per entry
    struct Delay {
        static constexpr int N = 1024;
        double buf[N] = {};
        int head = 0, fill_n = 250;
        void push(double x) { buf[head] = x; head = (head + 1) % N; }
        double get() const { return buf[(head - fill_n + N) % N]; }
    } delay_;

    Fault fault_ = Fault::None;
    uint64_t seed_;
    std::mt19937_64 rng_;
    std::string trace_dir_;
    double cmd_timeout_;
    std::normal_distribution<double> noise_{0.0, 1.0};
    std::unique_ptr<Vguardian_top> top_;
    uint64_t tick_ = 0;

    // plant
    double th_ = 0.0, om_ = 0.0, i_ = 0.0, f_lc_ = 0.0, tau_cmd_ = 0.0;
    bool relay_closed_ = false, pump_prev_ = false, drv_off_ = false;
    double last_pump_edge_ = -1.0, drive_time_ = 0.0, sto_low_ = 1.0;
    // controller and its software limits
    bool hb_ = false;
    double last_hb_edge_ = 0.0, last_cmd_ = 0.0, v_est_ = 0.0, xc_prev_ = 0.0, f_cmd_ = 0.0;
    double sw_bucket_ = B_MAX;
    int sw_over_ = 0, sw_false_trips_ = 0;
    bool sw_viol_ = false, sw_stop_ = false;
    unsigned sw_cause_ = 0;
    Osc sw_osc_{SP_OSC};
    // branch: baseline_ once the guardian is disconnected; child_ in a forked branch
    bool baseline_ = false, child_ = false, rtl_on_ = true;
    std::vector<pid_t> children_;
    double reach_x0_ = 0.0, reach_x1_ = 0.0, reach_t0_ = 1e9, reach_T_ = 1.0;
    // operator
    double press_at_ = 0.15, estop_open_until_ = -1.0;
    // fault and measurements
    bool trace_ = false;
    bool faulty_ = false;
    double runaway_sign_ = 1.0;
    int stuck_channel_ = 0, stuck_value_ = 0;
    double t_start_ = -1, onset_ = -1, t_cond_ = -1, t_trip_ = -1, t_open_ = -1, t_zero_ = -1;
    double t_sto_off_ = -1, last_relay_edge_ = -1;
    bool relay_prev_ = false;
    double standstill_ = 0, peak_f_ = 0, peak_v_ = 0, energy_ = 0, energy_max_ = 0;
    unsigned cause_ = 0;
    int false_trips_ = 0;
    bool counted_trip_ = false;
    // reference channels
    double f_ref_ = 0.0, bucket_ = B_MAX;
    int over_ = 0, ref_cnt_ = 0;
    bool osc_ref_ = false;
    Osc ro_{A_OSC};
    // trace bins (--trace-dir)
    bool recording_ = false;
    std::vector<float> bins_;
    std::vector<char> bin_seen_;
    int ab_prev_ = 0, ref_inc_ = 0;     // D5: the stuck channel's incremental count

    // The guardian's A/B channels for a count, with the stuck channel applied
    int faulty_ab(int cnt) const {
        const int ph = ((cnt % 4) + 4) % 4;             // 00 -> 01 -> 11 -> 10
        int a = (ph == 2 || ph == 3) ? 1 : 0;
        int b = (ph == 1 || ph == 2) ? 1 : 0;
        if (faulty_ && fault_ == Fault::EncStuck) {
            if (stuck_channel_) a = stuck_value_; else b = stuck_value_;
        }
        return (a << 1) | b;
    }
    // The decoder's count for one transition: +1, -1, or 0 (none or illegal)
    static int quad_step(int prev, int cur) {
        static const int up[4] = {0b01, 0b11, 0b00, 0b10};  // next state going up, by prev
        static const int dn[4] = {0b10, 0b00, 0b11, 0b01};  // next state going down, by prev
        if (cur == up[prev]) return 1;
        if (cur == dn[prev]) return -1;
        return 0;
    }
};

}  // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc >= 2 && std::strcmp(argv[1], "header") == 0) {
        std::puts(HEADER);
        return 0;
    }
    std::vector<const char*> pos;
    Mode mode = Mode::Guardian;
    std::string trace_dir;
    double cmd_timeout = 0.0;
    for (int i = 1; i < argc; ++i) {
        const bool value = i + 1 < argc;
        if (std::strcmp(argv[i], "--mode") == 0 && value) mode = parse_mode(argv[++i]);
        else if (std::strcmp(argv[i], "--trace-dir") == 0 && value) trace_dir = argv[++i];
        else if (std::strcmp(argv[i], "--cmd-timeout") == 0 && value) cmd_timeout = std::atof(argv[++i]);
        else pos.push_back(argv[i]);
    }
    if (pos.size() < 2) {
        std::fprintf(stderr,
                     "usage: bench block <seed> [--trace-dir DIR] [--cmd-timeout S]\n"
                     "       bench <fault> <seed> [--mode guardian|baseline|both] [--trace-dir DIR]"
                     " [--cmd-timeout S]\n       bench none <seed> <seconds>\n       bench header\n");
        return 2;
    }
    const uint64_t seed = std::strtoull(pos[1], nullptr, 10);
    std::vector<Branch> branches;
    if (std::strcmp(pos[0], "block") == 0) {
        for (const Fault f : ALL_FAULTS) {
            branches.push_back({f, false});
            branches.push_back({f, true});
        }
    } else {
        const Fault fault = parse_fault(pos[0]);
        if (fault == Fault::None) {                      // fault-free runs: the guardian condition
            Bench bench(seed, "", cmd_timeout);
            const double seconds = pos.size() >= 3 ? std::atof(pos[2]) : 10.0;
            std::puts(bench.run_clean(seconds).c_str());
            return 0;
        }
        if (mode != Mode::Baseline) branches.push_back({fault, false});
        if (mode != Mode::Guardian) branches.push_back({fault, true});
    }
    Bench bench(seed, trace_dir, cmd_timeout);
    return bench.run(branches);
}
