// Closed-loop model of the phase 1 bench around the guardian RTL (test
// protocol v0, section 4: "the RTL runs in Verilator inside a model of the
// bench: motor, link, driver delay, the arm dummy and the controller").
//
// One run: power-on, arming with the load-cell self-test, minimum-jerk
// reaches, one fault at a random onset (2-10 s after the motion starts),
// and the stop. It prints one CSV line (see HEADER).
//
//   bench <fault> <seed>          fault run
//   bench none <seed> <seconds>   fault-free run, counts trips
//   bench header                  prints the CSV header
//
// Faults: frozen, runaway, unstable, sign, lc_open, lc_short, enc_stuck.
// Every physical value below is a placeholder until the parts are chosen
// and the bench is measured; each says what will fix it.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>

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
constexpr double A_OSC = 10.0;                    // SF8 swing, N
constexpr int N_OSC = 8;                          // SF8 reversals
constexpr double T_OSC = 0.100;                   // SF8 window, s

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
constexpr double TH_STOP = (2730 + 96) * DTH;  // hard stops 2 cm outside the workspace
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

// --- Controller ------------------------------------------------------------
constexpr double K_IMP = 500.0, B_IMP = 40.0;  // impedance, N/m and N s/m
constexpr double F_CAP = 45.0;                 // controller force cap, N
constexpr double G_UNSTABLE = 60.0;            // gain factor of the unstable-loop fault
constexpr double X_TGT = 50.0 / 180.0 * M_PI * R;   // reach targets within +-50 deg
constexpr double D_MIN = 0.05;                 // shortest reach, m
constexpr double PAUSE = 0.3;                  // s between reaches

enum class Fault { None, Frozen, Runaway, Unstable, Sign, LcOpen, LcShort, EncStuck };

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

const char* HEADER =
    "fault,seed,onset_s,detected,cause,t_cond_s,t_trip_s,latency_ms,t_open_s,"
    "t_zero_s,removal_ms,peak_force_n,peak_speed_mps,energy_j,selftest_failed,"
    "false_trips,sim_s";

int floor_count(double th) { return static_cast<int>(std::floor(th / DTH)); }

class Bench {
public:
    Bench(Fault fault, uint64_t seed) : fault_(fault), seed_(seed), rng_(seed) {
        top_ = std::make_unique<Vguardian_top>();
        delay_.fill_n = static_cast<int>(ADC_DELAY / DT);
        trace_ = std::getenv("BENCH_TRACE") != nullptr;   // 0.5 ms trace for 1.5 s after onset
    }

    // Fault run: returns the CSV line
    std::string run_fault() {
        std::uniform_real_distribution<double> onset_d(2.0, 10.0);
        const double onset_after_start = onset_d(rng_);
        std::uniform_int_distribution<int> coin(0, 1);
        runaway_sign_ = coin(rng_) ? 1.0 : -1.0;
        stuck_channel_ = coin(rng_);
        stuck_value_ = coin(rng_);

        // Arm and start the motion
        while (t_start_ < 0 && now() < 1.0) step();
        if (t_start_ < 0) return line(false, -1);  // never armed
        onset_ = t_start_ + onset_after_start;
        while (now() < onset_) step();
        faulty_ = true;
        if (fault_ == Fault::Frozen) t_cond_ = last_hb_edge_ + T_HB_MAX;
        if (fault_ == Fault::LcOpen) t_cond_ = onset_;
        if (fault_ == Fault::EncStuck) {                 // D5: start the reference decoder
            ref_inc_ = floor_count(th_);
            ab_prev_ = faulty_ab(ref_inc_);
        }

        // Run until the link has stopped after a trip, or 3 s
        const double t_end = onset_ + 3.0;
        while (now() < t_end) {
            step();
            if (t_trip_ >= 0 && standstill_ >= 0.02 && t_zero_ >= 0) break;
        }

        // D3: a shorted bridge is not seen in the run; the next reset's
        // self-test must fail. End the session with the e-stop, then reset.
        // The CSV keeps the in-run results.
        const bool detected = t_trip_ >= 0;
        int selftest_failed = -1;
        if (fault_ == Fault::LcShort) {
            const double trip = t_trip_, open = t_open_, zero = t_zero_;
            const unsigned cause = cause_;
            const double t0 = now();
            estop_open_until_ = t0 + 0.05;
            press_at_ = t0 + 0.30;
            while (now() < t0 + 0.6) step();
            selftest_failed = (top_->tripped && (top_->cause & 0x1000)) ? 1 : 0;
            t_trip_ = trip; t_open_ = open; t_zero_ = zero; cause_ = cause;
        }
        return line(detected, selftest_failed);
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

    // One 12 MHz tick: set the inputs, clock the RTL, update the models
    void step() {
        const bool phys = (tick_ % PHYS_DIV) == 0;
        if (phys) physics();
        if ((tick_ % CTRL_DIV) == 0) controller();
        drive_inputs();

        top_->clk = 1;
        top_->eval();
        top_->clk = 0;
        top_->eval();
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
        // relay on the motor's phase wires (R6), driven through the charge pump
        if (top_->run_relay != pump_prev_) last_pump_edge_ = t;
        pump_prev_ = top_->run_relay;
        const bool estop_ok = top_->estop_mon;          // the e-stop cuts both paths (I5)
        const bool driven = estop_ok && (t - last_pump_edge_) < PUMP_HOLD;
        drive_time_ = driven ? drive_time_ + DT : 0.0;
        if (!relay_closed_ && drive_time_ >= RELAY_PICK) relay_closed_ = true;
        if (relay_closed_ && (!estop_ok || (t - last_pump_edge_) >= RELAY_DROP)) relay_closed_ = false;

        // driver: current loop, STO
        sto_low_ = (top_->run_sto && estop_ok) ? 0.0 : sto_low_ + DT;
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
            // SF8 on the reference force: N_OSC reversals, each a swing of
            // more than A_OSC from the last extreme, within T_OSC
            const bool rev = ro_up_ ? (ro_ext_ - f_ref_ > A_OSC) : (f_ref_ - ro_ext_ > A_OSC);
            if (rev) {
                ro_up_ = !ro_up_;
                ro_ext_ = f_ref_;
                for (int k = N_OSC - 1; k > 0; --k) ro_t_[k] = ro_t_[k - 1];
                ro_t_[0] = now();
                if (ro_n_ < N_OSC) ++ro_n_;
                if (ro_n_ >= N_OSC && ro_t_[0] - ro_t_[N_OSC - 1] < T_OSC) osc_ref_ = true;
            } else if (ro_up_ ? f_ref_ > ro_ext_ : f_ref_ < ro_ext_) {
                ro_ext_ = f_ref_;
            }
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
            if (t_cond_ < 0 && std::abs(ref_inc_ - cnt) > POS_TOL) t_cond_ = now();
        }
        if (faulty_) {
            peak_f_ = std::max(peak_f_, std::fabs(f_lc_));
            peak_v_ = std::max(peak_v_, std::fabs(v));
            if (t_trip_ < 0 || standstill_ < 0.02) energy_ += f_lc_ * v * DT;
        }
    }

    void controller() {
        const double t = now();
        if (faulty_ && fault_ == Fault::Frozen) return;   // no heartbeat, last command held
        hb_ = !hb_;
        last_hb_edge_ = t;

        // the controller's own encoder and a filtered speed
        const double xc = floor_count(th_) * DTH * R;
        v_est_ = 0.5 * v_est_ + 0.5 * (xc - xc_prev_) / (CTRL_DIV / CLK_HZ);
        xc_prev_ = xc;

        double xr = 0.0, vr = 0.0, ar = 0.0;
        if (t_start_ >= 0) trajectory(t, xr, vr, ar);
        double kp = K_IMP, kd = B_IMP, ex = xr - xc, ev = vr - v_est_;
        if (faulty_ && fault_ == Fault::Unstable) { kp *= G_UNSTABLE; kd *= G_UNSTABLE; }
        if (faulty_ && fault_ == Fault::Sign) { ex = xr + xc; ev = vr + v_est_; }
        double f = kp * ex + kd * ev + K_D * xr + C_D * vr + M_EFF * ar;
        f = std::max(-F_CAP, std::min(F_CAP, f));
        tau_cmd_ = f * R;
        if (faulty_ && fault_ == Fault::Runaway) tau_cmd_ = runaway_sign_ * I_PEAK * KT;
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
        if (t_trip_ < 0 && top_->tripped) {
            t_trip_ = t;
            cause_ = top_->cause;
        }
        if (t_trip_ >= 0 && t_open_ < 0 && !relay_closed_) t_open_ = t;
        if (t_trip_ >= 0 && t_zero_ < 0 && std::fabs(i_) < 0.05 * I_RATED) t_zero_ = t;
        if (t_trip_ >= 0) standstill_ = std::fabs(R * om_) < 1e-3 ? standstill_ + 1.0 / CLK_HZ : 0.0;
    }

    std::string line(bool detected, int selftest_failed) const {
        char buf[512];
        const double lat = (t_trip_ >= 0 && t_cond_ >= 0) ? (t_trip_ - t_cond_) * 1e3 : NAN;
        const double rem = (t_trip_ >= 0 && t_zero_ >= 0) ? (t_zero_ - t_trip_) * 1e3 : NAN;
        std::snprintf(buf, sizeof buf,
                      "%s,%llu,%.6f,%d,%u,%.7f,%.7f,%.4f,%.6f,%.6f,%.4f,%.3f,%.4f,%.4f,%d,%d,%.3f",
                      name(), static_cast<unsigned long long>(seed_), onset_, detected ? 1 : 0,
                      static_cast<unsigned>(cause_), t_cond_, t_trip_, lat, t_open_, t_zero_, rem,
                      peak_f_, peak_v_, energy_, selftest_failed, false_trips_, now());
        return buf;
    }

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

    Fault fault_;
    uint64_t seed_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> noise_{0.0, 1.0};
    std::unique_ptr<Vguardian_top> top_;
    uint64_t tick_ = 0;

    // plant
    double th_ = 0.0, om_ = 0.0, i_ = 0.0, f_lc_ = 0.0, tau_cmd_ = 0.0;
    bool relay_closed_ = false, pump_prev_ = false;
    double last_pump_edge_ = -1.0, drive_time_ = 0.0, sto_low_ = 1.0;
    // controller
    bool hb_ = false;
    double last_hb_edge_ = 0.0, v_est_ = 0.0, xc_prev_ = 0.0;
    double reach_x0_ = 0.0, reach_x1_ = 0.0, reach_t0_ = 1e9, reach_T_ = 1.0;
    // operator
    double press_at_ = 0.15, estop_open_until_ = -1.0;
    // fault and measurements
    bool trace_ = false;
    bool faulty_ = false;
    double runaway_sign_ = 1.0;
    int stuck_channel_ = 0, stuck_value_ = 0;
    double t_start_ = -1, onset_ = -1, t_cond_ = -1, t_trip_ = -1, t_open_ = -1, t_zero_ = -1;
    double standstill_ = 0, peak_f_ = 0, peak_v_ = 0, energy_ = 0;
    unsigned cause_ = 0;
    int false_trips_ = 0;
    bool counted_trip_ = false;
    // reference channels
    double f_ref_ = 0.0, bucket_ = B_MAX;
    int over_ = 0, ref_cnt_ = 0;
    bool ro_up_ = true, osc_ref_ = false;
    double ro_ext_ = 0.0, ro_t_[N_OSC] = {};
    int ro_n_ = 0;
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
    if (argc < 3) {
        std::fprintf(stderr, "usage: bench <fault> <seed> | bench none <seed> <seconds> | bench header\n");
        return 2;
    }
    const Fault fault = parse_fault(argv[1]);
    const uint64_t seed = std::strtoull(argv[2], nullptr, 10);
    Bench bench(fault, seed);
    if (fault == Fault::None) {
        const double seconds = argc >= 4 ? std::atof(argv[3]) : 10.0;
        std::puts(bench.run_clean(seconds).c_str());
    } else {
        std::puts(bench.run_fault().c_str());
    }
    return 0;
}
