#pragma once
// =====================================================================
//  Transmitting with a HackRF One / Pro (libhackrf, deps/hackrf): used by
//  the pipelines' "HackRF transmitter" block (PipelineTx.h).
//
//  The caller gives I/Q of any rate, |x| <= 1. It is resampled to MID_RATE
//  (the ratio follows the fill of the buffer: the caller's clock and the
//  radio's are never the same), and in libhackrf's thread to the radio's 8 MS/s,
//  shifted by the LO offset and rounded to 8 bits. The rounding error is fed
//  back so that its spectrum has a zero at the signal: a signal far below full
//  scale stays clean.
//
//  What stops a transmission besides stop(): no data from the caller for
//  WATCHDOG_MS (the pipeline stopped or hangs), the time limit, the USB
//  failing, and in the radio itself missing samples (a crashed program).
//  The radio is opened for a transmission and closed after it. A receiver of
//  this program that has the same radio pauses for that long (HackRfShare.h).
// =====================================================================

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "RingBuffer.h"
#include "HackRfShare.h"
#include "HackRfBoard.h"

// Any-ratio polyphase resampler (complex); the ratio may be changed a little while running
class PolyResampler {
    static constexpr int P = 128, T = 24;
    std::vector<std::array<float, T>> bank;
    std::vector<std::complex<float>> hist;
    int h = 0;
    double pos = 0.0, step = 1.0;
public:
    void design(double inRate, double outRate) {
        const double PI = 3.14159265358979323846, ratio = outRate / inRate;
        step = 1.0 / ratio;
        bank.assign(P + 1, {});
        const double fc = 0.5 * std::min(1.0, ratio) * 0.9;
        for (int p = 0; p <= P; p++) {
            double sum = 0.0, v[T];
            for (int k = 0; k < T; k++) {
                const double x = k - T / 2 + 1 - (double)p / P;
                const double s = x == 0.0 ? 1.0 : std::sin(2.0 * PI * fc * x) / (2.0 * PI * fc * x);
                v[k] = std::fabs(x) >= T / 2.0 ? 0.0 : s * (0.42 + 0.5 * std::cos(2.0 * PI * x / T) + 0.08 * std::cos(4.0 * PI * x / T));
                sum += v[k];
            }
            for (int k = 0; k < T; k++) bank[p][k] = (float)(v[k] / sum);
        }
        hist.assign(2 * T, {});
        h = 0;
        pos = 0.0;
    }
    // trim: 1.0 = the designed ratio, 1.0001 = 0.01 % more output samples
    void process(const std::complex<float>* x, size_t n, std::vector<std::complex<float>>& out, double trim = 1.0) {
        const double st = step / trim;
        for (size_t i = 0; i < n; i++) {
            hist[(size_t)h] = hist[(size_t)h + T] = x[i];
            h = h + 1 == T ? 0 : h + 1;
            const float* w = reinterpret_cast<const float*>(hist.data() + h);
            while (pos < 1.0) {
                // between two phases of the bank: linear
                const double pp = pos * P;
                const int p0 = std::min((int)pp, P - 1);
                const float fr = (float)(pp - p0);
                const auto &a = bank[(size_t)p0], &b = bank[(size_t)p0 + 1];
                float re = 0.0f, im = 0.0f;
                for (int k = 0; k < T; k++) {
                    const float c = a[(size_t)k] + fr * (b[(size_t)k] - a[(size_t)k]);
                    re += w[2 * k] * c; im += w[2 * k + 1] * c;
                }
                out.emplace_back(re, im);
                pos += st;
            }
            pos -= 1.0;
        }
    }
};

class HackRfTx {
public:
    using CF = std::complex<float>;
    struct Settings {
        std::string serial;          // "" = the first HackRF; the end of the serial number is enough
        double freqHz = 0.0;
        double loOffsetHz = 0.0;     // the radio is tuned this much below: its carrier leak is there
        double ppm = 0.0;
        double levelDb = -12.0;      // digital level, 0 = full scale
        int vgaDb = 0;               // 0 .. 47
        bool amp = false;
        double maxSeconds = 120.0;
        double bufferMs = 150.0;     // collected before the first sample goes out: rides out gaps that long
        // Amplifier duty-cycle guard: the power amplifier (amp on) heats up with on-air time.
        // On firmware that reports the die temperature this is a backstop; on older firmware
        // (no temperature) it is the only guard. "Heat" counts up by 1 s per second while the
        // amplifier transmits and falls 1/coolRatio per second otherwise; at dutyOnMax it stops.
        bool dutyGuard = true;       // only acts while the amplifier is on
        double dutyOnMax = 180.0;    // amp-on seconds that trip the guard
        double dutyCoolRatio = 2.0;  // cools this many times slower than it heats
    };
    enum class State { Off, Starting, OnAir, Ending };

    static constexpr int VGA_MAX = 47;
    static constexpr double MAX_IN_RATE = 8000000.0;

    static bool available() {
#ifdef ENABLE_HACKRF
        return true;
#else
        return false;
#endif
    }

    // Aviation, satellite navigation and distress channels: only named (the block's status shows
    // it), nothing is refused. "" = none of them
    static std::string sensitiveBand(double lo, double hi) {
        struct B { double a, b; const char* name; };
        static const B bands[] = {
            {108.0e6, 137.0e6, "aviation (108 - 137 MHz)"},
            {156.7625e6, 156.8375e6, "the marine distress channel 16"},
            {242.9e6, 243.1e6, "the distress frequency 243 MHz"},
            {328.6e6, 335.4e6, "aviation (landing systems)"},
            {406.0e6, 406.1e6, "distress beacons (406 MHz)"},
            {960.0e6, 1300.0e6, "aviation and satellite navigation (960 - 1300 MHz)"},
            {1559.0e6, 1610.0e6, "satellite navigation (1559 - 1610 MHz)"},
        };
        for (const B& b : bands) if (hi > b.a && lo < b.b) return b.name;
        return "";
    }

    ~HackRfTx() { shutdown(); }

    // The connected HackRFs' serial numbers. Looked for every few seconds, never while transmitting
    static std::vector<std::string> devices(bool now = false) {
        static std::mutex lm;
        static std::vector<std::string> list;
        static long long at = 0;
        std::lock_guard<std::mutex> l(lm);
#ifdef ENABLE_HACKRF
        const long long t = nowMs();
        if (at && ((!now && t - at < 5000) || HackRfShare::get().transmitting())) return list;
        at = t;
        if (hackrf_init() != HACKRF_SUCCESS) return list;
        hackrf_device_list_t* d = hackrf_device_list();
        if (!d) return list;
        list.clear();
        for (int i = 0; i < d->devicecount; i++) if (d->serial_numbers[i]) list.push_back(d->serial_numbers[i]);
        hackrf_device_list_free(d);
#else
        (void)now;
#endif
        return list;
    }

    // ---- the caller's thread (the pipeline) ----
    void start(const Settings& s) {
        std::lock_guard<std::mutex> l(m);
        want = s;
        error.clear();
        on = true;
        state = State::Starting;
        fed = nowMs();
        ended = false;
        if (!th.joinable()) { quit = false; th = std::thread(&HackRfTx::loop, this); }
        cv.notify_all();
    }
    void update(const Settings& s) { std::lock_guard<std::mutex> l(m); want = s; }
    // drain: what is in the buffer still goes out
    void stop(bool drain = true) {
        std::lock_guard<std::mutex> l(m);
        on = false;
        abort = !drain;
        cv.notify_all();
    }
    void shutdown() {
        { std::lock_guard<std::mutex> l(m); on = false; quit = true; abort = true; }
        cv.notify_all();
        if (th.joinable()) th.join();
    }

    // I/Q while transmitting; thrown away while the radio is still starting
    void push(const CF* x, size_t n, double rate) {
        fed = nowMs();
        if (state != State::OnAir || rate <= 0 || n == 0) return;
        if (rate != inRate) { inRate = rate; rs.design(rate, MID_RATE); }
        const double fill = (double)ring.available();
        fillAvg += (fill - fillAvg) * std::min(1.0, n / rate / 2.0);
        const double trim = 1.0 + std::clamp((target - fillAvg) / target * 0.001, -0.001, 0.001);
        clean.assign(x, x + n);
        pushed += (long long)n;
        for (CF& v : clean) {
            const float a = std::abs(v);
            if (!(a <= 1.0f)) { v = std::isfinite(a) ? v / a : CF(0, 0); if (!(a < 1.001f)) clipped++; }
        }
        mid.clear();
        rs.process(clean.data(), clean.size(), mid, trim);
        ring.push(mid.data(), mid.size());
    }

    State now() const { return state; }
    double seconds() const { const long long t = onAirSince; return t && state != State::Off ? (nowMs() - t) / 1000.0 : 0.0; }
    double bufferMs() { return 1000.0 * ring.available() / MID_RATE; }
    // collecting samples (at the start, after a gap): nothing goes out until the buffer has bufferMs
    bool collecting() const { return waiting; }
    long long gaps() const { return underruns; }
    // more than 1 sample in 1000 was over full scale (a rare peak of noise doesn't matter)
    bool tooLoud() const { return clipped * 1000 > pushed; }
    // the die temperature in C, or -1000 when the firmware doesn't report it (stops by itself at TEMP_STOP)
    int temperature() const { return tempC.load(); }
    static constexpr int tempStop() { return TEMP_STOP; }
    // the amplifier duty-cycle "heat" in seconds (0 when cold); the guard stops at Settings::dutyOnMax
    double ampHeat() const { return dutyHeat.load(); }
    std::string lastError() { std::lock_guard<std::mutex> l(m); return error; }
    std::string radio() { std::lock_guard<std::mutex> l(m); return name; }
    // once after a transmission ended by itself (an error, the time limit)
    bool endedByItself() { return ended.exchange(false); }

private:
    static constexpr double MID_RATE = 2000000.0;
    static constexpr double HW_RATE = 8000000.0;
    static constexpr int UP = 4;             // HW_RATE / MID_RATE
    static constexpr long long WATCHDOG_MS = 1000;
    static inline int warmRx = 100, warmTx = 0;
    static constexpr int TAIL_BUFFERS = 6;   // silent ones after the end: the signal has left the USB queue then
    static constexpr int TEMP_STOP = 85;     // die temperature (C) that stops a transmission (HackRF Pro, or firmware API >= 0x0113)

    std::mutex m;
    std::condition_variable cv;
    Settings want;
    std::string error, name;
    bool on = false, quit = false, abort = false;
    std::atomic<State> state {State::Off};
    std::atomic<bool> ended {false};
    std::atomic<long long> fed {0}, onAirSince {0}, underruns {0}, clipped {0}, pushed {0};
    std::atomic<int> tempC {-1000};   // last die temperature (C), -1000 = not known
    std::atomic<double> dutyHeat {0.0};   // amplifier-on-air seconds, minus cooling (duty-cycle guard)
    std::atomic<bool> dutyTripped {false};   // the guard fired: refuse the amplifier until cooled to half the limit
    long long dutyAt = 0;             // wall-clock ms of the last dutyHeat update
    std::thread th;

    // the caller's side of the buffer
    PolyResampler rs;
    double inRate = 0.0, fillAvg = 0.0;
    std::atomic<double> target {0.15 * MID_RATE};   // samples the buffer is kept at
    std::atomic<bool> waiting {true};
    std::vector<CF> clean, mid;
    RingBuffer<CF> ring {(size_t)(2 * MID_RATE)};   // two seconds

    static long long nowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

#ifdef ENABLE_HACKRF
    hackrf_device* dev = nullptr;
    HackRfBoard info;
    // libhackrf's thread
    std::vector<CF> take;
    CF last {0, 0};
    std::complex<double> rot {1, 0};
    CF err {0, 0};
    std::atomic<bool> draining {false};
    std::atomic<int> tail {0};
    std::atomic<float> scale {0.0f};
    std::atomic<double> offsetHz {0.0};

    static int txCallback(hackrf_transfer* t) {
        static_cast<HackRfTx*>(t->tx_ctx)->fill(reinterpret_cast<int8_t*>(t->buffer), (size_t)t->buffer_length / 2);
        t->valid_length = t->buffer_length;
        return 0;
    }

    void fill(int8_t* o, size_t n) {
        const size_t need = n / UP;
        take.resize(need);
        size_t got = 0;
        const bool drain = draining;
        if (waiting && (drain || ring.available() >= (size_t)target)) waiting = false;
        if (!waiting) {
            got = ring.pop(take.data(), need);
            if (got < need && !drain) { waiting = true; underruns++; }
        }
        if (drain && got == 0) tail++;
        if (got == 0 && std::norm(last) < 1e-12f) { std::fill(o, o + 2 * n, (int8_t)0); last = err = CF(0, 0); return; }
        // the end of the data: down to zero in 0.2 ms, not in one step
        CF v = got ? take[got - 1] : last;
        for (size_t i = got; i < need; i++) { v *= 0.98f; take[i] = std::norm(v) < 1e-12f ? CF(0, 0) : v; }

        const double w = 2.0 * 3.14159265358979323846 * offsetHz / HW_RATE;
        const std::complex<double> st = std::polar(1.0, w);
        const CF fb((float)st.real(), (float)st.imag());
        const float g = 127.0f * scale;
        std::complex<double> r = rot;
        CF a = last, e = err;
        size_t k = 0;
        for (size_t i = 0; i < need; i++) {
            const CF d = (take[i] - a) * (1.0f / UP);
            for (int u = 0; u < UP; u++) {
                a += d;
                const CF rf((float)r.real(), (float)r.imag());
                const CF x(a.real() * rf.real() - a.imag() * rf.imag(), a.real() * rf.imag() + a.imag() * rf.real());
                // the last error, turned by the offset, is taken off: a zero of the noise at the signal
                const CF y(g * x.real() - (e.real() * fb.real() - e.imag() * fb.imag()),
                           g * x.imag() - (e.real() * fb.imag() + e.imag() * fb.real()));
                const float qi = std::clamp(std::nearbyint(y.real()), -127.0f, 127.0f);
                const float qq = std::clamp(std::nearbyint(y.imag()), -127.0f, 127.0f);
                e = CF(std::clamp(qi - y.real(), -1.0f, 1.0f), std::clamp(qq - y.imag(), -1.0f, 1.0f));
                o[k++] = (int8_t)qi;
                o[k++] = (int8_t)qq;
                r *= st;
            }
            a = take[i];
        }
        for (; k < 2 * n; k++) o[k] = 0;
        rot = r / std::abs(r);
        last = a; err = e;
    }

    std::string openRadio(const Settings& s) {
        if (hackrf_init() != HACKRF_SUCCESS) return "libusb doesn't start";
        const int r = hackrf_open_by_serial(s.serial.empty() ? nullptr : s.serial.c_str(), &dev);
        if (r != HACKRF_SUCCESS) {
            dev = nullptr;
            return r == HACKRF_ERROR_NOT_FOUND ? "no HackRF found on the USB"
                 : "the HackRF is in use by another program: " + std::string(hackrf_error_name((hackrf_error)r));
        }
        uint8_t board = BOARD_ID_UNDETECTED;
        hackrf_board_id_read(dev, &board);
        uint16_t api = 0;
        hackrf_usb_api_version_read(dev, &api);
        info.board = board; info.api = api;
        info.prepare(dev);
        { std::lock_guard<std::mutex> l(m); name = hackrf_board_id_name((hackrf_board_id)board); }
        const double bw = std::max(1750000.0, 2.0 * std::fabs(s.loOffsetHz) + 1000000.0);
        bool ok = hackrf_set_sample_rate(dev, HW_RATE) == HACKRF_SUCCESS;
        ok = ok && hackrf_set_baseband_filter_bandwidth(dev, hackrf_compute_baseband_filter_bw((uint32_t)bw)) == HACKRF_SUCCESS;
        ok = ok && hackrf_set_amp_enable(dev, 0) == HACKRF_SUCCESS;
        // this program gone: the radio stops by itself after half a second without samples
        if (ok && api >= 0x0106) hackrf_set_tx_underrun_limit(dev, (uint32_t)HW_RATE);
        return ok ? "" : "the HackRF refused the settings";
    }

    void closeRadio(bool streaming) {
        if (!dev) return;
        if (streaming) hackrf_stop_tx(dev);
        hackrf_set_amp_enable(dev, 0);
        hackrf_set_txvga_gain(dev, 0);
        hackrf_close(dev);   // switches the transmitter off once more
        dev = nullptr;
    }

    // One transmission, from the button to the radio closed. Returns an error, "" = ended as asked
    std::string transmit() {
        Settings s;
        { std::lock_guard<std::mutex> l(m); s = want; }
        // amplifier duty-cycle guard: cool for the idle time since the last transmission, and refuse
        // to key up with the amplifier while it is still too hot (hysteresis: resume below half the limit)
        {
            const long long t = nowMs();
            if (dutyAt) { const double dt = (t - dutyAt) / 1000.0; if (dt > 0) dutyHeat = std::max(0.0, dutyHeat.load() - dt / std::max(0.1, s.dutyCoolRatio)); }
            dutyAt = t;
            if (dutyTripped && dutyHeat <= s.dutyOnMax * 0.5) dutyTripped = false;   // cooled enough: let it key up again
            if (s.amp && s.dutyGuard && (dutyHeat >= s.dutyOnMax || dutyTripped)) {
                dutyTripped = true;
                const int wait = (int)std::ceil((dutyHeat - s.dutyOnMax * 0.5) * std::max(0.1, s.dutyCoolRatio));
                char b[80]; std::snprintf(b, sizeof(b), "amp duty guard: let it cool, about %d s to go", std::max(1, wait));
                return b;
            }
        }
        // any HackRF: one that isn't receiving, if there is one
        if (s.serial.empty())
            for (const auto& d : devices(true)) if (!HackRfShare::get().receiving(d)) { s.serial = d; break; }
        struct Claim {
            std::string serial;
            bool ok;
            explicit Claim(const std::string& n) : serial(n), ok(HackRfShare::get().claim(n)) {}
            ~Claim() { HackRfShare::get().unclaim(serial); }
        } claim(s.serial);
        if (!claim.ok) return "the receiver didn't give the HackRF up";
        std::string e = openRadio(s);
        if (!e.empty()) { closeRadio(false); return e; }

        long long hwFreq = -1;
        int hwVga = -1, hwAmp = -1;
        bool streaming = false;
        auto apply = [&]() {
            const long long f = std::llround((s.freqHz - s.loOffsetHz) / (1.0 + s.ppm * 1e-6));
            bool ok = true;
            if (f != hwFreq) { ok = f > 0 && hackrf_set_freq(dev, (uint64_t)f) == HACKRF_SUCCESS; hwFreq = f; }
            const int vga = std::clamp(s.vgaDb, 0, VGA_MAX);
            if (vga != hwVga) { ok = hackrf_set_txvga_gain(dev, (uint32_t)vga) == HACKRF_SUCCESS && ok; hwVga = vga; }
            // the firmware switches the amplifier off when it starts
            if (streaming && (int)s.amp != hwAmp) { ok = hackrf_set_amp_enable(dev, s.amp ? 1 : 0) == HACKRF_SUCCESS && ok; hwAmp = s.amp; }
            scale = (float)std::pow(10.0, std::clamp(s.levelDb, -60.0, 0.0) / 20.0);
            offsetHz = s.loOffsetHz;
            return ok;
        };
        if (!apply()) { closeRadio(false); return "the HackRF refused the frequency"; }

        // A HackRF Pro (firmware API 1.09) that was idle often sends nothing at all: it takes the
        // samples and reports no error, but no signal comes out. It did after receiving, so a
        // moment of that goes first (found with a second receiver, 2026-12-29).
        auto warm = [&](bool send, int ms) {
            if (ms <= 0) return;
            const int r = send ? hackrf_start_tx(dev, [](hackrf_transfer* t) { std::fill(t->buffer, t->buffer + t->buffer_length, (uint8_t)0); t->valid_length = t->buffer_length; return 0; }, nullptr)
                               : hackrf_start_rx(dev, [](hackrf_transfer*) { return 0; }, nullptr);
            if (r == HACKRF_SUCCESS) std::this_thread::sleep_for(std::chrono::milliseconds(ms));
            if (send) hackrf_stop_tx(dev); else hackrf_stop_rx(dev);
        };
        warm(false, warmRx); warm(true, warmTx);

        ring.clear();
        target = std::clamp(s.bufferMs, 50.0, 1200.0) / 1000.0 * MID_RATE;
        fillAvg = target;
        waiting = true; draining = false; tail = 0;
        last = err = CF(0, 0); rot = {1, 0};
        underruns = 0; clipped = 0; pushed = 0; tempC = -1000;
        streaming = true;
        if (hackrf_start_tx(dev, txCallback, this) != HACKRF_SUCCESS) { closeRadio(true); return "the HackRF didn't start transmitting"; }
        apply();
        onAirSince = nowMs();
        inRate = 0.0;
        fed = nowMs();
        { std::lock_guard<std::mutex> l(m); if (on) state = State::OnAir; else state = State::Ending; }

        long long drainSince = 0, lastTemp = 0;
        for (;;) {
            bool run, now;
            {
                std::unique_lock<std::mutex> l(m);
                cv.wait_for(l, std::chrono::milliseconds(20), [&] { return quit || abort || (!on && !draining); });
                run = on; now = quit || abort;
                const double lo = s.loOffsetHz;
                s = want;
                s.loOffsetHz = lo;   // the filter was set for this one
            }
            const long long t = nowMs();
            if (now) break;
            if (hackrf_is_streaming(dev) != HACKRF_TRUE) { e = "the HackRF stopped (USB unplugged?)"; break; }
            if (run && !draining) {
                if (t - fed > WATCHDOG_MS) { e = "stopped: the pipeline doesn't run"; break; }
                if (s.maxSeconds > 0.0 && t - onAirSince > s.maxSeconds * 1000.0) { e = "stopped: the time limit"; break; }
                // the chip's temperature, where the radio gives it: stop before it cooks
                if (t - lastTemp > 2000) {
                    lastTemp = t;
                    const int tc = info.temperature(dev);
                    tempC = tc;
                    HackRfShare::get().temperature(tc);
                    if (tc >= TEMP_STOP) { char b[56]; std::snprintf(b, sizeof(b), "stopped: too hot (%d C) - let it cool down", tc); e = b; break; }
                }
                // amplifier duty-cycle "heat": rises while the amp actually transmits, falls otherwise
                {
                    const double dt = (t - dutyAt) / 1000.0;
                    if (dt > 0) {
                        if (hwAmp == 1) dutyHeat = std::min(s.dutyOnMax * 2.0, dutyHeat.load() + dt);
                        else            dutyHeat = std::max(0.0, dutyHeat.load() - dt / std::max(0.1, s.dutyCoolRatio));
                        dutyAt = t;
                    }
                    if (s.dutyGuard && hwAmp == 1 && dutyHeat >= s.dutyOnMax) { dutyTripped = true; e = "stopped: amp duty guard - let the amplifier cool down"; break; }
                }
                apply();
            } else {
                if (!draining) { state = State::Ending; drainSince = t; draining = true; }
                if (tail >= TAIL_BUFFERS || t - drainSince > 2000) break;
            }
        }
        closeRadio(true);
        return e;
    }
#else
    std::string transmit() { return "this OrbitSDR was built without libhackrf"; }
#endif

    void loop() {
        for (;;) {
            {
                std::unique_lock<std::mutex> l(m);
                cv.wait(l, [&] { return quit || on; });
                if (quit) return;
                abort = false;
            }
            const std::string e = transmit();
            std::lock_guard<std::mutex> l(m);
            // (keyed again while the last one was ending: goes on with the next)
            if (!e.empty()) { error = e; on = false; ended = true; std::fprintf(stderr, "[HackRF TX] %s\n", e.c_str()); }
            state = on ? State::Starting : State::Off;
            onAirSince = 0;
        }
    }
};
