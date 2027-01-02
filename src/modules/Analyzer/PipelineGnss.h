#pragma once
// =====================================================================
//  GNSS L1 C/A signal generator (included from Pipeline.h, namespace pl).
//
//  The part a Lua script can't do in real time: the wideband L1 C/A I/Q.
//  For a chosen ground location it builds, for every satellite in view,
//  the right C/A Gold code, delayed by the signal travel time (the code
//  phase) and shifted by the satellite's Doppler, and sums them into one
//  I/Q stream. A receiver that sees it can acquire the satellites exactly
//  as it would off the air; which position it then solves depends on the
//  navigation data (see the "Navigation data" parameter).
//
//  Baseband only: the carrier (L1 = 1575.42 MHz, or a test band) is the
//  HackRF transmitter's Frequency. Transmit this only inside a shielded
//  chamber / Faraday cage - L1 is a protected band.
//
//  The orbits are a nominal 24-satellite GPS constellation (6 planes,
//  55 deg): the geometry, the delays (67-84 ms) and the Doppler (+-4 kHz)
//  are realistic, but it is not the real sky at a real time. For the real
//  sky, and for navigation data a receiver will solve into a position fix,
//  gps-sdr-sim with a broadcast ephemeris is the proven path (preset 40).
// =====================================================================

#include <array>
#include <cmath>
#include <complex>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <cstring>
#include "PipelineGnssNav.h"   // GPS navigation-message machinery (ported from gps-sdr-sim, MIT)

// The 1023-chip C/A Gold codes. G1 and G2 are 10-bit LFSRs; the per-satellite
// code is G1 xor (two taps of G2). Chips are +1 / -1 (logical 0 -> +1, 1 -> -1).
class CaCodes {
public:
    // phase-selection taps (1-indexed register positions) for PRN 1..32
    static const std::array<std::pair<int, int>, 32>& taps() {
        static const std::array<std::pair<int, int>, 32> t = {{
            {2,6},{3,7},{4,8},{5,9},{1,9},{2,10},{1,8},{2,9},{3,10},{2,3},
            {3,4},{5,6},{6,7},{7,8},{8,9},{9,10},{1,4},{2,5},{3,6},{4,7},
            {5,8},{6,9},{1,3},{4,6},{5,7},{6,8},{7,9},{8,10},{1,6},{2,7},{3,8},{4,9}}};
        return t;
    }
    // chips of one PRN (1..32), as +1 / -1
    static std::vector<int8_t> code(int prn) {
        std::array<int, 11> g1, g2;   // [1..10] used
        for (int i = 1; i <= 10; i++) g1[(size_t)i] = g2[(size_t)i] = 1;
        const auto [s1, s2] = taps()[(size_t)(prn - 1)];
        std::vector<int8_t> c(1023);
        for (int k = 0; k < 1023; k++) {
            const int g1out = g1[10];
            const int g2out = g2[(size_t)s1] ^ g2[(size_t)s2];
            const int chip = g1out ^ g2out;
            c[(size_t)k] = chip ? -1 : 1;        // logical 1 -> -1
            const int f1 = g1[3] ^ g1[10];
            const int f2 = g2[2] ^ g2[3] ^ g2[6] ^ g2[8] ^ g2[9] ^ g2[10];
            for (int i = 10; i >= 2; i--) { g1[(size_t)i] = g1[(size_t)i - 1]; g2[(size_t)i] = g2[(size_t)i - 1]; }
            g1[1] = f1; g2[1] = f2;
        }
        return c;
    }
};

// A nominal GPS constellation (Keplerian), the same model as the Lua geometry block,
// so the two agree. ECEF positions, then elevation / range / Doppler for a ground point.
namespace gnssorb {
    constexpr double MU = 3.986005e14, WE = 7.2921151467e-5, C = 299792458.0;
    constexpr double FL1 = 1575.42e6, A = 26560000.0, ECC = 0.001, INC = 55.0 * PI_D / 180.0;
    constexpr double AE = 6378137.0, E2 = 6.69437999014e-3;

    inline void userEcef(double latDeg, double lonDeg, double h, double& x, double& y, double& z,
                         double e[3], double n[3], double u[3]) {
        const double lat = latDeg * PI_D / 180.0, lon = lonDeg * PI_D / 180.0;
        const double N = AE / std::sqrt(1 - E2 * std::sin(lat) * std::sin(lat));
        x = (N + h) * std::cos(lat) * std::cos(lon);
        y = (N + h) * std::cos(lat) * std::sin(lon);
        z = (N * (1 - E2) + h) * std::sin(lat);
        e[0] = -std::sin(lon);               e[1] = std::cos(lon);                e[2] = 0;
        n[0] = -std::sin(lat) * std::cos(lon); n[1] = -std::sin(lat) * std::sin(lon); n[2] = std::cos(lat);
        u[0] = std::cos(lat) * std::cos(lon);  u[1] = std::cos(lat) * std::sin(lon);  u[2] = std::sin(lat);
    }
    inline void satEcef(int prn, double t, double& x, double& y, double& z) {
        const int plane = (prn - 1) % 6, slot = (prn - 1) / 6;
        const double Om0 = plane * PI_D / 3.0, M0 = slot * PI_D / 2.0 + plane * 0.3;
        const double nn = std::sqrt(MU / (A * A * A));
        double E = M0 + nn * t;
        for (int i = 0; i < 8; i++) E = M0 + nn * t + ECC * std::sin(E);
        const double nu = std::atan2(std::sqrt(1 - ECC * ECC) * std::sin(E), std::cos(E) - ECC);
        const double r = A * (1 - ECC * std::cos(E));
        const double xo = r * std::cos(nu), yo = r * std::sin(nu), Om = Om0 - WE * t;
        x = xo * std::cos(Om) - yo * std::cos(INC) * std::sin(Om);
        y = xo * std::sin(Om) + yo * std::cos(INC) * std::cos(Om);
        z = yo * std::sin(INC);
    }
    // range (m) from a ground ECEF point to the satellite at time t
    inline double range(int prn, double t, double ux, double uy, double uz) {
        double x, y, z; satEcef(prn, t, x, y, z);
        const double dx = x - ux, dy = y - uy, dz = z - uz;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }
}

class GnssGen : public Block {
    struct Sat {
        int prn;
        double codePhase;     // chips, 0..1023
        double codeRate;      // chips/s (1.023e6 x (1 + dop/FL1))
        double dopHz;
        std::complex<double> carr{1, 0}, cstep{1, 0};
        double amp;
        double el;
    };
    std::array<std::vector<int8_t>, 33> ca;   // [1..32]
    std::vector<Sat> sats;
    double geoAcc = 0.0, simT = 0.0;
    long long epoch = 0;                        // C/A epochs since start (for the 50 bps clock)
    GenClock clk;
    int loadedVer = -1;

    void loc(double& la, double& lo, double& h) {
        la = 54.5189; lo = 18.5305; h = 10;
        std::stringstream ss(text("loc"));
        ss >> la; ss >> lo; ss >> h;
    }
    void rebuild() {
        const double rate = num("rate");
        double ux, uy, uz, e[3], n[3], u[3], la, lo, h;
        loc(la, lo, h);
        gnssorb::userEcef(la, lo, h, ux, uy, uz, e, n, u);
        const double mask = num("mask");
        struct V { int prn; double el, tau, dop; };
        std::vector<V> vis;
        for (int prn = 1; prn <= 24; prn++) {
            double x, y, z; gnssorb::satEcef(prn, simT, x, y, z);
            const double dx = x - ux, dy = y - uy, dz = z - uz;
            const double R = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double uu = dx * u[0] + dy * u[1] + dz * u[2];
            const double ee = dx * e[0] + dy * e[1] + dz * e[2], nnv = dx * n[0] + dy * n[1] + dz * n[2];
            const double el = std::atan2(uu, std::sqrt(ee * ee + nnv * nnv)) * 180.0 / PI_D;
            if (el < mask) continue;
            const double R2 = gnssorb::range(prn, simT + 0.1, ux, uy, uz);
            vis.push_back({prn, el, R / gnssorb::C, -gnssorb::FL1 * ((R2 - R) / 0.1) / gnssorb::C});
        }
        std::sort(vis.begin(), vis.end(), [](const V& a, const V& b) { return a.el > b.el; });
        const size_t want = std::min(vis.size(), (size_t)num("sats"));
        // keep the state of satellites that are still used
        std::vector<Sat> next;
        for (size_t i = 0; i < want; i++) {
            const V& v = vis[i];
            Sat s{};
            auto old = std::find_if(sats.begin(), sats.end(), [&](const Sat& o) { return o.prn == v.prn; });
            if (old != sats.end()) s = *old;
            else { s.prn = v.prn; s.codePhase = std::fmod(v.tau * 1.023e6, 1023.0); s.carr = {1, 0}; }
            s.dopHz = v.dop;
            s.codeRate = 1.023e6 * (1.0 + v.dop / gnssorb::FL1);
            s.cstep = std::polar(1.0, 2.0 * PI_D * v.dop / rate);
            s.amp = std::pow(10.0, (std::min(90.0, v.el) - 90.0) / 400.0);   // a touch stronger when higher
            s.el = v.el;
            next.push_back(s);
        }
        sats.swap(next);
    }

public:
    GnssGen() {
        type = "gnsssim"; title = "GNSS L1 C/A generator (I/Q)"; category = "Sources"; setOuts({{"I/Q", PT::IQ}});
        addText("loc", "Location (lat lon alt)", "54.5189 18.5305 10");
        addNum("rate", "Sample rate", 2600000, 500000, 10000000, 100000, "S/s");
        addNum("sats", "Satellites (strongest in view)", 8, 1, 12, 1, "");
        addNum("mask", "Elevation mask", 5, 0, 30, 1, "deg");
        addNum("tsec", "Start time", 0, 0, 604800, 60, "s");
        addNum("speed", "Time speed", 1, 0, 100, 1, "x");
        addChoice("nav", "Navigation data", {"none (acquisition demo)", "50 bps test pattern"});
        addNum("level", "Output level", 0.5, 0.0, 1.0, 0.05, "", 2);
    }
    std::string status() const override {
        if (sats.empty()) return "no satellites (check the location / mask)";
        char b[128];
        std::snprintf(b, sizeof(b), "%zu satellites, %.1f MS/s, t = %.0f s%s", sats.size(), num("rate") / 1e6, simT,
                      num("nav") < 0.5 ? "" : ", 50 bps data");
        std::string s = b;
        s += "\nPRN:"; for (const Sat& v : sats) { char q[12]; std::snprintf(q, sizeof(q), " %d", v.prn); s += q; }
        return s;
    }
    void reset() override { sats.clear(); simT = 0.0; epoch = 0; geoAcc = 0.0; loadedVer = -1; }
    void process(const std::vector<const Stream*>&) override {
        Stream& o = out[0]; o.clear(); o.type = PT::IQ; o.rate = num("rate");
        const double rate = num("rate");
        if (ca[1].empty()) for (int prn = 1; prn <= 32; prn++) ca[(size_t)prn] = CaCodes::code(prn);
        if (loadedVer != paramVersion) { loadedVer = paramVersion; simT = num("tsec"); sats.clear(); rebuild(); o.newBurst = true; }
        const size_t n = clk.take(tick, rate);
        if (n == 0 || sats.empty()) return;
        simT += tick * num("speed");
        if ((geoAcc += tick) >= 0.2) { geoAcc = 0.0; rebuild(); }
        const bool data = num("nav") >= 0.5;
        const float lvl = (float)(num("level") / std::sqrt(std::max<size_t>(1, sats.size())));
        o.iq.resize(n);
        for (size_t i = 0; i < n; i++) {
            std::complex<float> acc{0, 0};
            for (Sat& s : sats) {
                const int chip = (int)s.codePhase;
                float v = (float)ca[(size_t)s.prn][(size_t)(chip % 1023)];
                if (data) {
                    // a plain 50 bps square pattern (not a real nav message): shows the data sidebands
                    const long long bit = (epoch) / 20;
                    if (((bit + s.prn) & 1)) v = -v;
                }
                acc += v * std::complex<float>((float)s.carr.real(), (float)s.carr.imag());
                s.carr *= s.cstep;
                s.codePhase += s.codeRate / rate;
                if (s.codePhase >= 1023.0) { s.codePhase -= 1023.0; }
            }
            o.iq[i] = acc * lvl;
        }
        // one C/A epoch is 1 ms; count them for the 50 bps clock and keep the phasors unit-length
        epoch += (long long)std::llround(n / rate * 1000.0);
        for (Sat& s : sats) s.carr /= std::abs(s.carr) + 1e-9;
    }
};

// =====================================================================
//  GNSS acquisition - a live satellite list from an L1 I/Q input.
//
//  Feed it the baseband of a receiver channel centred on L1 (1575.42 MHz),
//  or the output of the generator above. For every PRN 1..32 it runs a
//  parallel code-phase search (FFT circular correlation) over a Doppler
//  grid, integrating a few 1 ms C/A periods non-coherently, and lists the
//  satellites it finds: Doppler, code phase and an estimated C/N0.
//
//  It acquires only - it does NOT track or decode the navigation message,
//  so it gives no position fix. It answers "which satellites are here and
//  how strong", live from the air (or from the chamber).
// =====================================================================
//  The heavy correlation search runs on its own worker thread, so it never
//  stalls the live pipeline: process() only copies samples (cheap) and hands
//  a snapshot to the worker; the worker publishes the list back. GPS C/A is a
//  ~2 MHz-wide signal, so the input must be at least ~2 MS/s - below that the
//  code cannot be correlated and the block says so instead of finding nothing.
class GnssAcq : public Block {
    static constexpr int M = 2048;                  // FFT length: one 1 ms period, resampled (~2 samples/chip)
    static constexpr double MINRATE = 1.8e6;        // L1 C/A is ~2 MHz wide; below this it cannot be acquired
    struct Hit { int prn; double dop, chip, cn0; };

    // --- shared with the worker thread ---
    std::thread worker;
    mutable std::mutex mtx;
    std::condition_variable cv;
    std::atomic<bool> stop{false};
    bool started = false;
    bool jobReady = false;
    std::vector<CF> jobBuf;                          // the K-ms snapshot to search
    double jobRate = 0, jobDop = 0, jobCn0 = 0;
    int jobK = 0;
    std::vector<Hit> hits;                           // worker writes, under mtx
    unsigned long long resultVer = 0;                // bumped by the worker on each new list

    // --- pipeline thread only ---
    std::vector<CF> ring;                            // the most recent input samples
    double acc = 0.0;                                // seconds of input since the last search
    unsigned long long emittedVer = 0;
    std::vector<Hit> shown;                          // the published list (read lock-free by drawView/status)
    std::string note;                                // e.g. "sample rate too low" (pipeline thread)

    static void buildCodes(std::array<std::vector<CF>, 33>& codeFft) {
        for (int prn = 1; prn <= 32; prn++) {
            const std::vector<int8_t> c = CaCodes::code(prn);
            std::vector<Complex> f((size_t)M);
            for (int k = 0; k < M; k++) f[(size_t)k] = (double)c[(size_t)((long long)k * 1023 / M)];
            fft(f);
            auto& c32 = codeFft[(size_t)prn];
            c32.clear();
            for (const auto& v : f) c32.emplace_back((float)v.real(), (float)-v.imag());
        }
    }
    // the correlation search itself (worker thread): returns the detected satellites
    static std::vector<Hit> searchBuf(const std::vector<CF>& buf, double rate, int K, double dmax, double cn0min,
                                      const std::array<std::vector<CF>, 33>& codeFft) {
        const int msN = (int)std::llround(rate / 1000.0);
        if (msN < 16 || (int)buf.size() < msN * K) return {};
        const double dstep = 500.0;
        const int bins = (int)(2.0 * dmax / dstep) + 1;
        const double Tc = 1e-3;
        const int gw = std::max(1, (int)std::llround(2.0 * M / 1023.0));   // +-2 chip guard, in bins
        const double gate = 2.5;                                            // peak / second-peak to accept

        fastdsp::Fft<float> ft((size_t)M);
        std::vector<float> sr((size_t)M), si((size_t)M);                    // spectrum of one period
        std::vector<CF> wipe((size_t)M);                                    // Doppler wipe-off
        std::vector<float> P((size_t)33 * M);                              // per-PRN power grid, this Doppler
        struct Best { double peak = 0, second = 0, mean = 1, dop = 0, chip = 0; };
        std::array<Best, 33> best{};

        for (int db = 0; db < bins; db++) {
            const double fd = -dmax + db * dstep;
            std::fill(P.begin(), P.end(), 0.0f);
            for (int k = 0; k < M; k++) {
                const double ph = -2.0 * PI_D * fd * ((double)k / M * Tc);
                wipe[(size_t)k] = CF((float)std::cos(ph), (float)std::sin(ph));
            }
            for (int ms = 0; ms < K; ms++) {
                const size_t off = (size_t)ms * msN;
                float* xr = ft.re();
                float* xi = ft.im();
                for (int k = 0; k < M; k++) {
                    const double xk = (double)k * msN / M;
                    const int i0 = (int)xk; const double fr = xk - i0;
                    const CF a = buf[off + (size_t)i0];
                    const CF b = buf[off + (size_t)std::min(i0 + 1, msN - 1)];
                    const float f = (float)fr;
                    const float re = a.real() * (1 - f) + b.real() * f;
                    const float im = a.imag() * (1 - f) + b.imag() * f;
                    const CF w = wipe[(size_t)k];
                    xr[k] = re * w.real() - im * w.imag();
                    xi[k] = re * w.imag() + im * w.real();
                }
                ft.run();
                std::copy(ft.re(), ft.re() + M, sr.begin());
                std::copy(ft.im(), ft.im() + M, si.begin());
                for (int prn = 1; prn <= 32; prn++) {
                    const auto& cf = codeFft[(size_t)prn];
                    float* wr = ft.re();
                    float* wi = ft.im();
                    for (int k = 0; k < M; k++) {
                        const float c = cf[(size_t)k].real(), d = cf[(size_t)k].imag();
                        wr[k] = sr[(size_t)k] * c - si[(size_t)k] * d;
                        wi[k] = -(sr[(size_t)k] * d + si[(size_t)k] * c);
                    }
                    ft.run();                                              // conj(fft(conj(X))) = M * ifft(X)
                    wr = ft.re();
                    wi = ft.im();
                    float* pr = &P[(size_t)prn * M];
                    for (int k = 0; k < M; k++) pr[k] += wr[k] * wr[k] + wi[k] * wi[k];
                }
            }
            for (int prn = 1; prn <= 32; prn++) {
                const float* pr = &P[(size_t)prn * M];
                double peak = 0; int kmax = 0;
                for (int k = 0; k < M; k++) if (pr[k] > peak) { peak = pr[k]; kmax = k; }
                double second = 0, sum = 0; int cnt = 0;                  // second peak and noise floor, outside the guard
                for (int k = 0; k < M; k++) {
                    int dd = std::abs(k - kmax); if (dd > M / 2) dd = M - dd;
                    if (dd <= gw) continue;
                    sum += pr[k]; cnt++;
                    if (pr[k] > second) second = pr[k];
                }
                if (peak > best[(size_t)prn].peak) best[(size_t)prn] = {peak, second, sum / std::max(1, cnt), fd, (double)kmax * 1023.0 / M};
            }
        }
        std::vector<Hit> found;
        for (int prn = 1; prn <= 32; prn++) {
            const Best& b = best[(size_t)prn];
            if (b.peak < gate * (b.second + 1e-12)) continue;              // reject cross-correlation ghosts
            double cn0 = 10.0 * std::log10(std::max(1e-9, (b.peak / (b.mean + 1e-12) - 1.0) / Tc));
            cn0 = std::clamp(cn0, 20.0, 60.0);
            if (cn0 < cn0min) continue;
            found.push_back({prn, b.dop, b.chip, cn0});
        }
        std::sort(found.begin(), found.end(), [](const Hit& a, const Hit& b) { return a.cn0 > b.cn0; });
        return found;
    }
    void workerLoop() {
        std::array<std::vector<CF>, 33> codeFft;                     // owned by the worker
        buildCodes(codeFft);
        for (;;) {
            std::vector<CF> buf; double rate, dmax, cn0min; int K;
            {
                std::unique_lock<std::mutex> lk(mtx);
                cv.wait(lk, [&] { return stop.load() || jobReady; });
                if (stop.load()) return;
                buf.swap(jobBuf); rate = jobRate; dmax = jobDop; cn0min = jobCn0; K = jobK;
                jobReady = false;
            }
            std::vector<Hit> found = searchBuf(buf, rate, K, dmax, cn0min, codeFft);
            {
                std::lock_guard<std::mutex> lk(mtx);
                hits.swap(found);
                resultVer++;
            }
        }
    }

public:
    GnssAcq() {
        type = "gnssacq"; title = "GNSS satellite list (acquisition)"; category = "Displays";
        ins = {{"in", PT::IQ}}; setOuts({{"list", PT::Frames}});
        addNum("intms", "Integration", 4, 1, 20, 1, "ms");
        addNum("dopmax", "Doppler search (+-)", 5000, 1000, 10000, 500, "Hz");
        addNum("cn0", "Detection threshold", 37, 25, 50, 1, "dB-Hz");
        addNum("upd", "Update every", 1.0, 0.2, 5.0, 0.1, "s", 1);
    }
    ~GnssAcq() override {
        stop.store(true); cv.notify_all();
        if (worker.joinable()) worker.join();
    }
    std::string status() const override {
        if (!note.empty()) return note;
        char h[96];
        std::snprintf(h, sizeof(h), "%zu satellites acquired  (searched PRN 1-32, %d ms)", shown.size(), (int)num("intms"));
        std::string s = h;
        for (const Hit& v : shown) {
            char b[96];
            std::snprintf(b, sizeof(b), "\nPRN%02d  dop %+6.0f Hz  code %6.1f chip  C/N0 %2.0f dB-Hz", v.prn, v.dop, v.chip, v.cn0);
            s += b;
        }
        return s;
    }
    void reset() override {
        ring.clear(); acc = 0.0; shown.clear(); note.clear();
        std::lock_guard<std::mutex> lk(mtx); hits.clear();
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0]; o.clear(); o.type = PT::Frames;
        if (!in[0] || in[0]->rate <= 0 || in[0]->iq.empty()) return;
        o.freqHz = in[0]->freqHz; o.rx = in[0]->rx;
        if (!started) { started = true; worker = std::thread(&GnssAcq::workerLoop, this); }

        const double rate = in[0]->rate;
        if (rate < MINRATE) {
            // keep the pipeline flowing, but say why nothing is found
            note.clear();
            char b[128];
            std::snprintf(b, sizeof(b), "sample rate %.2f MS/s too low - GPS L1 C/A needs ~2 MS/s or more", rate / 1e6);
            note = b;
            shown.clear();
            o.frames.emplace_back(note.begin(), note.end());
            return;
        }
        note.clear();
        const int msN = (int)std::llround(rate / 1000.0);
        const int K = std::max(1, (int)num("intms"));
        const size_t cap = (size_t)msN * K;
        ring.insert(ring.end(), in[0]->iq.begin(), in[0]->iq.end());
        if (ring.size() > cap) ring.erase(ring.begin(), ring.end() - cap);
        acc += (double)in[0]->iq.size() / rate;

        // hand a fresh snapshot to the worker when it is idle and enough has elapsed
        if (acc >= num("upd") && ring.size() >= cap) {
            std::unique_lock<std::mutex> lk(mtx, std::try_to_lock);
            if (lk.owns_lock() && !jobReady) {
                jobBuf.assign(ring.end() - cap, ring.end());
                jobRate = rate; jobK = K; jobDop = num("dopmax"); jobCn0 = num("cn0");
                jobReady = true; acc = 0.0;
                lk.unlock(); cv.notify_one();
            }
        }
        // publish the worker's latest list (if new) as text frames
        {
            std::lock_guard<std::mutex> lk(mtx);
            if (resultVer != emittedVer) { shown = hits; emittedVer = resultVer; }
        }
        char h[64]; std::snprintf(h, sizeof(h), "GNSS %zu satellites in view", shown.size());
        o.frames.emplace_back(h, h + std::strlen(h));
        for (const Hit& v : shown) {
            char b[96];
            std::snprintf(b, sizeof(b), "PRN%02d  dop %+6.0f Hz  code %6.1f chip  C/N0 %2.0f dB-Hz", v.prn, v.dop, v.chip, v.cn0);
            o.frames.emplace_back(b, b + std::strlen(b));
        }
    }
    sf::Vector2f viewSize() const override { return {470.0f, 210.0f}; }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        d.rect(r, sf::Color(6, 9, 14), sf::Color(50, 60, 75));
        d.text("satellites in view (acquisition - no fix)", r.position.x + 6, r.position.y + 3, 10, sf::Color(120, 140, 170));
        if (!note.empty()) { d.text(note, r.position.x + 6, r.position.y + 22, 11, sf::Color(230, 160, 90)); return; }
        if (shown.empty()) { d.text("searching PRN 1-32 ...", r.position.x + 6, r.position.y + 20, 11, sf::Color(90, 110, 130)); return; }
        const float x0 = r.position.x + 10, y1 = r.position.y + r.size.y - 22;
        const float top = r.position.y + 22, hh = y1 - top;
        const size_t n = std::min<size_t>(shown.size(), 16);
        const float bw = (r.size.x - 20) / (float)n;
        for (size_t i = 0; i < n; i++) {
            const Hit& v = shown[i];
            const float f = std::clamp((float)(v.cn0 - 20.0) / 40.0f, 0.05f, 1.0f);
            const float bh = hh * f, bx = x0 + i * bw;
            const sf::Color col = v.cn0 >= 42 ? sf::Color(90, 220, 130) : v.cn0 >= 35 ? sf::Color(220, 200, 90) : sf::Color(220, 130, 90);
            d.rect(sf::FloatRect({bx + 2, y1 - bh}, {bw - 4, bh}), col, col);
            char p[8]; std::snprintf(p, sizeof(p), "%d", v.prn);
            d.text(p, bx + 3, y1 + 3, 9, sf::Color(150, 170, 190));
            char q[8]; std::snprintf(q, sizeof(q), "%.0f", v.cn0);
            d.text(q, bx + 3, y1 - bh - 11, 9, col);
        }
    }
};

// =====================================================================
//  GNSS L1 C/A FULL signal: C/A + a real 50 bps navigation message, so a
//  receiver reads the ephemeris and solves a POSITION FIX at the location
//  you type. Self-sufficient: a synthetic, self-consistent 24-SV
//  constellation (no RINEX, no external tool). See PipelineGnssNav.h for
//  the gps-sdr-sim-derived nav machinery (MIT). Shielded chamber only.
// =====================================================================
class GnssL1Full : public Block {
    std::array<gpsnav::ephem_t, 33> eph;
    std::vector<gpsnav::Channel> chans;
    gpsnav::gpstime_t grx{0, 0};
    double xyz[3]{0, 0, 0};
    GenClock clk;
    int loadedVer = -1;
    double refreshAcc = 0.0;
    bool needRefresh = true;
    long long frameIdx = -1;

    void loc(double& la, double& lo, double& h) {
        la = 54.5189; lo = 18.5305; h = 10;
        std::stringstream ss(text("loc")); ss >> la; ss >> lo; ss >> h;
    }
    void rebuild() {
        const int week = 0;
        gpsnav::buildConstellation(eph, week, 0.0);
        double la, lo, h; loc(la, lo, h);
        const double llh[3] = {la * gpsnav::GPS_PI / 180.0, lo * gpsnav::GPS_PI / 180.0, h};
        gpsnav::llh2xyz(llh, xyz);
        grx = {week, num("tsec")};
        const double mask = num("mask");
        const int maxch = (int)num("sats");
        chans.clear();
        for (int prn = 1; prn <= 32 && (int)chans.size() < maxch; prn++) {
            double azel[2];
            if (gpsnav::checkSatVisibility(eph[(size_t)prn], grx, xyz, mask, azel) != 1) continue;
            gpsnav::Channel c; c.prn = prn;
            gpsnav::codegen(c.ca, prn);
            gpsnav::eph2sbf(eph[(size_t)prn], c.sbf);
            gpsnav::generateNavMsg(grx, c, 1);
            gpsnav::range_t rho; gpsnav::computeRange(&rho, eph[(size_t)prn], grx, xyz); c.rho0 = rho;
            c.azel[0] = azel[0]; c.azel[1] = azel[1]; c.carr = {1, 0};
            chans.push_back(c);
        }
        needRefresh = true; refreshAcc = 0.0;
        frameIdx = (long long)std::floor(grx.sec / 30.0);
    }
    void refresh(double dt, double rate) {
        for (auto& c : chans) {
            gpsnav::range_t rho; gpsnav::computeRange(&rho, eph[(size_t)c.prn], grx, xyz);
            c.azel[0] = rho.azel[0]; c.azel[1] = rho.azel[1];
            gpsnav::computeCodePhase(c, rho, dt);
            c.cstep = std::polar(1.0, 2.0 * PI_D * c.f_carr / rate);
        }
    }

public:
    GnssL1Full() {
        type = "gnssl1"; title = "GNSS L1 C/A full signal (nav data, fix)"; category = "Sources"; setOuts({{"I/Q", PT::IQ}});
        addText("loc", "Location (lat lon alt)", "54.5189 18.5305 10");
        addNum("rate", "Sample rate", 2600000, 1000000, 10000000, 100000, "S/s");
        addNum("sats", "Satellites (max)", 10, 4, 12, 1, "");
        addNum("mask", "Elevation mask", 5, 0, 30, 1, "deg");
        addNum("tsec", "Scenario time", 100000, 0, 604800, 1000, "s");
        addNum("level", "Output level", 0.5, 0.0, 1.0, 0.05, "", 2);
    }
    std::string status() const override {
        if (chans.empty()) return "no satellites in view (check the location / mask)";
        char b[128];
        std::snprintf(b, sizeof(b), "%zu satellites, %.1f MS/s, full nav message -> position fix", chans.size(), num("rate") / 1e6);
        std::string s = b;
        s += "\nPRN:"; for (const auto& c : chans) { char q[12]; std::snprintf(q, sizeof(q), " %d", c.prn); s += q; }
        return s;
    }
    void reset() override { chans.clear(); needRefresh = true; refreshAcc = 0.0; loadedVer = -1; frameIdx = -1; }
    void process(const std::vector<const Stream*>&) override {
        Stream& o = out[0]; o.clear(); o.type = PT::IQ; o.rate = num("rate");
        const double rate = num("rate");
        if (loadedVer != paramVersion) { loadedVer = paramVersion; rebuild(); o.newBurst = true; }
        const size_t n = clk.take(tick, rate);
        if (n == 0 || chans.empty()) return;
        if (needRefresh || refreshAcc >= 0.1) { const double dt = needRefresh ? 0.1 : refreshAcc; refresh(dt, rate); refreshAcc = 0.0; needRefresh = false; }
        const float lvl = (float)(num("level") / std::sqrt((double)std::max<size_t>(1, chans.size())));
        const double dcode = 1.0 / rate;
        o.iq.resize(n);
        for (size_t i = 0; i < n; i++) {
            std::complex<float> acc{0, 0};
            for (auto& c : chans) {
                acc += (float)(c.dataBit * c.codeCA) * std::complex<float>((float)c.carr.real(), (float)c.carr.imag());
                c.carr *= c.cstep;
                c.code_phase += c.f_code * dcode;
                if (c.code_phase >= gpsnav::CA_SEQ_LEN) {
                    c.code_phase -= gpsnav::CA_SEQ_LEN;
                    if (++c.icode >= 20) {
                        c.icode = 0;
                        if (++c.ibit >= 30) { c.ibit = 0; if (++c.iword >= gpsnav::N_DWRD) c.iword = gpsnav::N_DWRD - 1; }
                        c.dataBit = (int)((c.dwrd[c.iword] >> (29 - c.ibit)) & 0x1UL) * 2 - 1;
                    }
                }
                c.codeCA = c.ca[(int)c.code_phase] * 2 - 1;
            }
            o.iq[i] = acc * lvl;
        }
        grx = gpsnav::incGpsTime(grx, (double)n / rate);
        refreshAcc += (double)n / rate;
        for (auto& c : chans) c.carr /= std::abs(c.carr) + 1e-9;
        const long long fi = (long long)std::floor(grx.sec / 30.0);
        if (fi != frameIdx) { frameIdx = fi; for (auto& c : chans) gpsnav::generateNavMsg(grx, c, 0); }
    }
};
