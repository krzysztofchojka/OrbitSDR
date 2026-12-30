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
