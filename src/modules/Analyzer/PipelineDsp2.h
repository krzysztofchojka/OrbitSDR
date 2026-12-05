#pragma once
// =====================================================================
//  More DSP for decoders (included from Pipeline.h, inside namespace pl):
//    - Resample (I/Q): any ratio, polyphase windowed sinc;
//    - Channel (shift + filter + decimate): a frequency-translating FIR,
//      the work of a channelizer (one block per channel);
//    - FLL band-edge: coarse carrier frequency lock before a Costas loop;
//    - Equalizer: CMA (blind, PSK) or LMS decision directed;
//    - GFSK / GMSK demodulator: discriminator, matched filter, clock
//      recovery and decisions in one block (Bluetooth LE, AIS, POCSAG,
//      CC1101, nRF24, ...).
// =====================================================================

class ResampleIQ : public Block {
    static constexpr int P = 64, T = 24;
    std::vector<std::array<float, T>> bank;
    std::vector<CF> hist;
    double pos = 0.0;
    void design(double ratio) {
        bank.assign(P + 1, {});
        const double fc = 0.5 * std::min(1.0, ratio) * 0.9;   // of the input rate
        for (int p = 0; p <= P; p++) {
            const double mu = (double)p / P;
            double sum = 0.0;
            for (int k = 0; k < T; k++) {
                const double x = k - T / 2 + 1 - mu;
                const double s = x == 0.0 ? 1.0 : std::sin(2.0 * PI_D * fc * x) / (2.0 * PI_D * fc * x);
                const double w = std::fabs(x) >= T / 2.0 ? 0.0 : 0.42 + 0.5 * std::cos(2.0 * PI_D * x / T) + 0.08 * std::cos(4.0 * PI_D * x / T);
                bank[p][k] = (float)(s * w);
                sum += s * w;
            }
            for (int k = 0; k < T; k++) bank[p][k] = (float)(bank[p][k] / sum);
        }
        hist.assign(2 * T, CF(0, 0));
        hidx = 0;
        pos = 0.0;
    }
    int hidx = 0;   // the history is kept twice (hist[i] == hist[i + T]): the last T samples are contiguous
public:
    ResampleIQ() { type = "resampleiq"; title = "Resample (I/Q, any rate)"; category = "Resampling"; ins = {{"in", PT::IQ}}; setOuts({{"out", PT::IQ}});
                   addNum("rate", "Output rate", 48000, 100, 100e6, 1000, "S/s"); }
    std::string status() const override { return seenRate > 0 ? std::to_string((long long)seenRate) + " -> " + std::to_string((long long)num("rate")) + " S/s" : ""; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        const double outRate = num("rate");
        passOn(in[0], o, PT::IQ, outRate);
        if (!in[0] || in[0]->rate <= 0) return;
        if (changed(in[0]->rate)) design(outRate / in[0]->rate);
        const double step = in[0]->rate / outRate;
        o.iq.reserve((size_t)(in[0]->iq.size() / step) + 2);
        for (const CF& x : in[0]->iq) {
            hist[(size_t)hidx] = hist[(size_t)hidx + T] = x;
            hidx = hidx + 1 == T ? 0 : hidx + 1;
            const float* w = reinterpret_cast<const float*>(hist.data() + hidx);   // oldest .. newest
            while (pos < 1.0) {
                const auto& h = bank[(int)(pos * P + 0.5)];
                float re = 0.0f, im = 0.0f;
                for (int k = 0; k < T; k++) { re += w[2 * k] * h[k]; im += w[2 * k + 1] * h[k]; }
                o.iq.emplace_back(re, im);
                pos += step;
            }
            pos -= 1.0;
        }
    }
};

// shift by -offset, low-pass, keep 1 in N: only the kept outputs are computed
class XlateBlock : public Block {
    std::vector<float> taps;
    std::vector<CF> hist;
    size_t hp = 0;
    std::complex<double> ph {1, 0}, st {1, 0};
    int cnt = 0;
public:
    XlateBlock() { type = "xlate"; title = "Channel (shift + filter + decimate)"; category = "Channel"; ins = {{"in", PT::IQ}}; setOuts({{"out", PT::IQ}});
                   addNum("off", "Channel at (offset)", 0, -50e6, 50e6, 100, "Hz");
                   addNum("cut", "Half width (+-)", 6250, 10, 10e6, 250, "Hz");
                   addNum("dec", "Decimation", 8, 1, 4096, 1, ""); }
    std::string status() const override { char b[80]; std::snprintf(b, sizeof(b), "%d taps, out %.0f S/s", (int)taps.size(), seenRate / std::max(1.0, num("dec"))); return b; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        const int D = (int)num("dec");
        passOn(in[0], o, PT::IQ, in[0] ? in[0]->rate / D : 0);
        if (!in[0] || in[0]->rate <= 0) return;
        if (changed(in[0]->rate)) {
            taps = designLowpass(in[0]->rate, std::min(num("cut"), in[0]->rate / (2.0 * D) * 0.98));
            hist.assign(taps.size() * 2, CF(0, 0)); hp = 0; cnt = 0;
            st = std::polar(1.0, -2.0 * PI_D * num("off") / in[0]->rate);
        }
        const size_t n = taps.size();
        for (const CF& x : in[0]->iq) {
            const auto v = std::complex<double>(x) * ph;
            ph *= st;
            const CF m((float)v.real(), (float)v.imag());
            hist[hp] = m; hist[hp + n] = m;
            hp = (hp + 1) % n;
            if (++cnt < D) continue;
            cnt = 0;
            CF y(0, 0);
            const CF* p = &hist[hp];
            for (size_t k = 0; k < n; k++) y += p[k] * taps[k];
            o.iq.push_back(y);
        }
        ph /= std::abs(ph);
    }
};

// FLL band-edge (as GNU Radio's fll_band_edge_cc): the power in the two band edges of an
// RRC-shaped signal is equal only when it is centred; the difference steers an NCO
class FllBandEdge : public Block {
    std::vector<CF> up, lo, hist;
    size_t hp = 0;
    double phase = 0.0, freq = 0.0, alpha = 0.0, beta = 0.0;
    double rate = 0.0;
    void design(double sps, double roll, int size) {
        const int M = (int)std::lround(size / sps);
        std::vector<double> bb(size);
        double power = 0.0;
        auto sinc = [](double x) { return x == 0.0 ? 1.0 : std::sin(PI_D * x) / (PI_D * x); };
        for (int i = 0; i < size; i++) { const double k = -M + i * 2.0 / sps; bb[i] = sinc(roll * k - 0.5) + sinc(roll * k + 0.5); power += bb[i]; }
        up.assign(size, CF(0, 0)); lo.assign(size, CF(0, 0));
        const double N = (size - 1) / 2.0;
        for (int i = 0; i < size; i++) {
            const double tap = bb[i] / power, k = (-N + i) / (2.0 * sps);
            lo[size - i - 1] = CF((float)(tap * std::cos(-2 * PI_D * (1 + roll) * k)), (float)(tap * std::sin(-2 * PI_D * (1 + roll) * k)));
            up[size - i - 1] = CF((float)(tap * std::cos(2 * PI_D * (1 + roll) * k)), (float)(tap * std::sin(2 * PI_D * (1 + roll) * k)));
        }
        hist.assign(size * 2, CF(0, 0)); hp = 0;
        const double w = num("bw"), z = std::sqrt(0.5), den = 1.0 + 2.0 * z * w + w * w;
        alpha = 4.0 * z * w / den; beta = 4.0 * w * w / den;
    }
public:
    FllBandEdge() { type = "fll"; title = "FLL band-edge (coarse carrier)"; category = "Sync"; ins = {{"in", PT::IQ}}; setOuts({{"out", PT::IQ}, {"freq (Hz)", PT::Real}});
                    addNum("baud", "Symbol rate", 2400, 1, 10e6, 100, "Bd");
                    addNum("roll", "Roll-off", 0.35, 0.05, 1.0, 0.05, "", 2);
                    addNum("size", "Filter size", 45, 9, 401, 2, "taps");
                    addNum("bw", "Loop bandwidth", 0.005, 0.0001, 0.1, 0.001, "", 4);
                    addNum("max", "Pull-in up to", 0.2, 0.01, 1.0, 0.01, "x rate", 2); }
    void reset() override { phase = freq = 0.0; }
    std::string status() const override { char b[64]; std::snprintf(b, sizeof(b), "offset %+.1f Hz", -freq * rate / (2 * PI_D)); return b; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0]; Stream& of = out[1];
        passOn(in[0], o, PT::IQ, in[0] ? in[0]->rate : 0);
        passOn(in[0], of, PT::Real, in[0] ? in[0]->rate : 0);
        if (!in[0] || in[0]->rate <= 0) return;
        rate = in[0]->rate;
        if (changed(rate)) { design(rate / std::max(1.0, num("baud")), num("roll"), (int)num("size") | 1); reset(); }
        const size_t n = up.size();
        const double fmax = 2 * PI_D * num("max");
        for (const CF& x : in[0]->iq) {
            const CF nco((float)std::cos(phase), (float)std::sin(phase));
            const CF y = x * nco;
            o.iq.push_back(y);
            hist[hp] = y; hist[hp + n] = y;
            hp = (hp + 1) % n;
            CF u(0, 0), l(0, 0);
            const CF* p = &hist[hp];
            for (size_t k = 0; k < n; k++) { u += p[k] * up[k]; l += p[k] * lo[k]; }
            const double e = std::norm(l) - std::norm(u);
            freq = std::clamp(freq + beta * e, -fmax, fmax);
            phase = std::remainder(phase + freq + alpha * e, 2 * PI_D);
            of.re.push_back((float)(-freq * rate / (2 * PI_D)));
        }
    }
};

// Adaptive equalizer on symbols (one sample per symbol, after the clock recovery)
class EqualizerBlock : public Block {
    std::vector<CF> w, x;
    double power = 1.0;
    double errAvg = 0.0;
public:
    EqualizerBlock() { type = "equalizer"; title = "Equalizer (CMA / LMS)"; category = "Sync"; ins = {{"symbols", PT::IQ}}; setOuts({{"symbols", PT::IQ}});
                       addChoice("algo", "Algorithm", {"CMA (blind, PSK)", "LMS decision directed: BPSK", "LMS decision directed: QPSK"});
                       addNum("taps", "Taps", 11, 1, 101, 2, "");
                       addNum("mu", "Step size", 0.002, 0.00001, 0.1, 0.0005, "", 5); }
    void reset() override { w.clear(); }
    std::string status() const override { char b[64]; std::snprintf(b, sizeof(b), "error %.3f", errAvg); return b; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        passOn(in[0], o, PT::IQ, in[0] ? in[0]->rate : 0);
        if (!in[0]) return;
        const int N = (int)num("taps") | 1;
        if (changed(1.0) || (int)w.size() != N) { w.assign(N, CF(0, 0)); w[N / 2] = CF(1, 0); x.assign(N, CF(0, 0)); }
        const float mu = (float)num("mu");
        const int algo = choice("algo");
        for (const CF& s0 : in[0]->iq) {
            power += 0.001 * (std::norm(s0) - power);
            const CF s = s0 / (float)std::sqrt(std::max(power, 1e-12));
            std::memmove(x.data() + 1, x.data(), (N - 1) * sizeof(CF));
            x[0] = s;
            CF y(0, 0);
            for (int k = 0; k < N; k++) y += std::conj(w[k]) * x[k];
            CF e;
            if (algo == 0) e = y * (std::norm(y) - 1.0f);
            else if (algo == 1) e = y - CF(y.real() >= 0 ? 1.0f : -1.0f, 0.0f);
            else { const float a = 0.70710678f; e = y - CF(y.real() >= 0 ? a : -a, y.imag() >= 0 ? a : -a); }
            for (int k = 0; k < N; k++) w[k] -= mu * x[k] * std::conj(e);
            errAvg += 0.001 * (std::abs(e) - errAvg);
            o.iq.push_back(y);
        }
    }
};

// GFSK / GMSK / 2-FSK in one block: FM discriminator -> moving average over a symbol ->
// Gardner clock recovery -> decision. Out: bits, and the soft values at the symbol instants
class GfskDemod : public Block {
    CF prev {1, 0};
    std::vector<float> ma;
    size_t mp = 0;
    double acc = 0.0;
    std::deque<float> h;      // the filtered signal, a few symbols back
    double t = 0.0, sps = 1.0, err = 0.0;
    float prevSym = 0.0f;
    double dcAvg = 0.0, level = 1.0;
    long long syms = 0;
public:
    GfskDemod() { type = "gfsk"; title = "GFSK / GMSK demodulator"; category = "Demodulate"; ins = {{"in", PT::IQ}}; setOuts({{"bits", PT::Sym}, {"soft", PT::Real}});
                  addNum("baud", "Symbol rate", 9600, 10, 10e6, 100, "Bd");
                  addNum("gain", "Clock loop gain", 0.03, 0.001, 0.3, 0.005, "", 3);
                  addChoice("dc", "Frequency offset", {"follow (remove the mean)", "none"});
                  addChoice("inv", "Bits", {"high frequency = 1", "high frequency = 0"}); }
    void reset() override { t = 0.0; h.clear(); dcAvg = 0.0; }
    std::string status() const override { char b[80]; std::snprintf(b, sizeof(b), "%.2f samples/symbol, %lld symbols", sps, syms); return b; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& ob = out[0]; Stream& os = out[1];
        passOn(in[0], ob, PT::Sym, num("baud"));
        passOn(in[0], os, PT::Real, num("baud"));
        ob.levels = 2;
        if (!in[0] || in[0]->rate <= 0) return;
        sps = in[0]->rate / std::max(1.0, num("baud"));
        if (changed(in[0]->rate)) { ma.assign((size_t)std::max(1.0, std::round(sps)), 0.0f); mp = 0; acc = 0.0; reset(); }
        if (in[0]->newBurst) reset();
        if (sps < 2.0) return;
        const double g = num("gain");
        const bool follow = choice("dc") == 0, inv = choice("inv") == 1;
        for (const CF& x : in[0]->iq) {
            const float f = std::arg(x * std::conj(prev));
            prev = x;
            acc += f - ma[mp]; ma[mp] = f; mp = (mp + 1) % ma.size();
            float v = (float)(acc / ma.size());
            if (follow) { dcAvg += (v - dcAvg) * (1.0 / (sps * 64.0)); v -= (float)dcAvg; }
            h.push_back(v);
            if (h.size() > (size_t)(sps * 3) + 4) h.pop_front();
            t += 1.0;
            if (t < sps || h.size() < (size_t)sps + 2) continue;
            t -= sps;
            // the strobe is t samples before the newest; the mid point half a symbol before it
            auto at = [&](double back) {
                const double pos = (double)h.size() - 1 - back;
                const size_t i = (size_t)std::clamp(std::floor(pos), 0.0, (double)h.size() - 2);
                const double fr = pos - i;
                return (float)(h[i] + (h[i + 1] - h[i]) * fr);
            };
            const float s = at(t), mid = at(t + sps / 2.0);
            level += 0.01 * (std::fabs(s) - level);
            err = (prevSym - s) * mid / std::max(level * level, 1e-9);
            t -= std::clamp(g * err, -0.25, 0.25) * sps;
            prevSym = s;
            syms++;
            os.re.push_back(s / (float)std::max(level, 1e-9));
            ob.sym.push_back((uint8_t)((s > 0) != inv));
        }
    }
};
