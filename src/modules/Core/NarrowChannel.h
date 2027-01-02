#pragma once

#include <vector>
#include <memory>
#include <complex>
#include <cmath>
#include <algorithm>
#include <functional>
#include "../../Decimator.h"
#include "../../FastDsp.h"
#include "FastStage.h"

// =====================================================================
//  Narrow channel receiver: cuts a few kHz out of the I/Q stream and
//  delivers complex baseband at an exact output rate (e.g. 12000 or
//  375 S/s), centred on the given offset.
//
//   NCO mix -> halfband decimation (power of two) -> low-pass FIR ->
//   fractional resampler (linear interpolation, the signal is well
//   oversampled there)
//
//  Used by the FT8 / FT4 / WSPR and CW decoders. Runs on the DSP thread.
// =====================================================================

class NarrowChannel {
    using C = std::complex<double>;
    static constexpr double PI_D = 3.14159265358979323846;
    double fs = 0.0, outRate = 0.0, cutoff = 0.0, transition = 0.0, minOver = 2.0, offsetHz = 1e18;
    double mid = 0.0;
    faststage::Stage stage;          // mix + halfbands, in float (the filters' stopband is the limit, -74 dB)
    int factor = 1;
    std::vector<float> fir;
    std::vector<float> wr, wi;       // history (taps) + the block
    // Wide channels: the same filter as a multiplication of spectra (overlap-save). A channel
    // wider than a quarter of the input rate can't be decimated, and 131 to 255 taps for each of
    // millions of samples a second took a whole core.
    static constexpr size_t FN = 2048;
    std::unique_ptr<fastdsp::Fft<float>> ft;
    std::vector<float> hr, hi;       // the spectrum of the taps (/ FN)
    std::vector<float> yr, yi;       // the filtered block

    void filterBlock(size_t cnt) {
        const size_t taps = fir.size(), part = FN - taps + 1;
        if (!ft) ft = std::make_unique<fastdsp::Fft<float>>(FN);
        if (hr.empty()) {
            std::fill(ft->re(), ft->re() + FN, 0.0f);
            std::fill(ft->im(), ft->im() + FN, 0.0f);
            std::copy(fir.begin(), fir.end(), ft->re());
            ft->run();
            hr.assign(ft->re(), ft->re() + FN);
            hi.assign(ft->im(), ft->im() + FN);
            for (size_t k = 0; k < FN; k++) { hr[k] /= (float)FN; hi[k] /= (float)FN; }
        }
        yr.resize(cnt); yi.resize(cnt);
        for (size_t a = 0; a < cnt; a += part) {
            const size_t m = std::min(part, cnt - a), len = m + taps - 1;
            {
                float* re = ft->re();
                float* im = ft->im();
                std::copy(wr.data() + a + 1, wr.data() + a + 1 + len, re);
                std::copy(wi.data() + a + 1, wi.data() + a + 1 + len, im);
                std::fill(re + len, re + FN, 0.0f);
                std::fill(im + len, im + FN, 0.0f);
            }
            ft->run();
            {
                float* FASTDSP_RESTRICT re = ft->re();
                float* FASTDSP_RESTRICT im = ft->im();
                const float* FASTDSP_RESTRICT gr = hr.data();
                const float* FASTDSP_RESTRICT gi = hi.data();
                for (size_t k = 0; k < FN; k++) {   // re and im swapped: the next transform is then the inverse one
                    const float pr = re[k] * gr[k] - im[k] * gi[k], pi = re[k] * gi[k] + im[k] * gr[k];
                    re[k] = pi;
                    im[k] = pr;
                }
            }
            ft->run();
            std::copy(ft->im() + taps - 1, ft->im() + taps - 1 + m, yr.data() + a);
            std::copy(ft->re() + taps - 1, ft->re() + taps - 1 + m, yi.data() + a);
        }
    }
    double phase = 0.0;      // resampler position between `prev` and `cur` (0..1)
    double step = 1.0;       // input samples per output sample
    C prev = C(0.0, 0.0);
    bool havePrev = false;

    void design() {
        int f = 1;
        // 2..4 x the output rate before the FIR (minOver 2): the linear interpolation then
        // leaves its images > 35 dB down. minOver 1 (wide channels, e.g. VDL2) is cheaper.
        while (fs / (f * 2) >= outRate * minOver) f *= 2;
        factor = f;
        stage = faststage::Stage();
        mid = fs / factor;
        // Blackman window: transition width ~ 5.5 * rate / taps
        int taps = (int)std::ceil(5.5 * mid / std::max(1.0, transition)) | 1;
        taps = std::clamp(taps, 31, 255);
        std::vector<double> h(taps);
        const double fc = std::min(cutoff, mid * 0.45) / mid;
        double sum = 0.0;
        for (int i = 0; i < taps; i++) {
            const int m = i - taps / 2;
            const double s = m == 0 ? 2.0 * fc : std::sin(2.0 * PI_D * fc * m) / (PI_D * m);
            const double w = 0.42 - 0.5 * std::cos(2.0 * PI_D * i / (taps - 1)) + 0.08 * std::cos(4.0 * PI_D * i / (taps - 1));
            h[i] = s * w;
            sum += h[i];
        }
        fir.resize(taps);
        hr.clear();
        for (int i = 0; i < taps; i++) fir[i] = (float)(h[i] / sum);
        wr.assign(taps, 0.0f);
        wi.assign(taps, 0.0f);
        step = mid / outRate;
        phase = 0.0;
        havePrev = false;
    }

public:
    // cutoffHz: -6 dB edge of the channel filter (one side, the channel is +-cutoffHz);
    // transitionHz: width of the filter's slope (narrower = more taps)
    void configure(double sampleRate, double channelOffsetHz, double outputRate, double cutoffHz, double transitionHz,
                   double minOversample = 2.0) {
        if (sampleRate != fs || outputRate != outRate || cutoffHz != cutoff || transitionHz != transition || minOversample != minOver) {
            fs = sampleRate;
            minOver = minOversample;
            outRate = outputRate;
            cutoff = cutoffHz;
            transition = transitionHz;
            design();
            offsetHz = 1e18;
        }
        if (channelOffsetHz != offsetHz) {
            offsetHz = channelOffsetHz;
            stage.configureFactor(fs, offsetHz, factor);
        }
    }

    double inputRate() const { return fs; }

    void reset() {
        stage.reset();
        std::fill(wr.begin(), wr.end(), 0.0f);
        std::fill(wi.begin(), wi.end(), 0.0f);
        phase = 0.0;
        havePrev = false;
    }

    // Appends the output samples to `out`
    void process(const C* in, size_t n, std::vector<std::complex<float>>& out) {
        if (fs <= 0.0 || n == 0) return;
        stage.process(in, n);   // (a channel already at 0 Hz is not mixed)
        const size_t cnt = stage.outN(), taps = fir.size();
        wr.resize(taps + cnt); wi.resize(taps + cnt);
        std::copy(stage.outR(), stage.outR() + cnt, wr.begin() + taps);
        std::copy(stage.outI(), stage.outI() + cnt, wi.begin() + taps);
        // worth it when the block is long and many of its samples need the filter (two for an output)
        const bool byFft = cnt >= FN && (double)taps * std::min(1.0, 2.0 / step) > 40.0;
        if (byFft) filterBlock(cnt);
        for (size_t i = 0; i < cnt; i++) {
            auto filter = [&]() {   // the newest sample is i; the taps are symmetric
                if (byFft) return C(yr[i], yi[i]);
                return C(fastdsp::dot(wr.data() + i + 1, fir.data(), taps), fastdsp::dot(wi.data() + i + 1, fir.data(), taps));
            };
            if (!havePrev) { prev = filter(); havePrev = true; continue; }
            // The resampler's phase does not depend on the signal: work out whether this
            // interval (prev -> y) or the next one (y -> next) has an output sample. If
            // neither, y is never used and the FIR is skipped (when decimating, most of them).
            double p = phase;
            while (p < 1.0) p += step;
            if (phase < 1.0 || p - 1.0 < 1.0) {
                const C y = filter();
                // output samples that fall between prev (phase 0) and y (phase 1)
                while (phase < 1.0) {
                    const C v = prev + (y - prev) * phase;
                    out.push_back(std::complex<float>((float)v.real(), (float)v.imag()));
                    phase += step;
                }
                prev = y;
            }
            phase = p - 1.0;
        }
        std::copy(wr.end() - taps, wr.end(), wr.begin()); wr.resize(taps);
        std::copy(wi.end() - taps, wi.end(), wi.begin()); wi.resize(taps);
    }
};

// =====================================================================
//  Collects a sample stream into fixed UTC time slots (FT8 15 s, FT4
//  7.5 s, WSPR 120 s). The time of every sample comes from a running
//  clock that is gently pulled to the time stamps of the blocks (wall
//  clock for a radio, the recording's time for a file), so block jitter
//  doesn't move samples around; a jump (seek, gap) restarts the slot.
// =====================================================================

template <typename T>
class SlotAssembler {
    double period = 15.0, rate = 12000.0;
    double maxLateStart = 1.5;   // a slot that started later than this is dropped
    double nextT = -1.0;
    double slotStart = -1.0;
    size_t firstIdx = 0;
    std::vector<T> buf;
    bool active = false;

public:
    void configure(double periodSec, double sampleRate, double lateStartSec) {
        if (periodSec == period && sampleRate == rate && lateStartSec == maxLateStart) return;
        period = periodSec; rate = sampleRate; maxLateStart = lateStartSec;
        reset();
    }
    void reset() { nextT = -1.0; slotStart = -1.0; active = false; buf.clear(); }

    double currentSlotStart() const { return slotStart; }
    double secondsIntoSlot() const { return active && nextT > 0 ? nextT - slotStart : -1.0; }
    double periodSec() const { return period; }

    // t0: time (unix UTC) of x[0]. done(slotStart, samples) gets every completed slot.
    template <typename F>
    void push(const T* x, size_t n, double t0, F&& done) {
        if (n == 0) return;
        if (nextT < 0.0 || std::fabs(t0 - nextT) > 1.0) {   // start, or a jump: restart
            nextT = t0;
            active = false;
        } else {
            nextT += 0.02 * (t0 - nextT);                   // follow the block clock slowly
        }
        const double dt = 1.0 / rate;
        const size_t len = (size_t)std::llround(period * rate);
        for (size_t i = 0; i < n; i++) {
            const double s = std::floor(nextT / period) * period;
            if (!active || s != slotStart) {
                if (active && firstIdx <= (size_t)(maxLateStart * rate)) done(slotStart, buf);
                slotStart = s;
                buf.assign(len, T());
                firstIdx = (size_t)std::max(0.0, (nextT - s) * rate);
                active = true;
            }
            const size_t idx = (size_t)std::max(0.0, (nextT - slotStart) * rate);
            if (idx < len) buf[idx] = x[i];
            nextT += dt;
        }
    }
};

// =====================================================================
//  Shared first stage for a group of channels close together (VDL2,
//  ACARS): moves the group's centre to 0 Hz and decimates by a power of
//  two once, so the channels don't each have to mix and filter the full
//  sample rate (10 VDL2 channels at 2.4 MS/s: ~3x less work).
// =====================================================================
class GroupDecimator {
    using C = std::complex<double>;
    static constexpr double PI_D = 3.14159265358979323846;
    double fs = 0.0, centre = 1e18;
    int factor = 1;
    IQDecimator decim;
    C nco = C(1.0, 0.0), step = C(1.0, 0.0);
    std::vector<C> mixed;

public:
    // centreHz: offset of the group's centre from the radio's centre; spanHz: from the lowest
    // channel edge to the highest. Returns true when the output changed (channels must restart).
    bool configure(double sampleRate, double centreHz, double spanHz) {
        int f = 1;
        // keep ~25 % margin around the group (the halfband filters' slopes)
        while (sampleRate / (f * 2) >= spanHz * 1.25) f *= 2;
        if (sampleRate == fs && f == factor && std::fabs(centreHz - centre) < 1.0) return false;
        fs = sampleRate;
        factor = f;
        centre = centreHz;
        decim.setFactor(f);
        factor = decim.getFactor();
        step = std::polar(1.0, -2.0 * PI_D * centre / fs);
        return true;
    }
    double outputRate() const { return fs / factor; }
    double centreHz() const { return centre; }

    const C* process(const C* in, size_t n, size_t& outN) {
        mixed.resize(n);
        for (size_t i = 0; i < n; i++) { mixed[i] = in[i] * nco; nco *= step; }
        nco /= std::abs(nco);
        return decim.process(mixed.data(), n, outN);
    }
};
