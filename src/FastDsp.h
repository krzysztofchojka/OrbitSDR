#pragma once

#include <vector>
#include <complex>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <memory>

// =====================================================================
//  Kernels of the receive path, written so that the compiler vectorises
//  them with the plain -O3 build (SSE2 on any x86-64, NEON on ARM): float,
//  real and imaginary parts in separate arrays, no branches in the loops.
//  The sums go into eight lanes: without -ffast-math a compiler must not
//  reorder a plain float sum, so it would stay scalar.
// =====================================================================

namespace fastdsp {

#if defined(_MSC_VER)
#define FASTDSP_RESTRICT __restrict
#else
#define FASTDSP_RESTRICT __restrict__
#endif

// sum of x[k] * h[k]
inline float dot(const float* FASTDSP_RESTRICT x, const float* FASTDSP_RESTRICT h, size_t n) {
    float a[8] = {};
    size_t k = 0;
    for (; k + 8 <= n; k += 8)
        for (size_t j = 0; j < 8; j++) a[j] += x[k + j] * h[k + j];
    float s = ((a[0] + a[4]) + (a[1] + a[5])) + ((a[2] + a[6]) + (a[3] + a[7]));
    for (; k < n; k++) s += x[k] * h[k];
    return s;
}

// the same for interleaved complex samples and real taps
inline std::complex<float> dot(const std::complex<float>* x, const float* FASTDSP_RESTRICT h, size_t n) {
    const float* FASTDSP_RESTRICT p = reinterpret_cast<const float*>(x);
    float a[8] = {};
    size_t k = 0;
    for (; k + 4 <= n; k += 4) {
        const float t[8] = {h[k], h[k], h[k + 1], h[k + 1], h[k + 2], h[k + 2], h[k + 3], h[k + 3]};
        for (size_t j = 0; j < 8; j++) a[j] += p[2 * k + j] * t[j];
    }
    float re = (a[0] + a[4]) + (a[2] + a[6]), im = (a[1] + a[5]) + (a[3] + a[7]);
    for (; k < n; k++) { re += p[2 * k] * h[k]; im += p[2 * k + 1] * h[k]; }
    return {re, im};
}

inline float sum(const float* x, size_t n) {
    float a[8] = {};
    size_t k = 0;
    for (; k + 8 <= n; k += 8) for (size_t j = 0; j < 8; j++) a[j] += x[k + j];
    float s = ((a[0] + a[4]) + (a[1] + a[5])) + ((a[2] + a[6]) + (a[3] + a[7]));
    for (; k < n; k++) s += x[k];
    return s;
}

// atan2 without branches, within 3e-7 rad (Abramowitz & Stegun 4.4.49). atan2(0, 0) = 0.
inline float atan2f_(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float mx = ax > ay ? ax : ay, mn = ax > ay ? ay : ax;
    const float t = mn / (mx + 1e-37f), s = t * t;
    const float p = t + t * s * (-0.3333314528f + s * (0.1999355085f + s * (-0.1420889944f + s * (0.1065626393f +
                    s * (-0.0752896400f + s * (0.0429096138f + s * (-0.0161657367f + s * 0.0028662257f)))))));
    const float a = ay > ax ? 1.57079632679f - p : p;
    const float b = x < 0.0f ? 3.14159265359f - a : a;
    return y < 0.0f ? -b : b;
}

// FM discriminator: the phase from each sample to the next (rad). pr / pi: the sample before the
// block, updated. out may not overlap the input.
inline void discriminate(const float* FASTDSP_RESTRICT re, const float* FASTDSP_RESTRICT im, size_t n,
                         float& pr, float& pi, float* FASTDSP_RESTRICT out) {
    if (n == 0) return;
    out[0] = atan2f_(im[0] * pr - re[0] * pi, re[0] * pr + im[0] * pi);
    const float* FASTDSP_RESTRICT r0 = re;
    const float* FASTDSP_RESTRICT i0 = im;
    for (size_t k = 1; k < n; k++)
        out[k] = atan2f_(im[k] * r0[k - 1] - re[k] * i0[k - 1], re[k] * r0[k - 1] + im[k] * i0[k - 1]);
    pr = re[n - 1];
    pi = im[n - 1];
}

// sin and cos of a phase in -2 pi ... 4 pi, within 3e-7
inline void sincosf_(double phase, float& s, float& c) {
    const double q = phase * 0.63661977236758134308;              // quarters
    const int k = (int)(q + (q < 0 ? -0.5 : 0.5));
    const float x = (float)(phase - k * 1.57079632679489661923), z = x * x;
    const float sn = x + x * z * (-1.6666666e-1f + z * (8.3333310e-3f + z * (-1.9840874e-4f + z * 2.7525562e-6f)));
    const float cs = 1.0f + z * (-0.5f + z * (4.16666418e-2f + z * (-1.3888397e-3f + z * 2.4760495e-5f)));
    switch (k & 3) {
        case 0:  s = sn;  c = cs;  break;
        case 1:  s = cs;  c = -sn; break;
        case 2:  s = -sn; c = -cs; break;
        default: s = -cs; c = sn;  break;
    }
}

// windowed sinc (Blackman) low-pass, unity gain at 0 Hz; fc as a fraction of the sample rate
inline std::vector<float> lowpass(double fc, int taps) {
    const double pi = 3.14159265358979323846;
    std::vector<double> h(taps);
    double s = 0.0;
    const double mid = (taps - 1) / 2.0;
    for (int i = 0; i < taps; i++) {
        const double m = i - mid;
        const double v = std::fabs(m) < 1e-9 ? 2.0 * fc : std::sin(2.0 * pi * fc * m) / (pi * m);
        h[i] = v * (0.42 - 0.5 * std::cos(2.0 * pi * i / (taps - 1)) + 0.08 * std::cos(4.0 * pi * i / (taps - 1)));
        s += h[i];
    }
    std::vector<float> f(taps);
    for (int i = 0; i < taps; i++) f[i] = (float)(h[i] / s);
    return f;
}

// Symmetric FIR over whole blocks, one output per input (I and Q, or one real signal)
class BlockFir {
    std::vector<float> h;             // the taps from the centre outwards
    size_t half = 0;
    std::vector<float> wr, wi;        // history + the block

    void kernel(const float* FASTDSP_RESTRICT x, size_t n, float* FASTDSP_RESTRICT y) const {   // x: the centre of output 0
        constexpr size_t CH = 1024;                                // pieces that stay in the L1 cache
        for (size_t a = 0; a < n; a += CH) {
            const size_t m = std::min(n, a + CH) - a;
            const float* FASTDSP_RESTRICT c = x + a;
            float* FASTDSP_RESTRICT o = y + a;
            const float h0 = h[0];
            for (size_t k = 0; k < m; k++) o[k] = h0 * c[k];
            size_t j = 1;
            for (; j + 1 <= half; j += 2) {                        // two pairs of taps in one pass
                const float h1 = h[j], h2 = h[j + 1];
                const float* FASTDSP_RESTRICT l1 = c - j;
                const float* FASTDSP_RESTRICT r1 = c + j;
                const float* FASTDSP_RESTRICT l2 = c - j - 1;
                const float* FASTDSP_RESTRICT r2 = c + j + 1;
                for (size_t k = 0; k < m; k++) o[k] += h1 * (l1[k] + r1[k]) + h2 * (l2[k] + r2[k]);
            }
            for (; j <= half; j++) {
                const float h1 = h[j];
                const float* FASTDSP_RESTRICT l1 = c - j;
                const float* FASTDSP_RESTRICT r1 = c + j;
                for (size_t k = 0; k < m; k++) o[k] += h1 * (l1[k] + r1[k]);
            }
        }
    }
    void one(std::vector<float>& w, const float* in, size_t n, std::vector<float>& out) {
        const size_t hist = 2 * half;
        w.resize(hist + n);
        std::copy(in, in + n, w.begin() + hist);
        out.resize(n);
        kernel(w.data() + half, n, out.data());
        std::copy(w.end() - hist, w.end(), w.begin());
    }

public:
    void set(const std::vector<float>& taps) {                     // odd length, symmetric
        half = taps.size() / 2;
        h.assign(taps.begin() + half, taps.end());
        reset();
    }
    void reset() { wr.assign(2 * half, 0.0f); wi.assign(2 * half, 0.0f); }
    void process(const float* re, const float* im, size_t n, std::vector<float>& outR, std::vector<float>& outI) {
        one(wr, re, n, outR);
        one(wi, im, n, outI);
    }
};

// Low-pass and keep every D-th sample (a real signal)
class DecimatorReal {
    std::vector<float> h, w;
    size_t D = 1, phase = 0;
public:
    void set(int factor, std::vector<float> taps) { D = (size_t)std::max(1, factor); h = std::move(taps); reset(); }
    void reset() { w.assign(h.empty() ? 0 : h.size() - 1, 0.0f); phase = 0; }
    int factor() const { return (int)D; }
    size_t nextPhase() const { return phase; }       // the first input sample of the next block that gives an output
    void process(const float* in, size_t n, std::vector<float>& out) {
        out.clear();
        if (D == 1) { out.assign(in, in + n); return; }
        const size_t hist = h.size() - 1;
        w.resize(hist + n);
        std::copy(in, in + n, w.begin() + hist);
        size_t i = phase;
        for (; i < n; i += D) out.push_back(dot(w.data() + i, h.data(), h.size()));
        phase = i - n;
        std::copy(w.end() - hist, w.end(), w.begin());
    }
};

// Low-pass and any lower output rate: a windowed sinc whose taps are interpolated between
// PHASES positions. Two signals at once (left and right).
class ResamplerStereo {
    static constexpr int PHASES = 64;
    std::vector<float> table, h;                     // (PHASES + 1) x taps; the taps of one output
    size_t taps = 0;
    std::vector<float> wl, wr;
    double pos = 0.0, step = 1.0;                    // of the next output in the block
public:
    void set(double inRate, double outRate, double cutoffHz, int nTaps) {
        taps = (size_t)nTaps;
        step = inRate / outRate;
        const std::vector<float> p = lowpass(cutoffHz / (inRate * PHASES), nTaps * PHASES + 1);
        table.assign((PHASES + 1) * taps, 0.0f);
        for (int q = 0; q <= PHASES; q++) {
            double s = 0.0;
            for (size_t k = 0; k < taps; k++) s += p[(taps - 1 - k) * PHASES + q];
            for (size_t k = 0; k < taps; k++) table[q * taps + k] = (float)(p[(taps - 1 - k) * PHASES + q] / s);
        }
        h.resize(taps);
        reset();
    }
    void reset() { wl.assign(taps, 0.0f); wr.assign(taps, 0.0f); pos = 0.0; }
    template <typename F>
    void process(const float* l, const float* r, size_t n, F&& out) {
        wl.resize(taps + n); wr.resize(taps + n);
        std::copy(l, l + n, wl.begin() + taps);
        std::copy(r, r + n, wr.begin() + taps);
        while (pos < (double)n) {
            const size_t i = (size_t)pos;
            const double f = (pos - (double)i) * PHASES;
            const int q = std::min((int)f, PHASES - 1);
            const float a = (float)(f - q);
            const float* t0 = &table[(size_t)q * taps];
            const float* t1 = t0 + taps;
            for (size_t k = 0; k < taps; k++) h[k] = t0[k] + a * (t1[k] - t0[k]);
            out(dot(wl.data() + i + 1, h.data(), taps), dot(wr.data() + i + 1, h.data(), taps));
            pos += step;
        }
        pos -= (double)n;
        std::copy(wl.end() - taps, wl.end(), wl.begin()); wl.resize(taps);
        std::copy(wr.end() - taps, wr.end(), wr.begin()); wr.resize(taps);
    }
};

// FFT of a power of two (forward, not scaled), separate real / imaginary arrays. Stockham, radix 4
// (one pass of radix 2 when needed): no bit reversal, the twiddle factors come from a table.
template <typename T>
class Fft {
    size_t N;
    std::vector<T> tw;                               // per pass: w1, w2, w3 (re, im) for each p
    std::vector<T> ar, ai, br, bi;

    // n: the length of the remaining transforms, s: how many of them (the stride)
    static void pass4(size_t n, size_t s, const T* FASTDSP_RESTRICT w, const T* FASTDSP_RESTRICT xr, const T* FASTDSP_RESTRICT xi,
                      T* FASTDSP_RESTRICT yr, T* FASTDSP_RESTRICT yi) {
        const size_t m = n / 4;
        const T* FASTDSP_RESTRICT w1r = w;         const T* FASTDSP_RESTRICT w1i = w + m;
        const T* FASTDSP_RESTRICT w2r = w + 2 * m; const T* FASTDSP_RESTRICT w2i = w + 3 * m;
        const T* FASTDSP_RESTRICT w3r = w + 4 * m; const T* FASTDSP_RESTRICT w3i = w + 5 * m;
        auto fly = [](T ar, T ai, T br, T bi, T cr, T ci, T dr, T di, T* r, T* i) {
            const T pr = ar + cr, pi = ai + ci, qr = ar - cr, qi = ai - ci;
            const T ur = br + dr, ui = bi + di, vr = bi - di, vi = dr - br;      // v = -j (b - d)
            r[0] = pr + ur; i[0] = pi + ui;
            r[1] = qr + vr; i[1] = qi + vi;
            r[2] = pr - ur; i[2] = pi - ui;
            r[3] = qr - vr; i[3] = qi - vi;
        };
        if (s == 1) {
            for (size_t p = 0; p < m; p++) {
                T r[4], i[4];
                fly(xr[p], xi[p], xr[p + m], xi[p + m], xr[p + 2 * m], xi[p + 2 * m], xr[p + 3 * m], xi[p + 3 * m], r, i);
                yr[4 * p] = r[0];                                   yi[4 * p] = i[0];
                yr[4 * p + 1] = r[1] * w1r[p] - i[1] * w1i[p];      yi[4 * p + 1] = r[1] * w1i[p] + i[1] * w1r[p];
                yr[4 * p + 2] = r[2] * w2r[p] - i[2] * w2i[p];      yi[4 * p + 2] = r[2] * w2i[p] + i[2] * w2r[p];
                yr[4 * p + 3] = r[3] * w3r[p] - i[3] * w3i[p];      yi[4 * p + 3] = r[3] * w3i[p] + i[3] * w3r[p];
            }
            return;
        }
        for (size_t p = 0; p < m; p++) {
            const T a1 = w1r[p], b1 = w1i[p], a2 = w2r[p], b2 = w2i[p], a3 = w3r[p], b3 = w3i[p];
            const T* FASTDSP_RESTRICT r0 = xr + s * p; const T* FASTDSP_RESTRICT i0 = xi + s * p;
            T* FASTDSP_RESTRICT o = yr + 4 * s * p;    T* FASTDSP_RESTRICT q = yi + 4 * s * p;
            const size_t d = s * m;
            for (size_t k = 0; k < s; k++) {
                T r[4], i[4];
                fly(r0[k], i0[k], r0[k + d], i0[k + d], r0[k + 2 * d], i0[k + 2 * d], r0[k + 3 * d], i0[k + 3 * d], r, i);
                o[k] = r[0];                            q[k] = i[0];
                o[k + s] = r[1] * a1 - i[1] * b1;       q[k + s] = r[1] * b1 + i[1] * a1;
                o[k + 2 * s] = r[2] * a2 - i[2] * b2;   q[k + 2 * s] = r[2] * b2 + i[2] * a2;
                o[k + 3 * s] = r[3] * a3 - i[3] * b3;   q[k + 3 * s] = r[3] * b3 + i[3] * a3;
            }
        }
    }

public:
    explicit Fft(size_t n) : N(n), ar(n), ai(n), br(n), bi(n) {
        const double pi = 3.14159265358979323846;
        for (size_t l = N; l >= 4; l /= 4) {
            const size_t m = l / 4;
            for (int k = 1; k <= 3; k++) {
                for (size_t p = 0; p < m; p++) tw.push_back((T)std::cos(-2.0 * pi * k * p / l));
                for (size_t p = 0; p < m; p++) tw.push_back((T)std::sin(-2.0 * pi * k * p / l));
            }
        }
    }
    size_t size() const { return N; }
    T* re() { return ar.data(); }                    // the input goes here, the result is here after run()
    T* im() { return ai.data(); }
    void run() {
        size_t n = N, s = 1;
        const T* w = tw.data();
        while (n >= 4) {
            pass4(n, s, w, ar.data(), ai.data(), br.data(), bi.data());
            ar.swap(br); ai.swap(bi);
            w += 6 * (n / 4);
            n /= 4; s *= 4;
        }
        if (n == 2) {
            const T* FASTDSP_RESTRICT xr = ar.data(); const T* FASTDSP_RESTRICT xi = ai.data();
            T* FASTDSP_RESTRICT yr = br.data();       T* FASTDSP_RESTRICT yi = bi.data();
            for (size_t k = 0; k < s; k++) {
                yr[k] = xr[k] + xr[k + s]; yi[k] = xi[k] + xi[k + s];
                yr[k + s] = xr[k] - xr[k + s]; yi[k + s] = xi[k] - xi[k + s];
            }
            ar.swap(br); ai.swap(bi);
        }
    }
    // one plan per thread and size
    static Fft& plan(size_t n) {
        static thread_local std::vector<std::unique_ptr<Fft>> plans(64);
        size_t b = 0;
        while (((size_t)1 << b) < n) b++;
        if (!plans[b]) plans[b] = std::make_unique<Fft>(n);
        return *plans[b];
    }
};

} // namespace fastdsp
