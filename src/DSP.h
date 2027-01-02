#pragma once

#include <vector>
#include <complex>
#include <cmath>
#include <algorithm>
#include "FastDsp.h"

using Complex = std::complex<double>;
const double PI = 3.14159265358979323846;

// Fast Fourier Transform (forward, not scaled, in place), see fastdsp::Fft
// NOTE: The size of vector 'a' must be a power of 2!
inline void fft(std::vector<Complex>& a) {
    const size_t n = a.size();
    if (n <= 1) return;
    auto& f = fastdsp::Fft<double>::plan(n);
    double* re = f.re();
    double* im = f.im();
    for (size_t i = 0; i < n; i++) { re[i] = a[i].real(); im[i] = a[i].imag(); }
    f.run();
    re = f.re(); im = f.im();   // (the buffers swap places)
    for (size_t i = 0; i < n; i++) a[i] = Complex(re[i], im[i]);
}

// Generate Hanning window
inline std::vector<double> makeWindow(size_t size) {
    std::vector<double> w(size);
    if (size == 0) return w;
    
    double phaseStep = 2.0 * PI / (double)(size - 1); // Precompute constant
    for (size_t i = 0; i < size; i++) {
        w[i] = 0.5 * (1.0 - std::cos(phaseStep * i));
    }
    return w;
}

// --- CHANNELIZER (Universal DDC) ---
// Extracts a narrow channel from a wide bandwidth
class Channelizer {
    std::complex<double> ncoPhase = {1.0, 0.0};
    std::complex<double> ncoStep = {1.0, 0.0};
    std::complex<double> decimSum = {0.0, 0.0};
    int decimCount = 0;
    int decimFactor = 1;
    int normCounter = 0;

public:
    void configure(double inputRate, double targetRate) {
        decimFactor = (int)(inputRate / targetRate);
        if (decimFactor < 1) decimFactor = 1;
        decimSum = {0,0};
        decimCount = 0;
        normCounter = 0;
    }

    void setCenter(double offsetHz, double sampleRate) {
        double angle = -2.0 * PI * (offsetHz / sampleRate);
        ncoStep = std::polar(1.0, angle);
    }

    // Returns true if a new output sample is available
    inline bool process(const std::complex<double>& in, std::complex<float>& out) {
        // 1. Mixer
        std::complex<double> mixed = in * ncoPhase;
        ncoPhase *= ncoStep;
        
        // Fast, low-cost NCO normalization to prevent floating-point drift.
        // Performing this periodically (e.g., every 256 samples) drastically improves performance.
        if (++normCounter >= 256) {
            // Use Taylor expansion for fast normalization (1.5 - 0.5 * |z|^2)
            // Avoids highly expensive std::abs() which performs a square root under the hood.
            double mag2 = std::norm(ncoPhase); 
            ncoPhase *= (1.5 - 0.5 * mag2);
            normCounter = 0;
        }
        
        // 2. Decimator
        decimSum += mixed;
        decimCount++;

        if (decimCount >= decimFactor) {
            // Multiplying by the reciprocal (1.0 / decimFactor) is faster than division,
            // though the compiler usually optimizes this automatically for simple types.
            float invDecim = 1.0f / decimFactor;
            out = std::complex<float>((float)decimSum.real() * invDecim, (float)decimSum.imag() * invDecim);
            decimSum = {0,0};
            decimCount = 0;
            return true;
        }
        return false;
    }
};

class DecimatingFIR {
    std::vector<float> taps;
    std::vector<std::complex<float>> buffer;   // every sample twice, so the history is always in one piece
    size_t bufIdx = 0;

public:
    void configure(float cutoffHz, float sampleRate, int numTaps = 101) {
        if (sampleRate <= 0) return;
        if (numTaps % 2 == 0) numTaps++; // The filter length must be odd
        taps.resize(numTaps);
        buffer.assign((size_t)numTaps * 2, {0,0});
        bufIdx = 0;

        float fc = cutoffHz / sampleRate;
        float sum = 0.0f;

        // Blackman window + ideal sinc filter
        for (int i = 0; i < numTaps; i++) {
            if (i == numTaps / 2) {
                taps[i] = 2.0f * (float)PI * fc;
            } else {
                float n = (float)(i - numTaps / 2);
                taps[i] = std::sin(2.0f * (float)PI * fc * n) / n;
            }
            taps[i] *= 0.42f - 0.5f * std::cos(2.0f * (float)PI * i / (numTaps - 1)) + 0.08f * std::cos(4.0f * (float)PI * i / (numTaps - 1));
            sum += taps[i];
        }
        for (int i = 0; i < numTaps; i++) taps[i] /= sum; // Normalise
    }

    inline void push(Complex in) {
        const size_t n = taps.size();
        if (n == 0) return;
        buffer[bufIdx] = buffer[bufIdx + n] = std::complex<float>((float)in.real(), (float)in.imag());
        if (++bufIdx == n) bufIdx = 0;
    }

    // (the taps are symmetric: oldest to newest is the same as newest to oldest)
    inline Complex compute() {
        if (taps.empty()) return {0,0};
        const std::complex<float> y = fastdsp::dot(&buffer[bufIdx], taps.data(), taps.size());
        return Complex(y.real(), y.imag());
    }

    void reset() {
        std::fill(buffer.begin(), buffer.end(), std::complex<float>(0,0));
        bufIdx = 0;
    }
};