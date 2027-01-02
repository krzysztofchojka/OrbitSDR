#pragma once
#include <vector>
#include <complex>
#include "DSP.h"
#include "Globals.h"
#include "Utils.h"
#include "modules/Core/FastStage.h"

class InspectorDSP {
    faststage::MixerF mixer;
    std::vector<float> mixR, mixI;
    std::vector<Complex> buffer;
    std::vector<double> windowFunc;
    float sumR = 0.0f, sumI = 0.0f;
    int decimCount = 0, lastDecim = 0;
    // The screen shows one row per frame at most, so a new spectrum is worth computing 60 times a
    // second. (It was computed for every 512 channel samples: 20 000 times a second on a channel
    // as wide as a 10 MS/s band, which took a whole core and made the audio stutter.)
    size_t skip = 0;              // input samples left out until the next spectrum
    static constexpr double ROWS_PER_SEC = 60.0;
    const int INSPECTOR_FFT_SIZE = 512;

public:
    InspectorDSP() {
        windowFunc = makeWindow(INSPECTOR_FFT_SIZE);
        buffer.reserve(INSPECTOR_FFT_SIZE);
    }

    void process(const std::vector<Complex>& rawIQ, double sampleRate, double targetFreqOffset, double bandwidth, SharedData& shared) {
        if (bandwidth < 100.0) bandwidth = 100.0;
        double targetRate = bandwidth * 1.2;
        int decimation = (int)(sampleRate / targetRate);
        if (decimation < 1) decimation = 1;

        // 2. Configure NCO (Mixer) to shift frequency to 0 Hz
        // For SSB (USB/LSB) add a bandwidth offset to compensate for the sideband shift.
        double ssbTuneOffset = targetFreqOffset;
        if (shared.mode == Mode::USB) ssbTuneOffset += shared.bandwidth / 2.0;
        else if (shared.mode == Mode::LSB) ssbTuneOffset -= shared.bandwidth / 2.0;

        mixer.configure(sampleRate, ssbTuneOffset);
        if (decimation != lastDecim) { lastDecim = decimation; buffer.clear(); sumR = sumI = 0.0f; decimCount = 0; }

        const size_t perRow = (size_t)(sampleRate / ROWS_PER_SEC);
        const size_t used = (size_t)INSPECTOR_FFT_SIZE * decimation;   // input samples of one spectrum
        size_t i = 0;
        const size_t n = rawIQ.size();
        while (i < n) {
            if (skip > 0) { const size_t k = std::min(skip, n - i); skip -= k; i += k; continue; }
            // at most up to the end of this spectrum
            const size_t left = used - (buffer.size() * (size_t)decimation + (size_t)decimCount);
            const size_t m = std::min(left, n - i);
            mixR.resize(m); mixI.resize(m);
            mixer.process(rawIQ.data() + i, m, mixR.data(), mixI.data());
            i += m;
            for (size_t k = 0; k < m;) {
                const size_t c = std::min((size_t)(decimation - decimCount), m - k);
                sumR += fastdsp::sum(mixR.data() + k, c);
                sumI += fastdsp::sum(mixI.data() + k, c);
                k += c;
                decimCount += (int)c;
                if (decimCount < decimation) break;
                buffer.emplace_back(sumR / (double)decimation, sumI / (double)decimation);
                sumR = sumI = 0.0f; decimCount = 0;
            }
            if (buffer.size() >= (size_t)INSPECTOR_FFT_SIZE) {
                performFFT(shared);
                buffer.clear();
                if (perRow > used) skip = perRow - used;
            }
        }
    }

private:
    void performFFT(SharedData& shared) {
        std::vector<Complex> fftData = buffer;
        for(size_t i=0; i<INSPECTOR_FFT_SIZE; i++) fftData[i] *= windowFunc[i];
        fft(fftData);

        std::vector<double> spectrum(INSPECTOR_FFT_SIZE);
        for(size_t i=0; i<INSPECTOR_FFT_SIZE; i++) {
            int shiftIdx = (i + INSPECTOR_FFT_SIZE/2) % INSPECTOR_FFT_SIZE;
            double mag = std::abs(fftData[shiftIdx]) / INSPECTOR_FFT_SIZE;
            spectrum[i] = 20.0 * std::log10(mag + 1e-12);
        }

        int width = 280; std::vector<uint8_t> row(width * 4);
        float minDb, maxDb; int theme;
        {
            std::lock_guard<std::mutex> l(shared.mtx);
            minDb = shared.minDb; maxDb = shared.maxDb; theme = shared.waterfallTheme;
        }

        for(int x=0; x<width; x++) {
            int fftIdx = (x * INSPECTOR_FFT_SIZE) / width;
            if (fftIdx >= INSPECTOR_FFT_SIZE) fftIdx = INSPECTOR_FFT_SIZE - 1;
            float val = spectrum[fftIdx];
            float norm = (val - minDb) / (maxDb - minDb);
            sf::Color c = getHeatmap(norm, theme);
            row[x*4+0] = c.r; row[x*4+1] = c.g; row[x*4+2] = c.b; row[x*4+3] = 255;
        }

        {
            std::lock_guard<std::mutex> l(shared.mtx);
            shared.inspectorSpectrum = spectrum;
            shared.inspectorWaterfallRow = row;
            shared.newInspectorData = true;
        }
    }
};