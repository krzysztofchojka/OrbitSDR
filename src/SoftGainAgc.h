#pragma once
// =====================================================================
//  AGC in software for radios without one of their own, set by one total
//  gain in dB (LibMiriSource, HackRfSource). It looks at ~50 ms windows of
//  samples and keeps their level around a target: low enough for a new
//  strong signal, well above the converter's quantisation noise.
// =====================================================================

#include <atomic>
#include <algorithm>
#include <cmath>
#include <cstddef>

class SoftGainAgc {
public:
    const int maxDb, startDb;                    // the gain goes from 0 to maxDb
    std::atomic<int> gainDb;                     // the gain it wants
    std::atomic<bool> burstMode {false};         // see RtlSoftAgc: judge the noise floor, not the packets
    std::atomic<float> overload {0.0f};          // smoothed fraction of clipped samples

    explicit SoftGainAgc(int maxGain = 100, int startGain = 50, float targetDbfs = -28.0f)
        : maxDb(maxGain), startDb(startGain), gainDb(startGain), target(targetDbfs) {}

    void reset() { n = clipped = 0; sum = 0.0; holdoff = 2; winCount = 0; overload = 0.0f; }

    // Another converter: its target level and where its samples clip (not while analyse() runs)
    void setScale(float targetDbfs, float clipLevel) { target = targetDbfs; clip = clipLevel; }

    // interleaved I/Q, full scale 1.0
    void analyse(const float* iq, size_t values, double rate, bool enabled) {
        constexpr size_t PART = 4096;
        for (size_t a = 0; a < values; a += PART) {
            const float* p = iq + a;
            const size_t m = std::min(PART, values - a);
            float s[8] = {};
            int c = 0;
            size_t i = 0;
            for (; i + 8 <= m; i += 8) for (size_t j = 0; j < 8; j++) s[j] += p[i + j] * p[i + j];
            for (; i < m; i++) s[0] += p[i] * p[i];
            const float lim = clip;
            for (size_t k = 0; k < m; k++) c += (p[k] >= lim) | (p[k] <= -lim);
            for (float v : s) sum += v;
            clipped += (size_t)c;
        }
        n += values;
        if ((double)n < rate * 2.0 * 0.05) return;
        const float clipFrac = (float)((double)clipped / (double)n);
        const float rmsDb = (float)(10.0 * std::log10(sum / (double)n * 2.0 + 1e-12));   // a full scale carrier = 0 dBFS
        n = clipped = 0; sum = 0.0;
        overload = 0.7f * overload.load() + 0.3f * clipFrac;
        if (!enabled) { winCount = 0; return; }
        if (holdoff > 0) { holdoff--; return; }

        float level = rmsDb, clipNow = clipFrac;
        if (burstMode) {   // the quietest window of a second
            if (winCount == 0 || rmsDb < winRms) { winRms = rmsDb; winClip = clipFrac; }
            if (++winCount < BURST_WINDOWS) return;
            level = winRms; clipNow = winClip;
        }
        winCount = 0;

        int step = 0;
        const float err = level - target;
        if (clipNow > 0.0001f) step = -std::max(clipNow > 0.01f ? 12 : 6, (int)std::min(err, 20.0f));
        else if (err > DEADBAND_DB) step = -(int)std::min(err, 12.0f);
        else if (err < -DEADBAND_DB) step = (int)std::min(-err * 0.5f, 6.0f);
        const int next = std::clamp(gainDb.load() + step, 0, maxDb);
        if (next == gainDb) return;
        gainDb = next;
        holdoff = 3;   // the control thread's delay, and samples still on their way
    }

private:
    static constexpr float DEADBAND_DB = 6.0f;
    static constexpr int BURST_WINDOWS = 20;
    float target;
    float clip = 0.985f;   // 8-bit samples end at 127/128
    size_t n = 0, clipped = 0;
    double sum = 0.0;
    int holdoff = 2, winCount = 0;
    float winRms = 0.0f, winClip = 0.0f;
};
