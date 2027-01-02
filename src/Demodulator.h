#pragma once

#include "DSP.h"
#include "FastDsp.h"
#include "modules/Core/FastStage.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <complex>
#include <memory>
#include "modules/Digital/DigitalVoice.h"

// New modes go at the end: the saved "mode_index" and the bookmarks of older versions stay valid.
// DIGITAL: digital voice with automatic detection (DMR, dPMR, D-STAR, YSF, NXDN).
enum class Mode { AM, NFM, WFM, LSB, USB, RAW, OFF, CW, DIGITAL, DMR, DPMR, DSTAR, YSF, NXDN };
inline constexpr int MODE_LAST = (int)Mode::NXDN;

inline bool isDigitalMode(Mode m) { return (int)m >= (int)Mode::DIGITAL && (int)m <= (int)Mode::NXDN; }

inline dv::Want digitalWant(Mode m) {
    switch (m) {
    case Mode::DMR: return dv::Want::DMR;
    case Mode::DPMR: return dv::Want::DPMR;
    case Mode::DSTAR: return dv::Want::DSTAR;
    case Mode::YSF: return dv::Want::YSF;
    case Mode::NXDN: return dv::Want::NXDN;
    default: return dv::Want::Auto;
    }
}

inline const char* modeName(Mode m) {
    switch (m) {
    case Mode::AM: return "AM";
    case Mode::NFM: return "NFM";
    case Mode::WFM: return "WFM";
    case Mode::LSB: return "LSB";
    case Mode::USB: return "USB";
    case Mode::RAW: return "RAW";
    case Mode::OFF: return "OFF";
    case Mode::CW: return "CW";
    case Mode::DIGITAL: return "DIGITAL";
    case Mode::DMR: return "DMR";
    case Mode::DPMR: return "dPMR";
    case Mode::DSTAR: return "D-STAR";
    case Mode::YSF: return "YSF";
    case Mode::NXDN: return "NXDN";
    }
    return "?";
}

// FM discriminator (radians per sample at 48 kHz) -> the 16 bit scale the digital voice
// decoder expects: 5 units per Hz of deviation (DMR's outer symbols at +-1944 Hz ~ +-9700)
inline short discToShort(double phaseDelta) {
    const double v = phaseDelta * (48000.0 / (2.0 * 3.14159265358979323846)) * 5.0;
    return (short)std::clamp(v, -32767.0, 32767.0);
}

// CW: a carrier on the tuned frequency is heard as this tone
inline constexpr double CW_PITCH_HZ = 700.0;

struct Biquad {
    float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    float a1 = 0.0f, a2 = 0.0f;
    float z1 = 0.0f, z2 = 0.0f;

    void configureNotch(float freq, float sampleRate, float q = 2.0f) {
        if (sampleRate <= 0.0f) return;
        float w0 = 2.0f * (float)PI * freq / sampleRate;
        float alpha = std::sin(w0) / (2.0f * q);
        float cs = std::cos(w0);
        float norm = 1.0f / (1.0f + alpha);
        b0 = 1.0f * norm; b1 = -2.0f * cs * norm; b2 = 1.0f * norm;
        a1 = -2.0f * cs * norm; a2 = (1.0f - alpha) * norm;
        reset();
    }

    void configureLowPass(float freq, float sampleRate, float q = 0.707f) {
        if (sampleRate <= 0.0f) return;
        float w0 = 2.0f * (float)PI * freq / sampleRate;
        float alpha = std::sin(w0) / (2.0f * q);
        float cs = std::cos(w0);
        float norm = 1.0f / (1.0f + alpha);
        b0 = ((1.0f - cs) / 2.0f) * norm; b1 = (1.0f - cs) * norm; b2 = ((1.0f - cs) / 2.0f) * norm;
        a1 = -2.0f * cs * norm; a2 = (1.0f - alpha) * norm;
        reset();
    }

    inline float process(float in) {
        float out = in * b0 + z1;
        z1 = in * b1 + z2 - out * a1;
        z2 = in * b2 - out * a2;
        return out;
    }

    void reset() { z1 = 0.0f; z2 = 0.0f; }
};

class Demodulator {
public:
    double sampleRateIn;
    double sampleRateOut;
    double lastSampleRateCheck = 0;
    double lastBandwidth = 0;
    Mode lastMode = Mode::OFF;

    DecimatingFIR channelFir;

    // NCO state for the Weaver method
    Complex ssbNcoPhase = Complex(1.0, 0.0);
    Complex ssbNcoStep = Complex(1.0, 0.0);
    Complex ssbRestorePhase = Complex(1.0, 0.0);
    Complex ssbRestoreStep = Complex(1.0, 0.0);
    int audioNcoNormCounter = 0;

    float audioLpfState = 0.0f;
    float dcBlock = 0.0f;   // AM carrier level (per instance: decoders run their own demodulators)
    float dataDc = 0.0f;    // wide NFM data DC
    float deemphStateL = 0.0f;
    float deemphStateR = 0.0f;
    float wfmDcState = 0.0f;
    Complex iqLpfState = Complex(0.0, 0.0);
    Complex lastSample = Complex(1.0, 0.0);

    double pllPhase = 0.0;
    double pllFreq = 19000.0 * 2.0 * PI;
    double pllAlpha = 0.01;
    double pllBeta = 0.0001;
    float wfmPilotLevel = 0.0f;

    // WFM is demodulated at wfmRate (0.8 to 1.6 MS/s), not at the radio's rate: the tuned
    // band is first shifted to 0 Hz and decimated by halfband filters, then filtered to the
    // bandwidth. Not lower: the last halfband filter would cut into the 260 kHz of a stereo
    // station (measured: 33 dB stereo separation at 0.8 MS/s and more, 28 dB at 0.5, 15 dB at 0.3).
    // The multiplex behind the discriminator is only 60 kHz wide (stereo and RDS): it is
    // decimated once more to mpxRate (200 to 400 kS/s), where the pilot PLL, the stereo decoder,
    // the audio filters and the RDS decoder run.
    double wfmRate = 0.0;
    double mpxRate = 0.0;
    int wfmFactor = 1;
    faststage::Stage wfmStage;
    fastdsp::BlockFir wfmChannel;
    bool wfmChannelOn = false;
    fastdsp::DecimatorReal mpxDecim;
    fastdsp::ResamplerStereo audioOutRs;
    float discR = 1.0f, discI = 0.0f;                 // the discriminator's last sample
    std::vector<float> chR, chI, disc, mpx, audL, audR;

    faststage::MixerF nbMixer;                        // narrow modes: the tuned frequency to 0 Hz
    std::vector<float> nbR, nbI;

    static double wfmRateFor(double srIn) {
        int f = 1;
        while (srIn / (f * 2) >= 800000.0) f *= 2;
        return srIn / f;
    }

    Complex nbSum = Complex(0,0);
    int nbCount = 0;
    double nbResampleAcc = 0.0;

    float agcPeak = 0.0f;
    float agcGain = 1.0f;
    static constexpr float AGC_TARGET = 0.6f;

    Biquad notchL, notchR, cutoffL, cutoffR, audioCutoff;
    // CW: narrow channel filter (6th order, on I and Q) and the beat oscillator
    Biquad cwI[3], cwQ[3];
    Complex cwBfoPhase = Complex(1.0, 0.0);
    Complex cwBfoStep = Complex(1.0, 0.0);
    bool filtersConfigured = false;

    // Optional copy of the WFM multiplex signal (at mpxRate) for the RDS decoder.
    // Filled by process() while mpxTapEnabled is set and the mode is WFM.
    bool mpxTapEnabled = false;
    std::vector<float> mpxTap;

    // Digital voice modes: the decoder (shared with the UI, which reads its status), the input
    // is audio instead of I/Q (the discriminator audio of a receiver or a recording), and a copy
    // of the discriminator for the other decoders (they get it instead of the speech)
    std::shared_ptr<dv::Core> digital;
    bool digitalFromAudio = false;
    std::vector<short> discBuf;
    std::vector<float> digVoice;
    std::vector<float> discTap;

    void clear() {
        audioLpfState = 0.0f;
        deemphStateL = 0.0f; deemphStateR = 0.0f;
        wfmDcState = 0.0f;
        iqLpfState = Complex(0.0, 0.0);
        lastSample = Complex(1.0, 0.0);
        nbSum = Complex(0,0); nbCount = 0; nbResampleAcc = 0.0;
        agcPeak = 0.0f; agcGain = 1.0f;
        pllPhase = 0.0; wfmPilotLevel = 0.0f;
        discR = 1.0f; discI = 0.0f;
        wfmStage.reset();
        wfmChannel.reset();
        mpxDecim.reset();
        audioOutRs.reset();

        if (mpxRate > 0) pllFreq = (19000.0 / mpxRate) * 2.0 * PI;

        notchL.reset(); notchR.reset(); cutoffL.reset(); cutoffR.reset(); audioCutoff.reset();
        for (int i = 0; i < 3; i++) { cwI[i].reset(); cwQ[i].reset(); }
        cwBfoPhase = Complex(1.0, 0.0);
        channelFir.reset();
        ssbNcoPhase = Complex(1.0, 0.0);
        ssbRestorePhase = Complex(1.0, 0.0);
        filtersConfigured = false;
    }

    Demodulator(double srIn, double srOut) : sampleRateIn(srIn), sampleRateOut(srOut) {
        updatePLLParams();
    }

    // The stereo pilot PLL runs at mpxRate
    void updatePLLParams() {
        if (sampleRateIn > 0 && wfmRateFor(sampleRateIn) != wfmRate) {
            wfmRate = wfmRateFor(sampleRateIn);
            wfmFactor = (int)std::lround(sampleRateIn / wfmRate);
            int d = 1;
            while (wfmRate / (d * 2) >= 200000.0) d *= 2;
            mpxRate = wfmRate / d;
            // passes the 60 kHz of the multiplex; what would fold into them is filtered out
            const int taps = (int)std::ceil(5.5 * wfmRate / std::max(1.0, mpxRate - 120000.0)) | 1;
            mpxDecim.set(d, d > 1 ? fastdsp::lowpass(0.5 * mpxRate / wfmRate, taps) : std::vector<float>());
            if (mpxRate > sampleRateOut) audioOutRs.set(mpxRate, sampleRateOut, 19500.0, (int)std::ceil(5.5 * mpxRate / 13000.0));
            filtersConfigured = false;
        }
        if (mpxRate > 0) {
            pllFreq = (19000.0 / mpxRate) * 2.0 * PI;
            // the loop was tuned at 2 MS/s: the same bandwidth in Hz at any rate
            double scale = 2000000.0 / mpxRate;
            pllAlpha = 0.01 * scale;
            pllBeta = 0.0001 * scale * scale;
            if (pllAlpha < 0.00001) pllAlpha = 0.00001;
            if (pllBeta < 0.0000001) pllBeta = 0.0000001;
        }
    }

    // WFM: the band to 0 Hz, down to wfmRate, the channel filter and the discriminator, then the
    // multiplex down to mpxRate for the stereo decoder, de-emphasis and RDS.
    // The multiplex is scaled as it was at 2 MS/s (radians per sample at 2 MS/s), so the pilot
    // PLL, the stereo blend and the audio level don't depend on the radio's sample rate.
    void processWfm(const std::vector<Complex>& rawIQ, double freqOffset, bool stereoEnabled, bool tapMpx,
                    std::vector<float>& audioOut) {
        wfmStage.configureFactor(sampleRateIn, freqOffset, wfmFactor);
        wfmStage.process(rawIQ.data(), rawIQ.size());
        const size_t m = wfmStage.outN();
        if (m == 0) return;
        const float* re = wfmStage.outR();
        const float* im = wfmStage.outI();
        if (wfmChannelOn) {
            wfmChannel.process(re, im, m, chR, chI);
            re = chR.data(); im = chI.data();
        }
        disc.resize(m);
        fastdsp::discriminate(re, im, m, discR, discI, disc.data());

        const size_t d = (size_t)mpxDecim.factor(), first = mpxDecim.factor() > 1 ? mpxDecim.nextPhase() : 0;
        mpxDecim.process(disc.data(), m, mpx);
        const size_t cnt = mpx.size();
        if (tapMpx) {   // the RDS decoder takes radians per sample at its own rate
            mpxTap.resize(cnt);
            for (size_t i = 0; i < cnt; i++) mpxTap[i] = mpx[i] * (float)d;
        }

        const float toRef = (float)(wfmRate / 2000000.0);                 // radians per sample -> as at 2 MS/s
        const float wfmGain = (float)(0.7 * 2000000.0 / (2.0 * PI * 75000.0));   // 75 kHz deviation
        const float deemphAlpha = 1.0f - std::exp(-1.0f / (float)(mpxRate * 50e-6));   // 50 us
        const double targetPll = (19000.0 / mpxRate) * 2.0 * PI;
        if (!stereoEnabled) { pllFreq = targetPll; pllPhase = 0.0; }
        const double pllLimit = (1000.0 / mpxRate) * 2.0 * PI;
        const double pllMin = targetPll - pllLimit, pllMax = targetPll + pllLimit;
        const float pilotAvg = std::min(1.0f, 0.001f * (float)d);         // 1000 samples at wfmRate

        // MUTE very weak FM signals - removes quiet crackle from noise
        for (size_t i = 0; i < cnt; i++) {
            const size_t k = first + i * d;
            const float p = re[k] * re[k] + im[k] * im[k];
            mpx[i] *= p < 0.005f * 0.005f ? toRef * std::sqrt(p) / 0.005f : toRef;
        }

        audL.resize(cnt); audR.resize(cnt);
        for (size_t i = 0; i < cnt; i++) {
            const float mpxSignal = mpx[i];
            float left = mpxSignal, right = mpxSignal;

            if (stereoEnabled) {
                float pilotRef, pilotCos;
                fastdsp::sincosf_(pllPhase, pilotRef, pilotCos);
                const float carrier38k = -2.0f * pilotRef * pilotCos;     // -sin(2 pllPhase)
                const float pilotI = mpxSignal * pilotRef;
                const float pilotQ = mpxSignal * pilotCos;                // Used to estimate the lock

                pllFreq += pllBeta * pilotI;
                if (pllFreq < pllMin) pllFreq = pllMin;
                if (pllFreq > pllMax) pllFreq = pllMax;

                pllPhase += pllFreq + pllAlpha * pilotI;
                if (pllPhase > 2.0 * PI) pllPhase -= 2.0 * PI;
                else if (pllPhase < 0.0) pllPhase += 2.0 * PI;

                // Stereo signal quality estimate - stereo blend
                wfmPilotLevel += pilotAvg * (std::fabs(pilotQ) - wfmPilotLevel);

                if (wfmPilotLevel > 0.003f) {
                    const float blend = std::clamp((wfmPilotLevel - 0.003f) * 100.0f, 0.0f, 1.0f);
                    // the PLL locks 90 degrees after the pilot (sin(pllPhase) = cos(pilot)), so
                    // sin(2 pllPhase) is the 38 kHz subcarrier inverted: without the minus L and R swap
                    const float l_minus_r = mpxSignal * carrier38k * 2.0f * blend;
                    left = mpxSignal + l_minus_r;
                    right = mpxSignal - l_minus_r;
                }
            }

            if (filtersConfigured) {
                left = cutoffL.process(notchL.process(left));
                right = cutoffR.process(notchR.process(right));
            }

            deemphStateL += deemphAlpha * (left - deemphStateL);
            deemphStateR += deemphAlpha * (right - deemphStateR);
            audL[i] = deemphStateL;
            audR[i] = deemphStateR;
        }

        auto emit = [&](float l, float r) {
            float finalL = l * wfmGain, finalR = r * wfmGain;
            wfmDcState = 0.995f * wfmDcState + 0.005f * ((finalL + finalR) * 0.5f);
            finalL = std::tanh(finalL - wfmDcState);
            finalR = std::tanh(finalR - wfmDcState);
            audioOut.push_back(finalL); audioOut.push_back(finalR);
        };
        if (mpxRate > sampleRateOut) audioOutRs.process(audL.data(), audR.data(), cnt, emit);
        else for (size_t i = 0; i < cnt; i++) emit(audL[i], audR[i]);
    }

    std::vector<float> process(const std::vector<Complex>& rawIQ, double freqOffset, double bandwidthHz, Mode mode, bool stereoEnabled) {
        std::vector<float> audioOut;
        mpxTap.clear();
        discBuf.clear();
        discTap.clear();
        if (rawIQ.empty()) return audioOut;
        const bool dig = isDigitalMode(mode) && digital;
        const bool tapMpx = mpxTapEnabled && mode == Mode::WFM;

        if (sampleRateIn != lastSampleRateCheck || bandwidthHz != lastBandwidth || mode != lastMode) {
            updatePLLParams();
            lastSampleRateCheck = sampleRateIn; lastBandwidth = bandwidthHz; lastMode = mode;
            filtersConfigured = false;
        }

        size_t estimatedOut = (size_t)(rawIQ.size() * sampleRateOut / sampleRateIn) * 2 + 20;
        audioOut.reserve(estimatedOut);

        double resampleRatio = sampleRateIn / sampleRateOut;
        if (resampleRatio < 1.0) resampleRatio = 1.0;

        float audioAlpha = 0.0f;
        if (sampleRateOut > 0) {
            audioAlpha = 2.0f * (float)PI * 4000.0f / (float)sampleRateOut;
            if (audioAlpha > 1.0f) audioAlpha = 1.0f;
        }

        if (!filtersConfigured) {
            if (sampleRateIn > 0) {
                notchL.configureNotch(19000.0f, (float)mpxRate, 1.5f);
                notchR.configureNotch(19000.0f, (float)mpxRate, 1.5f);
                cutoffL.configureLowPass(15500.0f, (float)mpxRate, 0.707f);
                cutoffR.configureLowPass(15500.0f, (float)mpxRate, 0.707f);
                // WFM channel: only when the bandwidth is narrower than the decimated band
                wfmChannelOn = bandwidthHz > 0.0 && bandwidthHz < wfmRate * 0.8;
                if (wfmChannelOn) wfmChannel.set(fastdsp::lowpass(bandwidthHz / 2.0 / wfmRate, 47));

                // Parameters for narrow modes
                float firCutoff = bandwidthHz / 2.0f;
                if (firCutoff < 100.0f) firCutoff = 100.0f;
                channelFir.configure(firCutoff, (float)sampleRateOut, 101); // Runs on the decimated signal!
                audioCutoff.configureLowPass(2700.0f, (float)sampleRateOut);

                if (mode == Mode::CW) {
                    // Butterworth 6th order low-pass at half the bandwidth (the FIR alone is too wide)
                    static const float q[3] = {0.5176f, 0.7071f, 1.9319f};
                    const float fc = std::max(25.0f, (float)bandwidthHz / 2.0f);
                    for (int i = 0; i < 3; i++) { cwI[i].configureLowPass(fc, (float)sampleRateOut, q[i]); cwQ[i].configureLowPass(fc, (float)sampleRateOut, q[i]); }
                    cwBfoStep = std::polar(1.0, 2.0 * PI * CW_PITCH_HZ / sampleRateOut);
                }
                if (mode == Mode::USB) {
                    ssbNcoStep = std::polar(1.0, -2.0 * PI * (bandwidthHz / 2.0) / sampleRateOut);
                    ssbRestoreStep = std::polar(1.0, 2.0 * PI * (bandwidthHz / 2.0) / sampleRateOut);
                } else if (mode == Mode::LSB) {
                    ssbNcoStep = std::polar(1.0, 2.0 * PI * (bandwidthHz / 2.0) / sampleRateOut);
                    ssbRestoreStep = std::polar(1.0, -2.0 * PI * (bandwidthHz / 2.0) / sampleRateOut);
                }
                filtersConfigured = true;
            }
        }

        if (mode == Mode::WFM) { processWfm(rawIQ, freqOffset, stereoEnabled, tapMpx, audioOut); return audioOut; }

        // --- NARROWBAND PATH (AM/NFM/SSB) ---
        const size_t total = rawIQ.size();
        nbR.resize(total); nbI.resize(total);
        nbMixer.configure(sampleRateIn, freqOffset);
        nbMixer.process(rawIQ.data(), total, nbR.data(), nbI.data());
        for (size_t i = 0; i < total;) {
            {
                // 1. Anti-alias filtering (boxcar) and reduction to 48 kHz: the samples up to the
                // next output at once
                const size_t need = (size_t)std::max(1.0, std::ceil(resampleRatio - nbResampleAcc - 1e-9));
                const size_t take = std::min(need, total - i);
                nbSum += Complex(fastdsp::sum(nbR.data() + i, take), fastdsp::sum(nbI.data() + i, take));
                nbCount += (int)take;
                nbResampleAcc += (double)take;
                i += take;

                if (nbResampleAcc >= resampleRatio - 1e-9) {
                    Complex decimated = nbSum / (double)nbCount;
                    nbSum = Complex(0, 0);
                    nbCount = 0;
                    nbResampleAcc -= resampleRatio;

                    if (mode == Mode::OFF) {
                        audioOut.push_back(0.0f); audioOut.push_back(0.0f);
                        continue;
                    }

                    if (dig) {
                        // channel filter, then the discriminator for the digital voice decoder
                        channelFir.push(decimated);
                        const Complex f = channelFir.compute();
                        short v;
                        if (digitalFromAudio) v = (short)std::clamp(f.real() * 32768.0, -32767.0, 32767.0);
                        else {
                            const Complex pd = f * std::conj(lastSample);
                            lastSample = f;
                            v = discToShort(std::arg(pd));
                        }
                        discBuf.push_back(v);
                        discTap.push_back(v / 32768.0f);
                        continue;
                    }

                    Complex filtered = {0,0};

                    if (mode == Mode::LSB || mode == Mode::USB) {
                        // Weaver: shift the band to 0 Hz
                        decimated *= ssbNcoPhase;
                        ssbNcoPhase *= ssbNcoStep;

                        channelFir.push(decimated);
                        filtered = channelFir.compute();

                        // Weaver: shift back
                        filtered *= ssbRestorePhase;
                        ssbRestorePhase *= ssbRestoreStep;

                        if (++audioNcoNormCounter >= 256) {
                            ssbNcoPhase /= std::abs(ssbNcoPhase);
                            ssbRestorePhase /= std::abs(ssbRestorePhase);
                            audioNcoNormCounter = 0;
                        }
                    } else if (mode == Mode::CW) {
                        // the carrier sits at 0 Hz: narrow filter, then shift it up to the pitch
                        channelFir.push(decimated);
                        filtered = channelFir.compute();
                        float fi = (float)filtered.real(), fq = (float)filtered.imag();
                        for (int k = 0; k < 3; k++) { fi = cwI[k].process(fi); fq = cwQ[k].process(fq); }
                        filtered = Complex(fi, fq) * cwBfoPhase;
                        cwBfoPhase *= cwBfoStep;
                        if (++audioNcoNormCounter >= 256) { cwBfoPhase /= std::abs(cwBfoPhase); audioNcoNormCounter = 0; }
                    } else {
                        // AM and NFM just pass through the FIR
                        channelFir.push(decimated);
                        filtered = channelFir.compute();
                    }

                    float rawAudio = 0.0f;

                    if (mode == Mode::AM) {
                        float mag = std::abs(filtered);
                        dcBlock = 0.995f * dcBlock + 0.005f * mag;
                        rawAudio = (mag - dcBlock) * 6.0f;
                        if (std::isnan(audioLpfState)) audioLpfState = 0.0f;
                        audioLpfState += audioAlpha * (rawAudio - audioLpfState);
                    } 
                    else if (mode == Mode::NFM) {
                        Complex phaseDiff = filtered * std::conj(lastSample);
                        lastSample = filtered;
                        float phaseDelta = std::arg(phaseDiff);

                        if (bandwidthHz > 14000.0) { 
                            float normalized = phaseDelta / (float)PI;
                            normalized *= 5.0f;
                            dataDc = 0.99f * dataDc + 0.01f * normalized;
                            rawAudio = std::clamp(normalized - dataDc, -1.0f, 1.0f);
                            audioLpfState = rawAudio;
                        } else {
                            rawAudio = phaseDelta * 0.05f;
                            if (std::isnan(audioLpfState)) audioLpfState = 0.0f;
                            audioLpfState += audioAlpha * (rawAudio - audioLpfState);
                        }
                    } 
                    else if (mode == Mode::LSB || mode == Mode::USB || mode == Mode::RAW || mode == Mode::CW) {
                        rawAudio = filtered.real();
                        if (mode != Mode::RAW) {
                            rawAudio *= 2.0f; 
                            rawAudio = audioCutoff.process(rawAudio);
                            audioLpfState += audioAlpha * (rawAudio - audioLpfState);
                        }
                    }

                    float finalAudio;
                    if (mode == Mode::NFM && bandwidthHz > 14000.0) {
                        finalAudio = audioLpfState;
                    } else if (mode == Mode::RAW) {
                        finalAudio = rawAudio;
                    } else {
                        // AGC
                        float absAudio = std::abs(audioLpfState);
                        if (absAudio > agcPeak) agcPeak = absAudio; else agcPeak *= 0.9995f;
                        if (agcPeak < 0.02f) agcPeak = 0.02f;

                        float targetGain = AGC_TARGET / agcPeak;
                        if (targetGain > 50.0f) targetGain = 50.0f;
                        agcGain += (targetGain - agcGain) * 0.01f;

                        finalAudio = std::tanh(audioLpfState * agcGain);
                    }

                    audioOut.push_back(finalAudio);
                    audioOut.push_back(finalAudio);
                }
            }
        }
        if (dig) {
            digVoice.clear();
            digital->setWant(digitalWant(mode));
            digital->process(discBuf.data(), discBuf.size(), &digVoice);
            for (float v : digVoice) { const float o = std::tanh(v * 1.5f); audioOut.push_back(o); audioOut.push_back(o); }
        }
        return audioOut;
    }
};