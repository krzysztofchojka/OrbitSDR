#pragma once

#include <string>
#include <vector>
#include <complex>
#include <thread>
#include <atomic>
#include <fstream>
#include <mutex>
#include <map>
#include <condition_variable>
#include <chrono>
#include <cstring> 
#include <algorithm>
#include <sstream>
#include "RingBuffer.h"
#include "Decimator.h"
#include "modules/Core/FastStage.h"
#include "SoftGainAgc.h"
#include "NativeDialogs.h" 

#include <rtl-sdr.h>

#ifdef ENABLE_SDRPLAY
    #include <sdrplay_api.h>
    #include "SdrplayLoader.h"   // the API library is loaded at run time
#endif

using Complex = std::complex<double>;

// --- SAMPLE RATE LISTS ---
// Rates below the minimum hardware rate are produced in software: the radio runs
// at a base rate and the samples are decimated right after they are received.
inline const uint32_t RTL_DECIM_BASE_RATE = 2048000;
inline const uint32_t RTL_MIN_HW_RATE = 1400000;
inline const std::vector<uint32_t> RTL_SAMPLE_RATES = {
    1400000, 1800000, 2048000, 2400000, 3200000,
    1024000, 512000, 256000, 128000
};
inline const std::vector<std::string> RTL_SAMPLE_RATES_TXT = {
    "1.4 MSps", "1.8 MSps", "2.048 MSps", "2.4 MSps", "3.2 MSps",
    "1.024 MSps (decim)", "512 kSps (decim)", "256 kSps (decim)", "128 kSps (decim)"
};

inline const uint32_t SDRPLAY_DECIM_BASE_RATE = 2000000;
inline const uint32_t SDRPLAY_MIN_HW_RATE = 2000000;
inline const std::vector<uint32_t> SDRPLAY_SAMPLE_RATES = {
    2000000, 4000000, 6000000, 8000000, 10000000,
    1000000, 500000, 250000, 125000
};
inline const std::vector<std::string> SDRPLAY_SAMPLE_RATES_TXT = {
    "2.0 MSps", "4.0 MSps", "6.0 MSps", "8.0 MSps", "10.0 MSps",
    "1.0 MSps (decim)", "500 kSps (decim)", "250 kSps (decim)", "125 kSps (decim)"
};

// The samples wait for the DSP thread as complex<float>: half the memory of Complex, and more
// precise than any of the radios. Two seconds fit, at most 64 MB (a receiver further behind
// than that only gets later and later; the oldest samples go).
using IQRing = RingBuffer<std::complex<float>>;
inline size_t iqRingSize(double sampleRate) { return (size_t)std::clamp(sampleRate * 2.0, 262144.0, 8388608.0); }

struct SDRDeviceItem {
    std::string name;
    std::string id;
};

// What a radio's front end has, for the sources that can tell (LibMiriSDR, HackRF): the UI shows only that
struct RadioFeatures {
    std::vector<std::string> antennas;    // the "antenna" option is the index
    std::vector<int> attenuatorDb;        // the "attenuator" option's values, dB
    bool biasT = false, fmNotch = false, dabNotch = false, directSampling = false, refOut = false, portTie = false;
};

class IQSource {
public:
    virtual ~IQSource() {}
    virtual bool open(std::string id, uint32_t sampleRate = 0) = 0;
    virtual void close() = 0;
    virtual void start() = 0;
    virtual void stop() = 0;
    virtual int read(Complex* buffer, int count) = 0; 
    virtual double getSampleRate() = 0;
    virtual std::vector<std::string> getAvailableSampleRatesText() { return {}; }
    virtual std::vector<uint32_t> getAvailableSampleRatesValues() { return {}; }
    virtual void setCenterFrequency(long long hz) {}
    // The radio frequency of the samples read() returns now: a retune takes effect some
    // time after setCenterFrequency (worker thread, USB / network buffers). 0 = not known.
    // The decoders place their fixed channels with it; it changes only between reads that
    // return samples from before and after the retune.
    virtual long long samplesCenterHz() { return 0; }
    virtual void setGain(int gainDb) {}
    virtual void setHardwareOption(std::string name, int value) {}
    virtual bool getFeatures(RadioFeatures&) { return false; }
    virtual bool getGainStages(int& /*lna*/, int& /*vga*/) { return false; }   // HackRF: its two gains now, dB
    virtual bool isHardware() { return false; }
    // True when the samples are plain (already demodulated) audio, not I/Q:
    // the sound card input and mono WAV files. The I part carries the audio, Q is 0.
    virtual bool isAudio() { return false; }
    virtual bool isSeekable() { return false; } 
    virtual void seek(double percent) {}
    virtual double getProgress() { return 0.0; }
    // Files only: the path and the length of the recording (0 = not a file)
    virtual std::string getFilePath() { return ""; }
    virtual double getDurationSec() { return 0.0; }
    // Radios: samples waiting to be read (-1 = not known)
    virtual long long availableSamples() { return -1; }
    virtual long long droppedSamples() { return 0; }   // samples the radio lost (gaps in its stream), if it can tell

    // Current gain chosen by the software AGC in dB, or a negative value if not available
    virtual float getAutoGainDb() { return -1.0f; }
    // Recent fraction of ADC samples at full scale (0 = no overload)
    virtual float getOverloadFraction() { return 0.0f; }
    // True while the source has lost its device and is trying to reconnect
    virtual bool isReconnecting() { return false; }
    // Software AGC gain steps (for the RDS assisted tuning): the current step (-1 = AGC off),
    // the number of steps, and the highest step the AGC may use (-1 = no limit)
    virtual int getAgcStep() { return -1; }
    virtual int getAgcStepCount() { return 0; }
    virtual void setAgcMaxStep(int /*step*/) {}
    virtual bool isAgcLimited() { return false; }
    // Slow AGC for short bursts on a quiet band (ISM decoder), see RtlSoftAgc
    virtual void setBurstAgc(bool /*on*/) {}

    // --- Loop detection ---
    // Returns true only once, at the moment the file wrapped back to the start
    virtual bool didLoop() { return false; }
};

// --- ROBUST FILE SOURCE (WAV Parser) ---
class FileSource : public IQSource {
    std::ifstream file;
    uint64_t dataStart = 0;     // Where the sample data physically starts
    uint64_t dataLength = 0;    // Data length in bytes (taken from the file size, not the header)
    uint32_t sampleRate = 0;
    uint16_t bitsPerSample = 16;
    uint16_t channels = 2;
    uint64_t currentBytePos = 0; // Current position relative to dataStart
    bool active = false;
    
    // Loop flag
    bool looped = false;

public:
    std::string filePath;

    std::string getFilePath() override { return dataLength ? filePath : std::string(); }
    double getDurationSec() override {
        const double bytesPerSec = (double)sampleRate * channels * (bitsPerSample / 8);
        return bytesPerSec > 0 ? (double)dataLength / bytesPerSec : 0.0;
    }

    bool open(std::string path, uint32_t requestedRate = 0) override {
        close();
        filePath = path;
        dataLength = 0;
        file.open(path, std::ios::binary);
        if (!file.is_open()) return false;

        // 1. Check RIFF
        char id[4];
        file.read(id, 4);
        if (strncmp(id, "RIFF", 4) != 0) return false;

        file.seekg(4, std::ios::cur); // Skip RIFF size (unreliable for big files)
        file.read(id, 4);
        if (strncmp(id, "WAVE", 4) != 0) return false;

        // 2. Look for the 'fmt ' and 'data' chunks
        bool foundFmt = false;
        bool foundData = false;

        while (file.good() && (!foundFmt || !foundData)) {
            char chunkID[4];
            uint32_t chunkSize;
            
            file.read(chunkID, 4);
            if (file.gcount() < 4) break;
            file.read((char*)&chunkSize, 4);
            if (file.gcount() < 4) break;

            // Handle metadata chunks that might have weird padding
            if (strncmp(chunkID, "fmt ", 4) == 0) {
                uint16_t audioFormat, numChannels;
                uint32_t sRate, byteRate;
                uint16_t blockAlign, bps;
                
                file.read((char*)&audioFormat, 2);
                file.read((char*)&numChannels, 2);
                file.read((char*)&sRate, 4);
                file.read((char*)&byteRate, 4);
                file.read((char*)&blockAlign, 2);
                file.read((char*)&bps, 2);

                sampleRate = sRate;
                channels = numChannels;
                bitsPerSample = bps;
                foundFmt = true;

                // If the fmt chunk is larger than the standard 16 bytes (e.g. has an extension), skip the rest
                int bytesRead = 16;
                if (chunkSize > bytesRead) {
                    file.seekg(chunkSize - bytesRead, std::ios::cur);
                }
            }
            else if (strncmp(chunkID, "data", 4) == 0) {
                dataStart = file.tellg();
                foundData = true;
                // Don't rely on the header chunkSize, it is wrong for files >4GB.
                // Compute the size from the actual file.
                
                // Remember the current position
                std::streampos current = file.tellg();
                file.seekg(0, std::ios::end);
                std::streampos end = file.tellg();
                dataLength = (uint64_t)end - (uint64_t)current;
                
                // Go back to the start of the data
                file.seekg(current);
                break; // Got everything, stop scanning
            }
            else {
                // Unknown chunk (LIST, bext, JUNK etc.) - skip it
                file.seekg(chunkSize, std::ios::cur);
            }
        }

        if (!foundFmt || !foundData) return false;

        // Format validation: stereo = I/Q baseband, mono = demodulated audio
        if (channels != 1 && channels != 2) {
            std::cerr << "[FileSource] Error: only mono (audio) or stereo (I/Q) files are supported." << std::endl;
            return false;
        }

        currentBytePos = 0;
        return true;
    }

    void close() override {
        if (file.is_open()) file.close();
        active = false;
    }

    void start() override { active = true; }
    void stop() override { active = false; }

    int read(Complex* out, int count) override {
        if (!file.is_open()) return 0;
        
        // Reset the loop flag at the start of each read
        looped = false;

        // Work out how many bytes to read
        int bytesPerSampleTotal = (bitsPerSample / 8) * channels;
        int bytesToRead = count * bytesPerSampleTotal;
        
        // Buffer for the raw bytes
        std::vector<uint8_t> rawBuf(bytesToRead);
        file.read((char*)rawBuf.data(), bytesToRead);
        int bytesRead = (int)file.gcount();
        int samplesRead = bytesRead / bytesPerSampleTotal;

        currentBytePos += bytesRead;

        // Loop back to the start
        if (file.eof() || bytesRead < bytesToRead) {
            file.clear();
            file.seekg(dataStart);
            currentBytePos = 0;
            // Set the loop flag - the DSP worker reads it and resets the decoder
            looped = true; 
        }

        // CONVERSION TO FLOAT
        if (bitsPerSample == 16) {
            // Standard 16-bit SIGNED (SDRPlay, Airspy, most WAV files)
            const double scale = 1.0 / 32768.0;
            int16_t* ptr = (int16_t*)rawBuf.data();
            for (int i = 0; i < samplesRead; i++) {
                // I = left, Q = right (mono audio: Q = 0)
                double i_val = ptr[i * channels] * scale;
                double q_val = channels == 2 ? ptr[i * 2 + 1] * scale : 0.0;
                out[i] = Complex(i_val, q_val);
            }
        }
        else if (bitsPerSample == 8) {
            // 8-bit UNSIGNED (raw RTL-SDR, some WAV files)
            // Range 0..255, midpoint 127.5 or 128
            const double scale = 1.0 / 127.5;
            uint8_t* ptr = rawBuf.data();
            for (int i = 0; i < samplesRead; i++) {
                double i_val = (ptr[i * channels] - 127.5) * scale;
                double q_val = channels == 2 ? (ptr[i * 2 + 1] - 127.5) * scale : 0.0;
                out[i] = Complex(i_val, q_val);
            }
        }
        else if (bitsPerSample == 24) {
             // 24-bit SIGNED packed (rare, but HDSDR writes it)
             const double scale = 1.0 / 8388608.0;
             uint8_t* ptr = rawBuf.data();
             const int stride = 3 * channels;
             for(int i=0; i < samplesRead; i++) {
                 const uint8_t* q = ptr + i * stride;
                 int32_t i_int = (q[0] << 8) | (q[1] << 16) | (q[2] << 24);
                 int32_t q_int = channels == 2 ? ((q[3] << 8) | (q[4] << 16) | (q[5] << 24)) : 0;
                 out[i] = Complex((i_int >> 8) * scale, (q_int >> 8) * scale);
             }
        }
        else if (bitsPerSample == 32) {
            // 32-bit FLOAT (commonly used by SDR# IQ Rec)
            float* ptr = (float*)rawBuf.data();
            for(int i=0; i<samplesRead; i++) {
                out[i] = Complex(ptr[i*channels], channels == 2 ? ptr[i*2+1] : 0.0f);
            }
        }

        return samplesRead;
    }

    bool didLoop() override { return looped; }

    double getSampleRate() override { return (double)sampleRate; }
    bool isSeekable() override { return true; }
    bool isAudio() override { return channels == 1; }

    void seek(double percent) override {
        if (!file.is_open()) return;
        
        uint64_t targetByte = (uint64_t)(percent * dataLength);
        
        // Align to a whole frame (block align)
        int blockAlign = (bitsPerSample / 8) * channels;
        targetByte -= (targetByte % blockAlign);

        if (targetByte >= dataLength) targetByte = dataLength - blockAlign;

        file.clear();
        file.seekg(dataStart + targetByte);
        currentBytePos = targetByte;
        
        // Signal a reset on manual seeking as well
        looped = true;
    }

    double getProgress() override {
        if (dataLength == 0) return 0.0;
        return (double)currentBytePos / (double)dataLength;
    }

    std::vector<std::string> getAvailableSampleRatesText() override { 
        return { "Format: " + std::to_string(bitsPerSample) + "-bit " + ((bitsPerSample==8)?"Unsigned":"Signed") +
                 (channels == 1 ? ", mono audio" : ", I/Q") };
    }
    std::vector<uint32_t> getAvailableSampleRatesValues() override { return {0}; }
};

// --- SOFTWARE AGC FOR 8-BIT RTL-SDR SAMPLES ---
// The RTL2832 digital AGC (and the tuner's own AGC) happily drive the 8-bit ADC into
// clipping on strong broadcast stations. The audio survives that, but weak parts of the
// signal such as the RDS subcarrier get buried in the intermodulation products.
// This AGC steps the tuner gain so the samples stay clear of full scale: down quickly
// when samples clip, up slowly when the level is low. The target level is kept low
// (RMS 0.06 .. 0.18 of full scale): with several strong local FM stations the tuner
// itself produces intermodulation well before the ADC clips. The 8-bit ADC still has
// about 40 dB of headroom above its quantisation noise at these levels.
class RtlSoftAgc {
public:
    std::vector<int> gains;        // available tuner gains in 0.1 dB, ascending
    int index = -1;
    bool enabled = false;
    std::atomic<float> overload {0.0f};   // smoothed fraction of clipped samples
    std::atomic<int> gainTenths {-1};     // current gain for the UI
    std::atomic<int> currentStep {-1};    // current index into 'gains', -1 = AGC off
    std::atomic<int> maxStep {-1};        // highest index allowed (set by the RDS assisted tuning)
    // Burst mode (ISM decoder): short packets on a quiet band. The normal AGC would see
    // every packet and change the gain in the middle of it, which breaks the packet.
    // In burst mode only the quietest buffer of a ~1 s window counts (the noise floor,
    // not the packets) and the gain changes at most once per window.
    std::atomic<bool> burstMode {false};

    void start() {
        enabled = !gains.empty();
        if (!enabled) return;
        if (index < 0) index = (int)gains.size() / 2;   // start in the middle of the range
        holdoff = 1;
        gainTenths = gains[index];
        currentStep = index;
    }
    void stop() { enabled = false; gainTenths = -1; currentStep = -1; maxStep = -1; }

    // Looks at a buffer of interleaved 8-bit I/Q bytes. Returns true when the gain should change.
    bool analyse(const uint8_t* b, size_t n) {
        Tally t;
        t.add(b, n);
        return judge(t);
    }

    // Levels of any number of bytes
    struct Tally {
        size_t n = 0, clipped = 0;
        double sum = 0.0;
        void add(const uint8_t* b, size_t count) {
            constexpr size_t PART = 32768;                     // the integer sums can't overflow
            for (size_t a = 0; a < count; a += PART) {
                const size_t m = std::min(PART, count - a);
                uint32_t sq = 0, clip = 0;
                for (size_t i = 0; i < m; i++) {
                    const int v = b[a + i], x = 2 * v - 255;   // (v - 127.5) * 2
                    sq += (uint32_t)(x * x);
                    clip += (uint32_t)((v <= 1) | (v >= 254));
                }
                sum += sq / (255.0 * 255.0);
                clipped += clip;
            }
            n += count;
        }
    };

    // True when the gain should change
    bool judge(const Tally& t) {
        const size_t n = t.n, clipped = t.clipped;
        const double sum = t.sum;
        if (n == 0) return false;
        const float clipFrac = (float)clipped / (float)n;
        const float rms = (float)std::sqrt(sum / n);
        overload = 0.7f * overload.load() + 0.3f * clipFrac;
        if (!enabled) return false;
        if (holdoff > 0) { holdoff--; winCount = 0; return false; }

        int next = index;
        if (burstMode) {
            if (winCount == 0 || rms < winRms) { winRms = rms; winClip = clipFrac; }
            if (++winCount < BURST_WINDOW) return false;
            winCount = 0;
            if (winClip > 0.0001f || winRms > 0.18f) next = index - 1;
            else if (winClip == 0.0f && winRms < 0.06f) next = index + 1;
        } else {
            winCount = 0;
            if (clipFrac > 0.0001f || rms > 0.18f) next = index - (clipFrac > 0.01f ? 3 : 1);
            else if (clipped == 0 && rms < 0.06f) next = index + 1;
        }
        const int limit = maxStep;
        if (limit >= 0 && next > limit) next = limit;   // limit from the RDS assisted tuning
        next = std::clamp(next, 0, (int)gains.size() - 1);
        if (next == index) return false;
        index = next;
        holdoff = 2;   // let the new gain settle before judging again
        gainTenths = gains[index];
        currentStep = index;
        return true;
    }
    int gain() const { return gains[index]; }

private:
    static constexpr int BURST_WINDOW = 16;   // USB buffers (~53 ms each at 2.4 MS/s)
    int holdoff = 0;
    int winCount = 0;
    float winRms = 0.0f, winClip = 0.0f;
};

// --- RTL-SDR SOURCE ---
class RtlSdrSource : public IQSource {
    rtlsdr_dev_t* dev = nullptr;
    std::thread worker, stream;
    std::atomic<bool> running {false};
    IQRing ringBuffer;
    uint32_t sampleRate = 2048000;   // sample rate seen by the app (after decimation)
    uint32_t hwSampleRate = 2048000; // sample rate set on the radio
    faststage::DecimatorIQ decimator;   // used only by the stream thread
    
    // Atomics let the UI post requests safely,
    // and the worker applies them at a safe moment.
    std::atomic<long long> currentCenterFreq {100000000};
    std::atomic<long long> pendingCenterFreq {0}; // 0 means no change
    
    std::atomic<int> currentGain {-999};
    std::atomic<int> pendingGain {-999}; // -999 means no change
    
    std::mutex hwMtx; // Only guards the 'dev' pointer during open/close
    std::vector<int> availableGains;
    RtlSoftAgc agc;   // under agcMtx (its atomics are read by the UI)

    std::mutex agcMtx;
    RtlSoftAgc::Tally agcTally;              // stream thread
    std::vector<std::complex<float>> conv;   // stream thread
    std::condition_variable ctlCv;           // wakes the worker for a request
    std::mutex ctlMtx;
    std::atomic<int> agcGain {-1};           // a new gain from the AGC, in 0.1 dB (-1 = none)
    std::atomic<int> discard {0};            // buffers to throw away (begun before a retune)
    std::atomic<long long> newRf {0};        // the frequency of the samples after them (0 = the same)

    // The USB transfers: 32 KB = 16384 samples (7 ms at 2.4 MS/s), 24 of them waiting for the
    // radio all the time. A program that is late for 150 ms loses nothing. (It read 256 KB at a
    // time and asked for the next part only when the last one was done: the samples came in
    // lumps of 55 ms, which the speaker heard, and the radio had nowhere to put them meanwhile.)
    static constexpr int USB_BUFFER_SIZE = 2 * 16384;
    static constexpr int USB_BUFFERS = 24;
    static constexpr size_t AGC_WINDOW = 16 * 16384;   // bytes the AGC judges at once

    // Buffers after a retune that still hold samples from before it: the one being filled while
    // the tuner was set, and those the computer hadn't picked up yet
    static constexpr int RETUNE_BUFFERS = 3;
    std::atomic<bool> streamDone {true};

    void wake() { { std::lock_guard<std::mutex> l(ctlMtx); } ctlCv.notify_one(); }

public:
    RtlSdrSource() : ringBuffer(1) {}
    ~RtlSdrSource() { close(); }

    static std::vector<SDRDeviceItem> getDeviceList() {
        std::vector<SDRDeviceItem> list;
        int count = rtlsdr_get_device_count();
        for(int i=0; i<count; i++) {
            SDRDeviceItem item;
            item.name = std::string(rtlsdr_get_device_name(i));
            item.id = std::to_string(i);
            list.push_back(item);
        }
        return list;
    }

    bool open(std::string id, uint32_t requestedRate = 0) override {
        std::lock_guard<std::mutex> lock(hwMtx);
        int dev_index = 0; try { dev_index = std::stoi(id); } catch(...) {}
        
        if (rtlsdr_open(&dev, dev_index) < 0) return false;
        
        if (requestedRate == 0) requestedRate = 2048000;
        if (requestedRate < RTL_MIN_HW_RATE) {
            // Low sample rate: run the radio at 2.048 MSps and decimate in software
            hwSampleRate = RTL_DECIM_BASE_RATE;
            decimator.setFactor(computeDecimationFactor(hwSampleRate, requestedRate));
        } else {
            hwSampleRate = requestedRate;
            decimator.setFactor(1);
        }
        sampleRate = hwSampleRate / decimator.getFactor();
        ringBuffer.setCapacity(iqRingSize(sampleRate));
        
        // Instead of 0 (no change), queue the current frequency so the worker forces it
        pendingCenterFreq = currentCenterFreq.load(); 
        
        // Instead of -999 (no change), queue -1 (AGC).
        pendingGain = -1; 
        
        // Direct calls kept as a fallback
        rtlsdr_set_sample_rate(dev, hwSampleRate);
        rtlsdr_set_center_freq(dev, currentCenterFreq);
        rtlsdr_set_tuner_gain_mode(dev, 0);
        rtlsdr_set_agc_mode(dev, 0);   // the RTL2832 digital AGC overloads the ADC (see RtlSoftAgc)
        rtlsdr_reset_buffer(dev);
        
        int count = rtlsdr_get_tuner_gains(dev, NULL);
        if (count > 0) { 
            availableGains.resize(count); 
            rtlsdr_get_tuner_gains(dev, availableGains.data()); 
        }
        agc.gains = availableGains;
        std::sort(agc.gains.begin(), agc.gains.end());
        return true;
    }

    void close() override {
        stop();
        std::lock_guard<std::mutex> lock(hwMtx);
        if (dev) {
            rtlsdr_close(dev);
            dev = nullptr;
        }
    }

    // --- THE STREAM (its thread sits in rtlsdr_read_async) ---
    static void usbCallback(unsigned char* data, uint32_t len, void* ctx) { ((RtlSdrSource*)ctx)->receive(data, len); }

    void receive(const unsigned char* data, uint32_t len) {
        if (!running || len < 2) return;
        if (discard.load() > 0) {
            if (discard.fetch_sub(1) == 1) {   // the next buffer is the first one on the new frequency
                ringBuffer.clear();
                decimator.reset();
                agcTally = RtlSoftAgc::Tally();
                if (const long long f = newRf.exchange(0)) currentCenterFreq = f;
            }
            return;
        }
        // Software AGC: small gain steps, the samples are not thrown away
        agcTally.add(data, len);
        if (agcTally.n >= AGC_WINDOW) {
            std::lock_guard<std::mutex> l(agcMtx);
            if (agc.judge(agcTally)) { agcGain = agc.gain(); ctlCv.notify_one(); }
            agcTally = RtlSoftAgc::Tally();
        }
        const size_t samples = len / 2;
        conv.resize(samples);
        float* o = reinterpret_cast<float*>(conv.data());
        for (size_t i = 0; i < samples * 2; i++) o[i] = ((float)data[i] - 127.5f) * (1.0f / 127.5f);
        size_t outCount = 0;
        const std::complex<float>* out = decimator.process(conv.data(), samples, outCount);
        if (outCount > 0) ringBuffer.push(out, outCount);
    }

    void streamLoop() {
        while (running) {
            { std::lock_guard<std::mutex> l(hwMtx); rtlsdr_reset_buffer(dev); }
            rtlsdr_read_async(dev, usbCallback, this, USB_BUFFERS, USB_BUFFER_SIZE);   // until cancelled, or an error
            if (running) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    // --- THE REQUESTS (frequency, gain): USB control transfers beside the running stream ---
    void workerLoop() {
        while (running) {
            {
                std::unique_lock<std::mutex> l(ctlMtx);
                ctlCv.wait_for(l, std::chrono::milliseconds(20), [this] {
                    return !running || pendingCenterFreq != 0 || pendingGain != -999 || agcGain >= 0;
                });
            }
            if (!running) break;
            std::lock_guard<std::mutex> lock(hwMtx);

            // 1. Frequency
            const long long newFreq = pendingCenterFreq.exchange(0);
            if (newFreq != 0) {
                if (rtlsdr_set_center_freq(dev, (uint32_t)newFreq) < 0) {
                    // If the R820T/R828D tuner was busy and rejected the command, retry
                    std::this_thread::sleep_for(std::chrono::milliseconds(15));
                    rtlsdr_set_center_freq(dev, (uint32_t)newFreq);
                }
                // what is on its way was received on the old frequency, or while the tuner settled
                newRf = newFreq;
                discard = RETUNE_BUFFERS;
            }

            // 2. Gain
            const int newGain = pendingGain.exchange(-999);
            if (newGain != -999) {
                if (newGain == -1) {
                    // AGC: software AGC on the tuner gain (manual gain mode underneath)
                    rtlsdr_set_agc_mode(dev, 0);
                    // (never a USB call under agcMtx: the stream's thread completes it, and would
                    // wait for the mutex in its callback)
                    int first = -1;
                    {
                        std::lock_guard<std::mutex> l(agcMtx);
                        agc.start();
                        agcGain = -1;
                        if (agc.enabled) first = agc.gain();
                    }
                    if (first >= 0) {
                        rtlsdr_set_tuner_gain_mode(dev, 1);
                        rtlsdr_set_tuner_gain(dev, first);
                    } else {
                        rtlsdr_set_tuner_gain_mode(dev, 0);   // no gain table: tuner AGC
                    }
                } else {
                    // Manual gain
                    { std::lock_guard<std::mutex> l(agcMtx); agc.stop(); agcGain = -1; }
                    rtlsdr_set_tuner_gain_mode(dev, 1);
                    rtlsdr_set_agc_mode(dev, 0);

                    // Find the closest available gain
                    const int targetGain = newGain * 10;
                    int bestGain = targetGain;
                    int minDiff = 100000;
                    for (int g : availableGains) {
                        const int diff = std::abs(g - targetGain);
                        if (diff < minDiff) { minDiff = diff; bestGain = g; }
                    }
                    rtlsdr_set_tuner_gain(dev, bestGain);
                }
                // Drop stale samples after a gain change too
                int none = 0;
                discard.compare_exchange_strong(none, 1);
                currentGain = newGain;
            }

            // 3. A step of the software AGC
            const int g = agcGain.exchange(-1);
            if (g >= 0) rtlsdr_set_tuner_gain(dev, g);
        }
    }

    void start() override {
        if (running || !dev) return;
        decimator.reset();
        ringBuffer.clear();   // nothing left over from before the pause
        agcTally = RtlSoftAgc::Tally();
        discard = 0;
        newRf = 0;
        running = true;
        streamDone = false;
        stream = std::thread([this] { streamLoop(); streamDone = true; });
        worker = std::thread(&RtlSdrSource::workerLoop, this);
    }

    void stop() override {
        if (running) {
            running = false;
            wake();
            if (worker.joinable()) worker.join();
            // (a cancel before the transfers have started is ignored: ask until the thread is out)
            while (!streamDone) {
                rtlsdr_cancel_async(dev);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            if (stream.joinable()) stream.join();
            // a retune the stream didn't get to
            if (const long long f = newRf.exchange(0)) currentCenterFreq = f;
        }
    }

    int read(Complex* buffer, int count) override { 
        return (int)ringBuffer.pop(buffer, count);
    }
    long long availableSamples() override { return (long long)ringBuffer.available(); }
    
    double getSampleRate() override { return (double)sampleRate; }
    bool isHardware() override { return true; }
    float getAutoGainDb() override { int g = agc.gainTenths; return g < 0 ? -1.0f : g / 10.0f; }
    float getOverloadFraction() override { return agc.overload; }
    int getAgcStep() override { return agc.currentStep; }
    int getAgcStepCount() override { return (int)agc.gains.size(); }
    void setAgcMaxStep(int step) override { agc.maxStep = step; }
    void setBurstAgc(bool on) override { agc.burstMode = on; }
    bool isAgcLimited() override { return agc.maxStep >= 0 && agc.currentStep >= 0; }
    
    void setCenterFrequency(long long hz) override {
        pendingCenterFreq = hz;
        wake();
    }
    // The worker sets it after clearing the buffers and before pushing the first new sample
    long long samplesCenterHz() override { return currentCenterFreq.load(); }
    
    void setGain(int db) override {
        pendingGain = db;
        wake();
    }
    
    void setHardwareOption(std::string name, int value) override {
        std::lock_guard<std::mutex> lock(hwMtx);
        if (!dev) return;
        if (name == "direct_sampling") { rtlsdr_set_direct_sampling(dev, value); }
        else if (name == "bias_t") { rtlsdr_set_bias_tee(dev, value); }
        else if (name == "ppm" && value != 0) { rtlsdr_set_freq_correction(dev, value); }
        else if (name == "ppm") { rtlsdr_set_freq_correction(dev, 0); }
    }
    
    std::vector<std::string> getAvailableSampleRatesText() override { return RTL_SAMPLE_RATES_TXT; }
    std::vector<uint32_t> getAvailableSampleRatesValues() override { return RTL_SAMPLE_RATES; }
};

#ifdef _WIN32
// Windows: state of the SDRplay API service, which every SDRplay API program talks to.
// Returns "running", "stopped", "missing" or "" (unknown).
inline std::string sdrplayServiceState() {
    SC_HANDLE scm = OpenSCManagerA(NULL, NULL, SC_MANAGER_CONNECT);
    if (!scm) return "";
    std::string state;
    SC_HANDLE svc = OpenServiceA(scm, "SDRplayAPIService", SERVICE_QUERY_STATUS);
    if (!svc) {
        state = (GetLastError() == ERROR_SERVICE_DOES_NOT_EXIST) ? "missing" : "";
    } else {
        SERVICE_STATUS st;
        if (QueryServiceStatus(svc, &st)) state = (st.dwCurrentState == SERVICE_RUNNING) ? "running" : "stopped";
        CloseServiceHandle(svc);
    }
    CloseServiceHandle(scm);
    return state;
}

// Starts the SDRplay API service. Needs administrator rights, so Windows asks for
// confirmation (UAC). Returns true when the request was started.
inline bool sdrplayStartService() {
    HINSTANCE r = ShellExecuteA(NULL, "runas", "sc.exe", "start SDRplayAPIService", NULL, SW_HIDE);
    return (INT_PTR)r > 32;
}
#endif

// --- SDRPLAY SOURCE ---
#ifdef ENABLE_SDRPLAY

#ifndef sdrplay_api_Update_None
    #define sdrplay_api_Update_None (sdrplay_api_ReasonForUpdateT)0
#endif
#ifndef sdrplay_api_Update_Ext1_None
    #define sdrplay_api_Update_Ext1_None (sdrplay_api_ReasonForUpdateExtension1T)0
#endif

// Opens the SDRplay API and warns when the installed API differs from the headers
// this program was built with (the API is usually compatible, so it only warns).
inline bool sdrplayApiOpen() {
    if (!SdrplayLib::get().open()) return false;
    float ver = 0.0f;
    if (sdrplay_api_ApiVersion(&ver) == sdrplay_api_Success && std::fabs(ver - SDRPLAY_API_VERSION) > 0.0001f)
        std::cerr << "[SDRplay] API version " << ver << " installed, built for " << SDRPLAY_API_VERSION << std::endl;
    return true;
}


class SdrPlaySource : public IQSource {
    bool isSelected = false; bool isInitialized = false; IQRing ringBuffer; double sampleRate = 2000000.0; double hwSampleRate = 2000000.0; long long centerFreq = 100000000; std::mutex hwMtx;
    sdrplay_api_DeviceT currentDevice; sdrplay_api_DeviceParamsT *deviceParams = NULL; sdrplay_api_CallbackFnsT cbFns; std::atomic<bool> running {false};
    static std::atomic<int> activeInstances;
    static std::mutex apiMtx;           // serialises sdrplay_api_Open/Close between instances and threads
    faststage::DecimatorIQ decimator;   // used only by the stream callback
    std::vector<std::complex<float>> cbBuf;

    // Settings remembered so they can be applied again after a reconnect (guarded by hwMtx)
    std::string serial;
    uint32_t openedRate = 0;
    int gainDb = -1;                    // -1 = hardware AGC
    int lnaState = 0;                   // with a fixed gain: the LNA state (0 = the most gain; more = attenuation)
    std::map<std::string, int> hwOptions;
    bool wantRunning = false;           // the user pressed play (and not stop)

    // State reported by the API callbacks
    std::atomic<bool> overloaded{false};
    std::atomic<bool> deviceLost{false};
    std::atomic<bool> reconnecting{false};
    std::atomic<long long> lastStreamMs{0};
    std::atomic<long long> dropped{0};      // samples missing in the stream (its sample numbers jumped)
    unsigned int nextSampleNum = 0;
    bool haveSampleNum = false;
    // Retune bookkeeping for samplesCenterHz(): the frequency asked for, and the one of the
    // samples in the ring (switched by the stream callback at the first packet after the change)
    std::atomic<long long> requestedRf{100000000};
    std::atomic<long long> samplesRf{100000000};
    double samplesSinceRequest = 0.0;   // stream callback only

    // Watchdog: notices a removed, failed or stalled device and reconnects it
    std::thread watchdog;
    std::mutex wdMtx;
    std::condition_variable wdCv;
    bool wdQuit = false;

    static constexpr long long STALL_MS = 3000;   // no samples for this long while running = device lost
    static constexpr long long RETRY_MS = 2000;   // pause between reconnect attempts

    static long long nowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static void StreamCallback(short *xi, short *xq, sdrplay_api_StreamCbParamsT *params, unsigned int numSamples, unsigned int reset, void *cbContext) {
        SdrPlaySource* self = (SdrPlaySource*)cbContext; if (!self->running) return;
        self->lastStreamMs = nowMs();
        if (params) {   // the API numbers the samples: a jump is samples lost (USB, a busy computer)
            if (self->haveSampleNum && !reset && params->firstSampleNum != self->nextSampleNum)
                self->dropped += (long long)(unsigned int)(params->firstSampleNum - self->nextSampleNum);
            self->nextSampleNum = params->firstSampleNum + numSamples;
            self->haveSampleNum = true;
        }
        auto& buf = self->cbBuf;
        buf.resize(numSamples);
        float* o = reinterpret_cast<float*>(buf.data());
        for (unsigned int i = 0; i < numSamples; i++) { o[2 * i] = (float)xi[i] * (1.0f / 32768.0f); o[2 * i + 1] = (float)xq[i] * (1.0f / 32768.0f); }
        // a retune: the API flags the first packet on the new frequency; older samples go
        // (a fallback after 0.3 s in case the flag never comes)
        const long long want = self->requestedRf.load();
        if (want != self->samplesRf.load()) {
            self->samplesSinceRequest += numSamples;
            if ((params && params->rfChanged) || self->samplesSinceRequest > self->hwSampleRate * 0.3) {
                self->ringBuffer.clear();
                self->decimator.reset();
                self->samplesRf = want;
                self->samplesSinceRequest = 0.0;
            }
        } else self->samplesSinceRequest = 0.0;
        size_t outCount = 0;
        const std::complex<float>* out = self->decimator.process(buf.data(), numSamples, outCount);
        if (outCount > 0) self->ringBuffer.push(out, outCount);
    }

    // Runs on the API's thread. It must not take hwMtx: stop() holds it while
    // sdrplay_api_Uninit waits for this thread to finish.
    static void EventCallback(sdrplay_api_EventT eventId, sdrplay_api_TunerSelectT tuner, sdrplay_api_EventParamsT *params, void *cbContext) {
        SdrPlaySource* self = (SdrPlaySource*)cbContext;
        if (!self) return;
        switch (eventId) {
        case sdrplay_api_PowerOverloadChange:
            self->overloaded = params && params->powerOverloadParams.powerOverloadChangeType == sdrplay_api_Overload_Detected;
            // The API sends no further overload messages until this one is acknowledged
            sdrplay_api_Update(self->currentDevice.dev, tuner, sdrplay_api_Update_Ctrl_OverloadMsgAck, sdrplay_api_Update_Ext1_None);
            break;
        case sdrplay_api_DeviceRemoved:
        case sdrplay_api_DeviceFailure:
            std::cerr << "[SDRplay] " << (eventId == sdrplay_api_DeviceRemoved ? "device removed" : "device failure") << std::endl;
            self->deviceLost = true;   // the watchdog reconnects
            break;
        default:
            // GainChange: reports from the hardware AGC, nothing to do.
            // RspDuoModeChange: only single tuner mode is used.
            break;
        }
    }

    // --- Helpers below are called with hwMtx held ---

    // Opens the API (if needed) and selects the device. exactSerial: fail instead of
    // falling back to the first device when the serial number is not found.
    bool openLocked(const std::string& id, uint32_t requestedRate, bool exactSerial) {
        {
            std::lock_guard<std::mutex> al(apiMtx);
            if (activeInstances == 0 && !sdrplayApiOpen()) return false;
            activeInstances++;
        }
        auto giveUpApi = [&]() {
            std::lock_guard<std::mutex> al(apiMtx);
            activeInstances--;
            if (activeInstances <= 0) { activeInstances = 0; sdrplay_api_Close(); }
        };
        // Keep the device list locked from reading it until the device is selected
        sdrplay_api_LockDeviceApi();
        sdrplay_api_DeviceT devs[6]; unsigned int nDevs = 0; sdrplay_api_GetDevices(devs, &nDevs, 6);
        int foundIdx = (nDevs > 0 && !exactSerial) ? 0 : -1;
        if (!id.empty()) { for (unsigned int i = 0; i < nDevs; i++) { if (std::string(devs[i].SerNo) == id) { foundIdx = (int)i; break; } } }
        if (foundIdx < 0) { sdrplay_api_UnlockDeviceApi(); giveUpApi(); return false; }
        currentDevice = devs[foundIdx]; currentDevice.tuner = sdrplay_api_Tuner_A;
        const bool selected = (sdrplay_api_SelectDevice(&currentDevice) == sdrplay_api_Success);
        sdrplay_api_UnlockDeviceApi();
        if (!selected) { giveUpApi(); return false; }
        isSelected = true;
        if (sdrplay_api_GetDeviceParams(currentDevice.dev, &deviceParams) != sdrplay_api_Success) { releaseLocked(); return false; }
        serial = std::string(currentDevice.SerNo);
        openedRate = requestedRate;
        if (requestedRate == 0) requestedRate = 2000000;
        if (requestedRate < SDRPLAY_MIN_HW_RATE) {
            // Low sample rate: run the radio at 2.0 MSps and decimate in software
            hwSampleRate = (double)SDRPLAY_DECIM_BASE_RATE;
            decimator.setFactor(computeDecimationFactor(SDRPLAY_DECIM_BASE_RATE, requestedRate));
        } else {
            hwSampleRate = (double)requestedRate;
            decimator.setFactor(1);
        }
        sampleRate = hwSampleRate / decimator.getFactor();
        ringBuffer.setCapacity(iqRingSize(sampleRate));
        deviceParams->devParams->fsFreq.fsHz = hwSampleRate; deviceParams->rxChannelA->tunerParams.rfFreq.rfHz = (double)centerFreq;
        deviceParams->rxChannelA->tunerParams.bwType = sdrplay_api_BW_1_536;
        if (hwSampleRate > 2000000) deviceParams->rxChannelA->tunerParams.bwType = sdrplay_api_BW_5_000;
        if (hwSampleRate > 8000000) deviceParams->rxChannelA->tunerParams.bwType = sdrplay_api_BW_8_000;
        deviceParams->rxChannelA->tunerParams.ifType = sdrplay_api_IF_Zero;
        deviceParams->rxChannelA->ctrlParams.agc.enable = sdrplay_api_AGC_50HZ;
        return true;
    }

    void releaseLocked() {
        if (!isSelected) return;
        sdrplay_api_ReleaseDevice(&currentDevice);
        isSelected = false;
        deviceParams = NULL;
        std::lock_guard<std::mutex> al(apiMtx);
        activeInstances--;
        if (activeInstances <= 0) { activeInstances = 0; sdrplay_api_Close(); }
    }

    void startLocked() {
        if (running || !isSelected || !deviceParams) return;
        deviceParams->devParams->fsFreq.fsHz = hwSampleRate;
        deviceParams->rxChannelA->tunerParams.rfFreq.rfHz = (double)centerFreq;
        decimator.reset();
        ringBuffer.clear();   // never play samples left over from before the pause
        requestedRf = centerFreq;
        samplesRf = centerFreq;
        overloaded = false;
        deviceLost = false;
        lastStreamMs = nowMs();
        haveSampleNum = false;
        memset(&cbFns, 0, sizeof(cbFns)); cbFns.StreamACbFn = StreamCallback; cbFns.EventCbFn = EventCallback;
        if (sdrplay_api_Init(currentDevice.dev, &cbFns, this) == sdrplay_api_Success) { isInitialized = true; running = true; }
    }

    void stopLocked() {
        running = false;
        if (isInitialized) { sdrplay_api_Uninit(currentDevice.dev); isInitialized = false; }
        overloaded = false;
    }

    void applyGainLocked() {
        if (!deviceParams) return;
        if (gainDb == -1) {
            if (deviceParams->rxChannelA->ctrlParams.agc.enable != sdrplay_api_AGC_50HZ) {
                deviceParams->rxChannelA->ctrlParams.agc.enable = sdrplay_api_AGC_50HZ;
                if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Ctrl_Agc, sdrplay_api_Update_Ext1_None);
            }
        } else {
            deviceParams->rxChannelA->ctrlParams.agc.enable = sdrplay_api_AGC_DISABLE;
            // IF gain reduction: the API takes 20 .. 59 dB
            int reduction = (50 - gainDb); if (reduction < 20) reduction = 20; if (reduction > 59) reduction = 59;
            deviceParams->rxChannelA->tunerParams.gain.gRdB = reduction;
            deviceParams->rxChannelA->tunerParams.gain.LNAstate = (unsigned char)lnaState;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, (sdrplay_api_ReasonForUpdateT)(sdrplay_api_Update_Ctrl_Agc | sdrplay_api_Update_Tuner_Gr), sdrplay_api_Update_Ext1_None);
        }
    }

    void checkDevice(long long& nextAttempt) {
        std::lock_guard<std::mutex> lock(hwMtx);
        if (!wantRunning) { reconnecting = false; return; }
        const long long t = nowMs();
        const bool stalled = running && (t - lastStreamMs > STALL_MS);   // e.g. the API service was restarted
        const bool notStreaming = !running;                              // a start or a reconnect failed
        if (!deviceLost && !stalled && !notStreaming) { reconnecting = false; return; }
        if (t < nextAttempt) return;
        nextAttempt = t + RETRY_MS;

        if (!reconnecting) {
            std::cerr << "[SDRplay] no data from the device, reconnecting..." << std::endl;
            reconnecting = true;
        }
        // Drop everything and open the same device again (the API too: the service may have restarted)
        stopLocked();
        releaseLocked();
        if (!openLocked(serial, openedRate, true)) return;
        applyGainLocked();
        for (const auto& o : hwOptions) applyOptionLocked(o.first, o.second);
        startLocked();
        if (running) {
            reconnecting = false;
            std::cerr << "[SDRplay] reconnected" << std::endl;
        }
    }

    void watchdogLoop() {
        long long nextAttempt = 0;
        std::unique_lock<std::mutex> wl(wdMtx);
        while (!wdQuit) {
            wdCv.wait_for(wl, std::chrono::milliseconds(500), [&] { return wdQuit; });
            if (wdQuit) break;
            wl.unlock();
            checkDevice(nextAttempt);
            wl.lock();
        }
    }

    void startWatchdog() {
        stopWatchdog();
        { std::lock_guard<std::mutex> wl(wdMtx); wdQuit = false; }
        watchdog = std::thread(&SdrPlaySource::watchdogLoop, this);
    }

    void stopWatchdog() {
        { std::lock_guard<std::mutex> wl(wdMtx); wdQuit = true; }
        wdCv.notify_all();
        if (watchdog.joinable()) watchdog.join();
    }

public:
    SdrPlaySource() : ringBuffer(1) {}
    ~SdrPlaySource() { close(); }

    static std::vector<SDRDeviceItem> getDeviceList() {
        std::vector<SDRDeviceItem> list;
        std::lock_guard<std::mutex> al(apiMtx);
        bool openedLocally = false;
        if (activeInstances == 0) {
            if (!sdrplayApiOpen()) return list;
            openedLocally = true;
        }
        sdrplay_api_DeviceT devs[6]; unsigned int nDevs = 0;
        // The device list must be locked while it is read (other SDRplay programs may use it too).
        // Right after the API was opened the service sometimes reports no device yet: ask again.
        for (int attempt = 0; attempt < 4; attempt++) {
            sdrplay_api_LockDeviceApi();
            sdrplay_api_GetDevices(devs, &nDevs, 6);
            sdrplay_api_UnlockDeviceApi();
            if (nDevs > 0) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
        std::cerr << "[SDRplay] " << nDevs << " free device(s) found" << std::endl;
        for(unsigned int i=0; i<nDevs; i++) {
            SDRDeviceItem item;
            if (devs[i].hwVer == SDRPLAY_RSP1_ID) item.name = "RSP1";
            else if (devs[i].hwVer == SDRPLAY_RSP1A_ID) item.name = "RSP1A";
            else if (devs[i].hwVer == SDRPLAY_RSP2_ID) item.name = "RSP2";
            else if (devs[i].hwVer == SDRPLAY_RSPduo_ID) item.name = "RSPduo";
            else if (devs[i].hwVer == SDRPLAY_RSPdx_ID) item.name = "RSPdx";
            else item.name = "RSP Unknown";
            item.name += " (" + std::string(devs[i].SerNo) + ")";
            item.id = std::string(devs[i].SerNo);
            list.push_back(item);
        }
        if (openedLocally && activeInstances == 0) sdrplay_api_Close();
        return list;
    }

    bool open(std::string id, uint32_t requestedRate = 0) override {
        close();   // takes hwMtx itself and stops the watchdog
        {
            std::lock_guard<std::mutex> lock(hwMtx);
            gainDb = -1;
            hwOptions.clear();
            if (!openLocked(id, requestedRate, false)) return false;
        }
        startWatchdog();
        return true;
    }

    void close() override {
        stopWatchdog();
        std::lock_guard<std::mutex> lock(hwMtx);
        wantRunning = false;
        reconnecting = false;
        stopLocked();
        releaseLocked();
    }

    void start() override {
        std::lock_guard<std::mutex> lock(hwMtx);
        wantRunning = true;   // if the device is not there right now, the watchdog keeps trying
        startLocked();
    }
    void stop() override {
        std::lock_guard<std::mutex> lock(hwMtx);
        wantRunning = false;
        stopLocked();
    }
    int read(Complex* buffer, int count) override { return (int)ringBuffer.pop(buffer, count); }
    long long availableSamples() override { return (long long)ringBuffer.available(); }
    double getSampleRate() override { return sampleRate; }
    long long droppedSamples() override { return dropped.load(); }
    bool isHardware() override { return true; }
    // The API reports overload only as on/off; 1.0 makes the UI show its overload warning
    float getOverloadFraction() override { return overloaded ? 1.0f : 0.0f; }
    bool isReconnecting() override { return reconnecting; }

    long long samplesCenterHz() override { return samplesRf.load(); }

    void setCenterFrequency(long long hz) override {
        std::lock_guard<std::mutex> lock(hwMtx);
        centerFreq = hz;
        requestedRf = hz;
        if (!running) samplesRf = hz;   // nothing streams: the next start begins there
        if (running && deviceParams) {
            deviceParams->rxChannelA->tunerParams.rfFreq.rfHz = (double)hz;
            sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Tuner_Frf, sdrplay_api_Update_Ext1_None);
        }
    }

    void setGain(int db) override {
        std::lock_guard<std::mutex> lock(hwMtx);
        gainDb = db;
        applyGainLocked();
    }

    void setHardwareOption(std::string name, int value) override {
        std::lock_guard<std::mutex> lock(hwMtx);
        hwOptions[name] = value;   // applied again after a reconnect
        applyOptionLocked(name, value);
    }
    std::vector<std::string> getAvailableSampleRatesText() override { return SDRPLAY_SAMPLE_RATES_TXT; }
    std::vector<uint32_t> getAvailableSampleRatesValues() override { return SDRPLAY_SAMPLE_RATES; }

private:
    // Writes one hardware option into the device parameters (and sends it to the radio when streaming)
    void applyOptionLocked(const std::string& name, int value) {
    // Guard against editing an uninitialised structure
    if (!deviceParams) return;

    if (name == "lna_state") {   // the LNA state used with a fixed gain (strong signals: overload without it)
        lnaState = std::clamp(value, 0, 27);
        if (gainDb != -1) applyGainLocked();
        return;
    }
    if (name == "ppm") {   // frequency correction of the reference oscillator
        deviceParams->devParams->ppm = (double)value;
        if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Dev_Ppm, sdrplay_api_Update_Ext1_None);
        return;
    }
    if (name == "antenna") {
        if (currentDevice.hwVer == SDRPLAY_RSPdx_ID || currentDevice.hwVer == SDRPLAY_RSPdxR2_ID) {
            if (value == 0) deviceParams->devParams->rspDxParams.antennaSel = sdrplay_api_RspDx_ANTENNA_A;
            else if (value == 1) deviceParams->devParams->rspDxParams.antennaSel = sdrplay_api_RspDx_ANTENNA_B;
            else if (value == 2) deviceParams->devParams->rspDxParams.antennaSel = sdrplay_api_RspDx_ANTENNA_C;
            
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_None, sdrplay_api_Update_RspDx_AntennaControl);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSP2_ID) {
            if (value == 0) deviceParams->rxChannelA->rsp2TunerParams.antennaSel = sdrplay_api_Rsp2_ANTENNA_A;
            else if (value == 1) deviceParams->rxChannelA->rsp2TunerParams.antennaSel = sdrplay_api_Rsp2_ANTENNA_B;
            
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Rsp2_AntennaControl, sdrplay_api_Update_Ext1_None);
        }
    }
    else if (name == "bias_t") {
        if (currentDevice.hwVer == SDRPLAY_RSP1A_ID || currentDevice.hwVer == SDRPLAY_RSP1B_ID) {
            deviceParams->rxChannelA->rsp1aTunerParams.biasTEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Rsp1a_BiasTControl, sdrplay_api_Update_Ext1_None);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSP2_ID) {
            deviceParams->rxChannelA->rsp2TunerParams.biasTEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Rsp2_BiasTControl, sdrplay_api_Update_Ext1_None);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSPduo_ID) {
            deviceParams->rxChannelA->rspDuoTunerParams.biasTEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_RspDuo_BiasTControl, sdrplay_api_Update_Ext1_None);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSPdx_ID || currentDevice.hwVer == SDRPLAY_RSPdxR2_ID) {
            deviceParams->devParams->rspDxParams.biasTEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_None, sdrplay_api_Update_RspDx_BiasTControl);
        }
    }
    else if (name == "fm_notch") {
        if (currentDevice.hwVer == SDRPLAY_RSP1A_ID || currentDevice.hwVer == SDRPLAY_RSP1B_ID) {
            deviceParams->devParams->rsp1aParams.rfNotchEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Rsp1a_RfNotchControl, sdrplay_api_Update_Ext1_None);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSP2_ID) {
            deviceParams->rxChannelA->rsp2TunerParams.rfNotchEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_Rsp2_RfNotchControl, sdrplay_api_Update_Ext1_None);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSPduo_ID) {
            deviceParams->rxChannelA->rspDuoTunerParams.rfNotchEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_RspDuo_RfNotchControl, sdrplay_api_Update_Ext1_None);
        }
        else if (currentDevice.hwVer == SDRPLAY_RSPdx_ID || currentDevice.hwVer == SDRPLAY_RSPdxR2_ID) {
            deviceParams->devParams->rspDxParams.rfNotchEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_None, sdrplay_api_Update_RspDx_RfNotchControl);
        }
    }
    else if (name == "mw_notch") {
        // Only the RSPduo exposes this particular switch in the API 3.x structures.
        if (currentDevice.hwVer == SDRPLAY_RSPduo_ID) {
            deviceParams->rxChannelA->rspDuoTunerParams.tuner1AmNotchEnable = value ? 1 : 0;
            if (running) sdrplay_api_Update(currentDevice.dev, sdrplay_api_Tuner_A, sdrplay_api_Update_RspDuo_Tuner1AmNotchControl, sdrplay_api_Update_Ext1_None);
        }
    }
}
};
std::atomic<int> SdrPlaySource::activeInstances{0};
std::mutex SdrPlaySource::apiMtx;

#else
class SdrPlaySource : public IQSource {
public: 
    static std::vector<SDRDeviceItem> getDeviceList() { return {}; }
    bool open(std::string id, uint32_t r = 0) override { showPopup("Feature Not Available", "Run ./scripts/build.sh and enable SDRPlay."); return false; } void close() override {} void start() override {} void stop() override {} int read(Complex* b, int c) override { return 0; } double getSampleRate() override { return 2000000; } bool isHardware() override { return true; } 
};
#endif
// --- SOUND CARD / LINE-IN SOURCE ---
class AudioCaptureSource : public IQSource {
    ma_context context;
    ma_device device;
    bool contextReady = false;
    bool isInitialized = false;
    RingBuffer<Complex> ringBuffer;
    uint32_t sampleRate = 48000;
    std::atomic<bool> running{false};
    std::vector<Complex> scratch; // only touched from the audio callback thread

    static void data_callback(ma_device* pDevice, void* pOutput, const void* pInput, ma_uint32 frameCount) {
        (void)pOutput;
        AudioCaptureSource* src = (AudioCaptureSource*)pDevice->pUserData;
        if (!src || !src->running || !pInput || frameCount == 0) return;

        // Keep latency bounded: if the DSP thread is not keeping up (or the capture clock
        // runs slightly faster than the playback clock), drop input instead of growing forever.
        if (src->ringBuffer.available() + frameCount > (size_t)(src->sampleRate / 2)) return;

        const float* in = (const float*)pInput;
        int channels = (int)pDevice->capture.channels;
        if (channels < 1) channels = 1;

        if (src->scratch.size() < frameCount) src->scratch.resize(frameCount);

        for (ma_uint32 i = 0; i < frameCount; i++) {
            // Mix all channels down to mono
            float mono = 0.0f;
            for (int c = 0; c < channels; c++) mono += in[i * channels + c];
            mono /= (float)channels;

            // Audio goes into the real part (I). Imaginary part (Q) = 0
            src->scratch[i] = Complex(mono, 0.0);
        }
        src->ringBuffer.push(src->scratch.data(), frameCount);
    }

public:
    AudioCaptureSource() : ringBuffer(262144) {
        contextReady = (ma_context_init(NULL, 0, NULL, &context) == MA_SUCCESS);
    }

    ~AudioCaptureSource() {
        close();
        if (contextReady) ma_context_uninit(&context);
    }

    static std::vector<SDRDeviceItem> getDeviceList() {
        std::vector<SDRDeviceItem> list;
        ma_context ctx;
        if (ma_context_init(NULL, 0, NULL, &ctx) == MA_SUCCESS) {
            ma_device_info* pPlaybackInfos;
            ma_uint32 playbackCount;
            ma_device_info* pCaptureInfos;
            ma_uint32 captureCount;

            if (ma_context_get_devices(&ctx, &pPlaybackInfos, &playbackCount, &pCaptureInfos, &captureCount) == MA_SUCCESS) {
                for (ma_uint32 i = 0; i < captureCount; i++) {
                    SDRDeviceItem item;
                    item.name = pCaptureInfos[i].name;
                    item.id = std::to_string(i); // The index is used as the ID
                    list.push_back(item);
                }
            }
            ma_context_uninit(&ctx);
        }
        return list;
    }

    bool open(std::string id, uint32_t requestedRate = 0) override {
        close();
        if (!contextReady) return false;
        sampleRate = (requestedRate > 0) ? requestedRate : 48000;

        ma_device_config config = ma_device_config_init(ma_device_type_capture);
        config.capture.format = ma_format_f32;
        config.capture.channels = 2; // Always request 2 channels and mix down to mono manually
        config.sampleRate = sampleRate;
        config.dataCallback = data_callback;
        config.pUserData = this;

        int devIdx = -1;
        try { devIdx = std::stoi(id); } catch(...) {}

        if (devIdx >= 0) {
            ma_device_info* pPlaybackInfos;
            ma_uint32 playbackCount;
            ma_device_info* pCaptureInfos;
            ma_uint32 captureCount;
            if (ma_context_get_devices(&context, &pPlaybackInfos, &playbackCount, &pCaptureInfos, &captureCount) == MA_SUCCESS) {
                if (devIdx < (int)captureCount) {
                    config.capture.pDeviceID = &pCaptureInfos[devIdx].id;
                } else {
                    return false; // device list changed since it was enumerated
                }
            }
        }

        if (ma_device_init(&context, &config, &device) != MA_SUCCESS) {
            // Some devices refuse stereo capture (e.g. mono-only microphones). Retry with mono.
            config.capture.channels = 1;
            if (ma_device_init(&context, &config, &device) != MA_SUCCESS) return false;
        }
        ringBuffer.clear();
        isInitialized = true;
        return true;
    }

    void close() override {
        stop();
        if (isInitialized) {
            ma_device_uninit(&device);
            isInitialized = false;
        }
    }

    void start() override {
        if (isInitialized && !running) {
            ringBuffer.clear(); // never play back stale audio captured before the pause
            running = true;
            if (ma_device_start(&device) != MA_SUCCESS) running = false;
        }
    }

    void stop() override {
        if (isInitialized && running) {
            running = false;
            ma_device_stop(&device);
        }
    }

    int read(Complex* buffer, int count) override { return (int)ringBuffer.pop(buffer, count); }
    double getSampleRate() override { return sampleRate; }

    std::vector<std::string> getAvailableSampleRatesText() override { return {"48.0 kHz"}; }
    bool isAudio() override { return true; }
    std::vector<uint32_t> getAvailableSampleRatesValues() override { return {48000}; }
};

#include "RtlTcpSource.h"
#include "LibMiriSource.h"   // RSPs and clones without the SDRplay API
#include "HackRfSource.h"
