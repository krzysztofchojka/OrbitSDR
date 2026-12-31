#pragma once
// =====================================================================
//  HackRF One and HackRF Pro (also Jawbreaker, rad1o), receive only, with
//  libhackrf (deps/hackrf).
//  Included by IQSources.h.
//
//  Sample rates: the converter has 8 bits and its filters are made for
//  8 MS/s and more, so lower rates are always 8 MS/s or more decimated in
//  software. From a factor of 4 the radio is also tuned a quarter of its
//  sample rate too high and the band shifted back here: the HackRF One's
//  spike in the middle of its band then falls outside the result. At the
//  higher rates the DC offset is measured and subtracted.
//
//  Threads: open() and close() run in the caller, every other call of
//  libhackrf in controlLoop(); the setters only leave a request for it, so
//  the UI never waits for the USB. The samples arrive in libhackrf's own
//  thread, which must not call the library: rxCallback() only takes
//  tuneMtx, never held around a USB call.
//
//  The radio is given back while it isn't needed: when a transmitter of this
//  program wants it (HackRfShare.h; received again after the transmission)
//  and two seconds after stop(), for other programs. start() opens it again.
// =====================================================================

inline const std::vector<uint32_t> HACKRF_SAMPLE_RATES = {
    2000000, 4000000, 5000000, 8000000, 10000000, 12500000, 16000000, 20000000,
    1000000, 500000, 250000, 125000
};
inline const std::vector<std::string> HACKRF_SAMPLE_RATES_TXT = {
    "2.0 MSps", "4.0 MSps", "5.0 MSps", "8.0 MSps", "10.0 MSps", "12.5 MSps", "16.0 MSps", "20.0 MSps",
    "1.0 MSps", "500 kSps", "250 kSps", "125 kSps"
};

#ifdef ENABLE_HACKRF
#include <hackrf.h>
#include <deque>
#include "HackRfShare.h"
#include "HackRfBoard.h"

class HackRfSource : public IQSource {
public:
    static constexpr int LNA_MAX = 40, VGA_MAX = 62;   // steps of 8 and 2 dB

    // One total gain as the two stages: about half each, the LNA (less noise) first
    static void splitGain(int total, int& lna, int& vga) {
        total = std::clamp(total, 0, LNA_MAX + VGA_MAX);
        lna = std::min((total + 8) / 16 * 8, LNA_MAX);
        vga = std::min((total - lna) & ~1, VGA_MAX);
    }

private:
    struct Settings {
        long long freq = 100000000;
        int gainDb = -1;          // total; -1 = AGC
        int lna = -1, vga = -1;   // the stages by hand; either one >= 0 replaces the total and the AGC
        int ppm = 0;
        bool amp = false, biasT = false;
    };

    // --- the requests (guarded by stMtx, never held during a USB call) ---
    std::mutex stMtx;
    std::condition_variable stCv;
    Settings want;
    bool dirty = false, quit = false, wantRunning = false;

    // --- owned by the control thread (by open() / close() while it doesn't run) ---
    hackrf_device* dev = nullptr;
    std::string serial;               // "" = the first one
    RadioFeatures features;           // set by open(), the same as long as the source lives
    HackRfBoard info;
    long long nextTemp = 0;
    bool hasM0State = false;          // the firmware counts the gaps in its stream
    uint32_t gapsSeen = 0;
    long long nextGapCheck = 0, nextAttempt = 0;
    bool streaming = false;           // hackrf_start_rx() was called, hackrf_stop_rx() not yet
    long long idleSince = 0;          // open but not receiving since then
    bool lent = false;                // a transmitter has the radio
    HackRfShare::Holder holder;
    // what the radio runs now (-1: not set yet)
    long long hwFreq = -1;
    int hwLna = -1, hwVga = -1, hwAmp = -1, hwBias = -1;
    std::thread control;

    // --- the stream ---
    RingBuffer<Complex> ringBuffer;
    IQDecimator decimator;            // rxCallback only, reset while nothing streams
    std::vector<float> iqBuf;
    std::vector<Complex> cbBuf;
    SoftGainAgc agc {LNA_MAX + VGA_MAX, 40, -18.0f};   // 8 bits: closer to full scale than a better converter
    double sampleRate = 2000000.0, hwSampleRate = 8000000.0;
    long long loOffset = 0;           // the radio is tuned this much above the wanted frequency
    unsigned rotation = 0;            // of the shift by a quarter of the sample rate
    double dcI = 0.0, dcQ = 0.0;
    bool dcValid = false;
    std::atomic<bool> deliver {false};        // the app wants the samples
    std::atomic<bool> gotSamples {false};
    std::atomic<bool> agcOn {true};
    std::atomic<bool> reconnecting {false};
    std::atomic<int> lnaNow {0}, vgaNow {0};
    std::atomic<long long> lastDataMs {0};
    // Retunes on their way through the USB buffers: after `buffers` more of them, the samples are from `freq`
    struct Tune { long long freq; int buffers; };
    std::mutex tuneMtx;
    std::deque<Tune> tunes;
    std::atomic<long long> samplesRf {100000000};

    static constexpr long long STALL_MS = 3000, RETRY_MS = 3000, IDLE_CLOSE_MS = 2000;
    static constexpr int TUNE_BUFFERS = 2;    // one may be waiting for its callback, one is being filled

    static long long nowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    // Once for the program. No hackrf_exit(): on macOS libusb can wait forever in it when a device
    // leaves the USB at that moment.
    static bool initLibrary() {
        static const bool ok = hackrf_init() == HACKRF_SUCCESS;
        return ok;
    }

    // --------------------------- the samples ----------------------------

    static int rxCallback(hackrf_transfer* t) {
        HackRfSource* self = (HackRfSource*)t->rx_ctx;
        if (t->valid_length > 1) self->receive((const int8_t*)t->buffer, (size_t)t->valid_length / 2);
        return 0;
    }

    void receive(const int8_t* in, size_t count) {
        lastDataMs = nowMs();
        gotSamples = true;

        bool retuned = false;
        {
            std::lock_guard<std::mutex> l(tuneMtx);
            for (Tune& t : tunes) t.buffers--;
            while (!tunes.empty() && tunes.front().buffers < 0) {
                samplesRf = tunes.front().freq;
                tunes.pop_front();
                retuned = true;
            }
            if (retuned) ringBuffer.clear();   // nothing from before
        }
        if (retuned) { decimator.reset(); dcValid = false; }
        if (!deliver) return;

        iqBuf.resize(count * 2);
        for (size_t i = 0; i < count * 2; i++) iqBuf[i] = (float)in[i] * (1.0f / 128.0f);
        agc.analyse(iqBuf.data(), count * 2, hwSampleRate, agcOn);

        cbBuf.resize(count);
        const float* iq = iqBuf.data();
        if (loOffset != 0) {
            // the wanted band is at -rate/4: times 1, j, -1, -j ...
            for (size_t i = 0; i < count; i++) {
                const float a = iq[2 * i], b = iq[2 * i + 1];
                switch ((rotation + i) & 3) {
                    case 0:  cbBuf[i] = Complex(a, b); break;
                    case 1:  cbBuf[i] = Complex(-b, a); break;
                    case 2:  cbBuf[i] = Complex(-a, -b); break;
                    default: cbBuf[i] = Complex(b, -a); break;
                }
            }
            rotation = (unsigned)((rotation + count) & 3);
        } else {
            double sumI = 0.0, sumQ = 0.0;
            for (size_t i = 0; i < count; i++) { sumI += iq[2 * i]; sumQ += iq[2 * i + 1]; }
            const double mI = sumI / (double)count, mQ = sumQ / (double)count;
            const double k = dcValid ? 1.0 - std::exp(-(double)count / (hwSampleRate * 0.3)) : 1.0;
            const double fromI = dcValid ? dcI : mI, fromQ = dcValid ? dcQ : mQ;
            dcI = fromI + k * (mI - fromI);
            dcQ = fromQ + k * (mQ - fromQ);
            dcValid = true;
            // in a ramp from the last estimate to the new one: no step between the buffers
            const double sI = (dcI - fromI) / (double)count, sQ = (dcQ - fromQ) / (double)count;
            for (size_t i = 0; i < count; i++)
                cbBuf[i] = Complex(iq[2 * i] - (fromI + sI * (double)i), iq[2 * i + 1] - (fromQ + sQ * (double)i));
        }
        size_t outCount = 0;
        const Complex* out = decimator.process(cbBuf.data(), count, outCount);
        if (outCount > 0) ringBuffer.push(out, outCount);
    }

    // ---------------------------- the radio -----------------------------

    bool openDevice() {
        if (!initLibrary()) return false;
        if (!HackRfShare::get().acquire(&holder)) return false;   // transmitting
        const int r = hackrf_open_by_serial(serial.empty() ? nullptr : serial.c_str(), &dev);
        if (r != HACKRF_SUCCESS) { dev = nullptr; HackRfShare::get().released(&holder); return false; }
        idleSince = nowMs();
        hwFreq = -1;
        hwLna = hwVga = hwAmp = hwBias = -1;

        // the filter comes after the rate, which sets its own (3/4 of the rate)
        const int f = decimator.getFactor();
        bool ok = hackrf_set_sample_rate(dev, hwSampleRate) == HACKRF_SUCCESS;
        if (f > 1) {
            const double bw = loOffset ? hwSampleRate * 0.875 : sampleRate * 1.25;
            ok = ok && hackrf_set_baseband_filter_bandwidth(dev, hackrf_compute_baseband_filter_bw((uint32_t)bw)) == HACKRF_SUCCESS;
        }
        if (!ok) { closeDevice(); return false; }

        uint8_t board = BOARD_ID_UNDETECTED;
        hackrf_board_id_read(dev, &board);
        if (!control.joinable())   // open(), not a reconnect: the UI reads it
            features.biasT = board == BOARD_ID_HACKRF1_OG || board == BOARD_ID_HACKRF1_R9 || board == BOARD_ID_PRALINE;
        char fw[64] = {0};
        hackrf_version_string_read(dev, fw, sizeof(fw) - 1);
        uint16_t api = 0;
        hackrf_usb_api_version_read(dev, &api);
        hasM0State = api >= 0x0106;
        info.board = board; info.api = api;
        info.prepare(dev);
        nextTemp = 0;
        std::cerr << "[HackRF] " << hackrf_board_id_name((hackrf_board_id)board) << ", firmware " << fw << ": "
                  << (long long)hwSampleRate << " S/s" << std::endl;
        return true;
    }

    void closeDevice() {
        if (!dev) return;
        stopStream();
        hackrf_close(dev);
        dev = nullptr;
        HackRfShare::get().released(&holder);
    }

    void startStream() {
        {
            std::lock_guard<std::mutex> l(tuneMtx);
            if (!tunes.empty()) samplesRf = tunes.back().freq;
            tunes.clear();
        }
        decimator.reset();
        agc.reset();
        dcValid = false;
        rotation = 0;
        gotSamples = false;
        gapsSeen = 0;
        lastDataMs = nextGapCheck = nowMs();
        // the firmware switches the amplifier and the bias-T off when it starts and stops
        hwAmp = hwBias = -1;
        streaming = true;
        if (hackrf_start_rx(dev, rxCallback, this) != HACKRF_SUCCESS)
            std::cerr << "[HackRF] the radio didn't start receiving" << std::endl;   // service() opens it again
    }

    void stopStream() {
        if (!streaming) return;
        hackrf_stop_rx(dev);   // returns after the last callback; the amplifier and the bias-T are off then
        streaming = false;
        idleSince = nowMs();
    }

    void applySettings(const Settings& s) {
        // the radio's oscillator also makes the sample clock, so the offset is off by the same ppm
        const long long hz = std::max(0LL, std::llround((double)s.freq / (1.0 + s.ppm * 1e-6)) + loOffset);
        if (hz != hwFreq) {
            hwFreq = hz;   // a refused frequency is not sent again and again
            if (hackrf_set_freq(dev, (uint64_t)hz) == HACKRF_SUCCESS) {
                std::lock_guard<std::mutex> l(tuneMtx);
                if (streaming) tunes.push_back({s.freq, TUNE_BUFFERS});
                else { tunes.clear(); samplesRf = s.freq; }
            } else std::cerr << "[HackRF] the radio refused " << s.freq << " Hz" << std::endl;
        }

        const bool stages = s.lna >= 0 || s.vga >= 0;
        agcOn = !stages && s.gainDb < 0;
        int lna, vga;
        if (stages) {
            lna = std::clamp(s.lna < 0 ? 16 : s.lna, 0, LNA_MAX) & ~7;
            vga = std::clamp(s.vga < 0 ? 16 : s.vga, 0, VGA_MAX) & ~1;
        } else splitGain(s.gainDb < 0 ? agc.gainDb.load() : s.gainDb, lna, vga);
        if (lna != hwLna) { hackrf_set_lna_gain(dev, (uint32_t)lna); hwLna = lna; lnaNow = lna; }
        if (vga != hwVga) { hackrf_set_vga_gain(dev, (uint32_t)vga); hwVga = vga; vgaNow = vga; }

        if (!streaming) return;   // no antenna power while nothing is received
        // Some HackRF firmware (seen on a non-GSG Pro) latches the amplifier / antenna-port (bias-T)
        // enable one write behind - each control transfer applies the PREVIOUS value, so a single
        // write leaves the port one toggle out of step. Writing the wanted value twice makes it
        // take effect at once; on well-behaved firmware the second write is a harmless no-op.
        if ((int)s.amp != hwAmp) { hackrf_set_amp_enable(dev, s.amp ? 1 : 0); hackrf_set_amp_enable(dev, s.amp ? 1 : 0); hwAmp = s.amp; }
        const bool bias = s.biasT && features.biasT;
        if ((int)bias != hwBias) { hackrf_set_antenna_enable(dev, bias ? 1 : 0); hackrf_set_antenna_enable(dev, bias ? 1 : 0); hwBias = bias; }
    }

    // The gaps in the stream (the computer or the USB was too slow): the firmware counts them, not their length
    void checkGaps(long long t) {
        if (!hasM0State || t < nextGapCheck) return;
        nextGapCheck = t + 1000;
        hackrf_m0_state st;
        if (hackrf_get_m0_state(dev, &st) != HACKRF_SUCCESS) return;
        if (st.num_shortfalls > gapsSeen)
            std::cerr << "[HackRF] " << (st.num_shortfalls - gapsSeen) << " gap(s) in the samples, the longest "
                      << st.longest_shortfall / 2 << " samples: the USB can't keep up with this sample rate" << std::endl;
        gapsSeen = st.num_shortfalls;
    }

    void service(const Settings& s, bool run) {
        const long long t = nowMs();
        if (HackRfShare::get().claimed(serial)) {   // a transmitter needs the radio
            closeDevice();
            lent = true;
            reconnecting = false;
            return;
        }
        if (lent) { lent = false; nextAttempt = 0; }
        if (run && dev && streaming && (hackrf_is_streaming(dev) != HACKRF_TRUE || t - lastDataMs > STALL_MS)) {
            std::cerr << "[HackRF] no data from the radio, reconnecting..." << std::endl;
            reconnecting = true;
            closeDevice();
            nextAttempt = nowMs() + 500;
            return;
        }
        if (!dev) {
            if (!run) { reconnecting = false; return; }
            if (t < nextAttempt) return;
            const bool ok = openDevice();
            nextAttempt = nowMs() + RETRY_MS;
            if (!ok) { reconnecting = !HackRfShare::get().claimed(serial); return; }
        }
        if (!run && !streaming && t - idleSince > IDLE_CLOSE_MS) { closeDevice(); return; }
        applySettings(s);
        if (run && !streaming) {
            startStream();
            applySettings(s);   // what the start switched off
        } else if (!run && streaming) stopStream();
        if (streaming) checkGaps(t);
        if (streaming && t >= nextTemp) { nextTemp = t + 2000; HackRfShare::get().temperature(info.temperature(dev)); }
        if (!run || gotSamples) reconnecting = false;
    }

    void controlLoop() {
        std::unique_lock<std::mutex> lk(stMtx);
        while (!quit) {
            stCv.wait_for(lk, std::chrono::milliseconds(50), [&] { return quit || dirty; });
            if (quit) break;
            const Settings s = want;
            const bool run = wantRunning;
            dirty = false;
            lk.unlock();
            service(s, run);
            lk.lock();
        }
    }

    template <class F> void request(F change) {
        { std::lock_guard<std::mutex> lk(stMtx); change(); dirty = true; }
        stCv.notify_all();
    }

public:
    HackRfSource() : ringBuffer(8 * 1024 * 1024) {
        holder.wake = [this] { { std::lock_guard<std::mutex> lk(stMtx); dirty = true; } stCv.notify_all(); };
    }
    ~HackRfSource() { close(); }

    static std::vector<SDRDeviceItem> getDeviceList() {
        std::vector<SDRDeviceItem> list;
        if (!initLibrary()) return list;
        hackrf_device_list_t* l = hackrf_device_list();
        if (!l) return list;
        for (int i = 0; i < l->devicecount; i++) {
            SDRDeviceItem item;
            // the HackRF One and the Pro have the same USB id
            item.name = l->usb_board_ids[i] == USB_BOARD_ID_JAWBREAKER ? "Jawbreaker"
                      : l->usb_board_ids[i] == USB_BOARD_ID_RAD1O ? "rad1o" : "HackRF";
            if (l->serial_numbers[i]) item.id = l->serial_numbers[i];
            // the serial number starts with zeros, its end tells two apart
            if (!item.id.empty()) item.name += " " + item.id.substr(item.id.size() > 8 ? item.id.size() - 8 : 0);
            list.push_back(item);
        }
        hackrf_device_list_free(l);
        return list;
    }

    bool open(std::string id, uint32_t requestedRate = 0) override {
        close();
        const uint32_t rate = requestedRate == 0 ? 2000000 : std::clamp<uint32_t>(requestedRate, 100000, 20000000);
        serial = holder.serial = id;
        int factor = 1;
        while ((double)rate * factor < 8000000.0) factor *= 2;
        decimator.setFactor(factor);
        sampleRate = rate;
        hwSampleRate = (double)rate * factor;
        loOffset = factor >= 4 ? std::llround(hwSampleRate / 4.0) : 0;
        agc.gainDb = agc.startDb;
        lent = false;
        HackRfShare::get().add(&holder);
        if (!openDevice()) { HackRfShare::get().remove(&holder); return false; }
        want = Settings();
        want.freq = samplesRf;
        quit = false;
        dirty = false;   // the first settings go with the first request or the first pass
        control = std::thread(&HackRfSource::controlLoop, this);
        return true;
    }

    void close() override {
        deliver = false;
        { std::lock_guard<std::mutex> lk(stMtx); quit = true; wantRunning = false; }
        stCv.notify_all();
        if (control.joinable()) control.join();
        closeDevice();
        HackRfShare::get().remove(&holder);
        reconnecting = false;
    }

    void start() override {
        if (deliver) return;
        ringBuffer.clear();   // nothing left over from before the pause
        deliver = true;
        request([&] { wantRunning = true; });
    }
    void stop() override {
        deliver = false;
        request([&] { wantRunning = false; });
    }

    int read(Complex* buffer, int count) override { return (int)ringBuffer.pop(buffer, count); }
    double getSampleRate() override { return sampleRate; }
    bool isHardware() override { return true; }
    float getAutoGainDb() override { return agcOn ? (float)(lnaNow + vgaNow) : -1.0f; }
    float getOverloadFraction() override { return deliver ? agc.overload.load() : 0.0f; }
    bool isReconnecting() override { return reconnecting; }
    void setBurstAgc(bool on) override { agc.burstMode = on; }
    long long samplesCenterHz() override { return samplesRf; }
    bool getFeatures(RadioFeatures& f) override { f = features; return true; }
    bool getGainStages(int& lna, int& vga) override { lna = lnaNow; vga = vgaNow; return true; }

    void setCenterFrequency(long long hz) override { request([&] { want.freq = hz; }); }
    void setGain(int db) override { request([&] { want.gainDb = db; }); }
    void setHardwareOption(std::string name, int value) override {
        request([&] {
            if (name == "lna_gain") want.lna = value;        // -1: not by hand
            else if (name == "vga_gain") want.vga = value;
            else if (name == "amp") want.amp = value != 0;
            else if (name == "bias_t") want.biasT = value != 0;
            else if (name == "ppm") want.ppm = std::clamp(value, -1000, 1000);
        });
    }
    std::vector<std::string> getAvailableSampleRatesText() override { return HACKRF_SAMPLE_RATES_TXT; }
    std::vector<uint32_t> getAvailableSampleRatesValues() override { return HACKRF_SAMPLE_RATES; }
};

#else
class HackRfSource : public IQSource {   // built without libhackrf (scripts/hackrf.sh)
public:
    static constexpr int LNA_MAX = 40, VGA_MAX = 62;
    static std::vector<SDRDeviceItem> getDeviceList() { return {}; }
    bool open(std::string, uint32_t = 0) override { return false; }
    void close() override {}
    void start() override {}
    void stop() override {}
    int read(Complex*, int) override { return 0; }
    double getSampleRate() override { return 2000000; }
    bool isHardware() override { return true; }
};
#endif
