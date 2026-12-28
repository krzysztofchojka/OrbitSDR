#pragma once
// =====================================================================
//  "LibMiriSDR (SDRPlay)": every SDRplay RSP, their clones and other MSi2500 /
//  MSi001 receivers with the open source driver libmirisdr-6
//  (deps/libmirisdr-6): no SDRplay API to install, no service. The classic
//  API is SdrPlaySource.
//  Included by IQSources.h.
//
//  Threads: libmirisdr wants all its control calls from one thread at a
//  time. open() and close() run in the caller, everything in between in
//  controlLoop(); the setters only leave a request for it, so the UI never
//  waits for the USB. The samples arrive in streamThread (inside
//  mirisdr_read_async), and also in the control thread while it makes a USB
//  request: the callback therefore takes no lock that is held around one.
//
//  The library loads its own firmware into the receiver's RAM when it opens
//  it. Nothing is written to the EEPROM, and the receiver goes back to its
//  ROM when it is closed (MIRISDR_OPEN_ROM_ON_CLOSE), so the SDRplay API can
//  use the same receiver again afterwards.
// =====================================================================

#ifdef ENABLE_MIRISDR
#include <mirisdr.h>
#ifdef __APPLE__
#include <libusb.h>
#endif

// AGC in software: the chips have none. Works on ~50 ms windows, keeps the samples around
// -28 dBFS (14 bits: plenty above the quantisation noise, and room for a new strong signal).
class LibMiriAgc {
public:
    static constexpr int MIN_DB = 0, MAX_DB = 100, START_DB = 50;
    std::atomic<int> gainDb {START_DB};          // the gain it wants
    std::atomic<bool> burstMode {false};         // see RtlSoftAgc: judge the noise floor, not the packets
    std::atomic<float> overload {0.0f};          // smoothed fraction of clipped samples

    void reset() { n = clipped = 0; sum = 0.0; holdoff = 2; winCount = 0; overload = 0.0f; }

    // interleaved I/Q, full scale 1.0
    void analyse(const float* iq, size_t values, double rate, bool enabled) {
        for (size_t i = 0; i < values; i++) {
            const float v = iq[i];
            if (v >= CLIP || v <= -CLIP) clipped++;
            sum += (double)v * v;
        }
        n += values;
        if ((double)n < rate * 2.0 * 0.05) return;
        const float clipFrac = (float)((double)clipped / (double)n);
        const float rmsDb = (float)(10.0 * std::log10(sum / (double)n * 2.0 + 1e-12));   // a full scale carrier = 0 dBFS
        n = clipped = 0; sum = 0.0;
        overload = 0.7f * overload.load() + 0.3f * clipFrac;
        if (!enabled) { winCount = 0; return; }
        if (holdoff > 0) { holdoff--; return; }

        float level = rmsDb, clip = clipFrac;
        if (burstMode) {   // the quietest window of a second
            if (winCount == 0 || rmsDb < winRms) { winRms = rmsDb; winClip = clipFrac; }
            if (++winCount < BURST_WINDOWS) return;
            level = winRms; clip = winClip;
        }
        winCount = 0;

        int step = 0;
        const float err = level - TARGET_DB;
        if (clip > 0.0001f) step = -std::max(clip > 0.01f ? 12 : 6, (int)std::min(err, 20.0f));
        else if (err > DEADBAND_DB) step = -(int)std::min(err, 12.0f);
        else if (err < -DEADBAND_DB) step = (int)std::min(-err * 0.5f, 6.0f);
        const int next = std::clamp(gainDb.load() + step, MIN_DB, MAX_DB);
        if (next == gainDb) return;
        gainDb = next;
        holdoff = 3;   // the control thread's delay, and samples still on their way
    }

private:
    static constexpr float CLIP = 0.985f;   // the 8-bit format (10 MS/s) ends at 127/128
    static constexpr float TARGET_DB = -28.0f, DEADBAND_DB = 6.0f;
    static constexpr int BURST_WINDOWS = 20;
    size_t n = 0, clipped = 0;
    double sum = 0.0;
    int holdoff = 2, winCount = 0;
    float winRms = 0.0f, winClip = 0.0f;
};

class LibMiriSource : public IQSource {
    struct Settings {
        long long freq = 100000000;
        int gainDb = -1;          // -1 = AGC
        int ppm = 0, antenna = 0, attenuator = 0;   // antenna: index into `inputs`; attenuator: dB
        bool biasT = false, fmNotch = false, dabNotch = false, directSampling = false, refOut = false, portTie = false;
        bool sameTune(const Settings& o) const {
            return freq == o.freq && ppm == o.ppm && antenna == o.antenna && attenuator == o.attenuator &&
                   biasT == o.biasT && fmNotch == o.fmNotch && dabNotch == o.dabNotch &&
                   directSampling == o.directSampling && refOut == o.refOut && portTie == o.portTie;
        }
    };
    struct Input { std::string name; int tuner, antenna; };   // what the antenna list offers

    // --- the requests (guarded by stMtx, never held during a USB call) ---
    std::mutex stMtx;
    std::condition_variable stCv;
    Settings want;
    bool dirty = false, quit = false, wantRunning = false;

    // --- owned by the control thread (by open() / close() while it doesn't run) ---
    mirisdr_dev_t* dev = nullptr;
    mirisdr_frontend_caps_t caps[2] {};   // of each tuner (two on the RSPduo)
    int tuners = 1;
    int streamTuner = 0;              // the tuner the stream takes
    std::vector<Input> inputs;        // set by open(), the same as long as the source lives
    RadioFeatures features;           // as above
    std::string port;                 // the USB port, "1:3": clones often have no serial number, or all the same
    Settings applied;
    bool tuned = false;               // `applied` is what the receiver runs
    int appliedGain = -1;
    bool useBulk = false;
    long long nextAttempt = 0;
    std::thread control, streamThread;

    // --- the stream ---
    RingBuffer<Complex> ringBuffer;
    IQDecimator decimator;            // stream callback only, reset while nothing streams
    std::vector<Complex> cbBuf;
    LibMiriAgc agc;
    double sampleRate = 2000000.0, hwSampleRate = 2000000.0;
    uint32_t hwRateWanted = 2000000;
    std::atomic<bool> deliver {false};        // the app wants the samples
    std::atomic<bool> streamStop {false};     // the control thread ends the stream
    std::atomic<bool> streamEnded {true};     // mirisdr_read_async() has returned
    std::atomic<bool> gotSamples {false};
    std::atomic<bool> agcOn {true};
    std::atomic<bool> reconnecting {false};
    std::atomic<long long> lastDataMs {0}, dropped {0};
    // for samplesCenterHz(): the frequency asked for, and the one of the samples in the ring
    std::atomic<long long> requestedRf {100000000}, samplesRf {100000000};
    std::atomic<bool> tuneEvent {false};      // the stream says: from here on the new frequency
    double samplesSinceRequest = 0.0;

    static constexpr long long STALL_MS = 3000, RETRY_MS = 3000;

    static long long nowMs() {
        return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static void eventCallback(const mirisdr_stream_event_t* ev, void* ctx) {
        if (ev->events & MIRISDR_EVENT_TUNE) ((LibMiriSource*)ctx)->tuneEvent = true;
    }

    static void streamCallback(unsigned char* data, uint32_t len, void* ctx) {
        LibMiriSource* self = (LibMiriSource*)ctx;
        if (self->streamStop) { mirisdr_cancel_async(self->dev); return; }
        self->lastDataMs = nowMs();
        self->gotSamples = true;
        mirisdr_buffer_info_t info;
        if (mirisdr_get_buffer_info(self->dev, &info) == 0) {
            if (info.type != MIRISDR_SAMPLE_F32) return;   // baseband output is always float
            if (info.gap_samples) self->dropped += (long long)info.gap_samples;
        }
        const bool event = self->tuneEvent.exchange(false);
        if (!self->deliver) return;

        const float* iq = (const float*)data;
        const size_t count = len / (2 * sizeof(float));
        self->agc.analyse(iq, count * 2, self->hwSampleRate, self->agcOn);

        // a retune: samples from before it go (after 0.3 s even if the stream didn't tell)
        const long long rf = self->requestedRf;
        if (rf != self->samplesRf) {
            self->samplesSinceRequest += (double)count;
            if (event || self->samplesSinceRequest > self->hwSampleRate * 0.3) {
                self->ringBuffer.clear();
                self->decimator.reset();
                self->samplesRf = rf;
                self->samplesSinceRequest = 0.0;
                return;   // this buffer may still begin on the old frequency
            }
        } else self->samplesSinceRequest = 0.0;

        auto& buf = self->cbBuf;
        buf.resize(count);
        for (size_t i = 0; i < count; i++) buf[i] = Complex(iq[2 * i], iq[2 * i + 1]);
        size_t outCount = 0;
        const Complex* out = self->decimator.process(buf.data(), count, outCount);
        if (outCount > 0) self->ringBuffer.push(out, outCount);
    }

    // macOS: libusb stops its hotplug thread when the last context is closed, and waits forever if a
    // device leaves the USB at that moment. libmirisdr does just that: it closes its context right after
    // it restarted the receiver with the new firmware. One context kept open avoids it.
    static void keepLibusb() {
#ifdef __APPLE__
        static libusb_context* ctx = [] { libusb_context* c = nullptr; libusb_init(&c); return c; }();
        (void)ctx;
#endif
    }

    // A receiver left with SDRplay's firmware may not answer at first: the library then resets it (over a
    // second goes by), it comes back on the USB as a new device, and an open a few seconds later gets it.
    // One that is in use or gone fails sooner, and is not tried again.
    bool openRetry() {
        for (int attempt = 0; attempt < 3; attempt++) {
            if (attempt) std::this_thread::sleep_for(std::chrono::milliseconds(3000));
            const long long t0 = nowMs();
            if (openDevice()) return true;
            if (nowMs() - t0 < 900) return false;
        }
        return false;
    }

    bool openDevice() {
        keepLibusb();
        mirisdr_open_config_t cfg;
        mirisdr_open_config_default(&cfg);
        cfg.usb_port = port.empty() ? nullptr : port.c_str();   // none: the first receiver
        cfg.flags = MIRISDR_OPEN_ROM_ON_CLOSE;
        if (mirisdr_open_ex(&dev, &cfg) < 0) { dev = nullptr; return false; }

        tuners = std::clamp(mirisdr_get_tuner_count(dev), 1, 2);
        streamTuner = 0;
        mirisdr_stream_result_t sr;
        bool ok = setStream(0, &sr);
        for (int t = 0; t < tuners; t++) ok = ok && mirisdr_get_frontend_caps(dev, t, &caps[t]) >= 0;
        if (!ok) { closeDevice(); return false; }
        hwSampleRate = (double)sr.rate;
        mirisdr_set_stream_events(dev, eventCallback, this);
        tuned = false;
        appliedGain = -1;
        const char* board = mirisdr_get_board_name(dev);
        std::cerr << "[LibMiriSDR] " << (board ? board : "receiver") << ": " << sr.rate << " S/s, " << sr.bits << " bits" << std::endl;
        return true;
    }

    bool setStream(int tuner, mirisdr_stream_result_t* res) {
        mirisdr_stream_config_t sc;
        mirisdr_stream_config_default(&sc);
        sc.rate = hwRateWanted;
        sc.baseband = 1;                             // complex float
        sc.transfer = useBulk ? "BULK" : nullptr;    // else the platform's default
        sc.tuners = 1 << tuner;
        if (mirisdr_set_stream(dev, &sc, res) < 0) return false;
        streamTuner = tuner;
        return true;
    }

    // What this board offers, for the UI
    void readFeatures() {
        inputs.clear();
        features = RadioFeatures();
        static const char* ports[] = {"Antenna A", "Antenna B", "Antenna C"};
        for (int t = 0; t < tuners; t++) {
            const mirisdr_frontend_caps_t& c = caps[t];
            for (int a = MIRISDR_ANTENNA_A; a <= MIRISDR_ANTENNA_C; a++) {
                if (!(c.antennas & (1u << a))) continue;
                const bool hiz = a == c.antenna_hiz;
                std::string name = tuners > 1 ? "Tuner " + std::to_string(t + 1) + (hiz ? " Hi-Z" : " 50 ohm")
                                              : hiz ? std::string("Hi-Z") : std::string(ports[a]);
                if (hiz) name += " (below 30 MHz)";
                inputs.push_back({name, t, a});
            }
            features.biasT |= c.bias != 0;
            features.fmNotch |= (c.notches & (MIRISDR_NOTCH_FM | MIRISDR_NOTCH_MW)) != 0;
            features.dabNotch |= (c.notches & MIRISDR_NOTCH_DAB) != 0;
            features.directSampling |= c.direct_sampling != 0;
            features.refOut |= (c.flags & MIRISDR_FRONTEND_REF_OUT) != 0;
            features.portTie |= (c.flags & MIRISDR_FRONTEND_PORT_TIE) != 0;
        }
        if (inputs.empty()) inputs.push_back({"Antenna A", 0, MIRISDR_ANTENNA_A});
        for (const Input& in : inputs) features.antennas.push_back(in.name);
        for (int i = 0; i < std::min(caps[0].attenuator_count, (int)MIRISDR_ATTENUATOR_MAX); i++)
            features.attenuatorDb.push_back(caps[0].attenuator[i]);
    }

    void closeDevice() {
        if (dev) mirisdr_close(dev);   // bias-T, amplifier and notches off, back to the ROM
        dev = nullptr;
    }

    void startStream() {
        streamStop = false;
        streamEnded = false;
        gotSamples = false;
        tuneEvent = false;
        samplesSinceRequest = 0.0;
        samplesRf = requestedRf.load();
        decimator.reset();
        agc.reset();
        lastDataMs = nowMs();
        streamThread = std::thread([this] {
            mirisdr_read_async(dev, streamCallback, this, 0, 0);
            streamEnded = true;
        });
    }

    void stopStream() {
        if (!streamThread.joinable()) return;
        streamStop = true;
        // a cancel made before mirisdr_read_async() is entered is lost: ask until it has ended
        while (!streamEnded) {
            mirisdr_cancel_async(dev);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        streamThread.join();
    }

    void applySettings(const Settings& s) {
        const int gain = s.gainDb < 0 ? agc.gainDb.load() : std::clamp(s.gainDb, 0, LibMiriAgc::MAX_DB);
        agcOn = s.gainDb < 0;
        if (!tuned || !s.sameTune(applied)) {
            applied = s;
            tuned = true;      // a refused tune is not sent again and again
            const Input& in = inputs[std::clamp(s.antenna, 0, (int)inputs.size() - 1)];
            if (in.tuner != streamTuner) {   // the RSPduo's other tuner: the stream restarts with it
                if (!setStream(in.tuner, nullptr)) return;
                appliedGain = -1;
            }
            const mirisdr_frontend_caps_t& c = caps[in.tuner];
            mirisdr_tune_config_t tc;
            if (mirisdr_get_tune(dev, in.tuner, &tc, nullptr) < 0) return;
            // the library has no ppm correction: ask for the frequency that lands on the right one
            const double hz = (double)s.freq / (1.0 + s.ppm * 1e-6);
            tc.frequency = (uint32_t)std::clamp(std::llround(hz), 0LL, 4294967295LL);
            tc.if_freq = 0;
            tc.bandwidth = 0;  // from the sample rate
            tc.dc_removal = MIRISDR_DC_ON;
            tc.gain.mode = MIRISDR_GAIN_TOTAL;
            tc.gain.total = gain;
            // only what the board has: the library refuses the whole tune otherwise
            tc.frontend.bias = (s.biasT && c.bias) ? 1 : 0;
            tc.frontend.notch = ((s.fmNotch ? (MIRISDR_NOTCH_FM | MIRISDR_NOTCH_MW) : 0) |
                                 (s.dabNotch ? MIRISDR_NOTCH_DAB : 0)) & c.notches;
            tc.frontend.attenuator = c.attenuator_count > 1 ? s.attenuator : 0;
            tc.frontend.flags = ((s.refOut ? MIRISDR_FRONTEND_REF_OUT : 0) | (s.portTie ? MIRISDR_FRONTEND_PORT_TIE : 0)) & c.flags;
            // The Hi-Z inputs end at 30 MHz: above it the 50 ohm port of the same tuner
            tc.frontend.antenna = (in.antenna == c.antenna_hiz && tc.frequency >= 30000000) ? MIRISDR_ANTENNA_A : in.antenna;
            // past the tuner, straight to the converter: up to 2 MHz of band, so not at the wide rates
            tc.frontend.direct_sampling = (s.directSampling && c.direct_sampling && hwRateWanted <= 2400000) ? MIRISDR_DS_ON : MIRISDR_DS_OFF;
            requestedRf = s.freq;
            if (mirisdr_tune(dev, in.tuner, &tc, nullptr) < 0) {
                std::cerr << "[LibMiriSDR] the receiver refused " << s.freq << " Hz" << std::endl;
                requestedRf = samplesRf.load();
            } else {
                appliedGain = gain;
                if (streamEnded) samplesRf = s.freq;
            }
        }
        if (gain != appliedGain) {
            mirisdr_set_tuner_gain(dev, gain);
            appliedGain = gain;
        }
    }

    void service(const Settings& s, bool run) {
        const long long t = nowMs();
        if (run && dev && streamThread.joinable() && (streamEnded || t - lastDataMs > STALL_MS)) {
            std::cerr << "[LibMiriSDR] no data from the receiver, reconnecting..." << std::endl;
            reconnecting = true;
            const bool never = !gotSamples;
            stopStream();
            closeDevice();
            if (never) useBulk = !useBulk;   // isochronous transfers don't work everywhere (hubs)
            nextAttempt = nowMs() + 500;
            return;
        }
        if (!dev) {
            if (!run) { reconnecting = false; return; }
            if (t < nextAttempt) return;
            const bool ok = openDevice();
            nextAttempt = nowMs() + RETRY_MS;
            if (!ok) return;
        }
        applySettings(s);
        if (run && !streamThread.joinable()) startStream();
        else if (!run && streamThread.joinable()) stopStream();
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
    LibMiriSource() : ringBuffer(8 * 1024 * 1024) {}
    ~LibMiriSource() { close(); }

    // Only looks at the USB: opens no receiver, so one in use (here, or through the SDRplay API) isn't disturbed
    static std::vector<SDRDeviceItem> getDeviceList() {
        keepLibusb();
        std::vector<SDRDeviceItem> list;
        const uint32_t count = mirisdr_get_device_count();
        for (uint32_t i = 0; i < count; i++) {
            char usbPort[64] = {0};
            if (mirisdr_get_device_port(i, usbPort, sizeof(usbPort), nullptr, 0) < 0) continue;
            SDRDeviceItem item;
            item.name = mirisdr_get_device_name(i);
            if (item.name.rfind("SDRplay ", 0) == 0) item.name.erase(0, 8);   // the list is narrow, and the port tells two apart
            item.name += std::string(" USB ") + usbPort;
            item.id = usbPort;
            list.push_back(item);
        }
        return list;
    }

    bool open(std::string id, uint32_t requestedRate = 0) override {
        close();
        if (requestedRate == 0) requestedRate = SDRPLAY_DECIM_BASE_RATE;
        port = id;
        // low sample rates: 2 MS/s decimated in software, as with the SDRplay API
        hwRateWanted = std::max(requestedRate, SDRPLAY_MIN_HW_RATE);
        decimator.setFactor(requestedRate < SDRPLAY_MIN_HW_RATE ? computeDecimationFactor(SDRPLAY_DECIM_BASE_RATE, requestedRate) : 1);
        useBulk = false;
        dropped = 0;
        agc.gainDb = LibMiriAgc::START_DB;
        if (!openRetry()) return false;
        readFeatures();
        sampleRate = hwSampleRate / decimator.getFactor();
        want = Settings();
        want.freq = requestedRf;
        quit = false;
        dirty = false;   // the first tune comes with the first request or the first pass
        control = std::thread(&LibMiriSource::controlLoop, this);
        return true;
    }

    void close() override {
        deliver = false;
        { std::lock_guard<std::mutex> lk(stMtx); quit = true; wantRunning = false; }
        stCv.notify_all();
        if (control.joinable()) control.join();
        stopStream();
        closeDevice();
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

    int read(Complex* buffer, int count) override { return ringBuffer.pop(buffer, count); }
    double getSampleRate() override { return sampleRate; }
    long long droppedSamples() override { return dropped; }
    bool isHardware() override { return true; }
    float getAutoGainDb() override { return agcOn ? (float)agc.gainDb.load() : -1.0f; }
    float getOverloadFraction() override { return deliver ? agc.overload.load() : 0.0f; }
    bool isReconnecting() override { return reconnecting; }
    void setBurstAgc(bool on) override { agc.burstMode = on; }
    long long samplesCenterHz() override { return samplesRf; }

    void setCenterFrequency(long long hz) override {
        if (!deliver) { requestedRf = hz; samplesRf = hz; }   // nothing is read: the next start begins there
        request([&] { want.freq = hz; });
    }
    void setGain(int db) override { request([&] { want.gainDb = db; }); }
    bool getFeatures(RadioFeatures& f) override { f = features; return true; }
    void setHardwareOption(std::string name, int value) override {
        request([&] {
            if (name == "bias_t") want.biasT = value != 0;
            else if (name == "fm_notch") want.fmNotch = value != 0;
            else if (name == "dab_notch") want.dabNotch = value != 0;
            else if (name == "attenuator") want.attenuator = std::clamp(value, 0, 36);
            else if (name == "direct_sampling") want.directSampling = value != 0;
            else if (name == "ref_out") want.refOut = value != 0;
            else if (name == "port_tie") want.portTie = value != 0;
            else if (name == "antenna") want.antenna = value;
            else if (name == "ppm") want.ppm = std::clamp(value, -1000, 1000);
        });
    }
    std::vector<std::string> getAvailableSampleRatesText() override { return SDRPLAY_SAMPLE_RATES_TXT; }
    std::vector<uint32_t> getAvailableSampleRatesValues() override { return SDRPLAY_SAMPLE_RATES; }
};

#else
class LibMiriSource : public IQSource {   // built without libmirisdr (scripts/mirisdr.sh)
public:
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
