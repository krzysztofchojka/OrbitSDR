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
//
//  28 and 40 MS/s, HackRF Pro only (USB API 1.09 or newer): its FPGA gets
//  another bitstream, "half precision" (index 1). It sends every sample of the
//  converter, which runs at twice the rate asked for, rounded to 4 bits: one
//  byte per sample, I in the low and Q in the high nibble. Its limits:
//   - 4 bits: about 26 dB of dynamic range instead of about 50 (a strong
//     station hides the weak ones, the gain has to be right);
//   - no filter in the FPGA: only the radio's analog one, at its widest here,
//     about 28 to 31 MHz. At 40 MS/s the band's edges are weak and signals
//     from outside fold into them;
//   - 40 MS/s doesn't work with every firmware. Measured with USB API 1.09:
//     up to 28 MS/s every sample arrives, above that the FPGA loses some (40:
//     32 arrive, all frequencies wrong). open() measures it and takes 28 then.
//     Upstream corrected this bitstream on 2026-11-20 (after 2026.01.3);
//   - the firmware tunes a quarter of the converter's rate beside the frequency
//     and lets the FPGA shift it back, which this bitstream can't: tuneHalf();
//   - the standard bitstream is loaded again when the radio is given back
//     (after a crash: unplug the radio before other programs use it).
// =====================================================================

// (new rates at the end: the saved index stays valid)
inline const std::vector<uint32_t> HACKRF_SAMPLE_RATES = {
    2000000, 4000000, 5000000, 8000000, 10000000, 12500000, 16000000, 20000000,
    1000000, 500000, 250000, 125000, 28000000, 40000000
};
inline const std::vector<std::string> HACKRF_SAMPLE_RATES_TXT = {
    "2.0 MSps", "4.0 MSps", "5.0 MSps", "8.0 MSps", "10.0 MSps", "12.5 MSps", "16.0 MSps", "20.0 MSps",
    "1.0 MSps", "500 kSps", "250 kSps", "125 kSps", "28.0 MSps (Pro, 4-bit: limited)", "40.0 MSps (Pro, 4-bit: limited)"
};

#ifdef ENABLE_HACKRF
#include <hackrf.h>
#include <deque>
#include "HackRfShare.h"
#include "HackRfBoard.h"

// An idle laptop processor sleeps so deeply between two USB transfers that it needs up to a
// millisecond to wake up, memory included. The radio can't wait that long: above about 15 MS/s
// its buffer overflows and samples are missing (measured at 20 MS/s: 10 gaps a second, and the
// less the program has to do, the more). Waking up every 0.3 ms keeps the processor out of these
// states: no gaps, for about 4 % of one core. (Linux has a setting for it, /dev/cpu_dma_latency,
// but only root may use it.) Windows can't wait that short without more cost: not used there.
class CpuAwake {
    std::thread t;
    std::atomic<bool> run {false};
public:
    void on() {
#ifdef __linux__
        if (run.exchange(true)) return;
        t = std::thread([this] { while (run) std::this_thread::sleep_for(std::chrono::microseconds(300)); });
#endif
    }
    void off() {
        run = false;
        if (t.joinable()) t.join();
    }
    ~CpuAwake() { off(); }
};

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
    CpuAwake awake;                   // while streaming at a high rate
    long long idleSince = 0;          // open but not receiving since then
    bool lent = false;                // a transmitter has the radio
    HackRfShare::Holder holder;
    // what the radio runs now (-1: not set yet)
    long long hwFreq = -1;
    int hwLna = -1, hwVga = -1, hwAmp = -1, hwBias = -1;
    std::thread control;

    // --- half precision (see the top): set by open(), the same while the source is open ---
    static constexpr uint32_t HALF_RATE = 28000000, HALF_RATE_MAX = 40000000;
    bool halfPrec = false;
    bool explicitTune = false;        // control thread: the last tuning was hackrf_set_freq_explicit()

    // --- the stream ---
    IQRing ringBuffer;
    faststage::DecimatorIQ decimator;            // rxCallback only, reset while nothing streams
    std::vector<float> iqBuf;
    std::vector<std::complex<float>> cbBuf;
    SoftGainAgc agc {LNA_MAX + VGA_MAX, 40, -18.0f};   // 8 bits: closer to full scale than a better converter
    double sampleRate = 2000000.0, hwSampleRate = 8000000.0;
    long long loOffset = 0;           // the radio is tuned this much above the wanted frequency
    unsigned rotation = 0;            // of the shift by a quarter of the sample rate
    int quarters = 0;                 // half precision: the samples are shifted up by this many quarters of the rate
    double dcI = 0.0, dcQ = 0.0;
    bool dcValid = false;
    std::atomic<bool> deliver {false};        // the app wants the samples
    std::atomic<bool> gotSamples {false};
    std::atomic<bool> agcOn {true};
    std::atomic<bool> reconnecting {false};
    std::atomic<int> lnaNow {0}, vgaNow {0};
    std::atomic<long long> lastDataMs {0};
    // Retunes on their way through the USB buffers: after `buffers` more of them, the samples are from `freq`
    // (`quarters`: see the member of that name)
    struct Tune { long long freq; int buffers; int quarters; };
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
        if (t->valid_length > 1) self->receive((const int8_t*)t->buffer, (size_t)t->valid_length);
        return 0;
    }

    // Sample n of the stream times j^(q n), q = 0 ... 3 (a shift by q quarters of the rate)
    void turn(const float* x, float* y, size_t count, unsigned q) {
        if (q == 0) { std::copy(x, x + 2 * count, y); return; }
        // four samples in a row always turn the same way: as signs, and I and Q swapped or not
        float sre[4], sim[4];
        bool swap[4];
        for (unsigned k = 0; k < 4; k++) {
            const unsigned r = (rotation + q * k) & 3;
            swap[k] = r & 1;
            sre[k] = (r == 1 || r == 2) ? -1.0f : 1.0f;
            sim[k] = (r == 2 || r == 3) ? -1.0f : 1.0f;
        }
        const size_t s0 = swap[0], s1 = swap[1], s2 = swap[2], s3 = swap[3];
        size_t i = 0;
        for (; i + 4 <= count; i += 4) {
            const float* p = x + 2 * i;
            float* o = y + 2 * i;
            o[0] = p[s0] * sre[0];     o[1] = p[1 - s0] * sim[0];
            o[2] = p[2 + s1] * sre[1]; o[3] = p[3 - s1] * sim[1];
            o[4] = p[4 + s2] * sre[2]; o[5] = p[5 - s2] * sim[2];
            o[6] = p[6 + s3] * sre[3]; o[7] = p[7 - s3] * sim[3];
        }
        for (; i < count; i++) {
            const unsigned k = (unsigned)(i & 3);
            y[2 * i] = x[2 * i + swap[k]] * sre[k];
            y[2 * i + 1] = x[2 * i + 1 - swap[k]] * sim[k];
        }
        rotation = (unsigned)((rotation + q * count) & 3);
    }

    void receive(const int8_t* in, size_t bytes) {
        const size_t count = halfPrec ? bytes : bytes / 2;
        lastDataMs = nowMs();
        gotSamples = true;

        bool retuned = false;
        {
            std::lock_guard<std::mutex> l(tuneMtx);
            for (Tune& t : tunes) t.buffers--;
            while (!tunes.empty() && tunes.front().buffers < 0) {
                samplesRf = tunes.front().freq;
                quarters = tunes.front().quarters;
                tunes.pop_front();
                retuned = true;
            }
            if (retuned) ringBuffer.clear();   // nothing from before
        }
        if (retuned) { decimator.reset(); dcValid = false; }
        if (!deliver) return;

        iqBuf.resize(count * 2);
        if (halfPrec) {
            // two 4-bit numbers, -8 ... 7: the same scale as the 8-bit ones (their top 4 bits)
            for (size_t i = 0; i < count; i++) {
                const int8_t b = in[i];
                iqBuf[2 * i] = (float)((int8_t)(b << 4) >> 4) * (1.0f / 8.0f);
                iqBuf[2 * i + 1] = (float)(b >> 4) * (1.0f / 8.0f);
            }
        } else for (size_t i = 0; i < count * 2; i++) iqBuf[i] = (float)in[i] * (1.0f / 128.0f);
        agc.analyse(iqBuf.data(), count * 2, hwSampleRate, agcOn);

        cbBuf.resize(count);
        float* iq = iqBuf.data();
        float* out = reinterpret_cast<float*>(cbBuf.data());
        if (loOffset != 0) {
            // the wanted band is at -rate/4: times 1, j, -1, -j ...
            turn(iq, out, count, 1);
        } else {
            double sumI = 0.0, sumQ = 0.0;
            constexpr size_t PART = 4096;
            for (size_t i = 0; i < count; i += PART) {
                float a[8] = {};   // eight lanes: vectorised
                const size_t m = std::min(PART, count - i);
                const float* p = iq + 2 * i;
                size_t k = 0;
                for (; k + 4 <= m; k += 4) for (size_t j = 0; j < 8; j++) a[j] += p[2 * k + j];
                for (; k < m; k++) { a[0] += p[2 * k]; a[1] += p[2 * k + 1]; }
                sumI += a[0] + a[2] + a[4] + a[6];
                sumQ += a[1] + a[3] + a[5] + a[7];
            }
            const double mI = sumI / (double)count, mQ = sumQ / (double)count;
            const double k = dcValid ? 1.0 - std::exp(-(double)count / (hwSampleRate * 0.3)) : 1.0;
            const double fromI = dcValid ? dcI : mI, fromQ = dcValid ? dcQ : mQ;
            dcI = fromI + k * (mI - fromI);
            dcQ = fromQ + k * (mQ - fromQ);
            dcValid = true;
            // in a ramp from the last estimate to the new one: no step between the buffers
            const float sI = (float)((dcI - fromI) / (double)count), sQ = (float)((dcQ - fromQ) / (double)count);
            const float aI = (float)fromI, aQ = (float)fromQ;
            for (int i = 0; i < (int)count; i++) {
                iq[2 * i] -= aI + sI * (float)i;
                iq[2 * i + 1] -= aQ + sQ * (float)i;
            }
            // half precision, the radio not on the frequency: times j^(quarters * n)
            turn(iq, out, count, (unsigned)quarters & 3);
        }
        size_t outCount = 0;
        const std::complex<float>* ready = decimator.process(cbBuf.data(), count, outCount);
        if (outCount > 0) ringBuffer.push(ready, outCount);
    }

    // ---------------------------- the radio -----------------------------

    // The rates (before the radio is opened, or when it can't do the wanted one)
    void setRate(uint32_t requestedRate) {
        const uint32_t rate = requestedRate == 0 ? 2000000 : std::clamp<uint32_t>(requestedRate, 100000, HALF_RATE_MAX);
        halfPrec = rate > 20000000;
        if (halfPrec) {
            decimator.setFactor(1);
            sampleRate = hwSampleRate = rate > HALF_RATE ? HALF_RATE_MAX : HALF_RATE;
            loOffset = 0;
            agc.setScale(-10.0f, 0.87f);   // 4 bits: closer to full scale; they end at 7/8
            return;
        }
        int factor = 1;
        while ((double)rate * factor < 8000000.0) factor *= 2;
        decimator.setFactor(factor);
        sampleRate = rate;
        hwSampleRate = (double)rate * factor;
        loOffset = factor >= 4 ? std::llround(hwSampleRate / 4.0) : 0;
        agc.setScale(-18.0f, 0.985f);
    }

    bool openDevice() {
        if (!initLibrary()) return false;
        if (!HackRfShare::get().acquire(&holder)) return false;   // transmitting
        const int r = hackrf_open_by_serial(serial.empty() ? nullptr : serial.c_str(), &dev);
        if (r != HACKRF_SUCCESS) { dev = nullptr; HackRfShare::get().released(&holder); return false; }
        idleSince = nowMs();
        hwFreq = -1;
        hwLna = hwVga = hwAmp = hwBias = -1;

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

        const bool bitstreams = board == BOARD_ID_PRALINE && api >= 0x0109;
        if (halfPrec && !bitstreams) {
            std::cerr << "[HackRF] 28 and 40 MS/s need a HackRF Pro (USB API 1.09 or newer)" << std::endl;
            if (control.joinable()) { closeDevice(); return false; }   // another radio than at open()
            setRate(20000000);
        }
        // Before the rate: a bitstream starts with its registers at their defaults. The standard one
        // also after a crash of a program that left the other one in.
        if (bitstreams && hackrf_set_fpga_bitstream(dev, halfPrec ? 1 : 0) != HACKRF_SUCCESS) {
            std::cerr << "[HackRF] the radio didn't load its FPGA bitstream" << std::endl;
            if (halfPrec) { closeDevice(); return false; }
        }

        // the filter comes after the rate, which sets its own (3/4 of the rate)
        const int f = decimator.getFactor();
        // (half precision: the converter runs at twice the rate asked for)
        bool ok = hackrf_set_sample_rate(dev, halfPrec ? hwSampleRate / 2 : hwSampleRate) == HACKRF_SUCCESS;
        if (f > 1) {
            const double bw = loOffset ? hwSampleRate * 0.875 : sampleRate * 1.25;
            ok = ok && hackrf_set_baseband_filter_bandwidth(dev, hackrf_compute_baseband_filter_bw((uint32_t)bw)) == HACKRF_SUCCESS;
        }
        if (!ok) { closeDevice(); return false; }
        if (halfPrec && hwSampleRate > HALF_RATE && !control.joinable() && !fullRate()) {
            std::cerr << "[HackRF] this firmware loses samples at 40 MS/s: 28 MS/s instead" << std::endl;
            setRate(HALF_RATE);
            if (hackrf_set_sample_rate(dev, hwSampleRate / 2) != HACKRF_SUCCESS) { closeDevice(); return false; }
        }
        nextTemp = 0;
        std::cerr << "[HackRF] " << hackrf_board_id_name((hackrf_board_id)board) << ", firmware " << fw << ": "
                  << (long long)hwSampleRate << " S/s" << std::endl;
        return true;
    }

    void closeDevice() {
        if (!dev) return;
        stopStream();
        if (halfPrec) hackrf_set_fpga_bitstream(dev, 0);   // as other programs and the transmitter expect it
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
        quarters = 0;
        if (halfPrec) hwFreq = -1;   // the firmware chooses its offset when it starts: tuned again then
        gotSamples = false;
        gapsSeen = 0;
        lastDataMs = nextGapCheck = nowMs();
        // the firmware switches the amplifier and the bias-T off when it starts and stops
        hwAmp = hwBias = -1;
        streaming = true;
        if (hwSampleRate >= 12500000) awake.on();
        if (hackrf_start_rx(dev, rxCallback, this) != HACKRF_SUCCESS)
            std::cerr << "[HackRF] the radio didn't start receiving" << std::endl;   // service() opens it again
    }

    // Do all samples arrive? A short reception, only for open(). Counted from the second callback on:
    // the first one's time is when the stream began.
    struct RateTest {
        std::atomic<long long> bytes {0};
        std::atomic<long long> firstUs {0}, lastUs {0};
        static int callback(hackrf_transfer* t) {
            RateTest* r = (RateTest*)t->rx_ctx;
            const long long us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            if (r->firstUs == 0) r->firstUs = us;
            else { r->bytes += t->valid_length; r->lastUs = us; }
            return 0;
        }
    };
    bool fullRate() {
        RateTest r;
        if (hackrf_start_rx(dev, RateTest::callback, &r) != HACKRF_SUCCESS) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        hackrf_stop_rx(dev);   // returns after the last callback
        const double sec = (double)(r.lastUs - r.firstUs) * 1e-6;
        return sec > 0.2 && (double)r.bytes / sec > hwSampleRate * 0.93;   // (32 of 40 is 0.8)
    }

    void stopStream() {
        if (!streaming) return;
        if (explicitTune) leaveExplicit(hwFreq);
        hackrf_stop_rx(dev);   // returns after the last callback; the amplifier and the bias-T are off then
        streaming = false;
        awake.off();
        idleSince = nowMs();
    }

    void applySettings(const Settings& s) {
        // the radio's oscillator also makes the sample clock, so the offset is off by the same ppm
        const long long hz = std::max(0LL, std::llround((double)s.freq / (1.0 + s.ppm * 1e-6)) + loOffset);
        if (hz != hwFreq) {
            hwFreq = hz;   // a refused frequency is not sent again and again
            int q = 0;
            if (halfPrec && streaming ? tuneHalf(hz, q) : hackrf_set_freq(dev, (uint64_t)hz) == HACKRF_SUCCESS) {
                std::lock_guard<std::mutex> l(tuneMtx);
                if (streaming) tunes.push_back({s.freq, TUNE_BUFFERS, q});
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

    // The firmware ignores a frequency it was asked for last, also when the radio was tuned
    // explicitly in between: ask for another one first.
    void leaveExplicit(long long hz) {
        hackrf_set_freq(dev, (uint64_t)(std::max(0LL, hz) + 1000000));
        explicitTune = false;
    }

    // Half precision, while receiving: the radio on `hz`. `q` is 0, or if that isn't possible the
    // shift the samples need, in quarters of the rate (the radio is q quarters above `hz`).
    bool tuneHalf(long long hz, int& q) {
        q = 0;
        if (hz < 2150000000LL) {
            // Mixer and transceiver by hand: the firmware adds no offset then. The mixer in steps of
            // 5 MHz (it rounds to 625 kHz, and the firmware doesn't correct that for a tuning by hand),
            // the transceiver takes the rest (2320 to 2325 MHz).
            const long long lo = (hz + 2320000000LL + 4999999) / 5000000 * 5000000;
            if (hackrf_set_freq_explicit(dev, (uint64_t)(lo - hz), (uint64_t)lo, RF_PATH_FILTER_LOW_PASS) != HACKRF_SUCCESS) return false;
            explicitTune = true;
            widestFilter();
            return true;
        }
        if (explicitTune) leaveExplicit(hz);
        // Above, the firmware tunes a quarter of the rate up, down or not at all, depending on the
        // frequency; it leaves what it did in the FPGA's register 1 (bit 1: shift, bit 2: up).
        const long long quarter = (long long)hwSampleRate / 4;
        long long at = hz;
        for (const long long asked : {hz - quarter, hz + quarter, hz}) {
            uint8_t v = 0;
            if (hackrf_set_freq(dev, (uint64_t)asked) != HACKRF_SUCCESS) { if (asked == hz) return false; else continue; }
            if (hackrf_fpga_read_register(dev, 1, &v) != HACKRF_SUCCESS) {
                std::cerr << "[HackRF] can't read the FPGA's shift" << std::endl;
                return false;
            }
            at = !(v & 2) ? asked : (v & 4) ? asked + quarter : asked - quarter;
            if (at == hz) break;
        }
        q = (int)((at - hz) / quarter);
        widestFilter();
        return true;
    }

    // The MAX2831's receive filter at its widest (registers 8 and 7): the firmware sets it for the
    // rate asked for, half of the real one. After every tuning, which sets it again.
    void widestFilter() {
        const struct { uint8_t reg; uint16_t mask, value; } set[] = { {8, 0x0003, 0x0003}, {7, 0x0007, 0x0004} };
        for (const auto& s : set) {
            uint16_t v = 0;
            if (hackrf_max2831_read(dev, s.reg, &v) != HACKRF_SUCCESS) return;
            const uint16_t w = (uint16_t)((v & ~s.mask) | s.value);
            if (w != v) hackrf_max2831_write(dev, s.reg, w);
        }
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
    HackRfSource() : ringBuffer(1) {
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
        serial = holder.serial = id;
        setRate(requestedRate);
        agc.gainDb = agc.startDb;
        lent = false;
        HackRfShare::get().add(&holder);
        if (!openDevice()) { HackRfShare::get().remove(&holder); return false; }
        ringBuffer.setCapacity(iqRingSize(sampleRate));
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
    long long availableSamples() override { return (long long)ringBuffer.available(); }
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
