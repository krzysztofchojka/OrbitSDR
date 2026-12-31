#pragma once
// =====================================================================
//  Transmitting (included from Pipeline.h, inside namespace pl):
//    - Audio in: the microphone / a sound card, or a WAV / MP3 / FLAC file;
//    - Voice modulator: NFM, AM, USB, LSB, WFM from audio, with the filters,
//      level control and limiter a transmitter needs;
//    - Morse keyer / decoder: text to CW and back,
//    - HackRF transmitter: I/Q on the air (src/HackRfTx.h).
//
//  A chain has one key (TxKey). The transmitter's TRANSMIT button and the
//  Audio in's Talk / Play button both press it, so either of them starts the
//  sound and the radio together. The key is never saved: a chain that is
//  opened never transmits by itself.
// =====================================================================

// ---------------------------------------------------------------------
//  The microphone (any capture device), 48 kHz mono. Its own thread opens and
//  closes it: that takes long, and the first time the system asks for permission.
// ---------------------------------------------------------------------
class MicCapture {
    std::thread th;
    std::mutex m;
    std::condition_variable cv;
    bool want = false, quit = false;
    std::string wantName;            // "" = the system's default
    std::atomic<bool> live {false}, failed {false};
    std::atomic<long long> lastMs {0};
    RingBuffer<float> ring {48000};

    static long long nowMs() { return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
    static void callback(ma_device* d, void*, const void* in, ma_uint32 n) {
        auto* self = static_cast<MicCapture*>(d->pUserData);
        if (!in) return;
        self->ring.push(static_cast<const float*>(in), n);
        self->lastMs = nowMs();
        self->live = true;
    }
    void loop() {
        ma_context ctx;
        const bool haveCtx = ma_context_init(nullptr, 0, nullptr, &ctx) == MA_SUCCESS;
        ma_device dev;
        bool open = false;
        std::string openName;
        std::unique_lock<std::mutex> l(m);
        while (!quit) {
            if (open && (!want || wantName != openName)) {
                l.unlock(); ma_device_uninit(&dev); l.lock();
                open = false; live = false;
                continue;
            }
            if (want && !open && !failed) {
                const std::string name = wantName;
                l.unlock();
                ma_device_config c = ma_device_config_init(ma_device_type_capture);
                c.capture.format = ma_format_f32; c.capture.channels = 1; c.sampleRate = 48000;
                c.dataCallback = callback; c.pUserData = this;
                bool ok = haveCtx;
                if (ok && !name.empty()) {
                    ma_device_info *pb, *cap; ma_uint32 npb = 0, ncap = 0;
                    ok = false;
                    if (ma_context_get_devices(&ctx, &pb, &npb, &cap, &ncap) == MA_SUCCESS)
                        for (ma_uint32 i = 0; i < ncap && !ok; i++) if (name == cap[i].name) { c.capture.pDeviceID = &cap[i].id; ok = true; }
                }
                ring.clear();
                ok = ok && ma_device_init(&ctx, &c, &dev) == MA_SUCCESS;
                if (ok && ma_device_start(&dev) != MA_SUCCESS) { ma_device_uninit(&dev); ok = false; }
                l.lock();
                open = ok; openName = name; failed = !ok;
                continue;
            }
            cv.wait(l);
        }
        l.unlock();
        if (open) ma_device_uninit(&dev);
        if (haveCtx) ma_context_uninit(&ctx);
    }
public:
    ~MicCapture() {
        { std::lock_guard<std::mutex> l(m); quit = true; }
        cv.notify_all();
        if (th.joinable()) th.join();
    }
    void set(bool on, const std::string& name) {
        std::lock_guard<std::mutex> l(m);
        if (on == want && name == wantName) return;
        want = on; wantName = name; failed = false;
        if (on && !th.joinable()) th = std::thread(&MicCapture::loop, this);
        cv.notify_all();
    }
    bool running() const { return live && nowMs() - lastMs < 500; }
    bool didFail() const { return failed; }
    void read(std::vector<float>& out) {
        const size_t n = ring.available(), at = out.size();
        out.resize(at + n);
        out.resize(at + ring.pop(out.data() + at, n));
    }
    void flush() { ring.clear(); }
    // names of the capture devices (asked at most every 5 s: the editor refreshes its lists all the time)
    static std::vector<std::string> names() {
        static std::mutex lm;
        static std::vector<std::string> v;
        static long long at = -100000;
        std::lock_guard<std::mutex> l(lm);
        if (nowMs() - at < 5000) return v;
        v.clear();
        ma_context ctx;
        if (ma_context_init(nullptr, 0, nullptr, &ctx) == MA_SUCCESS) {
            ma_device_info *pb, *cap; ma_uint32 npb = 0, ncap = 0;
            if (ma_context_get_devices(&ctx, &pb, &npb, &cap, &ncap) == MA_SUCCESS)
                for (ma_uint32 i = 0; i < ncap; i++) v.push_back(cap[i].name);
            ma_context_uninit(&ctx);
        }
        at = nowMs();
        return v;
    }
};

class AudioIn : public Block {
    MicCapture mic;
    GenClock clk;
    ma_decoder dec;
    bool open = false, playing = false, wasOn = false, micLive = false, startOver = false;
    std::string openPath, msg;
    double length = 0.0, at = 0.0;
    float peak = 0.0f;
    std::vector<float> both;
    double nameIn = 0.0;

    static std::string nameOf(const std::string& p) {
        const size_t a = p.find_last_of("/\\");
        std::string n = a == std::string::npos ? p : p.substr(a + 1);
        const size_t d = n.find_last_of('.');
        return d == std::string::npos || d == 0 ? n : n.substr(0, d);
    }
    bool isFile() const { return choice("src") == 1; }
    bool linked() const { return choice("link") == 0; }
    bool openFile() {
        const std::string p = text("path");
        if (open && p == openPath) return true;
        closeFile();
        openPath = p;
        if (p.empty()) { msg = "choose a file (Open file...)"; return false; }
        ma_decoder_config c = ma_decoder_config_init(ma_format_f32, 2, 48000);
        if (ma_decoder_init_file(p.c_str(), &c, &dec) != MA_SUCCESS) { msg = "cannot play this file (WAV, MP3, FLAC)"; return false; }
        open = true;
        ma_uint64 n = 0;
        length = ma_decoder_get_length_in_pcm_frames(&dec, &n) == MA_SUCCESS ? n / 48000.0 : 0.0;
        msg.clear();
        return true;
    }
    void closeFile() { if (open) ma_decoder_uninit(&dec); open = false; at = length = 0.0; }
    void play() { if (openFile()) { playing = startOver = true; } }
public:
    AudioIn() {
        type = "audioin"; title = "Audio in (microphone / file)"; category = "Sources"; setOuts({{"audio (left)", PT::Real}, {"right", PT::Real}, {"file name", PT::Frames}});
        addChoice("src", "Sound from", {"microphone / sound card", "file (WAV, MP3, FLAC)"});
        Param& d = addChoice("dev", "Input", {"System default input"});
        d.dynamic = true;
        d.fixed = {"System default input"};
        d.source = []() { return MicCapture::names(); };
        addText("path", "File", "").browse = []() { return hooks().openAudioDialog ? hooks().openAudioDialog() : std::string(); };
        addChoice("link", "Play button", {"plays and transmits", "only plays"});
        addChoice("loop", "At the end", {"stop", "start again"});
        addNum("db", "Gain", 0, -40, 40, 1, "dB");
        addChoice("ch", "Channels", {"mono (both mixed)", "stereo"});
        showOnly("ch", "src", {1});
        showOnly("dev", "src", {0});
        showOnly("path", "src", {1}); showOnly("link", "src", {1}); showOnly("loop", "src", {1});
    }
    ~AudioIn() override { closeFile(); }
    std::vector<std::string> buttons() const override {
        if (!isFile()) return {key && key->on ? "Stop" : "Talk"};
        return {playing ? "Stop" : linked() ? "Play + transmit" : "Play", "Open file..."};
    }
    void onButton(int i) override {
        if (!isFile()) { if (key) key->on = !key->on; return; }
        if (i == 0) {
            if (playing) { playing = false; if (linked() && key) key->on = false; }
            else { play(); if (playing && linked() && key) { key->on = true; wasOn = true; } }
        } else wantBrowse = "path";
    }
    std::string status() const override {
        char b[96];
        if (!isFile()) {
            if (mic.didFail()) return "the input doesn't open (allowed in the system's privacy settings?)";
            if (!key || !key->on) return "off (Talk switches it on)";
            if (!micLive) return "opening the input...";
            std::snprintf(b, sizeof(b), "on, peak %.0f dB", 20.0 * std::log10(std::max(peak, 1e-5f)));
            return b;
        }
        if (!msg.empty()) return msg;
        if (!open) return text("path").empty() ? "choose a file (Open file...)" : "ready";
        std::snprintf(b, sizeof(b), "%s %.1f / %.1f s, peak %.0f dB", playing ? "playing" : "stopped,", at, length, 20.0 * std::log10(std::max(peak, 1e-5f)));
        return b;
    }
    void process(const std::vector<const Stream*>&) override {
        Stream& o = out[0]; o.clear(); o.type = PT::Real; o.rate = 48000;
        Stream& right = out[1]; right.clear(); right.type = PT::Real; right.rate = 48000;
        Stream& name = out[2]; name.clear(); name.type = PT::Frames;
        bool stereo = false;
        const size_t n = clk.take(tick, 48000);
        const bool on = key && key->on;
        const float g = (float)std::pow(10.0, num("db") / 20.0);
        if (!isFile()) {
            playing = false;
            const Param* d = param("dev");
            mic.set(on, on && d && (int)d->v > 0 ? d->show() : std::string());
            const bool live = on && mic.running();
            if (live && !micLive) { mic.flush(); o.newBurst = true; }
            micLive = live;
            if (live) mic.read(o.re);        // its own clock: as much as it gave
            else o.re.assign(n, 0.0f);
        } else {
            mic.set(false, "");
            micLive = false;
            // another file chosen: the old one stops; opened at once, so its length or what is wrong with it shows
            if (text("path") != openPath) {
                nameIn = 0.0;
                if (playing) { playing = false; if (linked() && key) key->on = false; }
                openFile();
            }
            if (linked()) {   // the transmitter's button plays the file too
                if (on && !wasOn && !playing) play();
                if (!on && wasOn) playing = false;
            }
            if (playing && !openFile()) { playing = false; if (linked() && key) key->on = false; }
            // the start of the file waits until the radio is on the air
            const bool hold = linked() && key && key->on && key->transmitters > 0 && !key->onAir;
            o.re.assign(n, 0.0f);
            // the name again every 2 s: also for what was connected later
            if ((nameIn -= tick) <= 0.0 && open) { const std::string s = nameOf(openPath); name.frames.emplace_back(s.begin(), s.end()); nameIn = 2.0; }
            stereo = choice("ch") == 1;
            both.assign(2 * n, 0.0f);
            if (playing && !hold) {
                if (startOver) { ma_decoder_seek_to_pcm_frame(&dec, 0); at = 0.0; startOver = false; o.newBurst = true; }
                for (size_t k = 0; k < n;) {
                    ma_uint64 got = 0;
                    ma_decoder_read_pcm_frames(&dec, both.data() + 2 * k, n - k, &got);
                    k += (size_t)got; at += got / 48000.0;
                    if (got) continue;
                    if (choice("loop") == 1 && at > 0.0) { ma_decoder_seek_to_pcm_frame(&dec, 0); at = 0.0; continue; }
                    playing = false;
                    if (linked() && key) key->on = false;   // the end: the transmitter sends what it still has
                    break;
                }
            }
            if (stereo) right.re.resize(n);
            for (size_t k = 0; k < n; k++) {
                const float a = both[2 * k], b = both[2 * k + 1];
                if (stereo) { o.re[k] = a; right.re[k] = b; } else o.re[k] = (a + b) * 0.5f;
            }
        }
        if (!stereo) right.re = o.re;
        wasOn = key && key->on;
        float p = 0.0f;
        for (auto* v : {&o.re, &right.re}) for (float& x : *v) { x *= g; p = std::max(p, std::fabs(x)); }
        peak = std::max(p, peak * 0.9f);
    }
};

// ---------------------------------------------------------------------
//  Limiter with a look-ahead: |out| never above 1, the gain moves slowly
//  enough that nothing spreads beside the channel (clipping would).
// ---------------------------------------------------------------------
class SmoothLimiter {
    size_t L = 1;
    std::vector<CF> line;
    std::vector<float> avg;
    std::deque<std::pair<long long, float>> low;   // the lowest gains of the window, rising
    double sum = 0.0;
    long long t = 0;
public:
    void set(size_t len) { L = std::max<size_t>(1, len); line.assign(L, CF(0, 0)); avg.assign(L, 1.0f); low.clear(); sum = (double)L; t = 0; }
    CF step(CF x) { return step(x, std::abs(x)); }
    CF step(CF x, float a) {   // a: the level that has to stay below 1
        const float g = a > 1.0f ? 1.0f / a : 1.0f;
        while (!low.empty() && low.back().second >= g) low.pop_back();
        low.push_back({t, g});
        while (low.front().first <= t - (long long)L) low.pop_front();
        const size_t i = (size_t)(t % (long long)L);
        sum += low.front().second - avg[i];
        avg[i] = low.front().second;
        // the sample that came L - 1 steps ago: every minimum averaged here covered it
        line[i] = x;
        const CF y = line[(size_t)((t + 1) % (long long)L)];
        t++;
        if (i == 0) { sum = 0.0; for (float v : avg) sum += v; }   // no rounding left over
        return y * (float)(sum / (double)L);
    }
};

class VoiceMod : public Block {
    PolyResampler inRs, outRs;
    Fir<CF> band, analytic;
    SmoothLimiter lim;
    float prev = 0.0f, emph = 0.0f;
    double env = 0.0, ph = 0.0, tone = 0.0, gainNow = 1.0;
    std::vector<CF> a, b;
    static constexpr double FS = 48000.0;
    int mode() const { return choice("m"); }   // 0 NFM, 1 AM, 2 USB, 3 LSB, 4 WFM

public:
    // low-pass with a given transition width (Blackman), moved to `centre` (complex taps not
    // needed: the caller turns the signal instead)
    static std::vector<float> lowpass(double cut, double trans) {
        const int n = std::clamp((int)std::ceil(5.5 * FS / trans) | 1, 15, 1201);
        std::vector<float> h((size_t)n);
        double s = 0.0;
        for (int i = 0; i < n; i++) {
            const int k = i - n / 2;
            const double x = k == 0 ? 2.0 * cut / FS : std::sin(2.0 * PI_D * cut / FS * k) / (PI_D * k);
            h[(size_t)i] = (float)(x * (0.42 - 0.5 * std::cos(2.0 * PI_D * i / (n - 1)) + 0.08 * std::cos(4.0 * PI_D * i / (n - 1))));
            s += h[(size_t)i];
        }
        for (float& v : h) v = (float)(v / s);
        return h;
    }
private:
    double bandPh = 0.0, lo = 300, hi = 3000;
public:
    VoiceMod() {
        type = "voicemod"; title = "Voice modulator (FM, AM, SSB)"; category = "Modulate";
        ins = {{"audio", PT::Real}}; setOuts({{"I/Q", PT::IQ}});
        addChoice("m", "Mode", {"NFM", "AM", "USB", "LSB", "WFM (mono)"});
        addNum("dev", "Deviation", 2500, 500, 10000, 100, "Hz");
        addNum("wdev", "Deviation (WFM)", 75000, 10000, 75000, 1000, "Hz");
        addNum("depth", "Depth", 85, 5, 100, 5, "%");
        addNum("lo", "Audio from", 300, 20, 1000, 10, "Hz");
        addNum("hi", "Audio to", 3000, 1000, 15000, 100, "Hz");
        addChoice("lvl", "Level", {"automatic", "fixed"});
        addChoice("emph", "Pre-emphasis", {"on (voice radios)", "off"});
        addNum("ctcss", "CTCSS tone (0: none)", 0, 0, 254.1, 0.1, "Hz", 1);
        showOnly("dev", "m", {0}); showOnly("emph", "m", {0}); showOnly("ctcss", "m", {0});
        showOnly("wdev", "m", {4}); showOnly("depth", "m", {1});
        showOnly("lo", "m", {0, 1, 2, 3}); showOnly("hi", "m", {0, 1, 2, 3});
    }
    std::string status() const override {
        const double top = mode() == 4 ? 15000 : num("hi");
        const double bw = mode() == 0 ? 2 * (num("dev") + top) : mode() == 1 ? 2 * top : mode() == 4 ? 2 * (num("wdev") + top) : top - num("lo");
        char t[96];
        std::snprintf(t, sizeof(t), "%.1f kHz wide, gain %+.0f dB", bw / 1000.0, 20.0 * std::log10(std::max(gainNow, 1e-4)));
        return t;
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        const int m = mode();
        const bool wide = m == 4;
        passOn(in[0], o, PT::IQ, wide ? 240000 : FS);
        if (!in[0] || in[0]->rate <= 0) return;
        if (changed(in[0]->rate)) {
            inRs.design(in[0]->rate, FS); outRs.design(FS, 240000);
            lo = wide ? 30 : num("lo"); hi = std::max(wide ? 15000 : num("hi"), lo + 200);
            // the band lo .. hi taken out as a low-pass around its middle: the result is one-sided
            // (what SSB sends), its real part is the filtered audio
            band.set(lowpass((hi - lo) / 2, std::clamp(lo * 0.8, 60.0, 400.0)));
            lim.set((size_t)(FS * 0.003));
            bandPh = 0.0;
        }
        a.clear();
        b.assign(in[0]->re.begin(), in[0]->re.end());
        if (in[0]->rate == FS) a.swap(b); else inRs.process(b.data(), b.size(), a);

        const bool agc = choice("lvl") == 0, pre = wide || (m == 0 && choice("emph") == 0);
        // pre-emphasis: 50 us for broadcast FM; +6 dB / octave over the voice band, 0 dB at 1 kHz
        const double tau = wide ? 50e-6 : 750e-6;
        const float ea = (float)std::exp(-1.0 / (FS * tau));
        const float eg = (float)(wide ? 1.0 / (1.0 - ea) : 1.0 / std::abs(1.0 - (double)ea * std::polar(1.0, -2.0 * PI_D * 1000.0 / FS)));
        const double centre = (lo + hi) / 2 / FS;
        const double rel = std::exp(-1.0 / (FS * 0.8));
        const double ct = m == 0 ? num("ctcss") : 0.0;
        const double dev = wide ? num("wdev") : num("dev"), ctDev = ct > 0 ? std::min(500.0, dev * 0.15) : 0.0;
        const float depth = (float)(num("depth") / 100.0);
        b.clear();
        for (CF v : a) {
            // audio -> the analytic signal of its band
            const CF turn = std::polar(1.0f, (float)(-2.0 * PI_D * bandPh));
            float x = v.real();
            if (!std::isfinite(x)) x = 0.0f;
            if (pre) { const float y = x - ea * prev; prev = x; x = y * eg; }
            CF z = band.step(CF(x, 0.0f) * turn) * std::conj(turn) * 2.0f;
            bandPh += centre; if (bandPh >= 1.0) bandPh -= 1.0;
            if (agc) {
                const double e = std::abs(z);
                env = std::max(e, env * rel);
                // up to +30 dB; what is below -50 dB is the room's noise and stays where it is
                if (env > 0.00316) gainNow += (std::min(0.9 / env, 31.6) - gainNow) * (0.9 / env < gainNow ? 0.02 : 0.0002);
                z *= (float)gainNow;
            } else gainNow = 1.0;
            // SSB sends the envelope, the others the audio
            z = lim.step(m == 2 || m == 3 ? z : CF(z.real(), 0.0f));
            b.push_back(z);
        }
        switch (m) {
            case 1: for (CF z : b) o.iq.emplace_back((1.0f + depth * z.real()) / (1.0f + depth), 0.0f); break;
            case 2: o.iq.swap(b); break;
            case 3: for (CF z : b) o.iq.push_back(std::conj(z)); break;
            default: {
                if (wide) { a.clear(); outRs.process(b.data(), b.size(), a); b.swap(a); }
                const double fs = o.rate;
                o.iq.reserve(b.size());
                for (CF z : b) {
                    double f = (dev - ctDev) * std::clamp(z.real(), -1.0f, 1.0f);
                    if (ct > 0) { f += ctDev * std::sin(2.0 * PI_D * tone); tone += ct / fs; if (tone >= 1.0) tone -= 1.0; }
                    ph += f / fs; ph -= std::floor(ph);
                    o.iq.push_back(std::polar(1.0f, (float)(2.0 * PI_D * ph)));
                }
            }
        }
    }
};

// ---------------------------------------------------------------------
//  RDS (IEC 62106), the sender's side: programme name (PS) and RadioText as groups 0A and 2A,
//  their bits, and the shaped biphase signal, clocked by the pilot (19 kHz / 16)
// ---------------------------------------------------------------------
class RdsEncoder {
    static constexpr int RES = 128, SPAN = 4;   // table points per bit; bits to either side
    std::vector<float> pulse;                   // one bit: a shaped impulse and its opposite half a bit later
    std::deque<int> group;                      // bits of the group being sent
    std::array<int, 2 * SPAN + 1> sym {};       // -1 / +1, the newest last
    int prevBit = 0, turn = 0, psSeg = 0, rtSeg = 0;
    bool ab = false;
    std::string ps = std::string(8, ' '), nextPs = ps, rt;

    static uint32_t block(uint16_t data, uint32_t offset) {
        uint32_t r = (uint32_t)data << 10;
        for (int i = 25; i >= 10; i--) if (r & (1u << i)) r ^= 0x5B9u << (i - 10);
        return ((uint32_t)data << 10) | (r ^ offset);
    }
    void makeGroup() {
        uint16_t b = (uint16_t)((pty & 31) << 5), c, d;
        // two names for each part of the text
        if (turn < 2 || rt.empty()) {
            if (psSeg == 0) ps = nextPs;    // never half a name
            // music; the last segment's flag says stereo; no other frequencies
            b |= (uint16_t)(0x0008 | (psSeg == 3 && stereo ? 4 : 0) | psSeg);
            c = 0xE0CD;
            d = (uint16_t)((uint8_t)ps[(size_t)psSeg * 2] << 8 | (uint8_t)ps[(size_t)psSeg * 2 + 1]);
            psSeg = (psSeg + 1) & 3;
        } else {
            const size_t i = (size_t)rtSeg * 4;
            b |= (uint16_t)(0x2000 | (ab ? 16 : 0) | rtSeg);
            c = (uint16_t)((uint8_t)rt[i] << 8 | (uint8_t)rt[i + 1]);
            d = (uint16_t)((uint8_t)rt[i + 2] << 8 | (uint8_t)rt[i + 3]);
            if ((size_t)(++rtSeg) * 4 >= rt.size()) rtSeg = 0;
        }
        turn = (turn + 1) % 3;
        const uint32_t w[4] = {block(pi, 0x0FC), block(b, 0x198), block(c, 0x168), block(d, 0x1B4)};
        for (uint32_t v : w) for (int k = 25; k >= 0; k--) group.push_back((v >> k) & 1);
    }
public:
    uint16_t pi = 0x30F5;
    int pty = 0;
    bool stereo = true;
    RdsEncoder() {
        // the spectrum cos(pi f T / 4) up to 2 / T, as a pulse; u in bits
        auto h = [](double u) {
            const double a = PI_D / 4, b = 2.0 * PI_D * u;
            auto si = [](double x) { return std::fabs(x) < 1e-9 ? 2.0 : std::sin(2.0 * x) / x; };
            const double win = std::fabs(u) < SPAN - 0.5 ? 0.5 + 0.5 * std::cos(PI_D * u / (SPAN - 0.5)) : 0.0;
            return (si(a - b) + si(a + b)) * win;
        };
        pulse.resize((size_t)(2 * SPAN * RES) + 2);
        for (size_t i = 0; i < pulse.size(); i++) { const double u = (double)i / RES - SPAN; pulse[i] = (float)(h(u + 0.25) - h(u - 0.25)); }
        // 1.0 = the peak any bits can make
        float top = 0.0f;
        for (int bits = 0; bits < 1 << (2 * SPAN); bits++)
            for (int p = 0; p < RES; p += 4) {
                float v = 0.0f;
                for (int k = 0; k < 2 * SPAN; k++) v += (bits >> k & 1 ? 1.0f : -1.0f) * pulse[(size_t)(k * RES + p)];
                top = std::max(top, std::fabs(v));
            }
        for (float& v : pulse) v /= top;
        sym.fill(1);
    }
    // plain ASCII (what every radio shows): accents taken off
    static std::string plain(const std::string& s) {
        static const std::map<uint32_t, const char*> m = {
            {0x104, "A"}, {0x105, "a"}, {0x106, "C"}, {0x107, "c"}, {0x118, "E"}, {0x119, "e"}, {0x141, "L"}, {0x142, "l"}, {0x143, "N"}, {0x144, "n"},
            {0x15A, "S"}, {0x15B, "s"}, {0x179, "Z"}, {0x17A, "z"}, {0x17B, "Z"}, {0x17C, "z"}, {0x10C, "C"}, {0x10D, "c"}, {0x158, "R"}, {0x159, "r"},
            {0x160, "S"}, {0x161, "s"}, {0x17D, "Z"}, {0x17E, "z"}, {0x11A, "E"}, {0x11B, "e"}, {0x16E, "U"}, {0x16F, "u"}, {0x150, "O"}, {0x151, "o"},
            {0x170, "U"}, {0x171, "u"}, {0xDF, "ss"}, {0xC6, "AE"}, {0xE6, "ae"}, {0x152, "OE"}, {0x153, "oe"}, {0x2013, "-"}, {0x2014, "-"},
            {0x2018, "'"}, {0x2019, "'"}, {0x201C, "\""}, {0x201D, "\""}, {0x201E, "\""}, {0x2026, "..."}};
        static const char latin[] = "AAAAAAACEEEEIIIIDNOOOOOxOUUUUYTsaaaaaaaceeeeiiiidnooooo/ouuuuyty";   // U+00C0 .. U+00FF
        std::string o;
        for (size_t i = 0; i < s.size();) {
            const uint8_t c = (uint8_t)s[i];
            const int len = c < 0x80 ? 1 : c >= 0xF0 ? 4 : c >= 0xE0 ? 3 : 2;
            uint32_t u = len == 1 ? c : c & (0x7F >> len);
            for (int k = 1; k < len; k++) u = (u << 6) | (i + (size_t)k < s.size() ? (uint8_t)s[i + (size_t)k] & 0x3F : 0);
            i += (size_t)len;
            const auto it = m.find(u);
            if (u >= 0x300 && u < 0x370) continue;   // an accent on its own (file names on macOS)
            if (it != m.end()) o += it->second;
            else if (u >= 0xC0 && u <= 0xFF) o += latin[u - 0xC0];
            else o += u >= 0x20 && u < 0x7F ? (u == '_' ? ' ' : (char)u) : ' ';
        }
        return o;
    }
    void name(std::string s) { s.resize(8, ' '); nextPs = s; }
    void text(std::string s) {
        if (s.size() > 64) s.resize(64);
        if (!s.empty() && s.size() < 64) s += '\r';
        while (s.size() % 4) s += ' ';
        if (s == rt) return;
        rt = s; rtSeg = 0; ab = !ab;      // the flag flipped: radios clear the old text
    }
    // the next bit begins
    void clock() {
        if (group.empty()) makeGroup();
        prevBit ^= group.front(); group.pop_front();
        std::rotate(sym.begin(), sym.begin() + 1, sym.end());
        sym.back() = prevBit ? 1 : -1;
    }
    // u: 0 .. 1 in the bit that clock() began
    float at(double u) const {
        const double x = u * RES;
        const int i = std::min((int)x, RES - 1);
        const float fr = (float)(x - i);
        float s = 0.0f;
        for (int k = 0; k < 2 * SPAN; k++) {   // sym[2 SPAN - k] began k bits ago
            const size_t j = (size_t)(k * RES + i);
            s += (float)sym[(size_t)(2 * SPAN - k)] * (pulse[j] + fr * (pulse[j + 1] - pulse[j]));
        }
        return s;
    }
};

// FM broadcast's multiplex: L+R, the 19 kHz pilot, L-R on 38 kHz, RDS on 57 kHz.
// 1.0 = the full deviation (75 kHz), so an FM modulator with 75 kHz per unit comes after it
class StereoMpx : public Block {
    static constexpr double FS = 48000.0, OUTFS = 480000.0;   // OUT is a windows.h macro; do not use it
    PolyResampler inRs, outRs;
    Fir<CF> low;
    SmoothLimiter lim;
    CF prev {0, 0}, dcIn {0, 0}, dcOut {0, 0};
    double env = 0.0, gainNow = 1.0, p = 0.0, scroll = 0.0;
    int bitCycles = 0;
    size_t page = 0;
    std::vector<CF> a, b;
    RdsEncoder rds;
    std::string wired, shown;
    std::vector<std::string> pages;

    // the text in pieces of 8 letters, broken between words where it can be
    static std::vector<std::string> split(const std::string& s) {
        std::vector<std::string> v;
        std::string line, w;
        std::stringstream ss(s);
        while (ss >> w) {
            if (!line.empty() && line.size() + 1 + w.size() <= 8) { line += " " + w; continue; }
            if (!line.empty()) v.push_back(line);
            while (w.size() > 8) { v.push_back(w.substr(0, 8)); w.erase(0, 8); }
            line = w;
        }
        if (!line.empty()) v.push_back(line);
        return v;
    }
    void rdsTexts(const Stream* in) {
        if (in && in->type == PT::Frames && !in->frames.empty()) wired.assign(in->frames.back().begin(), in->frames.back().end());
        if (!in) wired.clear();
        const std::string t = RdsEncoder::plain(!wired.empty() ? wired : text("rt")), name = RdsEncoder::plain(text("ps"));
        rds.pi = (uint16_t)std::strtoul(text("pi").c_str(), nullptr, 16);
        rds.pty = (int)num("pty");
        rds.stereo = choice("st") == 0;
        rds.text(t);
        const std::string now = (choice("psm") == 1 ? "1" : "0") + name + "\n" + t;
        if (now != shown) {
            shown = now; page = 0; scroll = 0.0;
            pages = {name};
            if (choice("psm") == 1) for (auto& s : split(t)) pages.push_back(s);
        }
        scroll += tick;
        if (scroll >= 3.0) { scroll = 0.0; page++; }
        rds.name(pages[page % pages.size()]);
    }
public:
    StereoMpx() {
        type = "mpx"; title = "FM stereo + RDS encoder (MPX)"; category = "Modulate";
        ins = {{"left", PT::Real}, {"right", PT::Real}, {"RDS text", PT::Frames}}; setOuts({{"MPX", PT::Real}});
        syncInputs = true;
        addChoice("st", "Sound", {"stereo", "mono (no pilot)"});
        addChoice("lvl", "Level", {"automatic", "fixed"});
        addChoice("tau", "Pre-emphasis", {"50 us (Europe)", "75 us (Americas)", "off"});
        addNum("pilot", "Pilot", 9, 8, 10, 0.5, "%", 1);
        addChoice("rds", "RDS", {"on", "off"});
        addText("ps", "Station name (8 letters)", "ORBITSDR");
        addChoice("psm", "Name shows", {"the station name", "the name, then the text in pieces"});
        addText("rt", "RadioText (if none is wired)", "");
        addText("pi", "PI code (hex)", "30F5");
        addNum("pty", "Programme type", 10, 0, 31, 1, "");
        addNum("rdsl", "RDS level", 4, 1, 10, 0.5, "%", 1);
        for (const char* k : {"ps", "psm", "rt", "pi", "pty", "rdsl"}) showOnly(k, "rds", {0});
    }
    std::string status() const override {
        char t[160];
        std::snprintf(t, sizeof(t), "gain %+.0f dB%s%s", 20.0 * std::log10(std::max(gainNow, 1e-4)), choice("rds") == 0 && !pages.empty() ? ", RDS: " : "",
                      choice("rds") == 0 && !pages.empty() ? pages[page % pages.size()].c_str() : "");
        return t;
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        passOn(in[0], o, PT::Real, OUTFS);
        if (!in[0] || in[0]->rate <= 0) return;
        if (changed(in[0]->rate)) {
            inRs.design(in[0]->rate, FS); outRs.design(FS, OUTFS);
            low.set(VoiceMod::lowpass(16000, 3000));   // nothing of the sound at the pilot
            lim.set((size_t)(FS * 0.003));
        }
        const bool stereo = choice("st") == 0, data = choice("rds") == 0;
        if (data) rdsTexts(in[2]);
        // left and right as one complex signal: the same filter and gain for both
        const auto& L = in[0]->re;
        b.resize(L.size());
        for (size_t i = 0; i < L.size(); i++) b[i] = CF(L[i], in[1] && i < in[1]->re.size() ? in[1]->re[i] : L[i]);
        a.clear();
        if (in[0]->rate == FS) a.swap(b); else inRs.process(b.data(), b.size(), a);
        const float ea = choice("tau") == 2 ? 0.0f : (float)std::exp(-1.0 / (FS * (choice("tau") == 0 ? 50e-6 : 75e-6)));
        const double rel = std::exp(-1.0 / (FS * 1.5));
        const bool agc = choice("lvl") == 0;
        for (CF& v : a) {
            if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = CF(0, 0);
            dcOut = v - dcIn + 0.997f * dcOut; dcIn = v;      // below ~20 Hz
            CF x = (dcOut - ea * prev) / (1.0f - ea); prev = dcOut;
            x = low.step(x);
            if (agc) {
                // slow, and only up to +15 dB: music keeps its quiet parts; the limiter does the peaks
                const double e = std::max(std::fabs(x.real()), std::fabs(x.imag()));
                env = std::max(e, env * rel);
                if (env > 0.00316) gainNow += (std::min(1.4 / env, 5.6) - gainNow) * (1.4 / env < gainNow ? 0.002 : 0.00003);
                x *= (float)gainNow;
            } else gainNow = 1.0;
            // max(|L|, |R|) is the peak of what L+R and L-R make together
            v = lim.step(x, std::max(std::fabs(x.real()), std::fabs(x.imag())));
        }
        b.clear();
        outRs.process(a.data(), a.size(), b);
        const float pl = stereo ? (float)(num("pilot") / 100.0) : 0.0f, rl = data ? (float)(num("rdsl") / 100.0) : 0.0f;
        const float al = (1.0f - pl - rl) * 0.97f;            // (between the limiter's samples it may go a little higher)
        o.re.reserve(b.size());
        for (CF v : b) {
            const float s = (float)std::sin(2.0 * PI_D * p), c = (float)std::cos(2.0 * PI_D * p);
            const float m = (v.real() + v.imag()) * 0.5f, d = stereo ? (v.real() - v.imag()) * 0.5f : 0.0f;
            float y = al * (m + d * 2.0f * s * c) + pl * s;
            if (data) y += rl * rds.at((bitCycles + p) / 16.0) * (3.0f * s - 4.0f * s * s * s);   // 57 kHz = the pilot x 3
            o.re.push_back(std::clamp(y, -1.0f, 1.0f));
            p += 19000.0 / OUTFS;
            if (p >= 1.0) { p -= 1.0; if (++bitCycles == 16) { bitCycles = 0; if (data) rds.clock(); } }
        }
    }
};

// ---------------------------------------------------------------------
//  Station identification: a text in Morse code as I/Q (48 kHz)
// ---------------------------------------------------------------------
enum class IdKind { Cw, FmTone, AmTone };
inline std::string morseOf(char c) {
    static const std::map<char, const char*> m = {
        {'A', ".-"}, {'B', "-..."}, {'C', "-.-."}, {'D', "-.."}, {'E', "."}, {'F', "..-."}, {'G', "--."}, {'H', "...."}, {'I', ".."},
        {'J', ".---"}, {'K', "-.-"}, {'L', ".-.."}, {'M', "--"}, {'N', "-."}, {'O', "---"}, {'P', ".--."}, {'Q', "--.-"}, {'R', ".-."},
        {'S', "..."}, {'T', "-"}, {'U', "..-"}, {'V', "...-"}, {'W', ".--"}, {'X', "-..-"}, {'Y', "-.--"}, {'Z', "--.."},
        {'0', "-----"}, {'1', ".----"}, {'2', "..---"}, {'3', "...--"}, {'4', "....-"}, {'5', "....."}, {'6', "-...."}, {'7', "--..."},
        {'8', "---.."}, {'9', "----."}, {'/', "-..-."}, {'-', "-....-"}, {'.', ".-.-.-"}, {',', "--..--"}, {'?', "..--.."}, {'=', "-...-"}};
    const auto it = m.find((char)std::toupper((unsigned char)c));
    return it == m.end() ? "" : it->second;
}
// Cw: the carrier itself keyed, toneHz beside the frequency (heard in USB; negative: LSB).
// FmTone / AmTone: a keyed tone on a carrier (heard on an FM / AM radio)
inline std::vector<CF> morseIq(const std::string& textIn, double wpm, double toneHz, IdKind kind) {
    const double fs = 48000.0;
    const size_t dot = (size_t)(1.2 / std::max(1.0, wpm) * fs);
    std::vector<uint8_t> keyed;
    auto add = [&](int dots, bool on) { keyed.insert(keyed.end(), dot * (size_t)dots, on ? 1 : 0); };
    bool any = false;
    for (char c : textIn) {
        const std::string m = morseOf(c);
        if (m.empty()) { if (c == ' ' && any) add(4, false); continue; }   // (3 of the 7 are there already)
        for (char e : m) { add(e == '-' ? 3 : 1, true); add(1, false); }
        add(2, false);
        any = true;
    }
    if (!any) return {};
    const size_t lead = (size_t)(0.2 * fs), n = lead + keyed.size() + lead;
    // 5 ms raised-cosine edges (no key clicks): a ramp that follows the key
    const double slope = 1.0 / (0.005 * fs);
    auto shape = [](double r) { return 0.5 - 0.5 * std::cos(PI_D * r); };
    std::vector<CF> out(n);
    double r = 0.0, tone = 0.0, fm = 0.0;
    for (size_t i = 0; i < n; i++) {
        const bool on = i >= lead && i - lead < keyed.size() && keyed[i - lead];
        r = std::clamp(r + (on ? slope : -slope), 0.0, 1.0);
        const double g = shape(r), edge = shape(std::min({1.0, i * slope, (n - 1 - i) * slope}));   // the carrier's own start and end
        tone += toneHz / fs; tone -= std::floor(tone);
        const double s = std::sin(2.0 * PI_D * tone);
        if (kind == IdKind::Cw) out[i] = CF(std::polar(g, 2.0 * PI_D * tone));
        else if (kind == IdKind::AmTone) out[i] = CF((float)(edge * (1.0 + 0.8 * g * s) / 1.8), 0.0f);
        else { fm += 1500.0 * g * s / fs; fm -= std::floor(fm); out[i] = CF(std::polar(edge, 2.0 * PI_D * fm)); }
    }
    return out;
}

// ---------------------------------------------------------------------
//  Text in Morse code: sent and received
// ---------------------------------------------------------------------
// The text typed into the block (Send) and every frame that comes in (Message source, Script ...)
class MorseTx : public Block {
    std::deque<std::string> waiting;
    std::vector<CF> iq;
    size_t pos = 0;
    GenClock clk;
    bool myKey = false;      // Send pressed the transmitter's key: it goes up after the message
    std::string now;
public:
    MorseTx() {
        type = "morsetx"; title = "Morse keyer (text to CW)"; category = "Modulate"; ins = {{"frames (text)", PT::Frames}};
        setOuts({{"I/Q", PT::IQ}});
        addText("m", "Message", "CQ CQ TEST");
        addNum("wpm", "Speed", 20, 5, 50, 1, "wpm");
        addChoice("as", "Sent as", {"CW (carrier on / off)", "tone, FM", "tone, AM"});
        addNum("tone", "Tone", 700, -3000, 3000, 50, "Hz");
        addChoice("link", "Send button", {"sends and transmits", "only sends"});
    }
    std::vector<std::string> buttons() const override { return {"Send", "Cancel"}; }
    void onButton(int i) override {
        if (i == 1) {
            waiting.clear(); iq.clear(); pos = 0;
            if (myKey && key) key->on = false;
            myKey = false;
            return;
        }
        if (morseIq(text("m"), 50, 700, IdKind::Cw).empty()) return;
        waiting.push_back(text("m"));
        if (choice("link") == 0 && key && !key->on) key->on = myKey = true;
    }
    std::string status() const override {
        if (pos < iq.size()) {
            char b[64];
            std::snprintf(b, sizeof(b), "%.0f / %.0f s: ", pos / 48000.0, iq.size() / 48000.0);
            return b + now.substr(0, 40) + (waiting.empty() ? "" : "  (+" + std::to_string(waiting.size()) + ")");
        }
        return waiting.empty() ? "type a message, press Send" : "waiting for the transmitter";
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0]; o.clear(); o.type = PT::IQ; o.rate = 48000;
        if (in[0]) for (const auto& f : in[0]->frames) {
            const std::string t(f.begin(), f.end());
            if (waiting.size() < 50 && !morseIq(t, 50, 700, IdKind::Cw).empty()) waiting.push_back(t);
        }
        const size_t n = clk.take(tick, 48000);
        if (myKey && key && !key->on) { myKey = false; waiting.clear(); iq.clear(); pos = 0; }   // STOP, or the radio failed
        // a transmitter in the chain: only while it is ready for the samples
        if (key && key->transmitters > 0 && !key->onAir) return;
        if (pos >= iq.size()) {
            iq.clear(); pos = 0;
            if (waiting.empty()) {
                if (myKey && key) key->on = false;
                myKey = false;
                return;
            }
            now = waiting.front(); waiting.pop_front();
            iq = morseIq(now, num("wpm"), num("tone"), (IdKind)choice("as"));
            // the gaps are far below hearing, not empty: they belong to the message
            for (CF& v : iq) if (std::norm(v) < 1e-9f) v = CF(3e-5f, 0.0f);
            o.newBurst = true;
        }
        const size_t k = std::min(n, iq.size() - pos);
        o.iq.assign(iq.begin() + (long)pos, iq.begin() + (long)(pos + k));
        pos += k;
    }
};

// Morse to text (the receiver tab's CW decoder): follows a carrier within 300 Hz of the tone, 5 - 50 wpm
class MorseRx : public Block {
    cw::Decoder dec;
    NarrowChannel ch;
    std::vector<Complex> x;
    std::vector<std::complex<float>> y;
    std::string word, message, shown;
    double quiet = 0.0;

    // The tone anywhere in the channel: the strongest line of a spectrum averaged over about half
    // a second. The decoder itself follows a tone within 300 Hz of the place found here.
    double at = 0.0;                       // where the decoder listens, Hz from the channel's middle
    double held = 0.0;                     // the power of the tone there (forgotten slowly, pauses don't count)
    std::vector<CF> past;                  // the last 2 s: decoded again from the new place
    std::vector<Complex> win;
    std::vector<double> avg;
    void listenAt(double hz, double rate) {
        at = hz;
        ch.configure(rate, at, 2000.0, 400.0, 300.0, 2.0);
        ch.reset();
        dec.restart();
    }
    // true: another place
    bool findTone(const std::vector<CF>& iq, double rate) {
        size_t n = 256;
        while (n < 65536 && rate / n > 8.0) n *= 2;
        if (avg.size() != n) { avg.assign(n, 0.0); win.clear(); held = 0.0; }
        bool moved = false;
        for (const CF& v : iq) {
            const double w = 0.5 - 0.5 * std::cos(2.0 * PI_D * win.size() / n);
            win.emplace_back(v.real() * w, v.imag() * w);
            if (win.size() < n) continue;
            fft(win);
            size_t best = 0;
            for (size_t k = 0; k < n; k++) {
                avg[k] += 0.4 * (std::norm(win[k]) - avg[k]);
                if (avg[k] > avg[best]) best = k;
            }
            win.clear();
            const auto power = [&](long k) { return avg[((k % (long)n) + (long)n) % (long)n]; };
            const double floor = std::max(1e-30, cw::noiseBeside(power, (long)best, rate / n)), peak = avg[best];
            const double hz = (best < n / 2 ? (double)best : (double)best - (double)n) * rate / n;
            held *= std::pow(10.0, -0.3 * n / rate);   // 3 dB a second
            const long c = std::lround(at * n / rate), r = std::lround(300.0 * n / rate);
            for (long k = c - r; k <= c + r; k++) if (power(k) > 10.0 * floor) held = std::max(held, power(k));
            if (peak > 10.0 * floor && peak > 2.0 * held && std::fabs(hz - at) > 100.0) { at = hz; held = peak; moved = true; }
        }
        return moved;
    }
public:
    MorseRx() {
        type = "morserx"; title = "Morse decoder (CW to text)"; category = "Demodulate"; ins = {{"I/Q", PT::IQ}};
        setOuts({{"messages", PT::Frames}, {"words", PT::Frames}});
        addChoice("find", "Listen", {"to the strongest tone", "near the Tone (+-300 Hz)"});
        addNum("tone", "Tone (from the channel's middle)", 700, -100000, 100000, 50, "Hz");
        addNum("end", "Message ends after", 2, 0.5, 30, 0.5, "s", 1);
        dec.lookAhead = true;
        dec.onText = [this](const std::string& s) { word += s; };
    }
    bool wantsSteadyGain() const override { return true; }
    void reset() override { dec.restart(); past.clear(); win.clear(); avg.clear(); held = 0.0; word.clear(); message.clear(); quiet = 0.0; }
    std::string status() const override {
        char b[80];
        std::snprintf(b, sizeof(b), "%s%.0f wpm, tone %+.0f Hz  ", dec.squelchOpen ? "" : "quiet, ", dec.wpm(), at + dec.tone());
        return b + (shown.size() > 40 ? shown.substr(shown.size() - 40) : shown);
    }
    void process(const std::vector<const Stream*>& in) override {
        for (Stream& o : out) { o.clear(); o.type = PT::Frames; o.rate = 0; if (in[0]) o.freqHz = in[0]->freqHz; }
        if (!in[0] || in[0]->rate < 2000) return;
        const double rate = in[0]->rate;
        const bool any = choice("find") == 0;
        if (changed(rate)) { listenAt(num("tone"), rate); past.clear(); held = 0.0; }
        const std::vector<CF>* from = &in[0]->iq;
        if (any) {
            past.insert(past.end(), in[0]->iq.begin(), in[0]->iq.end());
            const size_t keep = (size_t)(2.0 * rate);
            if (past.size() > keep * 2) past.erase(past.begin(), past.end() - keep);
            if (findTone(in[0]->iq, rate)) {   // from 2 s back: the beginning was at the old place
                listenAt(at, rate);
                if (past.size() > keep) past.erase(past.begin(), past.end() - keep);
                from = &past;
            }
        }
        x.assign(from->begin(), from->end());
        y.clear();
        if (!x.empty()) ch.process(x.data(), x.size(), y);
        dec.process(y.data(), y.size());
        const auto frame = [](Stream& o, const std::string& t) { if (!t.empty()) o.frames.emplace_back(t.begin(), t.end()); };
        for (size_t sp; (sp = word.find(' ')) != std::string::npos; word.erase(0, sp + 1)) {
            const std::string w = word.substr(0, sp);
            if (w.empty()) continue;
            frame(out[1], w);
            message += (message.empty() ? "" : " ") + w;
            shown += w + " ";
            if (shown.size() > 200) shown.erase(0, shown.size() - 200);
        }
        quiet = dec.key() || !word.empty() ? 0.0 : quiet + y.size() / 2000.0;
        if (!message.empty() && quiet >= num("end")) { frame(out[0], message); message.clear(); }
    }
};

// ---------------------------------------------------------------------
//  The transmitter
// ---------------------------------------------------------------------
class HackRfSink : public Block {
    HackRfTx tx;
    bool sending = false;
    // the identification: before the signal (the sources wait for its end), and after it
    enum class Phase { IdBefore, Signal, IdAfter } phase = Phase::Signal;
    std::vector<CF> idIq;
    size_t idPos = 0;
    GenClock idClk;
    void makeId() {
        idPos = 0; idClk = GenClock();
        idIq = choice("id") == 0 ? std::vector<CF>() : morseIq(text("call"), num("wpm"), num("tone"), (IdKind)choice("idm"));
    }
    bool sendId() {   // true: all of it was given to the radio
        const size_t n = std::min(idClk.take(tick, 48000), idIq.size() - idPos);
        tx.push(idIq.data() + idPos, n, 48000);
        idPos += n;
        return idPos >= idIq.size();
    }
    // The signal on its way to the radio. Packets come in one piece, seconds of signal in one pass
    // or none for a while: what the radio's buffer has no room for waits here, and between
    // packets it gets silence (no carrier)
    static constexpr double LOW_MS = 120.0, SILENCE_MS = 200.0;
    static constexpr size_t QUEUE_MAX = 16000000;
    std::vector<CF> queue, silence;
    size_t qPos = 0;
    double qRate = 0.0;
    long long lost = 0;
    // seconds without input; how long it still counts as packets (a continuous signal that misses
    // one pass is covered by the buffer: no silence is put into it)
    double quiet = 0.0, packetsFor = 0.0;
    // On demand: TRANSMIT only arms the block; a signal at the input switches the radio on, and
    // `hang` seconds without one off again (a receiver on the same HackRF goes on then)
    size_t sigEnd = 0;       // the queue up to here has to go out
    double idle = 0.0;       // seconds without a signal
    bool stopNow = false;    // STOP pressed: what waits is not sent
    bool demand() const { return choice("keying") == 1; }
    static bool hasSignal(const Stream* in) {
        if (in && in->rate > 0) for (const CF& v : in->iq) if (std::norm(v) > 1e-10f) return true;
        return false;
    }
    void clearQueue() { queue.clear(); qPos = sigEnd = 0; }
    void enqueue(const Stream* in) {
        const size_t n = in && in->rate > 0 ? in->iq.size() : 0;
        if (n && in->rate != qRate) clearQueue();
        if (in && in->rate > 0) qRate = in->rate;
        if (qPos == queue.size()) clearQueue();
        else if (qPos > QUEUE_MAX / 4) { queue.erase(queue.begin(), queue.begin() + (long)qPos); sigEnd -= std::min(sigEnd, qPos); qPos = 0; }
        const bool sig = hasSignal(in);
        idle = sig ? 0.0 : idle + tick;
        if (n) {
            if (queue.size() - qPos + n > QUEUE_MAX) lost++;
            else { queue.insert(queue.end(), in->iq.begin(), in->iq.end()); if (sig) sigEnd = queue.size(); }
        }
    }
    void sendSignal(const Stream* in, bool air) {
        const size_t n = in && in->rate > 0 ? in->iq.size() : 0;
        if (!air && !demand()) { if (in && in->rate > 0) qRate = in->rate; clearQueue(); tx.push(nullptr, 0, qRate); return; }   // still starting: not sent
        enqueue(in);
        if (!air) { tx.push(nullptr, 0, qRate); return; }
        quiet = n ? 0.0 : quiet + tick;
        packetsFor = quiet > 0.08 ? 2.0 : packetsFor - tick;
        const double have = tx.bufferMs();
        const size_t k = std::min(queue.size() - qPos, (size_t)(std::max(0.0, std::max(500.0, num("buf") + 350.0) - have) / 1000.0 * qRate));
        tx.push(queue.data() + qPos, k, qRate);
        qPos += k;
        // (while the buffer still collects its samples: enough for it to start)
        const double upTo = tx.collecting() ? std::max(SILENCE_MS, num("buf") + 50.0) : SILENCE_MS;
        if (!n && packetsFor > 0.0 && qPos == queue.size() && have < (tx.collecting() ? upTo : LOW_MS) && qRate > 0) {
            silence.assign((size_t)((upTo - have) / 1000.0 * qRate), CF(0, 0));
            tx.push(silence.data(), silence.size(), qRate);
        }
    }
    std::string msg;
    HackRfTx::Settings settings() const {
        HackRfTx::Settings s;
        s.serial = text("serial");
        const Param* d = param("dev");
        if (d && (int)d->v >= (int)d->fixed.size()) {   // "HackRF 373f2823"
            std::string n = d->show();
            const size_t gone = n.find(Block::GONE);
            if (gone != std::string::npos) n.erase(gone);
            s.serial = n.substr(n.rfind(' ') + 1);
        }
        s.freqHz = num("f") * 1e6; s.loOffsetHz = num("lo") * 1000.0; s.ppm = num("ppm");
        s.vgaDb = (int)num("vga"); s.levelDb = num("level"); s.amp = choice("amp") == 1;
        s.maxSeconds = choice("maxen") == 1 ? 0.0 : num("max");   // 0 = no time limit (continuous)
        s.dutyGuard = choice("duty") == 1;
        s.dutyOnMax = num("dutymax");
        s.bufferMs = num("buf");
        return s;
    }
    std::string refuse(const Stream* in) const {
        if (!in) return "nothing is connected";
        if (in->rate <= 0 && !demand()) return "no signal comes in";
        if (in->rate > HackRfTx::MAX_IN_RATE) return "the signal's sample rate is above 8 MS/s: put a Resample (I/Q) before it";
        if (choice("id") != 0 && morseIq(text("call"), 100, 700, IdKind::Cw).empty()) return "type your callsign, or switch the station ID off";
        return "";
    }
public:
    HackRfSink() {
        type = "hackrftx"; title = "HackRF transmitter"; category = "Sinks"; ins = {{"I/Q", PT::IQ}};
        isTransmitter = true;
        Param& d = addChoice("dev", "Radio", {"any HackRF"});
        d.dynamic = true;
        d.fixed = {"any HackRF"};
        d.source = []() {
            std::vector<std::string> v;
            for (const auto& n : HackRfTx::devices()) v.push_back("HackRF " + n.substr(n.size() > 8 ? n.size() - 8 : 0));
            return v;
        };
        addNum("f", "Frequency", 434.5, 0.1, 6000, 0.0125, "MHz", 4);
        addNum("vga", "TX gain", 0, 0, HackRfTx::VGA_MAX, 1, "dB");
        addChoice("amp", "Amplifier", {"off", "on (about +11 dB)"});
        addNum("level", "Digital level", -12, -40, 0, 1, "dB");
        addChoice("keying", "Transmits", {"while TRANSMIT is on", "on demand: only while a signal comes in"});
        addNum("hang", "Off after silence of", 0.5, 0.05, 10, 0.1, "s", 2);
        showOnly("hang", "keying", {1});
        addChoice("maxen", "Transmit time limit", {"on (stops after the time below)", "OFF - continuous (needs cooling!)"});
        addNum("max", "Stop after", 120, 1, 3600, 10, "s");
        showOnly("max", "maxen", {0});
        addChoice("duty", "Amp duty guard", {"off", "on"}, 1);
        addNum("dutymax", "Amp on-air limit", 180, 10, 1800, 10, "s");
        showOnly("dutymax", "duty", {1});
        addNum("lo", "Carrier leak moved by", 0, -500, 500, 50, "kHz");
        addNum("ppm", "Frequency correction", 0, -100, 100, 0.1, "ppm", 1);
        addChoice("id", "Station ID (Morse)", {"off", "before every transmission", "before and after"});
        addText("call", "Callsign", "");
        addChoice("idm", "ID sent as", {"CW (carrier on / off)", "tone, FM", "tone, AM"});
        addNum("tone", "ID tone", 700, -3000, 3000, 50, "Hz");
        addNum("wpm", "ID speed", 20, 5, 50, 1, "wpm");
        for (const char* k : {"call", "idm", "tone", "wpm"}) showOnly(k, "id", {1, 2});
        addNum("buf", "Buffer (network: more)", 150, 50, 1200, 50, "ms");
        addText("serial", "Serial number", "").hidden = true;   // chains saved before `dev`
    }
    bool pressed() const { return key && (key->on || (sending && demand())); }
    std::vector<std::string> buttons() const override { return {pressed() ? "STOP" : "TRANSMIT"}; }
    void onButton(int) override {
        if (!key) return;
        stopNow = pressed();
        key->on = !stopNow;
        msg.clear();
    }
    sf::Vector2f viewSize() const override { return {240.0f, 34.0f}; }
    std::string status() const override {
        auto& t = const_cast<HackRfTx&>(tx);
        const std::string warn = choice("maxen") == 1
            ? "  [!] no time limit: continuous TX - ensure cooling (die-temp auto-stop still guards at the chip's limit)" : "";
        if (tx.now() == HackRfTx::State::Off) {
            if (!msg.empty()) return msg + warn;
            if (key && key->on && demand()) return "ready: transmits when a signal comes in" + warn;
            const std::string b = HackRfTx::sensitiveBand(num("f") * 1e6, num("f") * 1e6);
            return (b.empty() ? "off the air" : "note: " + b) + warn;
        }
        std::string s = t.radio();
        char b[96];
        std::snprintf(b, sizeof(b), "  buffer %.0f ms, %lld gaps", t.bufferMs(), tx.gaps());
        s += b;
        if (qRate > 0 && queue.size() - qPos > qRate * 0.1) { std::snprintf(b, sizeof(b), ", %.1f s waiting", (queue.size() - qPos) / qRate); s += b; }
        if (lost) s += ", too much signal: some not sent";
        if (tx.tooLoud()) s += ", too loud: clipped";
        const int tc = tx.temperature();
        if (tc > -200) { std::snprintf(b, sizeof(b), ", %d C%s", tc, tc >= HackRfTx::tempStop() - 10 ? " (hot!)" : ""); s += b; }
        if (choice("amp") == 1) {
            if (choice("duty") == 1) { std::snprintf(b, sizeof(b), ", amp %.0f/%.0f s", tx.ampHeat(), num("dutymax")); s += b; }
            s += " - amp on: use an antenna or a 50 ohm load";
        }
        return s + warn;
    }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        const auto st = tx.now();
        const bool air = st == HackRfTx::State::OnAir || st == HackRfTx::State::Ending;
        d.rect(r, air ? sf::Color(200, 25, 25) : st == HackRfTx::State::Starting ? sf::Color(150, 100, 20) : sf::Color(28, 28, 34));
        char b[64];
        if (air && phase != Phase::Signal) std::snprintf(b, sizeof(b), "ON AIR  ID: %.20s", text("call").c_str());
        else if (air) std::snprintf(b, sizeof(b), "ON AIR  %.4f MHz  %.0f s", num("f"), tx.seconds());
        else std::snprintf(b, sizeof(b), "%s", st == HackRfTx::State::Starting ? "starting..." : key && key->on && demand() ? "ready, off the air" : "off the air");
        d.text(b, r.position.x + 10, r.position.y + r.size.y / 2 - 8, 13, air ? sf::Color::White : sf::Color(150, 150, 160));
    }
    void process(const std::vector<const Stream*>& in) override {
        if (!key) return;
        if (tx.endedByItself()) { msg = tx.lastError(); key->on = false; sending = false; }
        if (key->on) {
            const std::string no = refuse(in[0]);
            if (!no.empty()) { msg = no; key->on = false; }
        }
        if (!sending) {
            if (!key->on) { stopNow = false; return; }
            if (demand()) {
                key->onAir = true;   // the sources may send: that is what switches the radio on
                if (!hasSignal(in[0])) return;
            }
            msg.clear();
            clearQueue(); lost = 0; quiet = 0.0; packetsFor = 1.0; idle = 0.0;
            if (demand()) enqueue(in[0]);
            makeId();
            phase = idIq.empty() ? Phase::Signal : Phase::IdBefore;
            tx.start(settings());
            sending = true;
            return;
        }
        tx.update(settings());
        const bool air = tx.now() == HackRfTx::State::OnAir;
        if (demand()) {
            if (stopNow) { stopNow = false; tx.stop(); sending = false; clearQueue(); return; }
            if (key->on) key->onAir = true;
            if (phase == Phase::IdBefore) { enqueue(in[0]); if (air && sendId()) phase = Phase::Signal; }
            else if (phase == Phase::Signal) {
                sendSignal(in[0], air);
                // a source that let the key go: what it sent still goes out
                if (qPos >= sigEnd && (!key->on || idle > num("hang")) && (air || !sigEnd)) {
                    if (choice("id") == 2) { makeId(); phase = Phase::IdAfter; } else { tx.stop(); sending = false; }
                }
            } else if (!air || sendId()) { tx.stop(); sending = false; }
            return;
        }
        if (phase == Phase::IdBefore) {
            if (!key->on) { tx.stop(); sending = false; return; }
            if (air && sendId()) phase = Phase::Signal;
        } else if (phase == Phase::Signal) {
            // the last samples come together with the key going up
            sendSignal(in[0], air);
            if (!key->on) {
                if (air && choice("id") == 2) { makeId(); phase = Phase::IdAfter; }
                if (phase != Phase::IdAfter || idIq.empty()) { tx.stop(); sending = false; return; }
            }
        } else if (!air || sendId()) { tx.stop(); sending = false; return; }
        // the sources that wait for the radio (Audio in) start after the identification
        if (air && phase == Phase::Signal) key->onAir = true;
    }
};
