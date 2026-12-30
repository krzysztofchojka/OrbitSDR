#pragma once
// =====================================================================
//  Transmitting (included from Pipeline.h, inside namespace pl):
//    - Audio in: the microphone / a sound card, or a WAV / MP3 / FLAC file;
//    - Voice modulator: NFM, AM, USB, LSB, WFM from audio, with the filters,
//      level control and limiter a transmitter needs;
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

    bool isFile() const { return choice("src") == 1; }
    bool linked() const { return choice("link") == 0; }
    bool openFile() {
        const std::string p = text("path");
        if (open && p == openPath) return true;
        closeFile();
        openPath = p;
        if (p.empty()) { msg = "choose a file (Open file...)"; return false; }
        ma_decoder_config c = ma_decoder_config_init(ma_format_f32, 1, 48000);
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
        type = "audioin"; title = "Audio in (microphone / file)"; category = "Sources"; setOuts({{"audio", PT::Real}});
        addChoice("src", "Sound from", {"microphone / sound card", "file (WAV, MP3, FLAC)"});
        Param& d = addChoice("dev", "Input", {"System default input"});
        d.dynamic = true;
        d.fixed = {"System default input"};
        d.source = []() { return MicCapture::names(); };
        addText("path", "File", "").browse = []() { return hooks().openAudioDialog ? hooks().openAudioDialog() : std::string(); };
        addChoice("link", "Play button", {"plays and transmits", "only plays"});
        addChoice("loop", "At the end", {"stop", "start again"});
        addNum("db", "Gain", 0, -40, 40, 1, "dB");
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
            if (playing && !hold) {
                if (startOver) { ma_decoder_seek_to_pcm_frame(&dec, 0); at = 0.0; startOver = false; o.newBurst = true; }
                for (size_t k = 0; k < n;) {
                    ma_uint64 got = 0;
                    ma_decoder_read_pcm_frames(&dec, o.re.data() + k, n - k, &got);
                    k += (size_t)got; at += got / 48000.0;
                    if (got) continue;
                    if (choice("loop") == 1 && at > 0.0) { ma_decoder_seek_to_pcm_frame(&dec, 0); at = 0.0; continue; }
                    playing = false;
                    if (linked() && key) key->on = false;   // the end: the transmitter sends what it still has
                    break;
                }
            }
        }
        wasOn = key && key->on;
        float p = 0.0f;
        for (float& v : o.re) { v *= g; p = std::max(p, std::fabs(v)); }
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
    CF step(CF x) {
        const float a = std::abs(x), g = a > 1.0f ? 1.0f / a : 1.0f;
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
    static constexpr double FULL_MS = 500.0, LOW_MS = 120.0, SILENCE_MS = 200.0;
    static constexpr size_t QUEUE_MAX = 16000000;
    std::vector<CF> queue, silence;
    size_t qPos = 0;
    double qRate = 0.0;
    long long lost = 0;
    // seconds without input; how long it still counts as packets (a continuous signal that misses
    // one pass is covered by the buffer: no silence is put into it)
    double quiet = 0.0, packetsFor = 0.0;
    void clearQueue() { queue.clear(); qPos = 0; }
    void sendSignal(const Stream* in, bool air) {
        const size_t n = in && in->rate > 0 ? in->iq.size() : 0;
        if (n && in->rate != qRate) clearQueue();
        if (in && in->rate > 0) qRate = in->rate;
        if (!air) { clearQueue(); tx.push(nullptr, 0, qRate); return; }   // still starting: not sent
        if (qPos == queue.size()) clearQueue();
        else if (qPos > QUEUE_MAX / 4) { queue.erase(queue.begin(), queue.begin() + (long)qPos); qPos = 0; }
        if (n) {
            if (queue.size() - qPos + n > QUEUE_MAX) lost++;
            else queue.insert(queue.end(), in->iq.begin(), in->iq.end());
        }
        quiet = n ? 0.0 : quiet + tick;
        packetsFor = quiet > 0.08 ? 2.0 : packetsFor - tick;
        const double have = tx.bufferMs();
        const size_t k = std::min(queue.size() - qPos, (size_t)(std::max(0.0, FULL_MS - have) / 1000.0 * qRate));
        tx.push(queue.data() + qPos, k, qRate);
        qPos += k;
        if (!n && packetsFor > 0.0 && qPos == queue.size() && have < LOW_MS && qRate > 0) {
            silence.assign((size_t)((SILENCE_MS - have) / 1000.0 * qRate), CF(0, 0));
            tx.push(silence.data(), silence.size(), qRate);
        }
    }
    std::string msg;
    HackRfTx::Settings settings() const {
        HackRfTx::Settings s;
        s.serial = text("serial");
        s.freqHz = num("f") * 1e6; s.loOffsetHz = num("lo") * 1000.0; s.ppm = num("ppm");
        s.vgaDb = (int)num("vga"); s.levelDb = num("level"); s.amp = choice("amp") == 1;
        s.maxSeconds = num("max");
        return s;
    }
    std::string refuse(const Stream* in) const {
        if (!in) return "nothing is connected";
        if (in->rate <= 0) return "no signal comes in";
        if (in->rate > HackRfTx::MAX_IN_RATE) return "the signal's sample rate is above 8 MS/s";
        if (choice("id") != 0 && morseIq(text("call"), 100, 700, IdKind::Cw).empty()) return "type your callsign, or switch the station ID off";
        return "";
    }
public:
    HackRfSink() {
        type = "hackrftx"; title = "HackRF transmitter"; category = "Sinks"; ins = {{"I/Q", PT::IQ}};
        isTransmitter = true;
        addNum("f", "Frequency", 434.5, 0.1, 6000, 0.0125, "MHz", 4);
        addNum("vga", "TX gain", 0, 0, HackRfTx::VGA_MAX, 1, "dB");
        addChoice("amp", "Amplifier", {"off", "on (about +11 dB)"});
        addNum("level", "Digital level", -12, -40, 0, 1, "dB");
        addNum("max", "Stop after", 120, 1, 3600, 10, "s");
        addNum("lo", "Carrier leak moved by", 0, -500, 500, 50, "kHz");
        addNum("ppm", "Frequency correction", 0, -100, 100, 0.1, "ppm", 1);
        addChoice("id", "Station ID (Morse)", {"off", "before every transmission", "before and after"});
        addText("call", "Callsign", "");
        addChoice("idm", "ID sent as", {"CW (carrier on / off)", "tone, FM", "tone, AM"});
        addNum("tone", "ID tone", 700, -3000, 3000, 50, "Hz");
        addNum("wpm", "ID speed", 20, 5, 50, 1, "wpm");
        for (const char* k : {"call", "idm", "tone", "wpm"}) showOnly(k, "id", {1, 2});
        addText("serial", "Serial number (empty: any)", "");
    }
    std::vector<std::string> buttons() const override { return {key && key->on ? "STOP" : "TRANSMIT"}; }
    void onButton(int) override { if (key) key->on = !key->on; msg.clear(); }
    sf::Vector2f viewSize() const override { return {240.0f, 34.0f}; }
    std::string status() const override {
        auto& t = const_cast<HackRfTx&>(tx);
        if (tx.now() == HackRfTx::State::Off) {
            if (!msg.empty()) return msg;
            const std::string b = HackRfTx::sensitiveBand(num("f") * 1e6, num("f") * 1e6);
            return b.empty() ? "off the air" : "note: " + b;
        }
        std::string s = t.radio();
        char b[96];
        std::snprintf(b, sizeof(b), "  buffer %.0f ms, %lld gaps", t.bufferMs(), tx.gaps());
        s += b;
        if (qRate > 0 && queue.size() - qPos > qRate * 0.1) { std::snprintf(b, sizeof(b), ", %.1f s waiting", (queue.size() - qPos) / qRate); s += b; }
        if (lost) s += ", too much signal: some not sent";
        if (tx.tooLoud()) s += ", too loud: clipped";
        return s;
    }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        const auto st = tx.now();
        const bool air = st == HackRfTx::State::OnAir || st == HackRfTx::State::Ending;
        d.rect(r, air ? sf::Color(200, 25, 25) : st == HackRfTx::State::Starting ? sf::Color(150, 100, 20) : sf::Color(28, 28, 34));
        char b[64];
        if (air && phase != Phase::Signal) std::snprintf(b, sizeof(b), "ON AIR  ID: %.20s", text("call").c_str());
        else if (air) std::snprintf(b, sizeof(b), "ON AIR  %.4f MHz  %.0f s", num("f"), tx.seconds());
        else std::snprintf(b, sizeof(b), "%s", st == HackRfTx::State::Starting ? "starting..." : "off the air");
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
            if (!key->on) return;
            msg.clear();
            clearQueue(); lost = 0; quiet = 0.0; packetsFor = 1.0;
            makeId();
            phase = idIq.empty() ? Phase::Signal : Phase::IdBefore;
            tx.start(settings());
            sending = true;
            return;
        }
        tx.update(settings());
        const bool air = tx.now() == HackRfTx::State::OnAir;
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
