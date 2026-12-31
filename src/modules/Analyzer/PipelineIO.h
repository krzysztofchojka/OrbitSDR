#pragma once
// =====================================================================
//  The pipeline and the outside world (included from Pipeline.h, inside
//  namespace pl). With these a chain becomes a decoder that can be left
//  running: what it decodes goes to the map, to a log, to other programs.
//
//   Sources:  File source (WAV, SigMF, raw cf32 / cs16 / cs8 / cu8 / f32),
//             UDP receive, TCP client, ZeroMQ SUB
//   Sinks:    UDP send, TCP server, ZeroMQ PUB (GNU Radio's ZMQ / TCP /
//             UDP blocks take the same raw samples), KISS TCP server
//             (AX.25 to direwolf-style clients: APRSIS32, Xastir, YAAC),
//             MQTT publish (Home Assistant), JSON lines (stdout / file),
//             Message log (a decoder's log file), Position to map
//
//  Every frame a sink writes is stamped with the time (the map's clock:
//  the recording's time while an old file plays), the radio frequency
//  the stream carries (its tag, see Stream::freqHz) and the chain's name.
// =====================================================================

// ---------------------------------------------------------------------
//  Helpers: time, JSON, hex, text
// ---------------------------------------------------------------------
inline double ioNow() { return positionBus().now(); }
inline std::string isoTime(double unix) {
    const std::time_t t = (std::time_t)std::floor(unix);
    std::tm tm {};
#ifdef _WIN32
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char b[40];
    std::strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%S", &tm);
    char ms[16];
    std::snprintf(ms, sizeof(ms), ".%03dZ", (int)std::floor((unix - std::floor(unix)) * 1000.0));
    return std::string(b) + ms;
}
inline std::string jq(const std::string& s) {
    std::string o = "\"";
    for (unsigned char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += (char)c; }
        else if (c == '\n') o += "\\n";
        else if (c == '\r') o += "\\r";
        else if (c == '\t') o += "\\t";
        else if (c < 0x20 || c == 0x7F) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
        else o += (char)c;
    }
    return o + "\"";
}
inline std::string hexOf(const std::vector<uint8_t>& f, bool spaces = false) {
    static const char* h = "0123456789ABCDEF";
    std::string s;
    s.reserve(f.size() * 3);
    for (size_t i = 0; i < f.size(); i++) { if (spaces && i) s += ' '; s += h[f[i] >> 4]; s += h[f[i] & 15]; }
    return s;
}
// mostly text (printable ASCII, tabs, new lines, UTF-8)?
inline bool looksText(const std::vector<uint8_t>& f) {
    if (f.empty()) return false;
    size_t ok = 0;
    for (uint8_t c : f) if ((c >= 32 && c < 127) || c == '\n' || c == '\r' || c == '\t' || c >= 0x80) ok++;
    return ok * 10 >= f.size() * 9;
}
inline std::string asText(const std::vector<uint8_t>& f) {
    std::string s;
    for (uint8_t c : f) s += (c >= 32 && c != 127) || c == '\t' ? (char)c : (c == '\n' || c == '\r') ? ' ' : '.';
    while (!s.empty() && s.back() == ' ') s.pop_back();
    return s;
}
// An AX.25 frame (no FCS) as "SRC>DST,PATH:info", or "" when it is not one
inline std::string ax25Text(const std::vector<uint8_t>& f) {
    if (f.size() < 16) return "";
    auto call = [&](size_t i) {
        std::string s;
        for (int k = 0; k < 6; k++) { const uint8_t c = f[i + k]; if (c & 1) return std::string(); const char ch = (char)(c >> 1); if (ch != ' ') s += ch; }
        if (s.empty()) return std::string();
        for (char ch : s) if (!std::isalnum((unsigned char)ch)) return std::string();
        const int ssid = (f[i + 6] >> 1) & 15;
        if (ssid) s += "-" + std::to_string(ssid);
        return s;
    };
    std::vector<std::string> addr;
    std::vector<bool> used;
    size_t i = 0;
    while (i + 7 <= f.size()) {
        const std::string c = call(i);
        if (c.empty()) return "";
        addr.push_back(c);
        used.push_back((f[i + 6] & 0x80) != 0);
        const bool last = f[i + 6] & 1;
        i += 7;
        if (last) break;
        if (addr.size() >= 10) return "";
    }
    if (addr.size() < 2 || i + 2 > f.size()) return "";
    std::string s = addr[1] + ">" + addr[0];
    for (size_t k = 2; k < addr.size(); k++) s += "," + addr[k] + (used[k] ? "*" : "");
    const uint8_t ctl = f[i++];
    if (ctl == 0x03 || (ctl & 1) == 0) i++;   // UI / I frame: PID
    s += ":";
    for (; i < f.size(); i++) { const uint8_t c = f[i]; s += (c >= 32 && c < 127) ? (char)c : (c == '\r' || c == '\n') ? ' ' : '.'; }
    return s;
}
// A frame as one JSON line (no new line at the end)
inline std::string frameJson(const std::vector<uint8_t>& f, const Stream& s, const std::string& extra = "") {
    const double t = ioNow();
    char num[64];
    std::string o = "{\"time\":" + jq(isoTime(t));
    std::snprintf(num, sizeof(num), "%.3f", t); o += ",\"unix\":" + std::string(num);
    if (s.freqHz != 0.0) { std::snprintf(num, sizeof(num), "%.0f", s.freqHz); o += ",\"freq\":" + std::string(num); }
    if (s.rx) o += ",\"rx\":" + std::to_string(s.rx);
    if (const std::string* c = runningChain()) o += ",\"chain\":" + jq(*c);
    o += ",\"len\":" + std::to_string(f.size()) + ",\"hex\":" + jq(hexOf(f));
    const std::string ax = ax25Text(f);
    if (!ax.empty()) o += ",\"ax25\":" + jq(ax);
    else if (looksText(f)) o += ",\"text\":" + jq(std::string(f.begin(), f.end()));
    if (!extra.empty()) o += "," + extra;
    return o + "}";
}

// ---------------------------------------------------------------------
//  Raw sample formats (the wire / file formats of other SDR programs)
// ---------------------------------------------------------------------
enum class RawFmt { CF32 = 0, CS16, CS8, CU8, F32, S16, Bytes };
inline const std::vector<std::string>& rawFmtNames() {
    static const std::vector<std::string> v = {"I/Q float32 (cf32, GNU Radio complex)", "I/Q int16 (cs16)", "I/Q int8 (cs8, HackRF)",
                                               "I/Q uint8 (cu8, rtl_sdr / rtl_tcp)", "real float32 (f32)", "real int16 (s16, audio)", "bytes (frames)"};
    return v;
}
inline bool rawIsIq(RawFmt f) { return f == RawFmt::CF32 || f == RawFmt::CS16 || f == RawFmt::CS8 || f == RawFmt::CU8; }
inline size_t rawBytes(RawFmt f) {
    switch (f) { case RawFmt::CF32: return 8; case RawFmt::CS16: return 4; case RawFmt::CS8: case RawFmt::CU8: return 2;
                 case RawFmt::F32: return 4; case RawFmt::S16: return 2; default: return 1; }
}
// bytes -> samples (whole samples only); returns the bytes used
inline size_t decodeRaw(const uint8_t* p, size_t n, RawFmt f, std::vector<CF>& iq, std::vector<float>& re) {
    const size_t bs = rawBytes(f), k = n / bs;
    for (size_t i = 0; i < k; i++) {
        const uint8_t* q = p + i * bs;
        switch (f) {
        case RawFmt::CF32: { float a, b; std::memcpy(&a, q, 4); std::memcpy(&b, q + 4, 4); iq.emplace_back(a, b); break; }
        case RawFmt::CS16: { int16_t a, b; std::memcpy(&a, q, 2); std::memcpy(&b, q + 2, 2); iq.emplace_back(a / 32768.0f, b / 32768.0f); break; }
        case RawFmt::CS8: iq.emplace_back((int8_t)q[0] / 128.0f, (int8_t)q[1] / 128.0f); break;
        case RawFmt::CU8: iq.emplace_back((q[0] - 127.5f) / 128.0f, (q[1] - 127.5f) / 128.0f); break;
        case RawFmt::F32: { float a; std::memcpy(&a, q, 4); re.push_back(a); break; }
        case RawFmt::S16: { int16_t a; std::memcpy(&a, q, 2); re.push_back(a / 32768.0f); break; }
        default: break;
        }
    }
    return k * bs;
}
// a stream's samples -> bytes (I/Q or real; symbols: one byte each, frame marks left out)
inline void encodeRaw(const Stream& s, RawFmt f, std::string& o) {
    auto put = [&](const void* p, size_t n) { o.append((const char*)p, n); };
    auto q16 = [](float v) { return (int16_t)std::lround(std::clamp(v, -1.0f, 1.0f) * 32767.0f); };
    auto q8 = [](float v) { return (int8_t)std::lround(std::clamp(v, -1.0f, 1.0f) * 127.0f); };
    auto u8 = [](float v) { return (uint8_t)std::lround(std::clamp(v * 127.5f + 127.5f, 0.0f, 255.0f)); };
    if (s.type == PT::IQ) {
        for (const CF& c : s.iq) {
            if (f == RawFmt::CF32 || f == RawFmt::F32) { const float a[2] = {c.real(), c.imag()}; put(a, 8); }
            else if (f == RawFmt::CS16 || f == RawFmt::S16) { const int16_t a[2] = {q16(c.real()), q16(c.imag())}; put(a, 4); }
            else if (f == RawFmt::CS8) { const int8_t a[2] = {q8(c.real()), q8(c.imag())}; put(a, 2); }
            else { const uint8_t a[2] = {u8(c.real()), u8(c.imag())}; put(a, 2); }
        }
    } else if (s.type == PT::Real) {
        for (float v : s.re) {
            if (f == RawFmt::CF32 || f == RawFmt::F32) put(&v, 4);
            else if (f == RawFmt::CS16 || f == RawFmt::S16) { const int16_t a = q16(v); put(&a, 2); }
            else if (f == RawFmt::CS8) { const int8_t a = q8(v); put(&a, 1); }
            else { const uint8_t a = u8(v); put(&a, 1); }
        }
    } else if (s.type == PT::Sym) {
        for (uint8_t b : s.sym) if (b != FRAME) o += (char)b;
    }
}

// How a frame goes out of a sink
inline const std::vector<std::string>& frameFmtNames() {
    static const std::vector<std::string> v = {"JSON line (time, frequency, hex, text)", "raw bytes", "text line", "hex line"};
    return v;
}
inline std::string encodeFrame(const std::vector<uint8_t>& f, const Stream& s, int how, bool newline) {
    switch (how) {
    case 0: return frameJson(f, s) + (newline ? "\n" : "");
    case 1: return std::string(f.begin(), f.end());
    case 2: { std::string t = ax25Text(f); if (t.empty()) t = asText(f); return t + (newline ? "\n" : ""); }
    default: return hexOf(f, true) + (newline ? "\n" : "");
    }
}

// ---------------------------------------------------------------------
//  Network sinks
// ---------------------------------------------------------------------
// Common: the link restarts when a parameter changes; status shows its state
class NetSink : public Block {
protected:
    plnet::Outbox box;
    int linkVersion = -1;
    virtual void startLink() = 0;
    void ensureLink() {
        if (linkVersion == paramVersion) return;
        linkVersion = paramVersion;
        box.stop();
        box.setState("starting");
        startLink();
    }
    // frames: one message each; samples: chunks of at most `chunk` bytes
    void sendStream(const Stream* s, int frameHow, bool newline, RawFmt raw, size_t chunk, std::function<std::string(std::string)> wrap = nullptr) {
        if (!s) return;
        if (s->type == PT::Frames) {
            for (const auto& f : s->frames) { std::string m = encodeFrame(f, *s, frameHow, newline); box.push(wrap ? wrap(std::move(m)) : std::move(m)); }
            return;
        }
        if (s->type == PT::Lines) return;
        std::string o;
        encodeRaw(*s, raw, o);
        for (size_t i = 0; i < o.size(); i += chunk) {
            std::string m = o.substr(i, chunk);
            box.push(wrap ? wrap(std::move(m)) : std::move(m));
        }
    }
public:
    ~NetSink() override { box.stop(); }
    void reset() override { linkVersion = -1; }
    std::string status() const override {
        auto& b = const_cast<plnet::Outbox&>(box);
        std::string s = b.state();
        s += "  sent " + std::to_string(b.sent.load());
        if (b.dropped.load()) s += ", dropped " + std::to_string(b.dropped.load());
        return s;
    }
};

class UdpSink : public NetSink {
public:
    UdpSink() {
        type = "udpsink"; title = "UDP send"; category = "Network"; ins = {{"in", PT::All}};
        addText("host", "Host", "127.0.0.1");
        addNum("port", "Port", 5005, 1, 65535, 1, "");
        addChoice("raw", "Samples as", {rawFmtNames().begin(), rawFmtNames().end() - 1});
        addChoice("fr", "Frames as", frameFmtNames());
    }
    void startLink() override {
        const std::string host = text("host");
        const int port = (int)num("port");
        box.start([this, host, port]() {
            if (!plnet::init()) { box.setState("no network"); return; }
            plnet::sock_t s = socket(AF_INET, SOCK_DGRAM, 0);
            sockaddr_storage a; socklen_t al;
            if (s == plnet::BAD || !plnet::resolve(host, port, SOCK_DGRAM, a, al)) { box.setState("unknown host " + host); plnet::closeSock(s); return; }
            box.setState("to " + host + ":" + std::to_string(port));
            std::string m;
            while (!box.stopping()) {
                if (!box.pop(m, 200)) continue;
                if (sendto(s, m.data(), (int)m.size(), 0, (sockaddr*)&a, al) >= 0) box.sent++;
            }
            plnet::closeSock(s);
        });
    }
    void process(const std::vector<const Stream*>& in) override {
        ensureLink();
        // 1472 bytes: one Ethernet frame, what GNU Radio's UDP blocks use
        sendStream(in[0], choice("fr"), choice("fr") != 1, (RawFmt)choice("raw"), 1472);
    }
};

// TCP server: every client that connects gets the stream (plain, KISS or ZeroMQ PUB framing)
class TcpServerSink : public NetSink {
public:
    enum Mode { Plain, Kiss, Zmq } mode;
    explicit TcpServerSink(Mode m) : mode(m) {
        ins = {{"in", m == Kiss ? PT::Frames : PT::All}};
        category = "Network";
        if (m == Plain) { type = "tcpsink"; title = "TCP server (send)"; addNum("port", "Port", 5006, 1, 65535, 1, ""); }
        if (m == Kiss) { type = "kiss"; title = "KISS TCP server (AX.25)"; addNum("port", "Port", 8001, 1, 65535, 1, ""); }
        if (m == Zmq) { type = "zmqpub"; title = "ZeroMQ PUB (send)"; addNum("port", "Port", 5557, 1, 65535, 1, ""); }
        addChoice("who", "Accept", {"this computer only", "the whole network"});
        if (m != Kiss) {
            addChoice("raw", "Samples as", {rawFmtNames().begin(), rawFmtNames().end() - 1});
            addChoice("fr", "Frames as", frameFmtNames());
        }
    }
    void startLink() override {
        const int port = (int)num("port");
        const bool any = choice("who") == 1;
        const Mode m = mode;
        box.start([this, port, any, m]() {
            std::string err;
            plnet::sock_t ls = plnet::listenTcp(port, any, err);
            if (ls == plnet::BAD) { box.setState(err); return; }
            std::vector<plnet::sock_t> cl;
            const std::string hello = m == Zmq ? plnet::zmtp::greeting(true) + plnet::zmtp::ready("PUB") : std::string();
            std::string msg;
            auto stateNow = [&]() { box.clients = (int)cl.size(); box.setState("port " + std::to_string(port) + ", " + std::to_string(cl.size()) + (cl.size() == 1 ? " client" : " clients")); };
            stateNow();
            while (!box.stopping()) {
                for (;;) {   // new clients
                    plnet::sock_t c = accept(ls, nullptr, nullptr);
                    if (c == plnet::BAD) break;
                    plnet::noSigPipe(c);
                    plnet::setNonBlocking(c);
                    if (!hello.empty() && !plnet::sendAll(c, hello.data(), hello.size(), 1000)) { plnet::closeSock(c); continue; }
                    cl.push_back(c);
                    stateNow();
                }
                // what the clients send (ZeroMQ subscriptions, a TNC client's frames) is not used; a
                // client that closed reads 0
                for (size_t i = 0; i < cl.size();) {
                    char buf[2048];
                    bool gone = false;
                    while (plnet::waitSock(cl[i], true, 0)) { const int k = recv(cl[i], buf, sizeof(buf), 0); if (k <= 0) { gone = true; break; } }
                    if (gone) { plnet::closeSock(cl[i]); cl.erase(cl.begin() + i); stateNow(); } else i++;
                }
                if (!box.pop(msg, 100)) continue;
                if (cl.empty()) continue;   // nobody listening: dropped
                for (size_t i = 0; i < cl.size();) {
                    if (plnet::sendAll(cl[i], msg.data(), msg.size(), 500)) i++;
                    else { plnet::closeSock(cl[i]); cl.erase(cl.begin() + i); stateNow(); }   // too slow / gone
                }
                box.sent++;
            }
            for (auto c : cl) plnet::closeSock(c);
            plnet::closeSock(ls);
        });
    }
    void process(const std::vector<const Stream*>& in) override {
        ensureLink();
        if (!in[0]) return;
        if (mode == Kiss) {
            for (const auto& f : in[0]->frames) box.push(plnet::kiss::wrap(f.data(), f.size()));
            return;
        }
        const int fr = choice("fr");
        if (mode == Zmq) sendStream(in[0], fr, false, (RawFmt)choice("raw"), 1 << 16, [](std::string m) { return plnet::zmtp::frame(m); });
        else sendStream(in[0], fr, fr != 1, (RawFmt)choice("raw"), 1 << 16);
    }
};

// MQTT: each frame one message (JSON by default) on a topic
class MqttSink : public NetSink {
public:
    MqttSink() {
        type = "mqtt"; title = "MQTT publish"; category = "Network"; ins = {{"frames", PT::Frames}};
        addText("host", "Broker", "127.0.0.1");
        addNum("port", "Port", 1883, 1, 65535, 1, "");
        addText("topic", "Topic", "orbitsdr/pipeline");
        addChoice("fr", "Payload", frameFmtNames());
        addChoice("retain", "Retain", {"no", "yes (the last value stays)"});
        addText("user", "User (optional)", "");
        addText("pass", "Password (optional)", "");
        addText("cid", "Client id", "orbitsdr");
    }
    void startLink() override {
        const std::string host = text("host"), user = text("user"), pass = text("pass");
        std::string cid = text("cid");
        if (cid.empty()) cid = "orbitsdr";
        cid += "-" + std::to_string(id) + "-" + std::to_string((unsigned)(std::chrono::steady_clock::now().time_since_epoch().count() & 0xFFFF));
        const int port = (int)num("port");
        box.start([this, host, port, user, pass, cid]() {
            const int keep = 30;
            while (!box.stopping()) {
                std::string err;
                box.setState("connecting to " + host);
                plnet::sock_t s = plnet::connectTcp(host, port, 3000, err);
                if (s != plnet::BAD) {
                    const std::string c = plnet::mqtt::connectPkt(cid, user, pass, keep);
                    if (!plnet::sendAll(s, c.data(), c.size()) || !plnet::mqtt::readConnack(s, err)) { plnet::closeSock(s); s = plnet::BAD; if (err.empty()) err = "broker closed"; }
                }
                if (s == plnet::BAD) { box.setState(err + " (retrying)"); box.nap(3000); continue; }
                box.setState("connected to " + host);
                auto lastSend = std::chrono::steady_clock::now();
                std::string msg;
                bool ok = true;
                while (ok && !box.stopping()) {
                    if (box.pop(msg, 1000)) { ok = plnet::sendAll(s, msg.data(), msg.size()); if (ok) box.sent++; lastSend = std::chrono::steady_clock::now(); }
                    if (std::chrono::steady_clock::now() - lastSend > std::chrono::seconds(keep / 2)) {
                        const std::string p = plnet::mqtt::pingPkt();
                        ok = plnet::sendAll(s, p.data(), p.size());
                        lastSend = std::chrono::steady_clock::now();
                    }
                    char buf[256];   // PINGRESP and anything else the broker says
                    while (ok && plnet::waitSock(s, true, 0)) { if (recv(s, buf, sizeof(buf), 0) <= 0) ok = false; }
                }
                plnet::closeSock(s);
                if (!box.stopping()) { box.setState("connection lost (retrying)"); box.nap(2000); }
            }
        });
    }
    void process(const std::vector<const Stream*>& in) override {
        ensureLink();
        if (!in[0]) return;
        const std::string topic = text("topic");
        const bool retain = choice("retain") == 1;
        for (const auto& f : in[0]->frames) box.push(plnet::mqtt::publishPkt(topic, encodeFrame(f, *in[0], choice("fr"), false), retain));
    }
};

// ---------------------------------------------------------------------
//  JSON lines, message log
// ---------------------------------------------------------------------
// One JSON object per frame: to stdout (headless mode: `orbitsdr --run ... | jq`) and / or a file
class JsonOut : public Block {
    std::ofstream f;
    std::string openPath;
    long long n = 0;
public:
    JsonOut() {
        type = "jsonout"; title = "JSON lines (stdout / file)"; category = "Network"; ins = {{"frames", PT::Frames}};
        addChoice("to", "Write to", {"stdout", "file", "stdout and file"});
        addText("path", "File (empty: recordings folder)", "");
        showOnly("path", "to", {1, 2});
    }
    std::string status() const override { return std::to_string(n) + " lines" + (f.is_open() ? "  -> " + openPath : ""); }
    void process(const std::vector<const Stream*>& in) override {
        if (!in[0] || in[0]->frames.empty()) return;
        const int to = choice("to");
        if (to >= 1 && !f.is_open()) {
            openPath = text("path").empty() ? outPath("pipeline", ".jsonl") : text("path");
            f.open(openPath, std::ios::app);
        }
        if (to == 0 && f.is_open()) f.close();
        for (const auto& fr : in[0]->frames) {
            const std::string line = frameJson(fr, *in[0]) + "\n";
            if (to != 1) std::fwrite(line.data(), 1, line.size(), stdout);
            if (to >= 1 && f.is_open()) f << line;
            n++;
        }
        if (to != 1) std::fflush(stdout);
        if (f.is_open()) f.flush();
    }
};

inline std::string safeFileName(std::string s) {
    for (auto& c : s) if (!std::isalnum((unsigned char)c) && c != '-' && c != '_' && c != '.') c = '_';
    return s.empty() ? std::string("pipeline") : s;
}

// The log of a decoder made of a pipeline: every message with its time and frequency, kept
// in a file of the chain's own (pipeline_logs/<chain>.log in the settings folder) over all
// sessions, like the built-in decoders' logs
class MessageLog : public Block {
    ModuleLog log;
    std::string logFor;
    std::deque<std::string> lines;
    long long n = 0;
public:
    MessageLog() {
        type = "msglog"; title = "Message log"; category = "Network"; ins = {{"frames", PT::Frames}};
        addChoice("f", "Show", {"auto (AX.25 / text / hex)", "text", "hex", "hex + text"});
        addChoice("file", "Log file", {"yes (pipeline_logs/<chain>.log)", "no"});
    }
    std::string status() const override { return std::to_string(n) + " messages" + (logFor.empty() ? "" : "  (log: " + logFor + ")"); }
    std::vector<std::string> buttons() const override { return {"Open log", "Export", "Copy", "Clear"}; }
    void onButton(int i) override {
        if (i == 0) log.openLogFile();
        else if (i == 1) log.exportSession(hooks().recordDir ? hooks().recordDir() : ".", "pipeline_" + safeFileName(logFor));
        else if (i == 2) { std::string t; for (const auto& l : lines) t += l + "\n"; sf::Clipboard::setString(sf::String::fromUtf8(t.begin(), t.end())); }
        else lines.clear();
    }
    sf::Vector2f viewSize() const override { return {520.0f, 200.0f}; }
    void process(const std::vector<const Stream*>& in) override {
        if (!in[0] || in[0]->frames.empty()) return;
        const std::string chain = runningChain() ? *runningChain() : std::string("pipeline");
        if (choice("file") == 0 && chain != logFor && hooks().storePath) {
            std::error_code ec;
            const auto dir = std::filesystem::path(hooks().storePath()).parent_path() / "pipeline_logs";
            std::filesystem::create_directories(dir, ec);
            log.setPath((dir / (safeFileName(chain) + ".log")).string());
            logFor = chain;
        }
        if (choice("file") == 1 && !logFor.empty()) { log.setPath(""); logFor.clear(); }
        for (const auto& f : in[0]->frames) {
            std::string body;
            const int m = choice("f");
            if (m == 0) { body = ax25Text(f); if (body.empty()) body = looksText(f) ? asText(f) : hexOf(f, true); }
            else if (m == 1) body = asText(f);
            else if (m == 2) body = hexOf(f, true);
            else body = hexOf(f, true) + "  | " + asText(f);
            char fq[40] = "";
            if (in[0]->freqHz != 0.0) std::snprintf(fq, sizeof(fq), "%.4f MHz  ", in[0]->freqHz / 1e6);
            const std::string line = std::string(fq) + body;
            log.add(line);   // (the log adds the date and time)
            const double t = ioNow();
            const std::time_t tt = (std::time_t)t;
            char ts[16];
            std::strftime(ts, sizeof(ts), "%H:%M:%S  ", std::localtime(&tt));
            lines.push_back(ts + line);
            while (lines.size() > 2000) lines.pop_front();
            n++;
        }
    }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        d.rect(r, sf::Color(6, 12, 8), sf::Color(50, 70, 55));
        const float lh = 13.0f;
        const int rows = std::max(1, (int)((r.size.y - 4) / lh));
        float y = r.position.y + 2;
        const size_t from = lines.size() > (size_t)rows ? lines.size() - rows : 0;
        for (size_t k = from; k < lines.size(); k++) {
            std::string t = lines[k];
            while (!t.empty() && d.width(t, 10) > r.size.x - 8) t.pop_back();
            d.text(t, r.position.x + 4, y, 10, sf::Color(140, 255, 160));
            y += lh;
        }
        if (lines.empty()) d.text("waiting for messages", r.position.x + 6, r.position.y + 4, 11, sf::Color(90, 120, 95));
    }
};

// ---------------------------------------------------------------------
//  Position to map
// ---------------------------------------------------------------------
inline bool nmeaAngle(const std::string& v, const std::string& h, int degDigits, double& out) {
    if (v.size() < (size_t)degDigits + 2) return false;
    const double deg = std::atof(v.substr(0, degDigits).c_str()), mins = std::atof(v.substr(degDigits).c_str());
    out = deg + mins / 60.0;
    if (h == "S" || h == "W") out = -out;
    return !h.empty();
}
// $xxGGA / $xxRMC (any talker): lat, lon (and speed, course from RMC)
inline bool parseNmea(const std::string& line, PosReport& r) {
    size_t p = line.find('$');
    while (p != std::string::npos) {
        std::string s = line.substr(p + 1);
        const size_t star = s.find('*');
        if (star != std::string::npos) s = s.substr(0, star);
        std::vector<std::string> f;
        std::string cur;
        for (char c : s) { if (c == ',') { f.push_back(cur); cur.clear(); } else if (c != '\r' && c != '\n') cur += c; }
        f.push_back(cur);
        if (!f.empty() && f[0].size() == 5) {
            const std::string kind = f[0].substr(2);
            if (kind == "GGA" && f.size() > 6 && f[6] != "0" && nmeaAngle(f[2], f[3], 2, r.lat) && nmeaAngle(f[4], f[5], 3, r.lon)) {
                if (f.size() > 9 && !f[9].empty()) r.altM = std::atof(f[9].c_str());
                return true;
            }
            if (kind == "RMC" && f.size() > 8 && f[2] == "A" && nmeaAngle(f[3], f[4], 2, r.lat) && nmeaAngle(f[5], f[6], 3, r.lon)) {
                if (!f[7].empty()) r.speedKn = std::atof(f[7].c_str());
                if (!f[8].empty()) r.courseDeg = std::atof(f[8].c_str());
                return true;
            }
        }
        p = line.find('$', p + 1);
    }
    return false;
}

class MapSink : public Block {
    long long n = 0, bad = 0;
    std::string last;
    bool tryParse(const std::vector<uint8_t>& f, int mode, PosReport& r) const {
        const std::string txt(f.begin(), f.end());
        auto aprsText = [&](const std::string& t) {
            PosReport a;
            if (!aprspos::parse(t, a)) return false;
            r = a; return true;
        };
        if (mode == 0 || mode == 1) { const std::string ax = ax25Text(f); if (!ax.empty() && aprsText(ax)) return true; if (mode == 1) return false; }
        if (mode == 0 || mode == 2) { if (aprsText(asText(f))) return true; if (mode == 2) return false; }
        if (mode == 0 || mode == 3) { if (parseNmea(txt, r)) return true; if (mode == 3) return false; }
        if (mode == 0 || mode == 4) {
            orbit::JsonValue v;
            if (orbit::parseJson(txt, v) && v.type == orbit::JsonValue::Object) {
                const orbit::JsonValue* la = v.get("lat"); if (!la) la = v.get("latitude");
                const orbit::JsonValue* lo = v.get("lon"); if (!lo) lo = v.get("lng"); if (!lo) lo = v.get("longitude");
                if (la && lo && la->type == orbit::JsonValue::Number && lo->type == orbit::JsonValue::Number) {
                    r.lat = la->num; r.lon = lo->num;
                    r.id = v.getString("id", v.getString("name", ""));
                    r.label = v.getString("label", v.getString("name", r.id));
                    r.info = v.getString("info", "");
                    if (const auto* al = v.get("alt")) if (al->type == orbit::JsonValue::Number) r.altM = al->num;
                    return true;
                }
            }
            if (mode == 4) return false;
        }
        if (mode == 0 || mode == 5) {   // "id,lat,lon[,label[,info]]" or "lat,lon"
            std::vector<std::string> c;
            std::string cur;
            for (char ch : asText(f)) { if (ch == ',' || ch == ';') { c.push_back(cur); cur.clear(); } else cur += ch; }
            c.push_back(cur);
            auto isNum = [](const std::string& s, double& v) { char* e = nullptr; v = std::strtod(s.c_str(), &e); return e != s.c_str(); };
            double a, b;
            if (c.size() >= 3 && isNum(c[1], a) && isNum(c[2], b)) { r.id = c[0]; r.lat = a; r.lon = b; if (c.size() > 3) r.label = c[3]; if (c.size() > 4) r.info = c[4]; return true; }
            if (c.size() == 2 && isNum(c[0], a) && isNum(c[1], b)) { r.lat = a; r.lon = b; return true; }
            if (mode == 5) return false;
        }
        if (mode == 6) {   // binary: int32 lat / lon at offsets, times a scale
            const size_t la = (size_t)num("latoff"), lo = (size_t)num("lonoff");
            if (f.size() < std::max(la, lo) + 4) return false;
            auto rd = [&](size_t o) {
                uint32_t u = choice("endian") == 0 ? (uint32_t)f[o] | (uint32_t)f[o + 1] << 8 | (uint32_t)f[o + 2] << 16 | (uint32_t)f[o + 3] << 24
                                                   : (uint32_t)f[o] << 24 | (uint32_t)f[o + 1] << 16 | (uint32_t)f[o + 2] << 8 | (uint32_t)f[o + 3];
                if (choice("bint") == 1) { float x; std::memcpy(&x, &u, 4); return (double)x; }
                return (double)(int32_t)u * num("scale");
            };
            r.lat = rd(la); r.lon = rd(lo);
            return true;
        }
        return false;
    }
public:
    MapSink() {
        type = "mapsink"; title = "Position to map"; category = "Network"; ins = {{"frames", PT::Frames}};
        addChoice("mode", "Frames carry", {"anything (try them all)", "APRS in AX.25 frames", "APRS text (SRC>DST:...)", "NMEA ($GPGGA / $GPRMC)",
                                          "JSON {\"lat\", \"lon\", \"id\"}", "text: id,lat,lon[,label[,info]]", "bytes: lat / lon at offsets"});
        addText("name", "Name (when the frame has none)", "");
        addNum("latoff", "Latitude at byte", 0, 0, 4096, 1, "");
        addNum("lonoff", "Longitude at byte", 4, 0, 4096, 1, "");
        addChoice("bint", "Number", {"int32 x scale", "float32"});
        addNum("scale", "Scale", 1e-7, 1e-9, 1, 1e-7, "", 9);
        addChoice("endian", "Byte order", {"little endian", "big endian"});
        for (const char* k : {"latoff", "lonoff", "bint", "scale", "endian"}) showOnly(k, "mode", {6});
    }
    std::string status() const override { return std::to_string(n) + " positions" + (bad ? ", " + std::to_string(bad) + " not understood" : "") + (last.empty() ? "" : "  " + last); }
    void process(const std::vector<const Stream*>& in) override {
        if (!in[0]) return;
        for (const auto& f : in[0]->frames) {
            PosReport r;
            if (!tryParse(f, choice("mode"), r)) { bad++; continue; }
            r.kind = PosKind::PIPE;
            const std::string chain = runningChain() ? *runningChain() : std::string("pipeline");
            if (r.id.empty()) r.id = text("name").empty() ? chain : text("name");
            if (r.label.empty()) r.label = r.id;
            std::string extra = chain;
            if (in[0]->freqHz != 0.0) { char b[32]; std::snprintf(b, sizeof(b), "  %.4f MHz", in[0]->freqHz / 1e6); extra += b; }
            r.info = r.info.empty() ? extra : r.info + "  (" + extra + ")";
            positionBus().report(r);
            char b[64];
            std::snprintf(b, sizeof(b), "%s %.5f %.5f", r.id.c_str(), r.lat, r.lon);
            last = b;
            n++;
        }
    }
};

// ---------------------------------------------------------------------
//  Tune: what makes a chain a decoder of one signal - its frequency and
//  channel width (the receiver's orange Analyzer channel goes there, the
//  radio retunes when it is outside the band), and Doppler: the map's
//  satellite tracking moves that channel (Track a satellite in MAP).
// ---------------------------------------------------------------------
class TuneBlock : public Block {
    std::string msg;
    bool startDone = false;
public:
    TuneBlock() {
        type = "tune"; title = "Tune (the decoder's frequency, Doppler)"; category = "Sources";
        Param& p = addChoice("rx", "Receiver", {});
        p.dynamic = true; p.keyFirstWord = true;
        p.source = []() { return hooks().receivers ? hooks().receivers() : std::vector<std::string>(); };
        refreshChoices();
        addNum("f", "Frequency", 137.1, 0.01, 30000, 0.0025, "MHz", 4);
        addNum("w", "Channel width", 40000, 500, 10e6, 500, "Hz");
        addChoice("when", "Tune", {"when the chain starts (and when changed)", "only with Tune now"});
        addChoice("dop", "Doppler", {"no", "satellite tracking (MAP) moves the channel"});
    }
    int rxId() const {
        const std::string s = param("rx") ? param("rx")->show() : std::string();
        return s.size() > 2 && s[0] == 'R' && s[1] == 'X' ? std::atoi(s.c_str() + 2) : -1;
    }
    void request() {
        if (!hooks().tuneChannel) { msg = "headless: use --freq and --chan-offset / --chan-width"; return; }
        if (rxId() < 0) { msg = "choose the receiver"; return; }
        msg = hooks().tuneChannel(rxId(), num("f") * 1e6, num("w"), choice("dop") == 1);
    }
    std::vector<std::string> buttons() const override { return {"Tune now"}; }
    void onButton(int) override { request(); }
    std::string status() const override { return msg.empty() ? "the receiver's Analyzer channel goes to this frequency" : msg; }
    void process(const std::vector<const Stream*>&) override {
        if (choice("when") == 0 && (changed(1.0) || !startDone)) { startDone = true; request(); }
    }
};

// ---------------------------------------------------------------------
//  Sources: a file, the network
// ---------------------------------------------------------------------
// Headless runs (`--fast`): files are read as fast as the chain can take them
inline bool& fastFiles() { static bool f = false; return f; }

// An I/Q or audio recording: WAV (PCM 8 / 16 bit, float), SigMF (.sigmf-meta / -data) or raw
struct RecordingReader {
    std::ifstream f;
    RawFmt fmt = RawFmt::CF32;
    bool u8wav = false;            // 8-bit WAV: unsigned bytes
    double rate = 0.0, freq = 0.0;
    uint64_t start = 0, length = 0, pos = 0;
    std::string err, kind;

    static std::string lower(std::string s) { for (auto& c : s) c = (char)std::tolower((unsigned char)c); return s; }
    // fmtChoice: 0 auto, else RawFmt + 1
    bool open(const std::string& path, int fmtChoice, double rateParam) {
        f.close(); f.clear(); err.clear(); pos = 0; freq = 0.0; rate = rateParam; u8wav = false;
        std::string data = path, ext = lower(std::filesystem::path(path).extension().string());
        if (ext == ".sigmf-meta" || ext == ".sigmf-data" || ext == ".sigmf") {
            std::filesystem::path base(path);
            base.replace_extension("");
            const std::string meta = base.string() + ".sigmf-meta";
            data = base.string() + ".sigmf-data";
            std::ifstream m(meta, std::ios::binary);
            if (!m) { err = "no " + meta; return false; }
            std::stringstream ss; ss << m.rdbuf();
            orbit::JsonValue v;
            if (!orbit::parseJson(ss.str(), v)) { err = "not SigMF JSON: " + meta; return false; }
            const orbit::JsonValue* g = v.get("global");
            const std::string dt = g ? g->getString("core:datatype", "") : "";
            if (g) rate = g->getNumber("core:sample_rate", rateParam);
            if (const orbit::JsonValue* caps = v.get("captures")) if (caps->type == orbit::JsonValue::Array && !caps->arr.empty())
                freq = caps->arr[0].getNumber("core:frequency", 0.0);
            static const std::map<std::string, RawFmt> dts = {{"cf32_le", RawFmt::CF32}, {"cf32", RawFmt::CF32}, {"ci16_le", RawFmt::CS16}, {"ci16", RawFmt::CS16},
                                                              {"ci8", RawFmt::CS8}, {"cu8", RawFmt::CU8}, {"rf32_le", RawFmt::F32}, {"ri16_le", RawFmt::S16}};
            const auto it = dts.find(dt);
            if (it == dts.end()) { err = "SigMF datatype \"" + dt + "\" not supported (cf32_le, ci16_le, ci8, cu8, rf32_le, ri16_le)"; return false; }
            fmt = it->second;
            kind = "SigMF " + dt;
        }
        f.open(data, std::ios::binary);
        if (!f) { err = "cannot open " + data; return false; }
        f.seekg(0, std::ios::end);
        const uint64_t size = (uint64_t)f.tellg();
        f.seekg(0);
        start = 0; length = size;
        char id[12] = {};
        f.read(id, 12);
        const bool wav = f.gcount() == 12 && std::memcmp(id, "RIFF", 4) == 0 && std::memcmp(id + 8, "WAVE", 4) == 0;
        if (kind.rfind("SigMF", 0) == 0) { f.clear(); f.seekg(0); }
        else if (wav && (fmtChoice == 0)) {
            uint16_t af = 1, ch = 2, bps = 16; uint32_t sr = 0;
            bool gotData = false;
            while (f) {
                char cid[4]; uint32_t cs = 0;
                f.read(cid, 4); f.read((char*)&cs, 4);
                if (f.gcount() < 4) break;
                if (std::memcmp(cid, "fmt ", 4) == 0) {
                    uint32_t br; uint16_t ba;
                    f.read((char*)&af, 2); f.read((char*)&ch, 2); f.read((char*)&sr, 4); f.read((char*)&br, 4); f.read((char*)&ba, 2); f.read((char*)&bps, 2);
                    if (cs > 16) f.seekg(cs - 16, std::ios::cur);
                } else if (std::memcmp(cid, "data", 4) == 0) {
                    start = (uint64_t)f.tellg();
                    length = size - start;   // (the header's size is wrong for files over 4 GB)
                    gotData = true;
                    break;
                } else f.seekg(cs + (cs & 1), std::ios::cur);
            }
            if (!gotData) { err = "WAV without data"; return false; }
            if (af == 0xFFFE) af = bps == 32 ? 3 : 1;   // WAVE_FORMAT_EXTENSIBLE: by its bits
            rate = sr;
            const bool iq = ch == 2;
            if (af == 3 && bps == 32) fmt = iq ? RawFmt::CF32 : RawFmt::F32;
            else if (af == 1 && bps == 16) fmt = iq ? RawFmt::CS16 : RawFmt::S16;
            else if (af == 1 && bps == 8) { fmt = iq ? RawFmt::CU8 : RawFmt::CU8; u8wav = !iq; }
            else { err = "WAV format not supported (PCM 8 / 16 bit or float 32)"; return false; }
            if (ch > 2) { err = "WAV with more than 2 channels"; return false; }
            kind = std::string("WAV ") + (iq ? "I/Q " : "mono ") + std::to_string(bps) + " bit";
        } else {
            f.clear(); f.seekg(0);
            if (fmtChoice > 0) fmt = (RawFmt)(fmtChoice - 1);
            else {
                static const std::map<std::string, RawFmt> exts = {{".cf32", RawFmt::CF32}, {".cfile", RawFmt::CF32}, {".fc32", RawFmt::CF32}, {".raw", RawFmt::CF32},
                    {".iq", RawFmt::CF32}, {".cs16", RawFmt::CS16}, {".ci16", RawFmt::CS16}, {".sc16", RawFmt::CS16}, {".cs8", RawFmt::CS8}, {".ci8", RawFmt::CS8},
                    {".cu8", RawFmt::CU8}, {".bin", RawFmt::CU8}, {".f32", RawFmt::F32}, {".rf32", RawFmt::F32}, {".s16", RawFmt::S16}, {".pcm", RawFmt::S16}};
                const auto it = exts.find(ext);
                if (it == exts.end()) { err = "unknown file type " + ext + ": choose the Format"; return false; }
                fmt = it->second;
            }
            kind = "raw " + rawFmtNames()[(int)fmt].substr(0, rawFmtNames()[(int)fmt].find(' ', 5));
        }
        if (rate <= 0) { err = "set the Sample rate (the file does not say)"; return false; }
        if (fmt == RawFmt::Bytes) { err = "bytes are not samples"; return false; }
        f.clear();
        f.seekg((std::streamoff)start);
        return true;
    }
    bool iq() const { return u8wav ? false : rawIsIq(fmt); }
    size_t sampleBytes() const { return u8wav ? 1 : rawBytes(fmt); }
    // up to n samples; 0 at the end
    size_t read(size_t n, std::vector<CF>& oiq, std::vector<float>& ore) {
        const size_t bs = sampleBytes();
        const uint64_t left = (length - pos) / bs;
        n = (size_t)std::min<uint64_t>(n, left);
        if (n == 0 || !f) return 0;
        std::vector<uint8_t> buf(n * bs);
        f.read((char*)buf.data(), (std::streamsize)buf.size());
        const size_t got = (size_t)f.gcount() / bs;
        pos += (uint64_t)got * bs;
        if (u8wav) { for (size_t i = 0; i < got; i++) ore.push_back((buf[i] - 128) / 128.0f); return got; }
        decodeRaw(buf.data(), got * bs, fmt, oiq, ore);
        return got;
    }
    void rewind() { f.clear(); f.seekg((std::streamoff)start); pos = 0; }
    double progress() const { return length ? (double)pos / length : 0.0; }
    double seconds() const { return rate > 0 ? (double)(length / sampleBytes()) / rate : 0.0; }
};

class FileSourceBlock : public Block {
    RecordingReader rd;
    std::string openPath;
    int openVersion = -1;
    bool ok = false, ended = false;
    GenClock clk;
    std::string msg;
public:
    FileSourceBlock() {
        type = "filesrc"; title = "File source (I/Q / audio)"; category = "Sources";
        setOuts({{"I/Q", PT::IQ}, {"real", PT::Real}});
        addText("path", "File", "").browse = []() { return hooks().openFileDialog ? hooks().openFileDialog() : std::string(); };
        std::vector<std::string> fm = {"auto (WAV, SigMF, by extension)"};
        for (size_t i = 0; i + 1 < rawFmtNames().size(); i++) fm.push_back(rawFmtNames()[i]);
        addChoice("fmt", "Format", fm);
        addNum("rate", "Sample rate (raw files)", 48000, 100, 100e6, 1000, "S/s");
        addNum("freq", "Frequency (0: from the file)", 0, 0, 100e9, 1000, "Hz");
        addChoice("speed", "Speed", {"real time", "2 x", "5 x", "10 x", "as fast as possible"});
        addChoice("loop", "At the end", {"start again", "stop"});
    }
    bool finished() const { return ended || (!ok && openVersion >= 0); }
    std::vector<std::string> buttons() const override { return {"Open file...", "Restart"}; }
    void onButton(int i) override {
        if (i == 0) wantBrowse = "path";
        else { rd.rewind(); ended = false; }
    }
    std::string status() const override {
        if (!ok) return msg.empty() ? "choose a file (Open file...)" : msg;
        char b[160];
        std::snprintf(b, sizeof(b), "%s, %.0f S/s, %.1f / %.1f s%s", rd.kind.c_str(), rd.rate, rd.progress() * rd.seconds(), rd.seconds(), ended ? " (ended)" : "");
        return b;
    }
    void process(const std::vector<const Stream*>&) override {
        Stream& oi = out[0]; Stream& orl = out[1];
        oi.clear(); orl.clear(); oi.type = PT::IQ; orl.type = PT::Real;
        if (openVersion != paramVersion) {
            openVersion = paramVersion;
            const std::string p = text("path");
            ended = false;
            if (p.empty()) { ok = false; msg.clear(); }
            else {
                ok = rd.open(p, choice("fmt"), num("rate"));
                msg = ok ? "" : rd.err;
                openPath = p;
                oi.newBurst = orl.newBurst = true;
            }
        }
        if (!ok) return;
        Stream& o = rd.iq() ? oi : orl;
        o.rate = rd.rate;
        o.freqHz = num("freq") > 0 ? num("freq") : rd.freq;
        (rd.iq() ? orl : oi).rate = 0;
        if (ended) return;
        static const double speeds[] = {1, 2, 5, 10, 0};
        const double sp = speeds[std::clamp(choice("speed"), 0, 4)];
        size_t n = (sp == 0 || fastFiles()) ? (size_t)std::min(1048576.0, std::max(65536.0, rd.rate * 0.1)) : clk.take(tick * sp, rd.rate);
        while (n > 0) {
            const size_t got = rd.read(n, oi.iq, orl.re);
            n -= got;
            if (got == 0) {
                if (choice("loop") == 0 && rd.length > 0) { rd.rewind(); o.newBurst = true; if (rd.read(1, oi.iq, orl.re) == 0) break; n = n > 0 ? n - 1 : 0; }
                else { ended = true; break; }
            }
        }
    }
};

// ---------------------------------------------------------------------
//  Signal bank: a folder of recordings, played back one at a time
// ---------------------------------------------------------------------
// The bank lives next to the other recordings (recordings folder / signal_bank). The WAV file
// block can drop its captures straight in here, and this block plays them: pick one from the list,
// switch between them, Delete removes the file. New captures appear within half a second.
inline std::string bankDir() {
    std::string dir = hooks().recordDir ? hooks().recordDir() : (hooks().imageDir ? hooks().imageDir() : std::string("."));
    std::filesystem::path d = std::filesystem::path(dir) / "signal_bank";
    std::error_code ec; std::filesystem::create_directories(d, ec);
    return d.string();
}
inline bool isRecordingExt(const std::string& ext) {
    static const std::set<std::string> e = {".wav", ".sigmf-meta", ".cf32", ".cfile", ".fc32", ".raw", ".iq",
        ".cs16", ".ci16", ".sc16", ".cs8", ".ci8", ".cu8", ".bin", ".f32", ".rf32", ".s16", ".pcm"};
    return e.count(ext) > 0;
}
// the bank's files, newest first (bare names; SigMF shows its -meta, the -data is hidden)
inline std::vector<std::string> bankFiles() {
    std::vector<std::pair<std::filesystem::file_time_type, std::string>> v;
    std::error_code ec;
    for (const auto& de : std::filesystem::directory_iterator(bankDir(), ec)) {
        if (!de.is_regular_file(ec)) continue;
        std::string ext = RecordingReader::lower(de.path().extension().string());
        if (!isRecordingExt(ext)) continue;
        v.emplace_back(de.last_write_time(ec), de.path().filename().string());
    }
    std::sort(v.begin(), v.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    std::vector<std::string> out;
    for (auto& p : v) out.push_back(p.second);
    return out;
}

class SignalBankBlock : public Block {
    RecordingReader rd;
    GenClock clk;
    std::string openName, msg;
    bool ok = false, ended = false, playBtn = false, wasRun = false;
    std::string exporting;   // the signal chosen when "Save as" was pressed

    static std::string strip(std::string s) {   // drop a trailing "(not available)" marker
        const std::string g = Block::GONE;
        if (s.size() > g.size() && s.compare(s.size() - g.size(), std::string::npos, g) == 0) s.erase(s.size() - g.size());
        return s;
    }
    std::string selected() const {
        const Param* p = param("sig");
        if (!p || (int)p->v < (int)p->fixed.size()) return "";   // the "(choose a signal)" placeholder
        return strip(p->show());
    }
    std::string pathOf(const std::string& name) const {
        return name.empty() ? std::string() : (std::filesystem::path(bankDir()) / name).string();
    }
    // the file(s) of a recording: SigMF is two
    static bool copyFile(const std::filesystem::path& from, const std::filesystem::path& to, std::string& err) {
        std::error_code ec;
        if (std::filesystem::equivalent(from, to, ec)) { err = "that is the same file"; return false; }
        std::filesystem::copy_file(from, to, std::filesystem::copy_options::overwrite_existing, ec);
        if (ec) err = ec.message();
        return !ec;
    }
    static bool copyRecording(std::filesystem::path from, std::filesystem::path to, std::string& err) {
        const std::string ext = RecordingReader::lower(from.extension().string());
        if (ext != ".sigmf-meta" && ext != ".sigmf-data") {
            if (to.extension().empty()) to += from.extension();
            return copyFile(from, to, err);
        }
        const std::string te = RecordingReader::lower(to.extension().string());
        if (te == ".sigmf-meta" || te == ".sigmf-data") to.replace_extension("");
        from.replace_extension("");
        for (const char* e : {".sigmf-meta", ".sigmf-data"}) if (!copyFile(from.string() + e, to.string() + e, err)) return false;
        return true;
    }
    // "Save as" and "Add file": the editor put the path the user chose into the hidden parameters
    void copies() {
        for (Param& p : params) {
            if (p.text.empty() || (p.key != "export" && p.key != "import")) continue;
            const std::string path = p.text;
            p.text.clear();
            std::string err;
            if (p.key == "export") {
                note2 = exporting.empty() ? "" : copyRecording(pathOf(exporting), path, err) ? "saved " + path : "not saved: " + err;
                continue;
            }
            const std::filesystem::path src(path);
            std::filesystem::path name = src.filename();
            if (RecordingReader::lower(name.extension().string()) == ".sigmf-data") name.replace_extension(".sigmf-meta");
            if (!isRecordingExt(RecordingReader::lower(name.extension().string()))) { note2 = "not a recording: " + name.string(); continue; }
            // never over a signal that is in the bank already
            std::error_code ec;
            const std::filesystem::path first = name;
            for (int k = 2; std::filesystem::exists(pathOf(name.string()), ec); k++) name = first.stem().string() + " (" + std::to_string(k) + ")" + first.extension().string();
            note2 = copyRecording(src, pathOf(name.string()), err) ? "added " + name.string() : "not added: " + err;
        }
    }
    std::string note2;
    void openSelected() {
        ok = false; ended = false; msg.clear();
        const std::string name = selected();
        if (name.empty()) return;
        ok = rd.open(pathOf(name), choice("fmt"), num("rate"));
        msg = ok ? "" : rd.err;
        // "433.9200_MHz_pipeline_iq_...": the WAV file block's names
        const size_t mhz = name.find("_MHz_");
        if (ok && rd.freq <= 0 && mhz != std::string::npos) rd.freq = std::max(0.0, std::atof(name.c_str())) * 1e6;
    }
public:
    SignalBankBlock() {
        type = "sigbank"; title = "Signal bank (record / replay)"; category = "Sources";
        setOuts({{"I/Q", PT::IQ}, {"real", PT::Real}});
        Param& sig = addChoice("sig", "Signal", {"(choose a signal)"});
        sig.dynamic = true; sig.fixed = {"(choose a signal)"};
        sig.source = []() { return bankFiles(); };
        std::vector<std::string> fm = {"auto (WAV, SigMF, by extension)"};
        for (size_t i = 0; i + 1 < rawFmtNames().size(); i++) fm.push_back(rawFmtNames()[i]);
        addChoice("fmt", "Format", fm);
        addNum("rate", "Sample rate (raw files)", 2000000, 100, 100e6, 1000, "S/s");
        addNum("freq", "Frequency (0: from the file)", 0, 0, 100e9, 1000, "Hz");
        addChoice("speed", "Speed", {"real time", "2 x", "5 x", "10 x", "as fast as possible"});
        addChoice("loop", "At the end", {"start again", "play once and stop"});
        addText("export", "Save as", "").hidden = true;
        addText("import", "Add file", "").hidden = true;
        for (Param& p : params) {
            if (p.key == "import") p.browse = []() { return hooks().openFileDialog ? hooks().openFileDialog() : std::string(); };
            if (p.key == "export") p.browse = [this]() { return hooks().saveCopyDialog ? hooks().saveCopyDialog(exporting) : std::string(); };
        }
        addChoice("start", "Play", {"with the Play button", "when a transmitter here keys up", "at once (headless, tests)"});
    }
    std::vector<std::string> buttons() const override { return {playBtn ? "Stop" : "Play", "Delete", "Save as", "Add"}; }
    void onButton(int i) override {
        if (i == 0) { playBtn = !playBtn; if (playBtn) { rd.rewind(); ended = false; } return; }
        if (i == 2) { exporting = selected(); if (!exporting.empty()) wantBrowse = "export"; else note2 = "pick a signal first"; return; }
        if (i == 3) { wantBrowse = "import"; return; }
        // Delete: remove the selected file from the bank (and SigMF's -data with it)
        const std::string name = selected();
        if (name.empty()) return;
        rd.f.close(); ok = false; openName.clear();
        std::error_code ec;
        std::filesystem::path p = pathOf(name);
        std::filesystem::remove(p, ec);
        if (RecordingReader::lower(p.extension().string()) == ".sigmf-meta") {
            std::filesystem::path d = p; d.replace_extension(""); d += ".sigmf-data";
            std::filesystem::remove(d, ec);
        }
        for (auto& pr : params) if (pr.key == "sig") pr.v = 0;   // back to the placeholder
        playBtn = false; note2.clear(); msg = "deleted " + name;
        paramVersion++; wantsSave = true;
    }
    std::string status() const override {
        if (!ok) {
            if (!msg.empty()) return msg;
            if (!note2.empty()) return note2;
            return selected().empty() ? "pick a signal (record one with the WAV file block, or drop files in the bank)" : "opening...";
        }
        char b[180];
        std::snprintf(b, sizeof(b), "%s, %.0f S/s, %.2f / %.2f s%s", rd.kind.c_str(), rd.rate,
                      rd.progress() * rd.seconds(), rd.seconds(), ended ? " (ended)" : (playBtn || choice("start") != 0 ? "" : " (press Play)"));
        std::string s = b;
        if (rd.freq > 0) { std::snprintf(b, sizeof(b), "%.4f MHz, ", rd.freq / 1e6); s = b + s; }
        if (rd.iq() && rd.rate > HackRfTx::MAX_IN_RATE) s += "  ! above 8 MS/s: a HackRF can't transmit it, put a Resample (I/Q) behind it";
        return note2.empty() ? s : s + "  - " + note2;
    }
    void process(const std::vector<const Stream*>&) override {
        copies();
        Stream& oi = out[0]; Stream& orl = out[1];
        oi.clear(); orl.clear(); oi.type = PT::IQ; orl.type = PT::Real;
        const std::string name = selected();
        if (name != openName) { openName = name; note2.clear(); openSelected(); oi.newBurst = orl.newBurst = true; }
        if (!ok) return;
        const int sm = choice("start");
        const bool keyOn = key && key->on;
        const bool run = sm == 0 ? playBtn : sm == 1 ? keyOn : true;
        Stream& o = rd.iq() ? oi : orl;
        o.rate = rd.rate;
        o.freqHz = num("freq") > 0 ? num("freq") : rd.freq;
        (rd.iq() ? orl : oi).rate = 0;
        if (run && !wasRun) { rd.rewind(); ended = false; o.newBurst = true; }
        wasRun = run;
        // linked to a transmitter: the start of the replay waits until it is on the air (the Morse ID plays first)
        const bool hold = sm == 1 && key && key->transmitters > 0 && !key->onAir;
        if (!run || hold || ended) return;
        static const double speeds[] = {1, 2, 5, 10, 0};
        const double sp = speeds[std::clamp(choice("speed"), 0, 4)];
        size_t n = (sp == 0 || fastFiles()) ? (size_t)std::min(1048576.0, std::max(65536.0, rd.rate * 0.1)) : clk.take(tick * sp, rd.rate);
        while (n > 0) {
            const size_t got = rd.read(n, oi.iq, orl.re);
            n -= got;
            if (got == 0) {
                if (choice("loop") == 0 && rd.length > 0) { rd.rewind(); o.newBurst = true; if (rd.read(1, oi.iq, orl.re) == 0) break; n = n > 0 ? n - 1 : 0; }
                else { ended = true; playBtn = false; if (sm == 1 && key) key->on = false; break; }
            }
        }
    }
};

// Network sources: a thread of their own receives, the pipeline thread takes what came
class NetSource : public Block {
protected:
    plnet::Outbox box;   // (here: a receiver thread; the queue holds what arrived)
    int linkVersion = -1;
    std::string rest;    // bytes of a sample not complete yet
    virtual void startLink() = 0;
    std::mutex qm;
    std::deque<std::string> inq;
    size_t inBytes = 0;
    void received(std::string m) {
        std::lock_guard<std::mutex> l(qm);
        inBytes += m.size();
        inq.push_back(std::move(m));
        while (inBytes > (32u << 20) && inq.size() > 1) { inBytes -= inq.front().size(); inq.pop_front(); box.dropped++; }
        box.sent++;
    }
public:
    NetSource() { setOuts({{"I/Q", PT::IQ}, {"real", PT::Real}, {"frames", PT::Frames}}); }
    ~NetSource() override { box.stop(); }
    void reset() override { linkVersion = -1; }
    void addFormat() {
        addChoice("fmt", "Format", rawFmtNames());
        addNum("rate", "Sample rate (of the stream)", 48000, 100, 100e6, 1000, "S/s");
        addNum("freq", "Frequency (tag, 0: none)", 0, 0, 100e9, 1000, "Hz");
        showOnly("rate", "fmt", {0, 1, 2, 3, 4, 5});
    }
    std::string status() const override {
        auto& b = const_cast<plnet::Outbox&>(box);
        std::string s = b.state() + "  got " + std::to_string(b.sent.load());
        if (b.dropped.load()) s += ", dropped " + std::to_string(b.dropped.load());
        return s;
    }
    void process(const std::vector<const Stream*>&) override {
        if (linkVersion != paramVersion) { linkVersion = paramVersion; box.stop(); { std::lock_guard<std::mutex> l(qm); inq.clear(); inBytes = 0; } rest.clear(); box.setState("starting"); startLink(); }
        Stream &oi = out[0], &orl = out[1], &of = out[2];
        oi.clear(); orl.clear(); of.clear();
        oi.type = PT::IQ; orl.type = PT::Real; of.type = PT::Frames;
        const RawFmt f = (RawFmt)choice("fmt");
        oi.rate = rawIsIq(f) ? num("rate") : 0; orl.rate = (f == RawFmt::F32 || f == RawFmt::S16) ? num("rate") : 0; of.rate = 0;
        for (auto* o : {&oi, &orl, &of}) o->freqHz = num("freq");
        std::deque<std::string> got;
        { std::lock_guard<std::mutex> l(qm); got.swap(inq); inBytes = 0; }
        for (auto& m : got) {
            if (f == RawFmt::Bytes) { of.frames.emplace_back(m.begin(), m.end()); continue; }
            rest += m;
            const size_t used = decodeRaw((const uint8_t*)rest.data(), rest.size(), f, oi.iq, orl.re);
            rest.erase(0, used);
        }
        if (!of.frames.empty()) of.newBurst = true;
    }
};

class UdpSource : public NetSource {
public:
    UdpSource() { type = "udpsrc"; title = "UDP receive"; category = "Sources"; addNum("port", "Port", 5005, 1, 65535, 1, ""); addChoice("who", "Accept", {"this computer only", "the whole network"}); addFormat(); }
    void startLink() override {
        const int port = (int)num("port");
        const bool any = choice("who") == 1;
        box.start([this, port, any]() {
            if (!plnet::init()) { box.setState("no network"); return; }
            plnet::sock_t s = socket(AF_INET, SOCK_DGRAM, 0);
            int one = 1; setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof(one));
            sockaddr_in a {}; a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port); a.sin_addr.s_addr = htonl(any ? INADDR_ANY : INADDR_LOOPBACK);
            if (s == plnet::BAD || bind(s, (sockaddr*)&a, sizeof(a)) != 0) { box.setState("port " + std::to_string(port) + " is taken"); plnet::closeSock(s); return; }
            box.setState("listening on " + std::to_string(port));
            std::vector<char> buf(65536);
            while (!box.stopping()) {
                if (!plnet::waitSock(s, true, 200)) continue;
                const int k = recv(s, buf.data(), (int)buf.size(), 0);
                if (k > 0) received(std::string(buf.data(), (size_t)k));
            }
            plnet::closeSock(s);
        });
    }
};

class TcpSource : public NetSource {
    bool zmq;
public:
    explicit TcpSource(bool z) : zmq(z) {
        type = z ? "zmqsub" : "tcpsrc"; title = z ? "ZeroMQ SUB (receive)" : "TCP client (receive)"; category = "Sources";
        addText("host", "Host", "127.0.0.1");
        addNum("port", "Port", z ? 5557 : 5006, 1, 65535, 1, "");
        addFormat();
        if (!z) addChoice("skip", "Skip at the start", {"nothing", "rtl_tcp header (12 bytes)"});
    }
    void startLink() override {
        const std::string host = text("host");
        const int port = (int)num("port");
        const bool skip12 = !zmq && choice("skip") == 1;
        const bool z = zmq;
        box.start([this, host, port, skip12, z]() {
            while (!box.stopping()) {
                std::string err;
                box.setState("connecting to " + host + ":" + std::to_string(port));
                plnet::sock_t s = plnet::connectTcp(host, port, 3000, err);
                if (s != plnet::BAD && z) {
                    if (!plnet::zmtp::clientHandshake(s, "SUB", err)) { plnet::closeSock(s); s = plnet::BAD; }
                    else {
                        // subscribe to everything (ZMTP 3.0 style: a message starting with 1)
                        const std::string sub = plnet::zmtp::frame(std::string(1, '\x01'));
                        plnet::sendAll(s, sub.data(), sub.size());
                    }
                }
                if (s == plnet::BAD) { box.setState(err + " (retrying)"); box.nap(2000); continue; }
                box.setState("connected to " + host + ":" + std::to_string(port));
                size_t toSkip = skip12 ? 12 : 0;
                std::vector<char> buf(65536);
                std::string part;   // ZeroMQ: the message being put together (multi-part)
                while (!box.stopping()) {
                    if (z) {
                        std::string d; bool cmd = false, more = false;
                        if (!plnet::waitSock(s, true, 200)) continue;
                        if (!plnet::zmtp::readFrame(s, d, cmd, more, 5000)) break;
                        if (cmd) continue;
                        part += d;
                        if (!more) { received(std::move(part)); part.clear(); }
                        continue;
                    }
                    if (!plnet::waitSock(s, true, 200)) continue;
                    const int k = recv(s, buf.data(), (int)buf.size(), 0);
                    if (k <= 0) break;
                    size_t from = 0;
                    if (toSkip) { from = std::min<size_t>(toSkip, (size_t)k); toSkip -= from; }
                    if ((size_t)k > from) received(std::string(buf.data() + from, (size_t)k - from));
                }
                plnet::closeSock(s);
                if (!box.stopping()) { box.setState("connection lost (retrying)"); box.nap(2000); }
            }
        });
    }
};
