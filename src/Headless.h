#pragma once
// =====================================================================
//  Headless mode: a pipeline without the window, e.g. on a Raspberry Pi
//  next to the antenna, and test vectors (a chain run on a recording or
//  on its own generators, its output checked).
//
//    orbitsdr --run CHAIN [--source SPEC] [--freq HZ] [--rate S/s] [--gain DB]
//             [--chan-offset HZ] [--chan-width HZ] [--seconds N] [--fast]
//             [--set ID.KEY=VALUE ...] [--no-print] [--quiet]
//             [--press ID.BUTTON[@SECONDS] ...]
//    orbitsdr --test FILE.test.json | FOLDER
//    orbitsdr --list-blocks
//
//  CHAIN: a chain file (.json), or the name of a saved chain / a preset.
//  SPEC:  none (only the chain's own sources: generators, File source,
//         UDP / TCP / ZeroMQ), file:PATH (a recording: WAV, SigMF, raw),
//         rtl_tcp://HOST:PORT, rtlsdr[:INDEX], sdrplay[:SERIAL],
//         mirisdr[:USB-PORT] (an RSP with the open source driver, e.g. mirisdr:1:3),
//         hackrf[:SERIAL] (the end of the serial number is enough)
//         (--hw NAME=VALUE: a radio option, e.g. antenna=1 for the RSPdx's port B).
//  The source's I/Q goes to the chain's Channel input, cut to a channel
//  (--chan-offset / --chan-width, like the orange Analyzer channel) or
//  whole. What reaches a display or a sink (Text display, AX.25, Message
//  log, ...) is printed as JSON lines on stdout; progress goes to stderr.
// =====================================================================

#include <csignal>
#include <cstdio>
#include <atomic>
#include <thread>

namespace headless {

inline std::atomic<bool>& stopFlag() { static std::atomic<bool> s {false}; return s; }
inline void onSignal(int) { stopFlag() = true; }

struct Options {
    std::string chain, source = "none";
    double freq = 0, rate = 0, gain = -1, chanOffset = 0, chanWidth = 0, seconds = 0;
    bool fast = false, quiet = false, print = true;
    std::vector<std::string> sets;   // "ID.KEY=VALUE"
    std::vector<std::string> presses;   // "ID.BUTTON[@SECONDS]": a block's button (0 = the first) pressed at that time
    std::vector<std::string> hw;     // "NAME=VALUE": radio options (antenna, bias_t, ppm ...)
    std::string baseDir;             // relative paths in a test are relative to its file
};

// Frames that reached each display / sink block (by block id)
struct Capture { std::map<int, std::vector<std::vector<uint8_t>>> frames; };

inline bool readFile(const std::string& p, std::string& out) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    std::stringstream ss; ss << f.rdbuf();
    out = ss.str();
    return true;
}

// a file; else a saved chain (pipelines.json); else a preset (its name or its file name)
inline bool chainJson(const std::string& spec, const std::string& baseDir, std::string& json, std::string& err) {
    for (const std::string& p : {spec, baseDir.empty() ? std::string() : (std::filesystem::path(baseDir) / spec).string()})
        if (!p.empty() && std::filesystem::is_regular_file(p) && readFile(p, json)) return true;
    auto& st = pl::PipelineStore::get();
    if (!st.loaded && pl::hooks().storePath) st.load(pl::hooks().storePath());
    if (st.indexOf(spec) >= 0) { json = st.items[st.indexOf(spec)].json; return true; }
    auto low = [](std::string s) { for (auto& c : s) c = (char)std::tolower((unsigned char)c); return s; };
    for (const auto& pr : pl::presets()) {
        const std::string stem = std::filesystem::path(pr.file).stem().string();
        if (pr.name == spec || stem == spec || stem.find(spec) == 0) { json = pr.json; return true; }
    }
    for (const auto& pr : pl::presets())   // a part of a preset's name ("POCSAG", "noaa apt")
        if (!spec.empty() && low(pr.name).find(low(spec)) != std::string::npos) { json = pr.json; return true; }
    err = "no chain \"" + spec + "\" (not a file, a saved chain or a preset)";
    return false;
}

// "12.m=Hello": block 12's parameter m (a number, a choice's index or a text); false: not this block
inline bool applySet(pl::Block* b, const std::string& s, std::string& err) {
    const size_t dot = s.find('.'), eq = s.find('=');
    if (dot == std::string::npos || eq == std::string::npos || eq < dot) { err = "--set wants ID.KEY=VALUE, got " + s; return false; }
    const int id = std::atoi(s.substr(0, dot).c_str());
    const std::string key = s.substr(dot + 1, eq - dot - 1), val = s.substr(eq + 1);
    if (!b || b->id != id) return false;
    for (auto& pr : b->params) {
        if (pr.key != key) continue;
        if (pr.kind == pl::Param::Text) pr.text = val;
        else if (pr.kind == pl::Param::Choice) {
            int idx = -1;
            for (size_t c = 0; c < pr.choices.size(); c++) if (pr.choices[c] == val || pr.choices[c].rfind(val, 0) == 0) { idx = (int)c; break; }
            pr.v = idx >= 0 ? idx : std::clamp(std::atof(val.c_str()), pr.lo, pr.hi);
        } else pr.v = std::clamp(std::atof(val.c_str()), pr.lo, pr.hi);
        b->paramVersion++;
        return true;
    }
    err = "--set: block " + std::to_string(id) + " (" + b->type + ") has no parameter " + key;
    return false;
}

inline bool shownType(const std::string& t) {
    static const std::set<std::string> s = {"text", "framesview", "ax25", "msglog", "mapsink", "jsonout", "mqtt", "kiss", "udpsink",
                                            "tcpsink", "zmqpub", "bytesink", "image"};
    return s.count(t) > 0;
}

inline void collect(pl::Pipeline& p, Capture* cap, bool print) {
    for (const auto& l : p.links) {
        pl::Block* to = p.find(l.to);
        pl::Block* from = p.find(l.from);
        if (!to || !from || !shownType(to->type) || l.out >= (int)from->out.size()) continue;
        const pl::Stream& s = from->out[l.out];
        if (s.type != pl::PT::Frames) continue;
        for (const auto& f : s.frames) {
            if (cap) cap->frames[to->id].push_back(f);
            if (print) {
                const std::string line = pl::frameJson(f, s, "\"block\":" + std::to_string(to->id) + ",\"type\":" + pl::jq(to->type)) + "\n";
                std::fwrite(line.data(), 1, line.size(), stdout);
            }
        }
    }
    if (print) std::fflush(stdout);
}

inline int run(const Options& o, Capture* cap, std::string& err) {
    std::string json;
    if (!chainJson(o.chain, o.baseDir, json, err)) return 2;
    orbit::JsonValue v;
    if (!orbit::parseJson(json, v)) { err = "not JSON: " + o.chain; return 2; }
    pl::Pipeline pipe;
    {
        std::lock_guard<std::mutex> l(pipe.mtx);
        std::vector<bool> used(o.sets.size(), false);
        std::string setErr;
        const bool ok = pipe.fromJson(v, err, [&](pl::Block& b) {
            for (size_t i = 0; i < o.sets.size(); i++) if (applySet(&b, o.sets[i], setErr)) used[i] = true;
        });
        if (!ok) return 2;
        if (!setErr.empty()) { err = setErr; return 2; }
        for (size_t i = 0; i < o.sets.size(); i++) if (!used[i]) { err = "--set " + o.sets[i] + ": no such block"; return 2; }
    }
    bool print = o.print;
    for (auto& b : pipe.nodes) if (b->type == "jsonout" && b->choice("to") != 1) print = false;   // it prints itself
    pl::fastFiles() = o.fast;

    // ---- the source ----
    std::unique_ptr<IQSource> dev;
    pl::RecordingReader rec;
    enum { None, File, Device } kind = None;
    double rate = 0.0;
    std::string spec = o.source;
    if (spec.rfind("file:", 0) == 0) {
        std::string path = spec.substr(5);
        if (!std::filesystem::exists(path) && !o.baseDir.empty()) path = (std::filesystem::path(o.baseDir) / path).string();
        if (!rec.open(path, 0, o.rate > 0 ? o.rate : 0)) { err = rec.err; return 2; }
        kind = File; rate = rec.rate;
    } else if (spec.rfind("rtl_tcp://", 0) == 0 || spec.rfind("rtlsdr", 0) == 0 || spec.rfind("sdrplay", 0) == 0 ||
               spec.rfind("mirisdr", 0) == 0 || spec.rfind("hackrf", 0) == 0) {
        const bool tcp = spec[3] == '_', play = spec[0] == 's', miri = spec[0] == 'm', hackrf = spec[0] == 'h';
        std::string id;
        if (play) { dev.reset(new SdrPlaySource()); id = spec.size() > 8 ? spec.substr(8) : std::string(); }
        else if (miri) { dev.reset(new LibMiriSource()); id = spec.size() > 8 ? spec.substr(8) : std::string(); }
        else if (hackrf) { dev.reset(new HackRfSource()); id = spec.size() > 7 ? spec.substr(7) : std::string(); }
        else if (tcp) { dev.reset(new RtlTcpSource()); id = spec.substr(10); }
        else { dev.reset(new RtlSdrSource()); id = spec.size() > 7 ? spec.substr(7) : std::string("0"); }
        if (!dev->open(id, (uint32_t)(o.rate > 0 ? o.rate : 2048000))) { err = "cannot open " + spec; return 2; }
        if (o.freq > 0) dev->setCenterFrequency((long long)o.freq);
        if (o.gain >= 0) dev->setGain((int)o.gain);
        for (const auto& b : pipe.nodes) if (b->wantsSteadyGain()) dev->setBurstAgc(true);
        for (const auto& h : o.hw) {
            const size_t eq = h.find('=');
            if (eq == std::string::npos) { err = "--hw wants NAME=VALUE, got " + h; return 2; }
            dev->setHardwareOption(h.substr(0, eq), std::atoi(h.c_str() + eq + 1));
        }
        dev->start();
        kind = Device; rate = dev->getSampleRate();
    } else if (spec != "none") { err = "unknown --source " + spec + " (none, file:PATH, rtl_tcp://HOST:PORT, rtlsdr[:N], sdrplay[:SERIAL], mirisdr[:USB-PORT], hackrf[:SERIAL])"; return 2; }

    NarrowChannel nc;
    const bool cut = o.chanWidth > 0 && kind != None;
    double chRate = rate;
    if (cut) {
        chRate = std::max(4000.0, std::min(o.chanWidth * 2.0, rate));
        nc.configure(rate, o.chanOffset, chRate, o.chanWidth / 2.0, std::max(200.0, o.chanWidth * 0.08), 2.0);
    }
    const double tagFreq = (kind == File && rec.freq > 0 ? rec.freq : o.freq) + (o.freq > 0 || rec.freq > 0 ? o.chanOffset : 0.0);
    if (!o.quiet) {
        std::fprintf(stderr, "[headless] chain \"%s\", source %s", pipe.name.c_str(), spec.c_str());
        if (rate > 0) std::fprintf(stderr, " at %.0f S/s", rate);
        if (cut) std::fprintf(stderr, ", channel %+.0f Hz, %.0f Hz wide -> %.0f S/s", o.chanOffset, o.chanWidth, chRate);
        std::fprintf(stderr, "%s\n", o.fast ? " (fast)" : "");
    }

    using clk = std::chrono::steady_clock;
    const auto t0 = clk::now();
    auto lastNote = t0;
    double signal = 0.0;   // seconds of signal processed
    auto lastData = t0;    // of a radio: without samples the chain goes on by the clock
    std::vector<Complex> raw;
    std::vector<pl::CF> iqf;
    std::vector<float> ref;
    std::vector<pl::CF> chan;
    struct Press { int id, button; double at; };
    std::vector<Press> presses;
    for (const auto& s : o.presses) {
        const size_t dot = s.find('.'), at = s.find('@');
        Press p {std::atoi(s.c_str()), dot == std::string::npos ? 0 : std::atoi(s.c_str() + dot + 1), at == std::string::npos ? 0.0 : std::atof(s.c_str() + at + 1)};
        if (!pipe.find(p.id) || p.button < 0 || p.button >= (int)pipe.find(p.id)->buttons().size()) { err = "--press " + s + ": no such block or button"; return 2; }
        presses.push_back(p);
    }
    while (!stopFlag()) {
        double tick = 0.02;
        chan.clear();
        if (kind == File) {
            iqf.clear(); ref.clear();
            const size_t want = (size_t)std::max(1.0, rate * 0.05);
            const size_t got = rec.read(want, iqf, ref);
            if (got == 0) break;   // the end of the recording
            for (float x : ref) iqf.emplace_back(x, 0.0f);
            tick = got / rate;
            if (cut) { raw.assign(iqf.begin(), iqf.end()); nc.process(raw.data(), raw.size(), chan); }
            else chan.swap(iqf);
        } else if (kind == Device) {
            raw.resize((size_t)std::max(1.0, rate * 0.05));
            const int got = dev->read(raw.data(), (int)raw.size());
            const auto now = clk::now();
            if (got <= 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(3));
                // e.g. a transmitter in the chain has the radio now
                if (now - lastData < std::chrono::milliseconds(120)) continue;
                tick = 0.02;
                lastData += std::chrono::milliseconds(20);
            } else { tick = got / rate; lastData = now; }
            raw.resize((size_t)std::max(0, got));
            if (cut) nc.process(raw.data(), raw.size(), chan);
            else { chan.reserve(raw.size()); for (const Complex& c : raw) chan.emplace_back((float)c.real(), (float)c.imag()); }
        } else if (o.fast) tick = 0.05;
        {
            std::lock_guard<std::mutex> l(pipe.mtx);
            for (auto& b : pipe.nodes) {
                if (!b->isInput) continue;
                pl::Stream& s = b->out[0];
                s.clear(); s.type = pl::PT::IQ; s.rate = 0; s.freqHz = 0;
                if (b->type == "input" && kind != None) { s.iq.swap(chan); s.rate = cut ? chRate : rate; s.freqHz = tagFreq; }
            }
            for (auto it = presses.begin(); it != presses.end();) {
                if (signal < it->at) { ++it; continue; }
                if (!o.quiet) std::fprintf(stderr, "[headless] %.1f s: \"%s\" on %s #%d\n", signal, pipe.find(it->id)->buttons()[(size_t)it->button].c_str(), pipe.find(it->id)->title.c_str(), it->id);
                pipe.find(it->id)->onButton(it->button);
                it = presses.erase(it);
            }
            pipe.run(tick);
            collect(pipe, cap, print);
        }
        signal += tick;
        if (o.seconds > 0 && signal >= o.seconds) break;
        // a chain reading its own files, fast: done when they all ended
        if (kind == None && o.fast) {
            bool files = false, allDone = true;
            for (auto& b : pipe.nodes) if (auto* fs = dynamic_cast<pl::FileSourceBlock*>(b.get())) { files = true; allDone = allDone && fs->finished(); }
            if (files && allDone) break;
            if (!files && o.seconds <= 0) { err = "--fast without a recording needs --seconds"; return 2; }
        }
        // real time (not for a radio: it sets the pace itself)
        if (!o.fast && kind != Device) {
            const auto due = t0 + std::chrono::microseconds((long long)(signal * 1e6));
            if (due > clk::now()) std::this_thread::sleep_until(due);
        }
        if (!o.quiet && clk::now() - lastNote > std::chrono::seconds(10)) {
            lastNote = clk::now();
            std::fprintf(stderr, "[headless] %.0f s of signal\n", signal);
            std::lock_guard<std::mutex> l(pipe.mtx);
            for (auto& b : pipe.nodes) if (b->category == "Network" || b->category == "Sinks" || b->type == "audioin") std::fprintf(stderr, "    %s #%d: %s\n", b->title.c_str(), b->id, b->status().c_str());
        }
    }
    const long long lost = dev ? dev->droppedSamples() : 0;
    if (dev) { dev->stop(); dev->close(); }
    if (!o.quiet && lost > 0) std::fprintf(stderr, "[headless] the radio lost %lld samples (%.3f s): gaps in its stream\n", lost, rate > 0 ? lost / rate : 0.0);
    if (!o.quiet) std::fprintf(stderr, "[headless] done: %.1f s of signal in %.1f s\n", signal, std::chrono::duration<double>(clk::now() - t0).count());
    return 0;
}

// ---- test vectors ----
//  {
//    "name": "AFSK 1200 loopback",
//    "chain": "../assets/pipelines/10-lab-afsk-1200-modem-loopback-no-radio.json",
//    "source": "none", "seconds": 8, "fast": true,
//    "set": ["12.amp=0.05"],
//    "prepare": [ { "chain": ..., "seconds": ..., "set": [...] } ],   (run first: e.g. write a recording)
//    "expect": [ {"block": 21, "min_frames": 5, "contains": "Hello from OrbitSDR", "not_contains": "..."} ]
//  }
//  "{tmp}" in any text is a temporary folder of the test.
inline std::string frameText(const std::vector<uint8_t>& f) {
    const std::string ax = pl::ax25Text(f);
    return ax.empty() ? std::string(f.begin(), f.end()) : ax;
}
inline std::string& testDir() { static std::string d; return d; }   // the folder of the test being run
inline std::string subst(std::string s, const std::string& tmp) {
    for (size_t p; (p = s.find("{tmp}")) != std::string::npos;) s.replace(p, 5, tmp);
    for (size_t p; (p = s.find("{dir}")) != std::string::npos;) s.replace(p, 5, testDir());
    return s;
}
inline Options optionsFrom(const orbit::JsonValue& t, const std::string& dir, const std::string& tmp) {
    Options o;
    o.baseDir = dir;
    o.chain = subst(t.getString("chain", ""), tmp);
    o.source = subst(t.getString("source", "none"), tmp);
    o.seconds = t.getNumber("seconds", 0);
    o.rate = t.getNumber("rate", 0);
    o.freq = t.getNumber("freq", 0);
    o.chanOffset = t.getNumber("chan_offset", 0);
    o.chanWidth = t.getNumber("chan_width", 0);
    const orbit::JsonValue* f = t.get("fast");
    o.fast = !f || f->type != orbit::JsonValue::Bool || f->b;
    o.print = false; o.quiet = true;
    if (const orbit::JsonValue* s = t.get("set")) for (const auto& x : s->arr) o.sets.push_back(subst(x.str, tmp));
    if (const orbit::JsonValue* s = t.get("press")) for (const auto& x : s->arr) o.presses.push_back(x.str);
    return o;
}
inline int runTestFile(const std::string& path) {
    std::string txt, err;
    orbit::JsonValue t;
    if (!readFile(path, txt) || !orbit::parseJson(txt, t)) { std::printf("FAIL  %s: not a test file\n", path.c_str()); return 1; }
    const std::string name = t.getString("name", std::filesystem::path(path).stem().string());
    const std::string dir = std::filesystem::path(path).parent_path().string();
    testDir() = std::filesystem::absolute(std::filesystem::path(path).parent_path()).string();
    std::error_code ec;
    const auto tmpDir = std::filesystem::temp_directory_path(ec) / ("orbitsdr_test_" + std::filesystem::path(path).stem().string());
    std::filesystem::create_directories(tmpDir, ec);
    const std::string tmp = tmpDir.string();
    const auto t0 = std::chrono::steady_clock::now();
    if (const orbit::JsonValue* prep = t.get("prepare")) for (const auto& p : prep->arr) {
        Options o = optionsFrom(p, dir, tmp);
        if (run(o, nullptr, err) != 0) { std::printf("FAIL  %s: prepare: %s\n", name.c_str(), err.c_str()); return 1; }
    }
    Options o = optionsFrom(t, dir, tmp);
    Capture cap;
    if (run(o, &cap, err) != 0) { std::printf("FAIL  %s: %s\n", name.c_str(), err.c_str()); return 1; }
    std::vector<std::string> fails;
    if (const orbit::JsonValue* ex = t.get("expect")) for (const auto& e : ex->arr) {
        const int id = (int)e.getNumber("block", 0);
        const auto& fr = cap.frames[id];
        const std::string where = "block " + std::to_string(id);
        const int minF = (int)e.getNumber("min_frames", 1);
        if ((int)fr.size() < minF) fails.push_back(where + ": " + std::to_string(fr.size()) + " frames, wanted at least " + std::to_string(minF));
        const std::string want = subst(e.getString("contains", ""), tmp), bad = e.getString("not_contains", "");
        int hits = 0, badHits = 0;
        for (const auto& f : fr) {
            const std::string s = frameText(f);
            if (!want.empty() && s.find(want) != std::string::npos) hits++;
            if (!bad.empty() && s.find(bad) != std::string::npos) badHits++;
        }
        const int minHits = (int)e.getNumber("min_matches", 1);
        if (!want.empty() && hits < minHits)
            fails.push_back(where + ": \"" + want + "\" in " + std::to_string(hits) + " frames, wanted " + std::to_string(minHits) +
                            (fr.empty() ? "" : " (first: \"" + pl::asText(fr[0]).substr(0, 60) + "\")"));
        if (badHits) fails.push_back(where + ": \"" + bad + "\" found in " + std::to_string(badHits) + " frames");
    }
    std::filesystem::remove_all(tmpDir, ec);
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (fails.empty()) { std::printf("ok    %s  (%.1f s)\n", name.c_str(), took); return 0; }
    std::printf("FAIL  %s\n", name.c_str());
    for (const auto& f : fails) std::printf("        %s\n", f.c_str());
    return 1;
}
inline int runTests(const std::string& target) {
    std::vector<std::string> files;
    if (std::filesystem::is_directory(target)) {
        for (const auto& e : std::filesystem::recursive_directory_iterator(target)) {
            const std::string p = e.path().string();
            if (p.size() > 10 && p.compare(p.size() - 10, 10, ".test.json") == 0) files.push_back(p);
        }
        std::sort(files.begin(), files.end());
    } else files.push_back(target);
    if (files.empty()) { std::printf("no *.test.json in %s\n", target.c_str()); return 1; }
    int failed = 0;
    for (const auto& f : files) failed += runTestFile(f);
    std::printf("%d of %d passed\n", (int)files.size() - failed, (int)files.size());
    return failed ? 1 : 0;
}

inline void usage() {
    std::printf(
        "OrbitSDR headless mode\n"
        "  orbitsdr --run CHAIN [options]     run a pipeline without the window\n"
        "      CHAIN                 a chain file (.json), or a saved chain's / preset's name\n"
        "      --source SPEC         none | file:PATH | rtl_tcp://HOST:PORT | rtlsdr[:INDEX] | sdrplay[:SERIAL]\n"
        "                            | mirisdr[:USB-PORT] (an RSP without the SDRplay API) | hackrf[:SERIAL]   (default none)\n"
        "      --hw NAME=VALUE       a radio option (antenna=0/1/2 on an RSPdx: port A/B/C; bias_t=1; ppm=N;\n"
        "                            lna_state=0..27 with --gain on an SDRplay: more = less gain, for strong signals;\n"
        "                            mirisdr: fm_notch, dab_notch, attenuator=DB, direct_sampling, ref_out, port_tie;\n"
        "                            hackrf: amp=1, lna_gain=0..40, vga_gain=0..62 instead of --gain)\n"
        "      --freq HZ             radio frequency (tunes the radio; tags the stream)\n"
        "      --rate S/s            radio sample rate (or the rate of a raw recording)\n"
        "      --gain DB             radio gain (default: automatic)\n"
        "      --chan-offset HZ      channel offset from --freq (like the orange Analyzer channel)\n"
        "      --chan-width HZ       channel width (0: the whole band)\n"
        "      --seconds N           stop after N seconds of signal\n"
        "      --fast                not real time: recordings as fast as the chain can take them\n"
        "      --set ID.KEY=VALUE    change a block's parameter (repeatable)\n"
        "      --press ID.N[@SEC]    press a block's button N (0 = the first) after SEC seconds (repeatable), e.g. the\n"
        "                            TRANSMIT button of a HackRF transmitter; nothing transmits without it\n"
        "      --no-print            do not print the frames reaching displays / sinks (JSON lines)\n"
        "      --quiet               no progress on stderr\n"
        "  orbitsdr --test PATH          run test vectors (*.test.json, a file or a folder)\n"
        "  orbitsdr --list-blocks        the block types and their parameters\n");
}

// docs/pipeline.md section 12: one block's entry, from the code
inline std::string portKind(pl::PT t, bool out) {
    switch (t) {
    case pl::PT::IQ: return "I/Q";
    case pl::PT::Real: return "real";
    case pl::PT::Sym: return "symbols";
    case pl::PT::Frames: return "frames";
    case pl::PT::Lines: return "image lines";
    case pl::PT::Any: return out ? "same as the input" : "I/Q or real";
    default: return "anything";
    }
}
inline std::string docBlock(const pl::BlockInfo& bi) {
    auto b = pl::makeBlock(bi.type);
    if (!b) return "";
    std::string o = "#### " + std::string(bi.title) + "  (`" + bi.type + "`)\n\n";
    auto ports = [&](const std::vector<pl::Port>& v, bool out) {
        if (v.empty()) return std::string("none");
        std::string s;
        for (size_t i = 0; i < v.size(); i++) s += (i ? ", " : "") + v[i].name + " (" + portKind(v[i].type, out) + ")";
        return s;
    };
    o += "- in: " + ports(b->ins, false) + (b->maxIns > 1 ? " (up to " + std::to_string(b->maxIns) + " inputs, one more appears for every wire)" : "") + "\n";
    o += "- out: " + ports(b->outs, true) + "\n";
    o += "- keywords: " + std::string(pl::blockTags(bi.type)) + "\n";
    bool any = false;
    for (const auto& p : b->params) if (!p.hidden) any = true;
    if (!any) return o + "\n";
    o += "\n| key | parameter | default | range / choices |\n|---|---|---|---|\n";
    auto esc = [](std::string s) { std::string r; for (char c : s) { if (c == '|') r += "\\|"; else if (c == '\n') r += "\\n"; else r += c; } return r; };
    for (const auto& p : b->params) {
        if (p.hidden) continue;
        std::string def, range;
        char g[64];
        if (p.kind == pl::Param::Text) { def = "\"" + esc(p.text) + "\""; range = std::string("text") + (p.multiline ? " (several lines: Shift+Enter)" : ""); }
        else if (p.kind == pl::Param::Choice && p.dynamic) { def = "0"; range = "list from the system (saved by name too, as `" + p.key + "__name`)"; }
        else if (p.kind == pl::Param::Choice) {
            def = std::to_string((int)p.v);
            for (size_t c = 0; c < p.choices.size(); c++) range += (c ? ", " : "") + std::to_string(c) + " = " + esc(p.choices[c]);
        } else {
            def = p.show();
            std::snprintf(g, sizeof(g), "%g .. %g", p.lo, p.hi);
            range = std::string(g) + (p.unit.empty() ? "" : " " + p.unit);
        }
        o += "| `" + p.key + "` | " + esc(p.label) + " | " + def + " | " + range + " |\n";
    }
    return o + "\n";
}

inline bool wanted(int argc, char** argv) {
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        if (a == "--run" || a == "--test" || a == "--list-blocks" || a == "--doc-blocks" || a == "--help" || a == "-h") return true;
    }
    return false;
}

inline int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    Options o;
    std::string test;
    for (int i = 1; i < argc; i++) {
        const std::string a = argv[i];
        auto next = [&]() -> std::string { if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", a.c_str()); std::exit(2); } return argv[++i]; };
        if (a == "--run") o.chain = next();
        else if (a == "--test") test = next();
        else if (a == "--source") o.source = next();
        else if (a == "--freq") o.freq = std::atof(next().c_str());
        else if (a == "--rate") o.rate = std::atof(next().c_str());
        else if (a == "--gain") o.gain = std::atof(next().c_str());
        else if (a == "--chan-offset") o.chanOffset = std::atof(next().c_str());
        else if (a == "--chan-width") o.chanWidth = std::atof(next().c_str());
        else if (a == "--seconds") o.seconds = std::atof(next().c_str());
        else if (a == "--set") o.sets.push_back(next());
        else if (a == "--press") o.presses.push_back(next());
        else if (a == "--hw") o.hw.push_back(next());
        else if (a == "--fast") o.fast = true;
        else if (a == "--quiet") o.quiet = true;
        else if (a == "--no-print") o.print = false;
        else if (a == "--list-blocks") {
            for (const auto& bi : pl::blockList()) {
                auto b = pl::makeBlock(bi.type);
                if (!b) continue;
                std::printf("%-12s %-40s [%s]\n", bi.type, bi.title, bi.category);
                for (const auto& p : b->params) if (!p.hidden) std::printf("      %-10s %s\n", p.key.c_str(), p.label.c_str());
            }
            return 0;
        } else if (a == "--doc-blocks") {
            // the entries of section 12 of docs/pipeline.md: all, or the types named after it
            std::set<std::string> only;
            while (i + 1 < argc && argv[i + 1][0] != '-') only.insert(argv[++i]);
            std::string cat;
            for (const auto& bi : pl::blockList()) {
                if (!only.empty() && !only.count(bi.type)) continue;
                if (only.empty() && bi.category != cat) { cat = bi.category; std::printf("### %s\n\n", cat.c_str()); }
                if (!only.empty()) std::printf("<!-- category: %s -->\n", bi.category);
                std::fputs(docBlock(bi).c_str(), stdout);
            }
            return 0;
        } else if (a == "--help" || a == "-h") { usage(); return 0; }
        else { std::fprintf(stderr, "unknown option %s\n", a.c_str()); usage(); return 2; }
    }
    if (!test.empty()) return runTests(test);
    if (o.chain.empty()) { usage(); return 2; }
    std::string err;
    const int r = run(o, nullptr, err);
    if (r) std::fprintf(stderr, "error: %s\n", err.c_str());
    return r;
}

} // namespace headless
