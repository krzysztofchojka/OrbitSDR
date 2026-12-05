#pragma once
// =====================================================================
//  Plugin (native): a block whose work is a shared library (.dll / .so /
//  .dylib) written against src/sdk/orbitsdr_plugin.h - a C ABI, like GNU
//  Radio's out-of-tree modules but without rebuilding anything. Included
//  from Pipeline.h (inside namespace pl); the loader headers (windows.h /
//  dlfcn.h) and the ABI header are included at its top.
//
//  The library is looked for as given, then in the "plugins" folder next
//  to pipelines.json. Its ports and parameter names come from the
//  library; the chain keeps the path and the values (P1..P8).
//  A plugin runs in OrbitSDR's process: a crash in it takes OrbitSDR down.
// =====================================================================

class PluginBlock : public Block {
    void* lib = nullptr;
    const orb_plugin* desc = nullptr;
    void* inst = nullptr;
    std::string loadedPath, err, stat;
    std::deque<std::string> logLines;
    int sentVersion = -1;
    std::vector<double> outRate;
    orb_host host {};

    static PluginBlock* me(orb_host* h) { return (PluginBlock*)h->opaque; }
    Stream* port(orb_host* h, int p, PT t) {
        PluginBlock* b = me(h);
        if (p < 0 || p >= (int)b->out.size() || b->out[p].type != t) return nullptr;
        return &b->out[p];
    }
    static void cbIq(orb_host* h, int p, const float* x, size_t n) {
        if (Stream* s = me(h)->port(h, p, PT::IQ)) for (size_t i = 0; i < n; i++) s->iq.emplace_back(x[2 * i], x[2 * i + 1]);
    }
    static void cbReal(orb_host* h, int p, const float* x, size_t n) { if (Stream* s = me(h)->port(h, p, PT::Real)) s->re.insert(s->re.end(), x, x + n); }
    static void cbBits(orb_host* h, int p, const uint8_t* x, size_t n) { if (Stream* s = me(h)->port(h, p, PT::Sym)) s->sym.insert(s->sym.end(), x, x + n); }
    static void cbFrame(orb_host* h, int p, const uint8_t* x, size_t n) { if (Stream* s = me(h)->port(h, p, PT::Frames)) { s->frames.emplace_back(x, x + n); s->newBurst = true; } }
    static void cbRate(orb_host* h, int p, double r) { PluginBlock* b = me(h); if (p >= 0 && p < (int)b->outRate.size()) b->outRate[p] = r; }
    static void cbLog(orb_host* h, const char* t) { PluginBlock* b = me(h); b->logLines.push_back(t ? t : ""); while (b->logLines.size() > 200) b->logLines.pop_front(); }
    static void cbStatus(orb_host* h, const char* t) { me(h)->stat = t ? t : ""; }

    static PT typeOf(int t) { return t == ORB_IQ ? PT::IQ : t == ORB_REAL ? PT::Real : t == ORB_BITS ? PT::Sym : PT::Frames; }
    static int orbOf(PT t) { return t == PT::IQ ? ORB_IQ : t == PT::Real ? ORB_REAL : t == PT::Sym ? ORB_BITS : t == PT::Frames ? ORB_FRAMES : -1; }

    void unload() {
        if (inst && desc && desc->destroy) desc->destroy(inst);
        inst = nullptr; desc = nullptr;
        if (lib) {
#ifdef _WIN32
            FreeLibrary((HMODULE)lib);
#else
            dlclose(lib);
#endif
        }
        lib = nullptr;
    }
    static std::string pluginDir() {
        if (!hooks().storePath) return "";
        return (std::filesystem::path(hooks().storePath()).parent_path() / "plugins").string();
    }
    static std::string findLib(const std::string& p) {
        std::error_code ec;
        std::vector<std::string> c = {p};
        const std::string dir = pluginDir();
        if (!dir.empty()) {
            c.push_back((std::filesystem::path(dir) / p).string());
            for (const char* ext : {".dll", ".so", ".dylib"}) c.push_back((std::filesystem::path(dir) / (p + ext)).string());
        }
        for (const auto& x : c) if (std::filesystem::is_regular_file(x, ec)) return x;
        return "";
    }
    void load(const std::string& path) {
        unload();
        loadedPath = path;
        err.clear(); stat.clear(); logLines.clear();
        if (path.empty()) { err = "choose a plugin library (Open...)"; return; }
        const std::string f = findLib(path);
        if (f.empty()) { err = "not found: " + path + (pluginDir().empty() ? "" : " (nor in " + pluginDir() + ")"); return; }
#ifdef _WIN32
        lib = (void*)LoadLibraryA(f.c_str());
        if (!lib) { err = "could not load " + f + " (error " + std::to_string((unsigned)GetLastError()) + ")"; return; }
        auto fn = (const orb_plugin* (*)(void))(void*)GetProcAddress((HMODULE)lib, "orbitsdr_plugin");
#else
        lib = dlopen(f.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (!lib) { const char* e = dlerror(); err = std::string("could not load: ") + (e ? e : f); return; }
        auto fn = (const orb_plugin* (*)(void))dlsym(lib, "orbitsdr_plugin");
#endif
        if (!fn) { err = "no orbitsdr_plugin() in " + f; unload(); return; }
        desc = fn();
        if (!desc || desc->abi != ORBITSDR_PLUGIN_ABI) { err = "plugin ABI " + std::to_string(desc ? desc->abi : -1) + ", this OrbitSDR has " + std::to_string(ORBITSDR_PLUGIN_ABI); desc = nullptr; unload(); return; }
        if (!desc->create || !desc->process) { err = "the plugin has no create() / process()"; desc = nullptr; unload(); return; }
        // its ports and parameter names
        ins.clear();
        for (int i = 0; i < std::min(desc->n_inputs, ORB_MAX_PORTS); i++) ins.push_back({"in " + std::to_string(i + 1), typeOf(desc->input_types[i])});
        std::vector<Port> o;
        for (int i = 0; i < std::min(desc->n_outputs, ORB_MAX_PORTS); i++) o.push_back({"out " + std::to_string(i + 1), typeOf(desc->output_types[i])});
        setOuts(o);
        const bool other = text("lib") != (desc->name ? desc->name : "");
        for (int i = 0; i < ORB_MAX_PARAMS; i++) {
            for (auto& p : params) if (p.key == "p" + std::to_string(i + 1)) {
                p.hidden = i >= desc->n_params;
                if (i < desc->n_params) {
                    p.label = desc->param_names && desc->param_names[i] ? desc->param_names[i] : "P" + std::to_string(i + 1);
                    if (other && desc->param_defaults) p.v = desc->param_defaults[i];   // another plugin: its defaults
                }
            }
        }
        for (auto& p : params) if (p.key == "lib") p.text = desc->name ? desc->name : "";
        if (desc->name) title = std::string(desc->name);
        inst = desc->create();
        if (!inst) { err = "the plugin's create() failed"; unload(); return; }
        sentVersion = -1;
    }
public:
    PluginBlock() {
        type = "plugin"; title = "Plugin (native)"; category = "Code";
        ins = {{"in", PT::All}};
        addText("path", "Library (.dll / .so / .dylib)", "");
        addText("lib", "Plugin", "").hidden = true;   // its name: the values stay when the same plugin loads again
        for (int i = 1; i <= ORB_MAX_PARAMS; i++) addNum("p" + std::to_string(i), "P" + std::to_string(i), 0, -1e12, 1e12, 1, "", 4).hidden = true;
        host.opaque = this;
        host.out_iq = cbIq; host.out_real = cbReal; host.out_bits = cbBits; host.out_frame = cbFrame;
        host.set_rate = cbRate; host.log = cbLog; host.status = cbStatus;
    }
    ~PluginBlock() override { unload(); }
    void paramsLoaded() override { load(text("path")); }
    void reset() override { if (inst && desc->reset) desc->reset(inst); }
    std::vector<std::string> buttons() const override { return {"Open...", "Reload", "Copy log"}; }
    void onButton(int i) override {
        if (i == 0) {
            if (!hooks().openFileDialog) return;
            const std::string p = hooks().openFileDialog();
            if (p.empty()) return;
            for (auto& pr : params) if (pr.key == "path") pr.text = p;
            paramVersion++; wantsSave = true;
            load(p);
        } else if (i == 1) load(text("path"));
        else {
            std::string t = err.empty() ? "" : "error: " + err + "\n";
            for (const auto& l : logLines) t += l + "\n";
            sf::Clipboard::setString(sf::String::fromUtf8(t.begin(), t.end()));
        }
    }
    std::string status() const override {
        if (!err.empty()) return err;
        if (!desc) return "no plugin";
        return stat.empty() ? std::string(desc->description ? desc->description : "running") : stat;
    }
    sf::Vector2f viewSize() const override { return logLines.empty() ? sf::Vector2f(0, 0) : sf::Vector2f(420.0f, 110.0f); }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        d.rect(r, sf::Color(6, 10, 14), sf::Color(50, 60, 75));
        float y = r.position.y + 3;
        const size_t rows = (size_t)std::max(1.0f, (r.size.y - 4) / 13.0f);
        for (size_t k = logLines.size() > rows ? logLines.size() - rows : 0; k < logLines.size(); k++) {
            std::string s = logLines[k];
            while (!s.empty() && d.width(s, 10) > r.size.x - 8) s.pop_back();
            d.text(s, r.position.x + 4, y, 10, sf::Color(170, 230, 180)); y += 13;
        }
    }
    void process(const std::vector<const Stream*>& in) override {
        if (text("path") != loadedPath) load(text("path"));
        for (auto& o : out) o.clear();
        for (size_t k = 0; k < out.size(); k++) out[k].type = outs[k].type;
        if (!inst) return;
        if (sentVersion != paramVersion) {
            sentVersion = paramVersion;
            if (desc->set_param) for (int i = 0; i < std::min(desc->n_params, ORB_MAX_PARAMS); i++) desc->set_param(inst, i, num("p" + std::to_string(i + 1)));
        }
        // the inputs as the ABI has them
        std::vector<orb_input> oi(ins.size());
        std::vector<std::vector<const uint8_t*>> fp(ins.size());
        std::vector<std::vector<size_t>> fl(ins.size());
        double firstRate = 0.0;
        bool burst = false;
        for (size_t i = 0; i < ins.size(); i++) {
            orb_input& x = oi[i];
            x.type = -1;
            const Stream* s = i < in.size() ? in[i] : nullptr;
            if (!s) continue;
            x.type = orbOf(s->type); x.rate = s->rate; x.freq_hz = s->freqHz; x.new_burst = s->newBurst;
            burst = burst || s->newBurst;
            if (firstRate <= 0) firstRate = s->rate;
            if (s->type == PT::IQ) { x.samples = reinterpret_cast<const float*>(s->iq.data()); x.count = s->iq.size(); }
            else if (s->type == PT::Real) { x.samples = s->re.data(); x.count = s->re.size(); }
            else if (s->type == PT::Sym) { x.symbols = s->sym.data(); x.count = s->sym.size(); }
            else if (s->type == PT::Frames) {
                for (const auto& f : s->frames) { fp[i].push_back(f.data()); fl[i].push_back(f.size()); }
                x.frames = fp[i].data(); x.frame_lengths = fl[i].data(); x.count = s->frames.size();
            }
        }
        outRate.assign(out.size(), 0.0);
        desc->process(inst, oi.data(), (int)oi.size(), &host);
        for (size_t k = 0; k < out.size(); k++) { out[k].rate = outRate[k] > 0 ? outRate[k] : firstRate; out[k].newBurst = out[k].newBurst || burst; }
    }
};
