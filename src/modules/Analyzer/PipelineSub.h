#pragma once
// =====================================================================
//  Subchains (hierarchical blocks; included from Pipeline.h, inside
//  namespace pl, after the Pipeline class): a saved chain used as ONE
//  block of another chain - "FSK demod + sync" folded into a block that
//  is reused, so a big decoder stays readable.
//
//  In the inner chain, "Subchain input" blocks (Sources) are its inputs
//  and "Subchain output" blocks (Sinks) its outputs, numbered 1..4; their
//  kind (I/Q, real, bits, frames) is the port's kind outside. The outer
//  block runs the inner chain on its own inputs every pass; "Open" opens
//  the inner chain in a tab of its own to edit it (Save it there, then
//  Reload here).
// =====================================================================

inline const std::vector<std::string>& subKindNames() { static const std::vector<std::string> v = {"I/Q", "real", "symbols / bits", "frames"}; return v; }
inline PT subKind(int k) { return k == 0 ? PT::IQ : k == 1 ? PT::Real : k == 2 ? PT::Sym : PT::Frames; }

class SubInput : public Block {
public:
    SubInput() { type = "subin"; title = "Subchain input"; category = "Sources";
                 addNum("n", "Input number", 1, 1, 4, 1, "");
                 addChoice("kind", "Kind", subKindNames());
                 setOuts({{"in", PT::IQ}}); }
    void paramsLoaded() override { setOuts({{"in", subKind(choice("kind"))}}); }
    void process(const std::vector<const Stream*>&) override {
        if (outs[0].type != subKind(choice("kind"))) setOuts({{"in", subKind(choice("kind"))}});
    }
    std::string status() const override { return "input " + std::to_string((int)num("n")) + " of the block outside"; }
};

class SubOutput : public Block {
public:
    Stream got;
    SubOutput() { type = "subout"; title = "Subchain output"; category = "Sinks";
                  addNum("n", "Output number", 1, 1, 4, 1, "");
                  addChoice("kind", "Kind", subKindNames());
                  ins = {{"out", PT::All}}; }
    void process(const std::vector<const Stream*>& in) override {
        got.clear();
        got.type = subKind(choice("kind"));
        if (in[0]) { got = *in[0]; if (got.type != subKind(choice("kind"))) { warning = std::string("gets ") + ptName(got.type) + ", its kind is " + subKindNames()[choice("kind")]; got.clear(); got.type = subKind(choice("kind")); } }
    }
    std::string status() const override { return "output " + std::to_string((int)num("n")) + " of the block outside"; }
};

inline int& subDepth() { thread_local int d = 0; return d; }

class SubchainBlock : public Block {
    std::unique_ptr<Pipeline> inner;
    std::string loadedName, loadedJson, loadedFile, err;
    std::vector<SubInput*> sin;
    std::vector<SubOutput*> sout;
    bool load() {
        err.clear(); inner.reset(); isTransmitter = false; sin.clear(); sout.clear();
        loadedName = param("chain") ? param("chain")->show() : std::string();
        if (loadedName.size() > std::strlen(GONE) && loadedName.find(GONE) != std::string::npos) loadedName.erase(loadedName.find(GONE));
        loadedFile = text("file");
        if (!loadedFile.empty()) {   // a chain file instead of a saved chain (shared chains, tests)
            std::ifstream f(loadedFile, std::ios::binary);
            if (!f) { err = "cannot read " + loadedFile; return false; }
            std::stringstream ss; ss << f.rdbuf();
            loadedJson = ss.str();
        } else {
            if (loadedName.empty() || loadedName == "(choose a saved chain)") { err = "choose a saved chain"; return false; }
            auto& st = PipelineStore::get();
            if (!st.loaded && hooks().storePath) st.load(hooks().storePath());
            const int i = st.indexOf(loadedName);
            if (i < 0) { err = "no saved chain \"" + loadedName + "\""; return false; }
            loadedJson = st.items[i].json;
        }
        orbit::JsonValue v;
        std::string e;
        if (!orbit::parseJson(loadedJson, v)) { err = "the saved chain is not JSON"; return false; }
        inner = std::make_unique<Pipeline>();
        if (!inner->fromJson(v, e)) { err = e; inner.reset(); return false; }
        if (loadedFile.empty()) inner->name = loadedName;
        else loadedName = inner->name;
        for (auto& b : inner->nodes) {
            if (b->type == "subchain" && b->param("chain") && b->param("chain")->show() == loadedName) { err = "the chain contains itself"; inner.reset(); return false; }
            if (auto* x = dynamic_cast<SubInput*>(b.get())) sin.push_back(x);
            if (auto* x = dynamic_cast<SubOutput*>(b.get())) sout.push_back(x);
        }
        auto byNum = [](auto* a, auto* b) { return a->num("n") < b->num("n"); };
        std::sort(sin.begin(), sin.end(), byNum);
        std::sort(sout.begin(), sout.end(), byNum);
        ins.clear();
        for (auto* x : sin) ins.push_back({"in " + std::to_string((int)x->num("n")), subKind(x->choice("kind"))});
        std::vector<Port> o;
        for (auto* x : sout) o.push_back({"out " + std::to_string((int)x->num("n")), subKind(x->choice("kind"))});
        setOuts(o);
        title = "Subchain: " + loadedName;
        for (auto& b : inner->nodes) if (b->isTransmitter) isTransmitter = true;
        if (sin.empty() && sout.empty()) err = "the chain has no Subchain input / output blocks";
        return true;
    }
public:
    SubchainBlock() {
        type = "subchain"; title = "Subchain (a saved chain as a block)"; category = "Code";
        Param& p = addChoice("chain", "Chain", {"(choose a saved chain)"});
        p.dynamic = true;
        p.fixed = {"(choose a saved chain)"};
        p.source = []() {
            std::vector<std::string> v;
            auto& st = PipelineStore::get();
            for (const auto& e : st.items) v.push_back(e.name);
            return v;
        };
        addText("file", "or a chain file (.json)", "");
        refreshChoices();
    }
    void paramsLoaded() override { refreshChoices(); load(); }
    void reset() override { if (inner) for (auto& b : inner->nodes) b->reset(); }
    std::vector<std::string> buttons() const override { return {"Reload", "Open"}; }
    void onButton(int i) override {
        if (i == 0) load();
        else if (hooks().openChainTab && !loadedName.empty()) hooks().openChainTab(loadedName);
    }
    std::string status() const override {
        if (!err.empty()) return err;
        if (!inner) return "";
        return std::to_string(inner->nodes.size()) + " blocks, " + std::to_string(sin.size()) + " in, " + std::to_string(sout.size()) + " out";
    }
    void process(const std::vector<const Stream*>& in) override {
        std::string want = param("chain") ? param("chain")->show() : std::string();
        if (want.find(GONE) != std::string::npos) want.erase(want.find(GONE));
        if ((text("file").empty() && want != loadedName) || text("file") != loadedFile) load();
        for (auto& o : out) o.clear();
        for (size_t k = 0; k < out.size(); k++) out[k].type = outs[k].type;
        if (!inner || subDepth() > 8) { if (subDepth() > 8) err = "subchains nested too deep"; return; }
        for (size_t k = 0; k < sin.size(); k++) {
            Stream& s = sin[k]->out[0];
            s.clear(); s.type = subKind(sin[k]->choice("kind")); s.rate = 0;
            if (k < in.size() && in[k]) { s = *in[k]; }
        }
        for (auto& b : inner->nodes) b->key = key;   // one key for the whole chain (transmitting)
        subDepth()++;
        const std::string* outerChain = runningChain();
        inner->run(tick);
        runningChain() = outerChain;
        subDepth()--;
        for (size_t k = 0; k < sout.size() && k < out.size(); k++) if (sout[k]->got.type == out[k].type) out[k] = sout[k]->got;
    }
};
