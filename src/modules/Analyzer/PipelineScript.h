#pragma once
// =====================================================================
//  Script (Lua): a block whose work is a Lua 5.4 program kept in the
//  pipeline's JSON. Included from Pipeline.h; the interpreter itself is
//  compiled at the end of main.cpp (LuaImpl.h).
//
//  What DSP blocks cannot express - frame sync by a code's syndrome
//  (RDS, POCSAG), fields spread over several frames (an RDS station name
//  in four pieces), checksums, state machines, a protocol nobody has
//  written a block for - is a few lines of Lua. An AI assistant that
//  reads docs/pipeline.md can write them into the JSON.
//
//  The script is called for every element of its inputs (up to 4):
//     on_bit(b, port)      symbols / bits (integer)
//     on_real(x, port)     real samples
//     on_iq(i, q, port)    I/Q samples
//     on_frame(s, port)    frames, as a Lua string of bytes
//     on_tick(dt)          once per pass (dt: seconds), also without input
//  or, ten times faster for DSP, once per pass with the whole block (arrays from 1):
//     on_reals(x, port)    x[1..n] real samples
//     on_iqs(i, q, port)   i[1..n], q[1..n]
//     on_bits(b, port)     b[1..n] symbols
//  and gives its results with
//     emit(s)              a frame (string, or a table of byte values) -> "frames"
//     out_real(x) / out_bit(b) / out_iq(i, q)  -> "real" / "bits" / "iq"
//     out_reals(t) / out_bits(t) / out_iqs(i, q)  a whole array at once
//     position(id, lat, lon [, label [, info]])  a point on the satellite map
//     show(name, value)    a line of the block's table (kept, updated by name)
//     log(...) / print(...) a line of the block's log
//  plus rate(port), hex(s), P[1..4] (the block's numbers), ARG (its text).
//  Sandbox: no files, no OS, no modules; a pass that runs for more than
//  half a second stops with an error (an endless loop can't hang the
//  pipeline), memory is capped at 256 MB.
// =====================================================================

// (its headers - Lua's, NativeDialogs.h, <filesystem> - are included at the top of Pipeline.h,
// outside namespace pl)
#include "../Core/CryptoLite.h"   // aes_ctr / aes_ecb / sha256 / hmac the script can call

class ScriptBlock : public Block {
    lua_State* L = nullptr;
    int fnBit = LUA_NOREF, fnReal = LUA_NOREF, fnIq = LUA_NOREF, fnFrame = LUA_NOREF, fnTick = LUA_NOREF;
    int fnBits = LUA_NOREF, fnReals = LUA_NOREF, fnIqs = LUA_NOREF;   // the array versions
    std::string err;                                // the last error (the script stops until the code changes or Restart)
    int loadedVersion = -1;
    std::string loadedCode;
    std::vector<std::pair<std::string, std::string>> table;   // show()
    std::deque<std::string> logLines;
    std::vector<double> inRates;
    size_t memUsed = 0;
    std::chrono::steady_clock::time_point deadline;
    long long calls = 0;
    // Edit code: the code in a file opened in the system's editor, read back when it changes
    std::string editPath;
    long long editMtime = 0;
    std::chrono::steady_clock::time_point lastFileCheck;
    static constexpr size_t MEM_LIMIT = 256u << 20;

    static ScriptBlock* self(lua_State* l) { return *(ScriptBlock**)lua_getextraspace(l); }

    static void* alloc(void* ud, void* ptr, size_t osize, size_t nsize) {
        ScriptBlock* b = (ScriptBlock*)ud;
        const size_t old = ptr ? osize : 0;
        if (nsize == 0) { b->memUsed -= old; std::free(ptr); return nullptr; }
        if (b->memUsed - old + nsize > MEM_LIMIT) return nullptr;   // Lua raises "not enough memory"
        void* p = std::realloc(ptr, nsize);
        if (p) b->memUsed = b->memUsed - old + nsize;
        return p;
    }
    static void hook(lua_State* l, lua_Debug*) {
        if (std::chrono::steady_clock::now() > self(l)->deadline) luaL_error(l, "the script took more than 0.5 s in one pass (endless loop?)");
    }

    // --- functions the script can call ---
    static std::string bytesArg(lua_State* l, int i) {
        if (lua_type(l, i) == LUA_TTABLE) {
            std::string s;
            const lua_Integer n = luaL_len(l, i);
            for (lua_Integer k = 1; k <= n; k++) { lua_geti(l, i, k); s += (char)(uint8_t)luaL_checkinteger(l, -1); lua_pop(l, 1); }
            return s;
        }
        size_t n = 0;
        const char* p = luaL_checklstring(l, i, &n);
        return std::string(p, n);
    }
    static int l_emit(lua_State* l) {
        const std::string s = bytesArg(l, 1);
        Stream& o = self(l)->out[0];
        o.frames.emplace_back(s.begin(), s.end());
        return 0;
    }
    static int l_outReal(lua_State* l) { self(l)->out[1].re.push_back((float)luaL_checknumber(l, 1)); return 0; }
    static int l_outBit(lua_State* l) { self(l)->out[2].sym.push_back((uint8_t)luaL_checkinteger(l, 1)); return 0; }
    static int l_outIq(lua_State* l) { self(l)->out[3].iq.emplace_back((float)luaL_checknumber(l, 1), (float)luaL_checknumber(l, 2)); return 0; }
    // the array versions: out_reals(t), out_bits(t), out_iqs(i, q)
    static int l_outReals(lua_State* l) {
        luaL_checktype(l, 1, LUA_TTABLE);
        auto& v = self(l)->out[1].re;
        const lua_Integer n = luaL_len(l, 1);
        v.reserve(v.size() + (size_t)n);
        for (lua_Integer k = 1; k <= n; k++) { lua_rawgeti(l, 1, k); v.push_back((float)lua_tonumber(l, -1)); lua_pop(l, 1); }
        return 0;
    }
    static int l_outBits(lua_State* l) {
        luaL_checktype(l, 1, LUA_TTABLE);
        auto& v = self(l)->out[2].sym;
        const lua_Integer n = luaL_len(l, 1);
        for (lua_Integer k = 1; k <= n; k++) { lua_rawgeti(l, 1, k); v.push_back((uint8_t)lua_tointeger(l, -1)); lua_pop(l, 1); }
        return 0;
    }
    static int l_outIqs(lua_State* l) {
        luaL_checktype(l, 1, LUA_TTABLE); luaL_checktype(l, 2, LUA_TTABLE);
        auto& v = self(l)->out[3].iq;
        const lua_Integer n = std::min(luaL_len(l, 1), luaL_len(l, 2));
        v.reserve(v.size() + (size_t)n);
        for (lua_Integer k = 1; k <= n; k++) {
            lua_rawgeti(l, 1, k); lua_rawgeti(l, 2, k);
            v.emplace_back((float)lua_tonumber(l, -2), (float)lua_tonumber(l, -1));
            lua_pop(l, 2);
        }
        return 0;
    }
    // ---- dsp.*: the heavy loops in C, on whole arrays (on_reals / on_iqs) ----
    static std::vector<double> arr(lua_State* l, int i) {
        luaL_checktype(l, i, LUA_TTABLE);
        const lua_Integer n = luaL_len(l, i);
        std::vector<double> v((size_t)n);
        for (lua_Integer k = 1; k <= n; k++) { lua_rawgeti(l, i, k); v[(size_t)k - 1] = lua_tonumber(l, -1); lua_pop(l, 1); }
        return v;
    }
    static void pushArr(lua_State* l, const std::vector<double>& v) {
        lua_createtable(l, (int)v.size(), 0);
        for (size_t k = 0; k < v.size(); k++) { lua_pushnumber(l, v[k]); lua_rawseti(l, -2, (lua_Integer)k + 1); }
    }
    // the state table's array field `f` (history kept between passes)
    static std::vector<double> stateArr(lua_State* l, int st, const char* f) {
        std::vector<double> v;
        if (lua_type(l, st) != LUA_TTABLE) return v;
        lua_getfield(l, st, f);
        if (lua_istable(l, -1)) { const lua_Integer n = luaL_len(l, -1); for (lua_Integer k = 1; k <= n; k++) { lua_rawgeti(l, -1, k); v.push_back(lua_tonumber(l, -1)); lua_pop(l, 1); } }
        lua_pop(l, 1);
        return v;
    }
    static void setStateArr(lua_State* l, int st, const char* f, const std::vector<double>& v) {
        if (lua_type(l, st) != LUA_TTABLE) return;
        pushArr(l, v); lua_setfield(l, st, f);
    }
    static double stateNum(lua_State* l, int st, const char* f, double def) {
        if (lua_type(l, st) != LUA_TTABLE) return def;
        lua_getfield(l, st, f); const double v = lua_isnumber(l, -1) ? lua_tonumber(l, -1) : def; lua_pop(l, 1); return v;
    }
    static void setStateNum(lua_State* l, int st, const char* f, double v) { if (lua_type(l, st) != LUA_TTABLE) return; lua_pushnumber(l, v); lua_setfield(l, st, f); }
    // y = dsp.fir(taps, x [, state])      FIR filter (state keeps the history between passes)
    static int l_dspFir(lua_State* l) {
        const auto h = arr(l, 1), x = arr(l, 2);
        auto hist = stateArr(l, 3, "h");
        const size_t T = h.size();
        if (T == 0) { pushArr(l, x); return 1; }
        if (hist.size() != T - 1) hist.assign(T - 1, 0.0);
        std::vector<double> buf(hist); buf.insert(buf.end(), x.begin(), x.end());
        std::vector<double> y(x.size());
        for (size_t n = 0; n < x.size(); n++) { double a = 0; for (size_t k = 0; k < T; k++) a += h[k] * buf[n + T - 1 - k]; y[n] = a; }
        setStateArr(l, 3, "h", std::vector<double>(buf.end() - (long)(T - 1), buf.end()));
        pushArr(l, y);
        return 1;
    }
    // i2, q2 = dsp.mix(i, q, hz, rate [, state])   shift by hz (state keeps the phase)
    static int l_dspMix(lua_State* l) {
        const auto i = arr(l, 1), q = arr(l, 2);
        const double hz = luaL_checknumber(l, 3), rate = luaL_checknumber(l, 4);
        double ph = stateNum(l, 5, "ph", 0.0);
        const double st = 2.0 * PI_D * hz / rate;
        const size_t n = std::min(i.size(), q.size());
        std::vector<double> a(n), b(n);
        for (size_t k = 0; k < n; k++) { const double c = std::cos(ph), s = std::sin(ph); a[k] = i[k] * c - q[k] * s; b[k] = i[k] * s + q[k] * c; ph = std::fmod(ph + st, 2.0 * PI_D); }
        setStateNum(l, 5, "ph", ph);
        pushArr(l, a); pushArr(l, b);
        return 2;
    }
    // f = dsp.fm(i, q [, state])   instantaneous frequency (radians per sample)
    static int l_dspFm(lua_State* l) {
        const auto i = arr(l, 1), q = arr(l, 2);
        double pi = stateNum(l, 3, "i", 1.0), pq = stateNum(l, 3, "q", 0.0);
        const size_t n = std::min(i.size(), q.size());
        std::vector<double> f(n);
        for (size_t k = 0; k < n; k++) { f[k] = std::atan2(q[k] * pi - i[k] * pq, i[k] * pi + q[k] * pq); pi = i[k]; pq = q[k]; }
        setStateNum(l, 3, "i", pi); setStateNum(l, 3, "q", pq);
        pushArr(l, f);
        return 1;
    }
    // y = dsp.decimate(x, n [, state])   the mean of every n samples
    static int l_dspDecim(lua_State* l) {
        const auto x = arr(l, 1);
        const int N = (int)std::max<lua_Integer>(1, luaL_checkinteger(l, 2));
        double acc = stateNum(l, 3, "a", 0.0); int cnt = (int)stateNum(l, 3, "c", 0.0);
        std::vector<double> y;
        for (double v : x) { acc += v; if (++cnt == N) { y.push_back(acc / N); acc = 0; cnt = 0; } }
        setStateNum(l, 3, "a", acc); setStateNum(l, 3, "c", cnt);
        pushArr(l, y);
        return 1;
    }
    // m = dsp.mag(i, q)   |i + jq|
    static int l_dspMag(lua_State* l) {
        const auto i = arr(l, 1), q = arr(l, 2);
        std::vector<double> m(std::min(i.size(), q.size()));
        for (size_t k = 0; k < m.size(); k++) m[k] = std::hypot(i[k], q[k]);
        pushArr(l, m);
        return 1;
    }
    // s, s2, lo, hi = dsp.stats(x)   sum, sum of squares, minimum, maximum
    static int l_dspStats(lua_State* l) {
        const auto x = arr(l, 1);
        double s = 0, s2 = 0, lo = x.empty() ? 0 : x[0], hi = lo;
        for (double v : x) { s += v; s2 += v * v; lo = std::min(lo, v); hi = std::max(hi, v); }
        lua_pushnumber(l, s); lua_pushnumber(l, s2); lua_pushnumber(l, lo); lua_pushnumber(l, hi);
        return 4;
    }
    // y = dsp.scale(x, k [, c])   k * x + c
    static int l_dspScale(lua_State* l) {
        auto x = arr(l, 1);
        const double k = luaL_checknumber(l, 2), c = luaL_optnumber(l, 3, 0.0);
        for (double& v : x) v = v * k + c;
        pushArr(l, x);
        return 1;
    }

    // position(id, lat, lon [, label [, info]]): to the map (as the Position to map block)
    static int l_position(lua_State* l) {
        PosReport r;
        r.kind = PosKind::PIPE;
        r.id = luaL_tolstring(l, 1, nullptr); lua_pop(l, 1);
        r.lat = luaL_checknumber(l, 2); r.lon = luaL_checknumber(l, 3);
        if (!lua_isnoneornil(l, 4)) { r.label = luaL_tolstring(l, 4, nullptr); lua_pop(l, 1); }
        if (!lua_isnoneornil(l, 5)) { r.info = luaL_tolstring(l, 5, nullptr); lua_pop(l, 1); }
        if (r.label.empty()) r.label = r.id;
        if (const std::string* c = runningChain()) r.info += (r.info.empty() ? "" : "  ") + std::string("(") + *c + ")";
        positionBus().report(r);
        return 0;
    }
    static int l_setLevels(lua_State* l) { self(l)->out[2].levels = (int)std::clamp<lua_Integer>(luaL_checkinteger(l, 1), 2, 256); return 0; }
    static int l_show(lua_State* l) {
        ScriptBlock* b = self(l);
        const std::string k = luaL_tolstring(l, 1, nullptr);
        lua_pop(l, 1);
        const std::string v = lua_isnoneornil(l, 2) ? std::string() : std::string(luaL_tolstring(l, 2, nullptr));
        for (auto& kv : b->table) if (kv.first == k) { kv.second = v; return 0; }
        if (b->table.size() < 40) b->table.push_back({k, v});
        return 0;
    }
    static int l_log(lua_State* l) {
        ScriptBlock* b = self(l);
        std::string s;
        const int n = lua_gettop(l);
        for (int i = 1; i <= n; i++) { if (i > 1) s += "  "; s += luaL_tolstring(l, i, nullptr); lua_pop(l, 1); }
        b->logLines.push_back(s);
        while (b->logLines.size() > 200) b->logLines.pop_front();
        return 0;
    }
    static int l_clearLog(lua_State* l) { self(l)->logLines.clear(); return 0; }
    static int l_rate(lua_State* l) {
        ScriptBlock* b = self(l);
        const lua_Integer p = luaL_optinteger(l, 1, 1);
        lua_pushnumber(l, p >= 1 && p <= (lua_Integer)b->inRates.size() ? b->inRates[(size_t)p - 1] : 0.0);
        return 1;
    }
    static int l_hex(lua_State* l) {
        const std::string s = bytesArg(l, 1);
        std::string h;
        char t[4];
        for (unsigned char c : s) { std::snprintf(t, sizeof(t), h.empty() ? "%02X" : " %02X", c); h += t; }
        lua_pushstring(l, h.c_str());
        return 1;
    }
    // --- crypto (CryptoLite): keys and data are byte strings (or tables of byte values) ---
    static int l_aesCtr(lua_State* l) {   // aes_ctr(key, data [, nonce]) -> string (en/decrypt)
        const std::string key = bytesArg(l, 1), data = bytesArg(l, 2);
        std::string nonce = lua_isnoneornil(l, 3) ? std::string() : bytesArg(l, 3);
        if (key.size() != 16 && key.size() != 32) return luaL_error(l, "aes_ctr: key must be 16 or 32 bytes");
        crypto::Aes a; a.setKey((const uint8_t*)key.data(), key.size());
        uint8_t n[16] = {};
        for (size_t i = 0; i < nonce.size() && i < 16; i++) n[i] = (uint8_t)nonce[i];
        std::string out(data.size(), 0);
        a.ctr(n, (const uint8_t*)data.data(), (uint8_t*)out.data(), data.size());
        lua_pushlstring(l, out.data(), out.size());
        return 1;
    }
    static int aesEcb(lua_State* l, bool enc) {
        const std::string key = bytesArg(l, 1), data = bytesArg(l, 2);
        if (key.size() != 16 && key.size() != 32) return luaL_error(l, "aes_ecb: key must be 16 or 32 bytes");
        crypto::Aes a; a.setKey((const uint8_t*)key.data(), key.size());
        std::string out = data;
        out.resize((data.size() + 15) / 16 * 16, 0);
        if (enc) a.ecbEncrypt((const uint8_t*)out.data(), (uint8_t*)out.data(), out.size());
        else a.ecbDecrypt((const uint8_t*)out.data(), (uint8_t*)out.data(), out.size());
        lua_pushlstring(l, out.data(), out.size());
        return 1;
    }
    static int l_aesEcbEnc(lua_State* l) { return aesEcb(l, true); }
    static int l_aesEcbDec(lua_State* l) { return aesEcb(l, false); }
    static int l_sha256(lua_State* l) {   // sha256(data) -> 32-byte string
        const std::string s = bytesArg(l, 1);
        auto d = crypto::Sha256::of((const uint8_t*)s.data(), s.size());
        lua_pushlstring(l, (const char*)d.data(), d.size());
        return 1;
    }
    static int l_hmac(lua_State* l) {     // hmac_sha256(key, data) -> 32-byte string
        const std::string key = bytesArg(l, 1), s = bytesArg(l, 2);
        auto d = crypto::hmacSha256((const uint8_t*)key.data(), key.size(), (const uint8_t*)s.data(), s.size());
        lua_pushlstring(l, (const char*)d.data(), d.size());
        return 1;
    }

    void closeState() {
        if (L) lua_close(L);
        L = nullptr;
        fnBit = fnReal = fnIq = fnFrame = fnTick = LUA_NOREF;
        fnBits = fnReals = fnIqs = LUA_NOREF;
        memUsed = 0;
    }
    int ref(const char* name) {
        lua_getglobal(L, name);
        if (lua_isfunction(L, -1)) return luaL_ref(L, LUA_REGISTRYINDEX);
        lua_pop(L, 1);
        return LUA_NOREF;
    }
    // a new interpreter with the script loaded and its top level run
    void load() {
        closeState();
        err.clear(); table.clear(); logLines.clear(); calls = 0;
        loadedVersion = paramVersion;
        loadedCode = text("code");
        L = lua_newstate(alloc, this);
        if (!L) { err = "could not start Lua"; return; }
        *(ScriptBlock**)lua_getextraspace(L) = this;
        // the safe libraries only: no io, os, package (require), debug
        const luaL_Reg libs[] = {{LUA_GNAME, luaopen_base}, {LUA_COLIBNAME, luaopen_coroutine}, {LUA_TABLIBNAME, luaopen_table},
                                 {LUA_STRLIBNAME, luaopen_string}, {LUA_MATHLIBNAME, luaopen_math}, {LUA_UTF8LIBNAME, luaopen_utf8}};
        for (const auto& lib : libs) { luaL_requiref(L, lib.name, lib.func, 1); lua_pop(L, 1); }
        for (const char* g : {"dofile", "loadfile", "collectgarbage"}) { lua_pushnil(L); lua_setglobal(L, g); }
        const luaL_Reg fns[] = {{"emit", l_emit}, {"out_real", l_outReal}, {"out_bit", l_outBit}, {"out_iq", l_outIq},
                                {"set_levels", l_setLevels}, {"show", l_show}, {"log", l_log}, {"print", l_log},
                                {"clear_log", l_clearLog}, {"rate", l_rate}, {"hex", l_hex},
                                {"aes_ctr", l_aesCtr}, {"aes_ecb_encrypt", l_aesEcbEnc}, {"aes_ecb_decrypt", l_aesEcbDec},
                                {"sha256", l_sha256}, {"hmac_sha256", l_hmac},
                                {"out_reals", l_outReals}, {"out_bits", l_outBits}, {"out_iqs", l_outIqs}, {"position", l_position}};
        for (const auto& f : fns) { lua_pushcfunction(L, f.func); lua_setglobal(L, f.name); }
        const luaL_Reg dsp[] = {{"fir", l_dspFir}, {"mix", l_dspMix}, {"fm", l_dspFm}, {"decimate", l_dspDecim}, {"mag", l_dspMag},
                                {"stats", l_dspStats}, {"scale", l_dspScale}, {nullptr, nullptr}};
        luaL_newlib(L, dsp);
        lua_setglobal(L, "dsp");
        lua_createtable(L, 4, 0);
        for (int i = 1; i <= 4; i++) { lua_pushnumber(L, num("p" + std::to_string(i))); lua_rawseti(L, -2, i); }
        lua_setglobal(L, "P");
        lua_pushstring(L, text("arg").c_str());
        lua_setglobal(L, "ARG");
        lua_sethook(L, hook, LUA_MASKCOUNT, 20000);
        deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        if (luaL_loadbuffer(L, loadedCode.data(), loadedCode.size(), "=script") != LUA_OK || lua_pcall(L, 0, 0, 0) != LUA_OK) {
            err = lua_tostring(L, -1) ? lua_tostring(L, -1) : "error";
            lua_pop(L, 1);
            return;
        }
        fnBit = ref("on_bit"); fnReal = ref("on_real"); fnIq = ref("on_iq"); fnFrame = ref("on_frame"); fnTick = ref("on_tick");
        fnBits = ref("on_bits"); fnReals = ref("on_reals"); fnIqs = ref("on_iqs");
    }
    // calls a function whose arguments are on the stack; false on an error (kept in err)
    bool call(int nargs) {
        if (lua_pcall(L, nargs, 0, 0) == LUA_OK) return true;
        err = lua_tostring(L, -1) ? lua_tostring(L, -1) : "error";
        lua_pop(L, 1);
        return false;
    }
    // P[] and ARG follow the block's parameters without reloading the script
    void updateParams() {
        lua_getglobal(L, "P");
        if (lua_istable(L, -1)) for (int i = 1; i <= 4; i++) { lua_pushnumber(L, num("p" + std::to_string(i))); lua_rawseti(L, -2, i); }
        lua_pop(L, 1);
        lua_pushstring(L, text("arg").c_str());
        lua_setglobal(L, "ARG");
    }

    static long long fileTime(const std::string& p) {
        struct stat st;
        return stat(p.c_str(), &st) == 0 ? (long long)st.st_mtime * 1000 + (long long)st.st_size % 1000 : 0;
    }
    // the code changed in the external editor: into the parameter (saved with the pipeline)
    void pollFile() {
        if (editPath.empty()) return;
        const auto now = std::chrono::steady_clock::now();
        if (now - lastFileCheck < std::chrono::milliseconds(500)) return;
        lastFileCheck = now;
        const long long t = fileTime(editPath);
        if (t == 0 || t == editMtime) return;
        editMtime = t;
        std::ifstream f(editPath, std::ios::binary);
        std::stringstream ss;
        ss << f.rdbuf();
        std::string code = ss.str();
        code.erase(std::remove(code.begin(), code.end(), '\r'), code.end());
        for (auto& p : params) if (p.key == "code" && p.text != code) { p.text = code; paramVersion++; wantsSave = true; }
    }

public:
    ScriptBlock() {
        type = "script"; title = "Script (Lua)"; category = "Code";
        ins = {{"in", PT::All}}; maxIns = 4;
        setOuts({{"frames", PT::Frames}, {"real", PT::Real}, {"bits", PT::Sym}, {"iq", PT::IQ}});
        addText("code", "Code (Lua)",
                "-- Lua 5.4. Called for every element of the inputs:\n"
                "--   on_bit(b, port)  on_real(x, port)  on_iq(i, q, port)  on_frame(s, port)  on_tick(dt)\n"
                "-- Results: emit(s) (a frame), out_real(x), out_bit(b), out_iq(i, q), show(name, value), log(...)\n"
                "local n = 0\n"
                "function on_frame(s, port)\n"
                "  n = n + 1\n"
                "  show(\"frames\", n)\n"
                "  emit(s)\n"
                "end\n").hidden = true;
        addNum("rate", "Output rate (0 = input's)", 0, 0, 1e8, 100, "S/s");
        addNum("p1", "P[1]", 0, -1e9, 1e9, 1, "", 3);
        addNum("p2", "P[2]", 0, -1e9, 1e9, 1, "", 3);
        addNum("p3", "P[3]", 0, -1e9, 1e9, 1, "", 3);
        addNum("p4", "P[4]", 0, -1e9, 1e9, 1, "", 3);
        addText("arg", "ARG (text)", "");
    }
    ~ScriptBlock() override { closeState(); }
    void reset() override { closeState(); loadedVersion = -1; }

    // the error, the table and the log as text (Copy log, tests)
    std::string summary() const {
        std::string t = err.empty() ? "" : "error: " + err + "\n";
        for (const auto& kv : table) t += kv.first + ": " + kv.second + "\n";
        for (const auto& l : logLines) t += l + "\n";
        return t;
    }
    std::vector<std::string> buttons() const override { return {"Edit code", "Restart", "Copy log"}; }
    void onButton(int i) override {
        if (i == 1) { loadedVersion = -1; return; }   // reloaded on the next pass
        if (i == 2) {
            const std::string t = summary();
            sf::Clipboard::setString(sf::String::fromUtf8(t.begin(), t.end()));
            return;
        }
        // Edit code: a file next to pipelines.json, opened in the system's editor; saving it
        // there reloads the script (pollFile)
        try {
            std::filesystem::path dir = hooks().storePath ? std::filesystem::path(hooks().storePath()).parent_path() : std::filesystem::temp_directory_path();
            dir /= "scripts";
            std::filesystem::create_directories(dir);
            if (editPath.empty()) {
                char name[64];
                std::snprintf(name, sizeof(name), "script_%d_%04x.lua", id, (unsigned)(std::rand() & 0xFFFF));
                editPath = (dir / name).string();
            }
            std::ofstream f(editPath, std::ios::binary);
            f << text("code");
            f.close();
            editMtime = fileTime(editPath);
            openWithDefaultApp(editPath);
        } catch (...) {
            err = "could not write the script file for editing";
        }
    }
    std::string status() const override {
        if (!err.empty()) return "error (see the block)";
        char b[96];
        std::snprintf(b, sizeof(b), "running, %lld calls, %.1f MB", calls, memUsed / 1048576.0);
        return b;
    }
    sf::Vector2f viewSize() const override { return {440.0f, 200.0f}; }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        d.rect(r, sf::Color(6, 10, 14), sf::Color(50, 60, 75));
        float y = r.position.y + 3;
        auto line = [&](std::string s, sf::Color c) {
            if (y > r.position.y + r.size.y - 13) return;
            while (!s.empty() && d.width(s, 10) > r.size.x - 8) {
                unsigned char ch;
                do { ch = (unsigned char)s.back(); s.pop_back(); } while (!s.empty() && (ch & 0xC0) == 0x80);
            }
            d.text(s, r.position.x + 4, y, 10, c);
            y += 13.0f;
        };
        if (!err.empty()) {
            // the message can be long: a few lines of it
            std::string e = err;
            for (int k = 0; k < 4 && !e.empty(); k++) {
                size_t cut = e.size();
                while (cut > 1 && d.width(e.substr(0, cut), 10) > r.size.x - 8) cut--;
                line(e.substr(0, cut), sf::Color(255, 120, 110));
                e.erase(0, cut);
            }
        }
        for (const auto& kv : table) line(kv.first + ": " + kv.second, sf::Color(255, 210, 120));
        if (!table.empty() && !logLines.empty()) y += 3;
        const int rows = std::max(0, (int)((r.position.y + r.size.y - y - 2) / 13.0f));
        const size_t from = logLines.size() > (size_t)rows ? logLines.size() - rows : 0;
        for (size_t k = from; k < logLines.size(); k++) line(logLines[k], sf::Color(170, 230, 180));
        if (err.empty() && table.empty() && logLines.empty()) line("(nothing shown yet: show() / log() in the script)", sf::Color(110, 110, 120));
    }

    void process(const std::vector<const Stream*>& in) override {
        for (auto& o : out) o.clear();
        out[0].type = PT::Frames; out[1].type = PT::Real; out[2].type = PT::Sym; out[3].type = PT::IQ;
        pollFile();
        if (loadedVersion < 0 || text("code") != loadedCode) load();
        else if (loadedVersion != paramVersion && L) { updateParams(); loadedVersion = paramVersion; }
        inRates.assign(in.size(), 0.0);
        double first = 0.0;
        for (size_t k = 0; k < in.size(); k++) if (in[k]) { inRates[k] = in[k]->rate; if (first <= 0) first = in[k]->rate; }
        const double outRate = num("rate") > 0 ? num("rate") : first;
        for (auto& o : out) o.rate = outRate;
        out[0].rate = first;
        if (!L || !err.empty()) return;
        deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        for (size_t k = 0; k < in.size(); k++) {
            const Stream* s = in[k];
            if (!s) continue;
            const lua_Integer port = (lua_Integer)k + 1;
            // the array versions: one call for the whole pass
            if (s->type == PT::Real && fnReals != LUA_NOREF && !s->re.empty()) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, fnReals);
                lua_createtable(L, (int)s->re.size(), 0);
                for (size_t i = 0; i < s->re.size(); i++) { lua_pushnumber(L, s->re[i]); lua_rawseti(L, -2, (lua_Integer)i + 1); }
                lua_pushinteger(L, port);
                calls++;
                if (!call(2)) return;
                continue;
            }
            if (s->type == PT::IQ && fnIqs != LUA_NOREF && !s->iq.empty()) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, fnIqs);
                lua_createtable(L, (int)s->iq.size(), 0);
                for (size_t i = 0; i < s->iq.size(); i++) { lua_pushnumber(L, s->iq[i].real()); lua_rawseti(L, -2, (lua_Integer)i + 1); }
                lua_createtable(L, (int)s->iq.size(), 0);
                for (size_t i = 0; i < s->iq.size(); i++) { lua_pushnumber(L, s->iq[i].imag()); lua_rawseti(L, -2, (lua_Integer)i + 1); }
                lua_pushinteger(L, port);
                calls++;
                if (!call(3)) return;
                continue;
            }
            if (s->type == PT::Sym && fnBits != LUA_NOREF && !s->sym.empty()) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, fnBits);
                lua_createtable(L, (int)s->sym.size(), 0);
                for (size_t i = 0; i < s->sym.size(); i++) { lua_pushinteger(L, s->sym[i]); lua_rawseti(L, -2, (lua_Integer)i + 1); }
                lua_pushinteger(L, port);
                calls++;
                if (!call(2)) return;
                continue;
            }
            switch (s->type) {
            case PT::Sym:
                if (fnBit == LUA_NOREF) break;
                for (uint8_t v : s->sym) {
                    lua_rawgeti(L, LUA_REGISTRYINDEX, fnBit); lua_pushinteger(L, v); lua_pushinteger(L, port);
                    calls++;
                    if (!call(2)) return;
                }
                break;
            case PT::Real:
                if (fnReal == LUA_NOREF) break;
                for (float v : s->re) {
                    lua_rawgeti(L, LUA_REGISTRYINDEX, fnReal); lua_pushnumber(L, v); lua_pushinteger(L, port);
                    calls++;
                    if (!call(2)) return;
                }
                break;
            case PT::IQ:
                if (fnIq == LUA_NOREF) break;
                for (const CF& v : s->iq) {
                    lua_rawgeti(L, LUA_REGISTRYINDEX, fnIq); lua_pushnumber(L, v.real()); lua_pushnumber(L, v.imag()); lua_pushinteger(L, port);
                    calls++;
                    if (!call(3)) return;
                }
                break;
            case PT::Frames:
                if (fnFrame == LUA_NOREF) break;
                for (const auto& f : s->frames) {
                    lua_rawgeti(L, LUA_REGISTRYINDEX, fnFrame); lua_pushlstring(L, (const char*)f.data(), f.size()); lua_pushinteger(L, port);
                    calls++;
                    if (!call(2)) return;
                }
                break;
            default:
                break;
            }
        }
        if (fnTick != LUA_NOREF) {
            lua_rawgeti(L, LUA_REGISTRYINDEX, fnTick); lua_pushnumber(L, tick);
            if (!call(1)) return;
        }
        if (!out[0].frames.empty()) out[0].newBurst = true;
    }
};
