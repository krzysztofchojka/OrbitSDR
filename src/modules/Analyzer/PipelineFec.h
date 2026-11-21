#pragma once
// =====================================================================
//  Error correction for building decoders (included from Pipeline.h,
//  inside namespace pl), general where the older blocks are fixed to one
//  code:
//    - Convolutional encoder / Viterbi decoder: K = 3 .. 9, rate 1/2 or
//      1/3, any polynomials, puncturing (2/3, 3/4, 5/6 ... by a pattern);
//    - Reed-Solomon over GF(256): any (n, k) up to 255, the field's
//      polynomial, the first root and its step, interleaving, the CCSDS
//      dual basis; encode or decode;
//    - BCH (binary, n = 2^m - 1, shortened too): POCSAG (31,21), ...;
//    - Golay (23,12) / (24,12);
//    - block interleaver / deinterleaver (rows x columns);
//    - lab tools: bit errors on purpose, and a bit error rate meter.
//  Bits: one symbol (0 / 1) each; soft bits (Viterbi): real, positive = 1.
// =====================================================================

inline int parityU(uint32_t v) { v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return (int)(v & 1); }

// "0x4F, 0x6D", "171 133" (octal when every digit is 0-7 and there is no 0x), "79,91"
inline std::vector<uint32_t> parsePolys(const std::string& s, bool octalDefault) {
    std::vector<uint32_t> v;
    std::string cur;
    auto flush = [&]() {
        if (cur.empty()) return;
        uint32_t x = 0;
        if (cur.size() > 2 && cur[0] == '0' && (cur[1] == 'x' || cur[1] == 'X')) x = (uint32_t)std::strtoul(cur.c_str() + 2, nullptr, 16);
        else {
            bool oct = octalDefault;
            for (char c : cur) if (c == '8' || c == '9') oct = false;
            x = (uint32_t)std::strtoul(cur.c_str(), nullptr, oct ? 8 : 10);
        }
        v.push_back(x);
        cur.clear();
    };
    for (char c : s) { if (std::isxdigit((unsigned char)c) || c == 'x' || c == 'X') cur += c; else flush(); }
    flush();
    return v;
}
inline uint32_t reverseBits(uint32_t v, int n) { uint32_t r = 0; for (int i = 0; i < n; i++) if (v & (1u << i)) r |= 1u << (n - 1 - i); return r; }

// A convolutional code: K, rate 1/R, polynomials with the newest bit as the lowest one
// (OrbitSDR's convention, CCSDS = 0x4F 0x6D); the other order (GNU Radio / octal 171 133)
// is reversed into it
struct ConvSpec {
    int K = 7;
    std::vector<uint32_t> polys {0x4F, 0x6D};
    std::vector<uint8_t> punct;   // 1 = sent, 0 = punctured (over the coded bits); empty: none
    std::string err;
    bool set(int k, const std::string& polyText, int order, const std::string& punctText) {
        err.clear();
        K = std::clamp(k, 3, 9);
        polys = parsePolys(polyText, order == 1);
        if (polys.size() < 2 || polys.size() > 3) { err = "2 or 3 polynomials (rate 1/2 or 1/3)"; polys = {0x4F, 0x6D}; return false; }
        for (auto& p : polys) { p &= (1u << K) - 1; if (order == 1) p = reverseBits(p, K); }
        punct.clear();
        for (char c : punctText) if (c == '0' || c == '1') punct.push_back((uint8_t)(c - '0'));
        if (!punct.empty() && punct.size() % polys.size()) { err = "the puncturing pattern's length must be a multiple of " + std::to_string(polys.size()); punct.clear(); return false; }
        if (!punct.empty() && std::find(punct.begin(), punct.end(), 1) == punct.end()) { err = "the puncturing pattern sends nothing"; punct.clear(); return false; }
        return true;
    }
};
inline void convSpecParams(Block& b) {
    b.addNum("k", "Constraint length K", 7, 3, 9, 1, "");
    b.addText("polys", "Polynomials", "0x4F, 0x6D");
    b.addChoice("order", "Polynomial bit order", {"newest bit = LSB (OrbitSDR, CCSDS 0x4F 0x6D)", "newest bit = MSB (GNU Radio, octal 171 133)"});
    b.addText("punct", "Puncturing (1 sent, 0 not; empty: none)", "");
}

class ConvEncoderGen : public Block {
    ConvSpec cs;
    uint32_t state = 0;
    size_t pp = 0;
public:
    ConvEncoderGen() { type = "convenc2"; title = "Convolutional encoder (any K, rate, puncturing)"; category = "Modulate";
                       ins = {{"bits", PT::Sym}}; setOuts({{"coded", PT::Sym}}); convSpecParams(*this); }
    void reset() override { state = 0; pp = 0; }
    std::string status() const override { return cs.err.empty() ? "K=" + std::to_string(cs.K) + ", rate 1/" + std::to_string(cs.polys.size()) + (cs.punct.empty() ? "" : " punctured") : cs.err; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        passOn(in[0], o, PT::Sym, 0);
        if (!in[0]) return;
        if (changed(1.0)) { cs.set((int)num("k"), text("polys"), choice("order"), text("punct")); reset(); }
        const size_t R = cs.polys.size();
        size_t sent = 0, kept = 0;
        for (size_t i = 0; i < cs.punct.size(); i++) kept += cs.punct[i];
        o.rate = in[0]->rate * (cs.punct.empty() ? (double)R : (double)kept / (cs.punct.size() / R));
        (void)sent;
        for (uint8_t b : in[0]->sym) {
            if (b == FRAME) { o.sym.push_back(FRAME); continue; }
            const uint32_t reg = ((state << 1) | (b & 1)) & ((1u << cs.K) - 1);
            for (size_t r = 0; r < R; r++) {
                const bool send = cs.punct.empty() || cs.punct[pp] == 1;
                if (!cs.punct.empty()) pp = (pp + 1) % cs.punct.size();
                if (send) o.sym.push_back((uint8_t)parityU(reg & cs.polys[r]));
            }
            state = reg & ((1u << (cs.K - 1)) - 1);
        }
    }
};

// Viterbi decoder for any ConvSpec (soft input, positive = 1; a punctured place counts as 0)
class ViterbiGen : public Block {
    ConvSpec cs;
    int NS = 64;
    std::vector<double> pm, nm;
    std::vector<std::vector<uint64_t>> dec;   // per step: NS decision bits
    std::vector<float> pend;                  // coded values waiting for a whole step
    size_t pp = 0;
    long long steps = 0;
    double quality = 0.0;
    static constexpr int TB = 160, CHUNK = 256;
    void init() {
        NS = 1 << (cs.K - 1);
        pm.assign(NS, -1e9); pm[0] = 0.0; nm.assign(NS, 0.0);
        dec.clear(); pend.clear(); pp = 0;
    }
    void traceback(Stream& o, size_t outN) {
        int s = 0;
        for (int k = 1; k < NS; k++) if (pm[k] > pm[s]) s = k;
        std::vector<uint8_t> rev;
        for (size_t k = dec.size(); k-- > 0;) {
            const int x = (int)((dec[k][s >> 6] >> (s & 63)) & 1);
            if (k < outN) rev.push_back((uint8_t)(s & 1));
            s = (s >> 1) | (x << (cs.K - 2));
        }
        for (size_t i = rev.size(); i-- > 0;) o.sym.push_back(rev[i]);
        dec.erase(dec.begin(), dec.begin() + (long)outN);
    }
public:
    ViterbiGen() { type = "viterbi2"; title = "Viterbi decoder (any K, rate, puncturing)"; category = "Bits";
                   ins = {{"soft", PT::Real}}; setOuts({{"bits", PT::Sym}}); convSpecParams(*this); init(); }
    void reset() override { init(); }
    std::string status() const override {
        if (!cs.err.empty()) return cs.err;
        char b[96];
        std::snprintf(b, sizeof(b), "K=%d 1/%d%s, %lld bits, path quality %.0f%%", cs.K, (int)cs.polys.size(), cs.punct.empty() ? "" : " punct.", steps, std::clamp(quality, 0.0, 1.0) * 100.0);
        return b;
    }
    // the decoded bits still in the decoder: out at the end of a burst / a recording
    void flush(Stream& o) { if (!dec.empty()) traceback(o, dec.size()); }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        passOn(in[0], o, PT::Sym, 0);
        o.levels = 2;
        if (!in[0]) return;
        if (changed(1.0)) { cs.set((int)num("k"), text("polys"), choice("order"), text("punct")); init(); }
        const size_t R = cs.polys.size();
        size_t kept = 0;
        for (uint8_t p : cs.punct) kept += p;
        const double codedPerBit = cs.punct.empty() ? (double)R : (double)kept / (cs.punct.size() / R);
        o.rate = in[0]->rate / codedPerBit;
        if (in[0]->newBurst) { flush(o); init(); }
        const int words = (NS + 63) / 64;
        double scale = 0.0;
        for (float v : in[0]->re) {
            // depuncture: put 0 (no information) where nothing was sent
            if (!cs.punct.empty()) { while (cs.punct[pp] == 0) { pend.push_back(0.0f); pp = (pp + 1) % cs.punct.size(); } pp = (pp + 1) % cs.punct.size(); }
            pend.push_back(v);
            if (!cs.punct.empty()) while (pend.size() % R != 0 && cs.punct[pp] == 0) { pend.push_back(0.0f); pp = (pp + 1) % cs.punct.size(); }
            while (pend.size() >= R) {
                std::vector<uint64_t> d(words, 0);
                double best = -1e300;
                for (int ns = 0; ns < NS; ns++) {
                    const int b = ns & 1;
                    double m[2];
                    for (int x = 0; x < 2; x++) {
                        const int s = (ns >> 1) | (x << (cs.K - 2));
                        const uint32_t reg = ((uint32_t)s << 1) | (uint32_t)b;
                        double bm = 0.0;
                        for (size_t r = 0; r < R; r++) bm += parityU(reg & cs.polys[r]) ? pend[r] : -pend[r];
                        m[x] = pm[s] + bm;
                    }
                    const int x = m[1] > m[0];
                    nm[ns] = m[x];
                    if (x) d[ns >> 6] |= (uint64_t)1 << (ns & 63);
                    best = std::max(best, nm[ns]);
                }
                double avg = 0.0;
                for (int s = 0; s < NS; s++) { pm[s] = nm[s] - best; avg += pm[s]; }
                avg /= NS;
                for (size_t r = 0; r < R; r++) scale = std::max(scale, (double)std::fabs(pend[r]));
                quality += 0.0005 * (std::min(1.0, -avg / (2.0 * std::max(1e-9, scale) * R * 4.0)) - quality);
                pend.erase(pend.begin(), pend.begin() + (long)R);
                dec.push_back(std::move(d));
                steps++;
                if ((int)dec.size() >= TB + CHUNK) traceback(o, CHUNK);
            }
        }
    }
};

// ---------------------------------------------------------------------
//  Reed-Solomon over GF(2^8), any (n, k)
// ---------------------------------------------------------------------
class RsCodec {
    int NROOTS = 32, FCR = 112, PRIM = 11, IPRIM = 116, GFPOLY = 0x187;
    static constexpr int NN = 255, A0 = 255;
    uint8_t alpha[256], index[256], tal[256], tal1[256];
    std::vector<uint8_t> gen;
    int modnn(int x) const { while (x >= 255) { x -= 255; x = (x >> 8) + (x & 255); } return x; }
public:
    std::string err;
    bool configure(int nroots, int fcr, int prim, int gfpoly) {
        err.clear();
        NROOTS = std::clamp(nroots, 2, 128); FCR = std::clamp(fcr, 0, 254); PRIM = std::clamp(prim, 1, 254); GFPOLY = gfpoly;
        int sr = 1;
        for (int i = 0; i < NN; i++) {
            alpha[i] = (uint8_t)sr; index[sr] = (uint8_t)i;
            sr <<= 1; if (sr & 256) sr ^= GFPOLY; sr &= 255;
        }
        if (sr != 1) { err = "the field polynomial is not primitive"; return false; }
        alpha[NN] = 0; index[0] = A0;
        IPRIM = 1; while (IPRIM % PRIM != 0) IPRIM += NN;
        IPRIM /= PRIM;
        gen.assign(NROOTS + 1, 0);
        gen[0] = 1;
        for (int i = 0, root = FCR * PRIM; i < NROOTS; i++, root += PRIM) {
            gen[i + 1] = 1;
            for (int j = i; j > 0; j--) gen[j] = gen[j] ? (uint8_t)(gen[j - 1] ^ alpha[modnn(index[gen[j]] + root)]) : gen[j - 1];
            gen[0] = alpha[modnn(index[gen[0]] + root)];
        }
        for (int i = 0; i <= NROOTS; i++) gen[i] = index[gen[i]];
        static const uint8_t T[8] = {0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b};
        for (int i = 0; i < 256; i++) {
            int v = 0;
            for (int j = 0; j < 8; j++) for (int k = 0; k < 8; k++) if (i & (1 << k)) v ^= T[7 - k] & (1 << j);
            tal[i] = (uint8_t)v; tal1[v] = (uint8_t)i;
        }
        return true;
    }
    int nroots() const { return NROOTS; }
    // data (255 - nroots - pad bytes) -> parity (nroots bytes)
    void encode(const uint8_t* data, int len, uint8_t* parity, bool dual) const {
        std::vector<uint8_t> p(NROOTS, 0);
        for (int i = 0; i < len; i++) {
            const uint8_t d = dual ? tal1[data[i]] : data[i];
            const int fb = index[d ^ p[0]];
            if (fb != A0) for (int j = 1; j < NROOTS; j++) p[j] ^= alpha[modnn(fb + gen[NROOTS - j])];
            std::memmove(p.data(), p.data() + 1, NROOTS - 1);
            p[NROOTS - 1] = fb != A0 ? alpha[modnn(fb + gen[0])] : 0;
        }
        for (int i = 0; i < NROOTS; i++) parity[i] = dual ? tal[p[i]] : p[i];
    }
    // a codeword of `len` = 255 - pad bytes, corrected in place: errors fixed, or -1
    int decode(uint8_t* cw, int len, bool dual) const {
        const int pad = NN - len;
        std::vector<uint8_t> data(NN, 0);
        for (int i = 0; i < len; i++) data[pad + i] = dual ? tal1[cw[i]] : cw[i];
        std::vector<int> s(NROOTS);
        for (int i = 0; i < NROOTS; i++) s[i] = data[0];
        for (int j = 1; j < NN; j++)
            for (int i = 0; i < NROOTS; i++) s[i] = s[i] == 0 ? data[j] : data[j] ^ alpha[modnn(index[s[i]] + (FCR + i) * PRIM)];
        bool any = false;
        for (int i = 0; i < NROOTS; i++) { any = any || s[i]; s[i] = index[s[i]]; }
        if (!any) return 0;
        std::vector<int> lambda(NROOTS + 1, 0), b(NROOTS + 1), t(NROOTS + 1);
        lambda[0] = 1;
        for (int i = 0; i <= NROOTS; i++) b[i] = index[lambda[i]];
        int el = 0;
        for (int r = 1; r <= NROOTS; r++) {
            int discr = 0;
            for (int i = 0; i < r; i++) if (lambda[i] != 0 && s[r - i - 1] != A0) discr ^= alpha[modnn(index[lambda[i]] + s[r - i - 1])];
            discr = index[discr];
            if (discr == A0) { std::memmove(&b[1], &b[0], NROOTS * sizeof(int)); b[0] = A0; }
            else {
                t[0] = lambda[0];
                for (int i = 0; i < NROOTS; i++) t[i + 1] = b[i] != A0 ? lambda[i + 1] ^ alpha[modnn(discr + b[i])] : lambda[i + 1];
                if (2 * el <= r - 1) { el = r - el; for (int i = 0; i <= NROOTS; i++) b[i] = lambda[i] == 0 ? A0 : modnn(index[lambda[i]] - discr + NN); }
                else { std::memmove(&b[1], &b[0], NROOTS * sizeof(int)); b[0] = A0; }
                lambda = t;
            }
        }
        int deg = 0;
        for (int i = 0; i <= NROOTS; i++) { lambda[i] = index[lambda[i]]; if (lambda[i] != A0) deg = i; }
        std::vector<int> reg(NROOTS + 1), root(NROOTS), loc(NROOTS);
        int count = 0;
        for (int i = 1; i <= NROOTS; i++) reg[i] = lambda[i];
        for (int i = 1, k = IPRIM - 1; i <= NN; i++, k = modnn(k + IPRIM)) {
            int q = 1;
            for (int j = deg; j > 0; j--) if (reg[j] != A0) { reg[j] = modnn(reg[j] + j); q ^= alpha[reg[j]]; }
            if (q != 0) continue;
            root[count] = i; loc[count] = k;
            if (++count == deg) break;
        }
        if (deg != count || deg == 0) return -1;
        std::vector<int> omega(NROOTS + 1);
        const int degOmega = deg - 1;
        for (int i = 0; i <= degOmega; i++) {
            int tmp = 0;
            for (int j = i; j >= 0; j--) if (s[i - j] != A0 && lambda[j] != A0) tmp ^= alpha[modnn(s[i - j] + lambda[j])];
            omega[i] = index[tmp];
        }
        for (int j = count - 1; j >= 0; j--) {
            if (loc[j] < pad) return -1;   // an "error" in the padding of a shortened code: too many errors
            int num1 = 0;
            for (int i = degOmega; i >= 0; i--) if (omega[i] != A0) num1 ^= alpha[modnn(omega[i] + i * root[j])];
            const int num2 = alpha[modnn(root[j] * (FCR - 1) + NN)];
            int den = 0;
            for (int i = std::min(deg, NROOTS - 1) & ~1; i >= 0; i -= 2) if (lambda[i + 1] != A0) den ^= alpha[modnn(lambda[i + 1] + i * root[j])];
            if (num1 != 0 && den != 0) data[loc[j]] ^= alpha[modnn(index[num1] + index[num2] + NN - index[den])];
        }
        for (int i = 0; i < len; i++) cw[i] = dual ? tal[data[pad + i]] : data[pad + i];
        return count;
    }
};

class RsGeneral : public Block {
    RsCodec rs;
    long long ok = 0, fixed = 0, failed = 0, encoded = 0;
public:
    RsGeneral() {
        type = "rs2"; title = "Reed-Solomon (any n, k)"; category = "Frames"; ins = {{"frames", PT::Frames}}; setOuts({{"frames", PT::Frames}});
        addChoice("mode", "Mode", {"decode (correct)", "encode (add parity)"});
        addNum("n", "n (codeword bytes)", 255, 3, 255, 1, "");
        addNum("k", "k (data bytes)", 223, 1, 253, 1, "");
        addText("gf", "Field polynomial", "0x187");
        addNum("fcr", "First root", 112, 0, 254, 1, "");
        addNum("prim", "Root step", 11, 1, 254, 1, "");
        addChoice("dual", "Basis", {"conventional", "dual (CCSDS)"}, 1);
        addNum("depth", "Interleave", 1, 1, 16, 1, "");
        addChoice("bad", "Uncorrectable", {"drop", "pass on"});
        addChoice("out", "Output", {"data only", "whole codeword"});
        showOnly("bad", "mode", {0}); showOnly("out", "mode", {0});
    }
    std::string status() const override {
        if (!rs.err.empty()) return rs.err;
        char b[96];
        if (choice("mode") == 1) std::snprintf(b, sizeof(b), "RS(%d,%d): %lld frames encoded", (int)num("n"), (int)num("k"), encoded);
        else std::snprintf(b, sizeof(b), "RS(%d,%d): %lld clean, %lld corrected, %lld failed", (int)num("n"), (int)num("k"), ok, fixed, failed);
        return b;
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        o.clear(); o.type = PT::Frames;
        if (!in[0]) return;
        o.rate = in[0]->rate; o.newBurst = in[0]->newBurst;
        const int n = (int)num("n"), k = std::min((int)num("k"), n - 2), I = (int)num("depth");
        if (changed(1.0)) rs.configure(n - k, (int)num("fcr"), (int)num("prim"), (int)parsePolys(text("gf"), false).empty() ? 0x187 : (int)parsePolys(text("gf"), false)[0]);
        if (!rs.err.empty()) return;
        const bool dual = choice("dual") == 1;
        for (const auto& f : in[0]->frames) {
            if (choice("mode") == 1) {
                if ((int)f.size() < k * I) continue;
                std::vector<uint8_t> cw((size_t)n * I);
                for (int j = 0; j < I; j++) {
                    std::vector<uint8_t> d(k), p(n - k);
                    for (int i = 0; i < k; i++) d[i] = f[j + I * i];
                    rs.encode(d.data(), k, p.data(), dual);
                    for (int i = 0; i < k; i++) cw[j + I * i] = d[i];
                    for (int i = 0; i < n - k; i++) cw[j + I * (k + i)] = p[i];
                }
                o.frames.push_back(std::move(cw));
                encoded++;
                continue;
            }
            if ((int)f.size() < n * I) continue;
            std::vector<uint8_t> fr(f.begin(), f.begin() + (long)n * I);
            bool good = true;
            int corr = 0;
            for (int j = 0; j < I; j++) {
                std::vector<uint8_t> cw(n);
                for (int i = 0; i < n; i++) cw[i] = fr[j + I * i];
                const int r = rs.decode(cw.data(), n, dual);
                if (r < 0) { good = false; continue; }
                corr += r;
                for (int i = 0; i < n; i++) fr[j + I * i] = cw[i];
            }
            if (!good) failed++; else if (corr) fixed++; else ok++;
            if (!good && choice("bad") == 0) continue;
            if (choice("out") == 0) fr.resize((size_t)k * I);
            o.frames.push_back(std::move(fr));
        }
    }
};

// ---------------------------------------------------------------------
//  BCH (binary): n = 2^m - 1 (or shorter), corrects t errors
// ---------------------------------------------------------------------
class BchCodec {
    int m = 5, N = 31, t = 2;
    std::vector<int> alpha, index;
    std::vector<uint8_t> g;   // generator, g[0] = x^0
public:
    int n = 31, k = 21;       // the (shortened) code
    std::string err;
    bool configure(int mm, int tt, int nShort) {
        err.clear();
        static const int prim[] = {0, 0, 0, 0xB, 0x13, 0x25, 0x43, 0x89, 0x11D, 0x211, 0x409};
        m = std::clamp(mm, 3, 10); t = std::max(1, tt); N = (1 << m) - 1;
        alpha.assign(N + 1, 0); index.assign(N + 1, -1);
        int sr = 1;
        for (int i = 0; i < N; i++) { alpha[i] = sr; index[sr] = i; sr <<= 1; if (sr & (1 << m)) sr ^= prim[m]; }
        // g(x) = lcm of the minimal polynomials of alpha^1 .. alpha^2t
        std::vector<bool> used(N, false);
        g = {1};
        for (int i = 1; i <= 2 * t; i++) {
            if (used[i % N]) continue;
            std::vector<int> coset;
            int c = i % N;
            while (!used[c]) { used[c] = true; coset.push_back(c); c = (c * 2) % N; }
            std::vector<int> mp = {1};   // coefficients in GF(2^m), as field elements
            for (int r : coset) {
                std::vector<int> nx(mp.size() + 1, 0);
                for (size_t j = 0; j < mp.size(); j++) {
                    nx[j + 1] ^= mp[j];
                    if (mp[j]) nx[j] ^= alpha[(index[mp[j]] + r) % N];
                }
                mp = nx;
            }
            std::vector<uint8_t> ng(g.size() + mp.size() - 1, 0);
            for (size_t a = 0; a < g.size(); a++) if (g[a]) for (size_t b = 0; b < mp.size(); b++) ng[a + b] ^= (uint8_t)(mp[b] & 1);
            g = ng;
        }
        const int kFull = N - ((int)g.size() - 1);
        if (kFull <= 0) { err = "t too large for this m"; return false; }
        n = nShort > 0 ? std::min(nShort, N) : N;
        k = kFull - (N - n);
        if (k <= 0) { err = "shortened too much"; return false; }
        return true;
    }
    int parity() const { return (int)g.size() - 1; }
    // k data bits -> n bits (systematic: data first)
    std::vector<uint8_t> encode(const std::vector<uint8_t>& d) const {
        const int P = parity();
        std::vector<uint8_t> r(P, 0);
        for (int i = 0; i < k; i++) {
            const uint8_t fb = (uint8_t)(d[i] ^ r[P - 1]);
            for (int j = P - 1; j > 0; j--) r[j] = (uint8_t)(r[j - 1] ^ (fb & g[j]));
            r[0] = (uint8_t)(fb & g[0]);
        }
        std::vector<uint8_t> c(d.begin(), d.begin() + k);
        for (int j = P - 1; j >= 0; j--) c.push_back(r[j]);
        return c;
    }
    // n bits corrected in place: errors fixed, or -1
    int decode(std::vector<uint8_t>& c) const {
        // bit i of the codeword is the coefficient of x^(n-1-i)
        std::vector<int> S(2 * t + 1, 0);
        bool any = false;
        for (int j = 1; j <= 2 * t; j++) {
            int s = 0;
            for (int i = 0; i < n; i++) if (c[i] & 1) s ^= alpha[((long long)j * (n - 1 - i)) % N];
            S[j] = s; any = any || s;
        }
        if (!any) return 0;
        // Berlekamp-Massey
        auto mul = [&](int a, int b) { return a && b ? alpha[(index[a] + index[b]) % N] : 0; };
        auto inv = [&](int a) { return alpha[(N - index[a]) % N]; };
        std::vector<int> C(2 * t + 2, 0), B(2 * t + 2, 0);
        C[0] = B[0] = 1;
        int L = 0, mshift = 1, bb = 1;
        for (int r = 0; r < 2 * t; r++) {
            int d = S[r + 1];
            for (int i = 1; i <= L; i++) d ^= mul(C[i], S[r + 1 - i]);
            if (d == 0) { mshift++; continue; }
            std::vector<int> T = C;
            const int coef = mul(d, inv(bb));
            for (size_t i = 0; i + mshift < C.size(); i++) C[i + mshift] ^= mul(coef, B[i]);
            if (2 * L <= r) { L = r + 1 - L; B = T; bb = d; mshift = 1; } else mshift++;
        }
        if (L > t) return -1;
        // Chien search over the n positions
        int found = 0;
        for (int i = 0; i < n; i++) {
            const int e = n - 1 - i;              // the power of x at position i
            int v = 0;
            for (int j = 0; j <= L; j++) if (C[j]) v ^= alpha[(index[C[j]] + (long long)j * (N - e % N)) % N];
            if (v == 0) { c[i] ^= 1; found++; }
        }
        return found == L ? found : -1;
    }
};

class BchBlock : public Block {
    BchCodec bch;
    std::vector<uint8_t> acc;
    long long ok = 0, fixed = 0, failed = 0;
public:
    BchBlock() {
        type = "bch"; title = "BCH code (binary)"; category = "Bits"; ins = {{"bits", PT::Sym}}; setOuts({{"bits", PT::Sym}});
        addChoice("mode", "Mode", {"decode (correct)", "encode"});
        addNum("m", "m (n = 2^m - 1)", 5, 3, 10, 1, "");
        addNum("t", "t (errors corrected)", 2, 1, 60, 1, "");
        addNum("n", "n (shortened; 0: full)", 0, 0, 1023, 1, "");
        addChoice("out", "Output", {"data bits", "whole codeword"});
        showOnly("out", "mode", {0});
    }
    void reset() override { acc.clear(); }
    std::string status() const override {
        if (!bch.err.empty()) return bch.err;
        char b[100];
        std::snprintf(b, sizeof(b), "BCH(%d,%d): %lld clean, %lld corrected, %lld failed", bch.n, bch.k, ok, fixed, failed);
        return b;
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        passOn(in[0], o, PT::Sym, 0);
        if (!in[0]) return;
        if (changed(1.0)) { bch.configure((int)num("m"), (int)num("t"), (int)num("n")); acc.clear(); }
        if (!bch.err.empty()) return;
        const bool enc = choice("mode") == 1;
        const size_t inLen = enc ? (size_t)bch.k : (size_t)bch.n;
        o.rate = in[0]->rate * (enc ? (double)bch.n / bch.k : (choice("out") == 0 ? (double)bch.k / bch.n : 1.0));
        for (uint8_t b : in[0]->sym) {
            if (b == FRAME) { acc.clear(); o.sym.push_back(FRAME); continue; }   // a frame starts: words line up with it
            acc.push_back(b & 1);
            if (acc.size() < inLen) continue;
            if (enc) { for (uint8_t x : bch.encode(acc)) o.sym.push_back(x); }
            else {
                std::vector<uint8_t> c = acc;
                const int r = bch.decode(c);
                if (r < 0) failed++; else if (r) fixed++; else ok++;
                const size_t keep = choice("out") == 0 ? (size_t)bch.k : (size_t)bch.n;
                for (size_t i = 0; i < keep; i++) o.sym.push_back(c[i]);
            }
            acc.clear();
        }
    }
};

// ---------------------------------------------------------------------
//  Golay (23,12) / extended (24,12): 3 errors in a word corrected
// ---------------------------------------------------------------------
struct Golay {
    static constexpr uint32_t G = 0xC75;   // x^11 + x^10 + x^6 + x^5 + x^4 + x^2 + 1
    std::vector<uint32_t> table;            // syndrome -> error pattern (23 bits)
    static uint32_t rem(uint32_t v) {       // v (23 bits) mod g
        for (int i = 22; i >= 11; i--) if (v & (1u << i)) v ^= G << (i - 11);
        return v & 0x7FF;
    }
    Golay() {
        table.assign(2048, 0xFFFFFFFF);
        table[0] = 0;
        for (int a = 0; a < 23; a++) {
            table[rem(1u << a)] = 1u << a;
            for (int b = a + 1; b < 23; b++) {
                table[rem((1u << a) | (1u << b))] = (1u << a) | (1u << b);
                for (int c = b + 1; c < 23; c++) table[rem((1u << a) | (1u << b) | (1u << c))] = (1u << a) | (1u << b) | (1u << c);
            }
        }
    }
    static uint32_t encode23(uint32_t d12) { const uint32_t v = (d12 & 0xFFF) << 11; return v | rem(v); }
    // corrected codeword, errors in `n` (-1: not correctable)
    uint32_t decode23(uint32_t c, int& n) const {
        const uint32_t e = table[rem(c & 0x7FFFFF)];
        if (e == 0xFFFFFFFF) { n = -1; return c; }
        n = __builtin_popcount(e);
        return (c ^ e) & 0x7FFFFF;
    }
    static const Golay& get() { static Golay g; return g; }
};

class GolayBlock : public Block {
    std::vector<uint8_t> acc;
    long long ok = 0, fixed = 0, failed = 0;
public:
    GolayBlock() {
        type = "golay"; title = "Golay (23,12) / (24,12)"; category = "Bits"; ins = {{"bits", PT::Sym}}; setOuts({{"bits", PT::Sym}});
        addChoice("mode", "Mode", {"decode (correct)", "encode"});
        addChoice("len", "Code", {"(24,12) extended", "(23,12)"});
    }
    void reset() override { acc.clear(); }
    std::string status() const override { char b[96]; std::snprintf(b, sizeof(b), "%lld clean, %lld corrected, %lld failed", ok, fixed, failed); return b; }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0];
        passOn(in[0], o, PT::Sym, 0);
        if (!in[0]) return;
        const bool enc = choice("mode") == 1, ext = choice("len") == 0;
        const int N = ext ? 24 : 23;
        o.rate = in[0]->rate * (enc ? N / 12.0 : 12.0 / N);
        const size_t want = enc ? 12 : (size_t)N;
        for (uint8_t b : in[0]->sym) {
            if (b == FRAME) { acc.clear(); o.sym.push_back(FRAME); continue; }
            acc.push_back(b & 1);
            if (acc.size() < want) continue;
            uint32_t v = 0;
            for (size_t i = 0; i < 23 && i < acc.size(); i++) v = (v << 1) | acc[i];
            if (enc) {
                const uint32_t c = Golay::encode23(v >> 11 == 0 ? v : v);   // v: the 12 data bits
                for (int i = 22; i >= 0; i--) o.sym.push_back((uint8_t)((c >> i) & 1));
                if (ext) o.sym.push_back((uint8_t)(__builtin_popcount(c) & 1));
            } else {
                int n = 0;
                const uint32_t c = Golay::get().decode23(v, n);
                if (ext && n == 3 && ((__builtin_popcount(c) + acc[23]) & 1)) n = -1;   // the parity bit says: 4 errors
                if (n < 0) failed++; else if (n) fixed++; else ok++;
                for (int i = 22; i >= 11; i--) o.sym.push_back((uint8_t)((c >> i) & 1));
            }
            acc.clear();
        }
    }
};

// ---------------------------------------------------------------------
//  Block interleaver: written by rows, read by columns (or back)
// ---------------------------------------------------------------------
class InterleaveBlock : public Block {
    std::vector<uint8_t> acc;
public:
    InterleaveBlock() {
        type = "interleave"; title = "Interleaver / deinterleaver"; category = "Bits";
        ins = {{"bits", PT::Sym}, {"frames", PT::Frames}}; setOuts({{"bits", PT::Sym}, {"frames", PT::Frames}});
        addChoice("mode", "Mode", {"deinterleave", "interleave"});
        addNum("rows", "Rows", 8, 1, 4096, 1, "");
        addNum("cols", "Columns", 8, 1, 4096, 1, "");
    }
    void reset() override { acc.clear(); }
    template <typename V> V perm(const V& x, int R, int C, bool inter) const {
        V y(x.size());
        for (int r = 0; r < R; r++) for (int c = 0; c < C; c++) {
            const size_t rowMajor = (size_t)r * C + c, colMajor = (size_t)c * R + r;
            if (inter) y[colMajor] = x[rowMajor]; else y[rowMajor] = x[colMajor];
        }
        return y;
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& ob = out[0]; Stream& of = out[1];
        passOn(in[0], ob, PT::Sym, in[0] ? in[0]->rate : 0);
        of.clear(); of.type = PT::Frames;
        const int R = (int)num("rows"), C = (int)num("cols");
        const bool inter = choice("mode") == 1;
        const size_t N = (size_t)R * C;
        if (in[0]) {
            ob.levels = in[0]->levels;
            for (uint8_t b : in[0]->sym) {
                if (b == FRAME) { acc.clear(); ob.sym.push_back(FRAME); continue; }
                acc.push_back(b);
                if (acc.size() == N) { for (uint8_t x : perm(acc, R, C, inter)) ob.sym.push_back(x); acc.clear(); }
            }
        }
        if (in[1]) {
            of.rate = in[1]->rate; of.newBurst = in[1]->newBurst;
            for (const auto& f : in[1]->frames) {
                if (f.size() < N) { of.frames.push_back(f); continue; }   // too short: as it is
                std::vector<uint8_t> head(f.begin(), f.begin() + (long)N), y = perm(head, R, C, inter);
                y.insert(y.end(), f.begin() + (long)N, f.end());
                of.frames.push_back(std::move(y));
            }
        }
    }
};

// ---------------------------------------------------------------------
//  Lab tools: bit errors on purpose; the bit error rate
// ---------------------------------------------------------------------
class BitErrors : public Block {
    std::mt19937 rng {12345};
    long long flipped = 0, total = 0;
public:
    BitErrors() {
        type = "biterr"; title = "Bit errors (on purpose)"; category = "Bits";
        ins = {{"bits", PT::Sym}, {"frames", PT::Frames}}; setOuts({{"bits", PT::Sym}, {"frames", PT::Frames}});
        addNum("p", "Error probability", 0.01, 0, 0.5, 0.001, "", 4);
        addNum("seed", "Random seed", 12345, 0, 1e9, 1, "");
    }
    void reset() override { rng.seed((uint32_t)num("seed")); }
    std::string status() const override { char b[80]; std::snprintf(b, sizeof(b), "%lld of %lld bits flipped", flipped, total); return b; }
    void process(const std::vector<const Stream*>& in) override {
        if (changed(1.0)) rng.seed((uint32_t)num("seed"));
        Stream& ob = out[0]; Stream& of = out[1];
        passOn(in[0], ob, PT::Sym, in[0] ? in[0]->rate : 0);
        of.clear(); of.type = PT::Frames;
        std::uniform_real_distribution<double> u(0.0, 1.0);
        const double p = num("p");
        if (in[0]) for (uint8_t b : in[0]->sym) {
            if (b == FRAME) { ob.sym.push_back(b); continue; }
            total++;
            if (u(rng) < p) { ob.sym.push_back((uint8_t)(b ^ 1)); flipped++; } else ob.sym.push_back(b);
        }
        if (in[1]) {
            of.rate = in[1]->rate; of.newBurst = in[1]->newBurst;
            for (auto f : in[1]->frames) {
                for (auto& by : f) for (int k = 0; k < 8; k++) { total++; if (u(rng) < p) { by ^= (uint8_t)(1 << k); flipped++; } }
                of.frames.push_back(std::move(f));
            }
        }
    }
};

// Compares received bits with the sent ones (it finds the delay between them itself); a report
// line every `every` seconds goes out as a frame (Text display, tests)
class BerMeter : public Block {
    std::deque<uint8_t> ref, got;
    long long errs = 0, bits = 0, refPos = 0, gotPos = 0;
    long long delay = -1;
    double t = 0.0;
    void align() {
        const long long maxD = (long long)num("maxd");
        const size_t W = 512;
        if (got.size() < W || ref.size() < W + (size_t)maxD) return;
        long long best = -1, bestE = (long long)W;
        for (long long d = 0; d <= maxD; d++) {   // got[i] = ref[i + d]
            long long e = 0;
            for (size_t i = 0; i < W && e < bestE; i++) e += got[i] != ref[i + (size_t)d];
            if (e < bestE) { bestE = e; best = d; }
        }
        if (bestE * 4 > (long long)W) { got.pop_front(); return; }   // no match yet: later samples
        delay = best;
        for (long long i = 0; i < delay; i++) ref.pop_front();
    }
public:
    BerMeter() {
        type = "ber"; title = "Bit error rate (compare)"; category = "Bits";
        ins = {{"sent", PT::Sym}, {"received", PT::Sym}}; setOuts({{"report", PT::Frames}});
        addNum("maxd", "Delay up to", 2000, 0, 100000, 100, "bits");
        addNum("every", "Report every", 1.0, 0.1, 3600, 0.5, "s", 1);
        addNum("skip", "Ignore the first", 0, 0, 1e7, 1000, "bits");   // loops settling (equalizer, clock) not counted
    }
    long long skipped = 0;
    void reset() override { ref.clear(); got.clear(); errs = bits = 0; delay = -1; skipped = 0; }
    std::string status() const override {
        char b[120];
        if (delay < 0) return "finding the delay ...";
        std::snprintf(b, sizeof(b), "BER %.3e  (%lld errors in %lld bits, delay %lld)", bits ? (double)errs / bits : 0.0, errs, bits, delay);
        return b;
    }
    void process(const std::vector<const Stream*>& in) override {
        Stream& o = out[0]; o.clear(); o.type = PT::Frames;
        if (in[0]) for (uint8_t b : in[0]->sym) if (b != FRAME) ref.push_back(b & 1);
        if (in[1]) for (uint8_t b : in[1]->sym) if (b != FRAME) got.push_back(b & 1);
        if (delay < 0) align();
        if (delay >= 0) while (!ref.empty() && !got.empty()) {
            if (skipped < (long long)num("skip")) skipped++;
            else { errs += ref.front() != got.front(); bits++; }
            ref.pop_front(); got.pop_front();
        }
        while (ref.size() > 4000000) ref.pop_front();
        while (got.size() > 4000000) got.pop_front();
        t += tick;
        if (t >= num("every")) {
            t = 0.0;
            const std::string s = status();
            o.frames.emplace_back(s.begin(), s.end());
            o.newBurst = true;
        }
    }
};
