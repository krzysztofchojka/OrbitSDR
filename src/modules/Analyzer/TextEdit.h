#pragma once

#include <SFML/Window/Clipboard.hpp>
#include <SFML/Window/Event.hpp>
#include <SFML/Window/Keyboard.hpp>
#include <SFML/System/String.hpp>
#include <string>
#include <vector>
#include <cctype>
#include <algorithm>

// =====================================================================
//  A text being typed (a block's parameter, the chain's name, the
//  palette's search): a caret, a selection and the usual keys.
//
//   arrows (Ctrl: by word), Home / End, Shift + any of them: select;
//   (macOS: Option+arrows by word, Cmd+arrows to the ends, Cmd+letters)
//   Backspace / Delete (Ctrl: a word), Ctrl+A / C / X / V / Z;
//   Enter: done (Shift+Enter: a new line in a multi-line text), Esc: cancel.
//
//  Positions are byte offsets in UTF-8, always on a character's start.
// =====================================================================

namespace pl {

// The shortcut modifier: Cmd on macOS, Ctrl elsewhere (PL_MOD: its name, for the hints)
#ifdef __APPLE__
#define PL_MOD "Cmd"
#else
#define PL_MOD "Ctrl"
#endif
inline bool shortcutKey(const sf::Event::KeyPressed& k) {
#ifdef __APPLE__
    return k.system;
#else
    return k.control;
#endif
}
// The same, held now (for the mouse: wheel zoom)
inline bool shortcutHeld() {
#ifdef __APPLE__
    return sf::Keyboard::isKeyPressed(sf::Keyboard::Key::LSystem) || sf::Keyboard::isKeyPressed(sf::Keyboard::Key::RSystem);
#else
    return sf::Keyboard::isKeyPressed(sf::Keyboard::Key::LControl) || sf::Keyboard::isKeyPressed(sf::Keyboard::Key::RControl);
#endif
}

struct TextEdit {
    std::string s;
    size_t cur = 0, anc = 0;   // the caret and the other end of the selection
    bool multiline = false;
    size_t vis0 = 0;           // the first character shown (the box scrolls with the caret)
    std::vector<std::pair<std::string, size_t>> undo;

    void start(const std::string& t, bool selectAll, bool multi) {
        s = t; multiline = multi;
        cur = s.size(); anc = selectAll ? 0 : cur;
        vis0 = 0; undo.clear();
    }
    bool hasSel() const { return cur != anc; }
    size_t a() const { return std::min(cur, anc); }
    size_t b() const { return std::max(cur, anc); }
    std::string selected() const { return s.substr(a(), b() - a()); }

    size_t prev(size_t i) const {
        if (i == 0) return 0;
        i--;
        while (i > 0 && ((unsigned char)s[i] & 0xC0) == 0x80) i--;
        return i;
    }
    size_t next(size_t i) const {
        if (i >= s.size()) return s.size();
        i++;
        while (i < s.size() && ((unsigned char)s[i] & 0xC0) == 0x80) i++;
        return i;
    }
    static bool wordChar(char c) { const unsigned char u = (unsigned char)c; return std::isalnum(u) || u == '_' || u >= 0x80; }
    size_t prevWord(size_t i) const {
        while (i > 0 && !wordChar(s[prev(i)])) i = prev(i);
        while (i > 0 && wordChar(s[prev(i)])) i = prev(i);
        return i;
    }
    size_t nextWord(size_t i) const {
        while (i < s.size() && !wordChar(s[i])) i = next(i);
        while (i < s.size() && wordChar(s[i])) i = next(i);
        return i;
    }
    size_t lineStart(size_t i) const { while (i > 0 && s[i - 1] != '\n') i--; return i; }
    size_t lineEnd(size_t i) const { while (i < s.size() && s[i] != '\n') i++; return i; }

    void snapshot() {
        undo.push_back({s, cur});
        if (undo.size() > 200) undo.erase(undo.begin());
    }
    void eraseSel() {
        if (!hasSel()) return;
        const size_t x = a();
        s.erase(x, b() - x);
        cur = anc = x;
    }
    void insert(std::string t) {
        t.erase(std::remove(t.begin(), t.end(), '\r'), t.end());
        if (!multiline) for (auto& c : t) if (c == '\n' || c == '\t') c = ' ';
        if (t.empty() && !hasSel()) return;
        snapshot();
        eraseSel();
        s.insert(cur, t);
        cur += t.size();
        anc = cur;
    }

    static std::string clipboard() {
        const sf::String c = sf::Clipboard::getString();
        const auto u = c.toUtf8();
        return std::string(u.begin(), u.end());
    }
    static void setClipboard(const std::string& t) { sf::Clipboard::setString(sf::String::fromUtf8(t.begin(), t.end())); }

    enum Result { None, Apply, Cancel };
    Result key(const sf::Event::KeyPressed& k) {
        using K = sf::Keyboard::Key;
        // ctrl: the shortcuts (A C X V Z); word: moves and erases by word.
        // macOS: Cmd+letters, Option+arrows by word, Cmd+arrows to the line's / text's ends
        const bool sh = k.shift, ctrl = shortcutKey(k);
#ifdef __APPLE__
        const bool word = k.alt, toEnd = k.system;
#else
        const bool word = k.control, toEnd = false;
#endif
        auto moveTo = [&](size_t to) { cur = to; if (!sh) anc = cur; };
        if (toEnd) switch (k.code) {
            case K::Left: moveTo(multiline ? lineStart(cur) : 0); return None;
            case K::Right: moveTo(multiline ? lineEnd(cur) : s.size()); return None;
            case K::Up: moveTo(0); return None;
            case K::Down: moveTo(s.size()); return None;
            case K::Backspace:
                if (hasSel()) { snapshot(); eraseSel(); }
                else { const size_t p = multiline ? lineStart(cur) : 0; if (p < cur) { snapshot(); s.erase(p, cur - p); cur = anc = p; } }
                return None;
            default: break;
        }
        switch (k.code) {
        case K::Escape: return Cancel;
        case K::Enter:
            if (multiline && sh) { insert("\n"); return None; }
            return Apply;
        case K::Left:
            if (!sh && hasSel() && !word) { cur = anc = a(); return None; }
            moveTo(word ? prevWord(cur) : prev(cur)); return None;
        case K::Right:
            if (!sh && hasSel() && !word) { cur = anc = b(); return None; }
            moveTo(word ? nextWord(cur) : next(cur)); return None;
        case K::Home: moveTo(multiline && !ctrl ? lineStart(cur) : 0); return None;
        case K::End: moveTo(multiline && !ctrl ? lineEnd(cur) : s.size()); return None;
        case K::Up:
            if (multiline) {   // the same column on the line above
                const size_t ls = lineStart(cur);
                if (ls == 0) { moveTo(0); return None; }
                const size_t col = cur - ls, ps = lineStart(ls - 1);
                moveTo(std::min(ps + col, ls - 1));
            } else moveTo(0);
            return None;
        case K::Down:
            if (multiline) {
                const size_t le = lineEnd(cur);
                if (le >= s.size()) { moveTo(s.size()); return None; }
                const size_t col = cur - lineStart(cur), ns = le + 1;
                moveTo(std::min(ns + col, lineEnd(ns)));
            } else moveTo(s.size());
            return None;
        case K::Backspace:
            if (hasSel()) { snapshot(); eraseSel(); }
            else if (cur > 0) { snapshot(); const size_t p = word ? prevWord(cur) : prev(cur); s.erase(p, cur - p); cur = anc = p; }
            return None;
        case K::Delete:
            if (hasSel()) { snapshot(); eraseSel(); }
            else if (cur < s.size()) { snapshot(); const size_t n = word ? nextWord(cur) : next(cur); s.erase(cur, n - cur); anc = cur; }
            return None;
        case K::A: if (ctrl) { anc = 0; cur = s.size(); } return None;
        case K::C: if (ctrl && hasSel()) setClipboard(selected()); return None;
        case K::X: if (ctrl && hasSel()) { setClipboard(selected()); snapshot(); eraseSel(); } return None;
        case K::V: if (ctrl) insert(clipboard()); return None;
        case K::Z:
            if (ctrl && !undo.empty()) { s = undo.back().first; cur = anc = std::min(undo.back().second, s.size()); undo.pop_back(); }
            return None;
        default: return None;
        }
    }
    // A typed character (control characters - Backspace, Enter, Ctrl+letters - come as keys)
    void text(char32_t c) {
        if (c < 32 || c == 127) return;
        const sf::String str(c);
        const auto u = str.toUtf8();
        insert(std::string(u.begin(), u.end()));
    }

    // How it is drawn: a new line as a pilcrow, a tab as a space
    static std::string shown(const std::string& t) {
        std::string o;
        for (char c : t) {
            if (c == '\n') o += "\xC2\xB6";
            else if (c == '\t') o += ' ';
            else o += c;
        }
        return o;
    }
};

} // namespace pl
