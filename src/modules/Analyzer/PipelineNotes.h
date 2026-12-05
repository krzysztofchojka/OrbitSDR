#pragma once
// =====================================================================
//  Comment: a note on the canvas. No ports, it does nothing to the
//  signal; it says how a chain (an example, a preset) is used: what to
//  tune, which block to press, how to connect its output to VLC ...
//
//  The text is shown wrapped, with a little formatting:
//    "# Title"        a heading
//    "- item"         a bullet ("* item" too)
//    "    code"       a line indented by 4 spaces, or "$ command": a command
//  (included by Pipeline.h inside namespace pl)
// =====================================================================

class CommentBlock : public Block {
    struct Line { std::string s; int kind; };   // 0 text, 1 heading, 2 bullet, 3 code
    mutable float lastH = 0.0f;                 // the height of the text when it was last drawn
    mutable float lastW = 0.0f;
    static constexpr unsigned SIZE = 11, HEAD_SIZE = 13;
    static constexpr float LINE = 15.0f, HEAD_LINE = 19.0f;

    static std::vector<Line> parse(const std::string& t) {
        std::vector<Line> out;
        size_t a = 0;
        while (a <= t.size()) {
            size_t b = t.find('\n', a);
            if (b == std::string::npos) b = t.size();
            std::string s = t.substr(a, b - a);
            if (!s.empty() && s.back() == '\r') s.pop_back();
            int kind = 0;
            if (s.rfind("# ", 0) == 0 || s.rfind("## ", 0) == 0) { s = s.substr(s.find(' ') + 1); kind = 1; }
            else if (s.rfind("- ", 0) == 0 || s.rfind("* ", 0) == 0) { s = s.substr(2); kind = 2; }
            else if (s.rfind("    ", 0) == 0) { s = s.substr(4); kind = 3; }
            else if (s.rfind("$ ", 0) == 0) kind = 3;
            out.push_back({s, kind});
            a = b + 1;
        }
        while (!out.empty() && out.back().s.empty() && out.back().kind == 0) out.pop_back();
        return out;
    }
    // the pieces of `s` that fit in maxW (at word boundaries; a too long word is cut)
    static std::vector<std::string> wrap(const Draw& d, const std::string& s, unsigned size, float maxW) {
        std::vector<std::string> rows;
        if (s.empty()) { rows.push_back(""); return rows; }
        std::string cur;
        size_t i = 0;
        while (i < s.size()) {
            size_t j = s.find(' ', i);
            if (j == std::string::npos) j = s.size();
            const std::string word = s.substr(i, j - i);
            const std::string tryS = cur.empty() ? word : cur + " " + word;
            if (d.width(tryS, size) <= maxW) cur = tryS;
            else if (cur.empty()) {
                // one word wider than the box: as much as fits (whole UTF-8 characters)
                std::string part;
                for (size_t k = 0; k < word.size();) {
                    size_t n = 1;
                    const unsigned char c = (unsigned char)word[k];
                    if (c >= 0xF0) n = 4; else if (c >= 0xE0) n = 3; else if (c >= 0xC0) n = 2;
                    const std::string next = part + word.substr(k, n);
                    if (!part.empty() && d.width(next, size) > maxW) { rows.push_back(part); part.clear(); continue; }
                    part = next; k += n;
                }
                cur = part;
            } else { rows.push_back(cur); cur = word; }
            i = j + 1;
        }
        rows.push_back(cur);
        return rows;
    }

public:
    CommentBlock() {
        type = "comment"; title = "Comment (notes)"; category = "Notes";
        addText("text", "Text (Shift+Enter: new line)",
                "# How to use this chain\n- what to tune, which block to press\n- where the output goes").multiline = true;
        addNum("w", "Width", 320, 160, 900, 10, "px");
    }
    void process(const std::vector<const Stream*>&) override {}
    sf::Vector2f viewSize() const override {
        const float w = (float)num("w");
        // before the first drawing: about 6 px a character
        float h = lastH;
        if (h <= 0.0f || std::fabs(lastW - w) > 0.5f) {
            h = 0.0f;
            for (const auto& l : parse(text("text"))) {
                const float cpl = std::max(10.0f, (w - 24.0f) / 6.0f);
                h += (l.kind == 1 ? HEAD_LINE : LINE) * std::max(1.0f, std::ceil(l.s.size() / cpl));
            }
        }
        return {w, std::max(LINE, h) + 6.0f};
    }
    void drawView(const Draw& d, const sf::FloatRect& r) override {
        d.rect(r, sf::Color(52, 48, 30), sf::Color(110, 100, 60));
        const float x0 = r.position.x + 6, maxW = r.size.x - 12;
        float y = r.position.y + 3;
        for (const auto& l : parse(text("text"))) {
            const unsigned size = l.kind == 1 ? HEAD_SIZE : SIZE;
            const float indent = l.kind == 2 ? 12.0f : l.kind == 3 ? 8.0f : 0.0f;
            const sf::Color c = l.kind == 1 ? sf::Color(255, 200, 110) : l.kind == 3 ? sf::Color(150, 225, 150) : sf::Color(235, 230, 210);
            const auto rows = wrap(d, l.s, size, maxW - indent);
            for (size_t i = 0; i < rows.size(); i++) {
                if (l.kind == 3) d.rect(sf::FloatRect({x0 + indent - 4, y}, {maxW - indent + 4, LINE}), sf::Color(34, 38, 30));
                if (l.kind == 2 && i == 0) d.text("\xE2\x80\xA2", x0 + 2, y, size, c);   // a bullet
                d.text(rows[i], x0 + indent, y, size, c);
                y += l.kind == 1 ? HEAD_LINE : LINE;
            }
        }
        lastH = y - r.position.y - 3;
        lastW = r.size.x;
    }
};
