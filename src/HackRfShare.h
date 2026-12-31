#pragma once
// =====================================================================
//  One HackRF for receiving and transmitting inside this program.
//
//  A HackRF is half duplex and its USB interface has one owner. A receiver
//  (HackRfSource.h) holds it from open() to close(), also while paused. A
//  transmitter (HackRfTx.h) claims it: every receiver that has the same
//  radio closes it, waits, and opens it again when the claim ends, with
//  its frequency, gains and running state as they were.
//
//  Serial numbers match by their end, "" matches any (as in libhackrf).
//  Lock order: wake() is called with m held and may take the receiver's own
//  mutex; receivers never call in here with theirs held.
// =====================================================================

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

class HackRfShare {
public:
    struct Holder {
        std::string serial;              // "" = the first one found
        bool open = false;               // has the radio now (guarded by HackRfShare::m)
        std::function<void()> wake;      // something changed: look at claimed() again
    };

    static HackRfShare& get() { static HackRfShare s; return s; }

    static bool same(const std::string& a, const std::string& b) {
        const size_t n = std::min(a.size(), b.size());
        return a.compare(a.size() - n, n, b, b.size() - n, n) == 0;
    }

    // ---- receivers ----
    void add(Holder* h) { std::lock_guard<std::mutex> l(m); holders.push_back(h); }
    void remove(Holder* h) {
        { std::lock_guard<std::mutex> l(m); holders.erase(std::remove(holders.begin(), holders.end(), h), holders.end()); }
        cv.notify_all();
    }
    bool claimed(const std::string& serial) { std::lock_guard<std::mutex> l(m); return claimedLocked(serial); }
    // before opening the radio; false: a transmitter has it
    bool acquire(Holder* h) {
        std::lock_guard<std::mutex> l(m);
        if (claimedLocked(h->serial)) return false;
        h->open = true;
        return true;
    }
    void released(Holder* h) {
        { std::lock_guard<std::mutex> l(m); h->open = false; }
        cv.notify_all();
    }

    // ---- transmitters ----
    // The receivers give the radio up; false: one of them didn't in time (the claim stays: call unclaim())
    bool claim(const std::string& serial, int timeoutMs = 3000) {
        std::unique_lock<std::mutex> l(m);
        claims.push_back(serial);
        for (Holder* h : holders) if (same(h->serial, serial) && h->wake) h->wake();
        return cv.wait_for(l, std::chrono::milliseconds(timeoutMs), [&] {
            for (Holder* h : holders) if (h->open && same(h->serial, serial)) return false;
            return true;
        });
    }
    void unclaim(const std::string& serial) {
        std::lock_guard<std::mutex> l(m);
        const auto it = std::find(claims.begin(), claims.end(), serial);
        if (it != claims.end()) claims.erase(it);
        for (Holder* h : holders) if (h->wake) h->wake();
    }
    bool receiving(const std::string& serial) {
        std::lock_guard<std::mutex> l(m);
        for (Holder* h : holders) if (h->open && same(h->serial, serial)) return true;
        return false;
    }
    // ---- the temperature, whoever has the radio (for the status bar) ----
    void temperature(int celsius) { std::lock_guard<std::mutex> l(m); tempC = celsius; tempAt = std::chrono::steady_clock::now(); }
    // the last one read, false: none in the last 30 s
    bool temperatureNow(int& celsius) {
        std::lock_guard<std::mutex> l(m);
        if (tempC <= -200 || std::chrono::steady_clock::now() - tempAt > std::chrono::seconds(30)) return false;
        celsius = tempC;
        return true;
    }

    bool transmitting() { std::lock_guard<std::mutex> l(m); return !claims.empty(); }

private:
    std::mutex m;
    std::condition_variable cv;
    std::vector<Holder*> holders;
    std::vector<std::string> claims;
    int tempC = -1000;
    std::chrono::steady_clock::time_point tempAt;
    bool claimedLocked(const std::string& serial) const {
        for (const auto& c : claims) if (same(c, serial)) return true;
        return false;
    }
};
