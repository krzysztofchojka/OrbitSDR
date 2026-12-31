#pragma once
// =====================================================================
//  What the receiver (HackRfSource.h) and the transmitter (HackRfTx.h)
//  both do with a HackRF they have opened: a fix for a fault of older
//  firmware, and the temperature.
// =====================================================================

#ifdef ENABLE_HACKRF
#include <hackrf.h>
#include <cstdint>
#ifdef HAVE_HACKRF_TEMPERATURE
extern "C" int hackrf_read_temperature(hackrf_device* device, int8_t* temp);
#endif

struct HackRfBoard {
    static constexpr int NO_TEMP = -1000;
    uint8_t board = BOARD_ID_UNDETECTED;
    uint16_t api = 0;

    // Before the first frequency is set.
    // A HackRF Pro with firmware before 2026.01.3 (USB API 1.10): the synthesiser of its mixer
    // (RFFC5072) often doesn't lock when it is switched on after some 10 s of rest. The radio
    // takes or gives samples without an error, but nothing is transmitted or received. 2026.01.3
    // has other settings for it (rffc5071.c: the vendor's defaults, the reference oscillator on
    // standby, the longest VCO warm-up). The same ones from here, until the radio loses power.
    // Measured 2026-12-30 at 434.5 MHz after 13 s of rest: 6 of 9 transmissions without a signal
    // before, 0 of 22 with them.
    void prepare(hackrf_device* dev) const {
        if (board != BOARD_ID_PRALINE || api >= 0x0110) return;
        const struct { uint8_t reg; uint16_t mask, value; } set[] = {
            {0, 0xfff8, 0xfff8}, {3, 0x0008, 0x0008}, {4, 0xffff, 0xb0bf}, {5, 0xffff, 0xb0bf},
            {8, 0xffff, 0xfc06}, {9, 0x07c0, 0x07c0}, {18, 0xffff, 0x3a80},
        };
        for (const auto& s : set) {
            uint16_t v = 0;
            if (hackrf_rffc5071_read(dev, s.reg, &v) != HACKRF_SUCCESS) return;
            const uint16_t w = (uint16_t)((v & ~s.mask) | s.value);
            if (w != v) hackrf_rffc5071_write(dev, s.reg, w);
        }
    }

    // The transceiver chip in C, NO_TEMP: not known. Takes a few ms
    int temperature(hackrf_device* dev) const {
#ifdef HAVE_HACKRF_TEMPERATURE
        if (api >= 0x0113) {
            int8_t t = 0;
            return hackrf_read_temperature(dev, &t) == HACKRF_SUCCESS ? t : NO_TEMP;
        }
#endif
        // Older firmware of the Pro has no call for it, but reads the converter: the same steps as in
        // the new one (max283x_temperature(): the MAX2831's RSSI pin gives the temperature)
        if (board != BOARD_ID_PRALINE || api < 0x0109) return NO_TEMP;
        uint16_t r = 0, adc = 0;
        if (hackrf_max2831_read(dev, 8, &r) != HACKRF_SUCCESS) return NO_TEMP;
        if (hackrf_max2831_write(dev, 8, (uint16_t)((r & ~0x0300) | 0x0100)) != HACKRF_SUCCESS) return NO_TEMP;
        // (the USB takes longer than the pin needs to settle; the first value is thrown away)
        hackrf_read_adc(dev, 1, &adc);
        const bool ok = hackrf_read_adc(dev, 1, &adc) == HACKRF_SUCCESS;
        hackrf_max2831_write(dev, 8, r);
        if (!ok || adc < 100 || adc > 600) return NO_TEMP;
        return (adc * 2991 - 702910) / 10000;
    }
};
#endif
