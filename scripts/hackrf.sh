#!/bin/bash
# =====================================================================
#  libhackrf (HackRF One / Pro) - build the vendored sources once
#
#  Usage (from the repository root, inside a build script):
#      . scripts/hackrf.sh
#  Afterwards, if the library is ready:
#      HACKRF_FLAGS="-DENABLE_HACKRF ..."      (pass to g++ when compiling)
#      HACKRF_LIB=".../libhackrf.a -lusb-1.0"  (pass to g++ when linking)
#  Without the libusb-1.0 headers, or on a compile error, both are empty:
#  OrbitSDR is then built without the HackRF source.
#
#  Environment:
#      ORBITSDR_NO_HACKRF=1   leave it out on purpose
#      ORBITSDR_CACHE         cache folder (default: <repo>/.cache)
#      CC                     C compiler (default: gcc, or cc if gcc is missing)
#      LIBUSB_CFLAGS / LIBUSB_LIBS   where libusb-1.0 is, if it isn't found
# =====================================================================

HACKRF_FLAGS=""
HACKRF_LIB=""

_hackrf_main() {
    if [ -n "${ORBITSDR_NO_HACKRF:-}" ]; then echo "[hackrf] left out (ORBITSDR_NO_HACKRF)"; return 1; fi
    local repo cache cc triple src bdir usb_c usb_l p
    repo="$(pwd)"
    src="$repo/deps/hackrf"
    cache="${ORBITSDR_CACHE:-$repo/.cache}"
    cc="${CC:-}"
    if [ -z "$cc" ]; then
        if command -v gcc >/dev/null 2>&1; then cc=gcc; else cc=cc; fi
    fi
    if [ ! -f "$src/hackrf.c" ]; then
        echo "[hackrf] WARNING: deps/hackrf is missing, building without HackRF"
        return 1
    fi

    # libusb-1.0: found the same way as in scripts/mirisdr.sh
    usb_c="${LIBUSB_CFLAGS:-}"; usb_l="${LIBUSB_LIBS:-}"
    if [ -z "$usb_c" ] && [ "$(uname -s)" = Darwin ] && [ -f /opt/homebrew/include/libusb-1.0/libusb.h ]; then
        usb_c="-I/opt/homebrew/include/libusb-1.0"
        [ -n "$usb_l" ] || usb_l="-L/opt/homebrew/lib -lusb-1.0"
    fi
    if [ -z "$usb_c" ]; then
        if command -v pkg-config >/dev/null 2>&1 && pkg-config --exists libusb-1.0 2>/dev/null; then
            usb_c="$(pkg-config --cflags libusb-1.0)"
            [ -n "$usb_l" ] || usb_l="$(pkg-config --libs libusb-1.0)"
        else
            for p in "${MINGW_PREFIX:-}" /opt/homebrew /usr/local /usr; do
                if [ -n "$p" ] && [ -f "$p/include/libusb-1.0/libusb.h" ]; then
                    usb_c="-I$p/include/libusb-1.0"
                    [ -n "$usb_l" ] || usb_l="-L$p/lib -lusb-1.0"
                    break
                fi
            done
        fi
    fi
    [ -n "$usb_l" ] || usb_l="-lusb-1.0"
    if ! printf '#include <libusb.h>\n#include <pthread.h>\nint main(void){return 0;}\n' | $cc $usb_c -x c -fsyntax-only - >/dev/null 2>&1; then
        echo "[hackrf] WARNING: libusb-1.0 or pthread headers not found, building without HackRF"
        return 1
    fi

    triple="$($cc -dumpmachine 2>/dev/null || echo unknown)"
    bdir="$cache/hackrf-build-$triple"
    mkdir -p "$bdir" || return 1
    local cflags=(-O2 -pipe -std=gnu11 -w "-DLIBRARY_VERSION=\"0.9.2\"" "-DLIBRARY_RELEASE=\"2026.01.3\"" "-I$src")
    case "$triple" in *linux*) cflags+=(-fPIC) ;; esac

    # rebuild when a source file or the compiler / flags change
    local stamp
    stamp="$cc|${cflags[*]}|$usb_c|${MACOSX_DEPLOYMENT_TARGET:-}|$(cat "$src/hackrf.c" "$src/hackrf.h" | cksum)"
    if [ ! -f "$bdir/libhackrf.a" ] || [ "$(cat "$bdir/stamp" 2>/dev/null)" != "$stamp" ]; then
        echo "[hackrf] compiling libhackrf ..."
        rm -f "$bdir/libhackrf.a" "$bdir/hackrf.o"
        $cc "${cflags[@]}" $usb_c -c "$src/hackrf.c" -o "$bdir/hackrf.o" || {
            echo "[hackrf] WARNING: compiling failed, building without HackRF"
            return 1
        }
        (cd "$bdir" && ar rcs libhackrf.a hackrf.o) || return 1
        echo "$stamp" > "$bdir/stamp"
    fi
    HACKRF_LIB="$bdir/libhackrf.a $usb_l -lpthread"
    HACKRF_FLAGS="-DENABLE_HACKRF -I$src"
    # newer libhackrf can read the die temperature: a thermal auto-stop then protects the hardware
    if grep -q "hackrf_read_temperature" "$src/hackrf.h" 2>/dev/null; then
        HACKRF_FLAGS="$HACKRF_FLAGS -DHAVE_HACKRF_TEMPERATURE"
    fi
    return 0
}

if _hackrf_main; then
    echo "[hackrf] ready: $HACKRF_LIB"
else
    HACKRF_FLAGS=""
    HACKRF_LIB=""
fi
unset -f _hackrf_main
