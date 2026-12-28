#!/bin/bash
# =====================================================================
#  libmirisdr-6 (open source driver for the SDRplay RSPs, their clones and
#  other MSi2500 / MSi001 receivers) - build the vendored sources once
#
#  Usage (from the repository root, inside a build script):
#      . scripts/mirisdr.sh
#  Afterwards, if the library is ready:
#      MIRISDR_FLAGS="-DENABLE_MIRISDR ..."   (pass to g++ when compiling)
#      MIRISDR_LIB=".../libmirisdr.a -lusb-1.0"  (pass to g++ when linking)
#  Without the libusb-1.0 headers, or on a compile error, both are empty:
#  OrbitSDR is then built without this source.
#
#  Environment:
#      ORBITSDR_NO_MIRISDR=1   leave it out on purpose
#      ORBITSDR_CACHE          cache folder (default: <repo>/.cache)
#      CC                      C compiler (default: gcc, or cc if gcc is missing)
#      LIBUSB_CFLAGS / LIBUSB_LIBS   where libusb-1.0 is, if it isn't found
# =====================================================================

MIRISDR_FLAGS=""
MIRISDR_LIB=""

_mirisdr_main() {
    if [ -n "${ORBITSDR_NO_MIRISDR:-}" ]; then echo "[mirisdr] left out (ORBITSDR_NO_MIRISDR)"; return 1; fi
    local repo cache cc triple src bdir usb_c usb_l p
    repo="$(pwd)"
    src="$repo/deps/libmirisdr-6"
    cache="${ORBITSDR_CACHE:-$repo/.cache}"
    cc="${CC:-}"
    if [ -z "$cc" ]; then
        if command -v gcc >/dev/null 2>&1; then cc=gcc; else cc=cc; fi
    fi
    if [ ! -f "$src/src/libmirisdr.c" ]; then
        echo "[mirisdr] WARNING: deps/libmirisdr-6 is missing, building without LibMiriSDR"
        return 1
    fi

    # libusb-1.0 (librtlsdr needs it too, so it is normally there)
    usb_c="${LIBUSB_CFLAGS:-}"; usb_l="${LIBUSB_LIBS:-}"
    # macOS: Homebrew's, the one librtlsdr uses (a MacPorts pkg-config would give a second copy)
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
    if ! printf '#include <libusb.h>\nint main(void){return 0;}\n' | $cc $usb_c -x c -fsyntax-only - >/dev/null 2>&1; then
        echo "[mirisdr] WARNING: libusb-1.0 headers not found, building without LibMiriSDR"
        return 1
    fi

    triple="$($cc -dumpmachine 2>/dev/null || echo unknown)"
    bdir="$cache/mirisdr-build-$triple"
    mkdir -p "$bdir" || return 1
    local cflags=(-O2 -pipe -std=gnu11 -w -Dmirisdr_STATIC "-I$src/include" "-I$src/src")
    # Linux: the kernel's msi2500 driver may hold the receiver
    case "$triple" in *linux*) cflags+=(-DDETACH_KERNEL_DRIVER=1 -fPIC) ;; esac

    # rebuild when a source file or the compiler / flags change
    local stamp
    stamp="$cc|${cflags[*]}|$usb_c|${MACOSX_DEPLOYMENT_TARGET:-}|$(cat "$src"/src/*.c "$src"/src/*.h "$src"/src/convert/*.c "$src"/include/*.h | cksum)"
    if [ ! -f "$bdir/libmirisdr.a" ] || [ "$(cat "$bdir/stamp" 2>/dev/null)" != "$stamp" ]; then
        echo "[mirisdr] compiling libmirisdr-6 ..."
        rm -f "$bdir/libmirisdr.a" "$bdir/libmirisdr.o"
        # one file: libmirisdr.c includes the others
        $cc "${cflags[@]}" $usb_c -c "$src/src/libmirisdr.c" -o "$bdir/libmirisdr.o" || {
            echo "[mirisdr] WARNING: compiling failed, building without LibMiriSDR"
            return 1
        }
        (cd "$bdir" && ar rcs libmirisdr.a libmirisdr.o) || return 1
        echo "$stamp" > "$bdir/stamp"
    fi
    MIRISDR_LIB="$bdir/libmirisdr.a $usb_l"
    MIRISDR_FLAGS="-DENABLE_MIRISDR -Dmirisdr_STATIC -I$src/include $usb_c"
    return 0
}

if _mirisdr_main; then
    echo "[mirisdr] ready: $MIRISDR_LIB"
else
    MIRISDR_FLAGS=""
    MIRISDR_LIB=""
fi
unset -f _mirisdr_main
