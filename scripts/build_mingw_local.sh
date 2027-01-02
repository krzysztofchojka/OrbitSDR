#!/bin/bash

# Always work from the repository root (this script lives in scripts/)
cd "$(dirname "$0")/.." || exit 1

echo "------------------------------------------"
echo "Local OrbitSDR Compilation (MinGW64 / MSYS2 UCRT64)"
echo "------------------------------------------"

# 1. Install required tools and libraries in MSYS2
echo "Checking and installing system packages..."
pacman -S --needed --noconfirm \
    mingw-w64-ucrt-x86_64-gcc \
    mingw-w64-ucrt-x86_64-binutils \
    mingw-w64-ucrt-x86_64-rtl-sdr \
    mingw-w64-ucrt-x86_64-libusb \
    mingw-w64-ucrt-x86_64-make \
    unzip \
    curl \
    wget \
    coreutils

# 2. Download and prepare SFML 3.0 for MinGW
if [ ! -d "sfml" ]; then
    echo "------------------------------------------"
    echo "Downloading SFML 3.0.0 (MinGW)..."
    curl -L -s -o sfml.zip https://github.com/SFML/SFML/releases/download/3.0.0/SFML-3.0.0-windows-gcc-14.2.0-mingw-64-bit.zip
    unzip -q sfml.zip
    mv SFML-3.0.0 sfml
    rm sfml.zip
fi

# --- Define and create the build directory ---
BUILD_DIR="build"
mkdir -p "$BUILD_DIR"

# 3. Path configuration
SRC_DIR="src"
OUT_FILE="$BUILD_DIR/orbitsdr.exe"
SFML_PATH="$(pwd)/sfml"
SDR_INC="$(pwd)/deps/sdrplay/include"
SDR_LIB="$(pwd)/deps/sdrplay/lib/windows"

# The SDRplay API is loaded at run time (installed API first, the bundled
# sdrplay_api.dll as a fallback), so there is nothing to link against.

# 3b. rtl_433 (ISM decoder): downloaded and compiled once into .cache/
. scripts/rtl433.sh
# --- ft8_lib (FT8 / FT4 decoder): vendored in deps/ft8_lib, compiled once into .cache/ ---
. scripts/ft8lib.sh
# --- DSDcc + mbelib (digital voice: DMR, dPMR, D-STAR, YSF, NXDN): vendored in deps/, compiled once into .cache/ ---
. scripts/dsdcc.sh
# --- TETRA metadata decoder (tetra-kit port): vendored in deps/tetra-kit, compiled once into .cache/ ---
. scripts/tetra.sh
# --- TETRA speech codec (ETSI EN 300 395-2): downloaded from etsi.org, checked and built once into .cache/ (not in the repo) ---
. scripts/tetracodec.sh
# --- libmirisdr-6 (SDRplay RSPs and clones without the SDRplay API): vendored in deps/libmirisdr-6, compiled once into .cache/ ---
. scripts/mirisdr.sh
# --- libhackrf (HackRF One / Pro): vendored in deps/hackrf, compiled once into .cache/ ---
. scripts/hackrf.sh

# 4. Compilation
echo "------------------------------------------"
echo "Compiling OrbitSDR into /$BUILD_DIR folder..."
echo "------------------------------------------"
# Icon + version information (an exe without them looks anonymous to antivirus heuristics)
windres -I assets assets/resource.rc -O coff -o "$BUILD_DIR/resource.res" || exit 1

g++ -std=c++17 -O3 -fno-math-errno -fno-trapping-math \
    -DENABLE_SDRPLAY \
    -D_USE_MATH_DEFINES \
    $RTL433_FLAGS \
    $FT8LIB_FLAGS \
    $DSDCC_FLAGS \
    $TETRA_FLAGS \
    $TETRACODEC_FLAGS \
    $MIRISDR_FLAGS \
    $HACKRF_FLAGS \
    -I"$SFML_PATH/include" \
    -I"$SDR_INC" \
    "$SRC_DIR/main.cpp" \
    "$BUILD_DIR/resource.res" \
    $RTL433_LIB \
    $FT8LIB_LIB \
    $DSDCC_LIB \
    $TETRA_LIB \
    $TETRACODEC_LIB \
    $MIRISDR_LIB \
    $HACKRF_LIB \
    -o "$OUT_FILE" \
    -L"$SFML_PATH/lib" \
    -lcomdlg32 -lole32 -lws2_32 -lwininet \
    -lsfml-graphics -lsfml-window -lsfml-system -lsfml-audio \
    -lrtlsdr \
    -lcomdlg32 -lole32 -lgdi32 -luser32

if [ $? -ne 0 ]; then
    echo "------------------------------------------"
    echo "COMPILATION ERROR"
    exit 1
fi

# 5. Copy DLL libraries to the build directory
echo "------------------------------------------"
echo "Copying DLL files to /$BUILD_DIR folder..."
echo "------------------------------------------"

cp "$SFML_PATH/bin/"*.dll "$BUILD_DIR/"

if [ -f "$SDR_LIB/sdrplay_api.dll" ]; then
    cp "$SDR_LIB/sdrplay_api.dll" "$BUILD_DIR/"
else
    echo "ERROR: sdrplay_api.dll not found in $SDR_LIB"
    exit 1
fi

# Safely copy ALL required system DLLs (including libwinpthread-1.dll)
echo "Searching for MinGW system DLL files..."
for dll in $(ldd "$OUT_FILE" | grep "/ucrt64" | awk '{print $3}'); do
    echo "Copying to build: $(basename "$dll")"
    cp "$dll" "$BUILD_DIR/"
done

# Satellite map configuration (proxy / map URL), read next to the exe
echo "Copying orbitsdr.ini to build folder..."
cp assets/orbitsdr.ini "$BUILD_DIR/" 2>/dev/null || echo "WARNING: orbitsdr.ini not found!"

echo "Copying bandplan.json to build folder..."
cp assets/bandplan.json "$BUILD_DIR/" 2>/dev/null || echo "WARNING: bandplan.json not found!"

# 6. OVERRIDE: Download latest RTL-SDR drivers for V4 support
echo "------------------------------------------"
echo "Attempting to download latest RTL-SDR V4 drivers from Osmocom..."
RTL_ZIP_URL="https://ftp.osmocom.org/binaries/windows/rtl-sdr/rtl-sdr-64bit-20260614.zip"
RTL_ZIP_DIR="rtl-sdr-64bit-20260614"

if curl -sSL -f -o rtlsdr_v4.zip "$RTL_ZIP_URL" || wget -q -O rtlsdr_v4.zip "$RTL_ZIP_URL"; then
    echo "Download successful. Injecting ONLY librtlsdr.dll into $BUILD_DIR..."
    unzip -q -o rtlsdr_v4.zip
    
    # Replace ONLY this one library
    cp "$RTL_ZIP_DIR/librtlsdr.dll" "$BUILD_DIR/"
    
    # Cleanup
    rm -rf "$RTL_ZIP_DIR" rtlsdr_v4.zip
    echo "librtlsdr.dll (V4 support) successfully applied."
else
    echo "WARNING: Could not download RTL-SDR V4 drivers. Falling back to older system DLL."
    rm -f rtlsdr_v4.zip
fi

echo "------------------------------------------"
if [ "$FT8LIB_OK" = "1" ]; then echo "FT8 / FT4: included (ft8_lib)"; else echo "FT8 / FT4: NOT included (see the [ft8_lib] messages above); WSPR still works"; fi
if [ "$DSDCC_OK" = "1" ]; then
    if [ "$DSDCC_VOCODER" = "1" ]; then echo "Digital voice (DMR, dPMR, D-STAR, YSF, NXDN): included, with speech"
    else echo "Digital voice: included WITHOUT the voice codec (info only)"; fi
else echo "Digital voice: NOT included (see the [dsdcc] messages above)"; fi
if [ "$RTL433_OK" = "1" ]; then echo "ISM (rtl_433): included"; else echo "ISM (rtl_433): NOT included (see the [rtl_433] messages above)"; fi
echo "------------------------------------------"
echo "DONE! The complete application is located in the folder: /$BUILD_DIR"
echo "------------------------------------------"