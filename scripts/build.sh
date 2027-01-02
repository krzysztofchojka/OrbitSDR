#!/bin/bash
# Linux / macOS build: ./scripts/build.sh [--disable-sdrplay] [--no-vocoder] [--disable-digital]
# Runs from the repository root, wherever it is started from.
cd "$(dirname "$0")/.." || exit 1

# --- CONFIG ---
SRC_DIR="src"
OUT_FILE="orbitsdr"
APP_NAME="OrbitSDR"
APP_BUNDLE="$APP_NAME.app"
CXX="g++"

# --- ARGUMENT PARSING ---
# SDRplay support is built in by default: the API is loaded at run time (src/SdrplayLoader.h),
# so the program also starts without it. --disable-sdrplay leaves it out.
SDRPLAY_MODE="yes"

for arg in "$@"; do
  case $arg in
    --enable-sdrplay) SDRPLAY_MODE="yes"; shift ;;
    --disable-sdrplay) SDRPLAY_MODE="no"; shift ;;
    # digital voice (DMR, dPMR, D-STAR, YSF, NXDN) is built in; these leave out the voice codec
    # (frames and info only, no speech) or the whole digital voice support
    --no-vocoder) export ORBITSDR_NO_VOCODER=1; shift ;;
    --disable-digital) export ORBITSDR_NO_DIGITAL=1; shift ;;
  esac
done

# --- OS DETECTION ---
IS_MACOS=false
if [[ "$OSTYPE" == "darwin"* ]]; then
    echo "Detected: macOS"
    IS_MACOS=true
    BASE_INCLUDES=${INCLUDES:-"-I/opt/homebrew/include"}
    BASE_LIBS=${LIBS:-"-L/opt/homebrew/lib -lsfml-graphics -lsfml-window -lsfml-system -lrtlsdr"}
    EXTRAS="-framework CoreAudio -framework AudioToolbox -framework AudioUnit -framework AppKit"   # AppKit: MacWindowFix.h
    SDRPLAY_INC="-I/usr/local/include"
    SDRPLAY_LIB=""   # loaded at run time (see src/SdrplayLoader.h)
else
    echo "Detected: Linux"
    BASE_INCLUDES=${INCLUDES:-""}
    BASE_LIBS=${LIBS:-"-lsfml-graphics -lsfml-window -lsfml-system -ldl -lpthread -lm -lrtlsdr"}
    EXTRAS=""
    SDRPLAY_INC="-I/usr/local/include"
    SDRPLAY_LIB="-ldl"   # the API is loaded at run time with dlopen (see src/SdrplayLoader.h)
fi

# --- COMPILATION ---
echo "------------------------------------------"
SDR_FLAGS=""
FINAL_INCLUDES="$BASE_INCLUDES"
FINAL_LIBS="$BASE_LIBS"

if [[ "$SDRPLAY_MODE" != "yes" ]]; then
    echo ">> SDRPlay support left out (--disable-sdrplay)"
fi
if [[ "$SDRPLAY_MODE" == "yes" ]]; then
    echo ">> Enabling SDRPlay..."
    SDR_FLAGS="-DENABLE_SDRPLAY"
    # the API headers are in the repository (deps/sdrplay/include); an installed API's too
    FINAL_INCLUDES="$FINAL_INCLUDES -I$(pwd)/deps/sdrplay/include $SDRPLAY_INC"
    FINAL_LIBS="$FINAL_LIBS $SDRPLAY_LIB"
fi

FINAL_INCLUDES="$FINAL_INCLUDES $CXXFLAGS"
FINAL_LIBS="$FINAL_LIBS $LDFLAGS"

echo "Compiling binary..."
# Find all .cpp files in src/modules
MODULE_SOURCES=$(find src/modules -name "*.cpp")

echo "Compiling with modules: $MODULE_SOURCES"

# rtl_433 (ISM decoder): downloaded and compiled once into .cache/
. scripts/rtl433.sh
# ft8_lib (FT8 / FT4 decoder): vendored in deps/ft8_lib, compiled once into .cache/
. scripts/ft8lib.sh
# DSDcc + mbevocoder (digital voice: DMR, dPMR, D-STAR, YSF, NXDN): vendored, compiled once into .cache/
. scripts/dsdcc.sh
# TETRA metadata decoder (tetra-kit port): vendored in deps/tetra-kit, compiled once into .cache/
. scripts/tetra.sh
# TETRA speech codec (ETSI EN 300 395-2): downloaded from etsi.org, checked and built once into .cache/ (not in the repo)
. scripts/tetracodec.sh
# libmirisdr-6 (SDRplay RSPs and clones without the SDRplay API): vendored in deps/libmirisdr-6, compiled once into .cache/
. scripts/mirisdr.sh
# libhackrf (HackRF One / Pro): vendored in deps/hackrf, compiled once into .cache/
. scripts/hackrf.sh

# No errno and no floating point traps (nothing here reads them): without this the compiler can't
# work on several samples at once in the loops with a square root or a comparison.
MATH_FLAGS="-fno-math-errno -fno-trapping-math"

$CXX -std=c++17 -O3 $MATH_FLAGS $SDR_FLAGS $RTL433_FLAGS $FT8LIB_FLAGS $DSDCC_FLAGS $TETRA_FLAGS $TETRACODEC_FLAGS $MIRISDR_FLAGS $HACKRF_FLAGS $FINAL_INCLUDES \
    $SRC_DIR/main.cpp $MODULE_SOURCES $RTL433_LIB $FT8LIB_LIB $DSDCC_LIB $TETRA_LIB $TETRACODEC_LIB $MIRISDR_LIB $HACKRF_LIB \
    -o $OUT_FILE $FINAL_LIBS $EXTRAS

if [ $? -ne 0 ]; then
    echo "COMPILATION FAILED."
    exit 1
fi
echo "Binary compiled successfully."

# --- BUNDLING & ICONS ---

if [ "$IS_MACOS" = true ]; then
    echo "------------------------------------------"
    echo "Generating macOS Bundle: $APP_BUNDLE"

    mkdir -p "$APP_BUNDLE/Contents/MacOS"
    mkdir -p "$APP_BUNDLE/Contents/Resources"
    mkdir -p "$APP_BUNDLE/Contents/Frameworks"

    cp "$OUT_FILE" "$APP_BUNDLE/Contents/MacOS/$APP_NAME"
    chmod +x "$APP_BUNDLE/Contents/MacOS/$APP_NAME"

    # --- Generate the .icns icon from icon.png ---
    if [ -f "assets/icon.png" ]; then
        echo "Generating AppIcon.icns from icon.png..."
        
        # Also copy the PNG into Resources so SFML can load it at runtime (for the Dock)
        cp "assets/icon.png" "$APP_BUNDLE/Contents/Resources/"

        # Create a temporary iconset folder
        ICONSET_DIR="OrbitSDR.iconset"
        mkdir -p "$ICONSET_DIR"

        # Generate the sizes macOS requires (using sips)
        sips -z 16 16 assets/icon.png --out "${ICONSET_DIR}/icon_16x16.png" > /dev/null
        sips -z 32 32 assets/icon.png --out "${ICONSET_DIR}/icon_16x16@2x.png" > /dev/null
        sips -z 32 32 assets/icon.png --out "${ICONSET_DIR}/icon_32x32.png" > /dev/null
        sips -z 64 64 assets/icon.png --out "${ICONSET_DIR}/icon_32x32@2x.png" > /dev/null
        sips -z 128 128 assets/icon.png --out "${ICONSET_DIR}/icon_128x128.png" > /dev/null
        sips -z 256 256 assets/icon.png --out "${ICONSET_DIR}/icon_128x128@2x.png" > /dev/null
        sips -z 256 256 assets/icon.png --out "${ICONSET_DIR}/icon_256x256.png" > /dev/null
        sips -z 512 512 assets/icon.png --out "${ICONSET_DIR}/icon_256x256@2x.png" > /dev/null
        sips -z 512 512 assets/icon.png --out "${ICONSET_DIR}/icon_512x512.png" > /dev/null
        sips -z 1024 1024 assets/icon.png --out "${ICONSET_DIR}/icon_512x512@2x.png" > /dev/null

        # Convert the iconset folder into an .icns file
        iconutil -c icns "$ICONSET_DIR" -o "$APP_BUNDLE/Contents/Resources/AppIcon.icns"
        
        # Clean up
        rm -rf "$ICONSET_DIR"
    else
        echo "WARNING: icon.png not found! App will have generic icon."
    fi

    # Copy bandplan.json into Resources
    if [ -f "assets/bandplan.json" ]; then
        cp "assets/bandplan.json" "$APP_BUNDLE/Contents/Resources/"
    fi
    # The pipeline presets (one JSON file each)
    if [ -d "assets/pipelines" ]; then
        rm -rf "$APP_BUNDLE/Contents/Resources/pipelines"
        cp -r "assets/pipelines" "$APP_BUNDLE/Contents/Resources/"
    fi
    # Satellite map configuration (proxy / map URL)
    if [ -f "assets/orbitsdr.ini" ]; then
        cp "assets/orbitsdr.ini" "$APP_BUNDLE/Contents/Resources/"
    fi

    # Fix libraries linking
    # Bundled SDRplay API: only a fallback, the installed API is used first (loaded at run time)
    if [[ "$SDRPLAY_MODE" == "yes" ]] && [ -f "/usr/local/lib/libsdrplay_api.so.3" ]; then
        cp "/usr/local/lib/libsdrplay_api.so.3" "$APP_BUNDLE/Contents/Frameworks/"
    fi

    # Create Info.plist (includes the CFBundleIconFile entry)
    cat > "$APP_BUNDLE/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleExecutable</key>
    <string>$APP_NAME</string>
    <key>CFBundleIdentifier</key>
    <string>com.orbitsdr.app</string>
    <key>CFBundleName</key>
    <string>$APP_NAME</string>
    <key>CFBundleIconFile</key>
    <string>AppIcon</string>
    <key>CFBundlePackageType</key>
    <string>APPL</string>
    <key>NSHighResolutionCapable</key>
    <true/>
    <key>NSMicrophoneUsageDescription</key>
    <string>OrbitSDR requires audio access to use Line-In and Sound Card sources.</string>
</dict>
</plist>
EOF

    # Copy fonts if available
    if ls *.ttf >/dev/null 2>&1; then cp *.ttf "$APP_BUNDLE/Contents/MacOS/"; fi

    # Signing with Entitlements
    echo "Signing app..."

    # Generate the Entitlements file for microphone access
    cat > entitlements.plist <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>com.apple.security.device.audio-input</key>
    <true/>
</dict>
</plist>
EOF

    if [ -d "$APP_BUNDLE/Contents/Frameworks" ]; then
        codesign --force --sign - "$APP_BUNDLE/Contents/Frameworks/"* 2>/dev/null
    fi

    # Sign the app with the Entitlements
    codesign --force --deep --entitlements entitlements.plist --sign - "$APP_BUNDLE"

    # Clean up
    rm entitlements.plist
    echo "Bundle created: $APP_BUNDLE"

else
    # --- LINUX LOGIC ---
    # icon.png, bandplan.json and the pipeline presets are found in assets/ at run time
    # (see findResourceFile and builtinPresetDir)
    echo "SUCCESS! Run ./$OUT_FILE"
fi