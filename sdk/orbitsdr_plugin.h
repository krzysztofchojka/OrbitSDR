/*
 * OrbitSDR pipeline plugin ABI (version 1)
 * =====================================================================
 * A plugin is a shared library (.dll / .so / .dylib) with one exported
 * function, orbitsdr_plugin(), that describes a block: its inputs and
 * outputs, its parameters and the functions that do the work. It is
 * loaded by the pipeline's "Plugin (native)" block, so a new demodulator
 * or a protocol decoder runs at full C / C++ speed without rebuilding
 * OrbitSDR. Plain C: build it with any compiler, any language that can
 * export a C function.
 *
 *   gcc -O2 -shared -fPIC -o myblock.so myblock.c            (Linux)
 *   gcc -O2 -shared -o myblock.dll myblock.c                 (Windows, MinGW)
 *   clang -O2 -dynamiclib -o myblock.dylib myblock.c         (macOS)
 *
 * Put it into the "plugins" folder next to pipelines.json (the settings
 * folder) or give the block its full path.
 *
 * Threading: create / destroy / set_param / reset / process of one
 * instance are never called at the same time (one pipeline thread).
 * Several instances (blocks) may run in different threads.
 * =====================================================================
 */
#ifndef ORBITSDR_PLUGIN_H
#define ORBITSDR_PLUGIN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define ORB_EXPORT __declspec(dllexport)
#else
#define ORB_EXPORT __attribute__((visibility("default")))
#endif

#define ORBITSDR_PLUGIN_ABI 1
#define ORB_MAX_PORTS 4
#define ORB_MAX_PARAMS 8

/* What flows through a port */
enum { ORB_IQ = 0,       /* complex samples: interleaved float I, Q            */
       ORB_REAL = 1,     /* real samples: float                                */
       ORB_BITS = 2,     /* symbols / bits: one uint8 each (0xFF: frame start) */
       ORB_FRAMES = 3 }; /* whole frames / packets of bytes                    */

/* One input's data for this pass (about 20 - 50 ms of signal) */
typedef struct {
    int type;                       /* ORB_*; -1: nothing connected / nothing came      */
    double rate;                    /* samples (symbols) per second                     */
    double freq_hz;                 /* radio frequency the stream is centred on, 0: ?   */
    int new_burst;                  /* the first sample starts a new transmission       */
    const float* samples;           /* ORB_IQ: 2 * count floats, ORB_REAL: count floats */
    const uint8_t* symbols;         /* ORB_BITS: count symbols                          */
    size_t count;                   /* samples / symbols / frames                       */
    const uint8_t* const* frames;   /* ORB_FRAMES: count frames ...                     */
    const size_t* frame_lengths;    /* ... and their lengths                            */
} orb_input;

/* What the plugin calls to give its results (valid during process() only) */
typedef struct orb_host {
    void* opaque;
    void (*out_iq)(struct orb_host* h, int port, const float* iq, size_t count);   /* count complex samples */
    void (*out_real)(struct orb_host* h, int port, const float* x, size_t count);
    void (*out_bits)(struct orb_host* h, int port, const uint8_t* s, size_t count);
    void (*out_frame)(struct orb_host* h, int port, const uint8_t* data, size_t length);
    void (*set_rate)(struct orb_host* h, int port, double rate);                  /* default: input 0's rate */
    void (*log)(struct orb_host* h, const char* text);                            /* a line in the block's log */
    void (*status)(struct orb_host* h, const char* text);                         /* the block's status line */
} orb_host;

typedef struct {
    int abi;                                  /* ORBITSDR_PLUGIN_ABI */
    const char* name;                         /* shown as the block's title */
    const char* description;
    int n_inputs;  const int* input_types;    /* up to ORB_MAX_PORTS, ORB_* each */
    int n_outputs; const int* output_types;
    int n_params;  const char* const* param_names; const double* param_defaults;   /* up to ORB_MAX_PARAMS */
    void* (*create)(void);
    void (*destroy)(void* self);
    void (*set_param)(void* self, int index, double value);   /* also once for every parameter after create */
    void (*reset)(void* self);                                /* the input changed / Restart: start over (may be NULL) */
    void (*process)(void* self, const orb_input* inputs, int n_inputs, orb_host* host);
} orb_plugin;

/* The one function a plugin exports */
ORB_EXPORT const orb_plugin* orbitsdr_plugin(void);

#ifdef __cplusplus
}
#endif
#endif /* ORBITSDR_PLUGIN_H */
