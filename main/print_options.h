#pragma once
#include <stdint.h>
#include <stdbool.h>

// Global print settings applied to every HP1010 FastRaster job (web + IPP).
typedef struct {
    uint8_t density;      // 1..5, PJL DENSITY (default 3)
    uint8_t econo;        // 0/1, PJL ECONOMODE
    int8_t  ret;          // -1 = leave unset, 0=OFF, 1=LIGHT, 2=MEDIUM, 3=DARK
    int8_t  contrast;     // -100..100, host-side grayscale contrast
    int8_t  brightness;   // -100..100, host-side grayscale brightness
    uint8_t halftone;     // 0=4x4 Bayer, 1=8x8 clustered-dot, 2=threshold
} PrintOpts;

void print_opts_load(void);
const PrintOpts *print_opts_get(void);
bool print_opts_set(const PrintOpts *o);
void print_opts_reset(void);
void print_opts_job_begin(const PrintOpts *override);
void print_opts_job_end(void);
const PrintOpts *print_opts_active(void);
