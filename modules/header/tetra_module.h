#pragma once

#include "../../demod/header/demodulator.h"

/* CU8 transport to the separate TETRA decoder; this process owns the SDR. */
typedef struct { int iq_fd; int failed; } tetra_module_t;
int tetra_module_init(tetra_module_t *ctx, const demod_config_t *cfg);
void tetra_module_get_demod_config(tetra_module_t *ctx, demod_config_t *cfg);
demod_output_t tetra_module_get_demod_output(tetra_module_t *ctx);
void tetra_module_flush(tetra_module_t *ctx);
