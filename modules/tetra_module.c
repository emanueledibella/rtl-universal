#include "header/tetra_module.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static void forward_iq(void *user, const unsigned char *samples, uint32_t length) {
    tetra_module_t *ctx = user;
    if (ctx->failed) return;
    while (length) {
        ssize_t count = write(ctx->iq_fd, samples, length);
        if (count < 0 && errno == EINTR) continue;
        if (count <= 0) {
            ctx->failed = 1;
            fprintf(stderr, "[TETRA] IQ transport failed: %s\n", strerror(errno));
            return;
        }
        samples += count;
        length -= (uint32_t)count;
    }
}

int tetra_module_init(tetra_module_t *ctx, const demod_config_t *cfg) {
    (void)cfg;
    ctx->failed = 0;
    return fcntl(ctx->iq_fd, F_GETFD) >= 0;
}

void tetra_module_get_demod_config(tetra_module_t *ctx, demod_config_t *cfg) {
    (void)ctx;
    memset(cfg, 0, sizeof(*cfg));
    cfg->kind = DEMOD_KIND_RAW_IQ;
    cfg->input_fs = 2400000;
    cfg->output_fs = 2400000;
}

demod_output_t tetra_module_get_demod_output(tetra_module_t *ctx) {
    demod_output_t output;
    memset(&output, 0, sizeof(output));
    output.on_raw_iq = forward_iq;
    output.user = ctx;
    return output;
}

void tetra_module_flush(tetra_module_t *ctx) {
    (void)ctx; /* The caller owns the descriptor. */
}
