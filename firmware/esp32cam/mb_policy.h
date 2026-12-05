/* mb_policy: on-robot inference for evolved glimpse and SCOPE policies.
 *
 * Plain C99, no allocation, no Arduino dependencies. The same file runs on
 * the ESP32 and on a laptop, where tests/test_parity.py checks it against the
 * Python reference in microbot/policy.py.
 *
 * A policy is an encoder followed by a head.
 *
 *   encoder GLIMPSE  K pixel locations, bilinear-sampled from the gray frame.
 *                    The last `stack` frames are kept, so the block is
 *                    stack x K (rows oldest to newest).
 *   encoder SCOPE    2-D DCT of the frame, top-left k x k block, coefficients
 *                    below the p-th percentile of |c| set to zero. Block is
 *                    k x k (row = vertical frequency).
 *
 *   head AFFINE      out = tanh(W z + b), z = block flattened row-major.
 *   head BILINEAR    out = tanh(w1 B W2 + b), w1 is 1 x rows, W2 is cols x n_out.
 *
 * Outputs are motor commands in [-1, 1].
 *
 * Parameter layout (float32, the raw genome CMA-ES evolves):
 *   GLIMPSE only: 2K location values (x0, y0, x1, y1, ...), tanh maps each to [-1, 1]
 *   AFFINE:       W[n_out][d] row-major, then b[n_out]
 *   BILINEAR:     w1[rows], W2[cols][n_out] row-major, then b[n_out]
 */
#ifndef MB_POLICY_H
#define MB_POLICY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MB_MAX_W 160
#define MB_MAX_H 120
#define MB_MAX_K 16      /* glimpse locations, or DCT block side */
#define MB_MAX_STACK 4
#define MB_MAX_OUT 4
#define MB_MAX_FEAT (MB_MAX_K * MB_MAX_K)
#define MB_MAX_PARAMS (2 * MB_MAX_K + MB_MAX_OUT * MB_MAX_FEAT + MB_MAX_OUT)

#define MB_ENC_GLIMPSE 1
#define MB_ENC_SCOPE 2
#define MB_HEAD_AFFINE 1
#define MB_HEAD_BILINEAR 2

#define MB_BLOB_HEADER 16
#define MB_BLOB_MAX (MB_BLOB_HEADER + 4 * MB_MAX_PARAMS + 4)

/* mb_load return codes */
#define MB_OK 0
#define MB_ERR_SIZE 1    /* blob too short or length mismatch */
#define MB_ERR_MAGIC 2
#define MB_ERR_CRC 3
#define MB_ERR_FIELD 4   /* a header field is out of range */
#define MB_ERR_NPARAMS 5 /* n_params does not match the header fields */

typedef struct {
    /* header */
    uint8_t encoder, head, n_out, k, stack, sparsity;
    uint16_t w, h;
    uint16_t n_params;
    uint8_t loaded;

    /* derived */
    uint16_t rows, cols, n_feat;
    float params[MB_MAX_PARAMS];
    const float *head_params;

    /* glimpse state */
    uint16_t gx0[MB_MAX_K], gy0[MB_MAX_K];
    float gwx[MB_MAX_K], gwy[MB_MAX_K];
    float hist[MB_MAX_STACK][MB_MAX_K];
    uint8_t hist_head;   /* slot the next frame is written to */
    uint8_t primed;

    /* scope tables: scaled DCT-II basis rows */
    float cw[MB_MAX_K][MB_MAX_W];
    float ch[MB_MAX_K][MB_MAX_H];
    float tmp[MB_MAX_H][MB_MAX_K];

    float feat[MB_MAX_FEAT];
} mb_policy_t;

/* Parse and validate a policy blob. On failure the policy is left as it was.
 * Zero the struct once before the first call. */
int mb_load(mb_policy_t *p, const uint8_t *blob, size_t len);

/* Forget frame history. Call at the start of every episode. */
void mb_reset(mb_policy_t *p);

/* One control step. frame is h*w gray bytes, row-major. out gets n_out values in [-1, 1]. */
void mb_step(mb_policy_t *p, const uint8_t *frame, float *out);

/* Number of parameters a header implies, or 0 if the fields are invalid. */
uint16_t mb_param_count(uint8_t encoder, uint8_t head, uint8_t n_out, uint8_t k, uint8_t stack);

uint32_t mb_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif
