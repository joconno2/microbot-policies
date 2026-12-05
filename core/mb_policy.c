#include "mb_policy.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static uint16_t rd_u16(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }

static uint32_t rd_u32(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

uint32_t mb_crc32(const uint8_t *data, size_t len)
{
    /* zlib-compatible CRC-32, bitwise. Blobs are a few kB, speed does not matter. */
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
    }
    return ~crc;
}

static int block_shape(uint8_t encoder, uint8_t k, uint8_t stack, uint16_t *rows, uint16_t *cols)
{
    if (k < 1 || k > MB_MAX_K) return 0;
    if (encoder == MB_ENC_GLIMPSE) {
        if (stack < 1 || stack > MB_MAX_STACK) return 0;
        *rows = stack;
        *cols = k;
        return 1;
    }
    if (encoder == MB_ENC_SCOPE) {
        *rows = k;
        *cols = k;
        return 1;
    }
    return 0;
}

uint16_t mb_param_count(uint8_t encoder, uint8_t head, uint8_t n_out, uint8_t k, uint8_t stack)
{
    uint16_t rows, cols, n = 0;
    if (n_out < 1 || n_out > MB_MAX_OUT) return 0;
    if (!block_shape(encoder, k, stack, &rows, &cols)) return 0;
    if (encoder == MB_ENC_GLIMPSE) n = (uint16_t)(2 * k);
    if (head == MB_HEAD_AFFINE) return (uint16_t)(n + n_out * rows * cols + n_out);
    if (head == MB_HEAD_BILINEAR) return (uint16_t)(n + rows + cols * n_out + n_out);
    return 0;
}

static void dct_table(float *row, int u, int n, double scale)
{
    /* Orthonormal DCT-II basis row u, times `scale`. */
    double alpha = (u == 0) ? sqrt(1.0 / n) : sqrt(2.0 / n);
    for (int i = 0; i < n; i++)
        row[i] = (float)(scale * alpha * cos(M_PI * (2.0 * i + 1.0) * u / (2.0 * n)));
}

int mb_load(mb_policy_t *p, const uint8_t *blob, size_t len)
{
    /* Everything is validated before the struct is touched, so a rejected
     * blob leaves the policy that was already loaded in place. */
    if (len < MB_BLOB_HEADER + 4) return MB_ERR_SIZE;
    if (memcmp(blob, "MBP1", 4) != 0) return MB_ERR_MAGIC;

    uint8_t encoder = blob[4], head = blob[5], n_out = blob[6];
    uint8_t k = blob[7], stack = blob[8], sparsity = blob[9];
    uint16_t w = rd_u16(blob + 10), h = rd_u16(blob + 12), n_params = rd_u16(blob + 14);

    if (len != (size_t)MB_BLOB_HEADER + 4u * n_params + 4u) return MB_ERR_SIZE;
    if (mb_crc32(blob, len - 4) != rd_u32(blob + len - 4)) return MB_ERR_CRC;
    if (w < 2 || w > MB_MAX_W || h < 2 || h > MB_MAX_H) return MB_ERR_FIELD;
    if (sparsity > 99) return MB_ERR_FIELD;

    uint16_t expect = mb_param_count(encoder, head, n_out, k, stack);
    if (expect == 0) return MB_ERR_FIELD;
    if (encoder == MB_ENC_SCOPE && (k > w || k > h)) return MB_ERR_FIELD;
    if (expect != n_params || n_params > MB_MAX_PARAMS) return MB_ERR_NPARAMS;

    p->encoder = encoder;
    p->head = head;
    p->n_out = n_out;
    p->k = k;
    p->stack = (encoder == MB_ENC_GLIMPSE) ? stack : 1;
    p->sparsity = sparsity;
    p->w = w;
    p->h = h;
    p->n_params = n_params;
    block_shape(encoder, k, stack, &p->rows, &p->cols);
    p->n_feat = (uint16_t)(p->rows * p->cols);

    /* The blob is little-endian float32, and so is every target we build for. */
    memcpy(p->params, blob + MB_BLOB_HEADER, 4u * n_params);
    p->head_params = p->params;

    if (encoder == MB_ENC_GLIMPSE) {
        for (int i = 0; i < k; i++) {
            float lx = tanhf(p->params[2 * i]);
            float ly = tanhf(p->params[2 * i + 1]);
            float fx = (lx + 1.0f) * 0.5f * (float)(w - 1);
            float fy = (ly + 1.0f) * 0.5f * (float)(h - 1);
            int x0 = (int)floorf(fx), y0 = (int)floorf(fy);
            if (x0 < 0) x0 = 0;
            if (x0 > w - 2) x0 = w - 2;
            if (y0 < 0) y0 = 0;
            if (y0 > h - 2) y0 = h - 2;
            p->gx0[i] = (uint16_t)x0;
            p->gy0[i] = (uint16_t)y0;
            p->gwx[i] = fx - (float)x0;
            p->gwy[i] = fy - (float)y0;
        }
        p->head_params = p->params + 2 * k;
    } else {
        /* Fold the pixel scale and the 1/sqrt(w*h) normalisation into the tables,
         * so the DC coefficient is the mean intensity in [0, 1]. */
        for (int u = 0; u < k; u++) {
            dct_table(p->cw[u], u, w, 1.0 / (255.0 * sqrt((double)w)));
            dct_table(p->ch[u], u, h, 1.0 / sqrt((double)h));
        }
    }

    p->loaded = 1;
    mb_reset(p);
    return MB_OK;
}

void mb_reset(mb_policy_t *p)
{
    p->primed = 0;
    p->hist_head = 0;
    memset(p->hist, 0, sizeof(p->hist));
    memset(p->feat, 0, sizeof(p->feat));
}

static void encode_glimpse(mb_policy_t *p, const uint8_t *frame)
{
    float s[MB_MAX_K];
    const float inv = 1.0f / 255.0f;
    for (int i = 0; i < p->k; i++) {
        const uint8_t *r0 = frame + (size_t)p->gy0[i] * p->w + p->gx0[i];
        const uint8_t *r1 = r0 + p->w;
        float wx = p->gwx[i], wy = p->gwy[i];
        float a = (float)r0[0] * inv, b = (float)r0[1] * inv;
        float c = (float)r1[0] * inv, d = (float)r1[1] * inv;
        s[i] = a * (1.0f - wx) * (1.0f - wy) + b * wx * (1.0f - wy)
             + c * (1.0f - wx) * wy + d * wx * wy;
    }

    if (!p->primed) {
        /* First frame of an episode fills the whole history. */
        for (int r = 0; r < p->stack; r++) memcpy(p->hist[r], s, sizeof(float) * p->k);
        p->hist_head = 0;
        p->primed = 1;
    } else {
        memcpy(p->hist[p->hist_head], s, sizeof(float) * p->k);
        p->hist_head = (uint8_t)((p->hist_head + 1) % p->stack);
    }

    /* hist_head is now the oldest slot. Rows go oldest to newest. */
    for (int r = 0; r < p->stack; r++) {
        int slot = (p->hist_head + r) % p->stack;
        memcpy(p->feat + (size_t)r * p->k, p->hist[slot], sizeof(float) * p->k);
    }
}

static void encode_scope(mb_policy_t *p, const uint8_t *frame)
{
    float row[MB_MAX_W];
    const int w = p->w, h = p->h, k = p->k;

    for (int y = 0; y < h; y++) {
        const uint8_t *src = frame + (size_t)y * w;
        for (int x = 0; x < w; x++) row[x] = (float)src[x];
        for (int v = 0; v < k; v++) {
            const float *c = p->cw[v];
            float acc = 0.0f;
            for (int x = 0; x < w; x++) acc += row[x] * c[x];
            p->tmp[y][v] = acc;
        }
    }
    for (int u = 0; u < k; u++) {
        const float *c = p->ch[u];
        for (int v = 0; v < k; v++) {
            float acc = 0.0f;
            for (int y = 0; y < h; y++) acc += c[y] * p->tmp[y][v];
            p->feat[u * k + v] = acc;
        }
    }

    if (p->sparsity == 0) return;

    /* Zero every coefficient whose magnitude is below the p-th percentile
     * (linear interpolation between order statistics, as numpy does). */
    float sorted[MB_MAX_FEAT];
    const int n = k * k;
    for (int i = 0; i < n; i++) {
        float a = fabsf(p->feat[i]);
        int j = i;
        while (j > 0 && sorted[j - 1] > a) {
            sorted[j] = sorted[j - 1];
            j--;
        }
        sorted[j] = a;
    }
    float pos = (float)p->sparsity * (float)(n - 1) / 100.0f;
    int lo = (int)floorf(pos);
    float frac = pos - (float)lo;
    float thr = sorted[lo];
    if (lo + 1 < n) thr += frac * (sorted[lo + 1] - sorted[lo]);
    for (int i = 0; i < n; i++)
        if (fabsf(p->feat[i]) < thr) p->feat[i] = 0.0f;
}

void mb_step(mb_policy_t *p, const uint8_t *frame, float *out)
{
    if (!p->loaded) {
        for (int j = 0; j < MB_MAX_OUT; j++) out[j] = 0.0f;
        return;
    }

    if (p->encoder == MB_ENC_GLIMPSE) encode_glimpse(p, frame);
    else encode_scope(p, frame);

    const float *hp = p->head_params;
    const int n_out = p->n_out, d = p->n_feat;

    if (p->head == MB_HEAD_AFFINE) {
        const float *bias = hp + (size_t)n_out * d;
        for (int j = 0; j < n_out; j++) {
            const float *wrow = hp + (size_t)j * d;
            float acc = bias[j];
            for (int i = 0; i < d; i++) acc += wrow[i] * p->feat[i];
            out[j] = tanhf(acc);
        }
    } else {
        const int rows = p->rows, cols = p->cols;
        const float *w1 = hp;
        const float *w2 = hp + rows;
        const float *bias = w2 + (size_t)cols * n_out;
        float v[MB_MAX_K];
        for (int c = 0; c < cols; c++) {
            float acc = 0.0f;
            for (int r = 0; r < rows; r++) acc += w1[r] * p->feat[r * cols + c];
            v[c] = acc;
        }
        for (int j = 0; j < n_out; j++) {
            float acc = bias[j];
            for (int c = 0; c < cols; c++) acc += v[c] * w2[c * n_out + j];
            out[j] = tanhf(acc);
        }
    }
}
