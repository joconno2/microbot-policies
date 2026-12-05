/* Laptop-only helpers so Python can reach the header-only link code and check
 * the struct layout. Not part of the firmware. */
#include <stddef.h>
#include <string.h>

#include "mb_link.h"
#include "mb_policy.h"

size_t mb_sizeof_policy(void) { return sizeof(mb_policy_t); }

uint8_t mb_shim_encode(const int8_t *cmd, uint8_t n, uint8_t *out)
{
    return mb_link_encode(cmd, n, out);
}

/* Feed a byte stream to the parser. Each decoded packet is written to out as
 * [n][n values]. Returns the number of bytes written. */
size_t mb_shim_decode(const uint8_t *stream, size_t len, uint8_t *out, size_t cap)
{
    mb_link_rx_t rx;
    size_t used = 0;
    memset(&rx, 0, sizeof(rx));
    for (size_t i = 0; i < len; i++) {
        uint8_t n = mb_link_feed(&rx, stream[i]);
        if (n && used + 1 + n <= cap) {
            out[used++] = n;
            memcpy(out + used, rx.cmd, n);
            used += n;
        }
    }
    return used;
}
