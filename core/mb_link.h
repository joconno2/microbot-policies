/* mb_link: motor packets from the ESP32 to the Nano over a one-way UART.
 *
 *   byte 0      0xA5 start
 *   byte 1      n, number of motor channels (1..MB_LINK_MAX)
 *   byte 2..    n signed bytes, -127..127, one per motor
 *   last byte   CRC-8 (poly 0x07) over bytes 1..n+1
 *
 * Header-only so the Nano sketch, the ESP32 sketch and the laptop tests all
 * compile the same code.
 */
#ifndef MB_LINK_H
#define MB_LINK_H

#include <stdint.h>

#define MB_LINK_SOF 0xA5
#define MB_LINK_MAX 4
#define MB_LINK_MAX_PACKET (MB_LINK_MAX + 3)

typedef struct {
    uint8_t state; /* 0 wait start, 1 wait n, 2 payload, 3 crc */
    uint8_t n, idx, crc;
    int8_t buf[MB_LINK_MAX];
    int8_t cmd[MB_LINK_MAX]; /* last valid packet */
} mb_link_rx_t;

static inline uint8_t mb_link_crc8(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (uint8_t i = 0; i < 8; i++)
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    return crc;
}

/* Write a packet into out (at least n + 3 bytes). Returns the packet length. */
static inline uint8_t mb_link_encode(const int8_t *cmd, uint8_t n, uint8_t *out)
{
    uint8_t crc = 0;
    out[0] = MB_LINK_SOF;
    out[1] = n;
    crc = mb_link_crc8(crc, n);
    for (uint8_t i = 0; i < n; i++) {
        out[2 + i] = (uint8_t)cmd[i];
        crc = mb_link_crc8(crc, (uint8_t)cmd[i]);
    }
    out[2 + n] = crc;
    return (uint8_t)(n + 3);
}

/* Feed one received byte. Returns n when a valid packet has just completed
 * (its values are in rx->cmd), otherwise 0. */
static inline uint8_t mb_link_feed(mb_link_rx_t *rx, uint8_t byte)
{
    switch (rx->state) {
    case 0:
        if (byte == MB_LINK_SOF) rx->state = 1;
        return 0;
    case 1:
        if (byte < 1 || byte > MB_LINK_MAX) {
            rx->state = (byte == MB_LINK_SOF) ? 1 : 0;
            return 0;
        }
        rx->n = byte;
        rx->idx = 0;
        rx->crc = mb_link_crc8(0, byte);
        rx->state = 2;
        return 0;
    case 2:
        rx->buf[rx->idx++] = (int8_t)byte;
        rx->crc = mb_link_crc8(rx->crc, byte);
        if (rx->idx == rx->n) rx->state = 3;
        return 0;
    default:
        rx->state = 0;
        if (byte != rx->crc) return 0;
        for (uint8_t i = 0; i < rx->n; i++) rx->cmd[i] = rx->buf[i];
        return rx->n;
    }
}

#endif
