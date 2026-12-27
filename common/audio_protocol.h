/* Shared by the ESP32 firmware and the Windows sender.
 *
 * The PC does the Bluetooth (SBC) compression and the ESP32 passes the frames on.
 * Audio packet: A5 5D | peak(2) | count(1) | frame length(1) | frames | check(2)
 * peak is the loudest sample in the packet, so the ESP32 can tell when it is quiet. */
#pragma once
#include <stdint.h>
#include <string.h>

#define AP_BAUD        921600
#define AP_RATE        44100
#define AP_MAGIC0      0xA5
#define AP_MAGIC_AUDIO 0x5D
#define AP_GROUP       4      /* SBC frames per packet (about 12 ms) */
#define AP_MAX_FRAME   127
#define AP_HEAD        4      /* bytes after the magic, before the frames */
#define AP_MAX_PACKET  (2 + AP_HEAD + AP_GROUP * AP_MAX_FRAME + 2)

/* SBC settings used until the ESP32 reports the agreed ones:
 * 44.1 kHz, joint stereo, 16 blocks, 8 subbands, loudness, bitpool 53 */
#define AP_SBC_CONFIG  0xBD
#define AP_SBC_BITPOOL 53

static inline uint16_t ap_check(const uint8_t *p, int n)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        crc ^= (uint16_t)(p[i] << 8);
        for (int b = 0; b < 8; b++) crc = (uint16_t)((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}

/* frames: AP_GROUP frames of flen bytes, one after another. Returns the packet size. */
static inline int ap_build_audio(uint8_t *p, int peak, const uint8_t *frames, int flen)
{
    int n = AP_GROUP * flen;
    p[0] = AP_MAGIC0; p[1] = AP_MAGIC_AUDIO;
    p[2] = peak & 255; p[3] = (peak >> 8) & 255; p[4] = AP_GROUP; p[5] = (uint8_t)flen;
    memcpy(p + 2 + AP_HEAD, frames, n);
    uint16_t c = ap_check(p + 2, AP_HEAD + n);
    p[2 + AP_HEAD + n] = c & 255; p[3 + AP_HEAD + n] = c >> 8;
    return 2 + AP_HEAD + n + 2;
}

/* h = the AP_HEAD bytes after the magic. Returns how many bytes follow, or 0 if invalid. */
static inline int ap_audio_rest(const uint8_t *h)
{
    if (h[2] != AP_GROUP || h[3] < 8 || h[3] > AP_MAX_FRAME) return 0;
    return AP_GROUP * h[3] + 2;
}

/* b = header and rest together */
static inline int ap_audio_ok(const uint8_t *b)
{
    int n = AP_HEAD + AP_GROUP * b[3];
    return ap_check(b, n) == (b[n] | (b[n + 1] << 8));
}

/* ESP32 -> PC, mixed in with its log text:
 *   "@KEY x"     x: P = play/pause, N = next, B = previous
 *   "@SBC ccbb"  hex: SBC settings byte and bitpool agreed with the AirPods
 * Feed every received byte. Returns P, N or B for a key, 'C' when config and
 * bitpool have been updated, otherwise 0. */
#define AP_KEY_TAG "@KEY "
#define AP_SBC_TAG "@SBC "
typedef struct { char line[12]; int n; int config, bitpool; } ap_lines_t;

static inline int ap_hex(char c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
}

static inline char ap_line_feed(ap_lines_t *k, char c)
{
    char out = 0;
    if (c == '\r') return 0;
    if (c != '\n') {
        if (k->n < (int)sizeof(k->line)) k->line[k->n] = c;
        if (k->n < 1000) k->n++;
        return 0;
    }
    if (k->n == 6 && !memcmp(k->line, AP_KEY_TAG, 5)) {
        char x = k->line[5];
        if (x == 'P' || x == 'N' || x == 'B') out = x;
    } else if (k->n == 9 && !memcmp(k->line, AP_SBC_TAG, 5)) {
        int h[4], ok = 1;
        for (int i = 0; i < 4; i++) if ((h[i] = ap_hex(k->line[5 + i])) < 0) ok = 0;
        if (ok) { k->config = h[0] * 16 + h[1]; k->bitpool = h[2] * 16 + h[3]; out = 'C'; }
    }
    k->n = 0;
    return out;
}
