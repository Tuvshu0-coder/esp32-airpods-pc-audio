/* Shared by the ESP32 firmware and the Windows sender.
 * Packet: A5 5A | predL(2) idxL(1) predR(2) idxR(1) | 512 ADPCM bytes | sum(1)
 * One ADPCM byte is one stereo frame: low nibble left, high nibble right. */
#pragma once
#include <stdint.h>

#define AP_BAUD        921600
#define AP_RATE        44100
#define AP_FRAMES      512
#define AP_BODY        (6 + AP_FRAMES)
#define AP_PACKET      (2 + AP_BODY + 1)
#define AP_MAGIC0      0xA5
#define AP_MAGIC1      0x5A

typedef struct { int pred; int idx; } adpcm_t;

static const int16_t ap_step[89] = {
7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,88,97,107,118,130,143,
157,173,190,209,230,253,279,307,337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,
1552,1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,
10442,11487,12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767};
static const int8_t ap_adj[8] = {-1,-1,-1,-1,2,4,6,8};

static inline int16_t ap_decode(adpcm_t *s, unsigned nib)
{
    int step = ap_step[s->idx], diff = step >> 3;
    if (nib & 4) diff += step;
    if (nib & 2) diff += step >> 1;
    if (nib & 1) diff += step >> 2;
    s->pred += (nib & 8) ? -diff : diff;
    if (s->pred > 32767) s->pred = 32767;
    if (s->pred < -32768) s->pred = -32768;
    s->idx += ap_adj[nib & 7];
    if (s->idx < 0) s->idx = 0;
    if (s->idx > 88) s->idx = 88;
    return (int16_t)s->pred;
}

static inline unsigned ap_encode(adpcm_t *s, int sample)
{
    int step = ap_step[s->idx], d = sample - s->pred;
    unsigned nib = 0;
    if (d < 0) { nib = 8; d = -d; }
    if (d >= step) { nib |= 4; d -= step; }
    if (d >= step >> 1) { nib |= 2; d -= step >> 1; }
    if (d >= step >> 2) { nib |= 1; }
    ap_decode(s, nib);
    return nib;
}

static inline void ap_build_packet(uint8_t *p, adpcm_t *l, adpcm_t *r, const int16_t *pcm)
{
    p[0] = AP_MAGIC0; p[1] = AP_MAGIC1;
    p[2] = l->pred & 255; p[3] = (l->pred >> 8) & 255; p[4] = l->idx;
    p[5] = r->pred & 255; p[6] = (r->pred >> 8) & 255; p[7] = r->idx;
    for (int i = 0; i < AP_FRAMES; i++) {
        unsigned a = ap_encode(l, pcm[2 * i]);
        p[8 + i] = (uint8_t)(a | (ap_encode(r, pcm[2 * i + 1]) << 4));
    }
    uint8_t sum = 0;
    for (int i = 2; i < 2 + AP_BODY; i++) sum += p[i];
    p[2 + AP_BODY] = sum;
}

/* body = the AP_BODY + 1 bytes after the magic. Returns 0 if damaged. */
static inline int ap_parse_packet(const uint8_t *b, int16_t *pcm)
{
    uint8_t sum = 0;
    for (int i = 0; i < AP_BODY; i++) sum += b[i];
    if (sum != b[AP_BODY] || b[2] > 88 || b[5] > 88) return 0;
    adpcm_t l = {(int16_t)(b[0] | (b[1] << 8)), b[2]};
    adpcm_t r = {(int16_t)(b[3] | (b[4] << 8)), b[5]};
    for (int i = 0; i < AP_FRAMES; i++) {
        pcm[2 * i] = ap_decode(&l, b[6 + i] & 15);
        pcm[2 * i + 1] = ap_decode(&r, b[6 + i] >> 4);
    }
    return 1;
}

/* ESP32 -> PC, mixed in with its log text: a line "@KEY x".
 * x: P = play/pause, N = next, B = previous.
 * Feed every received byte; returns the key when a full line has arrived. */
#define AP_KEY_TAG "@KEY "
typedef struct { char line[8]; int n; } ap_keys_t;

static inline char ap_key_feed(ap_keys_t *k, char c)
{
    static const char tag[] = AP_KEY_TAG;
    char key = 0;
    if (c == '\r') return 0;
    if (c != '\n') {
        if (k->n < (int)sizeof(k->line)) k->line[k->n] = c;
        if (k->n < 1000) k->n++;
        return 0;
    }
    if (k->n == 6) {
        key = k->line[5];
        for (int i = 0; i < 5; i++) if (k->line[i] != tag[i]) key = 0;
        if (key != 'P' && key != 'N' && key != 'B') key = 0;
    }
    k->n = 0;
    return key;
}
