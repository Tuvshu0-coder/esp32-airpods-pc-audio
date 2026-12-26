/* Draws the tray icon: white headphones on a coloured disc. */
#pragma once
#include <stdint.h>

#define TRAY_N 32

static inline int tray_shape(float x, float y)   /* 0 none, 1 disc, 2 headphones */
{
    float dx = x - 16, dy = y - 16, r2 = dx * dx + dy * dy;
    if (r2 > 15.5f * 15.5f) return 0;
    float ax = x - 16, ay = y - 17, a2 = ax * ax + ay * ay;
    if (y <= 17 && a2 <= 9.5f * 9.5f && a2 >= 6.8f * 6.8f) return 2;
    if (y > 16 && y <= 24 && ((x >= 6 && x <= 11) || (x >= 21 && x <= 26))) return 2;
    return 1;
}

/* 32-bit BGRA, straight alpha, top row first */
static inline void tray_draw(uint32_t *px, uint32_t rgb)
{
    for (int j = 0; j < TRAY_N; j++) for (int i = 0; i < TRAY_N; i++) {
        int disc = 0, white = 0;
        for (int s = 0; s < 16; s++) {
            int k = tray_shape(i + (s % 4 + 0.5f) / 4, j + (s / 4 + 0.5f) / 4);
            disc += k == 1; white += k == 2;
        }
        int n = disc + white;
        uint32_t c = 0;
        if (n) for (int b = 0; b < 24; b += 8)
            c |= (uint32_t)((((rgb >> b) & 255) * disc + 255 * white) / n) << b;
        px[j * TRAY_N + i] = c | (uint32_t)(n * 255 / 16) << 24;
    }
}
