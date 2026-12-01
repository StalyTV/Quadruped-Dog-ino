#include "frame.h"
#include <math.h>

uint8_t crc8(const uint8_t *p, uint8_t n)
{
    uint8_t c = 0x00;
    while (n--) {
        c ^= *p++;
        for (uint8_t i = 0; i < 8; i++)
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
    }
    return c;
}

/* Round to nearest and clamp. Clamped, never wrapped: a value that ran past
   the end of the range should saturate, not reappear at the other end as full
   deflection the other way. */
static int8_t to_i8(float v)
{
    float s = v * 100.0f;
    s = (s >= 0.0f) ? floorf(s + 0.5f) : ceilf(s - 0.5f);
    if (s > 100.0f) s = 100.0f;
    if (s < -100.0f) s = -100.0f;
    return (int8_t)s;
}

void frame_build(const Command *c, uint8_t seq, uint8_t *out)
{
    out[0] = SYNC0;
    out[1] = SYNC1;
    out[2] = seq;
    out[3] = (uint8_t)to_i8(c->vx);
    out[4] = (uint8_t)to_i8(c->vy);
    out[5] = (uint8_t)to_i8(c->omega);
    out[6] = (uint8_t)to_i8(c->roll);
    out[7] = (uint8_t)to_i8(c->pitch);
    out[8] = (uint8_t)to_i8(c->height);
    out[9] = c->estop ? BTN_ESTOP : 0x00;
    out[10] = c->mode;
    out[11] = crc8(out + 2, 9);
}

void radial_deadzone(float x, float y, float dz, float *ox, float *oy)
{
    const float mag = sqrtf(x * x + y * y);
    if (mag <= dz) { *ox = 0.0f; *oy = 0.0f; return; }
    /* mag can exceed 1 on the diagonal, since the stick is gated to a square.
       The clamp brings that back to the unit circle. */
    float scaled = (mag - dz) / (1.0f - dz);
    if (scaled > 1.0f) scaled = 1.0f;
    const float k = scaled / mag;
    *ox = x * k;
    *oy = y * k;
}

float axis_deadzone(float v, float dz)
{
    const float a = fabsf(v);
    if (a <= dz) return 0.0f;
    float scaled = (a - dz) / (1.0f - dz);
    if (scaled > 1.0f) scaled = 1.0f;
    return (v < 0.0f) ? -scaled : scaled;
}
