/*
 * Host tests for the controller's wire format.
 *
 *     cc -O2 -I src/controller -o /tmp/tf test/test_frame.c src/controller/frame.c -lm && /tmp/tf
 *
 * The frames this produces have to be byte-identical to what the Pi script
 * sent, because the Mega's parser does not care which one is talking. So the
 * reference parser from docs/protocol.md section 5 is implemented here and run
 * over the output, and `--dump` prints frames for comparing against the Python
 * implementation directly.
 */

#include "frame.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void check(const char *what, int ok, const char *detail)
{
    printf("  %s %s%s%s\n", ok ? "ok  " : "FAIL", what,
           detail && *detail ? "  " : "", detail ? detail : "");
    if (!ok) failures++;
}

/* Line for line the C reference in protocol.md section 5. A sliding window, so
   it resynchronises by construction. */
static bool frame_push(uint8_t w[FRAME_LEN], uint8_t b)
{
    memmove(w, w + 1, FRAME_LEN - 1);
    w[FRAME_LEN - 1] = b;
    return w[0] == SYNC0 && w[1] == SYNC1 && crc8(w + 2, 9) == w[FRAME_LEN - 1];
}

static Command mk(float vx, float vy, float om, float ro, float pi_,
                  float h, bool es, uint8_t mode)
{
    Command c;
    c.vx = vx; c.vy = vy; c.omega = om;
    c.roll = ro; c.pitch = pi_; c.height = h;
    c.estop = es; c.mode = mode;
    return c;
}

int main(int argc, char **argv)
{
    char buf[160];
    uint8_t f[FRAME_LEN];

    if (argc > 1 && !strcmp(argv[1], "--dump")) {
        /* Deterministic set, for diffing against the Python implementation. */
        const Command set[] = {
            mk(0, 0, 0, 0, 0, 0, false, 0),
            mk(1, -1, 0.5f, 0, -1, 0.25f, true, 2),
            mk(-0.333f, 0.666f, -0.999f, 0.1f, -0.1f, -0.5f, false, 1),
            mk(5, -5, 0, 0, 0, 0, false, 2),
            mk(0.005f, -0.005f, 0.015f, 0, 0, 0, false, 0),
        };
        for (unsigned i = 0; i < sizeof set / sizeof *set; i++) {
            frame_build(&set[i], (uint8_t)(i * 37), f);
            for (int j = 0; j < FRAME_LEN; j++) printf("%02x", f[j]);
            printf("\n");
        }
        return 0;
    }

    puts("1. CRC-8/SMBUS");
    check("check value over \"123456789\" is 0xF4",
          crc8((const uint8_t *)"123456789", 9) == 0xF4, "");
    check("empty is 0x00", crc8((const uint8_t *)"", 0) == 0x00, "");

    puts("2. Frame layout");
    {
        Command c = mk(1.0f, -1.0f, 0.5f, 0.0f, -1.0f, 0.25f, true, MODE_TROT);
        frame_build(&c, 7, f);
        check("sync bytes", f[0] == 0xA5 && f[1] == 0x51, "");
        check("seq at byte 2", f[2] == 7, "");
        check("vx = +100", (int8_t)f[3] == 100, "");
        check("vy = -100", (int8_t)f[4] == -100, "");
        check("omega = +50", (int8_t)f[5] == 50, "");
        check("pitch = -100", (int8_t)f[7] == -100, "");
        check("height = +25", (int8_t)f[8] == 25, "");
        check("estop bit", f[9] == BTN_ESTOP, "");
        check("mode", f[10] == MODE_TROT, "");
        check("crc over bytes 2..10", f[11] == crc8(f + 2, 9), "");

        Command over = mk(5.0f, -5.0f, 0, 0, 0, 0, false, 0);
        frame_build(&over, 0, f);
        snprintf(buf, sizeof buf, "got %d and %d", (int8_t)f[3], (int8_t)f[4]);
        check("out of range clamps, never wraps",
              (int8_t)f[3] == 100 && (int8_t)f[4] == -100, buf);

        Command z = mk(0, 0, 0, 0, 0, 0, false, 0);
        frame_build(&z, (uint8_t)258, f);
        check("seq wraps at 256", f[2] == 2, "");
    }

    puts("3. The reference parser accepts what we build");
    {
        uint8_t w[FRAME_LEN] = {0};
        uint8_t stream[200 * FRAME_LEN];
        int n = 0, got = 0;
        for (int i = 0; i < 200; i++) {
            Command c = mk(sinf(i * 0.1f), cosf(i * 0.1f), sinf(i * 0.3f),
                           0, 0, cosf(i * 0.2f), (i % 17) == 0, (uint8_t)(i % 3));
            frame_build(&c, (uint8_t)i, stream + n);
            n += FRAME_LEN;
        }
        for (int i = 0; i < n; i++) if (frame_push(w, stream[i])) got++;
        snprintf(buf, sizeof buf, "%d of 200 recovered", got);
        check("clean stream round trips", got == 200, buf);

        /* A dropped byte must cost at most the damaged frame and its
           neighbour, then resynchronise. */
        memset(w, 0, sizeof w);
        got = 0;
        for (int i = 0; i < n; i++) {
            if (i == 50 * FRAME_LEN + 5) continue;
            if (frame_push(w, stream[i])) got++;
        }
        snprintf(buf, sizeof buf, "%d of 200 after a dropped byte", got);
        check("resyncs, losing at most two frames", got >= 198, buf);

        /* A single bit flipped anywhere in the payload must be rejected. */
        int accepted = 0;
        for (int i = 0; i < 200; i++) {
            uint8_t g[FRAME_LEN];
            memcpy(g, stream + i * FRAME_LEN, FRAME_LEN);
            g[2 + (i % 9)] ^= (uint8_t)(1 << (i % 8));
            if (g[0] == SYNC0 && g[1] == SYNC1 && crc8(g + 2, 9) == g[11]) accepted++;
        }
        snprintf(buf, sizeof buf, "%d accepted", accepted);
        check("200 single-bit flips, none accepted", accepted == 0, buf);
    }

    puts("4. Deadzones");
    {
        float x, y;
        radial_deadzone(0.05f, 0.05f, 0.12f, &x, &y);
        check("centre is dead", x == 0.0f && y == 0.0f, "");
        radial_deadzone(1.0f, 0.0f, 0.12f, &x, &y);
        check("full deflection still reaches 1", fabsf(x - 1.0f) < 1e-6f, "");
        radial_deadzone(1.0f, 1.0f, 0.12f, &x, &y);
        snprintf(buf, sizeof buf, "magnitude %.4f", sqrtf(x * x + y * y));
        check("square-gated diagonal clamps to the unit circle",
              fabsf(sqrtf(x * x + y * y) - 1.0f) < 1e-6f, buf);
        radial_deadzone(0.6f, 0.3f, 0.12f, &x, &y);
        check("heading is preserved",
              fabsf(atan2f(y, x) - atan2f(0.3f, 0.6f)) < 1e-6f, "");
        radial_deadzone(0.11f, 0.5f, 0.12f, &x, &y);
        check("a small push on one axis survives the other", x > 0.0f, "");
        check("axis deadzone is symmetric",
              fabsf(axis_deadzone(-0.5f, 0.12f) + axis_deadzone(0.5f, 0.12f)) < 1e-6f, "");
    }

    printf("\n%s\n", failures ? "FAILURES ABOVE" : "all checks passed");
    return failures ? 1 : 0;
}
