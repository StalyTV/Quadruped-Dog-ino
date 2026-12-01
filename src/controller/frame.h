/*
 * The Pi-to-Mega wire format, as specified in docs/protocol.md.
 *
 * Free of Arduino and of any Bluetooth library on purpose. Which library reads
 * the gamepad is a detail that changes; the twelve bytes on the wire are a
 * contract with the firmware and must not. Keeping them apart means test/ can
 * check the frames on a laptop, and that swapping the BLE stack cannot quietly
 * change what the Mega receives.
 */

#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_LEN 12
#define SYNC0 0xA5
#define SYNC1 0x51          /* Pi to Mega, version 1 */
#define BTN_ESTOP 0x01

#define MODE_IDLE  0
#define MODE_CRAWL 1
#define MODE_TROT  2

/* Normalised intent, every field -1..1 except height which is also -1..1.
   Physical maxima live on the Mega, next to the geometry they depend on. */
typedef struct {
    float vx, vy;       /* forward positive, left positive */
    float omega;        /* counter-clockwise positive */
    float roll, pitch;  /* right-handed about the body x and y axes */
    float height;       /* offset from nominal stance, negative crouches */
    bool  estop;
    uint8_t mode;
} Command;

/* docs/protocol.md section 4. CRC-8/SMBUS: poly 0x07, init 0x00, MSB first. */
uint8_t crc8(const uint8_t *p, uint8_t n);

/* Writes exactly FRAME_LEN bytes. seq wraps on its own. */
void frame_build(const Command *c, uint8_t seq, uint8_t *out);

/* Deadzone a stick as a vector rather than per axis, because the direction of
   that vector is the heading the robot walks and gating each axis separately
   bends diagonals toward the nearest one. Magnitude is rescaled so full
   deflection still reaches 1. */
void radial_deadzone(float x, float y, float dz, float *ox, float *oy);

/* The same, for an axis used alone such as the turn stick. */
float axis_deadzone(float v, float dz);

#ifdef __cplusplus
}
#endif

#endif
