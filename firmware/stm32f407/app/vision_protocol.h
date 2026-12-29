#ifndef ROBOT_VISION_PROTOCOL_H
#define ROBOT_VISION_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define VISION_MAX_AGE_MS 250U

typedef struct {
    uint8_t data[9];
    uint8_t used;
} VisionRx;

typedef struct {
    uint16_t value[6];
    uint32_t received_ms;
    bool ready;
} VisionSample;

/* A3 B3 ... C3. Only resync after a failed frame: the payload is binary. */
static inline bool vision_push(VisionRx *rx, uint8_t byte, uint8_t length)
{
    if (length != 6 && length != 9) return false;
    rx->data[rx->used++] = byte;
    while (rx->used) {
        if (rx->data[0] == 0xA3 &&
            (rx->used == 1 || rx->data[1] == 0xB3)) {
            if (rx->used < length) return false;
            if (rx->data[length - 1] == 0xC3) {
                rx->used = 0;
                return true;
            }
        }
        --rx->used;
        memmove(rx->data, rx->data + 1, rx->used);
    }
    return false;
}

static inline bool vision_fresh(const volatile VisionSample *sample, uint32_t now)
{
    return sample->ready && (uint32_t)(now - sample->received_ms) < VISION_MAX_AGE_MS;
}

static inline bool decode_mission(const uint16_t *digits, int *ball, int *marker, int *shape)
{
    unsigned i;
    for (i = 0; i < 3; ++i) {
        if (digits[i] < 1 || digits[i] > 3) return false;
    }
    *ball = digits[0];
    *marker = digits[1];
    *shape = digits[2];
    return true;
}

static inline uint16_t vision_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

#endif
