#include <assert.h>
#include <stdio.h>
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
#include "vision_protocol.h"

/* The Python test feeds the exact bytes emitted by the camera code. */
int main(void)
{
    VisionRx rx = {{0}, 0};
    VisionSample sample = {{0}, 0, false};
    int i, j, k, byte, ball = 0, marker = 0, shape = 0;
    unsigned n;
#ifdef _WIN32
    /* 0x1a (e.g. the low byte of 1050) is data, not a text-mode EOF. */
    _setmode(_fileno(stdin), _O_BINARY);
#endif
    for (i = 1; i <= 3; ++i) {
        for (j = 1; j <= 3; ++j) {
            for (k = 1; k <= 3; ++k) {
                /* A truncated frame and a second header byte out of place. */
                const uint8_t noise[] = {0, 0xA3, 0xB3, 9, 0xA3};
                for (n = 0; n < sizeof(noise); ++n)
                    assert(!vision_push(&rx, noise[n], 6));
                for (n = 0; n < 6; ++n) {
                    byte = getchar();
                    assert(byte != EOF);
                    assert(vision_push(&rx, (uint8_t)byte, 6) == (n == 5));
                }
                for (n = 0; n < 3; n++) sample.value[n] = rx.data[n + 2];
                assert(decode_mission(sample.value, &ball, &marker, &shape));
                assert(ball == i && marker == j && shape == k);
            }
        }
    }
    sample.value[2] = 0;
    assert(!decode_mission(sample.value, &ball, &marker, &shape));
    assert(ball == 3 && marker == 3 && shape == 3);
    sample.value[2] = 4;
    assert(!decode_mission(sample.value, &ball, &marker, &shape));
    assert(!vision_fresh(&sample, 0));
    sample.ready = true;
    sample.received_ms = UINT32_MAX - 10;
    assert(vision_fresh(&sample, 238));
    assert(!vision_fresh(&sample, 239));

    for (i = 0; i < 3; ++i) {
        for (n = 0; n < 9; ++n) {
            byte = getchar();
            assert(byte != EOF);
            assert(vision_push(&rx, (uint8_t)byte, 9) == (n == 8));
        }
        if (i == 0) {
            const uint8_t arm[] = {163, 179, 255, 45, 55, 65};
            assert(memcmp(rx.data + 2, arm, sizeof(arm)) == 0);
        } else if (i == 1) {
            assert(vision_le16(&rx.data[2]) == 1050);
            assert(vision_le16(&rx.data[4]) == 360);
            assert(vision_le16(&rx.data[6]) == 0);
        } else {
            for (n = 2; n < 8; n++) assert(rx.data[n] == 0);
        }
    }
    return 0;
}
