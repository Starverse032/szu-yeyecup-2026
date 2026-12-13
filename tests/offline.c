/* C99 host smoke test. No device headers, serial ports or motor outputs. */
#include <assert.h>
#include <stdint.h>
#include "../firmware/board/v31_wire.h"
#include "../firmware/board/voice.h"
#include "../firmware/control/v31_control.h"

static void wire(void) {
    uint8_t packet[] = {5, 0x31, 20, 0x34, 0x12, 1, 5, 0xf4, 0xff, 0x2c, 1,
                        1, 9, 3, 99, 17, 95, 1, 128, 0x89, 0x22, 0};
    V31WireRx rx = {0};
    V31WireObs out = {0};
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (attempt) packet[14] ^= 1; /* corrupt quality without fixing CRC */
        for (unsigned i = 0; i < sizeof packet - 1; ++i)
            assert(v31_wire_feed(&rx, packet[i], &out) == 0);
        assert(v31_wire_feed(&rx, 0, &out) == (attempt ? -1 : 1));
        assert(out.source == 0x1234 && !out.seq && out.e_mm == -12);
        assert(out.psi_mrad == 300 && out.clear_mm == 0 && out.support == 3);
        assert(out.quality == 99 && out.flags == 17 && out.age_ms == 95);
        assert(out.wall_mrad == -32767);
    }
}

static uint8_t command(uint8_t id, uint32_t gap) {
    voice_parser_t parser = {0};
    const uint8_t bytes[] = {0xaa, 0x55, id, 0x55, 0xaa};
    for (unsigned i = 0; i < 4; ++i)
        assert(voice_byte(&parser, bytes[i], i) == CMD_NONE);
    return voice_byte(&parser, bytes[4], 3 + gap);
}

int main(void) {
    wire();
    assert(command(1, 15) == CMD_START);
    assert(command(2, 15) == CMD_STOP);
    assert(command(2, 16) == CMD_NONE);
    assert(command(3, 1) == CMD_NONE);

    V31Control control;
    v31_init(&control, 0, 0, 0);
    assert(control.state == V31_STOPPED);
    v31_arm(&control, 1);
    assert(control.state == V31_ARMING);
    v31_tick(&control, 6, 0, 0);
    assert(!control.pwm_l && !control.pwm_r);
    v31_stop(&control);
    assert(control.state == V31_STOPPED && control.reason == V31_STOP_USER);
    assert(!control.pwm_l && !control.pwm_r);
    return 0;
}
