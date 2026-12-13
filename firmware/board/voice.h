#ifndef V31_BOARD_INPUT_H
#define V31_BOARD_INPUT_H
#include <stdint.h>
enum { CMD_NONE, CMD_START, CMD_STOP };
typedef struct { uint8_t at, cmd; uint32_t last_ms; } voice_parser_t;
static inline uint8_t voice_byte(volatile voice_parser_t *s,uint8_t b,uint32_t now)
{
    if (now-s->last_ms>15U) s->at=0U;
    s->last_ms=now;
    switch (s->at) {
    case 0: s->at=(b==0xaaU); break;
    case 1: s->at=(b==0x55U)?2U:(b==0xaaU); break;
    case 2: if (b==CMD_START || b==CMD_STOP){s->cmd=b;s->at=3U;}else s->at=(b==0xaaU); break;
    case 3: s->at=(b==0x55U)?4U:(b==0xaaU); break;
    case 4: s->at=(b==0xaaU); return (b==0xaaU)?s->cmd:CMD_NONE;
    default: s->at=0U; break;
    }
    return CMD_NONE;
}
#endif

