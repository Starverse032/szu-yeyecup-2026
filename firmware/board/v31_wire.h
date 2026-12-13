#ifndef V31_WIRE_H
#define V31_WIRE_H
#include <stdint.h>
enum { W31_RAW=20, W31_ENCODED=21 };
typedef struct {uint16_t source,seq;int16_t e_mm,psi_mrad,clear_mm;uint8_t support,quality,flags,age_ms;int16_t wall_mrad;} V31WireObs;
typedef struct {uint8_t bytes[W31_ENCODED],n,discard;} V31WireRx;
static inline uint16_t w31_u16(const uint8_t *p){return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8));}
static inline uint16_t w31_crc(const uint8_t *p,unsigned n){
 uint16_t c=0xffff;while(n--){c^=(uint16_t)((uint16_t)*p++<<8);for(unsigned k=0;k<8;k++)c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0));}return c;
}
static inline int v31_wire_feed(V31WireRx *s,uint8_t b,V31WireObs *o){
 if(b){if(s->discard)return 0;if(s->n==W31_ENCODED){s->n=0;s->discard=1;return -1;}s->bytes[s->n++]=b;return 0;}
 if(s->discard){s->n=s->discard=0;return 0;}if(!s->n)return 0;
 unsigned n=s->n,i=0,j=0;s->n=0;uint8_t raw[W31_RAW];
 while(i<n){unsigned code=s->bytes[i++];if(!code||code-1>n-i||code-1>W31_RAW-j)return -1;
 for(unsigned k=1;k<code;k++)raw[j++]=s->bytes[i++];if(i<n&&code!=255){if(j==W31_RAW)return -1;raw[j++]=0;}}
 if(j!=W31_RAW||raw[0]!=0x31||raw[1]!=W31_RAW||w31_crc(raw,18)!=w31_u16(raw+18))return -1;
 int16_t cl=(int16_t)w31_u16(raw+10);if(cl<0||raw[12]>3||raw[13]>100||((raw[14]&128)&&(!(raw[14]&1)||(raw[14]&16)||raw[12]!=2))||!w31_u16(raw+2))return -1;
 o->source=w31_u16(raw+2);o->seq=w31_u16(raw+4);o->e_mm=(int16_t)w31_u16(raw+6);o->psi_mrad=(int16_t)w31_u16(raw+8);o->clear_mm=cl;
 o->support=raw[12];o->quality=raw[13];o->flags=raw[14];o->age_ms=raw[15];o->wall_mrad=(int16_t)w31_u16(raw+16);return 1;
}
#endif