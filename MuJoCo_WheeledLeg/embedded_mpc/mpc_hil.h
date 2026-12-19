#pragma once
#include "explicit_mpc.h"
#include <string.h>

// Little endian, IEEE binary32. CRC-32 excludes the last word.
typedef struct {
    uint32_t magic, seq;
    float length,x[10],limits[4],offset[4];
    uint32_t crc;
} HilRequest;
typedef struct {
    uint32_t magic, seq;
    float u[4];
    WheelLegMPC state;
    uint32_t ok,ticks,hz,cycles,cpu_hz,reserved[3],crc;
} HilReply;
_Static_assert(sizeof(HilRequest)==88 && sizeof(HilReply)==64,"HIL ABI");
#define HIL_BAUD 921600
#define HIL_REQ 0x33514d57u
#define HIL_RES 0x33524d57u
static inline uint32_t hil_crc(const void *data,size_t n) {
    const unsigned char *p=data;
    uint32_t c=~0u;
    while(n--) {
        c ^= *p++;
        for(int i=0;i<8;i++) c=(c>>1)^((c&1)?0xedb88320u:0);
    }
    return ~c;
}
#define HIL_CRC(frame) hil_crc(&(frame),sizeof(frame)-4)

static inline int hil_process(WheelLegMPC *mpc,const HilRequest *q,HilReply *r) {
    if(q->magic!=HIL_REQ || q->crc!=HIL_CRC(*q)) return 0;
    memset(r,0,sizeof(*r));
    r->magic=HIL_RES;
    r->seq=q->seq;
    if(!q->seq) wheelleg_mpc_init(mpc);
#ifdef HIL_NOW
    uint32_t start=HIL_NOW();
    uint32_t first=hil_cycles();
#endif
    r->ok=wheelleg_mpc_select_length(mpc,q->length) &&
          wheelleg_mpc_evaluate(mpc,q->x,q->limits,q->offset,r->u);
#ifdef HIL_NOW
    r->cycles=hil_cycles()-first;
    r->ticks=HIL_NOW()-start;
    r->cpu_hz=clock_get_frequency(clock_cpu0);
    r->hz=HIL_FREQ();
#endif
    r->state=*mpc;
    r->crc=HIL_CRC(*r);
    return 1;
}
