#pragma once
#include "mpc_hil.h"

// Synchronous simulation only. Never advance physics with a stale response.
static HANDLE hil_port=INVALID_HANDLE_VALUE;
static int hil_loop;
static uint32_t hil_seq;

static double hil_us,hil_ms,hil_sum_us,hil_sum_ms,hil_max_us;
static unsigned hil_count;
static double hil_cycle_us,hil_sum_cycle_us,hil_sum_cycles;
static void hil_close(void) {
    if(hil_count) printf("HIL %u samples: MPC avg %.3f us max %.3f us, RTT avg %.3f ms\n",
        hil_count,hil_sum_us/hil_count,hil_max_us,hil_sum_ms/hil_count);
    if(hil_count) printf("mcycle avg %.0f cycles = %.3f us\n",hil_sum_cycles/hil_count,hil_sum_cycle_us/hil_count);
    if(hil_port!=INVALID_HANDLE_VALUE) CloseHandle(hil_port);
}
static int hil_open(const char *name) {
    if(!strcmp(name,"loop")) return hil_loop=1;
    if(_strnicmp(name,"COM",3) || !name[3] || strspn(name+3,"0123456789")!=strlen(name+3)) return 0;
    char path[64];
    snprintf(path,sizeof path,"\\\\.\\%s",name);
    hil_port=CreateFileA(path,GENERIC_READ|GENERIC_WRITE,0,NULL,OPEN_EXISTING,0,NULL);
    if(hil_port==INVALID_HANDLE_VALUE) return 0;
    atexit(hil_close);
    DCB d={0};
    d.DCBlength=sizeof d;
    COMMTIMEOUTS t={0,0,250,0,250};
    char config[96];
    snprintf(config,sizeof config,"baud=%d parity=N data=8 stop=1 dtr=on rts=on",HIL_BAUD);
    return BuildCommDCBA(config,&d)
        && SetCommState(hil_port,&d) && SetCommTimeouts(hil_port,&t)
        && PurgeComm(hil_port,PURGE_RXCLEAR|PURGE_TXCLEAR);
}

static void hil_step(WheelLegMPC *state,float length,const float *x,
                     const float *limits,const float *offset,float *u) {
    HilRequest q={.magic=HIL_REQ,.seq=hil_seq++,.length=length};
    memcpy(q.x,x,sizeof q.x);
    memcpy(q.limits,limits,sizeof q.limits);
    memcpy(q.offset,offset,sizeof q.offset);
    q.crc=HIL_CRC(q);
    HilReply r;
    if(hil_loop) {
        static WheelLegMPC remote;
        float expected[4];
        if(!hil_process(&remote,&q,&r) ||
           !wheelleg_mpc_evaluate(state,x,limits,offset,expected) ||
           memcmp(expected,r.u,sizeof expected) || state->region!=r.state.region)
            goto fail;
    } else {
        DWORD n;
        LARGE_INTEGER begin,end,freq;
        QueryPerformanceFrequency(&freq);
        QueryPerformanceCounter(&begin);
        if(!WriteFile(hil_port,&q,sizeof q,&n,NULL)||n!=sizeof q ||
           !ReadFile(hil_port,&r,sizeof r,&n,NULL)||n!=sizeof r) goto fail;
        QueryPerformanceCounter(&end);
        hil_ms=1000.0*(end.QuadPart-begin.QuadPart)/freq.QuadPart;
    }
    if(r.magic!=HIL_RES || r.seq!=q.seq || r.crc!=HIL_CRC(r) ||
       !r.ok || r.state.model!=state->model) goto fail;
    for(int i=0;i<4;i++) if(!isfinite(r.u[i])) goto fail;
    if(!hil_loop) {
        if(!r.hz || !r.cpu_hz) goto fail;
        hil_cycle_us=1e6*r.cycles/r.cpu_hz;
        hil_sum_cycle_us+=hil_cycle_us;
        hil_sum_cycles+=r.cycles;
        hil_us=1e6*r.ticks/r.hz;
        hil_sum_us+=hil_us;
        hil_sum_ms+=hil_ms;
        hil_max_us=fmax(hil_max_us,hil_us);
        ++hil_count;
    }
    memcpy(u,r.u,sizeof r.u);
    *state=r.state;
    return;
fail:
    fprintf(stderr,"HIL timeout, invalid reply or MPC failure, seq=%lu\n",(unsigned long)q.seq);
    exit(2);
}
