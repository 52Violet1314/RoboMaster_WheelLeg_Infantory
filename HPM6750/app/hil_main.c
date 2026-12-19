#include "board.h"
#include "riscv/riscv_core.h"
#include "hpm_uart_drv.h"
#include "hpm_mchtmr_drv.h"
#include "hpm_clock_drv.h"
static inline uint32_t hil_cycles(void) {
    uint32_t value;
    __asm__ volatile("csrr %0, mcycle" : "=r"(value) :: "memory");
    return value;
}
#define HIL_NOW() ((uint32_t)mchtmr_get_count(HPM_MCHTMR))
#define HIL_FREQ() clock_get_frequency(clock_mchtmr0)
#include "mpc_hil.h"
#ifndef __riscv_float_abi_single
#error HIL requires ilp32f
#endif

int main(void) {
    enable_fpu();
    board_init();
    if (uart_set_baudrate(BOARD_CONSOLE_UART_BASE, HIL_BAUD,
                          clock_get_frequency(BOARD_CONSOLE_UART_CLK_NAME)) != status_success)
        return 1;
    // Route the always-on PY pads to the SoC UART0 (as in SDK pinmux).
    HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL = PIOC_PY07_FUNC_CTL_SOC_PY_07;
    HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL = PIOC_PY06_FUNC_CTL_SOC_PY_06;
    WheelLegMPC mpc;
    wheelleg_mpc_init(&mpc);
    HilRequest q;
    HilReply r;
    uint8_t *buf=(uint8_t *)&q;
    size_t used=0;
    for (;;) {
        if(uart_receive_byte(BOARD_CONSOLE_UART_BASE,buf+used)!=status_success) continue;
        ++used;
        while(used>=4 && q.magic!=HIL_REQ) {
            --used;
            memmove(buf,buf+1,used);
        }
        if(used!=sizeof(q)) continue;
        if(!hil_process(&mpc,&q,&r)) {
            --used;
            memmove(buf,buf+1,used);
            continue;
        }
        used=0;
        for(size_t i=0;i<sizeof(r);++i)
            uart_send_byte(BOARD_CONSOLE_UART_BASE,((uint8_t *)&r)[i]);
    }
}
