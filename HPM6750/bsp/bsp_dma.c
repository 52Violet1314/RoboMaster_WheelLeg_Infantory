/*
 * DMA BSP 实现（HPM6750 HDMA，8 通道）
 */

#include "bsp_dma.h"

#include "board.h"

typedef struct {
    Bsp_Dma_Cb_t cb;
    void        *user;
    bool         used;
} Bsp_Dma_Slot_t;

static Bsp_Dma_Slot_t s_Dma_Slots[BSP_DMA_CH_COUNT];
static bool           s_Dma_Inited;

/* ------------------------------------------------------------------------ *
 * 硬件抽象
 * ------------------------------------------------------------------------ */
static void Bsp_Dma_Hw_Init(void)
{
    if (s_Dma_Inited) {
        return;
    }

    /* HDMA 时钟已在 board_init_clock() 里入组，这里只做复位与清状态 */
    dma_reset(BOARD_APP_DMA0);
    dma_clear_irq_status(BOARD_APP_DMA0, 0xFFFFFFFFUL);
    intc_m_enable_irq_with_priority(BOARD_APP_DMA0_IRQ, 2U);

    s_Dma_Inited = true;
}

static void Bsp_Dma_Isr_Dispatch(void)
{
    DMA_Type *dma = BOARD_APP_DMA0;

    for (uint8_t ch = 0U; ch < BSP_DMA_CH_COUNT; ch++) {
        uint32_t st = dma_check_transfer_status(dma, ch);
        uint32_t events = 0U;

        if (st == 0U) {
            continue;
        }
        if ((st & DMA_CHANNEL_STATUS_TC) != 0U) {
            events |= BSP_DMA_EV_TC;
        }
        if ((st & DMA_CHANNEL_STATUS_ERROR) != 0U) {
            events |= BSP_DMA_EV_ERROR;
        }
        if ((st & DMA_CHANNEL_STATUS_ABORT) != 0U) {
            events |= BSP_DMA_EV_ABORT;
        }

        if (s_Dma_Slots[ch].used && (s_Dma_Slots[ch].cb != NULL)) {
            s_Dma_Slots[ch].cb(ch, events, s_Dma_Slots[ch].user);
        }
    }
}

/* HDMA 的强定义中断入口：整个工程只有这一份 */
SDK_DECLARE_EXT_ISR_M(IRQn_HDMA, Bsp_Dma_Isr)
void Bsp_Dma_Isr(void)
{
    Bsp_Dma_Isr_Dispatch();
}

/* ------------------------------------------------------------------------ *
 * API
 * ------------------------------------------------------------------------ */
Bsp_Status_t Bsp_Dma_Attach(uint8_t ch, Bsp_Dma_Cb_t cb, void *user)
{
    if ((ch >= BSP_DMA_CH_COUNT) || (cb == NULL)) {
        return BSP_ERR_PARAM;
    }

    Bsp_Dma_Hw_Init();

    BSP_ENTER_CRITICAL();
    s_Dma_Slots[ch].cb = cb;
    s_Dma_Slots[ch].user = user;
    s_Dma_Slots[ch].used = true;
    BSP_EXIT_CRITICAL();

    return BSP_OK;
}

Bsp_Status_t Bsp_Dma_Detach(uint8_t ch)
{
    if (ch >= BSP_DMA_CH_COUNT) {
        return BSP_ERR_PARAM;
    }

    Bsp_Dma_Stop(ch);

    BSP_ENTER_CRITICAL();
    s_Dma_Slots[ch].cb = NULL;
    s_Dma_Slots[ch].user = NULL;
    s_Dma_Slots[ch].used = false;
    BSP_EXIT_CRITICAL();

    return BSP_OK;
}

static void Bsp_Dma_Fill_Common(dma_handshake_config_t *cfg, uint8_t ch, uint32_t len)
{
    dma_default_handshake_config(BOARD_APP_DMA0, cfg);
    cfg->ch_index = ch;
    cfg->data_width = DMA_TRANSFER_WIDTH_BYTE;
    cfg->size_in_byte = len;
}

Bsp_Status_t Bsp_Dma_Mem_To_Periph(uint8_t ch, const void *src, volatile void *dst_reg,
                                   uint32_t len, uint8_t dmamux_src)
{
    dma_handshake_config_t cfg;

    if ((ch >= BSP_DMA_CH_COUNT) || (src == NULL) || (dst_reg == NULL) || (len == 0U)) {
        return BSP_ERR_PARAM;
    }

    Bsp_Dma_Hw_Init();
    Bsp_Dma_Stop(ch);

    Bsp_Dma_Fill_Common(&cfg, ch, len);
    cfg.src = (uint32_t) (uintptr_t) src;
    cfg.src_fixed = false;
    cfg.dst = (uint32_t) (uintptr_t) dst_reg;
    cfg.dst_fixed = true;

    dmamux_config(BOARD_APP_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(BOARD_APP_DMA0, ch), dmamux_src, true);
    dma_enable_channel_interrupt(BOARD_APP_DMA0, ch, DMA_INTERRUPT_MASK_ALL);

    return (dma_setup_handshake(BOARD_APP_DMA0, &cfg, true) == status_success)
           ? BSP_OK : BSP_ERR_IO;
}

Bsp_Status_t Bsp_Dma_Periph_To_Mem(uint8_t ch, volatile const void *src_reg, void *dst,
                                   uint32_t len, uint8_t dmamux_src)
{
    dma_handshake_config_t cfg;

    if ((ch >= BSP_DMA_CH_COUNT) || (src_reg == NULL) || (dst == NULL) || (len == 0U)) {
        return BSP_ERR_PARAM;
    }

    Bsp_Dma_Hw_Init();
    Bsp_Dma_Stop(ch);

    Bsp_Dma_Fill_Common(&cfg, ch, len);
    cfg.src = (uint32_t) (uintptr_t) src_reg;
    cfg.src_fixed = true;
    cfg.dst = (uint32_t) (uintptr_t) dst;
    cfg.dst_fixed = false;

    dmamux_config(BOARD_APP_DMAMUX, DMA_SOC_CHN_TO_DMAMUX_CHN(BOARD_APP_DMA0, ch), dmamux_src, true);
    dma_enable_channel_interrupt(BOARD_APP_DMA0, ch, DMA_INTERRUPT_MASK_ALL);

    return (dma_setup_handshake(BOARD_APP_DMA0, &cfg, true) == status_success)
           ? BSP_OK : BSP_ERR_IO;
}

void Bsp_Dma_Stop(uint8_t ch)
{
    if (ch >= BSP_DMA_CH_COUNT) {
        return;
    }

    dma_disable_channel(BOARD_APP_DMA0, ch);
    dma_clear_transfer_status(BOARD_APP_DMA0, ch);
}

uint32_t Bsp_Dma_Remaining(uint8_t ch)
{
    if (ch >= BSP_DMA_CH_COUNT) {
        return 0U;
    }

    return dma_get_remaining_transfer_size(BOARD_APP_DMA0, ch);
}

bool Bsp_Dma_Busy(uint8_t ch)
{
    if (ch >= BSP_DMA_CH_COUNT) {
        return false;
    }

    return dma_channel_is_enable(BOARD_APP_DMA0, ch);
}
