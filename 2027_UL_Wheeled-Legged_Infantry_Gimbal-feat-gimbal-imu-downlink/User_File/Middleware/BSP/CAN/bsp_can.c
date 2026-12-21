/**
 ******************************************************************************
 * @file    bsp_can.c
 * @brief   板级支持包：CAN 总线驱动实现
 * @details 提供接收回调分发、插入队列和多 ID 周期缓冲。
 * @author  zzm
 * @date    2026-05-18
 * @version v2.1
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_can.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "board_can_config.h"

#include <string.h>

#ifndef H7_CAN1_EXTENDED
#define H7_CAN1_EXTENDED 0
#endif
#ifndef H7_CAN2_EXTENDED
#define H7_CAN2_EXTENDED 0
#endif
#ifndef H7_CAN3_EXTENDED
#define H7_CAN3_EXTENDED 0
#endif

/* Private macros ------------------------------------------------------------*/

/** 最多允许注册的接收回调数量。 */
#define MAX_CAN_CALLBACKS  (16)

/** 周期发送槽总数；每个不同的 (FDCAN, CAN ID) 占用一个槽。 */
#define CAN_TX_SLOT_COUNT  (32)

/** 插入发送队列能够缓存的消息数量。 */
#define CAN_TX_QUEUE_DEPTH (16)
#define CAN_BUS_COUNT (3)
#define CAN_TX_QUEUE_WORDS (CAN_TX_QUEUE_DEPTH * ((sizeof(Struct_CAN_Tx_Msg) + 3U) / 4U))

/* Private types -------------------------------------------------------------*/

/**
 * @brief 一项 CAN 接收回调注册记录。
 * @note hfdcan、帧类型和 ID 共同组成唯一键。
 */
typedef struct
{
    uint32_t ID;                 /*!< 要监听的 ID。 */
    Enum_CAN_Id_Type id_type;
    FDCAN_HandleTypeDef *hfdcan; /*!< 要监听的 FDCAN 总线。 */
    CAN_RxCallback_t func;       /*!< 收到匹配报文时调用的函数。 */
    uint8_t is_used;             /*!< 该注册项是否已经启用。 */
    void *context;               /*!< 原样传回回调的设备实例或用户数据。 */
} CAN_CallbackEntry_t;

/**
 * @brief 一个周期发送槽。
 * @note 普通槽按 (FDCAN, 帧类型, ID)，owner 槽按 (FDCAN, 帧类型, owner)。
 */
typedef struct
{
    Struct_CAN_Tx_Msg message; /*!< 当前键最近一次发布的完整消息。 */
    const void *owner;         /*!< NULL 使用 ID 键，否则使用固定设备所有者键。 */
    uint32_t version;          /*!< 发布版本；每次更新消息时递增。 */
    uint32_t sent_version;     /*!< 最近一次成功写入硬件 FIFO 的版本。 */
    uint8_t is_used;           /*!< 该槽是否已经分配给某个发送键。 */
} Struct_CAN_Tx_Slot;

/* Private variables ---------------------------------------------------------*/

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

static CAN_CallbackEntry_t Can_RxCallbacks[MAX_CAN_CALLBACKS];
static Struct_CAN_Tx_Slot Can_TxSlots[CAN_TX_SLOT_COUNT];
static uint16_t Can_TxRoundRobin;

static osMessageQueueId_t Can_TxQueue[CAN_BUS_COUNT];
static StaticQueue_t Can_TxQueueControl[CAN_BUS_COUNT];
static uint32_t Can_TxQueueStorage[CAN_BUS_COUNT][CAN_TX_QUEUE_WORDS];
static Struct_CAN_Tx_Msg Can_TxPendingMessage[CAN_BUS_COUNT];
static uint8_t Can_TxPending[CAN_BUS_COUNT];
static Struct_CAN_Tx_Stats Can_TxStats;
static Struct_CAN_Bus_Stats Can_BusStats[CAN_BUS_COUNT];
static volatile uint8_t Can_BusReady[CAN_BUS_COUNT];
static volatile uint8_t Can_RecoveryRequested[CAN_BUS_COUNT];
static volatile uint32_t Can_RecoveryGeneration[CAN_BUS_COUNT];
static uint32_t Can_LastRecoveryAttemptMs[CAN_BUS_COUNT];
static uint8_t Can_RecoveryAttempted[CAN_BUS_COUNT];

static void BSP_CAN_SaturatingIncrement(uint32_t *counter)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (*counter != UINT32_MAX)
    {
        (*counter)++;
    }
    __DMB();
    __set_PRIMASK(primask);
}

/* Private function declarations ---------------------------------------------*/

static bool BSP_CAN_HandleIsValid(FDCAN_HandleTypeDef *hfdcan);
static uint8_t BSP_CAN_BusIndex(FDCAN_HandleTypeDef *hfdcan);
static bool BSP_CAN_MessageIsValid(const Struct_CAN_Tx_Msg *message);
static uint32_t BSP_CAN_EnterCritical(void);
static void BSP_CAN_ExitCritical(uint32_t primask);
static bool BSP_CAN_ConfigBus(FDCAN_HandleTypeDef* hfdcan);
static bool BSP_CAN_SendMsg(const Struct_CAN_Tx_Msg *message);

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 判断 FDCAN 句柄是否属于 BSP 管理的三条总线。
 * @param hfdcan 待检查的 FDCAN 句柄。
 * @return true 是有效句柄；false 不是有效句柄。
 */
static bool BSP_CAN_HandleIsValid(FDCAN_HandleTypeDef *hfdcan)
{
    return hfdcan == &hfdcan1 ||
           hfdcan == &hfdcan2 ||
           hfdcan == &hfdcan3;
}

static uint8_t BSP_CAN_BusIndex(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1) return 0U;
    if (hfdcan == &hfdcan2) return 1U;
    return 2U;
}

bool BSP_CAN_ExtendedEnabled(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == &hfdcan1) return H7_CAN1_EXTENDED != 0;
    if (hfdcan == &hfdcan2) return H7_CAN2_EXTENDED != 0;
    if (hfdcan == &hfdcan3) return H7_CAN3_EXTENDED != 0;
    return false;
}

static bool BSP_CAN_IdIsValid(FDCAN_HandleTypeDef *hfdcan,
                              uint32_t id, Enum_CAN_Id_Type id_type)
{
    if (!BSP_CAN_HandleIsValid(hfdcan)) return false;
    if (id_type == CAN_ID_STANDARD) return id <= 0x7FFU;
    return id_type == CAN_ID_EXTENDED && id <= 0x1FFFFFFFU &&
           BSP_CAN_ExtendedEnabled(hfdcan);
}

/**
 * @brief 检查发送消息是否满足当前 Classic CAN 发送接口的要求。
 * @param message 待检查的发送消息。
 * @return true 消息有效；false 消息为空、总线无效、ID 越界或长度无效。
 */
static bool BSP_CAN_MessageIsValid(const Struct_CAN_Tx_Msg *message)
{
    return message != NULL &&
           BSP_CAN_IdIsValid(message->hfdcan, message->id, message->id_type) &&
           message->len > 0 &&
           message->len <= FDCAN_MAX_PAYLOAD;
}

/**
 * @brief 关闭中断并进入用于保护 CAN 共享数据的临界区。
 * @return 进入临界区前的 PRIMASK，用于恢复原来的中断状态。
 * @note 必须与 BSP_CAN_ExitCritical 成对调用。
 */
static uint32_t BSP_CAN_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    __DMB();
    return primask;
}

/**
 * @brief 退出临界区，并恢复进入前的中断状态。
 * @param primask BSP_CAN_EnterCritical 返回的原始 PRIMASK。
 */
static void BSP_CAN_ExitCritical(uint32_t primask)
{
    __DMB();
    if (primask == 0)
    {
        __enable_irq();
    }
}

/**
 * @brief 配置并启动一条 FDCAN 总线的接收功能。
 * @param hfdcan 要配置的 FDCAN 总线句柄。
 * @details 云台板CAN2的拨弹反馈进入FIFO1，其余标准数据帧进入FIFO0。
 *          仅开启扩展帧的总线接收扩展数据帧，启用对应新消息中断并启动外设。
 */
static bool BSP_CAN_ConfigBus(FDCAN_HandleTypeDef* hfdcan)
{
    FDCAN_FilterTypeDef filter = {0};
    uint32_t notifications = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
                             FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING |
                             FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR |
                             FDCAN_IT_RAM_ACCESS_FAILURE | FDCAN_IT_RAM_WATCHDOG | FDCAN_IT_RESERVED_ADDRESS_ACCESS |
                             FDCAN_IT_ERROR_LOGGING_OVERFLOW;

#if H7_GIMBAL_RATE_INPUT
    if (hfdcan == &hfdcan2)
    {
        // 精确过滤器优先，后续全放行过滤器继续承接其余标准帧。
        filter.IdType = FDCAN_STANDARD_ID;
        filter.FilterIndex = 0U;
        filter.FilterType = FDCAN_FILTER_DUAL;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
        filter.FilterID1 = BOARD_GIMBAL_LOADER_FEEDBACK_ID;
        filter.FilterID2 = BOARD_GIMBAL_YAW_FEEDBACK_ID;
        if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
        {
            return false;
        }
        filter.FilterIndex = 1U;
        notifications |= FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL | FDCAN_IT_RX_FIFO1_MESSAGE_LOST;
    }
#endif

    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x000;
    filter.FilterID2 = 0x000;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_REJECT,
                                     BSP_CAN_ExtendedEnabled(hfdcan) ? FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_ActivateNotification(hfdcan,
                                       notifications,
                                       0) != HAL_OK ||
        HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        return false;
    }
    return true;
}

/**
 * @brief 初始化 CAN BSP 使用的软件资源并启动三条 FDCAN 总线。
 * @details 清空周期发送槽和待重试插入消息，复位轮询位置，
 *          并在首次调用时创建插入发送队列。
 * @note 消息队列创建失败时调用 Error_Handler。
 */
void BSP_CAN_ConfigInit(void)
{
    uint8_t bus;
    memset(Can_TxSlots, 0, sizeof(Can_TxSlots));
    Can_TxRoundRobin = 0;
    memset(Can_TxPendingMessage, 0, sizeof(Can_TxPendingMessage));
    memset(Can_TxPending, 0, sizeof(Can_TxPending));
    memset(&Can_TxStats, 0, sizeof(Can_TxStats));

    for (bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        if (Can_TxQueue[bus] == NULL)
        {
            const osMessageQueueAttr_t attr = {
                .cb_mem = &Can_TxQueueControl[bus],
                .cb_size = sizeof(Can_TxQueueControl[bus]),
                .mq_mem = Can_TxQueueStorage[bus],
                .mq_size = sizeof(Can_TxQueueStorage[bus])
            };
            Can_TxQueue[bus] = osMessageQueueNew(CAN_TX_QUEUE_DEPTH,
                                                 sizeof(Struct_CAN_Tx_Msg),
                                                 &attr);
        }
        if (Can_TxQueue[bus] == NULL)
        {
            Error_Handler();
        }
    }

    FDCAN_HandleTypeDef* const buses[CAN_BUS_COUNT] = {&hfdcan1, &hfdcan2, &hfdcan3};
    memset(Can_BusStats, 0, sizeof(Can_BusStats));
    for (bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        Can_RecoveryRequested[bus] = 0U;
        Can_RecoveryAttempted[bus] = 0U;
        Can_RecoveryGeneration[bus] = 0U;
        Can_BusReady[bus] = BSP_CAN_ConfigBus(buses[bus]);
        if (Can_BusReady[bus] == 0U)
        {
            Error_Handler();
        }
    }
}

/**
 * @brief 按 (FDCAN 句柄, CAN ID) 注册接收回调。
 * @param can_id 要监听的标准帧 ID。
 * @param hfdcan 要监听的 FDCAN 总线句柄。
 * @param callback 收到匹配报文时调用的函数。
 * @param context 原样传回 callback 的设备实例或用户数据。
 * @return true 注册成功；false 注册表已满或相同键已经存在。
 * @note 注册过程在临界区内完成，可以避免接收中断看到尚未填写完整的表项。
 */
bool BSP_CAN_RegisterCallback(uint32_t can_id,
                              FDCAN_HandleTypeDef *hfdcan,
                              CAN_RxCallback_t callback,
                              void *context)
{
    return BSP_CAN_RegisterCallbackEx(can_id, CAN_ID_STANDARD, hfdcan, callback, context);
}

bool BSP_CAN_RegisterCallbackEx(uint32_t can_id, Enum_CAN_Id_Type id_type,
                                FDCAN_HandleTypeDef *hfdcan,
                                CAN_RxCallback_t callback, void *context)
{
    uint32_t primask;
    uint16_t index;
    int16_t free_index = -1;

    if (callback == NULL || !BSP_CAN_IdIsValid(hfdcan, can_id, id_type)) return false;
    primask = BSP_CAN_EnterCritical();
    for (index = 0; index < MAX_CAN_CALLBACKS; index++)
    {
        if (Can_RxCallbacks[index].is_used != 0)
        {
            if (Can_RxCallbacks[index].hfdcan == hfdcan &&
                Can_RxCallbacks[index].ID == can_id &&
                Can_RxCallbacks[index].id_type == id_type)
            {
                BSP_CAN_ExitCritical(primask);
                return false;
            }
        }
        else if (free_index < 0)
        {
            free_index = (int16_t)index;
        }
    }

    if (free_index < 0)
    {
        BSP_CAN_ExitCritical(primask);
        return false;
    }

    index = (uint16_t)free_index;
    Can_RxCallbacks[index].ID = can_id;
    Can_RxCallbacks[index].id_type = id_type;
    Can_RxCallbacks[index].hfdcan = hfdcan;
    Can_RxCallbacks[index].func = callback;
    Can_RxCallbacks[index].context = context;

    /* 最后启用表项，保证接收中断只会读取已经填写完整的内容。 */
    Can_RxCallbacks[index].is_used = 1;

    BSP_CAN_ExitCritical(primask);
    return true;
}

void BSP_CAN_UnregisterCallbackEx(uint32_t can_id, Enum_CAN_Id_Type id_type,
                                  FDCAN_HandleTypeDef *hfdcan, void *context)
{
    const uint32_t primask = BSP_CAN_EnterCritical();
    for (uint16_t index = 0; index < MAX_CAN_CALLBACKS; ++index)
    {
        CAN_CallbackEntry_t *entry = &Can_RxCallbacks[index];
        if (entry->is_used && entry->hfdcan == hfdcan && entry->ID == can_id &&
            entry->id_type == id_type && entry->context == context)
        {
            memset(entry, 0, sizeof(*entry));
            break;
        }
    }
    BSP_CAN_ExitCritical(primask);
}

/**
 * @brief 从指定硬件FIFO读取完整帧并分发。
 * @param hfdcan 触发本次中断的 FDCAN 总线句柄。
 * @param fifo FDCAN_RX_FIFO0或FDCAN_RX_FIFO1。
 * @details 函数处理进入时已有的帧，并按完整键分发给已注册回调。
 * @note 用户回调在中断上下文中执行，不应阻塞。
 */
static void BSP_CAN_ReceiveFifo(FDCAN_HandleTypeDef* hfdcan, uint32_t fifo)
{
    if (!BSP_CAN_IsBusReady(hfdcan))
    {
        return;
    }
    FDCAN_RxHeaderTypeDef rx_header;
    /* 当前 HAL 按 DLC 表复制，Classic DLC 9..15 也可能复制 12..64 字节。
     * 必须先容纳 HAL 的最大写入，再按 Classic 语义向设备层提供最多 8 字节。 */
    uint8_t rx_data[64];
    uint32_t rx_length;
    uint16_t index;

    /* 只处理进入 ISR 时已有的帧，持续流量不能无限延长中断。 */
    uint32_t remaining = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo);
    while (remaining-- > 0)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan,
                                   fifo,
                                   &rx_header,
                                   rx_data) != HAL_OK)
        {
            break;
        }

        const Enum_CAN_Id_Type id_type = rx_header.IdType == FDCAN_STANDARD_ID ?
                                          CAN_ID_STANDARD : CAN_ID_EXTENDED;
        if ((rx_header.IdType != FDCAN_STANDARD_ID && rx_header.IdType != FDCAN_EXTENDED_ID) ||
            !BSP_CAN_IdIsValid(hfdcan, rx_header.Identifier, id_type) ||
            rx_header.RxFrameType != FDCAN_DATA_FRAME ||
            rx_header.FDFormat != FDCAN_CLASSIC_CAN)
        {
            continue;
        }
        rx_length = rx_header.DataLength <= FDCAN_MAX_PAYLOAD ?
                    rx_header.DataLength : FDCAN_MAX_PAYLOAD;

        for (index = 0; index < MAX_CAN_CALLBACKS; index++)
        {
            if (Can_RxCallbacks[index].is_used != 0 &&
                Can_RxCallbacks[index].hfdcan == hfdcan &&
                Can_RxCallbacks[index].ID == rx_header.Identifier &&
                Can_RxCallbacks[index].id_type == id_type)
            {
                Can_RxCallbacks[index].func(hfdcan,
                                            rx_header.Identifier,
                                            rx_data,
                                            rx_length,
                                            Can_RxCallbacks[index].context);
                break;
            }
        }
    }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs)
{
    if (!BSP_CAN_HandleIsValid(hfdcan))
    {
        return;
    }
    Struct_CAN_Bus_Stats* stats = &Can_BusStats[BSP_CAN_BusIndex(hfdcan)];
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_FULL) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->rx_fifo0_full_count);
    }
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->rx_fifo0_lost_count);
    }
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
    {
        BSP_CAN_ReceiveFifo(hfdcan, FDCAN_RX_FIFO0);
    }
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo1ITs)
{
    if (hfdcan != &hfdcan2)
    {
        return;
    }
    Struct_CAN_Bus_Stats* stats = &Can_BusStats[BSP_CAN_BusIndex(hfdcan)];
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_FULL) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->rx_fifo1_full_count);
    }
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->rx_fifo1_lost_count);
    }
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0U)
    {
        BSP_CAN_ReceiveFifo(hfdcan, FDCAN_RX_FIFO1);
    }
}

/**
 * @brief 将一帧消息复制到插入发送队列。
 * @param tx_msg 要提交的完整 CAN 消息。
 * @return true 入队成功；false 消息无效、队列未创建或队列已满。
 * @note 超时时间为零，本函数不会等待空闲队列位置。
 */
bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *tx_msg)
{
    if (!BSP_CAN_MessageIsValid(tx_msg))
    {
        return false;
    }
    const uint8_t bus = BSP_CAN_BusIndex(tx_msg->hfdcan);
    if (Can_TxQueue[bus] == NULL)
    {
        return false;
    }
    if (osMessageQueuePut(Can_TxQueue[bus], tx_msg, 0, 0) != osOK)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.submit_queue_full_count);
        BSP_CAN_SaturatingIncrement(&Can_BusStats[bus].submit_queue_full_count);
        return false;
    }
    return true;
}

/**
 * @brief 发布某个 (FDCAN 句柄, CAN ID) 的最新周期发送数据。
 * @param tx_msg 要发布的完整 CAN 消息。
 * @return true 已更新已有槽或分配新槽；false 消息无效或周期槽已满。
 * @details 先查找键完全相同的槽；没有匹配项时自动使用第一个空槽。
 *          对同一键再次调用会覆盖旧数据并递增版本号，因此发送任务取到的
 *          总是该键尚未发送的最新完整消息，不需要设备层管理槽号。
 */
static bool BSP_CAN_Perform(const Struct_CAN_Tx_Msg *tx_msg, const void *owner)
{
    Struct_CAN_Tx_Slot *slot;
    uint32_t primask;
    uint16_t index;
    int16_t slot_index = -1;
    int16_t free_index = -1;

    if (!BSP_CAN_MessageIsValid(tx_msg))
    {
        return false;
    }

    primask = BSP_CAN_EnterCritical();

    /* 同时寻找精确匹配槽和第一个可分配的空槽。 */
    for (index = 0; index < CAN_TX_SLOT_COUNT; index++)
    {
        if (Can_TxSlots[index].is_used != 0)
        {
            if (Can_TxSlots[index].message.hfdcan == tx_msg->hfdcan &&
                Can_TxSlots[index].message.id_type == tx_msg->id_type &&
                Can_TxSlots[index].owner == owner &&
                (owner != NULL || Can_TxSlots[index].message.id == tx_msg->id))
            {
                slot_index = (int16_t)index;
                break;
            }
        }
        else if (free_index < 0)
        {
            free_index = (int16_t)index;
        }
    }

    /* 尚未为该键分配槽时，自动占用第一个空槽。 */
    if (slot_index < 0)
    {
        slot_index = free_index;
    }

    if (slot_index < 0)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.periodic_slot_full_count);
        BSP_CAN_SaturatingIncrement(&Can_BusStats[BSP_CAN_BusIndex(tx_msg->hfdcan)].periodic_slot_full_count);
        BSP_CAN_ExitCritical(primask);
        return false;
    }

    slot = &Can_TxSlots[slot_index];
    /* 原位替换整帧，owner 槽切换模式时不会遗留旧 ID 的待发送目标。 */
    slot->message = *tx_msg;
    memset(&slot->message.data[tx_msg->len], 0, FDCAN_MAX_PAYLOAD - tx_msg->len);
    slot->owner = owner;
    slot->version++;
    /* 新槽最后再标记为可用，避免消费者看到尚未初始化完整的槽。 */
    slot->is_used = 1;

    BSP_CAN_ExitCritical(primask);
    return true;
}

bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *tx_msg)
{
    return BSP_CAN_Perform(tx_msg, NULL);
}

bool CAN_Tx_PerformOwned(const Struct_CAN_Tx_Msg *tx_msg, const void *owner)
{
    return owner != NULL && BSP_CAN_Perform(tx_msg, owner);
}

/**
 * @brief 尝试把一帧消息写入对应 FDCAN 的硬件发送 FIFO。
 * @param message 要发送的完整 CAN 消息。
 * @return true HAL 已接受该消息；false 消息无效、FIFO 已满或 HAL 写入失败。
 * @note 返回 true 表示消息已经进入硬件发送 FIFO，不表示对端已经收到。
 */
static bool BSP_CAN_SendMsg(const Struct_CAN_Tx_Msg *message)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};

    if (!BSP_CAN_MessageIsValid(message))
    {
        return false;
    }
    if (!BSP_CAN_IsBusReady(message->hfdcan))
    {
        return false;
    }
    Struct_CAN_Bus_Stats* stats = &Can_BusStats[BSP_CAN_BusIndex(message->hfdcan)];
    if (HAL_FDCAN_GetTxFifoFreeLevel(message->hfdcan) == 0)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.hardware_fifo_full_count);
        BSP_CAN_SaturatingIncrement(&stats->hardware_fifo_full_count);
        return false;
    }

    tx_header.Identifier = message->id;
    tx_header.IdType = message->id_type == CAN_ID_STANDARD ? FDCAN_STANDARD_ID : FDCAN_EXTENDED_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = message->len;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    if (HAL_FDCAN_AddMessageToTxFifoQ(message->hfdcan,
                                      &tx_header,
                                      message->data) != HAL_OK)
    {
        BSP_CAN_SaturatingIncrement(&Can_TxStats.hal_send_error_count);
        BSP_CAN_SaturatingIncrement(&stats->hal_send_error_count);
        stats->last_hal_error = HAL_FDCAN_GetError(message->hfdcan);
        if (HAL_FDCAN_GetState(message->hfdcan) != HAL_FDCAN_STATE_BUSY)
        {
            const uint8_t bus = BSP_CAN_BusIndex(message->hfdcan);
            Can_BusReady[bus] = 0U;
            Can_RecoveryRequested[bus] = 1U;
        }
        return false;
    }
    return true;
}

void BSP_CAN_GetTxStats(Struct_CAN_Tx_Stats *stats)
{
    uint32_t primask;
    if (stats == NULL)
    {
        return;
    }
    primask = BSP_CAN_EnterCritical();
    *stats = Can_TxStats;
    BSP_CAN_ExitCritical(primask);
}

/**
 * @brief 每条总线最多发送一帧插入消息。
 * @details 每条总线各自保留一帧待重试消息；失败不阻塞其他总线。
 * @note 只能由同一个 CAN 发送任务调用，不支持并发或重入。
 */
void BSP_CAN_SendAsync(void)
{
    uint8_t bus;
    for (bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        if (Can_TxPending[bus] == 0U)
        {
            if (osMessageQueueGet(Can_TxQueue[bus],
                                  &Can_TxPendingMessage[bus],
                                  NULL,
                                  0) != osOK)
            {
                continue;
            }
            Can_TxPending[bus] = 1U;
        }
        if (BSP_CAN_SendMsg(&Can_TxPendingMessage[bus]))
        {
            Can_TxPending[bus] = 0U;
        }
    }
}

/**
 * @brief 轮询周期槽，并发送每个槽尚未处理的最新版本。
 * @return true 所有待处理槽均已成功写入硬件 FIFO，或没有待处理数据；
 *         false 至少有一个待处理槽本轮发送失败。
 * @details 每轮从上次结束位置继续扫描，避免低下标槽长期优先。发送前在临界区
 *          内复制消息和版本，提交前重新校验版本；版本校验与非阻塞 HAL 提交
 *          在同一短临界区完成，防止安全覆盖后仍提交旧快照。
 */
bool BSP_CAN_SendPer(void)
{
    Struct_CAN_Tx_Msg message;
    Struct_CAN_Tx_Slot *slot;
    uint32_t sending_version = 0;
    uint32_t primask;
    uint16_t start_index = Can_TxRoundRobin;
    uint16_t scan_count;
    uint16_t slot_index;
    uint8_t pending;
    bool result = true;

    for (scan_count = 0; scan_count < CAN_TX_SLOT_COUNT; scan_count++)
    {
        slot_index = (uint16_t)((start_index + scan_count) % CAN_TX_SLOT_COUNT);

        /* 先复制快照；提交时重新核对版本，拒绝已被覆盖的快照。 */
        primask = BSP_CAN_EnterCritical();
        slot = &Can_TxSlots[slot_index];
        pending = slot->is_used != 0 &&
                  slot->version != slot->sent_version;

        if (pending != 0)
        {
            message = slot->message;
            sending_version = slot->version;
        }
        BSP_CAN_ExitCritical(primask);

        if (pending == 0)
        {
            continue;
        }

        primask = BSP_CAN_EnterCritical();
        /* 检查版本到非阻塞 HAL 提交不可被新目标打断，尤其是模式切换/安全覆盖。 */
        if (slot->version != sending_version)
        {
            BSP_CAN_ExitCritical(primask);
            result = false;
            continue;
        }
        if (!BSP_CAN_SendMsg(&message))
        {
            BSP_CAN_ExitCritical(primask);
            result = false;
            continue;
        }

        /* 本次快照已进入硬件 FIFO。 */
        Can_TxSlots[slot_index].sent_version = sending_version;
        BSP_CAN_ExitCritical(primask);

        Can_TxRoundRobin =
            (uint16_t)((slot_index + 1) % CAN_TX_SLOT_COUNT);
    }

    return result;
}

bool BSP_CAN_IsBusReady(FDCAN_HandleTypeDef* hfdcan)
{
    return BSP_CAN_HandleIsValid(hfdcan) && Can_BusReady[BSP_CAN_BusIndex(hfdcan)] != 0U;
}

uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef* hfdcan)
{
    return BSP_CAN_HandleIsValid(hfdcan) ? Can_RecoveryGeneration[BSP_CAN_BusIndex(hfdcan)] : 0U;
}

void BSP_CAN_GetBusStats(FDCAN_HandleTypeDef* hfdcan, Struct_CAN_Bus_Stats* stats)
{
    if (stats == NULL)
    {
        return;
    }
    const uint32_t primask = BSP_CAN_EnterCritical();
    if (BSP_CAN_HandleIsValid(hfdcan))
    {
        *stats = Can_BusStats[BSP_CAN_BusIndex(hfdcan)];
    }
    else
    {
        memset(stats, 0, sizeof(*stats));
    }
    BSP_CAN_ExitCritical(primask);
}

static void BSP_CAN_RequestRecovery(uint8_t bus)
{
    Can_BusReady[bus] = 0U;
    Can_RecoveryRequested[bus] = 1U;
}

static bool BSP_CAN_CaptureFault(FDCAN_HandleTypeDef* hfdcan, FDCAN_ProtocolStatusTypeDef* status)
{
    Struct_CAN_Bus_Stats* stats = &Can_BusStats[BSP_CAN_BusIndex(hfdcan)];
    // 每个回调只读一次PSR，读取后LEC/DLEC会变为未变化状态7。
    if (HAL_FDCAN_GetProtocolStatus(hfdcan, status) != HAL_OK)
    {
        return false;
    }
    if (status->LastErrorCode > 0U && status->LastErrorCode < 7U)
    {
        stats->last_error_code = status->LastErrorCode;
    }
    if (status->DataLastErrorCode > 0U && status->DataLastErrorCode < 7U)
    {
        stats->last_data_error_code = status->DataLastErrorCode;
    }
    stats->warning = status->Warning;
    stats->error_passive = status->ErrorPassive;
    stats->bus_off = status->BusOff;
    FDCAN_ErrorCountersTypeDef counters = {0};
    if (HAL_FDCAN_GetErrorCounters(hfdcan, &counters) == HAL_OK)
    {
        stats->tx_error_count = counters.TxErrorCnt;
        stats->rx_error_count = counters.RxErrorCnt;
        stats->rx_error_passive = counters.RxErrorPassive;
    }
    if (status->Warning != 0U || status->ErrorPassive != 0U || status->BusOff != 0U ||
        (status->LastErrorCode > 0U && status->LastErrorCode < 7U) ||
        (status->DataLastErrorCode > 0U && status->DataLastErrorCode < 7U) ||
        HAL_FDCAN_GetError(hfdcan) != HAL_FDCAN_ERROR_NONE)
    {
        stats->last_fault_tick_ms = HAL_GetTick();
    }
    return true;
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef* hfdcan, uint32_t interrupts)
{
    if (!BSP_CAN_HandleIsValid(hfdcan))
    {
        return;
    }
    const uint8_t bus = BSP_CAN_BusIndex(hfdcan);
    Struct_CAN_Bus_Stats* stats = &Can_BusStats[bus];
    FDCAN_ProtocolStatusTypeDef status = {0};
    if (!BSP_CAN_CaptureFault(hfdcan, &status))
    {
        BSP_CAN_RequestRecovery(bus);
        return;
    }
    if ((interrupts & FDCAN_IT_ERROR_WARNING) != 0U && status.Warning != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->error_warning_count);
    }
    if ((interrupts & FDCAN_IT_ERROR_PASSIVE) != 0U && status.ErrorPassive != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->error_passive_count);
    }
    if ((interrupts & FDCAN_IT_BUS_OFF) != 0U && status.BusOff != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->bus_off_count);
    }
    if (status.BusOff != 0U || status.ErrorPassive != 0U || status.Warning != 0U)
    {
        BSP_CAN_RequestRecovery(bus);
    }
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef* hfdcan)
{
    if (!BSP_CAN_HandleIsValid(hfdcan))
    {
        return;
    }
    const uint8_t bus = BSP_CAN_BusIndex(hfdcan);
    Struct_CAN_Bus_Stats* stats = &Can_BusStats[bus];
    const uint32_t error = HAL_FDCAN_GetError(hfdcan);
    stats->last_hal_error = error;
    FDCAN_ProtocolStatusTypeDef status = {0};
    (void) BSP_CAN_CaptureFault(hfdcan, &status);
    if (error != HAL_FDCAN_ERROR_NONE)
    {
        stats->last_fault_tick_ms = HAL_GetTick();
    }
    if ((error & HAL_FDCAN_ERROR_PROTOCOL_ARBT) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->arbitration_error_count);
    }
    if ((error & HAL_FDCAN_ERROR_PROTOCOL_DATA) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->data_error_count);
    }
    if ((error & HAL_FDCAN_ERROR_LOG_OVERFLOW) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->error_log_overflow_count);
    }
    const uint32_t ram_errors = HAL_FDCAN_ERROR_RAM_ACCESS | HAL_FDCAN_ERROR_RAM_WDG |
                                HAL_FDCAN_ERROR_RESERVED_AREA;
    if ((error & ram_errors) != 0U)
    {
        BSP_CAN_SaturatingIncrement(&stats->ram_error_count);
        BSP_CAN_RequestRecovery(bus);
    }
    // 消费本次HAL错误位，避免后续回调重复统计先前的协议错误。
    hfdcan->ErrorCode = HAL_FDCAN_ERROR_NONE;
}

void BSP_CAN_ServiceRecovery(void)
{
    FDCAN_HandleTypeDef* const buses[CAN_BUS_COUNT] = {&hfdcan1, &hfdcan2, &hfdcan3};
    for (uint8_t bus = 0U; bus < CAN_BUS_COUNT; ++bus)
    {
        const uint32_t now_ms = HAL_GetTick();
        if (Can_RecoveryRequested[bus] == 0U ||
            (Can_RecoveryAttempted[bus] != 0U && now_ms - Can_LastRecoveryAttemptMs[bus] < 100U))
        {
            continue;
        }
        Can_RecoveryAttempted[bus] = 1U;
        Can_LastRecoveryAttemptMs[bus] = now_ms;
        const IRQn_Type irq0 = bus == 0U ? FDCAN1_IT0_IRQn : (bus == 1U ? FDCAN2_IT0_IRQn : FDCAN3_IT0_IRQn);
        const IRQn_Type irq1 = bus == 0U ? FDCAN1_IT1_IRQn : (bus == 1U ? FDCAN2_IT1_IRQn : FDCAN3_IT1_IRQn);
        const uint32_t irq0_enabled = NVIC_GetEnableIRQ(irq0);
        const uint32_t irq1_enabled = NVIC_GetEnableIRQ(irq1);
        HAL_NVIC_DisableIRQ(irq0);
        HAL_NVIC_DisableIRQ(irq1);
        Can_RecoveryRequested[bus] = 0U;
        const bool stopped = HAL_FDCAN_GetState(buses[bus]) != HAL_FDCAN_STATE_BUSY ||
                             HAL_FDCAN_Stop(buses[bus]) == HAL_OK;
        const bool recovered = stopped && HAL_FDCAN_Init(buses[bus]) == HAL_OK &&
                               BSP_CAN_ConfigBus(buses[bus]);
        if (recovered)
        {
            ++Can_RecoveryGeneration[bus];
            BSP_CAN_SaturatingIncrement(&Can_BusStats[bus].recovery_count);
        }
        else
        {
            Can_RecoveryRequested[bus] = 1U;
            BSP_CAN_SaturatingIncrement(&Can_BusStats[bus].recovery_failure_count);
        }
        const uint32_t primask = BSP_CAN_EnterCritical();
        Can_BusReady[bus] = recovered && Can_RecoveryRequested[bus] == 0U;
        BSP_CAN_ExitCritical(primask);
        if (irq0_enabled != 0U)
        {
            HAL_NVIC_EnableIRQ(irq0);
        }
        if (irq1_enabled != 0U)
        {
            HAL_NVIC_EnableIRQ(irq1);
        }
    }
}
