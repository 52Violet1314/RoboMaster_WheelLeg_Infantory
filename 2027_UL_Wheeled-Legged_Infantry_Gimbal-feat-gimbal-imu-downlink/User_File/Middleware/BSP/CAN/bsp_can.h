/**
 ******************************************************************************
 * @file    bsp_can.h
 * @brief   板级支持包：CAN 总线驱动
 * @details
 * 接收方向使用 (FDCAN 句柄, 帧类型, CAN ID) 作为回调注册键。
 * 发送方向保留两条通道：
 * - CAN_Tx_Submit：每条总线各自的插入队列，保持同总线顺序。
 * - CAN_Tx_Perform：周期缓冲，同一 (FDCAN, 帧类型, CAN ID) 只保留最新数据。
 * @author  zzm
 * @date    2026-05-18
 * @version v2.1
 ******************************************************************************
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "fdcan.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/** Classic CAN 单帧允许的最大数据长度。 */
#define FDCAN_MAX_PAYLOAD (8)

/** 零初始化保持原标准帧行为；扩展帧还要求对应 H7_CANx_EXTENDED 开启。 */
typedef enum
{
    CAN_ID_STANDARD = 0,
    CAN_ID_EXTENDED = 1
} Enum_CAN_Id_Type;

/**
 * @brief CAN 接收回调类型。
 * @param hfdcan 实际收到该帧的 FDCAN 句柄。
 * @param id 接收到的 ID，帧类型由注册接口指定。
 * @param data 接收数据，只在本次回调执行期间有效。
 * @param len Classic CAN 数据字节数（0..8），DLC 9..15 按 8 字节处理。
 * @param context 注册时保存的设备实例或用户数据。
 * @note 只分发已注册的 Classic 数据帧，远程帧不进入设备回调。
 * @note 回调运行在 FDCAN 接收中断中，不应阻塞。
 */
typedef void (*CAN_RxCallback_t)(FDCAN_HandleTypeDef *hfdcan,
                                 uint32_t id,
                                 uint8_t *data,
                                 uint32_t len,
                                 void *context);

/**
 * @brief 一帧完整的 Classic CAN 发送数据。
 * @note 队列和周期槽都会复制结构体内容，调用者可以使用局部变量。
 */
typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;     /*!< 目标 FDCAN 总线句柄。 */
    uint32_t id;                     /*!< 标准 11 位或扩展 29 位 ID。 */
    uint8_t data[FDCAN_MAX_PAYLOAD]; /*!< 待发送的数据。 */
    uint8_t len;                     /*!< 有效数据长度，取值范围为 1~8。 */
    Enum_CAN_Id_Type id_type;         /*!< 必须初始化；0 为标准帧，保持旧聚合初始化兼容。 */
} Struct_CAN_Tx_Msg;

typedef struct
{
    uint32_t submit_queue_full_count;  /*!< 命令 FIFO 无空位导致的提交失败次数。 */
    uint32_t periodic_slot_full_count; /*!< 新周期键无可用槽位的次数。 */
    uint32_t hardware_fifo_full_count; /*!< 发送时硬件 Tx FIFO 暂时无空位的次数。 */
    uint32_t hal_send_error_count;     /*!< HAL 拒绝发送且原因不是 FIFO 满的次数。 */
} Struct_CAN_Tx_Stats;

typedef struct
{
    uint32_t submit_queue_full_count;
    uint32_t periodic_slot_full_count;
    uint32_t rx_fifo0_full_count;
    uint32_t rx_fifo0_lost_count;
    uint32_t rx_fifo1_full_count;
    uint32_t rx_fifo1_lost_count;
    uint32_t hardware_fifo_full_count;
    uint32_t hal_send_error_count;
    uint32_t bus_off_count;
    uint32_t error_warning_count;
    uint32_t error_passive_count;
    uint32_t arbitration_error_count;
    uint32_t data_error_count;
    uint32_t ram_error_count;
    uint32_t error_log_overflow_count;
    uint32_t recovery_count;
    uint32_t recovery_failure_count;
    uint32_t last_hal_error;
    uint32_t last_fault_tick_ms;
    uint32_t last_error_code;      /*!< 最近有效LEC，1..6；0表示尚未捕获错误。 */
    uint32_t last_data_error_code; /*!< 最近有效DLEC，1..6；0/7不会覆盖旧错误。 */
    uint32_t tx_error_count;       /*!< 最近故障采样的硬件TEC。 */
    uint32_t rx_error_count;       /*!< 最近故障采样的硬件REC。 */
    uint32_t rx_error_passive;
    uint32_t warning;
    uint32_t error_passive;
    uint32_t bus_off;
} Struct_CAN_Bus_Stats;

/** 原子读取单路硬件故障统计；无效句柄返回全零。 */
void BSP_CAN_GetBusStats(FDCAN_HandleTypeDef* hfdcan, Struct_CAN_Bus_Stats* stats);
/** 待恢复/恢复中/未启动均返回false，调用者不能据此替代设备反馈确认。 */
bool BSP_CAN_IsBusReady(FDCAN_HandleTypeDef* hfdcan);
/** 成功恢复后递增；Device应要求反馈所属代次与当前一致。 */
uint32_t BSP_CAN_GetRecoveryGeneration(FDCAN_HandleTypeDef* hfdcan);
/** 仅由StatusTask调用；每路恢复尝试至少间隔100ms。 */
void BSP_CAN_ServiceRecovery(void);

/**
 * @brief 初始化三条 FDCAN 总线、插入队列和周期发送槽，清除待重试插入消息。
 * @note 应在 RTOS 内核初始化完成后、创建 CAN 发送任务前调用一次。
 */
void BSP_CAN_ConfigInit(void);

/**
 * @brief 注册一个接收回调。
 * @param can_id 要监听的标准帧 ID。
 * @param hfdcan 要监听的 FDCAN 总线句柄。
 * @param callback 收到匹配报文时调用的函数。
 * @param context 回调对应的设备实例或用户数据，BSP 不解析其内容。
 * @return true 注册成功；false 注册表已满或相同键已经注册。
 * @note 注册键是 (hfdcan, can_id)，因此不同总线可以注册相同 ID。
 * @note callback 在 FDCAN 接收中断中执行，不应进行阻塞操作。
 */
bool BSP_CAN_RegisterCallback(uint32_t can_id,
                              FDCAN_HandleTypeDef *hfdcan,
                              CAN_RxCallback_t callback,
                              void *context);

/** 查询构建期开关；无效总线返回 false，不改变运行中的配置。 */
bool BSP_CAN_ExtendedEnabled(FDCAN_HandleTypeDef *hfdcan);

/** 按 (总线, 帧类型, ID) 注册；原接口等同于 STANDARD。 */
bool BSP_CAN_RegisterCallbackEx(uint32_t can_id, Enum_CAN_Id_Type id_type,
                                FDCAN_HandleTypeDef *hfdcan,
                                CAN_RxCallback_t callback, void *context);

/** 初始化失败回滚使用，只移除键和 context 均匹配的注册项。 */
void BSP_CAN_UnregisterCallbackEx(uint32_t can_id, Enum_CAN_Id_Type id_type,
                                  FDCAN_HandleTypeDef *hfdcan, void *context);

/**
 * @brief 把一帧消息插入发送队列。
 * @param tx_msg 要插入队列的完整 CAN 消息。
 * @return true 已成功复制到队列；false 参数无效、队列未创建或队列已满。
 * @note 每次提交都会按本总线队列顺序处理，适合使能、失能、复位、回零等命令。
 * @note 函数会复制消息内容，返回后调用者可以继续修改或释放原变量。
 * @note true 只表示软件 FIFO 接受；不表示 HAL 已写入硬件 FIFO、总线发送、对端接收或设备执行。
 */
bool CAN_Tx_Submit(const Struct_CAN_Tx_Msg *tx_msg);

/**
 * @brief 更新周期发送缓冲。
 * @param tx_msg 要发布的最新周期消息。
 * @return true 已更新或分配周期槽；false 参数无效或周期槽已满。
 * @note BSP 自动按 (hfdcan, id_type, id) 查找或分配槽，不需要设备层保存槽号。
 * @note 相同键只保留最新数据；不同总线或不同 ID 使用不同槽。
 * @note 本函数只更新内存中的周期槽，不直接调用 HAL 发送。
 * @note true 只表示软件槽接受最新值；后来的值可能在硬件发送前覆盖它。
 */
bool CAN_Tx_Perform(const Struct_CAN_Tx_Msg *tx_msg);

/**
 * 按 (总线, 帧类型, owner) 更新唯一周期槽，允许原位切换报文 ID。
 * owner 非 NULL 且须具有静态生命周期；设备独占其发送 ID，不与普通槽混用。
 * 只替换尚未进入硬件 FIFO 的数据，不撤回已提交硬件的报文。
 */
bool CAN_Tx_PerformOwned(const Struct_CAN_Tx_Msg *tx_msg, const void *owner);

/**
 * @brief 每条总线各处理至多一帧插入发送消息。
 * @details FIFO 满或 HAL 写入失败时保留当前总线帧，下次调用先重试；
 *          其他总线仍独立发送，同一总线保持入队顺序。
 * @note 只能由同一个 CAN 发送任务周期调用，不支持并发或重入。
 */
void BSP_CAN_SendAsync(void);

/**
 * @brief 周期检查所有发送槽，并发送尚未处理的最新数据。
 * @return true 所有待处理槽均已写入硬件 FIFO，或当前没有待处理数据；
 *         false 至少有一个待处理槽暂时未能写入硬件 FIFO。
 * @note 通常由 CAN 发送任务周期调用。
 */
bool BSP_CAN_SendPer(void);

/**
 * @brief 原子复制当前 CAN 发送统计快照。
 * @param stats 输出位置；传入 NULL 时不执行任何操作。
 * @note 计数器采用饱和累加，不会在溢出后回绕；本接口不会清零统计。
 */
void BSP_CAN_GetTxStats(Struct_CAN_Tx_Stats *stats);

#ifdef __cplusplus
}
#endif

#endif
