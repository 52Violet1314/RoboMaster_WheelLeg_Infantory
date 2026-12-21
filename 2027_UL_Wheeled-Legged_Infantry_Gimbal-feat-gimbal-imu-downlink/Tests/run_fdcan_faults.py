"""Exercise actual BSP fault callbacks/recovery on a host with captured HAL calls."""
from pathlib import Path
import re
import subprocess

root = Path(__file__).resolve().parents[1]
build = root / "build/fdcan-fault-tests"
build.mkdir(parents=True, exist_ok=True)
source = (root / "User_File/Middleware/BSP/CAN/bsp_can.c").read_text(encoding="utf8")
header = (root / "User_File/Middleware/BSP/CAN/bsp_can.h").read_text(encoding="utf8")

names = ["HAL_FDCAN_RxFifo0Callback", "HAL_FDCAN_RxFifo1Callback", "BSP_CAN_IsBusReady", "BSP_CAN_GetRecoveryGeneration", "BSP_CAN_GetBusStats",
         "BSP_CAN_RequestRecovery", "BSP_CAN_CaptureFault", "HAL_FDCAN_ErrorStatusCallback", "HAL_FDCAN_ErrorCallback",
         "BSP_CAN_ServiceRecovery"]
functions = []
for name in names:
    match = re.search(r"(?:static )?(?:void|bool|uint32_t) " + name + r"\([^;]*?\)\n\{.*?\n\}", source, re.S)
    assert match, name
    functions.append(match[0])
stats = re.search(r"typedef struct\n\{\n    uint32_t submit_queue_full_count;.*?\} Struct_CAN_Bus_Stats;", header, re.S)[0]
constants = ["FDCAN_IT_RX_FIFO0_NEW_MESSAGE", "FDCAN_IT_RX_FIFO0_FULL", "FDCAN_IT_RX_FIFO0_MESSAGE_LOST",
             "FDCAN_IT_RX_FIFO1_NEW_MESSAGE", "FDCAN_IT_RX_FIFO1_FULL", "FDCAN_IT_RX_FIFO1_MESSAGE_LOST","FDCAN_IT_ERROR_WARNING", "FDCAN_IT_ERROR_PASSIVE", "FDCAN_IT_BUS_OFF",
             "HAL_FDCAN_ERROR_PROTOCOL_ARBT", "HAL_FDCAN_ERROR_PROTOCOL_DATA",
             "HAL_FDCAN_ERROR_LOG_OVERFLOW", "HAL_FDCAN_ERROR_RAM_ACCESS",
             "HAL_FDCAN_ERROR_RAM_WDG", "HAL_FDCAN_ERROR_RESERVED_AREA"]
prefix = "\n".join(f"#define {name} (1U << {index})" for index, name in enumerate(constants))
code = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define CAN_BUS_COUNT 3
#define FDCAN_RX_FIFO0 0
#define FDCAN_RX_FIFO1 1
#define HAL_OK 0
#define HAL_FDCAN_STATE_BUSY 2
#define HAL_FDCAN_ERROR_NONE 0
#define FDCAN1_IT0_IRQn 0
#define FDCAN1_IT1_IRQn 1
#define FDCAN2_IT0_IRQn 2
#define FDCAN2_IT1_IRQn 3
#define FDCAN3_IT0_IRQn 4
#define FDCAN3_IT1_IRQn 5
typedef int IRQn_Type;
typedef struct { uint32_t ErrorCode; int index; } FDCAN_HandleTypeDef;
typedef struct { uint32_t Warning, ErrorPassive, BusOff, LastErrorCode, DataLastErrorCode; } FDCAN_ProtocolStatusTypeDef;
FDCAN_HandleTypeDef hfdcan1={0,0}, hfdcan2={0,1}, hfdcan3={0,2};
""" + prefix + "\n" + stats + r"""
static Struct_CAN_Bus_Stats Can_BusStats[3];
static volatile uint8_t Can_BusReady[3]={1,1,1};
static volatile uint8_t Can_RecoveryRequested[3];
static volatile uint32_t Can_RecoveryGeneration[3];
static uint32_t Can_LastRecoveryAttemptMs[3];
static uint8_t Can_RecoveryAttempted[3];
typedef struct { uint32_t TxErrorCnt, RxErrorCnt, RxErrorPassive; } FDCAN_ErrorCountersTypeDef;
static FDCAN_ProtocolStatusTypeDef protocol;
static FDCAN_ErrorCountersTypeDef error_counters;
static unsigned protocol_reads;
static uint32_t tick;
static unsigned calls[3], irq_enabled[6]={1,0,1,1,0,1};
static bool fail_config;
static int bus_state[3]={2,2,2};
static unsigned received_fifo, receives;
static void BSP_CAN_ReceiveFifo(FDCAN_HandleTypeDef *h,uint32_t fifo) { (void)h; received_fifo=fifo; ++receives; }
static bool BSP_CAN_HandleIsValid(FDCAN_HandleTypeDef *h) { return h==&hfdcan1 || h==&hfdcan2 || h==&hfdcan3; }
static uint8_t BSP_CAN_BusIndex(FDCAN_HandleTypeDef *h) { return (uint8_t)h->index; }
static uint32_t BSP_CAN_EnterCritical(void) { return 0; }
static void BSP_CAN_ExitCritical(uint32_t mask) { (void)mask; }
static void BSP_CAN_SaturatingIncrement(uint32_t *v) { if (*v!=UINT32_MAX) ++*v; }
static uint32_t HAL_GetTick(void) { return tick; }
static int HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h,FDCAN_ProtocolStatusTypeDef *s) { (void)h; *s=protocol; ++protocol_reads; protocol.LastErrorCode=protocol.DataLastErrorCode=7; return HAL_OK; }
static int HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *h,FDCAN_ErrorCountersTypeDef *s) { (void)h; *s=error_counters; return HAL_OK; }
static uint32_t HAL_FDCAN_GetError(FDCAN_HandleTypeDef *h) { return h->ErrorCode; }
static unsigned NVIC_GetEnableIRQ(int irq) { return irq_enabled[irq]; }
static void HAL_NVIC_DisableIRQ(int irq) { irq_enabled[irq]=0; }
static void HAL_NVIC_EnableIRQ(int irq)
{
    const unsigned bus=(unsigned)irq/2;
    if (!fail_config)
        assert(Can_BusReady[bus] && Can_RecoveryGeneration[bus]>0);
    else
        assert(!Can_BusReady[bus]);
    irq_enabled[irq]=1;
}
static int HAL_FDCAN_GetState(FDCAN_HandleTypeDef *h) { return bus_state[h->index]; }
static int HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) { assert(!Can_BusReady[h->index]); ++calls[h->index]; bus_state[h->index]=1; return HAL_OK; }
static int HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) { ++calls[h->index]; return HAL_OK; }
static bool BSP_CAN_ConfigBus(FDCAN_HandleTypeDef *h) { ++calls[h->index]; bus_state[h->index]=fail_config ? 1 : 2; return !fail_config; }
""" + "\n".join(functions) + r"""
int main(void)
{
    assert(!BSP_CAN_IsBusReady(NULL));
    HAL_FDCAN_RxFifo0Callback(&hfdcan1,FDCAN_IT_RX_FIFO0_FULL|FDCAN_IT_RX_FIFO0_MESSAGE_LOST|FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(Can_BusStats[0].rx_fifo0_full_count==1 && Can_BusStats[0].rx_fifo0_lost_count==1);
    assert(receives==1 && received_fifo==0 && BSP_CAN_IsBusReady(&hfdcan1));
    HAL_FDCAN_RxFifo1Callback(&hfdcan2,FDCAN_IT_RX_FIFO1_FULL|FDCAN_IT_RX_FIFO1_MESSAGE_LOST|FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(Can_BusStats[1].rx_fifo1_full_count==1 && Can_BusStats[1].rx_fifo1_lost_count==1);
    assert(receives==2 && received_fifo==1);
    HAL_FDCAN_RxFifo1Callback(&hfdcan1,FDCAN_IT_RX_FIFO1_NEW_MESSAGE);
    assert(receives==2);
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2,FDCAN_IT_ERROR_WARNING);
    assert(BSP_CAN_IsBusReady(&hfdcan2));
    tick=42;
    protocol.LastErrorCode=3; protocol.DataLastErrorCode=6;
    error_counters.TxErrorCnt=101; error_counters.RxErrorCnt=19; error_counters.RxErrorPassive=1;
    const unsigned reads_before=protocol_reads;
    protocol.Warning=1;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2,FDCAN_IT_ERROR_WARNING);
    assert(!BSP_CAN_IsBusReady(&hfdcan2) && BSP_CAN_IsBusReady(&hfdcan1));
    assert(protocol_reads==reads_before+1);
    assert(Can_BusStats[1].last_fault_tick_ms==42 && Can_BusStats[1].last_error_code==3);
    assert(Can_BusStats[1].last_data_error_code==6 && Can_BusStats[1].tx_error_count==101);
    assert(Can_BusStats[1].rx_error_count==19 && Can_BusStats[1].rx_error_passive==1 && Can_BusStats[1].warning==1);
    BSP_CAN_ServiceRecovery();
    assert(calls[1]==3 && calls[0]==0 && calls[2]==0);
    assert(BSP_CAN_IsBusReady(&hfdcan2) && BSP_CAN_GetRecoveryGeneration(&hfdcan2)==1);
    assert(irq_enabled[0]==1 && irq_enabled[1]==0 && irq_enabled[4]==0);
    protocol.Warning=0; protocol.BusOff=1;
    HAL_FDCAN_ErrorStatusCallback(&hfdcan2,FDCAN_IT_BUS_OFF);
    assert(Can_BusStats[1].last_error_code==3 && Can_BusStats[1].last_data_error_code==6);
    assert(Can_BusStats[1].bus_off==1);
    fail_config=true;
    tick=141; BSP_CAN_ServiceRecovery(); assert(calls[1]==3);
    tick=142; BSP_CAN_ServiceRecovery(); assert(calls[1]==6 && !BSP_CAN_IsBusReady(&hfdcan2));
    fail_config=false;
    tick=241; BSP_CAN_ServiceRecovery(); assert(calls[1]==6);
    tick=242; BSP_CAN_ServiceRecovery(); assert(calls[1]==8 && BSP_CAN_IsBusReady(&hfdcan2));
    assert(BSP_CAN_GetRecoveryGeneration(&hfdcan2)==2);
    hfdcan3.ErrorCode=HAL_FDCAN_ERROR_PROTOCOL_ARBT|HAL_FDCAN_ERROR_PROTOCOL_DATA|HAL_FDCAN_ERROR_LOG_OVERFLOW;
    HAL_FDCAN_ErrorCallback(&hfdcan3);
    assert(BSP_CAN_IsBusReady(&hfdcan3) && hfdcan3.ErrorCode==0);
    hfdcan1.ErrorCode=HAL_FDCAN_ERROR_RAM_WDG;
    HAL_FDCAN_ErrorCallback(&hfdcan1);
    assert(!BSP_CAN_IsBusReady(&hfdcan1));
    BSP_CAN_ServiceRecovery();
    assert(BSP_CAN_IsBusReady(&hfdcan1));
    Struct_CAN_Bus_Stats s;
    BSP_CAN_GetBusStats(&hfdcan2,&s);
    assert(s.error_warning_count==1 && s.bus_off_count==1 && s.recovery_count==2 && s.recovery_failure_count==1);
    BSP_CAN_GetBusStats(&hfdcan3,&s);
    assert(s.arbitration_error_count==1 && s.data_error_count==1 && s.error_log_overflow_count==1);
    Can_BusStats[0].ram_error_count=UINT32_MAX;
    hfdcan1.ErrorCode=HAL_FDCAN_ERROR_RAM_ACCESS;
    HAL_FDCAN_ErrorCallback(&hfdcan1);
    assert(Can_BusStats[0].ram_error_count==UINT32_MAX);
    BSP_CAN_GetBusStats(NULL,&s); assert(s.ram_error_count==0);
    puts("PASS actual FDCAN fault callbacks, per-bus isolation, generations, recovery failure/rate limit, saturation and IRQ restore");
}
"""
(build / "faults.c").write_text(code,encoding="utf8")
binary = build / "faults.exe"
subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror",str(build / "faults.c"),"-o",str(binary)],check=True)
subprocess.run([str(binary)],check=True)
