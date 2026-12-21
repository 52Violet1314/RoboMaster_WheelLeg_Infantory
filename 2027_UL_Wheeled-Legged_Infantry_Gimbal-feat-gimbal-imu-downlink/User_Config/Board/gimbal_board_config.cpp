#include "board_config.h"

const BoardHardware &BoardConfig_Get(void)
{
    // 外置惯性接 UART7，921600，解析 HI91 反馈。
    static const BoardHardware hardware{
        &hfdcan2, &hfdcan3, nullptr, nullptr, &hfdcan1,
        true, true, true, true, true, true, &huart10, &huart7, &huart10, &huart1, &hfdcan2};
    return hardware;
}
