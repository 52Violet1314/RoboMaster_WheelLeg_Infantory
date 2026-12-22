#ifndef APP_DATA_TASK_HPP
#define APP_DATA_TASK_HPP

#include "app_message_types.hpp"
#include <stdint.h>

/** HI14 INS task -> gimbal control task, latest-value snapshot. */
typedef struct
{
    INS_State State;
    uint32_t TimestampUs;
    uint32_t Sequence;
    bool Valid;
} INS_ControlSnapshot_t;

#endif
