#ifndef APP_MAIN_HPP
#define APP_MAIN_HPP

#ifndef APP_DEBUG_DEFAULT_MODE
#define APP_DEBUG_DEFAULT_MODE 1U /* DebugMode::Health */
#endif
#ifndef APP_DEBUG_PERIOD_MS
#define APP_DEBUG_PERIOD_MS 100U
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Initialise application tasks/drivers and start the FreeRTOS scheduler. */
void app_main(void);

#ifdef __cplusplus
}
#endif

#endif
