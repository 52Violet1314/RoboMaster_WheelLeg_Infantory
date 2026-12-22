#ifndef APP_INSTASK_HPP
#define APP_INSTASK_HPP

/* 1: send HI14 URFR24 configuration on boot (normally already saved in IMU). */
#define HI14_APPLY_URFR24_ON_BOOT 0U

void App_InstTask(void *Argument);
void HI14_ApplyURFR24Configuration(void);

#endif
