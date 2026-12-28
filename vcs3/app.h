#pragma once
#include <stdint.h>
#include "plat.h"
#define APP_NAME "VCS 3"
#define APP_SPLASH
void app_splash(void);
#define APP_SPLASH_RGB RGB(242, 120, 72)
#define APP_BLOCK 256u
enum { OBJ_SETTINGS, OBJ_PANEL, OBJ_BLE, OBJ_NOBJ };
#define APP_STORE_MAP {0xFC000u, 0xDC000u, 0xDE000u}
void app_init(void);
void app_render(int32_t *lr, uint32_t n, uint32_t master_q12);
void app_panic(void);
void app_ui_init(void);
void app_frame(void);
void app_input_only(void);
void app_say(const char *a, const char *b);
