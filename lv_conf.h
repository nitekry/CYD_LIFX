#ifndef LV_CONF_H
#define LV_CONF_H

#define LV_USE_OS           LV_OS_NONE
#define LV_COLOR_DEPTH      16
#define LV_COLOR_16_SWAP    0    // 1 to map colors

// Use Arduino millis() as LVGL tick
#define LV_TICK_CUSTOM                  1
#define LV_TICK_CUSTOM_INCLUDE          "Arduino.h"
#define LV_TICK_CUSTOM_SYS_TIME_EXPR    (millis())

// Keep modest to save RAM; raise if you use heavy widgets
#define LV_MEM_SIZE        (48U * 1024U)

#endif

