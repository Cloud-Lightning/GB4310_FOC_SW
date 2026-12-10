/**
 * @file app_main.h
 * @brief APP Main Application Header
 * @author Claude Code
 * @date 2026-01-28
 */

#ifndef APP_MAIN_H
#define APP_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Initialize APP module
 * @return true if initialization successful, false otherwise
 */
bool APP_Init(void);

/**
 * @brief Main application loop
 */
void APP_Loop(void);

/**
 * @brief 1ms tick callback for APP
 */
void APP_Tick_1ms(void);

#ifdef __cplusplus
}
#endif

#endif // APP_MAIN_H
