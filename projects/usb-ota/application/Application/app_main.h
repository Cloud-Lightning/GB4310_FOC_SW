/**
 * @file app_main.h
 * @brief APP Main Application Header
 * @author Claude Code
 *
 * This file provides the APP interface for main.c
 * C-compatible header for easy integration with CubeMX generated code
 */

#ifndef __APP_MAIN_H__
#define __APP_MAIN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialize APP
 * Called once after hardware initialization in main()
 * @return true if successful, false otherwise
 */
bool APP_Init(void);

/**
 * @brief APP Main Loop
 * Called repeatedly in while(1) loop in main()
 */
void APP_Loop(void);

/**
 * @brief APP 1ms Timer Tick
 * Called from SysTick_Handler or timer interrupt
 */
void APP_Tick_1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_MAIN_H__ */
