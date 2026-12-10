// DWT.h
#ifndef DWT_H
#define DWT_H
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// DWT（Data Watchpoint and Trace）周期计数器定义
#define DWT_CONTROL (*((volatile uint32_t *)0xE0001000))
#define DWT_CYCCNT (*((volatile uint32_t *)0xE0001004))
#define DEMCR (*((volatile uint32_t *)0xE000EDFC))
#define DEMCR_TRCENA (1 << 24)
#define DWT_CYCCNTENA (1 << 0)

// 系统时钟频率 (170MHz)
#define SYSTEM_CORE_CLOCK 170000000UL

void InitDWT(void);
uint32_t GetDWT(void);

// 新增的计时函数
void DWT_StartTiming(void);
uint32_t DWT_StopTiming(void);
float DWT_CyclesToUs(uint32_t cycles);
float DWT_CyclesToMs(uint32_t cycles);

// 全局变量声明
extern volatile uint32_t dwt_start_cycles;

#ifdef __cplusplus
}
#endif

#endif // DWT_H