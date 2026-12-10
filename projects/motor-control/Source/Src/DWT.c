// DWT.c
#include "DWT.h"

// 全局变量定义
volatile uint32_t dwt_start_cycles = 0;

void InitDWT(void) {
  DEMCR |= DEMCR_TRCENA;
  DWT_CYCCNT = 0;
  DWT_CONTROL |= DWT_CYCCNTENA;
}

uint32_t GetDWT(void) { 
    return DWT_CYCCNT; 
}

void DWT_StartTiming(void) {
    dwt_start_cycles = DWT_CYCCNT;
}

uint32_t DWT_StopTiming(void) {
    uint32_t end_cycles = DWT_CYCCNT;
    
    if (end_cycles >= dwt_start_cycles) {
        return end_cycles - dwt_start_cycles;
    } else {
        // 处理计数器溢出
        return (0xFFFFFFFF - dwt_start_cycles) + end_cycles;
    }
}

float DWT_CyclesToUs(uint32_t cycles) {
    return (float)cycles / (SYSTEM_CORE_CLOCK / 1000000.0f);
}

float DWT_CyclesToMs(uint32_t cycles) {
    return (float)cycles / (SYSTEM_CORE_CLOCK / 1000.0f);
}