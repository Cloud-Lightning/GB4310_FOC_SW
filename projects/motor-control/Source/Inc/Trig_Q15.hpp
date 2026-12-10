#ifndef TRIG_Q15_HPP
#define TRIG_Q15_HPP

#include <stdint.h>

extern const int16_t IQSin_Cos_Table[256];
/**
 * @brief 计算角度的正弦值（Q15格式）
 * @param angle_u16 角度值（uint16_t，0-65535对应0-360°）
 * @return 正弦值（Q15格式，-32768到32767）
 */
int16_t q15_sin(uint16_t angle_u16);
/**
 * @brief 计算角度的余弦值（Q15格式）
 * @param angle_u16 角度值（uint16_t，0-65535对应0-360°）
 * @return 余弦值（Q15格式，-32768到32767）
 */
int16_t q15_cos(uint16_t angle_u16);
// Q15乘法函数（保持不变）
static inline int32_t q15_mul(int32_t a, int32_t b) {
    return (int32_t)(((int64_t)a * b) >> 15);
}


// Q15除法函数
// ✅ 优化：原实现一律用 64 位除法 —— 会拖入 libgcc 的 __aeabi_ldivmod /
//    __aeabi_uldivmod / __udivmoddi4（map 实测由本函数引入，约 0.8 KB），
//    而且 64 位除法是软件例程，在 SVPWM 过调制保护这条每 PWM 周期都跑的热
//    路径上要几十到上百个周期，而 Cortex-M4 的 32 位 SDIV 只要 2~12 个周期。
//    本工程唯一入镜像的调用点是 q15_div(ONE_Q15, sum_T)：32767 << 15 =
//    1073709056，只占 int32 的一半，这时用 32 位有符号除法与 64 位版本结果
//    **逐位相同**。
//    |a| <= 65536 之外仍回落到 64 位版本，保证通用性；由于调用点的 a 是
//    编译期常量（ONE_Q15），编译器会把下面 else 分支整个折叠掉，libgcc 那
//    三个成员就不再入镜像（已用 map + nm 复核）。
static inline int32_t q15_div(int32_t a, int32_t b) {
  // 65535 << 15 = 2147450880 < INT32_MAX；-65536 << 15 = INT32_MIN
  if (a >= -65536 && a <= 65535) {
    return (a << 15) / b;
  }
  return (int32_t)(((int64_t)a << 15) / b);
}

// 浮点数转Q15
static inline int32_t float_to_q15(float f) { return (int32_t)(f * 32768.0f); }

// Q15转浮点数
static inline float q15_to_float(int32_t q) { return (float)q / 32768.0f; }

// Q15转整数
inline int32_t q15_to_int(int32_t q15_val) { return q15_val >> 15; }

// 基准转换
inline int32_t base_to_q15(float value, float base) {
  return (int32_t)((value / base) * 32768.0f);
}

// float转换基准
inline float float_to_base(float value, float base) {
  if (base == 0.0f)
    return 0.0f; // 防止除以零
  // 如果值比基准还大，直接返回1.0
  if (value >= base)
    return 1.0f;
  if (value <= -base)
    return -1.0f;
  return (value / base);
}

inline int32_t q15_to_base(int32_t q15_val, float base) {
  return (int32_t)((q15_val / 32768.0f) * base);
}

#endif // TRIG_Q15_HPP
