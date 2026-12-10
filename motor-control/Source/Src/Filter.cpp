#include "Filter.hpp"
// 滤波器系数

float Filter::lowPassFilter(float current_val, float alpha) {
    float result = (alpha * current_val) + ((1.0f - alpha) * prev_val);
    prev_val = result;
    return result;
}
void Filter::reset() { prev_val = 0.0f; }