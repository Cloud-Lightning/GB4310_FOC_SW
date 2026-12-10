// // Observer.cpp
// #include "Observer.hpp"
// // #include <cmath>
// // #include "arm_math.h"

// #define M_PI 3.14159265358979323846

// namespace Observer {

// // LESO Implementation
// LESO::LESO(float beta1_, float beta2_, float Ts_)
//     : beta1(beta1_), beta2(beta2_), Ts(Ts_) {}

// float LESO::update(float theta_meas) {
//   float e = theta_meas - z1;
//   z1 += Ts * (z2 + beta1 * e);
//   z2 += Ts * (beta2 * e);
//   return z2;
// }

// void LESO::reset(float theta_init) {
//   z1 = theta_init;
//   z2 = 0.0f;
// }

// // PLL Implementation
// PLL::PLL(float kp_, float ki_, float Ts_) : kp(kp_), ki(ki_), Ts(Ts_) {}

// float PLL::update(float theta_meas) {
//   float error = theta_meas - phase;
//   // Wrap error to [-PI, PI] for robustness
//   while (error > M_PI)
//     error -= 2 * M_PI;
//   while (error < -M_PI)
//     error += 2 * M_PI;

//   freq += ki * error * Ts;
//   phase += (kp * error + freq) * Ts;
//   return freq;
// }

// void PLL::reset(float theta_init) {
//   phase = theta_init;
//   freq = 0.0f;
// }

// } // namespace Observer
