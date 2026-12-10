// // Observer.hpp
// #pragma once

// namespace Observer {

// class LESO {
// public:
//   LESO(float beta1_, float beta2_, float Ts_);
//   float update(float theta_meas);
//   void reset(float theta_init);

// private:
//   float z1 = 0.0f; // Estimated angle (rad)
//   float z2 = 0.0f; // Estimated speed (rad/s)
//   float beta1;
//   float beta2;
//   float Ts;
// };

// class PLL {
// public:
//   PLL(float kp_, float ki_, float Ts_);
//   float update(float theta_meas);
//   void reset(float theta_init);

// private:
//   float phase = 0.0f;
//   float freq = 0.0f;
//   float kp;
//   float ki;
//   float Ts;
// };

// } // namespace Observer
