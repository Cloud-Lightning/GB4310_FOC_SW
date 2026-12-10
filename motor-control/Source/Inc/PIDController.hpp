#pragma once

#include <assert.h>
#include <math.h>
#include <stdio.h>

// 定义PID参数结构体
struct PIDParams {
  float p;
  float i;
  float d;
  float i_limit;
  float o_limit;
};

extern float SpeP;
extern float SpeI;

// -------------------- PID 控制器基类 --------------------
class PIDController {
protected:
  float kp;             // 比例系数
  float ki;             // 积分系数
  float kd;             // 微分系数
  float integral_limit; // 积分限幅
  float output_limit;   // 输出限幅

  float error;      // 当前误差
  float last_error; // 上一次误差
  float integral;   // 积分累积
  float setpoint;   // 目标值

public:
  PIDController()
      : kp(0), ki(0), kd(0), integral_limit(0), output_limit(0), error(0),
        last_error(0), integral(0), setpoint(0) {}

  PIDController(const PIDParams &params)
      : kp(params.p), ki(params.i), kd(params.d),
        integral_limit(params.i_limit), output_limit(params.o_limit), error(0),
        last_error(0), integral(0), setpoint(0) {
    assert(output_limit > 0 && "输出限制必须大于0");
  }

  virtual ~PIDController() = default;

  // 重新配置 PID 参数
  virtual void configure(const PIDParams &params) {
    kp = params.p;
    ki = params.i;
    kd = params.d;
    integral_limit = params.i_limit;
    output_limit = params.o_limit;
  }

  // 重载原有configure函数以保持向后兼容
  virtual void configure(float p, float i, float d, float i_limit,
                         float o_limit) {
    kp = p;
    ki = i;
    kd = d;
    integral_limit = i_limit;
    output_limit = o_limit;
  }

  // PID 计算函数
  // 输入：测量值、目标值、（可选）新的输出限幅
  virtual float calculate(float measured_value, float new_setpoint,
                          float new_output_limit) {
    // 更新目标值
    setpoint = new_setpoint;
    error = setpoint - measured_value;

    // 积分计算
    integral += error;
    if (integral > integral_limit)
      integral = integral_limit;
    if (integral < -integral_limit)
      integral = -integral_limit;

    // 微分计算
    float derivative = error - last_error;

    // 更新输出限幅（如果传入了新的）
    if (new_output_limit > 0)
      output_limit = new_output_limit;

    // PID 总输出
    float output = kp * error + ki * integral + kd * derivative;

    last_error = error;
    return clamp_output(output);
  }

  // Time-aware path for outer loops. Existing current and position loops keep
  // their legacy discrete gains through calculate().
  virtual float calculateWithDt(float measured_value, float new_setpoint,
                                float dt, float new_output_limit = 0.0f) {
    setpoint = new_setpoint;
    error = setpoint - measured_value;
    if (new_output_limit > 0.0f) {
      output_limit = new_output_limit;
    }

    const float derivative = (dt > 0.0f) ? (error - last_error) / dt : 0.0f;
    float candidate_integral = integral;
    if (dt > 0.0f) {
      candidate_integral += error * dt;
      if (candidate_integral > integral_limit)
        candidate_integral = integral_limit;
      if (candidate_integral < -integral_limit)
        candidate_integral = -integral_limit;
    }

    const float candidate_output =
        kp * error + ki * candidate_integral + kd * derivative;
    const bool can_integrate =
        (candidate_output <= output_limit && candidate_output >= -output_limit) ||
        (candidate_output > output_limit && error < 0.0f) ||
        (candidate_output < -output_limit && error > 0.0f);
    if (can_integrate) {
      integral = candidate_integral;
    }

    const float output = kp * error + ki * integral + kd * derivative;
    last_error = error;
    return clamp_output(output);
  }

  // 清零 PID 控制器（常用于重新启动或大误差干扰后）
  virtual void reset() {
    error = 0;
    last_error = 0;
    integral = 0;
    setpoint = 0;
  }

  // 手动修改输出限幅
  virtual void set_output_limit(float limit) {
    if (limit > 0)
      output_limit = limit;
  }

  // 单独设置 PID 参数
  void setKp(float p) { kp = p; }
  void setKi(float i) { ki = i; }
  void setKd(float d) { kd = d; }

  // 获取当前 PID 参数
  float getKp() const { return kp; }
  float getKi() const { return ki; }
  float getKd() const { return kd; }

protected:
  // 对输出进行限幅
  float clamp_output(float output) const {
    if (output > output_limit)
      return output_limit;
    if (output < -output_limit)
      return -output_limit;
    return output;
  }
};

extern PIDController IdPID;
extern PIDController IqPID;
extern PIDController SpeedPID;
extern PIDController PositionPID;
extern PIDController TorquePID;
