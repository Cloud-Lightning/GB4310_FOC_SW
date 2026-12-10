#pragma once
#include <math.h>

/**
 * @brief 梯形轨迹规划器 - 用于位置环平滑运动
 *
 * 实现加速→匀速→减速三段式运动曲线
 */

class TrapezoidalMotionPlanner {
private:
  // 运动参数
  float max_velocity;      // 最大速度 (rad/s)
  float max_acceleration;  // 最大加速度 (rad/s²)

  // 当前状态
  float current_position;  // 当前位置 (rad)
  float current_velocity;  // 当前速度 (rad/s)
  float target_position;   // 目标位置 (rad)

  // 运动阶段
  enum Phase {
    IDLE,        // 静止
    ACCEL,       // 加速
    CRUISE,      // 匀速
    DECEL,       // 减速
    FINISHED     // 完成
  };
  Phase current_phase;

public:
  TrapezoidalMotionPlanner(float max_vel = 5.0f, float max_accel = 10.0f)
    : max_velocity(max_vel)
    , max_acceleration(max_accel)
    , current_position(0.0f)
    , current_velocity(0.0f)
    , target_position(0.0f)
    , current_phase(IDLE)
  {}

  /**
   * @brief 设置新的目标位置
   * @param target 目标位置 (rad)
   */
  void setTarget(float target) {
    // 绝对位置最短路径：将delta归一化到[-π, +π]，选最近方向
    const float TWO_PI = 6.28318530717958647f;
    float delta = target - current_position;
    // fmodf归一化到[-2π, +2π]，再移到[-π, +π]
    delta = delta - TWO_PI * roundf(delta / TWO_PI);
    target_position = current_position + delta;

    if (target_position != current_position) {
      current_phase = ACCEL;
    }
  }

  /**
   * @brief 设置当前位置（用于初始化或模式切换）
   * @param pos 当前位置 (rad)
   */
  void setCurrentPosition(float pos) {
    current_position = pos;
    current_velocity = 0.0f;
    current_phase = IDLE;
  }

  /**
   * @brief 更新轨迹（每个控制周期调用）
   * @param dt 时间步长 (s)
   * @return 当前应该的位置 (rad)
   */
  float update(float dt) {
    if (current_phase == IDLE || current_phase == FINISHED) {
      return current_position;
    }

    float error = target_position - current_position;
    float sign = (error > 0.0f) ? 1.0f : -1.0f;
    float abs_error = sign * error;

    // 计算减速所需距离：v² = 2*a*s => s = v²/(2*a)
    float decel_distance = (current_velocity * current_velocity) / (2.0f * max_acceleration);

    switch (current_phase) {
      case ACCEL:
        // 加速阶段
        if (abs_error <= decel_distance) {
          // 需要开始减速
          current_phase = DECEL;
        } else if (current_velocity >= max_velocity) {
          // 达到最大速度，进入匀速
          current_phase = CRUISE;
          current_velocity = max_velocity;
        } else {
          // 继续加速
          current_velocity += max_acceleration * dt;
          if (current_velocity > max_velocity) {
            current_velocity = max_velocity;
          }
        }
        break;

      case CRUISE:
        // 匀速阶段
        if (abs_error <= decel_distance) {
          // 需要开始减速
          current_phase = DECEL;
        }
        // 保持最大速度
        break;

      case DECEL:
        // 减速阶段
        if (abs_error < 0.01f) {
          current_position = target_position;
          current_velocity = 0.0f;
          current_phase = FINISHED;
        } else {
          // 继续减速
          current_velocity -= max_acceleration * dt;
          if (current_velocity < 0.0f) {
            current_velocity = 0.0f;
          }
        }
        break;

      default:
        break;
    }

    // 更新位置：position += velocity * dt
    current_position += sign * current_velocity * dt;

    // 防止超调
    if ((sign > 0 && current_position > target_position) ||
        (sign < 0 && current_position < target_position)) {
      current_position = target_position;
      current_velocity = 0.0f;
      current_phase = FINISHED;
    }

    return current_position;
  }

  /**
   * @brief 检查是否到达目标
   */
  bool isFinished() const {
    return current_phase == FINISHED || current_phase == IDLE;
  }

  /**
   * @brief 获取当前速度
   */
  float getVelocity() const {
    return current_velocity;
  }

  /**
   * @brief 设置运动参数
   */
  void setMotionParams(float max_vel, float max_accel) {
    max_velocity = max_vel;
    max_acceleration = max_accel;
  }
};
