#pragma once

class Filter {
public:

  float lowPassFilter(float current_val, float alpha);
  void reset();

private:
  float prev_val = 0.0f;
};
