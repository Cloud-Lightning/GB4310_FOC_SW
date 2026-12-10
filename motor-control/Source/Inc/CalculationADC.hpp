#pragma once
#include <stdint.h>

namespace ADConverter {

struct AdcBias {
  float iaBias;
  float ibBias;
  float icBias;
  float ubusBias;
  float ibusBias;
};

struct AdcParams {
  float adcRefVoltage;
  float adcResolution;
  float shuntResistance;
  float currentAmpGain;
  float voltageDividerRatio;
  uint8_t calibrationSamples;
};

class CalculationADC {
public:
  CalculationADC(const AdcParams &params);

  float calculateCurrent(float adcValue) const;
  float calculateVoltage(float adcValue) const;
  void startCalibration();
  void Start_AdcInterrupt();
 void setBias(const AdcBias &newBias);
  AdcBias getBias() const { return bias; }
    void calibrateBias(float ia, float ib, float ic, float ubus, float ibus);

private:
  AdcParams params;
  AdcBias bias;
};
extern ADConverter::CalculationADC* adc_calculator;
} // namespace ADConverter