#include "CalculationADC.hpp"
#include "Adc.hpp"
#include "Time.hpp"

// ADConverter::CalculationADC* adc_calculator = nullptr;

namespace ADConverter {

CalculationADC::CalculationADC(const AdcParams &params)
    : params(params), bias{0.0f, 0.0f, 0.0f, 0.0f, 0.0f} {}

void CalculationADC::Start_AdcInterrupt() {}

float CalculationADC::calculateCurrent(float adcValue) const {
  const float voltage =
      adcValue * (params.adcRefVoltage / params.adcResolution);
  return voltage / (params.shuntResistance * params.currentAmpGain);
}

float CalculationADC::calculateVoltage(float adcValue) const {
  return adcValue * (params.adcRefVoltage / params.adcResolution) *
         params.voltageDividerRatio;
}

void CalculationADC::startCalibration() {
  uint32_t sumIa = 0, sumIb = 0, sumIc = 0;
  uint32_t validSamples = 0;
  const Adc phase_adc(AdcId::Phase);
  for (uint8_t i = 0; i < params.calibrationSamples; ++i) {
    Time::delayMs(1);
    uint16_t ia = 0;
    uint16_t ib = 0;
    uint16_t ic = 0;
    if (phase_adc.readPreemption3(ia, ib, ic) != Status::Ok) {
      continue;
    }
    sumIa += ia;
    sumIb += ib;
    sumIc += ic;
    ++validSamples;
  }

  if (validSamples == 0U) {
    bias.iaBias = params.adcResolution * 0.5f;
    bias.ibBias = params.adcResolution * 0.5f;
    bias.icBias = params.adcResolution * 0.5f;
    return;
  }

  bias.iaBias = static_cast<float>(sumIa) / static_cast<float>(validSamples);
  bias.ibBias = static_cast<float>(sumIb) / static_cast<float>(validSamples);
  bias.icBias = static_cast<float>(sumIc) / static_cast<float>(validSamples);
}

void CalculationADC::setBias(const AdcBias &newBias) { bias = newBias; }

void CalculationADC::calibrateBias(float ia, float ib, float ic, float ubus,
                                   float ibus) {
  bias.iaBias = ia;
  bias.ibBias = ib;
  bias.icBias = ic;
  bias.ubusBias = ubus;
  bias.ibusBias = ibus;
}

} // namespace ADConverter
