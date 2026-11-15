#pragma once

#include "AP_HAL_QNX.h"

// a board with an ADS1115 ADC on I2C reads its analog inputs through
// AnalogIn_ADS1115, as Linux boards such as Navio do
#ifndef HAL_QNX_ANALOGIN_ADS1115_ENABLED
#define HAL_QNX_ANALOGIN_ADS1115_ENABLED 0
#endif

class QNX::AnalogSource : public AP_HAL::AnalogSource {
public:
    AnalogSource(float v);
    float read_average() override;
    float read_latest() override;
    bool set_pin(uint8_t p) override;
    float voltage_average() override;
    float voltage_latest() override;
    float voltage_average_ratiometric() override { return voltage_average(); }
private:
    float _v;
};

class QNX::AnalogIn : public AP_HAL::AnalogIn {
public:
    AnalogIn();
    void init() override;
    AP_HAL::AnalogSource* channel(int16_t n) override;
    float board_voltage(void) override;
};
