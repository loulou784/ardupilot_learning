#pragma once

#include "AP_HAL_QNX.h"
#include "AnalogIn.h"

#if HAL_QNX_ANALOGIN_ADS1115_ENABLED

#include <AP_ADC/AP_ADC_ADS1115.h>

#define ADS1115_ADC_MAX_CHANNELS 6

// optional: ADS1115 pins (2 to 5 are AIN0 to AIN3 against GND) that read
// the board's 5 V rail and the servo rail, each with the scale of its
// divider.  Without them board_voltage() is 5 V and servorail_voltage() 0
#ifndef HAL_QNX_ADS1115_BOARD_VOLTAGE_SCALE
#define HAL_QNX_ADS1115_BOARD_VOLTAGE_SCALE 1.0f
#endif
#ifndef HAL_QNX_ADS1115_SERVORAIL_SCALE
#define HAL_QNX_ADS1115_SERVORAIL_SCALE 1.0f
#endif

namespace QNX {

class AnalogSource_ADS1115: public AP_HAL::AnalogSource {
public:
    friend class AnalogIn_ADS1115;
    AnalogSource_ADS1115(int16_t pin);
    float read_average() override;
    float read_latest() override;
    bool set_pin(uint8_t p) override;
    float voltage_average() override;
    float voltage_latest() override;
    float voltage_average_ratiometric() override;
private:
    int16_t _pin;
    float _value;
};

class AnalogIn_ADS1115: public AP_HAL::AnalogIn {
public:
    AnalogIn_ADS1115();

    void init() override;
    AP_HAL::AnalogSource *channel(int16_t n) override;

    float board_voltage() override;
    float servorail_voltage() override;

private:
    uint8_t _channels_number;
    void _update();

    AP_ADC_ADS1115 *_adc;
    AnalogSource_ADS1115 *_channels[ADS1115_ADC_MAX_CHANNELS];
    uint32_t _last_update_timestamp;
    HAL_Semaphore _semaphore;
    AnalogSource_ADS1115 *_board_voltage_source = nullptr;
    AnalogSource_ADS1115 *_servorail_source = nullptr;
};

} // namespace QNX

#endif // HAL_QNX_ANALOGIN_ADS1115_ENABLED
