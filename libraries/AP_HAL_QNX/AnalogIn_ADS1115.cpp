#include "AnalogIn_ADS1115.h"

#if HAL_QNX_ANALOGIN_ADS1115_ENABLED

using namespace QNX;

AnalogSource_ADS1115::AnalogSource_ADS1115(int16_t pin):
    _pin(pin),
    _value(0.0f)
{
}

bool AnalogSource_ADS1115::set_pin(uint8_t pin)
{
    if (_pin == pin) {
        return true;
    }
    _pin = pin;
    return true;
}

float AnalogSource_ADS1115::read_average()
{
    return read_latest();
}

float AnalogSource_ADS1115::read_latest()
{
    return _value;
}

float AnalogSource_ADS1115::voltage_average()
{
    return _value;
}

float AnalogSource_ADS1115::voltage_latest()
{
    return _value;
}

float AnalogSource_ADS1115::voltage_average_ratiometric()
{
    return _value;
}

extern const AP_HAL::HAL &hal;

AnalogIn_ADS1115::AnalogIn_ADS1115()
{
    _adc = NEW_NOTHROW AP_ADC_ADS1115();
    _channels_number = _adc->get_channels_number();
}

AP_HAL::AnalogSource* AnalogIn_ADS1115::channel(int16_t pin)
{
    WITH_SEMAPHORE(_semaphore);
    for (uint8_t j = 0; j < _channels_number; j++) {
        if (_channels[j] == nullptr) {
            _channels[j] = NEW_NOTHROW AnalogSource_ADS1115(pin);
            return _channels[j];
        }
    }

    hal.console->printf("Out of analog channels\n");
    return nullptr;
}

void AnalogIn_ADS1115::init()
{
    _adc->init();

#ifdef HAL_QNX_ADS1115_BOARD_VOLTAGE_PIN
    _board_voltage_source = (AnalogSource_ADS1115 *)channel(HAL_QNX_ADS1115_BOARD_VOLTAGE_PIN);
#endif
#ifdef HAL_QNX_ADS1115_SERVORAIL_PIN
    _servorail_source = (AnalogSource_ADS1115 *)channel(HAL_QNX_ADS1115_SERVORAIL_PIN);
#endif

    hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&AnalogIn_ADS1115::_update, void));
}

float AnalogIn_ADS1115::board_voltage()
{
    // 5 V until the pin has been read (or without one), as before
    if (_board_voltage_source == nullptr || _board_voltage_source->_value <= 0) {
        return 5.0f;
    }
    return _board_voltage_source->_value * HAL_QNX_ADS1115_BOARD_VOLTAGE_SCALE;
}

float AnalogIn_ADS1115::servorail_voltage()
{
    if (_servorail_source == nullptr) {
        return 0;
    }
    return _servorail_source->_value * HAL_QNX_ADS1115_SERVORAIL_SCALE;
}

void AnalogIn_ADS1115::_update()
{
    if (AP_HAL::micros() - _last_update_timestamp < 100000) {
        return;
    }

    adc_report_s reports[ADS1115_ADC_MAX_CHANNELS];

    size_t rc = _adc->read(reports, 6);

    for (size_t i = 0; i < rc; i++) {
        for (uint8_t j=0; j < rc; j++) {
            AnalogSource_ADS1115 *source = _channels[j];

            if (source != nullptr && reports[i].id == source->_pin) {
                source->_value = reports[i].data / 1000;
            }
        }
    }

    _last_update_timestamp = AP_HAL::micros();
}

#endif // HAL_QNX_ANALOGIN_ADS1115_ENABLED
