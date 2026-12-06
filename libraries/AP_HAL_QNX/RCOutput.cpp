
#include "RCOutput.h"
#include <AP_Math/AP_Math.h>
#if AP_SIM_ENABLED
#include <AP_HAL/SIMState.h>
#endif
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
#include <AP_BoardConfig/AP_BoardConfig.h>
#endif

using namespace QNX;

extern const AP_HAL::HAL& hal;

/*
  With simulation on hardware, the outputs drive the simulated vehicle,
  as in AP_HAL_ChibiOS.  On IcePilot, they are the FPGA's 16 outputs.
  Elsewhere, they are only stored.
 */

void RCOutput::init()
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    IcePilotFPGA *fpga = IcePilotFPGA::get();
    if (fpga->init()) {
        _fpga = fpga;
        // safety switch and LED at 10 Hz, as on ChibiOS
        hal.scheduler->register_timer_process(FUNCTOR_BIND_MEMBER(&RCOutput::_safety_update, void));
    }
#endif
}

// protocol 2.0 has a fixed 50 Hz frame rate
void RCOutput::set_freq(uint32_t chmask, uint16_t freq_hz) {}

uint16_t RCOutput::get_freq(uint8_t chan) {
    return 50;
}

void RCOutput::enable_ch(uint8_t chan)
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    if (chan < ARRAY_SIZE(value)) {
        _enabled_mask |= 1U << chan;
        if (!_corked) {
            _send();
        }
    }
#endif
}

void RCOutput::disable_ch(uint8_t chan)
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    if (chan < ARRAY_SIZE(value)) {
        _enabled_mask &= ~(1U << chan);
        if (!_corked) {
            _send();
        }
    }
#endif
}

void RCOutput::write(uint8_t chan, uint16_t period_us)
{
#if AP_SIM_ENABLED
    if (chan < ARRAY_SIZE(hal.simstate->pwm_output)) {
        hal.simstate->pwm_output[chan] = period_us;
    }
#endif
    if (chan < ARRAY_SIZE(value)) {
        value[chan] = period_us;
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
        if (!_corked) {
            _send();
        }
#endif
    }
}

uint16_t RCOutput::read(uint8_t chan)
{
    if (chan < ARRAY_SIZE(value)) {
        return value[chan];
    }
    return 900;
}

void RCOutput::read(uint16_t* period_us, uint8_t len)
{
    len = MIN(len, ARRAY_SIZE(value));
    memcpy(period_us, value, len*sizeof(value[0]));
}

void RCOutput::cork(void)
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    _corked = true;
#endif
}

void RCOutput::push(void)
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    _corked = false;
    _send();
#endif
}

#if HAL_QNX_ICEPILOT_FPGA_ENABLED

/*
  hand the values to the FPGA object, which the SPI6 bus thread sends: a
  disabled channel, or one that safety holds, sends no pulses (0)
 */
void RCOutput::_send()
{
    if (_fpga == nullptr) {
        return;
    }
    const bool safety_on = _safety_state == AP_HAL::Util::SAFETY_DISARMED;
    for (uint8_t i = 0; i < IcePilotFPGA::NUM_OUTPUTS; i++) {
        const uint32_t bit = 1U << i;
        uint16_t v = value[i];
        if (!(_enabled_mask & bit) || (safety_on && !(_safety_mask & bit))) {
            v = 0;
        }
        _fpga->set_output(i, v);
    }
    _fpga->push_outputs();
    // SERVO_OE once a channel is in use; the FPGA raises it after the
    // first output write
    _fpga->set_outputs_enabled(_enabled_mask != 0);
}

AP_HAL::Util::safety_state RCOutput::safety_switch_state() const
{
    if (_fpga == nullptr) {
        return AP_HAL::Util::SAFETY_NONE;
    }
    return _safety_state;
}

/*
  force the safety switch on, stopping the outputs
 */
bool RCOutput::force_safety_on(void)
{
    _safety_state = AP_HAL::Util::SAFETY_DISARMED;
    return true;
}

/*
  force the safety switch off, letting the outputs run
 */
void RCOutput::force_safety_off(void)
{
    _safety_state = AP_HAL::Util::SAFETY_ARMED;
}

/*
  at 10 Hz, as AP_HAL_ChibiOS's RCOutput::safety_update(): the button
  (debounced by the FPGA), the safety mask, and the LED.  As on ChibiOS,
  a change of safety state applies to the outputs at their next write
 */
void RCOutput::_safety_update(void)
{
    const uint32_t now = AP_HAL::millis();
    if (now - _safety_update_ms < 100) {
        return;
    }
    _safety_update_ms = now;

    AP_BoardConfig *boardconfig = AP_BoardConfig::get_singleton();
    if (boardconfig) {
        // channels allowed to run with safety on
        _safety_mask = boardconfig->get_safety_mask();
    }

    if (_fpga->safety_pressed()) {
        if (_safety_press_count < UINT8_MAX) {
            _safety_press_count++;
        }
        if (boardconfig && boardconfig->safety_button_handle_pressed(_safety_press_count)) {
            if (_safety_state == AP_HAL::Util::SAFETY_ARMED) {
                _safety_state = AP_HAL::Util::SAFETY_DISARMED;
            } else {
                _safety_state = AP_HAL::Util::SAFETY_ARMED;
            }
        }
    } else {
        _safety_press_count = 0;
    }

    // the LED is active high on IcePilot; ChibiOS's patterns, one bit per
    // 100 ms: 4 blinks, then off, while safety is on; lit while it is off
    // (unless the LED's GPIO pin has been written, which takes it over)
    _led_counter = (_led_counter + 1) % 16;
    if (!_fpga->safety_led_manual()) {
        const uint16_t led_pattern = _safety_state == AP_HAL::Util::SAFETY_DISARMED ? 0x5500 : 0xFFFF;
        _fpga->set_led(IcePilotFPGA::LED_SAFETY, (led_pattern & (1U << _led_counter)) != 0);
    }
}

#endif // HAL_QNX_ICEPILOT_FPGA_ENABLED
