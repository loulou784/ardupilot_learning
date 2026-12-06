#include "GPIO_IcePilot.h"

#if HAL_QNX_ICEPILOT_FPGA_ENABLED && HAL_QNX_GPIO_RPI_ENABLED

using namespace QNX;

/*
  the FPGA pins always exist, so that their users (DiscreteRGBLed, which
  does not check for a null pin) work: without the FPGA, they read 0 and
  writes do nothing
 */
bool GPIO_IcePilot::valid_pin(uint8_t pin) const
{
    return _fpga_pin(pin) || GPIO_RPI::valid_pin(pin);
}

// the FPGA pins have a fixed direction
void GPIO_IcePilot::pinMode(uint8_t pin, uint8_t output)
{
    if (!_fpga_pin(pin)) {
        GPIO_RPI::pinMode(pin, output);
    }
}

void GPIO_IcePilot::pinMode(uint8_t pin, uint8_t output, uint8_t alt)
{
    if (!_fpga_pin(pin)) {
        GPIO_RPI::pinMode(pin, output, alt);
    }
}

uint8_t GPIO_IcePilot::read(uint8_t pin)
{
    if (!_fpga_pin(pin)) {
        return GPIO_RPI::read(pin);
    }
    IcePilotFPGA *fpga = IcePilotFPGA::get();
    if (!fpga->present()) {
        return 0;
    }
    if (pin == PIN_SAFETY_SW) {
        return fpga->safety_pressed() ? 1 : 0;
    }
    return fpga->get_led(IcePilotFPGA::Led(pin - PIN_SAFETY_LED)) ? 1 : 0;
}

void GPIO_IcePilot::write(uint8_t pin, uint8_t value)
{
    if (!_fpga_pin(pin)) {
        GPIO_RPI::write(pin, value);
        return;
    }
    IcePilotFPGA *fpga = IcePilotFPGA::get();
    if (pin == PIN_SAFETY_SW) {
        return;
    }
    if (pin == PIN_SAFETY_LED) {
        fpga->set_safety_led_manual();
    }
    fpga->set_led(IcePilotFPGA::Led(pin - PIN_SAFETY_LED), value != 0);
}

void GPIO_IcePilot::toggle(uint8_t pin)
{
    write(pin, !read(pin));
}

AP_HAL::DigitalSource* GPIO_IcePilot::channel(uint16_t n)
{
    if (n <= UINT8_MAX && _fpga_pin(n)) {
        return NEW_NOTHROW DigitalSource(n);
    }
    return GPIO_RPI::channel(n);
}

#endif
