#pragma once

#include "GPIO.h"
#include "IcePilotFPGA.h"

#if HAL_QNX_ICEPILOT_FPGA_ENABLED && HAL_QNX_GPIO_RPI_ENABLED

namespace QNX {

/*
  IcePilot GPIO: the Raspberry Pi's pins (GPIO_RPI), and five pins of the
  FPGA after them, from HAL_QNX_ICEPILOT_GPIO_BASE (70):
    70  safety LED      output  (writing it takes the LED over from the
                                 safety switch logic, until the next start)
    71  RGB LED red     output
    72  RGB LED green   output  (AP_Notify's DiscreteRGBLed: 71 to 73)
    73  RGB LED blue    output
    74  safety button   input   (1 = pressed, debounced by the FPGA)
  1 lights an LED.  The FPGA pins have no interrupts: read the button
  instead (the FPGA object reads it at 200 Hz).  Without the FPGA, the
  pins still exist: they read 0, and writes do nothing.
 */
class GPIO_IcePilot : public GPIO_RPI {
public:
    enum : uint8_t {
        PIN_SAFETY_LED = HAL_QNX_ICEPILOT_GPIO_BASE,
        PIN_RGB_RED,
        PIN_RGB_GREEN,
        PIN_RGB_BLUE,
        PIN_SAFETY_SW,
        PIN_LAST = PIN_SAFETY_SW,
    };

    void    pinMode(uint8_t pin, uint8_t output) override;
    void    pinMode(uint8_t pin, uint8_t output, uint8_t alt) override;
    uint8_t read(uint8_t pin) override;
    void    write(uint8_t pin, uint8_t value) override;
    void    toggle(uint8_t pin) override;
    bool    valid_pin(uint8_t pin) const override;
    AP_HAL::DigitalSource* channel(uint16_t n) override;

private:
    static bool _fpga_pin(uint8_t pin) {
        return pin >= PIN_SAFETY_LED && pin <= PIN_LAST;
    }
};

}

#endif
