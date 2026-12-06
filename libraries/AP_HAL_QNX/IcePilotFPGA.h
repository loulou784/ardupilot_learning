#pragma once

#include "AP_HAL_QNX.h"

#ifndef HAL_QNX_ICEPILOT_FPGA_ENABLED
#define HAL_QNX_ICEPILOT_FPGA_ENABLED 0
#endif

#if HAL_QNX_ICEPILOT_FPGA_ENABLED

#include <AP_HAL/SPIDevice.h>

#include "Semaphores.h"

// virtual GPIO pins of the FPGA, after the 40-pin header's (0 to 27) and
// the Cube's AUX pins (50 to 65, the servo channels as GPIO, which
// protocol 2.0 does not have)
#ifndef HAL_QNX_ICEPILOT_GPIO_BASE
#define HAL_QNX_ICEPILOT_GPIO_BASE 70
#endif

namespace QNX {

/*
  The IcePilot HAT's FPGA (iCE5LP4K), an SPI slave on SPI6 CE0, that
  drives the 16 servo outputs and decodes the PPM input, and reads the
  safety button and drives the safety LED, the RGB LED and the buzzer.

  Like the RC coprocessors of other boards (Navio2's RCIO, the Cube's
  IOMCU), it is a single object that the HAL drivers share: RCOutput
  writes the outputs and runs the safety switch logic, RCInput reads the
  PPM channels, Util plays tones on the buzzer, and GPIO_IcePilot gives
  the LEDs and the button as GPIO pins, for AP_Notify's DiscreteRGBLed.

  All SPI traffic is on the SPI6 bus thread, in one periodic callback at
  200 Hz: the other threads only set and read the values kept here.  Each
  run writes the outputs if they changed (and at least every 20 ms, so
  that the FPGA's 100 ms watchdog does not stop the pulses), writes
  CONTROL, LEDS and BUZZER if they changed, and reads STATUS; every other
  run also reads the PPM channels.

  Protocol: docs/spi-protocol.md of the IcePilot gateware, version 2.x.
 */
class IcePilotFPGA {
public:
    static IcePilotFPGA *get();

    // finds the FPGA and starts the bus callback; from the main thread
    // while the HAL starts, by the first driver that needs it.  False if
    // there is no FPGA (not configured, or not answering), and then every
    // call below does nothing
    bool init();
    bool present() const { return _present; }

    // the 16 outputs: pulse width in us, 0 = no pulses.  set_output()
    // stages a value, push_outputs() sends all the staged ones at once
    static constexpr uint8_t NUM_OUTPUTS = 16;
    void set_output(uint8_t ch, uint16_t period_us);
    void push_outputs();
    // SERVO_OE (CONTROL.OUT_EN): the FPGA raises it once outputs have
    // been written
    void set_outputs_enabled(bool enabled);

    // the LEDS register bits
    enum Led : uint8_t {
        LED_SAFETY = 0,
        LED_RED    = 1,
        LED_GREEN  = 2,
        LED_BLUE   = 3,
    };
    void set_led(Led led, bool on);
    bool get_led(Led led) const;
    // the safety LED follows the safety state (RCOutput) until its GPIO
    // pin is written: then it is the writer's, until the next start
    void set_safety_led_manual() { __atomic_store_n(&_safety_led_manual, true, __ATOMIC_RELAXED); }
    bool safety_led_manual() const { return __atomic_load_n(&_safety_led_manual, __ATOMIC_RELAXED); }

    // buzzer tone, 50 % duty; 0 = silent
    void set_buzzer_hz(float hz);

    // debounced safety button, as last read (at 200 Hz)
    bool safety_pressed() const;

    // the PPM channels of the last good frame, and the FPGA's frame
    // counter, which changes with each new frame; false before the first
    bool get_rcin(uint16_t *values, uint8_t &num, uint8_t &frame_counter,
                  uint32_t &frame_ms);

    // STATUS register as last read, and the bus statistics
    uint16_t status() const { return __atomic_load_n(&_status, __ATOMIC_RELAXED); }
    uint32_t error_count() const { return __atomic_load_n(&_errors, __ATOMIC_RELAXED); }
    uint16_t version() const { return _version; }
    uint16_t build_id() const { return _build_id; }

private:
    // registers (word addresses), protocol 2.0
    enum Reg : uint8_t {
        REG_ID_LO       = 0x00,
        REG_VERSION     = 0x02,
        REG_SCRATCH     = 0x03,
        REG_STATUS      = 0x04,
        REG_CONTROL     = 0x05,
        REG_LEDS        = 0x06,
        REG_BUZZER      = 0x07,
        REG_BUILD_ID    = 0x0F,
        REG_CH1         = 0x10,
        REG_RCIN_STATUS = 0x20,
    };
    enum StatusBit : uint16_t {
        STATUS_SAFETY_SW      = 1U << 0,
        STATUS_WDT_TRIPPED    = 1U << 1,
        STATUS_SERVO_OE       = 1U << 2,
        STATUS_VALUES_WRITTEN = 1U << 3,
        STATUS_VALID_MASK     = 0x000F,
    };

    bool _read(uint8_t reg, uint16_t *values, uint8_t n);
    bool _write(uint8_t reg, const uint16_t *values, uint8_t n);
    bool _probe();
    void _timer();

    AP_HAL::SPIDevice *_dev;
    bool _init_done;
    bool _present;
    uint16_t _version;
    uint16_t _build_id;

    // set by the other threads, sent by the bus thread, under _sem
    HAL_Semaphore _sem;
    uint16_t _staged[NUM_OUTPUTS];
    uint16_t _outputs[NUM_OUTPUTS];
    bool _outputs_changed;
    uint16_t _control;
    uint16_t _leds = 1U << LED_SAFETY;  // the FPGA's reset value
    uint16_t _buzzer;
    bool _regs_changed = true;
    bool _safety_led_manual;

    // bus thread only
    uint32_t _last_output_write_ms;
    bool _outputs_written;
    uint8_t _tick;
    uint8_t _last_rcin_counter;
    bool _rcin_seen;

    // read by the bus thread, for the other threads
    uint16_t _status;
    uint32_t _errors;
    uint16_t _rcin_values[NUM_OUTPUTS];
    uint8_t _rcin_num;
    uint8_t _rcin_counter;
    uint32_t _rcin_frame_ms;
    bool _rcin_valid;
};

} // namespace QNX

#endif // HAL_QNX_ICEPILOT_FPGA_ENABLED
