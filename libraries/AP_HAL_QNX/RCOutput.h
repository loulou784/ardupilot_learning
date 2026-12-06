#pragma once

#include "AP_HAL_QNX.h"
#include "IcePilotFPGA.h"

class QNX::RCOutput : public AP_HAL::RCOutput {
public:
    static RCOutput *from(AP_HAL::RCOutput *rcout) {
        return static_cast<RCOutput*>(rcout);
    }

    void     init() override;
    void     set_freq(uint32_t chmask, uint16_t freq_hz) override;
    uint16_t get_freq(uint8_t ch) override;
    void     enable_ch(uint8_t ch) override;
    void     disable_ch(uint8_t ch) override;
    void     write(uint8_t ch, uint16_t period_us) override;
    uint16_t read(uint8_t ch) override;
    void     read(uint16_t* period_us, uint8_t len) override;
    void     cork(void) override;
    void     push(void) override;

#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    bool     force_safety_on(void) override;
    void     force_safety_off(void) override;
    // for Util::safety_switch_state()
    AP_HAL::Util::safety_state safety_switch_state() const;
#endif

private:
    uint16_t value[16];

#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    /*
      IcePilot: the 16 outputs of the FPGA, at a fixed 50 Hz (protocol
      2.0), and the safety switch, handled as AP_HAL_ChibiOS does for a
      board with a safety button and LED: holding the button 1 s toggles
      safety, as BRD_SAFETYOPTION allows; while safety is on, the channels
      not in BRD_SAFETY_MASK send no pulses; the LED blinks while safety
      is on, and stays lit while it is off
     */
    void _send();
    void _safety_update();

    IcePilotFPGA *_fpga;
    bool _corked;
    uint32_t _enabled_mask;
    uint32_t _safety_mask;
    AP_HAL::Util::safety_state _safety_state = AP_HAL::Util::SAFETY_DISARMED;
    uint32_t _safety_update_ms;
    uint8_t _safety_press_count;
    uint8_t _led_counter;
#endif
};
