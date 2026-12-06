#pragma once

#include "AP_HAL_QNX.h"
#include "IcePilotFPGA.h"

class QNX::RCInput : public AP_HAL::RCInput {
public:
    RCInput();

    static RCInput *from(AP_HAL::RCInput *rcinput) {
        return static_cast<RCInput*>(rcinput);
    }

    void init() override;
    bool  new_input() override;
    uint8_t num_channels() override;
    uint16_t read(uint8_t ch) override;
    uint8_t read(uint16_t* periods, uint8_t len) override;
    const char *protocol() const override;

    // called by the scheduler's rcin thread, as on Linux; empty until
    // there is an RC input pin (3.8): AP_RCProtocol reads serial
    // receivers from the main thread
    virtual void _timer_tick() {}

#if HAL_QNX_ICEPILOT_FPGA_ENABLED
private:
    /*
      IcePilot: PPM on the RC input pin, decoded by the FPGA, which the
      FPGA object reads at 100 Hz.  A frame is new when the FPGA's frame
      counter moves; with no new frame, new_input() stays false, and the
      vehicle's RC failsafe follows, as with any receiver.  Serial
      receivers through AP_RCProtocol still work: the input is the one
      with the latest frame
     */
    IcePilotFPGA *_fpga;
    bool _use_fpga;
    bool _fpga_seen;
    uint8_t _fpga_counter;
    uint8_t _fpga_num;
    uint16_t _fpga_values[IcePilotFPGA::NUM_OUTPUTS];
#endif
};
