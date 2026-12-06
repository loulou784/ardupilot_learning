#include "RCInput.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_RCProtocol/AP_RCProtocol.h>

using namespace QNX;

RCInput::RCInput()
{}

/*
  RC input comes from AP_RCProtocol, as on ChibiOS: a receiver on a
  serial port set to RCIN (SERIALn_PROTOCOL 23), eg. CRSF, SBUS through an
  inverter, DSM or SRXL.  On IcePilot, also PPM on the RC input pin,
  decoded by the FPGA.  With simulation on hardware, AP_RCProtocol's UDP backend
  simulates a receiver with the sticks centred and the throttle low, as
  in AP_HAL_SITL.

  With no receiver, there are no channels, so the vehicle sees no RC and
  its RC failsafe works; the previous stub reported centred sticks and a
  low throttle, as if a receiver were there.
 */
void RCInput::init()
{
    AP::RC().init();
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    IcePilotFPGA *fpga = IcePilotFPGA::get();
    if (fpga->init()) {
        _fpga = fpga;
    }
#endif
}

bool RCInput::new_input()
{
    if (AP::RC().new_input()) {
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
        _use_fpga = false;
#endif
        return true;
    }
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    uint16_t values[IcePilotFPGA::NUM_OUTPUTS];
    uint8_t num, counter;
    uint32_t frame_ms;
    if (_fpga != nullptr && _fpga->get_rcin(values, num, counter, frame_ms) &&
        (!_fpga_seen || counter != _fpga_counter)) {
        _fpga_seen = true;
        _fpga_counter = counter;
        memcpy(_fpga_values, values, num * sizeof(values[0]));
        _fpga_num = num;
        _use_fpga = true;
        return true;
    }
#endif
    return false;
}

uint8_t RCInput::num_channels()
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    if (_use_fpga) {
        return _fpga_num;
    }
#endif
    return AP::RC().num_channels();
}

uint16_t RCInput::read(uint8_t ch)
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    if (_use_fpga) {
        return ch < _fpga_num ? _fpga_values[ch] : 0;
    }
#endif
    return AP::RC().read(ch);
}

uint8_t RCInput::read(uint16_t* periods, uint8_t len)
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    if (_use_fpga) {
        for (uint8_t i = 0; i < len; i++) {
            periods[i] = read(i);
        }
        return MIN(len, _fpga_num);
    }
#endif
    AP::RC().read(periods, len);
    return MIN(len, num_channels());
}

const char *RCInput::protocol() const
{
#if HAL_QNX_ICEPILOT_FPGA_ENABLED
    if (_use_fpga) {
        return "PPM";
    }
#endif
    return AP::RC().detected_protocol_name();
}
