#include "IcePilotFPGA.h"

#if HAL_QNX_ICEPILOT_FPGA_ENABLED

#include <stdio.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

using namespace QNX;

extern const AP_HAL::HAL &hal;

// protocol major version this driver speaks
#define ICEPILOT_PROTOCOL_MAJOR 2
// bus callback period, and the longest gap between output writes
#define ICEPILOT_TIMER_US 5000
#define ICEPILOT_OUTPUT_REFRESH_MS 20

IcePilotFPGA *IcePilotFPGA::get()
{
    static IcePilotFPGA fpga;
    return &fpga;
}

/*
  one read of n registers from reg: the command byte, then 2 bytes per
  register, little-endian; MISO carries nothing during the command byte
 */
bool IcePilotFPGA::_read(uint8_t reg, uint16_t *values, uint8_t n)
{
    const uint8_t cmd = 0x80 | (reg & 0x7F);
    uint8_t buf[2 * 32];
    if (n > ARRAY_SIZE(buf) / 2 || !_dev->transfer(&cmd, 1, buf, 2 * n)) {
        return false;
    }
    for (uint8_t i = 0; i < n; i++) {
        values[i] = buf[2 * i] | (buf[2 * i + 1] << 8);
    }
    return true;
}

// one write of n registers from reg, auto-incrementing
bool IcePilotFPGA::_write(uint8_t reg, const uint16_t *values, uint8_t n)
{
    uint8_t buf[1 + 2 * 32];
    if (n > 32) {
        return false;
    }
    buf[0] = reg & 0x7F;
    for (uint8_t i = 0; i < n; i++) {
        buf[1 + 2 * i] = values[i] & 0xFF;
        buf[2 + 2 * i] = values[i] >> 8;
    }
    return _dev->transfer(buf, 1 + 2 * n, nullptr, 0);
}

/*
  ID "ICEP", a known major version, and a SCRATCH write read back: the
  FPGA is configured and the link works both ways
 */
bool IcePilotFPGA::_probe()
{
    uint16_t id[3];
    if (!_read(REG_ID_LO, id, 3)) {
        return false;
    }
    if (id[0] != 0x4349 || id[1] != 0x5045) {
        printf("IcePilot FPGA: no FPGA on SPI6 (ID %04x %04x, expected 4349 5045 \"ICEP\")\n",
               id[0], id[1]);
        return false;
    }
    if ((id[2] >> 8) != ICEPILOT_PROTOCOL_MAJOR) {
        printf("IcePilot FPGA: protocol %u.%u, this firmware needs %u.x\n",
               id[2] >> 8, id[2] & 0xFF, ICEPILOT_PROTOCOL_MAJOR);
        return false;
    }
    _version = id[2];
    const uint16_t pattern[] { 0xA55A, 0x5AA5 };
    for (uint16_t p : pattern) {
        uint16_t back = 0;
        if (!_write(REG_SCRATCH, &p, 1) || !_read(REG_SCRATCH, &back, 1) || back != p) {
            printf("IcePilot FPGA: SCRATCH wrote %04x, read %04x\n", p, back);
            return false;
        }
    }
    _read(REG_BUILD_ID, &_build_id, 1);
    return true;
}

bool IcePilotFPGA::init()
{
    if (_init_done) {
        return _present;
    }
    _init_done = true;

    _dev = hal.spi->get_device_ptr("fpga");
    if (_dev == nullptr) {
        printf("IcePilot FPGA: no SPI device \"fpga\" in the hwdef\n");
        return false;
    }
    _dev->set_speed(AP_HAL::Device::SPEED_LOW);
    bool found = false;
    for (uint8_t i = 0; i < 3 && !found; i++) {
        found = _probe();
    }
    if (!found) {
        printf("IcePilot FPGA: not found: no servo outputs, PPM input, safety switch, buzzer or LEDs\n");
        return false;
    }
    _dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    if (!_probe()) {
        printf("IcePilot FPGA: fails at the high SPI speed, staying at the low one\n");
        _dev->set_speed(AP_HAL::Device::SPEED_LOW);
    }
    printf("IcePilot FPGA: protocol %u.%u, build %04x\n",
           _version >> 8, _version & 0xFF, _build_id);

    // outputs off until RCOutput writes them; LEDs and buzzer as here
    _present = true;
    _dev->register_periodic_callback(ICEPILOT_TIMER_US,
                                     FUNCTOR_BIND_MEMBER(&IcePilotFPGA::_timer, void));
    return true;
}

void IcePilotFPGA::set_output(uint8_t ch, uint16_t period_us)
{
    if (ch < NUM_OUTPUTS) {
        _staged[ch] = period_us;
    }
}

void IcePilotFPGA::push_outputs()
{
    if (!_present) {
        return;
    }
    WITH_SEMAPHORE(_sem);
    if (memcmp(_outputs, _staged, sizeof(_outputs)) != 0) {
        memcpy(_outputs, _staged, sizeof(_outputs));
        _outputs_changed = true;
    }
}

void IcePilotFPGA::set_outputs_enabled(bool enabled)
{
    WITH_SEMAPHORE(_sem);
    const uint16_t control = enabled ? 1 : 0;
    if (control != _control) {
        _control = control;
        _regs_changed = true;
    }
}

void IcePilotFPGA::set_led(Led led, bool on)
{
    WITH_SEMAPHORE(_sem);
    const uint16_t leds = on ? (_leds | (1U << led)) : (_leds & ~(1U << led));
    if (leds != _leds) {
        _leds = leds;
        _regs_changed = true;
    }
}

bool IcePilotFPGA::get_led(Led led) const
{
    return (__atomic_load_n(&_leds, __ATOMIC_RELAXED) >> led) & 1;
}

void IcePilotFPGA::set_buzzer_hz(float hz)
{
    // tone period in us, 50 to 10000 (100 Hz to 20 kHz); 0 is silent
    uint16_t period = 0;
    if (hz >= 100 && hz <= 20000) {
        period = uint16_t(1e6f / hz + 0.5f);
    }
    WITH_SEMAPHORE(_sem);
    if (period != _buzzer) {
        _buzzer = period;
        _regs_changed = true;
    }
}

bool IcePilotFPGA::safety_pressed() const
{
    return (status() & STATUS_SAFETY_SW) != 0;
}

bool IcePilotFPGA::get_rcin(uint16_t *values, uint8_t &num, uint8_t &frame_counter,
                            uint32_t &frame_ms)
{
    WITH_SEMAPHORE(_sem);
    if (!_rcin_valid) {
        return false;
    }
    memcpy(values, _rcin_values, _rcin_num * sizeof(values[0]));
    num = _rcin_num;
    frame_counter = _rcin_counter;
    frame_ms = _rcin_frame_ms;
    return true;
}

/*
  the bus callback, at 200 Hz, with the SPI6 bus semaphore held
 */
void IcePilotFPGA::_timer()
{
    const uint32_t now_ms = AP_HAL::millis();
    uint32_t errors = 0;

    /*
      the reserved bits read 0: an FPGA that is not configured (held in
      reset, or reloading) leaves MISO floating, which reads all ones, and
      must not look like a pressed safety button
     */
    uint16_t status;
    if (_read(REG_STATUS, &status, 1) && (status & ~STATUS_VALID_MASK) == 0) {
        /*
          VALUES_WRITTEN clear after outputs were written: the FPGA was
          reloaded (CRESET, or a power glitch) and its registers are back
          to their reset values, so send them all again
         */
        if (_outputs_written && !(status & STATUS_VALUES_WRITTEN)) {
            WITH_SEMAPHORE(_sem);
            _outputs_changed = true;
            _regs_changed = true;
        }
        __atomic_store_n(&_status, status, __ATOMIC_RELAXED);
    } else {
        errors++;
    }

    // copy what the other threads set, then send it without the lock
    uint16_t outputs[NUM_OUTPUTS];
    uint16_t regs[3];
    bool send_outputs, send_regs;
    {
        WITH_SEMAPHORE(_sem);
        send_outputs = _outputs_changed ||
            (_outputs_written && now_ms - _last_output_write_ms >= ICEPILOT_OUTPUT_REFRESH_MS);
        _outputs_changed = false;
        memcpy(outputs, _outputs, sizeof(outputs));
        send_regs = _regs_changed;
        _regs_changed = false;
        regs[0] = _control;
        regs[1] = _leds;
        regs[2] = _buzzer;
    }

    if (send_outputs) {
        // the 16 channels in one 33-byte write; it also kicks the watchdog
        if (_write(REG_CH1, outputs, NUM_OUTPUTS)) {
            _outputs_written = true;
            _last_output_write_ms = now_ms;
        } else {
            WITH_SEMAPHORE(_sem);
            _outputs_changed = true;
            errors++;
        }
    }
    if (send_regs) {
        // CONTROL, LEDS and BUZZER are consecutive: one 7-byte write
        if (!_write(REG_CONTROL, regs, ARRAY_SIZE(regs))) {
            WITH_SEMAPHORE(_sem);
            _regs_changed = true;
            errors++;
        }
    }

    // PPM at 100 Hz: RCIN_STATUS and the 16 channels in one read
    if ((_tick++ & 1) == 0) {
        uint16_t rcin[1 + NUM_OUTPUTS];
        // RCIN_STATUS bits 7:5 are reserved, so read 0
        if (_read(REG_RCIN_STATUS, rcin, ARRAY_SIZE(rcin)) && (rcin[0] & 0x00E0) == 0) {
            const uint8_t num = MIN(rcin[0] & 0x1F, NUM_OUTPUTS);
            const uint8_t counter = rcin[0] >> 8;
            /*
              a frame is new when the counter moves; the counter is 0
              and there are no channels until the first good frame
             */
            if (num > 0 && (!_rcin_seen || counter != _last_rcin_counter)) {
                _rcin_seen = true;
                _last_rcin_counter = counter;
                WITH_SEMAPHORE(_sem);
                memcpy(_rcin_values, &rcin[1], num * sizeof(rcin[0]));
                _rcin_num = num;
                _rcin_counter = counter;
                _rcin_frame_ms = now_ms;
                _rcin_valid = true;
            }
        } else {
            errors++;
        }
    }

    if (errors) {
        __atomic_add_fetch(&_errors, errors, __ATOMIC_RELAXED);
    }
}

#endif // HAL_QNX_ICEPILOT_FPGA_ENABLED
