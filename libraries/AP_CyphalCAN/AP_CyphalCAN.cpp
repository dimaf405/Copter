#include "AP_CyphalCAN.h"

#if AP_CYPHALCAN_ENABLED

#include "AP_CyphalCAN_Protocol.h"
#include "AP_CyphalCAN_ServoProtocol.h"

#include <AP_CANManager/AP_CANManager.h>
#include <AP_CANManager/AP_CANSensor.h>
#include <AP_Math/AP_Math.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

#include <cmath>
#include <cstring>
#include <stdio.h>

extern const AP_HAL::HAL& hal;

namespace {
void advance_deadline(uint64_t &deadline_us, uint64_t now_us, uint32_t interval_us)
{
    // Preserve the schedule phase and skip missed slots without catch-up bursts.
    const uint64_t elapsed_periods = (now_us - deadline_us) / interval_us;
    deadline_us += (elapsed_periods + 1U) * interval_us;
}
}

class AP_CyphalCAN::ServoAux : public CANSensor {
public:
    explicit ServoAux(AP_CyphalCAN &owner) : CANSensor("CYServoAux"), _owner(owner) {}

    bool attach()
    {
        uint8_t driver_index;
        if (!AP::can().register_11bit_driver(AP_CAN::Protocol::CyphalCAN, this, driver_index)) {
            return false;
        }
        _driver = AP::can().get_driver(driver_index);
        return _driver != nullptr;
    }

    bool attached() const { return _driver != nullptr; }

    void handle_frame(AP_HAL::CANFrame &frame) override
    {
        _owner.handle_servo_frame(frame);
    }

    bool send(AP_HAL::CANFrame &frame, uint32_t tx_timeout_us)
    {
        return _driver != nullptr && _driver->write_aux_frame(frame, tx_timeout_us);
    }

private:
    AP_CyphalCAN &_owner;
    AP_CANDriver *_driver = nullptr;
};

const AP_Param::GroupInfo AP_CyphalCAN::var_info[] = {
    // @Param: NODE
    // @DisplayName: CyphalCAN controller node ID
    // @Description: Source node ID for ESC throttle messages. Valid values are 0 to 15, 126 and 127.
    // @Range: 0 127
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("NODE", 1, AP_CyphalCAN, _source_node_id, 10),

    // @Param: ESC_ID
    // @DisplayName: First CyphalCAN ESC feedback node ID
    // @Description: First ESC node ID for feedback indexing. Does not change throttle frame IDs, slots, or ESC node IDs.
    // @Range: 16 40
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("ESC_ID", 2, AP_CyphalCAN, _esc_base_id, 16),

    // @Param: ESC_RT
    // @DisplayName: CyphalCAN ESC throttle rate
    // @Description: Frequency of both four-motor throttle message groups.
    // @Units: Hz
    // @Range: 50 400
    // @User: Advanced
    AP_GROUPINFO("ESC_RT", 3, AP_CyphalCAN, _esc_rate_hz, 200),

    // @Param: POLES
    // @DisplayName: Motor pole pairs
    // @Description: Motor pole pairs for conversion of electrical frequency to mechanical RPM. Zero disables RPM reporting.
    // @Range: 0 64
    // @User: Advanced
    AP_GROUPINFO("POLES", 4, AP_CyphalCAN, _pole_pairs, 0),

    // @Param: ESC_BM
    // @DisplayName: CyphalCAN ESC channels
    // @Description: Motor throttle slot mask. Zero disables sending; otherwise both groups broadcast with unselected slots zero.
    // @Bitmask: 0:Motor 1,1:Motor 2,2:Motor 3,3:Motor 4,4:Motor 5,5:Motor 6,6:Motor 7,7:Motor 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("ESC_BM", 5, AP_CyphalCAN, _esc_mask, 0),

    // @Param: S_BM
    // @DisplayName: Standard CAN tilt servo mask
    // @Description: Enable vendor standard-frame CAN servos on the bus selected by S_AUX. Node IDs 1 to 4 follow physical SERVO1 to SERVO4 final PWM values. Zero disables the feature. Nonzero permits position control while disarmed when safety allows; complete mechanical calibration before use. Set node IDs separately with the vendor tool. FUNCTION=0 or PWM=0 stops sending positions but does not release servo torque.
    // @Bitmask: 0:SERVO1 node 1,1:SERVO2 node 2,2:SERVO3 node 3,3:SERVO4 node 4
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S_BM", 6, AP_CyphalCAN, _servo_mask, 0),

    // Index 7 was S_CAL; do not reuse.

    // @Param: S_RATE
    // @DisplayName: CAN tilt servo command rate
    // @Description: Position command rate for each selected servo. Independent of SERVO_RATE and ESC_RT. Position feedback is polled at 5 Hz and status at 1 Hz per selected servo.
    // @Units: Hz
    // @Range: 10 100
    // @User: Advanced
    AP_GROUPINFO("S_RATE", 8, AP_CyphalCAN, _servo_rate_hz, 50),

    // @Param: S1_Z
    // @DisplayName: CAN servo 1 zero angle PWM
    // @Description: Virtual PWM value corresponding to zero degrees of CAN servo node 1. Does not program the servo's stored mechanical center. Check with linkage disconnected.
    // @Units: us
    // @Range: 500 2500
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S1_Z", 9, AP_CyphalCAN, _servo_zero[0], 1500),

    // @Param: S2_Z
    // @DisplayName: CAN servo 2 zero angle PWM
    // @Description: Virtual PWM value corresponding to zero degrees of CAN servo node 2. Does not program the servo's stored mechanical center.
    // @Units: us
    // @Range: 500 2500
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S2_Z", 10, AP_CyphalCAN, _servo_zero[1], 1500),

    // @Param: S3_Z
    // @DisplayName: CAN servo 3 zero angle PWM
    // @Description: Virtual PWM value corresponding to zero degrees of CAN servo node 3. Does not program the servo's stored mechanical center.
    // @Units: us
    // @Range: 500 2500
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S3_Z", 11, AP_CyphalCAN, _servo_zero[2], 1500),

    // @Param: S4_Z
    // @DisplayName: CAN servo 4 zero angle PWM
    // @Description: Virtual PWM value corresponding to zero degrees of CAN servo node 4. Does not program the servo's stored mechanical center.
    // @Units: us
    // @Range: 500 2500
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S4_Z", 12, AP_CyphalCAN, _servo_zero[3], 1500),

    // @Param: S_SPAN
    // @DisplayName: CAN servo PWM travel per 100 degrees
    // @Description: PWM change corresponding to 100 degrees. Position in 0.1 degrees is (PWM-Sn_Z)*1000/S_SPAN. Default 1000 matches 500/1500/2500 us for -100/0/100 degrees. Out-of-range targets are rejected, not clipped. Confirm the new servo's mechanical calibration before use.
    // @Units: us
    // @Range: 100 2000
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S_SPAN", 13, AP_CyphalCAN, _servo_span, 1000),

    // @Param: S_AUX
    // @DisplayName: Tilt servos on a secondary CAN protocol
    // @Description: Route only standard-frame servo commands and feedback through the bus whose CAN_Dn_PROTOCOL2 is 15. Its primary driver must support secondary protocols, such as DroneCAN. All devices on that bus must use the same bitrate. Zero uses this CyphalCAN driver's own bus. ESC traffic always uses this driver's own bus.
    // @Values: 0:Own bus,1:Secondary protocol bus
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("S_AUX", 14, AP_CyphalCAN, _servo_aux_enabled, 0),

    // @Param: MAP1
    // @DisplayName: CAN throttle slot 1 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 1, which is the ESC whose node ID equals ESC_ID. Zero keeps the default order so slot 1 sources motor 1. The throttle frame itself is still broadcast; the slot value is what changes.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP1", 15, AP_CyphalCAN, _motor_map[0], 0),

    // @Param: MAP2
    // @DisplayName: CAN throttle slot 2 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 2, which is the ESC whose node ID equals ESC_ID plus 1. Zero keeps the default order so slot 2 sources motor 2.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP2", 16, AP_CyphalCAN, _motor_map[1], 0),

    // @Param: MAP3
    // @DisplayName: CAN throttle slot 3 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 3, which is the ESC whose node ID equals ESC_ID plus 2. Zero keeps the default order so slot 3 sources motor 3.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP3", 17, AP_CyphalCAN, _motor_map[2], 0),

    // @Param: MAP4
    // @DisplayName: CAN throttle slot 4 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 4, which is the ESC whose node ID equals ESC_ID plus 3. Zero keeps the default order so slot 4 sources motor 4.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP4", 18, AP_CyphalCAN, _motor_map[3], 0),

    // @Param: MAP5
    // @DisplayName: CAN throttle slot 5 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 5, which is the ESC whose node ID equals ESC_ID plus 4. Zero keeps the default order so slot 5 sources motor 5.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP5", 19, AP_CyphalCAN, _motor_map[4], 0),

    // @Param: MAP6
    // @DisplayName: CAN throttle slot 6 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 6, which is the ESC whose node ID equals ESC_ID plus 5. Zero keeps the default order so slot 6 sources motor 6.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP6", 20, AP_CyphalCAN, _motor_map[5], 0),

    // @Param: MAP7
    // @DisplayName: CAN throttle slot 7 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 7, which is the ESC whose node ID equals ESC_ID plus 6. Zero keeps the default order so slot 7 sources motor 7.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP7", 21, AP_CyphalCAN, _motor_map[6], 0),

    // @Param: MAP8
    // @DisplayName: CAN throttle slot 8 motor source
    // @Description: Logical motor number (1 to 8) whose throttle value fills CAN throttle slot 8, which is the ESC whose node ID equals ESC_ID plus 7. Zero keeps the default order so slot 8 sources motor 8.
    // @Range: 0 8
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("MAP8", 22, AP_CyphalCAN, _motor_map[7], 0),

    // @Param: ESC_VMIN
    // @DisplayName: CyphalCAN ESC minimum bus voltage for arming
    // @Description: Minimum CAN bus voltage, in Volts, required before arming is allowed. Zero disables the check. Set to roughly 3.5V per cell (42.0V for 12S).
    // @Units: V
    // @Range: 0 100
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("ESC_VMIN", 23, AP_CyphalCAN, _esc_vmin, 0.0f),

    // @Param: ESC_VMAX
    // @DisplayName: CyphalCAN ESC maximum bus voltage for arming
    // @Description: Maximum CAN bus voltage, in Volts, allowed before arming. Zero disables the check. Set to roughly 4.25V per cell (51.0V for 12S).
    // @Units: V
    // @Range: 0 100
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("ESC_VMAX", 24, AP_CyphalCAN, _esc_vmax, 0.0f),

    AP_GROUPEND
};

AP_CyphalCAN::AP_CyphalCAN(uint8_t driver_index) :
    _driver_index(driver_index)
{
    AP_Param::setup_object_defaults(this, var_info);
}

AP_CyphalCAN *AP_CyphalCAN::get_cyphalcan(uint8_t driver_index)
{
    if (driver_index >= AP::can().get_num_drivers() ||
        AP::can().get_driver_type(driver_index) != AP_CAN::Protocol::CyphalCAN) {
        return nullptr;
    }
    return static_cast<AP_CyphalCAN *>(AP::can().get_driver(driver_index));
}

bool AP_CyphalCAN::add_interface(AP_HAL::CANIface *can_iface)
{
    if (_can_iface != nullptr || can_iface == nullptr || !can_iface->is_initialized()) {
        return false;
    }
    if (!can_iface->set_event_handle(&_can_event)) {
        return false;
    }
    _can_iface = can_iface;
    return true;
}

void AP_CyphalCAN::init(uint8_t driver_index)
{
    if (_initialized || _can_iface == nullptr || driver_index != _driver_index) {
        return;
    }
    _active_source_node_id = _source_node_id;
    _active_esc_base_id = _esc_base_id;
    _active_esc_mask = _esc_mask;
    _active_servo_mask = _servo_mask;
    _active_servo_aux = _servo_aux_enabled;
    _active_servo_span = _servo_span;
    for (uint8_t i = 0; i < 4; i++) {
        _active_servo_zero[i] = _servo_zero[i];
    }
    for (uint8_t i = 0; i < NUM_ESCS; i++) {
        _active_motor_map[i] = _motor_map[i];
    }
    if (_active_servo_aux == 1 && _active_servo_mask > 0) {
        _servo_aux = NEW_NOTHROW ServoAux(*this);
        if (_servo_aux != nullptr) {
            _servo_aux->attach();
        }
    }
    snprintf(_thread_name, sizeof(_thread_name), "CyphalCAN_%u", driver_index);
    _initialized = hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_CyphalCAN::loop, void),
                                                 _thread_name, 4096,
                                                 AP_HAL::Scheduler::PRIORITY_MAIN, 1);
}

uint8_t AP_CyphalCAN::motor_index_for_slot(uint8_t slot) const
{
    if (slot >= NUM_ESCS) {
        return 0;
    }
    const int8_t source = _active_motor_map[slot];
    if (source >= 1 && source <= NUM_ESCS) {
        return uint8_t(source - 1);
    }
    return slot;
}

void AP_CyphalCAN::SRV_push()
{
    uint16_t motor_throttle[NUM_ESCS] {};
    for (uint8_t i = 0; i < NUM_ESCS; i++) {
        const SRV_Channel::Function motor_function = SRV_Channels::get_motor_function(i);
        uint16_t pwm;
        if (!SRV_Channels::get_output_pwm(motor_function, pwm)) {
            continue;
        }
        const float scaled = hal.rcout->scale_esc_to_unity(pwm);
        if (std::isfinite(scaled)) {
            motor_throttle[i] = uint16_t(lroundf(constrain_float((scaled + 1.0f) * 1024.0f, 0.0f, 2048.0f)));
        }
    }

    uint16_t throttle[NUM_ESCS] {};
    const uint16_t esc_mask = _active_esc_mask;
    for (uint8_t slot = 0; slot < NUM_ESCS; slot++) {
        if ((esc_mask & (1U << slot)) == 0) {
            continue;
        }
        throttle[slot] = motor_throttle[motor_index_for_slot(slot)];
    }

    int16_t servo_target[4] {};
    uint8_t servo_valid_mask = 0;
    for (uint8_t i = 0; i < 4; i++) {
        const SRV_Channel *const channel = SRV_Channels::srv_channel(i);
        if ((_active_servo_mask & (1U << i)) == 0 || channel == nullptr ||
            channel->get_function() == SRV_Channel::k_none) {
            continue;
        }
        const uint16_t pwm = channel->get_output_pwm();
        if (channel->get_function() == SRV_Channel::k_motor_tilt &&
            channel->get_output_min() < channel->get_output_max() &&
            pwm >= channel->get_output_min() && pwm <= channel->get_output_max() &&
            AP_CyphalCAN_ServoProtocol::pwm_to_position(pwm, _active_servo_zero[i],
                                                        _active_servo_span, servo_target[i])) {
            servo_valid_mask |= 1U << i;
        }
    }

    WITH_SEMAPHORE(_state_sem);
    memcpy(_throttle, throttle, sizeof(_throttle));
    memcpy(_servo_target, servo_target, sizeof(_servo_target));
    _servo_valid_mask = servo_valid_mask;
    _last_push_us = AP_HAL::micros();
}

bool AP_CyphalCAN::send_frame(const AP_HAL::CANFrame &frame, uint32_t tx_timeout_us)
{
    bool read_select = false;
    bool write_select = true;
    // Do not spend a transmit slot waiting for queue space.
    if (!_can_iface->select(read_select, write_select, &frame, AP_HAL::micros64()) || !write_select) {
        return false;
    }
    const uint64_t deadline_us = AP_HAL::micros64() + tx_timeout_us;
    return _can_iface->send(frame, deadline_us, AP_HAL::CANIface::AbortOnError) == 1;
}

bool AP_CyphalCAN::read_frame(AP_HAL::CANFrame &frame, uint32_t timeout_us)
{
    bool read_select = true;
    bool write_select = false;
    if (!_can_iface->select(read_select, write_select, nullptr, AP_HAL::micros64() + timeout_us) ||
        !read_select) {
        return false;
    }
    uint64_t timestamp_us;
    AP_HAL::CANIface::CanIOFlags flags {};
    return _can_iface->receive(frame, timestamp_us, flags) == 1;
}

void AP_CyphalCAN::send_throttle()
{
    if (_active_esc_mask == 0) {
        return;
    }
    uint16_t throttle[NUM_ESCS] {};
    {
        WITH_SEMAPHORE(_state_sem);
        if (hal.util->get_soft_armed() &&
            hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED &&
            !SRV_Channels::get_emergency_stop() &&
            _last_push_us != 0 &&
            (AP_HAL::micros() - _last_push_us) < OUTPUT_TIMEOUT_US) {
            memcpy(throttle, _throttle, sizeof(throttle));
        }
    }

    const uint16_t esc_mask = _active_esc_mask;
    const uint32_t tx_timeout_us = 1000000U / constrain_int16(_esc_rate_hz, 50, 400);
    for (uint8_t group = 0; group < 2; group++) {
        uint16_t group_throttle[4] {};
        for (uint8_t i = 0; i < 4; i++) {
            const uint8_t idx = group * 4 + i;
            if ((esc_mask & (1U << idx)) != 0) {
                group_throttle[i] = throttle[idx];
            }
        }
        AP_HAL::CANFrame frame;
        if (AP_CyphalCAN_Protocol::make_throttle_frame(group, _active_source_node_id,
                                                        _transfer_id[group], group_throttle, frame) &&
            send_frame(frame, tx_timeout_us)) {
            _transfer_id[group] = (_transfer_id[group] + 1U) & 31U;
        }
    }
}

void AP_CyphalCAN::send_servos()
{
    if (_active_servo_mask <= 0 || _active_servo_mask > 15 ||
        hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED ||
        SRV_Channels::get_emergency_stop()) {
        return;
    }
    int16_t targets[4] {};
    uint8_t valid_mask;
    {
        WITH_SEMAPHORE(_state_sem);
        if (_last_push_us == 0 || AP_HAL::micros() - _last_push_us >= OUTPUT_TIMEOUT_US) {
            return;
        }
        valid_mask = _servo_valid_mask;
        memcpy(targets, _servo_target, sizeof(targets));
    }
    // Servo positioning is allowed while disarmed, like the original PWM outputs.
    // No torque-disable command is defined in the supplied vendor protocol.
    for (uint8_t i = 0; i < 4; i++) {
        if ((valid_mask & (1U << i)) == 0) {
            continue;
        }
        AP_HAL::CANFrame frame;
        if (AP_CyphalCAN_ServoProtocol::make_position(i + 1, targets[i], frame) && !send_servo_frame(frame)) {
            WITH_SEMAPHORE(_state_sem);
            _servo_tx_failures++;
            _servo_tx_fail_ms = AP_HAL::millis();
        }
    }
}

void AP_CyphalCAN::poll_servos()
{
    if (_active_servo_mask <= 0 || _active_servo_mask > 15) {
        return;
    }
    // 24 requests/s: five position reads and one status read per node per second.
    // Only one request is issued per slot; position writes have no SDO response.
    const uint8_t index = _servo_poll_index;
    const bool status = _servo_poll_count == 5;
    if ((_active_servo_mask & (1U << index)) != 0) {
        AP_HAL::CANFrame frame;
        if (AP_CyphalCAN_ServoProtocol::make_read(index + 1, status, frame) && !send_servo_frame(frame)) {
            WITH_SEMAPHORE(_state_sem);
            _servo_tx_failures++;
            _servo_tx_fail_ms = AP_HAL::millis();
        }
    }
    _servo_poll_index = (_servo_poll_index + 1U) % 4U;
    if (_servo_poll_index == 0) {
        _servo_poll_count = (_servo_poll_count + 1U) % 6U;
    }
}

void AP_CyphalCAN::log_servos()
{
#if HAL_LOGGING_ENABLED
    if (_active_servo_mask <= 0 || _active_servo_mask > 15) {
        return;
    }
    ServoState states[4];
    int16_t targets[4];
    uint32_t tx_failures;
    uint8_t valid_mask;
    {
        WITH_SEMAPHORE(_state_sem);
        memcpy(states, _servos, sizeof(states));
        memcpy(targets, _servo_target, sizeof(targets));
        tx_failures = _servo_tx_failures;
        valid_mask = _servo_valid_mask;
    }
    for (uint8_t i = 0; i < 4; i++) {
        if ((_active_servo_mask & (1U << i)) == 0) {
            continue;
        }
        const auto &state = states[i];
        // Flags: target valid, position fresh, status fresh, low-voltage in window.
        const uint8_t flags = ((valid_mask >> i) & 1U) |
                              ((state.position_ms != 0 && AP_HAL::millis() - state.position_ms < SERVO_POSITION_TIMEOUT_MS) ? 2U : 0U) |
                              ((state.status_ms != 0 && AP_HAL::millis() - state.status_ms < SERVO_STATUS_TIMEOUT_MS) ? 4U : 0U) |
                              ((state.low_voltage_ms != 0 && AP_HAL::millis() - state.low_voltage_ms < SERVO_FAULT_WINDOW_MS) ? 8U : 0U);
        AP::logger().Write("CSRV", "TimeUS,Bus,Node,Target,Pos,Cur,Temp,Flags,Err,TxFail", "QBBhhHbBII",
                           AP_HAL::micros64(), uint8_t(_driver_index + 1), uint8_t(i + 1),
                           targets[i], state.position_ddeg, state.current_cA, state.temperature_C,
                           flags, state.abort_code, tx_failures);
    }
#endif
}

bool AP_CyphalCAN::send_servo_frame(AP_HAL::CANFrame &frame)
{
    if (_active_servo_aux != 0) {
        return _active_servo_aux == 1 && _servo_aux != nullptr && _servo_aux->send(frame, SERVO_TX_TIMEOUT_US);
    }
    return send_frame(frame, SERVO_TX_TIMEOUT_US);
}

bool AP_CyphalCAN::handle_servo_frame(const AP_HAL::CANFrame &frame)
{
    AP_CyphalCAN_ServoProtocol::Feedback servo_feedback;
    if (_active_servo_mask > 0 && _active_servo_mask <= 15 &&
        AP_CyphalCAN_ServoProtocol::decode(frame, servo_feedback) &&
        (_active_servo_mask & (1U << (servo_feedback.node - 1U))) != 0) {
        WITH_SEMAPHORE(_state_sem);
        auto &state = _servos[servo_feedback.node - 1U];
        switch (servo_feedback.type) {
        case AP_CyphalCAN_ServoProtocol::FeedbackType::Position:
            state.position_ddeg = servo_feedback.position_ddeg;
            state.position_ms = AP_HAL::millis();
            break;
        case AP_CyphalCAN_ServoProtocol::FeedbackType::Status:
            state.current_cA = servo_feedback.current_cA;
            state.temperature_C = servo_feedback.temperature_C;
            state.status_ms = AP_HAL::millis();
            break;
        case AP_CyphalCAN_ServoProtocol::FeedbackType::LowVoltage:
            state.low_voltage = true;
            state.low_voltage_ms = AP_HAL::millis();
            break;
        case AP_CyphalCAN_ServoProtocol::FeedbackType::Abort:
            state.abort_code = servo_feedback.abort_code;
            state.abort_ms = AP_HAL::millis();
            break;
        }
        return true;
    }
    return false;
}

void AP_CyphalCAN::handle_frame(const AP_HAL::CANFrame &frame)
{
    if (_active_servo_aux == 0 && handle_servo_frame(frame)) {
        return;
    }
    AP_CyphalCAN_Protocol::Feedback6160 status;
    AP_CyphalCAN_Protocol::Feedback6161 feedback;
    AP_CyphalCAN_Protocol::Heartbeat heartbeat;

    if (AP_CyphalCAN_Protocol::decode_feedback_6160(frame, status)) {
        const int16_t idx = status.source_node_id - _active_esc_base_id;
        if (idx < 0 || idx >= NUM_ESCS) {
            return;
        }
        {
            WITH_SEMAPHORE(_state_sem);
            _escs[idx].status = status.status;
            _escs[idx].status_ms = AP_HAL::millis();
        }
#if HAL_WITH_ESC_TELEM
        const uint8_t motor = motor_index_for_slot(uint8_t(idx));
        TelemetryData data {};
        data.current = status.bus_current_dA * 0.1f;
        update_telem_data(motor, data, CURRENT);
        if (_pole_pairs > 0) {
            update_rpm(motor, status.electrical_frequency_dHz * 6.0f / _pole_pairs);
        }
#endif
    } else if (AP_CyphalCAN_Protocol::decode_feedback_6161(frame, feedback)) {
        const int16_t idx = feedback.source_node_id - _active_esc_base_id;
        if (idx < 0 || idx >= NUM_ESCS) {
            return;
        }
        {
            WITH_SEMAPHORE(_state_sem);
            _escs[idx].output_throttle = feedback.output_throttle;
            // bus_voltage_dV is deci-volts; ignore a negative (invalid) reading
            // so it cannot wrap into a huge value in the unsigned field.
            _escs[idx].bus_voltage_dV = feedback.bus_voltage_dV > 0 ? uint16_t(feedback.bus_voltage_dV) : 0;
            _escs[idx].feedback_ms = AP_HAL::millis();
        }
#if HAL_WITH_ESC_TELEM
        const uint8_t motor = motor_index_for_slot(uint8_t(idx));
        TelemetryData data {};
        data.voltage = feedback.bus_voltage_dV * 0.1f;
        data.temperature_cdeg = feedback.mos_temperature_c * 100;
        data.motor_temp_cdeg = feedback.motor_temperature_c * 100;
        update_telem_data(motor, data, VOLTAGE | TEMPERATURE | MOTOR_TEMPERATURE);
#endif
    } else if (AP_CyphalCAN_Protocol::decode_heartbeat_7509(frame, heartbeat)) {
        const int16_t idx = heartbeat.source_node_id - _active_esc_base_id;
        if (idx < 0 || idx >= NUM_ESCS) {
            return;
        }
        WITH_SEMAPHORE(_state_sem);
        _escs[idx].health = heartbeat.health;
        _escs[idx].mode = heartbeat.mode;
        _escs[idx].heartbeat_ms = AP_HAL::millis();
    }
}

void AP_CyphalCAN::report_bus_voltage()
{
    float lo = 0.0f;
    bool have = false;
    {
        WITH_SEMAPHORE(_state_sem);
        for (uint8_t i = 0; i < NUM_ESCS; i++) {
            if ((_active_esc_mask & (1U << i)) == 0) {
                continue;
            }
            const ESCState &esc = _escs[i];
            if (esc.bus_voltage_dV == 0 ||
                (AP_HAL::millis() - esc.feedback_ms) > FEEDBACK_TIMEOUT_MS) {
                continue;
            }
            const float v = esc.bus_voltage_dV * 0.1f;
            if (!have || v < lo) { lo = v; }
            have = true;
        }
    }
    if (have) {
        gcs().send_named_float("CESC_V", lo);
    }
}

void AP_CyphalCAN::loop()
{
    uint64_t next_tx_us = AP_HAL::micros64();
    uint64_t next_servo_us = next_tx_us;
    uint64_t next_poll_us = next_tx_us;
    uint64_t next_log_us = next_tx_us;
    uint64_t next_voltage_us = next_tx_us;
    while (true) {
        uint64_t now_us = AP_HAL::micros64();
        if (now_us >= next_tx_us) {
            send_throttle();
            const uint16_t rate_hz = constrain_int16(_esc_rate_hz, 50, 400);
            now_us = AP_HAL::micros64();
            advance_deadline(next_tx_us, now_us, 1000000U / rate_hz);
        }
        if (now_us >= next_servo_us) {
            send_servos();
            now_us = AP_HAL::micros64();
            advance_deadline(next_servo_us, now_us, 1000000U / constrain_int16(_servo_rate_hz, 10, 100));
        }
        if (now_us >= next_poll_us) {
            poll_servos();
            now_us = AP_HAL::micros64();
            advance_deadline(next_poll_us, now_us, 41666U);
        }
        if (now_us >= next_log_us) {
            log_servos();
            now_us = AP_HAL::micros64();
            advance_deadline(next_log_us, now_us, 1000000U);
        }
        if (now_us >= next_voltage_us) {
            report_bus_voltage();
            now_us = AP_HAL::micros64();
            advance_deadline(next_voltage_us, now_us, 1000000U);
        }

        const uint64_t next_event_us = MIN(MIN(next_tx_us, next_servo_us), MIN(next_poll_us, MIN(next_log_us, next_voltage_us)));
        now_us = AP_HAL::micros64();
        const uint64_t remaining_us = next_event_us > now_us ? next_event_us - now_us : 0;
        const uint32_t wait_us = uint32_t(MIN(remaining_us, uint64_t(1000)));
        AP_HAL::CANFrame frame;
        if (read_frame(frame, wait_us)) {
            handle_frame(frame);
            for (uint8_t i = 0; i < 31 && read_frame(frame, 0); i++) {
                handle_frame(frame);
            }
        }
    }
}

bool AP_CyphalCAN::prearm_check(char *reason, uint8_t reason_len) const
{
    if (!_initialized || _can_iface == nullptr) {
        snprintf(reason, reason_len, "driver not initialized");
        return false;
    }
    if (_source_node_id != _active_source_node_id ||
        _esc_base_id != _active_esc_base_id || _esc_mask != _active_esc_mask ||
        _servo_mask != _active_servo_mask ||
        _servo_span != _active_servo_span || _servo_aux_enabled != _active_servo_aux) {
        snprintf(reason, reason_len, "reboot required after parameter change");
        return false;
    }
    for (uint8_t i = 0; i < NUM_ESCS; i++) {
        if (_motor_map[i] != _active_motor_map[i]) {
            snprintf(reason, reason_len, "reboot required after parameter change");
            return false;
        }
    }
    if (_active_source_node_id < 0 ||
        (_active_source_node_id > 15 && _active_source_node_id != 126 && _active_source_node_id != 127)) {
        snprintf(reason, reason_len, "invalid controller node ID");
        return false;
    }
    if (_active_esc_base_id < 16 || _active_esc_base_id > 40) {
        snprintf(reason, reason_len, "invalid first ESC node ID");
        return false;
    }
    if ((_active_esc_mask & 0xFF) == 0 || (_active_esc_mask & ~0xFF) != 0) {
        snprintf(reason, reason_len, "invalid ESC channel mask");
        return false;
    }
    for (uint8_t i = 0; i < NUM_ESCS; i++) {
        if ((_active_esc_mask & (1U << i)) != 0 &&
            (_active_motor_map[i] < 0 || _active_motor_map[i] > NUM_ESCS)) {
            snprintf(reason, reason_len, "invalid ESC motor map");
            return false;
        }
    }
    {
        // Active ESC slots must map to distinct logical motors covering the active set,
        // so one motor value is never sent twice and no active motor is left undriven.
        uint8_t source_seen = 0;
        const uint8_t active_set = uint8_t(_active_esc_mask & 0xFF);
        for (uint8_t i = 0; i < NUM_ESCS; i++) {
            if ((active_set & (1U << i)) == 0) {
                continue;
            }
            const uint8_t motor = motor_index_for_slot(i);
            if ((active_set & (1U << motor)) == 0) {
                snprintf(reason, reason_len, "ESC motor source outside active channels");
                return false;
            }
            const uint8_t bit = uint8_t(1U << motor);
            if ((source_seen & bit) != 0) {
                snprintf(reason, reason_len, "duplicate ESC motor source");
                return false;
            }
            source_seen |= bit;
        }
        if (source_seen != active_set) {
            snprintf(reason, reason_len, "ESC motor map incomplete");
            return false;
        }
    }
    if (_esc_rate_hz < 50 || _esc_rate_hz > 400) {
        snprintf(reason, reason_len, "invalid ESC command rate");
        return false;
    }
    if (_pole_pairs < 0 || _pole_pairs > 64) {
        snprintf(reason, reason_len, "invalid motor pole pairs");
        return false;
    }

    const uint32_t now_ms = AP_HAL::millis();
    WITH_SEMAPHORE(_state_sem);
    if (_active_servo_mask < 0 || _active_servo_mask > 15 ||
        _servo_rate_hz < 10 || _servo_rate_hz > 100 || _active_servo_aux < 0 || _active_servo_aux > 1) {
        snprintf(reason, reason_len, "invalid CAN servo parameters");
        return false;
    }
    if (_active_servo_aux == 1 && _active_servo_mask > 0 &&
        (_servo_aux == nullptr || !_servo_aux->attached())) {
        snprintf(reason, reason_len, "CAN servo secondary protocol unavailable");
        return false;
    }
    for (uint8_t i = 0; i < 4; i++) {
        if (_servo_zero[i] != _active_servo_zero[i]) {
            snprintf(reason, reason_len, "reboot after servo calibration change");
            return false;
        }
        if ((_active_servo_mask & (1U << i)) == 0) {
            continue;
        }
        const auto *channel = SRV_Channels::srv_channel(i);
        if (channel != nullptr && channel->get_function() == SRV_Channel::k_none) {
            continue;
        }
        int16_t endpoint;
        if (channel == nullptr || channel->get_function() != SRV_Channel::k_motor_tilt ||
            channel->get_output_min() >= channel->get_output_max() ||
            !AP_CyphalCAN_ServoProtocol::pwm_to_position(channel->get_output_min(), _active_servo_zero[i],
                                                        _active_servo_span, endpoint) ||
            !AP_CyphalCAN_ServoProtocol::pwm_to_position(channel->get_output_max(), _active_servo_zero[i],
                                                        _active_servo_span, endpoint)) {
            snprintf(reason, reason_len, "CAN servo %u function or travel invalid", i + 1);
            return false;
        }
        const auto &servo = _servos[i];
        if (servo.position_ms == 0 || now_ms - servo.position_ms >= SERVO_POSITION_TIMEOUT_MS ||
            servo.status_ms == 0 || now_ms - servo.status_ms >= SERVO_STATUS_TIMEOUT_MS) {
            snprintf(reason, reason_len, "CAN servo %u feedback missing", i + 1);
            return false;
        }
        const bool active_low_voltage = servo.low_voltage_ms != 0 &&
                                        now_ms - servo.low_voltage_ms < SERVO_FAULT_WINDOW_MS;
        const bool active_abort = servo.abort_ms != 0 &&
                                  now_ms - servo.abort_ms < SERVO_FAULT_WINDOW_MS;
        const bool active_tx_fail = _servo_tx_fail_ms != 0 &&
                                    now_ms - _servo_tx_fail_ms < SERVO_FAULT_WINDOW_MS;
        if (active_low_voltage || active_abort || active_tx_fail) {
            snprintf(reason, reason_len, "CAN servo %u fault; inspect CSRV log", i + 1);
            return false;
        }
        if (_last_push_us == 0 || AP_HAL::micros() - _last_push_us >= OUTPUT_TIMEOUT_US ||
            (_servo_valid_mask & (1U << i)) == 0) {
            snprintf(reason, reason_len, "CAN servo %u target invalid", i + 1);
            return false;
        }
    }
    for (uint8_t i = 0; i < NUM_ESCS; i++) {
        if ((_active_esc_mask & (1U << i)) == 0) {
            continue;
        }
        const ESCState &esc = _escs[i];
        const uint8_t motor = motor_index_for_slot(i);
        if (!SRV_Channels::function_assigned(SRV_Channels::get_motor_function(motor))) {
            snprintf(reason, reason_len, "motor %u function missing", motor + 1);
            return false;
        }
        if (esc.status_ms == 0 || (now_ms - esc.status_ms) > STATUS_TIMEOUT_MS ||
            esc.feedback_ms == 0 || (now_ms - esc.feedback_ms) > FEEDBACK_TIMEOUT_MS ||
            esc.heartbeat_ms == 0 || (now_ms - esc.heartbeat_ms) > HEARTBEAT_TIMEOUT_MS) {
            snprintf(reason, reason_len, "ESC %u telemetry missing", i + 1);
            return false;
        }
        constexpr uint16_t FAULT_MASK = 0xDFF7;
        // Heartbeat mode 0 is operational and 1 is the idle/stopped state reported while
        // disarmed; treat both as ready. Only modes 2 and 3 are considered not ready.
        // output_throttle is intentionally NOT checked: it is a run-time value that
        // lingers above zero while a just-disarmed motor spools down, so gating arming
        // on it falsely blocks re-arm right after disarm. ESC faults are covered by
        // status/health/mode above, and the flight controller already commands zero
        // throttle whenever disarmed.
        if ((esc.status & FAULT_MASK) != 0 || (esc.status & (1U << 3)) == 0 ||
            esc.health != 0 || esc.mode > 1) {
            snprintf(reason, reason_len, "ESC %u not ready", i + 1);
            return false;
        }
    }

    // Bus voltage arming protection. The low limit is checked against the minimum
    // reported bus voltage and the high limit against the maximum so that spread
    // between ESC measurements cannot hide a weak or over-charged pack.
    const float vmin = _esc_vmin.get();
    const float vmax = _esc_vmax.get();
    if (vmin > 0.0f || vmax > 0.0f) {
        float lo = 0.0f;
        float hi = 0.0f;
        bool have = false;
        for (uint8_t i = 0; i < NUM_ESCS; i++) {
            if ((_active_esc_mask & (1U << i)) == 0) {
                continue;
            }
            const ESCState &esc = _escs[i];
            if (esc.bus_voltage_dV == 0 || (now_ms - esc.feedback_ms) > FEEDBACK_TIMEOUT_MS) {
                continue;
            }
            const float v = esc.bus_voltage_dV * 0.1f;
            if (!have || v < lo) { lo = v; }
            if (!have || v > hi) { hi = v; }
            have = true;
        }
        if (have) {
            if (vmin > 0.0f && lo < vmin) {
                snprintf(reason, reason_len, "ESC voltage %.1fV below %.1fV", lo, vmin);
                return false;
            }
            if (vmax > 0.0f && hi > vmax) {
                snprintf(reason, reason_len, "ESC voltage %.1fV above %.1fV", hi, vmax);
                return false;
            }
        }
    }
    return true;
}

#endif // AP_CYPHALCAN_ENABLED
