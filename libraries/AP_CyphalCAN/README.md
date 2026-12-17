# CyphalCAN ESC support

This driver implements the ESC message subset of `CyphalCAN协议-V1.0.2-2024`: throttle subjects 6152 and 6153, feedback subjects 6160 and 6161, and heartbeat subject 7509. It uses Cyphal/CAN v1 message framing on classic 29-bit CAN. It does not implement the document's register, node-information, file-transfer, firmware-update, or node-ID-setting services. It does not share a CAN bus with DroneCAN v0 devices.

It optionally supports the separate vendor standard-frame protocol in `舵机CAN总线通信协议（标准帧）` on the same physical bus. Servo nodes 1 through 4 follow the final physical SERVO1 through SERVO4 output values, converted to signed angles. This is not a Cyphal servo or a general CANopen master. The feature defaults off. A nonzero S_BM enables feedback polling and position output when safety permits, including while disarmed; complete mechanical calibration before powering the servos. See [CAN servo calibration, setup and bus load testing](CAN倾转舵机-接入与负载测试.md). The protocol provides no documented torque-disable command or loss-of-communication action; stopping position commands does not guarantee torque release.

The current CUAV-X7 setup uses CAN1 at 1 Mbit/s for the DroneCAN power module and GPS, and CAN2 at 500 kbit/s for eight ESCs and four tilt servos. Load `ArduPlane/BenchDemo-倾转CAN2.parm` and reboot to select `CAN_D2_CY_S_AUX=0`, disable the old CAN1 secondary protocol, and set ESC commands to 200 Hz and servo commands to 50 Hz. The preset enables all four servos, so complete mechanical calibration and prepare for movement before applying servo power. The former S_CAL parameter has been removed; stored values no longer gate output. Flashing firmware does not replace stored routing parameters.

The optional `S_AUX=1` route through `CAN_D1_PROTOCOL2=15` remains available for alternative wiring. Run `python3 libraries/AP_CyphalCAN/tests/can1_servo_sitl.py --preset ArduPlane/BenchDemo-倾转CAN2.parm` after building SITL Plane to check the current migration preset with position output enabled. Running the script without `--preset` also checks the optional auxiliary route and feedback isolation.

For X7 Pro flashing, Octa frame setup, motor mapping, and propeller-free bench testing, see [CUAV X7 Pro 使用与电机测试指南](CUAV-X7-Pro-八轴使用与电机测试.md).

## CUAV X7 Pro setup

The CUAV X7 Pro board definition exposes CAN1 and CAN2. Its default parameters use CAN1 for DroneCAN power monitoring. Keep that connection if the power module needs it. CAN2 shares pins with USB high-speed mode in this board definition; check the actual wiring and USB mode before using CAN2.

For a dedicated CAN2 ESC bus at the document's default 500 kbit/s:

```text
CAN_P2_DRIVER    2
CAN_P2_BITRATE   500000
CAN_D2_PROTOCOL  15
CAN_D2_CY_NODE   10
CAN_D2_CY_ESC_ID 16
CAN_D2_CY_ESC_RT 200
CAN_D2_CY_ESC_BM 0
CAN_D2_CY_MAP1  0
CAN_D2_CY_MAP2  0
CAN_D2_CY_MAP3  0
CAN_D2_CY_MAP4  0
CAN_D2_CY_MAP5  0
CAN_D2_CY_MAP6  0
CAN_D2_CY_MAP7  0
CAN_D2_CY_MAP8  0
```

`CAN_D2_CY_ESC_ID=16` associates feedback from node IDs `0x10` through `0x17` with throttle slots 1 through 8 in that order. It does not change outgoing throttle frame IDs or configure an ESC node ID. By default each slot sources the same-numbered motor; `CAN_D2_CY_MAPn` (n=1..8) selects which logical motor (1..8) fills slot n, so a physically reordered ESC can take motor 3's value, for example. Zero keeps the default order. Throttle subjects 6152 and 6153 broadcast the first and second four-motor groups; verify the actual ESC response to each slot with propellers removed. Identify each ESC separately before enabling all eight; its existing node ID can be read from the source field of a 7509 heartbeat or 6160/6161 feedback frame, as described in the X7 Pro guide. The document's broadcast node-ID command can change every connected ESC at once; this driver intentionally does not send that command. `CAN_D2_CY_ESC_BM` defaults to zero to avoid sending throttle until the mapping is checked. For a single-ESC bench test, power only one ESC, set the mask to `1`, and run Motor Test A without propellers; the mask fills one throttle slot, but both throttle frames still broadcast to every connected ESC. Do not attempt normal arming because pre-arm checks only cover selected feedback indexes. Once all eight IDs, physical positions, and slot responses have been checked, set the mask to `255`, reboot, and run Motor Test A through H. The source node ID, ESC feedback base ID, ESC mask, and motor map are fixed at startup; edits during operation require a reboot to take effect.

The driver reads ArduPilot motor functions 1 through 8 from `SRV_Channels`. Keep those functions assigned and verify their order with Copter Motor Test. If PWM signal wires are also connected to the ESCs, the same motor functions can reach the ESCs through both interfaces; use only the intended signal connection. Set `CAN_D2_CY_POLES` to the motor's pole-pair count if mechanical RPM telemetry is needed. Zero leaves RPM telemetry disabled because the ESC reports electrical frequency.

The driver sends zero throttle while disarmed, with the safety switch engaged, on emergency stop, or when motor output updates are older than 200 ms. Its pre-arm check requires selected ESCs to return recent 6160, 6161 and 7509 messages, CAN throttle source, zero output throttle, heartbeat mode 0 (operational) or 1 (idle while disarmed), and no reported fault or running state. Feedback loss during flight does not trigger an automatic vehicle action. Motor stopping after a CAN cable break depends on the ESC firmware's throttle-loss timeout, which this document does not specify.

Transmit queue admission is non-blocking. ESC frames expire one configured command period after admission (5 ms at 200 Hz); servo position and polling frames expire after 10 ms, including the optional auxiliary route. Missed scheduler slots are skipped while preserving the periodic schedule. Queue admission does not confirm on-wire delivery. Commands already queued when safety or output freshness changes can remain pending until their transmit deadline. A full queue is reported as a send failure and remains subject to the existing servo fault latch.

## Tests

For the current CAN2 configuration, add `--check-timing` to `python3 libraries/AP_CyphalCAN/tests/can1_servo_sitl.py --preset ArduPlane/BenchDemo-倾转CAN2.parm`. This uses speedup 0.25 so SITL's physical-model sleep batching advances the simulated clock by less than an ESC period. Rates and gaps are converted to simulation time. After two wall-clock seconds of warmup, the complete ten-second capture window must receive 200 Hz ESC and 50 Hz servo traffic within 10%, with maximum gaps of 15 ms and 60 ms, including silence at the window boundaries. Run `python3 libraries/AP_CyphalCAN/tests/test_servo_timing.py` for the measurement regression checks. Use a physical CAN capture to validate target-board arbitration, queue expiry and wire timing.

1. Run `./waf configure --board sitl`, `./waf --targets tests/test_protocol`, `./build/sitl/tests/test_protocol`, and `Tools/autotest/autotest.py --timeout 180 build.Copter test.CyphalCAN` for protocol and virtual-bus checks.
2. Run `./waf configure --board CUAV-X7 && ./waf copter` for the target firmware. Restore the SITL configuration before running further SITL tests.
3. With propellers removed, power one ESC at a time. Confirm node ID, 500 kbit/s, 6160/6161/7509 feedback, zero throttle, and pre-arm rejection when feedback or fault state is wrong.
4. With all eight ESCs connected and propellers removed, run Copter Motor Test at low throttle. Record CAN subjects 6152/6153 and confirm each motor position, direction, commanded throttle and returned status. Test safety switch, emergency stop, stale output, CAN interruption, and the ESC's own throttle-loss timeout before flight.

SITL CAN traffic does not model physical bus termination, arbitration under load, ACK loss, bus-off, or ESC firmware watchdog behavior. These require a real CAN analyzer and powered bench testing without propellers.

The current `test.CyphalCAN` configures CyphalCAN on CAN1/D1. It does not verify the X7 Pro installation described above, which keeps a DroneCAN power module on CAN1/D1 and uses CAN2/D2 for the ESCs. Verify that two-bus combination on the target board before flight.
