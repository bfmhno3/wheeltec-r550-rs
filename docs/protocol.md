# Host protocol

The firmware talks to the host computer on USART1, USART3 and UART5 with the same protocol: 115200 baud, 8 data bits, no parity, 1 stop bit. CAN keeps the frames of the vendor firmware and is not described here.

All velocities use the ROS frame: x forward, y left, z counter-clockwise.

## Viewing the data

`r550-viz` shows both robot frames in [Rerun](https://rerun.io): the moving robot model, curves and state timelines. It only reads and never sends a command.

- PC over USB: `just viz /dev/ttyACM0`. Prefer USBC3 (USART3): USBC2 carries the one-click download circuit, where DTR and RTS drive NRST and BOOT0.
- Onboard computer: start `rerun` on the PC (it listens on 0.0.0.0:9876), then on the robot `just viz /dev/ttyACM0 --connect rerun+http://<pc>:9876/proxy`.
- Recording: `just viz /dev/ttyACM0 --save run.rrd`.

Without a robot, `just viz-sim` shows a simulated drive.

## Framing

A frame on the wire is `COBS(payload || crc16_le) || 0x00`.

- CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final XOR. The check value of `123456789` is `0x29B1`.
- All fields are little-endian.
- Payload byte 0 is the protocol version, `1`. Byte 1 is the frame type.
- Invalid frames (length, version, type or CRC) are dropped without an answer. The next `0x00` resynchronizes.

## Command, host to robot (type `0x01`, 8 bytes)

|Offset|Type|Field|
|---|---|---|
|0|u8|version|
|1|u8|type|
|2|i16|vx in mm/s|
|4|i16|vy in mm/s|
|6|i16|wz in mrad/s|

A command is valid for 500 ms, so send at 10 Hz or faster. The robot stops when commands time out.

## Robot to host

The robot sends a state frame and then a diagnostics frame on every port at 50 Hz. Hosts must ignore frame types they do not know.

## State, robot to host (type `0x81`, 92 bytes)

The wire length is at most 96 bytes.

|Offset|Type|Field|
|---|---|---|
|0|u8|version|
|1|u8|type|
|2|u8|sequence, counted per port|
|3|u8|command source in control|
|4|u16|status bits|
|6|u16|battery voltage in mV|
|8|u64|time since boot in µs|
|16|i32[3]|encoder counts of wheels A, B, C, wrapping|
|28|f32|x in m|
|32|f32|y in m|
|36|f32|yaw in rad, in (-π, π]|
|40|f32|vx in m/s|
|44|f32|vy in m/s|
|48|f32|wz in rad/s|
|52|f32[3]|angular rate in rad/s|
|64|f32[3]|acceleration in m/s²|
|76|f32[4]|orientation quaternion w, x, y, z (body to world)|

The pose comes from the wheel encoders only; the quaternion comes from the IMU only.

### Command source

|Value|Source|
|---|---|
|0|none|
|1|PS2 controller|
|2|RC receiver|
|3|Bluetooth app|
|4|USART3|
|5|USART1|
|6|UART5|
|7|CAN|

A lower number wins while its command is alive.

### Status bits

|Bit|Meaning|
|---|---|
|0|enable switch on|
|1|motion allowed|
|2|calibrating the gyroscope|
|3|battery too low to drive|
|4|wheel A stalled|
|5|wheel B stalled|
|6|wheel C stalled|
|7|IMU fault|

A stall is cleared by switching the enable switch off and on.

## Diagnostics, robot to host (type `0x82`, 82 bytes)

The control loop, the run-time settings and the raw remote inputs. The wire length is at most 86 bytes. Fields of anything absent are zero.

|Offset|Type|Field|
|---|---|---|
|0|u8|version|
|1|u8|type|
|2|u8|sequence, same as the preceding state frame|
|3|u8|motion state: 0 switch off, 1 stalled, 2 low battery, 3 calibrating, 4 idle, 5 driving|
|4|u8|wheel drive: 0 coast, 1 brake, 2 duty|
|5|u8|flags: bit 0 spinning, bit 1 command alive, bit 2 PS2 pad present, bit 3 RC signal present|
|6|u8|commanded spin mode: 0 off, 1 align, 2 on|
|7|u8|battery: 0 ok, 1 warning, 2 cutoff|
|8|u64|time since boot in µs|
|16|i16[3]|duty of wheels A, B, C in PWM counts (full scale 16800)|
|22|u16|manual speed limit in mm/s|
|24|f32[3]|target wheel speeds in m/s|
|36|f32[3]|measured wheel speeds in m/s|
|48|f32[3]|command vx, vy in m/s, wz in rad/s|
|60|f32|kp|
|64|f32|ki|
|68|u16[4]|RC channel widths in µs|
|76|u16|PS2 buttons, active low|
|78|u8[4]|PS2 sticks rx, ry, lx, ly|

## Test vectors

Command vx 200 mm/s, vy -100 mm/s, wz 500 mrad/s:

```text
04 01 01 c8 07 9c ff f4 01 14 f4 00
```

Command with all velocities zero:

```text
03 01 01 01 01 01 01 01 03 8c ce 00
```

State with sequence 7, source 4, status `0x0003`, 12000 mV, time 1000000 µs, counts 1000, -2000, 3000, pose 0.5, -0.25, 1.5, velocity 0.2, -0.1, 0.5, angular rate 0, 0, 0.5, acceleration 0, 0, 9.80665, quaternion 1, 0, 0, 0: the payload CRC is `0x785F` and the wire length is 96. The frame starts with `06 01 81 07 04 03 06 e0 2e 40 42 0f` and ends with `03 5f 78 00`.

Diagnostics with sequence 7, driving, duty 8400, -4200, 100, spinning, command vx 0.2, vy -0.1, wz 0.5 with spin on, battery warning, time 1000000 µs, speed limit 500 mm/s, targets 0.5, -0.25, 0.125, measured 0.5, -0.5, 0.25, kp 4000, ki 1000, RC 1500, 1000, 2000, 1501 µs, buttons `0xFFF7`, sticks rx 128, ry 127, lx 0, ly 255: the payload CRC is `0x8003` and the wire length is 86. The frame starts with `0c 01 82 07 05 02 0f 02 01 40 42 0f` and ends with `ff 80 7f 04 ff 03 80 00`.
