# Host protocol

The firmware talks to the host computer on USART1, USART3 and UART5 with the same protocol: 115200 baud, 8 data bits, no parity, 1 stop bit. CAN keeps the frames of the vendor firmware and is not described here.

All velocities use the ROS frame: x forward, y left, z counter-clockwise.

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

## State, robot to host (type `0x81`, 92 bytes)

Sent on every port at 50 Hz. The wire length is at most 96 bytes.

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
