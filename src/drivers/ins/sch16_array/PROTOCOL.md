# SCH16 Array UART Protocol (v1)

This protocol is implemented by the PX4 `sch16_array` driver.
All fields are little-endian.

## Frame layout

- `sync0` (1B): `0xA5`
- `sync1` (1B): `0x5A`
- `version` (1B): `0x01`
- `msg_id` (1B): `0x01` (IMU array sample)
- `payload_len` (2B): payload byte length, fixed `268`
- `payload` (268B)
- `crc16_ccitt` (2B): CRC-16/CCITT-FALSE over `[version ... payload]` (init `0xFFFF`, poly `0x1021`)

Total frame length: `276` bytes.

## Payload layout (`msg_id = 0x01`)

- `seq` (4B, uint32): frame counter
- `sensor_time_usec` (8B, uint64): timestamp from lower MCU
- `imu_count` (1B, uint8): fixed `9`
- `sample_rate_hz` (2B, uint16): array sample rate
- `reserved` (1B): set `0`
- `imu[9]` blocks, each 28B:
  - `gyro_x_mdps` (4B, int32)
  - `gyro_y_mdps` (4B, int32)
  - `gyro_z_mdps` (4B, int32)
  - `accel_x_ug` (4B, int32)
  - `accel_y_ug` (4B, int32)
  - `accel_z_ug` (4B, int32)
  - `temp_cdeg` (2B, int16)
  - `status` (2B, uint16)

## Unit conversion in PX4

- `gyro_rad_s = gyro_mdps * 1e-3 * pi / 180`
- `accel_m_s2 = accel_ug * 1e-6 * 9.80665`
- `temperature_deg_c = temp_cdeg * 0.01`
