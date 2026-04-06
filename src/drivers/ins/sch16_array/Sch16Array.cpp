/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "Sch16Array.hpp"

#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>

#include <cinttypes>
#include <climits>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

using namespace time_literals;

#ifndef MODULE_NAME
#define MODULE_NAME "sch16_array"
#endif

namespace
{

uint16_t read_u16_le(const uint8_t *p)
{
	return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_u32_le(const uint8_t *p)
{
	return static_cast<uint32_t>(p[0])
	       | (static_cast<uint32_t>(p[1]) << 8)
	       | (static_cast<uint32_t>(p[2]) << 16)
	       | (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t read_u64_le(const uint8_t *p)
{
	return static_cast<uint64_t>(read_u32_le(p))
	       | (static_cast<uint64_t>(read_u32_le(p + 4)) << 32);
}

int32_t read_i32_le(const uint8_t *p)
{
	return static_cast<int32_t>(read_u32_le(p));
}

int16_t read_i16_le(const uint8_t *p)
{
	return static_cast<int16_t>(read_u16_le(p));
}

} // namespace

ModuleBase::Descriptor Sch16Array::desc{task_spawn, custom_command, print_usage};

Sch16Array::Sch16Array(const char *serial_device, int32_t cli_baudrate) :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(serial_device)),
	_serial(serial_device, DEFAULT_BAUD, ByteSize::EightBits, Parity::None, StopBits::One, FlowControl::Disabled),
	_cli_baudrate(cli_baudrate)
{
	strncpy(_serial_device, serial_device, sizeof(_serial_device) - 1);
	_serial_device[sizeof(_serial_device) - 1] = '\0';
}

Sch16Array::~Sch16Array()
{
	if (_serial.isOpen()) {
		_serial.close();
	}

	perf_free(_sample_perf);
	perf_free(_comms_errors);
}

int Sch16Array::task_spawn(int argc, char *argv[])
{
	bool error_flag = false;

	int opt_index = 1;
	const char *opt_arg = nullptr;
	int opt_val = 0;

	const char *device_name = nullptr;
	int32_t baudrate = 0;

	while ((opt_val = px4_getopt(argc, argv, "d:b:", &opt_index, &opt_arg)) != EOF) {
		switch (opt_val) {
		case 'd':
			device_name = opt_arg;
			break;

		case 'b': {
				char *end = nullptr;
				const long parsed = strtol(opt_arg, &end, 10);

				if ((end == opt_arg) || (parsed <= 0) || (parsed > INT32_MAX)) {
					PX4_ERR("invalid baudrate: %s", opt_arg);
					error_flag = true;

				} else {
					baudrate = static_cast<int32_t>(parsed);
				}
			}
			break;

		case '?':
			error_flag = true;
			break;

		default:
			PX4_WARN("unrecognized flag");
			error_flag = true;
			break;
		}
	}

	if (error_flag) {
		return PX4_ERROR;
	}

	if (!device_name) {
		PX4_ERR("valid serial device required (-d)");
		return PX4_ERROR;
	}

	if (access(device_name, R_OK | W_OK) != 0) {
		PX4_ERR("invalid device (-d): %s", device_name);
		return PX4_ERROR;
	}

	Sch16Array *instance = new Sch16Array(device_name, baudrate);

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
		return PX4_ERROR;
	}

	desc.object.store(instance);
	desc.task_id = task_id_is_work_queue;
	instance->ScheduleNow();

	return PX4_OK;
}

int Sch16Array::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int Sch16Array::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

UART driver for a 9x SCH16 IMU array.
This driver only logs decoded array data to `sch16_array_raw` and does not feed estimator selection.

### Frame format (little-endian)

Sync: 0xA5 0x5A
Header: version(1), msg_id(1), payload_len(2)
Payload:
  seq(4), sensor_time_usec(8), imu_count(1), sample_rate_hz(2), reserved(1),
  repeated imu_count times:
    gyro_xyz_mdps(int32[3]), accel_xyz_ug(int32[3]), temp_cdeg(int16), status(uint16)
CRC16-CCITT over bytes [version ... payload]

### Examples

$ sch16_array start -d /dev/ttyS1
$ sch16_array start -d /dev/ttyS1 -b 921600
$ sch16_array stop
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("sch16_array", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("ins");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start driver");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, nullptr, "Serial device", false);
	PRINT_MODULE_USAGE_PARAM_INT('b', DEFAULT_BAUD, 9600, 3000000, "UART baudrate", true);
	PRINT_MODULE_USAGE_COMMAND_DESCR("status", "Print status");
	PRINT_MODULE_USAGE_COMMAND_DESCR("stop", "Stop driver");

	return PX4_OK;
}

int Sch16Array::print_status()
{
	PX4_INFO("uart: %s", _serial_device);
	PX4_INFO("baud: %" PRIu32, _active_baudrate);
	PX4_INFO("bytes_received: %" PRIu64, _bytes_received);
	PX4_INFO("frames_received: %" PRIu32, _frames_received);
	PX4_INFO("frames_published: %" PRIu32, _frames_published);
	PX4_INFO("crc_errors: %" PRIu32, _crc_errors);
	PX4_INFO("parser_errors: %" PRIu32, _parser_errors);
	perf_print_counter(_sample_perf);
	perf_print_counter(_comms_errors);
	return PX4_OK;
}

bool Sch16Array::open_serial()
{
	if (_serial.isOpen()) {
		return true;
	}

	updateParams();

	uint32_t baudrate = DEFAULT_BAUD;

	if (_cli_baudrate > 0) {
		baudrate = static_cast<uint32_t>(_cli_baudrate);

	} else if (_param_sch16a_baud.get() > 0) {
		baudrate = static_cast<uint32_t>(_param_sch16a_baud.get());
	}

	if (!_serial.setPort(_serial_device)) {
		PX4_ERR("failed to set serial port: %s", _serial_device);
		return false;
	}

	if (!_serial.setBaudrate(baudrate)) {
		PX4_ERR("failed to set baudrate: %" PRIu32, baudrate);
		return false;
	}

	if (!_serial.open()) {
		PX4_WARN("open failed on %s, retrying", _serial_device);
		return false;
	}

	_active_baudrate = baudrate;
	PX4_INFO("opened %s @ %" PRIu32, _serial_device, _active_baudrate);
	return true;
}

void Sch16Array::Run()
{
	if (should_exit()) {
		if (_serial.isOpen()) {
			_serial.close();
		}

		exit_and_cleanup(desc);
		return;
	}

	if (!open_serial()) {
		ScheduleDelayed(500_ms);
		return;
	}

	bool received_any = false;

	const auto handle_read = [this, &received_any](ssize_t bytes_read) {
		if (bytes_read > 0) {
			received_any = true;
			_bytes_received += static_cast<uint64_t>(bytes_read);
			append_bytes(_read_buffer, static_cast<size_t>(bytes_read));
			parse_buffer();
		}
	};

	perf_begin(_sample_perf);
	const ssize_t first_read = _serial.readAtLeast(_read_buffer, sizeof(_read_buffer), 1, READ_TIMEOUT_MS);
	perf_end(_sample_perf);
	handle_read(first_read);

	if (first_read < 0) {
		perf_count(_comms_errors);
	}

	// Drain additional bytes without blocking to keep up with high-throughput streams.
	for (uint8_t drain = 0; drain < MAX_DRAIN_READS; ++drain) {
		const ssize_t bytes_read = _serial.read(_read_buffer, sizeof(_read_buffer));

		if (bytes_read > 0) {
			handle_read(bytes_read);

			if (static_cast<size_t>(bytes_read) < sizeof(_read_buffer)) {
				break;
			}

		} else {
			if ((bytes_read < 0) && (errno != EAGAIN) && (errno != EWOULDBLOCK)) {
				perf_count(_comms_errors);
			}

			break;
		}
	}

	ScheduleDelayed(received_any ? ACTIVE_POLL_DELAY_US : IDLE_POLL_DELAY_US);
}

void Sch16Array::append_bytes(const uint8_t *data, size_t len)
{
	if ((data == nullptr) || (len == 0)) {
		return;
	}

	if (len >= RX_BUFFER_LEN) {
		memcpy(_rx_buffer, data + (len - RX_BUFFER_LEN), RX_BUFFER_LEN);
		_rx_buffer_used = RX_BUFFER_LEN;
		_parser_errors++;
		return;
	}

	if (_rx_buffer_used + len > RX_BUFFER_LEN) {
		const size_t drop = (_rx_buffer_used + len) - RX_BUFFER_LEN;
		memmove(_rx_buffer, _rx_buffer + drop, _rx_buffer_used - drop);
		_rx_buffer_used -= drop;
		_parser_errors++;
	}

	memcpy(_rx_buffer + _rx_buffer_used, data, len);
	_rx_buffer_used += len;
}

void Sch16Array::parse_buffer()
{
	while (_rx_buffer_used >= 2) {
		size_t sync_index = 0;
		bool found_sync = false;

		for (size_t i = 0; i + 1 < _rx_buffer_used; ++i) {
			if ((_rx_buffer[i] == SYNC_0) && (_rx_buffer[i + 1] == SYNC_1)) {
				sync_index = i;
				found_sync = true;
				break;
			}
		}

		if (!found_sync) {
			const bool keep_tail = (_rx_buffer[_rx_buffer_used - 1] == SYNC_0);
			_rx_buffer_used = keep_tail ? 1 : 0;

			if (keep_tail) {
				_rx_buffer[0] = SYNC_0;
			}

			return;
		}

		if (sync_index > 0) {
			memmove(_rx_buffer, _rx_buffer + sync_index, _rx_buffer_used - sync_index);
			_rx_buffer_used -= sync_index;
		}

		if (_rx_buffer_used < FRAME_HEADER_LEN) {
			return;
		}

		const uint16_t payload_len = read_u16_le(_rx_buffer + 4);

		if ((payload_len == 0) || (payload_len > (RX_BUFFER_LEN - FRAME_HEADER_LEN - FRAME_CRC_LEN))) {
			memmove(_rx_buffer, _rx_buffer + 1, _rx_buffer_used - 1);
			_rx_buffer_used -= 1;
			_parser_errors++;
			continue;
		}

		const size_t frame_len = FRAME_HEADER_LEN + static_cast<size_t>(payload_len) + FRAME_CRC_LEN;

		if (_rx_buffer_used < frame_len) {
			return;
		}

		if ((_rx_buffer[2] != PROTOCOL_VERSION) || (_rx_buffer[3] != MESSAGE_ID_IMU_ARRAY)) {
			memmove(_rx_buffer, _rx_buffer + 1, _rx_buffer_used - 1);
			_rx_buffer_used -= 1;
			_parser_errors++;
			continue;
		}

		const uint16_t crc_expected = read_u16_le(_rx_buffer + frame_len - FRAME_CRC_LEN);
		const uint16_t crc_actual = crc16_ccitt(_rx_buffer + 2, 4 + payload_len);

		if (crc_expected != crc_actual) {
			memmove(_rx_buffer, _rx_buffer + 1, _rx_buffer_used - 1);
			_rx_buffer_used -= 1;
			_crc_errors++;
			perf_count(_comms_errors);
			continue;
		}

		sch16_array_raw_s msg{};
		_frames_received++;

		if (parse_frame(_rx_buffer, frame_len, msg)) {
			msg.timestamp = hrt_absolute_time();
			_raw_pub.publish(msg);
			_frames_published++;

		} else {
			_parser_errors++;
		}

		if (_rx_buffer_used > frame_len) {
			memmove(_rx_buffer, _rx_buffer + frame_len, _rx_buffer_used - frame_len);
		}

		_rx_buffer_used -= frame_len;
	}
}

bool Sch16Array::parse_frame(const uint8_t *frame, size_t frame_len, sch16_array_raw_s &out_msg) const
{
	if ((frame == nullptr) || (frame_len < FRAME_HEADER_LEN + FRAME_CRC_LEN)) {
		return false;
	}

	const uint16_t payload_len = read_u16_le(frame + 4);

	if (payload_len != PAYLOAD_LEN) {
		return false;
	}

	if (frame_len != FRAME_HEADER_LEN + PAYLOAD_LEN + FRAME_CRC_LEN) {
		return false;
	}

	const uint8_t *payload = frame + FRAME_HEADER_LEN;

	out_msg.frame_counter = read_u32_le(payload + 0);
	out_msg.sensor_time_usec = read_u64_le(payload + 4);
	out_msg.imu_count = payload[12];
	out_msg.sample_rate_hz = read_u16_le(payload + 13);

	if (out_msg.imu_count != IMU_COUNT) {
		return false;
	}

	size_t offset = PAYLOAD_HEADER_LEN;

	for (size_t imu = 0; imu < IMU_COUNT; ++imu) {
		const int32_t gx_mdps = read_i32_le(payload + offset);
		offset += 4;
		const int32_t gy_mdps = read_i32_le(payload + offset);
		offset += 4;
		const int32_t gz_mdps = read_i32_le(payload + offset);
		offset += 4;

		const int32_t ax_ug = read_i32_le(payload + offset);
		offset += 4;
		const int32_t ay_ug = read_i32_le(payload + offset);
		offset += 4;
		const int32_t az_ug = read_i32_le(payload + offset);
		offset += 4;

		const int16_t temp_cdeg = read_i16_le(payload + offset);
		offset += 2;
		const uint16_t status = read_u16_le(payload + offset);
		offset += 2;

		const size_t idx = imu * 3;
		constexpr float mdps_to_rad_s = 0.001f * DEG_TO_RAD;
		constexpr float ug_to_m_s2 = 1.0e-6f * ONE_G;

		out_msg.gyro_rad_s[idx + 0] = static_cast<float>(gx_mdps) * mdps_to_rad_s;
		out_msg.gyro_rad_s[idx + 1] = static_cast<float>(gy_mdps) * mdps_to_rad_s;
		out_msg.gyro_rad_s[idx + 2] = static_cast<float>(gz_mdps) * mdps_to_rad_s;

		out_msg.accel_m_s2[idx + 0] = static_cast<float>(ax_ug) * ug_to_m_s2;
		out_msg.accel_m_s2[idx + 1] = static_cast<float>(ay_ug) * ug_to_m_s2;
		out_msg.accel_m_s2[idx + 2] = static_cast<float>(az_ug) * ug_to_m_s2;

		out_msg.temperature_deg_c[imu] = static_cast<float>(temp_cdeg) * 0.01f;
		out_msg.status[imu] = status;
	}

	return (offset == PAYLOAD_LEN);
}

uint16_t Sch16Array::crc16_ccitt(const uint8_t *data, size_t len)
{
	uint16_t crc = 0xFFFF;

	for (size_t i = 0; i < len; ++i) {
		crc ^= static_cast<uint16_t>(data[i]) << 8;

		for (int bit = 0; bit < 8; ++bit) {
			if ((crc & 0x8000U) != 0U) {
				crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);

			} else {
				crc <<= 1;
			}
		}
	}

	return crc;
}

extern "C" __EXPORT int sch16_array_main(int argc, char *argv[])
{
	return ModuleBase::main(Sch16Array::desc, argc, argv);
}
