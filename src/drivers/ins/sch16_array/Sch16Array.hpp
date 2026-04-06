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

#pragma once

#include <cstdint>
#include <cstddef>

#include <perf/perf_counter.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/sch16_array_raw.h>

class Sch16Array : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	Sch16Array(const char *serial_device, int32_t cli_baudrate);
	~Sch16Array() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

private:
	static constexpr uint8_t SYNC_0 = 0xA5;
	static constexpr uint8_t SYNC_1 = 0x5A;
	static constexpr uint8_t PROTOCOL_VERSION = 0x01;
	static constexpr uint8_t MESSAGE_ID_IMU_ARRAY = 0x01;

	static constexpr size_t IMU_COUNT = 9;
	static constexpr size_t IMU_BLOCK_LEN = 28; // 6x int32 + int16 + uint16
	static constexpr size_t PAYLOAD_HEADER_LEN = 16;
	static constexpr size_t PAYLOAD_LEN = PAYLOAD_HEADER_LEN + IMU_COUNT * IMU_BLOCK_LEN;

	static constexpr size_t FRAME_HEADER_LEN = 6; // sync(2) + version + msg_id + payload_len
	static constexpr size_t FRAME_CRC_LEN = 2;
	static constexpr size_t FRAME_LEN = FRAME_HEADER_LEN + PAYLOAD_LEN + FRAME_CRC_LEN;

	static constexpr size_t RX_BUFFER_LEN = FRAME_LEN * 32;
	static constexpr size_t READ_CHUNK_LEN = 1024;
	static constexpr uint8_t MAX_DRAIN_READS = 16;
	static constexpr uint32_t READ_TIMEOUT_MS = 5;
	static constexpr uint32_t ACTIVE_POLL_DELAY_US = 1000;
	static constexpr uint32_t IDLE_POLL_DELAY_US = 10000;
	static constexpr uint32_t DEFAULT_BAUD = 921600;

	static constexpr float DEG_TO_RAD = 0.01745329251994329577f;
	static constexpr float ONE_G = 9.80665f;

	void Run() override;

	bool open_serial();
	void append_bytes(const uint8_t *data, size_t len);
	void parse_buffer();
	bool parse_frame(const uint8_t *frame, size_t frame_len, sch16_array_raw_s &out_msg) const;

	static uint16_t crc16_ccitt(const uint8_t *data, size_t len);

	device::Serial _serial{};
	char _serial_device[20]{};
	int32_t _cli_baudrate{0};
	uint32_t _active_baudrate{0};

	uint8_t _rx_buffer[RX_BUFFER_LEN]{};
	uint8_t _read_buffer[READ_CHUNK_LEN]{};
	size_t _rx_buffer_used{0};

	uint64_t _bytes_received{0};
	uint32_t _frames_received{0};
	uint32_t _frames_published{0};
	uint32_t _crc_errors{0};
	uint32_t _parser_errors{0};

	uORB::Publication<sch16_array_raw_s> _raw_pub{ORB_ID(sch16_array_raw)};

	perf_counter_t _sample_perf{perf_alloc(PC_ELAPSED, "sch16_array: sample")};
	perf_counter_t _comms_errors{perf_alloc(PC_COUNT, "sch16_array: comms_errors")};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::SCH16A_BAUD>) _param_sch16a_baud
	)
};
