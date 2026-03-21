/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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

/**
 * @file uorb_subscriber.hpp
 *
 * Defines generic, templatized uORB over Zenoh / ROS2
 *
 * @author Peter van der Perk <peter.vanderperk@nxp.com>
 */

#pragma once

#include "zenoh_subscriber.hpp"
#include <uORB/topics/input_rc.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/actuator_outputs.h>

class uORB_Zenoh_Subscriber : public Zenoh_Subscriber
{
public:
	uORB_Zenoh_Subscriber(const orb_metadata *meta, const uint32_t *ops) :
		Zenoh_Subscriber(),
		_uorb_meta{meta},
		_cdr_ops(ops)
	{
		_uorb_pub_handle = orb_advertise(_uorb_meta, nullptr);
	};

	~uORB_Zenoh_Subscriber() override = default;

	// Update the uORB Subscription and broadcast a Zenoh ROS2 message
	void data_handler(z_loaned_sample_t *sample)
	{
		char data[_uorb_meta->o_size];

		const z_loaned_bytes_t *payload = z_sample_payload(sample);
		size_t len = z_bytes_len(payload);
		uint8_t payload_buf[len];
		z_bytes_reader_t reader = z_bytes_get_reader(payload);
		z_bytes_reader_read(&reader, payload_buf, len);

		// PX4's CDR ops read in struct field order (param5,param6 before param1-4)
		// but rmw_zenoh_cpp sends in .msg field order (param1-4 before param5,param6).
		// For vehicle_command (has reordered struct), parse manually from .msg order.
		// Other subscription messages have identical struct and msg field order.
		if (strcmp(_uorb_meta->o_name, "vehicle_command") == 0 && len >= 56) {
			// CDR LE .msg order: hdr(4) ts(4-11) p1(12-15) p2(16-19) p3(20-23) p4(24-27)
			// p5(28-35) p6(36-43) p7(44-47) cmd(48-51) tgt_sys(52) tgt_comp(53)
			// src_sys(54) src_comp(55-56) confirm(57) from_ext(58)
			struct vehicle_command_s *cmd = (struct vehicle_command_s *)data;
			memset(cmd, 0, sizeof(*cmd));
			memcpy(&cmd->param1, payload_buf + 12, 4);
			memcpy(&cmd->param2, payload_buf + 16, 4);
			memcpy(&cmd->param3, payload_buf + 20, 4);
			memcpy(&cmd->param4, payload_buf + 24, 4);
			memcpy(&cmd->param5, payload_buf + 28, 8);
			memcpy(&cmd->param6, payload_buf + 36, 8);
			memcpy(&cmd->param7, payload_buf + 44, 4);
			memcpy(&cmd->command, payload_buf + 48, 4);
			cmd->target_system = 0;  // broadcast
			cmd->target_component = 0;
			cmd->source_system = payload_buf[54];
			memcpy(&cmd->source_component, payload_buf + 55, 2);
			cmd->confirmation = (len > 57) ? payload_buf[57] : 0;
			cmd->from_external = true;
		} else {
			dds_istream_t is = {.m_buffer = (unsigned char *)payload_buf, .m_size = static_cast<int>(len),
					    .m_index = 4, .m_xcdr_version = DDSI_RTPS_CDR_ENC_VERSION_2
					   };
			dds_stream_read(&is, data, &dds_allocator, _cdr_ops);

			if (static_cast<ORB_ID>(_uorb_meta->o_id) == ORB_ID::input_rc) {
				memcpy(&data[8], data, sizeof(hrt_abstime));
			}
		}

		fix_timestamp(data);

		orb_publish(_uorb_meta, _uorb_pub_handle, &data);
	};

	void fix_timestamp(char *data)
	{
		hrt_abstime now = hrt_absolute_time();
		memcpy(data, &now, sizeof(hrt_abstime));
	}

	void print()
	{
		Zenoh_Subscriber::print("uORB", _uorb_meta->o_name);
	}

protected:
	// Default payload-size function -- can specialize in derived class
	size_t get_payload_size()
	{
		return _uorb_meta->o_size;
	}

private:
	const orb_metadata *_uorb_meta;
	orb_advert_t _uorb_pub_handle;
	const uint32_t *_cdr_ops;
};
