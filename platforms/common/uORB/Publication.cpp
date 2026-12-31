/****************************************************************************
 *
 *   Copyright (c) 2012-2019 PX4 Development Team. All rights reserved.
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
 * @file Publication.cpp
 *
 * Out-of-line definitions of the type-independent PublicationBase machinery.
 * Keeping advertise()/publish() out of the header emits them once instead of
 * once per translation unit (PX4 links with bfd ld, no ICF, and no LTO).
 */

#include "Publication.hpp"

#if defined(CONFIG_MODULES_KTY_CONTROL)
#include "KtyAllocationIO.hpp"
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>
#include <uORB/topics/actuator_motors.h>
#include <px4_platform_common/atomic.h>
#endif

namespace uORB
{
#if defined(CONFIG_MODULES_KTY_CONTROL)
#include "KtyAllocationIO.inc"
#endif

bool PublicationBase::advertise()
{
	if (!advertised()) {
		_handle = orb_advertise(get_topic(), nullptr);
	}

	return advertised();
}

bool PublicationBase::publish(const void *data)
{
#if defined(CONFIG_MODULES_KTY_CONTROL)
	const unsigned token = _orb_id == ORB_ID::actuator_motors ? KtyAllocationIO::ticket(this) : 0;
#endif
	if (!advertised()) {
		advertise();
	}

#if defined(CONFIG_MODULES_KTY_CONTROL)
	if (token) {
		const auto handle = _handle;
		// Publisher rules can return a manager sentinel instead of a node.
		const bool node = handle && handle != Manager::get_instance();
		const unsigned before = node ? Manager::updates_available(handle, 0) : 0;
		const bool ok = Manager::orb_publish(get_topic(), handle, data) == PX4_OK;
		const unsigned after = node && ok ? Manager::updates_available(handle, 0) : before;
		KtyAllocationIO::motors(token, data, ok, before, after);
		return ok;
	}
#endif

	return (Manager::orb_publish(get_topic(), _handle, data) == PX4_OK);
}

} // namespace uORB
