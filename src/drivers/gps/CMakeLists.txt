############################################################################
#
#   Copyright (c) 2015 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

px4_add_git_submodule(TARGET git_gps_devices PATH "devices")

set(gps_ubx_source devices/src/ubx.cpp)
if(CONFIG_MODULES_KTY_ESTIMATOR)
	# Keep GPSDrivers pristine. Compile a single parser with two post-checksum
	# observation hooks. Fail closed if the dependency changes under the patch.
	set(original "${CMAKE_CURRENT_SOURCE_DIR}/devices/src/ubx.cpp")
	set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${original}")
	file(SHA256 "${original}" ubx_hash)
	if(NOT ubx_hash STREQUAL "bf3baa9effee67d2f56b7e97bbfc9a05b58ce1764d6898ab99f1bb17071f75a9")
		message(FATAL_ERROR "KTY: revalidate UBX observation hooks against GPSDrivers")
	endif()
	find_program(KTY_PATCH patch REQUIRED)
	set(gps_ubx_source "${CMAKE_CURRENT_BINARY_DIR}/kty_ubx.cpp")
	add_custom_command(OUTPUT "${gps_ubx_source}"
		COMMAND ${KTY_PATCH} -f -F 0 -o "${gps_ubx_source}" "${original}" "${CMAKE_CURRENT_SOURCE_DIR}/kty-ubx.patch"
		DEPENDS "${original}" kty-ubx.patch git_gps_devices
		VERBATIM)
endif()

px4_add_module(
	MODULE drivers__gps
	MAIN gps
	COMPILE_FLAGS
		-Wno-stringop-overflow # due to https://gcc.gnu.org/bugzilla/show_bug.cgi?id=91707
	SRCS
		gps.cpp
		devices/src/crc.cpp
		devices/src/gps_helper.cpp
		devices/src/mtk.cpp
		devices/src/ashtech.cpp
		${gps_ubx_source}
		devices/src/rtcm.cpp
		devices/src/emlid_reach.cpp
		devices/src/femtomes.cpp
		devices/src/nmea.cpp
		devices/src/unicore.cpp
		devices/src/crc.cpp
	MODULE_CONFIG
		module.yaml
		params.yaml
	DEPENDS
		git_gps_devices
		gnss
	)

if(CONFIG_MODULES_KTY_ESTIMATOR)
	target_include_directories(drivers__gps PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/devices/src)
	target_compile_definitions(drivers__gps PRIVATE KTY_UBX_BASELINE)
endif()
