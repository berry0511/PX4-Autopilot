# Native external uORB list. Nested types are the upstream PX4 messages.
set(kty_external_messages)
if(kty_external_root AND NOT kty_external_root STREQUAL "${PX4_SOURCE_DIR}/KTY"
	AND EXISTS "${kty_external_root}/msg/CMakeLists.txt")
	set(EXTERNAL_MODULES_LOCATION "${kty_external_root}")
	add_subdirectory("${kty_external_root}/msg" user_msg)
	foreach(file IN LISTS config_msg_list_external)
		file(RELATIVE_PATH path "${CMAKE_CURRENT_SOURCE_DIR}" "${kty_external_root}/msg/${file}")
		list(APPEND kty_external_messages "${path}")
	endforeach()
endif()

if(NOT CONFIG_MODULES_KTY_ESTIMATOR)
	set(config_msg_list_external KtyGnssPvt.msg ${kty_external_messages} PARENT_SCOPE)
	return()
endif()
set(kty_messages
	KtyAttitudeLoss.msg
	KtyMagStatus.msg
	KtyVerticalStatus.msg
	KtyImu.msg
	KtyControlHistory.msg
	KtyFlightState.msg
	KtyGnssPvt.msg
)
if(CONFIG_MODULES_KTY_CONTROL)
	if(KTY_CYCLE_TRACE)
		if(NOT PX4_CONFIG STREQUAL "micoair_h743-v2_kty" OR NOT CONFIG_DRIVERS_DSHOT)
			message(FATAL_ERROR "KTY cycle trace requires the physical H743 DShot profile")
		endif()
		list(APPEND kty_messages KtyCycleTrace.msg)
	endif()
	list(APPEND kty_messages KtyAllocationReceipt.msg KtyPilotStatus.msg KtyHoldTransition.msg KtyRpmTrace.msg KtyRpmModel.msg)
endif()
if(KTY_SITL_RECEIPTS)
	list(APPEND kty_messages KtyControlReceipt.msg KtyEstimatorReceipt.msg KtyLandingProbe.msg)
endif()
set(config_msg_list_external ${kty_messages} ${kty_external_messages} PARENT_SCOPE)
