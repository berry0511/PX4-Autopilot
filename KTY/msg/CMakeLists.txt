# Native external uORB list. Nested types are the upstream PX4 messages.
if(NOT CONFIG_MODULES_KTY_ESTIMATOR)
	set(config_msg_list_external KtyGnssPvt.msg PARENT_SCOPE)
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
	list(APPEND kty_messages KtyAllocationGeometry.msg KtyPilotStatus.msg KtyHoldTransition.msg)
endif()
if(KTY_SITL_RECEIPTS)
	list(APPEND kty_messages KtyControlReceipt.msg KtyEstimatorReceipt.msg)
endif()
set(config_msg_list_external ${kty_messages} PARENT_SCOPE)
