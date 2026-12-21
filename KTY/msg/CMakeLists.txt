# Native external uORB list. Nested types are the upstream PX4 messages.
set(kty_messages
	KtyImu.msg
	KtyControlHistory.msg
	KtyFlightState.msg
	KtyGnssPvt.msg
	KtyGnssBaseline.msg
)
if(KTY_SITL_RECEIPTS)
	list(APPEND kty_messages KtyControlReceipt.msg KtyEstimatorReceipt.msg)
endif()
set(config_msg_list_external ${kty_messages} PARENT_SCOPE)
