if(NOT PX4_BOARD STREQUAL "px4_sitl" OR CONFIG_MODULES_EKF2)
	message(FATAL_ERROR "KTY control shadow requires exclusive KTY SITL")
endif()

px4_add_module(
	MODULE modules__kty_control
	MAIN kty_control
	SRCS KtyControl.cpp
	DEPENDS px4_work_queue
)
