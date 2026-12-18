if(CONFIG_MODULES_EKF2 OR NOT CONFIG_MODULES_KTY_ESTIMATOR)
	message(FATAL_ERROR "KTY requires an exclusive estimator")
elseif(PX4_BOARD STREQUAL "px4_sitl")
	set(kty_source KtyControl.cpp)
elseif(PX4_BOARD STREQUAL "micoair_h743-v2")
	set(kty_source KtyBench.cpp)
else()
	message(FATAL_ERROR "Unsupported KTY control target")
endif()

px4_add_module(
	MODULE modules__kty_control
	MAIN kty_control
	SRCS ${kty_source}
	DEPENDS px4_work_queue
)
