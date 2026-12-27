if(CONFIG_MODULES_EKF2 OR CONFIG_MODULES_ATTITUDE_ESTIMATOR_Q OR CONFIG_MODULES_LOCAL_POSITION_ESTIMATOR)
	message(FATAL_ERROR "KTY requires an exclusive estimator build")
endif()

px4_add_module(
	MODULE modules__kty_estimator
	MAIN kty_estimator
	SRCS KtyEstimator.cpp
	MODULE_CONFIG parameters.yaml
	DEPENDS px4_work_queue world_magnetic_model sensor_calibration
)
if(PX4_BOARD_LABEL STREQUAL "kty_sih")
	target_compile_definitions(modules__kty_estimator PRIVATE KTY_H743_SIH)
endif()

# Keep IEEE checks and FP semantics; optimize only these control-path translation units.
target_compile_options(modules__kty_estimator PRIVATE -O3)
