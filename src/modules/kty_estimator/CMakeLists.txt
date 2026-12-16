if(CONFIG_MODULES_EKF2 OR CONFIG_MODULES_ATTITUDE_ESTIMATOR_Q OR CONFIG_MODULES_LOCAL_POSITION_ESTIMATOR)
	message(FATAL_ERROR "KTY requires an exclusive estimator build")
endif()

px4_add_module(
	MODULE modules__kty_estimator
	MAIN kty_estimator
	SRCS KtyEstimator.cpp
	MODULE_CONFIG parameters.yaml
	DEPENDS px4_work_queue
)
