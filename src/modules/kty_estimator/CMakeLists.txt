px4_add_module(
	MODULE modules__kty_estimator
	MAIN kty_estimator
	SRCS KtyEstimator.cpp
	DEPENDS px4_work_queue
)
