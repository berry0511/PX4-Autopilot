px4_add_module(
	MODULE drivers__gnss__kty_n10
	MAIN kty_n10
	SRCS KtyN10.cpp
	MODULE_CONFIG module.yaml
	DEPENDS drivers_magnetometer
)
