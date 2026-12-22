if(CONFIG_MODULES_EKF2 OR NOT CONFIG_MODULES_KTY_ESTIMATOR)
	message(FATAL_ERROR "KTY requires an exclusive estimator")
elseif(PX4_BOARD STREQUAL "px4_sitl")
	set(kty_source KtyControl.cpp)
elseif(PX4_BOARD STREQUAL "micoair_h743-v2")
	set(kty_source KtyBoardControl.cpp)
else()
	message(FATAL_ERROR "Unsupported KTY control target")
endif()

# Only PX4 control_allocator owns actuator_motors.
if(NOT CONFIG_MODULES_CONTROL_ALLOCATOR OR CONFIG_MODULES_MC_NN_CONTROL OR CONFIG_MODULES_MC_RAPTOR
	OR CONFIG_MODULES_ROVER_ACKERMANN OR CONFIG_MODULES_ROVER_DIFFERENTIAL OR CONFIG_MODULES_ROVER_MECANUM
	OR CONFIG_MODULES_SPACECRAFT OR CONFIG_DRIVERS_UAVCANNODE OR CONFIG_MODULES_REPLAY OR CONFIG_MODULES_ZENOH)
	message(FATAL_ERROR "KTY requires exclusive actuator_motors ownership")
endif()
# land_detector, native airframes, Navigator and VTOL reference MPC
# parameters even without the multicopter position controller.
set_property(GLOBAL APPEND PROPERTY PX4_MODULE_CONFIG_FILES
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_altitude_mode_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_autonomous_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_nudging_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_position_control_gain_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_position_control_limits_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_position_control_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_position_mode_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_stabilized_mode_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_takeoff_land_params.yaml)

px4_add_module(
	MODULE modules__kty_control
	MAIN kty_control
	SRCS ${kty_source}
	DEPENDS px4_work_queue ControlAllocation VehicleActuatorEffectiveness ActuatorEffectiveness
)
target_compile_definitions(modules__kty_control PRIVATE KTY_PX4_ALLOCATION)
if(PX4_BOARD_LABEL STREQUAL "kty_sih")
	if(NOT CONFIG_BOARD_ROMFSROOT STREQUAL "kty_common/sih")
		message(FATAL_ERROR "KTY SIH cannot use a hardware startup script")
	endif()
	target_compile_definitions(modules__kty_control PRIVATE KTY_H743_SIH)
endif()
