if(CONFIG_MODULES_EKF2 OR NOT CONFIG_MODULES_KTY_ESTIMATOR)
	message(FATAL_ERROR "KTY requires an exclusive estimator")
endif()

# Keep competing multicopter controllers out of the KTY control path.
if(NOT CONFIG_MODULES_CONTROL_ALLOCATOR OR CONFIG_MODULES_MC_NN_CONTROL OR CONFIG_MODULES_MC_RAPTOR)
	message(FATAL_ERROR "KTY requires control_allocator without competing multicopter controllers")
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

# Runtime parameter handles expose types/defaults, not the YAML min/max.
set(landing_bounds ${CMAKE_CURRENT_BINARY_DIR}/LandingBounds.hpp)
set(landing_metadata
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_takeoff_land_params.yaml
	${PX4_SOURCE_DIR}/src/modules/mc_pos_control/multicopter_position_control_limits_params.yaml)
add_custom_command(OUTPUT ${landing_bounds}
	COMMAND ${PYTHON_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/landing_bounds.py ${landing_bounds} ${landing_metadata}
	DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/landing_bounds.py ${landing_metadata}
	VERBATIM)

px4_add_module(
	MODULE modules__kty_control
	MAIN kty_control
	SRCS KtyControl.cpp ${landing_bounds}
	MODULE_CONFIG parameters.yaml
	DEPENDS px4_work_queue motion_planning ControlAllocation VehicleActuatorEffectiveness ActuatorEffectiveness
)
target_include_directories(modules__kty_control PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_compile_definitions(modules__kty_control PRIVATE KTY_PX4_ALLOCATION)
if(PX4_BOARD_LABEL STREQUAL "kty_sih")
	if(NOT CONFIG_BOARD_ROMFSROOT STREQUAL "kty_common/sih")
		message(FATAL_ERROR "KTY SIH cannot use a hardware startup script")
	endif()
	target_compile_definitions(modules__kty_control PRIVATE KTY_H743_SIH)
endif()

# Keep IEEE checks and FP semantics; optimize only these control-path translation units.
target_compile_options(modules__kty_control PRIVATE -O3)

# Passive raw telemetry only on the physical TIM1 quad profile.
if(PX4_CONFIG STREQUAL "micoair_h743-v2_kty" AND CONFIG_DRIVERS_DSHOT)
	px4_add_module(
		MODULE modules__kty_rpm
		MAIN kty_rpm
		SRCS KtyRpm.cpp
		DEPENDS px4_work_queue
	)
	if(KTY_CYCLE_TRACE)
		target_compile_definitions(modules__kty_control PRIVATE KTY_CYCLE_TRACE)
		target_compile_definitions(modules__kty_rpm PRIVATE KTY_CYCLE_TRACE)
	endif()
endif()
