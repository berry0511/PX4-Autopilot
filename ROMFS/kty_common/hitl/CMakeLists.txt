# Dedicated root keeps the PX4 airframe metadata scanner on 1001 only.
if(NOT PX4_BOARD_LABEL STREQUAL "kty_hitl" OR NOT CONFIG_MODULES_KTY_ESTIMATOR
	OR NOT CONFIG_MODULES_MAVLINK
	OR NOT CONFIG_MODULES_KTY_CONTROL OR NOT CONFIG_MODULES_COMMANDER
	OR NOT CONFIG_MODULES_LAND_DETECTOR OR NOT CONFIG_DRIVERS_RC_INPUT)
	message(FATAL_ERROR "Incomplete KTY HITL configuration")
endif()
if(NOT PX4_BOARD STREQUAL "micoair_h743-v2" OR CONFIG_MODULES_SIMULATION_SIMULATOR_SIH
	OR NOT CONFIG_MODULES_SIMULATION_PWM_OUT_SIM OR CONFIG_MODULES_SIMULATION_SENSOR_BARO_SIM
	OR CONFIG_MODULES_SIMULATION_SENSOR_MAG_SIM OR CONFIG_MODULES_SIMULATION_SENSOR_GPS_SIM
	OR CONFIG_DRIVERS_DSHOT OR CONFIG_DRIVERS_PWM_OUT OR CONFIG_DRIVERS_TAP_ESC
	OR CONFIG_DRIVERS_PX4IO OR CONFIG_DRIVERS_UAVCAN OR CONFIG_DRIVERS_CYPHAL
	OR CONFIG_DRIVERS_GNSS_KTY_N10 OR CONFIG_DRIVERS_GPS OR CONFIG_SYSTEMCMDS_ACTUATOR_TEST
	OR NOT CONFIG_BOARD_PARAM_FILE STREQUAL "/fs/microsd/kty_hitl.bson")
	message(FATAL_ERROR "KTY HITL requires isolated H743 simulation, storage and virtual outputs")
endif()

set(stage ${CMAKE_CURRENT_BINARY_DIR}/files)
set(romfs_src_dir ${stage} PARENT_SCOPE)
set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_CMAKE_FILES ${CMAKE_CURRENT_LIST_FILE})
function(hitl_file source destination)
	configure_file(${source} ${stage}/init.d/${destination} COPYONLY)
	set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_FILES ${stage}/init.d/${destination})
endfunction()
hitl_file(init.d/rcS rcS)
# Use PX4's own serial policy, but do not run physical sensor drivers from
# rc.serial. The standard ROMFS build supplies the shared rc.serial_port.
set(serial_dir ${CMAKE_CURRENT_BINARY_DIR}/mavlink)
set(generator ${PX4_SOURCE_DIR}/Tools/serial/generate_config.py)
set(mavlink_config ${PX4_SOURCE_DIR}/src/modules/mavlink/module.yaml)
file(MAKE_DIRECTORY ${serial_dir})
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
	${generator} ${mavlink_config} ${PX4_SOURCE_DIR}/Tools/serial/rc.serial.jinja)
execute_process(COMMAND ${PYTHON_EXECUTABLE} ${generator}
	--rc-dir ${serial_dir} --serial-ports ${board_serial_ports}
	--config-files ${mavlink_config}
	RESULT_VARIABLE hitl_serial_result)
if(NOT hitl_serial_result EQUAL 0)
	message(FATAL_ERROR "Cannot generate HITL MAVLink startup")
endif()
hitl_file(${serial_dir}/rc.serial rc.kty_mavlink)
# No UAVCAN parameter exists in this build. Keep the upstream file intact.
set(quad airframes/1001_rc_quad_x.hil)
hitl_file(init.d/${quad} ${quad})
file(READ ${stage}/init.d/${quad} airframe)
string(REPLACE "param set UAVCAN_ENABLE 0" "param set -s UAVCAN_ENABLE 0" airframe "${airframe}")
# Use the same X500 design data as SITL. Dedicated HITL storage may
# retain a previous geometry; apply the model as in the original HIL root.
set(x500 ${CMAKE_CURRENT_SOURCE_DIR}/../init.d/rc.kty_x500)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${x500})
file(STRINGS ${x500} geometry REGEX "^param set ")
list(APPEND geometry "param set MPC_THR_HOVER 0.6" "param set HIL_ACT_REV 0")
string(REGEX REPLACE "param set-default CA_ROTOR[0-3]_[A-Z]+ [^\n]*\n" "" airframe "${airframe}")
string(REPLACE ";" "\n" geometry "${geometry}")
string(REPLACE "param set-default CA_" "param set CA_" airframe "${airframe}")
string(REPLACE "param set-default HIL_ACT_" "param set HIL_ACT_" airframe "${airframe}")
file(WRITE ${stage}/init.d/${quad} "${airframe}\n${geometry}\n")
hitl_file(../init.d/rc.board_arch_defaults rc.board_arch_defaults)
hitl_file(../init.d/rc.kty_apps rc.kty_apps)
hitl_file(../init.d/rc.kty_defaults rc.mc_defaults)
hitl_file(../../px4fmu_common/init.d/rc.logging rc.logging)
hitl_file(../../px4fmu_common/init.d/rc.sysinit rc.sysinit)
hitl_file(../init.d/rc.kty_logging rc.kty_logging)
configure_file(../logger_topics.txt ${stage}/kty_logger_topics.txt COPYONLY)
set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_FILES ${stage}/kty_logger_topics.txt)
