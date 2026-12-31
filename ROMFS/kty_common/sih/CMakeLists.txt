# Dedicated root for adapted SIH airframes, independent of physical boards.
if(NOT PX4_BOARD_LABEL STREQUAL "kty_sih" OR NOT CONFIG_MODULES_KTY_ESTIMATOR
	OR NOT CONFIG_MODULES_KTY_CONTROL OR NOT CONFIG_MODULES_COMMANDER
	OR NOT CONFIG_MODULES_LAND_DETECTOR OR NOT CONFIG_DRIVERS_RC_INPUT)
	message(FATAL_ERROR "Incomplete KTY SIH configuration")
endif()
if(NOT PX4_BOARD STREQUAL "micoair_h743-v2" OR NOT CONFIG_MODULES_SIMULATION_SIMULATOR_SIH
	OR NOT CONFIG_MODULES_SIMULATION_PWM_OUT_SIM OR NOT CONFIG_MODULES_SIMULATION_SENSOR_BARO_SIM
	OR NOT CONFIG_MODULES_SIMULATION_SENSOR_MAG_SIM OR NOT CONFIG_MODULES_SIMULATION_SENSOR_GPS_SIM
	OR CONFIG_DRIVERS_DSHOT OR CONFIG_DRIVERS_PWM_OUT OR CONFIG_DRIVERS_TAP_ESC
	OR CONFIG_DRIVERS_PX4IO OR CONFIG_DRIVERS_UAVCAN OR CONFIG_DRIVERS_CYPHAL
	OR CONFIG_DRIVERS_GNSS_KTY_N10 OR CONFIG_DRIVERS_GPS OR CONFIG_SYSTEMCMDS_ACTUATOR_TEST
	OR NOT CONFIG_BOARD_PARAM_FILE STREQUAL "/fs/microsd/kty_sih.bson")
	message(FATAL_ERROR "KTY SIH requires isolated H743 simulation, storage and virtual outputs")
endif()

set(stage ${CMAKE_CURRENT_BINARY_DIR}/files)
set(romfs_src_dir ${stage} PARENT_SCOPE)
set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_CMAKE_FILES ${CMAKE_CURRENT_LIST_FILE})
function(sih_file source destination)
	configure_file(${source} ${stage}/init.d/${destination} COPYONLY)
	set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_FILES ${stage}/init.d/${destination})
endfunction()
sih_file(init.d/rcS rcS)
# No UAVCAN parameter exists in this build. Keep the upstream file intact.
set(quad airframes/1100_rc_quad_x_sih.hil)
sih_file(init.d/${quad} ${quad})
file(READ ${stage}/init.d/${quad} airframe)
string(REPLACE "param set UAVCAN_ENABLE 0" "param set -s UAVCAN_ENABLE 0" airframe "${airframe}")
string(REPLACE "param set SIH_VEHICLE_TYPE " "param set-default SIH_VEHICLE_TYPE " airframe "${airframe}")
sih_file(init.d/rc.kty_sih rc.kty_sih)
file(WRITE ${stage}/init.d/${quad} "${airframe}\n. \${R}etc/init.d/rc.kty_sih\n")
sih_file(../init.d/rc.board_arch_defaults rc.board_arch_defaults)
sih_file(../init.d/rc.kty_apps rc.kty_apps)
sih_file(../init.d/rc.kty_defaults rc.mc_defaults)
sih_file(../../px4fmu_common/init.d/rc.logging rc.logging)
sih_file(../../px4fmu_common/init.d/rc.sysinit rc.sysinit)
sih_file(../init.d/rc.kty_logging rc.kty_logging)
configure_file(../logger_topics.txt ${stage}/kty_logger_topics.txt COPYONLY)
set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_FILES ${stage}/kty_logger_topics.txt)
