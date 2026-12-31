# KTY owns the two rcS entry points. Stage only the required platform files
# at their native paths for PX4's ROMFS tar, airframe and serial generators.
if(NOT CONFIG_MODULES_KTY_ESTIMATOR OR NOT CONFIG_MODULES_KTY_CONTROL
	OR NOT CONFIG_MODULES_LAND_DETECTOR OR NOT CONFIG_MODULES_COMMANDER)
	message(FATAL_ERROR "Incomplete KTY startup configuration")
endif()

set(stage ${CMAKE_CURRENT_BINARY_DIR}/files)
set(native ${CMAKE_CURRENT_SOURCE_DIR}/../px4fmu_common)
set(romfs_src_dir ${stage} PARENT_SCOPE)
set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_CMAKE_FILES ${CMAKE_CURRENT_LIST_FILE})

function(kty_romfs source destination)
	configure_file(${source} ${stage}/${destination} COPYONLY)
	set_property(GLOBAL APPEND PROPERTY PX4_ROMFS_FILES ${stage}/${destination})
endfunction()

# Native airframes source this exact filename on both platforms.
kty_romfs(init.d/rc.kty_defaults init.d/rc.mc_defaults)
kty_romfs(init.d/rc.kty_apps init.d/rc.kty_apps)
kty_romfs(logger_topics.txt kty_logger_topics.txt)
if(KTY_CYCLE_TRACE)
	file(APPEND ${stage}/kty_logger_topics.txt "kty_cycle_trace 0 0\n")
endif()
kty_romfs(init.d/airframes/4001_quad_x init.d/airframes/4001_quad_x)
kty_romfs(${native}/init.d/rc.logging init.d/rc.logging)

if(PX4_BOARD STREQUAL "px4_sitl")
	# PX4 creates command links on link, but does not retire links from a
	# previous board configuration. Remove only the old PX4-owned aliases.
	foreach(command ekf2 attitude_estimator_q local_position_estimator
		mc_att_control mc_pos_control mc_rate_control mc_autotune_attitude_control
		mc_hover_thrust_estimator flight_mode_manager rover_ackermann rover_differential rover_mecanum replay)
		string(TOUPPER "${command}" module)
		if(CONFIG_MODULES_${module})
			continue()
		endif()
		set(link "${PX4_BINARY_DIR}/bin/${PX4_SHELL_COMMAND_PREFIX}${command}")
		if(IS_SYMLINK "${link}" AND NOT IS_SYMLINK "${PX4_BINARY_DIR}/bin")
			file(READ_SYMLINK "${link}" target)
			if(target STREQUAL "px4")
				file(REMOVE "${link}")
			endif()
		endif()
	endforeach()

	kty_romfs(init.d/rc.kty_x500 init.d/rc.kty_x500)
	kty_romfs(init.d/rc.kty_lidar_down init.d/rc.kty_lidar_down)
	kty_romfs(init.d-posix/rcS init.d-posix/rcS)
	foreach(file px4-rc.gzsim px4-rc.mavlink airframes/4001_gz_x500 airframes/4016_gz_x500_lidar_down)
		kty_romfs(${native}/init.d-posix/${file} init.d-posix/${file})
	endforeach()
elseif(PX4_BOARD STREQUAL "micoair_h743-v2")
	kty_romfs(init.d/rcS init.d/rcS)
	kty_romfs(init.d/rc.kty_logging init.d/rc.kty_logging)
	kty_romfs(init.d/rc.board_arch_defaults init.d/rc.board_arch_defaults)
	kty_romfs(init.d/rc.kty_h743 init.d/rc.kty_h743)
	foreach(file rc.sysinit rc.sensors)
		kty_romfs(${native}/init.d/${file} init.d/${file})
	endforeach()
else()
	message(FATAL_ERROR "Unsupported KTY target: ${PX4_BOARD}")
endif()
