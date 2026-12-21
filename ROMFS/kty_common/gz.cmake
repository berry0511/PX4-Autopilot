# The daemon and its startup shell must inherit the same profile. Never
# overwrite an explicit diagnostic selection or turn an opt-out into FLIGHT.
set(kty_x500_launch /bin/sh -c [=[if [ -z "${PX4_KTY_X500_FLIGHT+x}${PX4_KTY_X500_STOP+x}${PX4_KTY_X500_SHADOW+x}${PX4_KTY_X500_BENCH+x}" ]\; then export PX4_KTY_X500_FLIGHT=1\; fi\; exec "$0"]=])

# Keep the native model, bridge and world. Only adapt the two source rates
# and physics step to the existing KTY 800 Hz test contract in the build tree.
set(gz_source ${PX4_SOURCE_DIR}/Tools/simulation/gz)
set(gz_stage ${PX4_BINARY_DIR}/kty_gz)
set(base models/x500_base)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
	${gz_source}/${base}/model.sdf ${gz_source}/worlds/default.sdf)
file(READ ${gz_source}/${base}/model.sdf model)
file(READ ${gz_source}/worlds/default.sdf world)
if(NOT model MATCHES "<update_rate>250</update_rate>" OR
   NOT world MATCHES "<max_step_size>0[.]004</max_step_size>" OR
   NOT world MATCHES "<real_time_update_rate>250</real_time_update_rate>")
	message(FATAL_ERROR "Recheck KTY Gazebo timing against the pinned PX4 model")
endif()
string(REPLACE "<update_rate>250</update_rate>" "<update_rate>800</update_rate>" model "${model}")
string(REPLACE "<max_step_size>0.004</max_step_size>" "<max_step_size>0.00125</max_step_size>" world "${world}")
string(REPLACE "<real_time_update_rate>250</real_time_update_rate>" "<real_time_update_rate>800</real_time_update_rate>" world "${world}")
configure_file(${gz_source}/${base}/model.config ${gz_stage}/${base}/model.config COPYONLY)
foreach(resource meshes materials)
	file(CREATE_LINK ${gz_source}/${base}/${resource} ${gz_stage}/${base}/${resource} SYMBOLIC)
endforeach()
file(WRITE ${gz_stage}/${base}/model.sdf "${model}")
file(WRITE ${gz_stage}/worlds/default.sdf "${world}")
file(APPEND ${PX4_BINARY_DIR}/rootfs/gz_env.sh
	"export GZ_SIM_RESOURCE_PATH=\"${gz_stage}/models:\$GZ_SIM_RESOURCE_PATH\"\n"
	"if [ \"\$PX4_GZ_WORLD\" = default ]; then export PX4_GZ_WORLDS=\"${gz_stage}/worlds\"; fi\n")
