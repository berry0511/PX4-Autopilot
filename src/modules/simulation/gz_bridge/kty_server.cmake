# Shared by KTY SITL and the standalone HITL launcher (cmake -P).
# Harmonic defaults to a NED world vector, but sensor poses are ENU.
# Convert before the sensor rotates the world vector into its frame.
file(READ "${CMAKE_CURRENT_LIST_DIR}/server.config" kty_server)
string(REPLACE "systems::Magnetometer\"/>"
	"systems::Magnetometer\"><use_earth_frame_ned>false</use_earth_frame_ned><use_units_gauss>true</use_units_gauss></plugin>"
	kty_server "${kty_server}")
if(NOT kty_server MATCHES "<use_earth_frame_ned>false")
	message(FATAL_ERROR "KTY Gazebo magnetic frame configuration missing")
endif()
file(WRITE "${gz_server_config}" "${kty_server}")
