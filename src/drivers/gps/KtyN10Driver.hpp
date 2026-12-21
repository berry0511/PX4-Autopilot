#pragma once
#include "KtyN10.hpp"
#include "KtyUbx.hpp"

namespace kty
{
class N10Driver final : public GPSHelper
{
public:
	N10Driver(GPSCallbackPtr cb, void *user, sensor_gps_s &gps, UbxBaseline &raw) :
		GPSHelper(cb, user), _gps(gps), _raw(raw) {}

	int configure(unsigned &baud, const GPSConfig &config) override
	{
		if ((baud && baud != 460800) || config.output_mode != OutputMode::GPS) { return -1; }
		baud = 460800;
		return setBaudrate(460800);
	}

	int receive(unsigned timeout) override
	{
		const uint64_t deadline = hrt_absolute_time() + timeout * 1000ULL;

		while (hrt_absolute_time() < deadline) {
			if (_pos >= _size) {
				_pos = 0;
				_size = read(_rx, sizeof(_rx), 50);
				if (_size < 0) { return -1; }
			}

			while (_pos < _size) {
				ubx_payload_rx_nav_pvt_t p{};

				if (_parser.push(_rx[_pos++], p)) {
					const uint64_t now = hrt_absolute_time();

					if (!_parser.report(p, now, _gps)) { continue; }

					// Never let an invalid fix qualify on the separate KTY input.
					// gps_dump retains the original bytes including rejected flags.
					if (!_gps.vel_ned_valid) {
						p.fixType = 0;
						p.flags = 0;
					}

					_raw.observe(p, now);
					++_rate_count_lat_lon;
					++_rate_count_vel;
					return 1;
				}
			}
		}

		return -1;
	}

private:
	sensor_gps_s &_gps;
	UbxBaseline &_raw;
	N10Parser _parser{};
	alignas(int) uint8_t _rx[GPS_READ_BUFFER_SIZE]{};
	int _pos{}, _size{};
};
}
