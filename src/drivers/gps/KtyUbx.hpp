#pragma once

#include "devices/src/ubx.h"
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/kty_gnss_baseline.h>
#include <uORB/topics/kty_gnss_pvt.h>

namespace kty
{
// One per GPS task. Raw observations only: no heading, calibration or fix policy.
class UbxBaseline
{
public:
	static UbxBaseline *owner(GPSCallbackPtr callback, void *user);

	void begin(uint32_t device, uint64_t now)
	{
		_data = {};
		_data.receiver_epoch = now;
		_data.device_id = device;
	}

	void end(uint64_t now)
	{
		if (_data.latest_pvt_timestamp) {
			kty_gnss_pvt_s ended{};
			ended.timestamp = now;
			ended.receiver_epoch = _data.receiver_epoch;
			ended.device_id = _data.device_id;
			_pvt_pub.publish(ended);
		}

		if (_data.has_relative) {
			const auto device = _data.device_id;
			const auto epoch = _data.receiver_epoch;
			_data = {};
			_data.device_id = device;
			_data.receiver_epoch = epoch;
			_data.timestamp = now;
			_pub.publish(_data);
		}

		_data = {};
	}

	void observe(const ubx_payload_rx_nav_pvt_t &p, uint64_t now)
	{
		if (!_data.device_id || !_data.receiver_epoch) {
			return;
		}

		kty_gnss_pvt_s raw{};
		raw.timestamp = now;
		raw.receiver_epoch = _data.receiver_epoch;
		raw.device_id = _data.device_id;
		raw.itow_ms = p.iTOW;
		raw.latitude_e7 = p.lat;
		raw.longitude_e7 = p.lon;
		raw.altitude_msl_mm = p.hMSL;
		raw.velocity_ned_mm_s[0] = p.velN;
		raw.velocity_ned_mm_s[1] = p.velE;
		raw.velocity_ned_mm_s[2] = p.velD;
		raw.h_acc_mm = p.hAcc;
		raw.v_acc_mm = p.vAcc;
		raw.s_acc_mm_s = p.sAcc;
		raw.fix_type = p.fixType;
		raw.flags = p.flags;
		raw.num_sv = p.numSV;
		raw.has_pvt = true;
		_pvt_pub.publish(raw);
		_data.latest_pvt_timestamp = now;

		// Republish the frozen pair, never relabel a previous baseline with a new fix.
		if (_data.has_relative) {
			_pub.publish(_data);
		}

		_pvt_itow_ms = p.iTOW;
		_pvt_fix_type = p.fixType;
		_pvt_flags = p.flags;
	}

	void observe(const ubx_payload_rx_nav_relposned_t &r, uint64_t now)
	{
		if (!_data.device_id || !_data.receiver_epoch) {
			return;
		}

		_data.timestamp = now;
		_data.pvt_timestamp = _data.latest_pvt_timestamp;
		if (_data.pvt_timestamp) {
			_data.pvt_itow_ms = _pvt_itow_ms;
			_data.pvt_flags = _pvt_flags;
			_data.pvt_fix_type = _pvt_fix_type;
		}

		_data.relative_itow_ms = r.iTOW;
		_data.relative_version = r.version;
		_data.reference_station_id = r.refStationId;
		_data.position_cm[0] = r.relPosN;
		_data.position_cm[1] = r.relPosE;
		_data.position_cm[2] = r.relPosD;
		_data.accuracy_ne[0] = r.accN;
		_data.accuracy_ne[1] = r.accE;
		_data.relative_flags = r.flags;
		_data.has_relative = true;
		_pub.publish(_data);
	}

private:
	uint32_t _pvt_itow_ms{};
	uint8_t _pvt_flags{}, _pvt_fix_type{};
	uORB::PublicationMulti<kty_gnss_pvt_s> _pvt_pub{ORB_ID(kty_gnss_pvt)};
	kty_gnss_baseline_s _data{};
	uORB::PublicationMulti<kty_gnss_baseline_s> _pub{ORB_ID(kty_gnss_baseline)};
};
}
