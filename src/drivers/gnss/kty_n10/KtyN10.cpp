#include <lib/kty/N10DeviceTypes.hpp>
#include "KtyN10.hpp"
#include <drivers/drv_hrt.h>
#include <drivers/drv_sensor.h>
#include <lib/drivers/magnetometer/PX4Magnetometer.hpp>
#include <lib/drivers/device/Device.hpp>
#include <lib/parameters/param.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/cli.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/module.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/debug_key_value.h>
#include <uORB/topics/gps_dump.h>
#include <uORB/topics/kty_gnss_pvt.h>
#include <uORB/topics/sensor_gps.h>

namespace kty
{
class N10 final : public ModuleBase
{
public:
	static Descriptor desc;

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_n10", "driver");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, nullptr, "kty_n10 serial port", false);
		PRINT_MODULE_USAGE_PARAM_INT('b', 460800, 0, INT32_MAX, "Port baud rate (0: passive default)", true);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_ERROR;
	}

	static ModuleBase *instantiate(int argc, char *argv[])
	{
		const char *port = nullptr;
		const char *arg = nullptr;
		int index = 1;
		int baud = 460800;
		int ch;

		while ((ch = px4_getopt(argc, argv, "d:b:", &index, &arg)) != EOF) {
			switch (ch) {
			case 'd': port = arg; break;

			case 'b':
				if (px4_get_parameter_value(arg, baud) != 0) { return nullptr; }

				break;

			default: return nullptr;
			}
		}

		// PX4 serial profiles use zero for Auto. N10 is passive: no probing.
		if (baud == 0) { baud = 460800; }

		// NuttX SerialImpl::readAtLeast divides by (baud / 10).
		if (!port || !device::Serial::validatePort(port) || baud < 10) {
			PX4_ERR("kty_n10 requires a serial port and a valid baud rate");
			return nullptr;
		}

		// Match the PX4 serial device identity on /dev/ttyS<n>.
		const size_t len = strlen(port);
		size_t start = len;

		while (start && port[start - 1] >= '0' && port[start - 1] <= '9') { --start; }

		if (start == len) { return nullptr; }

		unsigned bus = 0;

		for (size_t i = start; i < len; ++i) {
			bus = bus * 10 + (port[i] - '0');

			if (bus > 31) { return nullptr; }
		}

		return new N10(port, static_cast<uint8_t>(bus), static_cast<uint32_t>(baud));
	}

	static int spawn(int, char *argv[])
	{
		desc.task_id = px4_task_spawn_cmd("kty_n10", SCHED_DEFAULT, SCHED_PRIORITY_SLOW_DRIVER,
						 2300, trampoline, argv);
		return desc.task_id < 0 ? PX4_ERROR : PX4_OK;
	}

	static int trampoline(int argc, char *argv[])
	{
		return run_trampoline_impl(desc, instantiate, argc, argv);
	}

	int print_status() override
	{
		PX4_INFO("kty_n10 passive %u, device %u", (unsigned)_uart.getBaudrate(), (unsigned)_id.devid);
		PX4_INFO("N10 external mag ID %u", (unsigned)_mag.get_device_id());
		return PX4_OK;
	}

	void run() override
	{
		int32_t mode{};
		const auto handle = param_find("GPS_DUMP_COMM");
		const bool dump = handle != PARAM_INVALID && param_get(handle, &mode) == PX4_OK && mode == 1;
		uint8_t data[256];

		while (!should_exit()) {
			if (!_uart.isOpen() && !_uart.open()) {
				px4_usleep(200000);
				continue;
			}

			const ssize_t count = _uart.readAtLeast(data, sizeof(data), 1, 50);
			const uint64_t now = hrt_absolute_time();

			if (count < 0 || _parser.timedOut(now)) {
				endSession(now);

				if (count < 0) {
					_uart.close();
					px4_usleep(100000);
					continue;
				}
			}

			if (count > 0) { _parser.beginBatch(now); }

			N10Pvt p{};

			for (ssize_t i = 0; i < count; ++i) {
				if (dump) { capture(data[i]); }

				N10Field field{};

				if (_parser.push(data[i], p, &field)) { report(p); }

				if (_fresh.accept(field, now)) {
					_mag.update(now, field.gauss(0), field.gauss(1), field.gauss(2));
				}
			}
		}

		endSession(hrt_absolute_time());
		_uart.close();
	}

private:
	N10(const char *port, uint8_t bus, uint32_t baud) : _uart(port, baud)
	{
		_id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
		_id.devid_s.bus = bus;
		_id.devid_s.devtype = DRV_GPS_DEVTYPE_N10;
		_mag.set_device_id(_id.devid);
		_mag.set_device_type(DRV_MAG_DEVTYPE_KTY_N10);
	}

	// GPS_RAW_INT has no pDOP field. Keep the receiver integer separate
	// from horizontal/vertical DOP and the metre-valued uncertainties.
	void publishDop(uint64_t now, uint16_t raw)
	{
		debug_key_value_s value{};
		value.timestamp = now;
		memcpy(value.key, "PDOP_RAW", sizeof("PDOP_RAW"));
		value.value = raw == UINT16_MAX ? NAN : float(raw);
		_dop.publish(value);
	}

	void report(const N10Pvt &p)
	{
		const uint64_t now = hrt_absolute_time();
		sensor_gps_s gps{};

		if (!_parser.report(p, now, gps)) { return; }

		if (!_epoch) { _epoch = now; }

		gps.device_id = _id.devid;
		kty_gnss_pvt_s raw{};
		raw.timestamp = now;
		raw.receiver_epoch = _epoch;
		raw.device_id = _id.devid;
		N10Parser::observation(p, gps.vel_ned_valid, raw);
		_pvt.publish(raw);
		_gps.publish(gps);
		publishDop(now, raw.pdop_raw);
	}

	void endSession(uint64_t now)
	{
		if (_epoch) {
			kty_gnss_pvt_s end{};
			end.timestamp = now;
			end.receiver_epoch = _epoch;
			end.device_id = _id.devid;
			end.pdop_raw = UINT16_MAX;
			_pvt.publish(end);
			publishDop(now, end.pdop_raw);
		}

		_epoch = 0;
		_parser = {};
		_chunk.len = 0;
	}

	void capture(uint8_t byte)
	{
		_chunk.data[_chunk.len++] = byte;

		if (_chunk.len == sizeof(_chunk.data)) {
			_chunk.timestamp = hrt_absolute_time();
			_chunk.device_id = _id.devid;
			_dump.publish(_chunk);
			_chunk.len = 0;
		}
	}

	device::Serial _uart;
	device::Device::DeviceId _id{};
	N10Parser _parser{};
	PX4Magnetometer _mag{0};
	N10Freshness _fresh{};
	uORB::Publication<debug_key_value_s> _dop{ORB_ID(debug_key_value)};
	uint64_t _epoch{};
	gps_dump_s _chunk{};
	uORB::Publication<gps_dump_s> _dump{ORB_ID(gps_dump)};
	uORB::PublicationMulti<sensor_gps_s> _gps{ORB_ID(sensor_gps)};
	uORB::Publication<kty_gnss_pvt_s> _pvt{ORB_ID(kty_gnss_pvt)};
};

ModuleBase::Descriptor N10::desc{spawn, [](int, char **) { return usage(nullptr); }, usage};
} // namespace kty

extern "C" __EXPORT int kty_n10_main(int argc, char *argv[])
{
	return ModuleBase::main(kty::N10::desc, argc, argv);
}
