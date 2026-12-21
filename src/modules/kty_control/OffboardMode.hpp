#pragma once

#include "OffboardTimeout.hpp"
#include <cstring>

namespace kty
{
// Offline, position controller enabled. Only preclassified delay, yaw and target events.
class OffboardMode
{
public:
	struct Event {
		uint32_t source_frame{}; // packed command type, sender system, component, frame
		uint32_t command{}; // 0 none, 93/112 delay, 115 yaw, 1084/1086 accepted target
		double params[16]{};
		OffboardTimeout::Refresh refresh{};
	};

	struct State {
		OffboardTimeout::Receiver rc{};
		bool airborne{}, taken_off{}, position_ready{};
		double yaw_track_error{NAN}; // preceding controller update, not measured attitude error
		int seconds_of_day{-1}; // sampled RTC, only for absolute NAV_DELAY
	};

	enum class Result { None, Processing, Finished, InvalidTime, NoPosition, InvalidYaw };

	struct Output {
		OffboardTimeout::Decision control{};
		Result result{};
		bool request_disarm{}, started{}, dispatch_target{};
		AngleTracker::YawCommand yaw{AngleTracker::YawCommand::Continue};
		double angle{};

		void apply(HeightControl::Input &z, QuadRateLoop::AngleTarget &angles, HorizontalControl::Input &xy) const
		{
			control.apply(z, angles, xy);

			if (yaw != AngleTracker::YawCommand::Continue) {
				angles.yaw_command = yaw;
				angles.angles(2) = angle;
			}
		}
	};

	void enter(uint64_t now)
	{
		_timer.enter(now);
		_active = true;
		_raised = _navigating = false;
		_low = _corner = 0;
	}

	bool step(uint64_t now, const State &s, const Event &e, Output &out)
	{
		out = {};

		if (!_active || !_timer.validReceiver(now, s.rc)) {
			_active = false;
			return false;
		}

		if (s.rc.available && groundExit(s)) {
			out.request_disarm = true;
			_active = false;
			return true;
		}

		const bool target = e.command == 1084 || e.command == 1086;
		const bool navigation = e.command == 93 || e.command == 112 || e.command == 115;

		if (!_timer.stepReceiver(now, s.rc, target ? e.refresh : OffboardTimeout::Refresh{}, out.control, _navigating)) {
			_active = false;
			return false;
		}

		if (out.control.request_rtl) {
			_active = false;
			return true;
		}

		if (out.control.manual || target) {
			_navigating = false;
			out.dispatch_target = target && !out.control.manual;
			return true;
		}

		if (e.command != 0 && !navigation) {
			_active = false;
			out = {};
			return false;
		}

		if (navigation && (!_navigating || e.command != _event.command || e.source_frame != _event.source_frame
			      || std::memcmp(e.params, _event.params, sizeof(e.params)) != 0)) {
			_event = e;
			_ticks = 0;
			_navigating = out.started = true;
		}

		if (_navigating) {
			out.result = advanceNavigation(s, out);
			_navigating = out.result == Result::Processing;
		}

		return true;
	}

private:
	bool groundExit(const State &s)
	{
		_raised |= s.rc.throttle > 35.f;

		if (s.airborne) {
			_low = _corner = 0;
			return false;
		}

		_low = s.rc.throttle < 30.f ? _low + 1 : 0;
		_corner = s.rc.throttle < 25.f && s.rc.yaw < 25.f ? _corner + 1 : 0;
		return _low > ((s.taken_off || _raised) ? 7 : 500) || _corner > 15;
	}

	Result advanceNavigation(const State &s, Output &out)
	{
		if (!s.position_ready) {
			return Result::NoPosition;
		}

		out.control.lock_xy = out.control.lock_z = true;
		const double *p = _event.params;

		if (_event.command == 115) {
			if (out.started) {
				const bool relative = fabs(p[3]) > 0.;

				if (!std::isfinite(p[3]) || !std::isfinite(relative ? p[2] : p[0])) {
					return Result::InvalidYaw;
				}

				// MAX uses parameter FOUR as radians in this branch, not parameter one.
				out.yaw = relative ? AngleTracker::YawCommand::Relative : AngleTracker::YawCommand::Absolute;
				out.angle = relative ? (p[2] > 0. ? -p[3] : p[3]) : (90. - p[0]) * (M_PI / 180.);
				return Result::Processing;
			}

			if (!std::isfinite(s.yaw_track_error)) {
				return Result::InvalidYaw;
			}

			return s.yaw_track_error < .01 ? Result::Finished : Result::Processing;
		}

		if (!std::isfinite(p[0])) {
			return Result::InvalidTime;
		}

		if (p[0] >= 0.) {
			return ++_ticks >= 50. * p[0] ? Result::Finished : Result::Processing;
		}

		if (_event.command == 112) {
			return Result::Processing;
		}

		if (s.seconds_of_day < 0 || s.seconds_of_day >= 86400 || !std::isfinite(p[1])
		    || !std::isfinite(p[2]) || !(p[3] >= 0. && p[3] <= 59.) || p[1] > 23. || p[2] > 59.
		    || (p[1] >= 0. && p[2] < 0.)) {
			return Result::InvalidTime;
		}

		const int period = p[1] >= 0. ? 86400 : (p[2] >= 0. ? 3600 : 60);
		const double time = fmax(p[1], 0.) * 3600. + fmax(p[2], 0.) * 60. + p[3];
		return s.seconds_of_day % period >= static_cast<int>(time) ? Result::Finished : Result::Processing;
	}

	OffboardTimeout _timer{};
	Event _event{};
	uint32_t _ticks{};
	uint16_t _low{}, _corner{};
	bool _active{}, _raised{}, _navigating{};
};
}
