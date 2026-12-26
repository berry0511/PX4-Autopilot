#pragma once

#include <px4_platform_common/events.h>
#include <systemlib/mavlink_log.h>

namespace kty_flight_events
{
// Use the existing IDs from Commander.cpp (PX4 generates the event catalog
// from .cpp only). Reporting owner changes only on KTY; no motor authority.
inline void takeoff(orb_advert_t *pub)
{
	mavlink_log_info(pub, "Takeoff detected\t");
	events::send(events::ID("commander_takeoff_detected"), events::Log::Info, "Takeoff detected");
}

inline void landing(orb_advert_t *pub)
{
	mavlink_log_info(pub, "Landing detected\t");
	events::send(events::ID("commander_landing_detected"), events::Log::Info, "Landing detected");
}
}
