// Probe: how the post-convergence course residual grows with the approach length.
//
// The derivation compares the WGS84 round-trip course against the handoff yaw after removing the
// local frame's meridian convergence. What is left is the azimuthal-equidistant frame's own
// distortion plus float32 quantisation of the captured local pair. `Limits::course_tolerance_rad`
// has to cover that at the longest approach the derivation will accept, so this sweep measures it
// at a typical approach (1271 m) and near the `maximum_approach_length_m` bound (9911 m) over 24
// headings, both orbit directions being irrelevant to the residual.
//
// Build and run from `PX4-Autopilot/`:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -Werror
//       -I src/modules/fw_mode_manager/runway_takeoff
//       -o /tmp/lg_scale outputs/phase5_g003_evidence/course_residual_scaling_probe.cpp
//       src/modules/fw_mode_manager/runway_takeoff/LandingGeometry.cpp
//       src/modules/fw_mode_manager/runway_takeoff/LandingSession.cpp
//   /tmp/lg_scale
#include "LandingGeometry.h"

#include <cmath>
#include <cstdio>

using namespace runwaytakeoff;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kOriginLatitudeDeg = 47.397742;
constexpr double kOriginLongitudeDeg = 8.545594;

double radians(double degrees) { return degrees * (kPi / 180.0); }

// Runway-aligned placement: `station` along the heading from the anchor, `lateral` to the right.
LandingGeometry::Vec2 place(double heading_rad, double station_m, double lateral_m, const LandingGeometry::Vec2 &anchor)
{
	return LandingGeometry::Vec2{anchor.north_m + station_m * std::cos(heading_rad) + lateral_m * -std::sin(heading_rad),
		    anchor.east_m + station_m * std::sin(heading_rad) + lateral_m * std::cos(heading_rad)};
}

void sweep(const char *label, double loiter_altitude_m)
{
	double worst = 0.0;
	double worst_heading_deg = 0.0;
	double approach_length_m = 0.0;
	int valid = 0;

	for (double heading_deg = 0.0; heading_deg < 360.0; heading_deg += 15.0) {
		const double psi = radians(heading_deg);

		LandingSession::Origin origin{};
		origin.valid = true;
		origin.latitude_deg = kOriginLatitudeDeg;
		origin.longitude_deg = kOriginLongitudeDeg;
		origin.timestamp = 1'000'000;

		const LandingGeometry::Vec2 anchor{0.0, 0.0};

		auto sample = [&](const LandingGeometry::Vec2 &local, uint64_t timestamp) {
			LandingSession::Sample s{};
			s.valid = true;
			s.timestamp = timestamp;
			LandingGeometry::reprojectToGlobal(origin, local.north_m, local.east_m, s.latitude_deg, s.longitude_deg);
			s.local_x_m = static_cast<float>(local.north_m);
			s.local_y_m = static_cast<float>(local.east_m);
			s.origin = origin;
			return s;
		};

		LandingGeometry::Session session{};
		session.valid = true;
		session.px4_boot_nonce = 1;
		session.armed_session_id = 2;
		session.pre_arm = sample(place(psi, -400.0, 15.0, anchor), 1'900'000);
		session.handoff = sample(place(psi, 0.0, 15.0, anchor), 1'950'000);
		session.handoff_heading_rad = psi;

		LandingGeometry::UploadedPattern pattern{};
		pattern.valid = true;
		pattern.loiter_index = 3;
		pattern.land_index = 4;
		pattern.predecessor_is_loiter_to_alt = true;
		pattern.loiter_exit_xtrack = true;
		pattern.force_heading = true;
		pattern.loiter_radius_m = 75.0;
		pattern.loiter_altitude_m = loiter_altitude_m;
		pattern.land_altitude_m = 0.0;

		double anchor_latitude_deg = NAN;
		double anchor_longitude_deg = NAN;
		LandingGeometry::reprojectToGlobal(origin, 0.0, 0.0, anchor_latitude_deg, anchor_longitude_deg);

		// Generously sized so the runway checks never mask the residual being measured.
		LandingGeometry::Runway runway{};
		runway.valid = true;
		runway.anchor_latitude_deg = anchor_latitude_deg;
		runway.anchor_longitude_deg = anchor_longitude_deg;
		runway.heading_deg = heading_deg;
		runway.length_m = 200'000.0;
		runway.width_m = 100'000.0;
		runway.lateral_margin_m = 2.0;
		runway.longitudinal_margin_m = 5.0;
		runway.required_rollout_m = 100.0;

		LandingGeometry::Clearance clearance{};
		clearance.valid = true;
		clearance.max_corridor_elevation_m = -20.0;
		clearance.touchdown_zone_m = 50.0;
		clearance.required_clearance_m = 5.0;

		LandingGeometry::Limits limits{};
		limits.fw_lnd_ang_deg = 5.0;

		const LandingGeometry::Result result = LandingGeometry::derive(session, pattern, runway, clearance, limits, 2'000'000);

		if (!result.valid) {
			std::printf("  heading %5.1f deg REJECTED %s\n", heading_deg,
				    LandingGeometry::reasonToken(result.reason));
			continue;
		}

		++valid;
		approach_length_m = result.approach_length_m;

		if (std::fabs(result.course_error_rad) > worst) {
			worst = std::fabs(result.course_error_rad);
			worst_heading_deg = heading_deg;
		}
	}

	std::printf("%-24s loiter_altitude=%6.1f m  L=%8.1f m  valid=%2d/24  worst|course_error|=%.4e rad "
		    "(heading %.0f deg)\n", label, loiter_altitude_m, approach_length_m, valid, worst,
		    worst_heading_deg);
}
} // namespace

int main()
{
	sweep("typical", 100.0);
	sweep("near the 10 km bound", 780.0);
	return 0;
}
