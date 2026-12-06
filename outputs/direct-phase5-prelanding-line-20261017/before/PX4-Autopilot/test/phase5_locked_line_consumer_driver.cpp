// Isolated real-module test: no simulator, ROS runtime or live flight process.
#define main phase5_existing_binding_main
#include "phase5_navigator_landing_binding_harness.cpp"
#undef main
#define private public
#include "FixedwingAttitudeControl.hpp"
#undef private
#include <cassert>
void g005PublishWheelState(const float yaw_rad, const float vx)
{
	g_now += 20'000ull;

	vehicle_attitude_s attitude{};
	attitude.timestamp = g_now;
	attitude.timestamp_sample = g_now;
	const matrix::Quatf q(matrix::Eulerf(0.f, 0.f, yaw_rad));
	q.copyTo(attitude.q);
	sim_publish(ORB_ID(vehicle_attitude), attitude);

	vehicle_status_s status{};
	status.timestamp = g_now;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	sim_publish(ORB_ID(vehicle_status), status);

	vehicle_control_mode_s control{};
	control.timestamp = g_now;
	control.flag_control_auto_enabled = true;
	sim_publish(ORB_ID(vehicle_control_mode), control);

	vehicle_land_detected_s land{};
	land.timestamp = g_now;
	land.landed = true;
	sim_publish(ORB_ID(vehicle_land_detected), land);

	// Above the 1 m/s the wheel controller only integrates over, so a cycle that clears the
	// integrator is observable: on a stationary vehicle there would be nothing to clear and the
	// branch would be indistinguishable from one that never ran.
	vehicle_local_position_s local{};
	local.timestamp = g_now;
	local.xy_valid = true;
	local.v_xy_valid = true;
	local.vx = vx;
	sim_publish(ORB_ID(vehicle_local_position), local);

	vehicle_angular_velocity_s rates{};
	rates.timestamp = g_now;
	rates.xyz[2] = 0.1f;
	sim_publish(ORB_ID(vehicle_angular_velocity), rates);

	manual_control_setpoint_s manual{};
	manual.timestamp = g_now;
	manual.yaw = 0.25f;
	sim_publish(ORB_ID(manual_control_setpoint), manual);
}


int main() {
 using namespace runwaytakeoff;
 sim_navigator_reset(); g_now=60000000;
 sim_set_int("FW_W_EN",1); sim_set_float("FW_WR_P",0.5f); sim_set_float("FW_WR_I",0.1f);
 sim_set_float("FW_WR_TC",0.5f); sim_set_float("FW_W_RMAX",30.f);
 auto &registry=phase5WheelConsumerRegistry(); registry.settleProcessIdentity(777);
 FixedwingAttitudeControl wheel;
 g005PublishWheelState(0.5f,3.f);
 fixed_wing_runway_control_s frame{}; frame.timestamp=g_now; frame.wheel_steering_neutral=true;
 sim_publish(ORB_ID(fixed_wing_runway_control),frame); wheel.Run();
 assert(wheel._phase5_registration_settled);
 Phase5Rollout::Inputs i{}; i.enabled=i.armed=i.auto_enabled=i.landed=true;
 i.session_valid=i.session_matches=true; i.session_key=9; i.phase5_registry=&registry;
 i.publisher=Phase5Rollout::PUBLISHER_LANDING;
 i.line_tracking_enabled=true; i.line_guidance_valid=true; i.line_heading_rad_ned=1.f;
 Phase5Rollout::State state{};
 g005PublishWheelState(0.5f,3.f);
 auto v=Phase5Rollout::evaluate(i,g_now,state);
 assert(v.owner==Phase5Rollout::OWNER_PX4_LINE && v.frame_purpose==PURPOSE_PHASE5_LINE);
 assert(v.ownership_token!=0 && !v.vision_authority);
 phase5_rollout_status_s status{}; status.timestamp=g_now; status.protocol_version=1;
 status.enabled=status.session_active=status.authoritative=status.landed=true;
 status.owner=v.owner; status.frame_purpose=v.frame_purpose; status.ownership_token=v.ownership_token;
 frame.timestamp=g_now; frame.wheel_steering_neutral=false; frame.wheel_steering_enabled=true;
 frame.wheel_steering_heading_rad=v.wheel_heading_rad;
 sim_publish(ORB_ID(phase5_rollout_status),status);sim_publish(ORB_ID(fixed_wing_runway_control),frame);
 wheel.Run();
 assert(wheel._phase5_had_ownership && wheel._phase5_owned_token==v.ownership_token);
 assert(std::fabs(wheel._steering_wheel_yaw_setpoint-1.f)<1e-6f);
 landing_gear_wheel_s report{}; assert(sim_read(ORB_ID(landing_gear_wheel),report));
 assert(report.wheel_consumer_purpose==landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_LINE);
 assert(report.wheel_consumer_owner==Phase5Rollout::OWNER_PX4_LINE);
 assert(registry.obligation()==OBLIGATION_ACTIVE);
 // Broken frame identity must release the line exactly as it releases visual ownership.
 g005PublishWheelState(0.5f,3.f);frame.timestamp=g_now;status.timestamp=g_now-1;
 sim_publish(ORB_ID(phase5_rollout_status),status);sim_publish(ORB_ID(fixed_wing_runway_control),frame);
 wheel.Run(); assert(!wheel._phase5_had_ownership);
 assert(sim_read(ORB_ID(landing_gear_wheel),report));
 assert(report.wheel_consumer_purpose==landing_gear_wheel_s::WHEEL_CONSUMER_PURPOSE_PHASE5_CLEANUP);
 assert(report.wheel_consumer_owner==Phase5Rollout::OWNER_PX4_LINE);
 CleanupReceipt receipt{}; receipt.owner_token=report.wheel_consumer_owner_token;
 receipt.process_id=report.wheel_consumer_process_id;receipt.consumer_instance=report.wheel_consumer_instance;
 receipt.owner=report.wheel_consumer_owner;receipt.result=report.wheel_consumer_result;
 uint8_t refusal=REGISTRY_OK; assert(registry.recordReceipt(receipt,g_now,refusal));
 assert(registry.obligation()==OBLIGATION_CLOSED_ACK);
 std::printf("PASS: real PX4 line consumer, frame binding, owner4 receipt and cleanup closure\n");
 return 0;
}
