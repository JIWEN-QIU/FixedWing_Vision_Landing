#include "/home/raychill/FixedWing_Vision_Landing/PX4-Autopilot/src/modules/fw_lateral_longitudinal_control/Phase5NativeLandingIdle.hpp"
#include <cassert>
using namespace phase5_native_idle;
int main(){
 Inputs b{}; b.native_zero_request=b.armed=b.automatic=b.land_detected=true;
 b.record_valid=b.rollout_enabled=b.rollout_active=b.rollout_landed=true;
 b.armed_time=1000000;b.record_arm_time=1001000;b.record_timestamp=3000000;
 b.record_boot=b.rollout_boot=5;b.record_session=b.rollout_session=2;
 b.rollout_timestamp=b.land_timestamp=b.configuration_timestamp=3000000;
 b.landed_transition=2000000;assert(allowed(b,3000100));
 for(int n=0;n<21;n++){auto i=b;
 switch(n){case 0:i.native_zero_request=false;break;case 1:i.armed=false;break;
 case 2:i.automatic=false;break;case 3:i.land_detected=false;break;
 case 4:i.record_valid=false;break;case 5:i.rollout_enabled=false;break;
 case 6:i.rollout_active=false;break;case 7:i.rollout_landed=false;break;
 case 8:i.record_boot=0;break;case 9:i.record_session=0;break;
 case 10:i.rollout_boot++;break;case 11:i.rollout_session++;break;
 case 12:i.record_arm_time=999000;break;case 13:i.landed_transition=0;break;
 case 14:i.record_timestamp=2000000;break;case 15:i.rollout_timestamp=2000000;break;
 case 16:i.land_timestamp=1400000;break;case 17:i.configuration_timestamp=1400000;break;
 case 18:i.configuration_timestamp=4000000;break;case 19:i.landed_transition=4000000;break;
 case 20:i.armed_time=0;break;}
 assert(!allowed(i,3000100));}
 assert(!allowed(b,4600000)); // paused publisher cannot retain authority
}
