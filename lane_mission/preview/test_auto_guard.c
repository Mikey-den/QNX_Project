#include "auto_guard.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
 auto_guard_t g={0};
 assert(!auto_guard_check(&g,0,0,1000)); /* Manual operation unaffected. */
 auto_guard_arm(&g,1,1000,1100);assert(g.active && !g.tripped);
 assert(auto_guard_check(&g,0,1100,1101));assert(g.tripped && g.reason==AUTO_LANE_LOST);
 assert(auto_guard_check(&g,1,1200,1200)); /* No automatic restart on reacquisition. */
 auto_guard_arm(&g,1,1200,1200);assert(!g.tripped);
 assert(!auto_guard_check(&g,1,1200,1700));
 assert(auto_guard_check(&g,1,1200,1701));assert(g.reason==AUTO_VISION_STALE);
 auto_guard_arm(&g,1,0,1800);assert(g.tripped);
 auto_guard_arm(&g,1,1901,1900);assert(g.tripped); /* Invalid future timestamp. */
 auto_guard_arm(&g,0,2000,2000);assert(g.tripped);
 auto_guard_manual(&g);assert(!auto_guard_check(&g,0,0,5000));
 auto_guard_arm(&g,1,5000,5000);auto_guard_trip(&g,AUTO_COMMAND_TIMEOUT);
 assert(auto_guard_check(&g,1,5000,5001));assert(g.reason==AUTO_COMMAND_TIMEOUT);
 puts("PASS: manual bypass, lane loss, stale vision, latch, explicit rearm, command timeout");
 return 0;
}
