/* Real command handler/watchdog with in-memory hardware stubs. No device I/O. */
#define main dashboard_program_main
#include "main.c"
#undef main
#include <assert.h>
static camera_status_t fake_camera;
static motor_status_t fake_motor;
static int stops;
int motor_init(int n){(void)n;return 0;}
void motor_set(int l,int r){fake_motor.cmd.l_spd=abs(l);fake_motor.cmd.r_spd=abs(r);}
void motor_stop(void){stops++;fake_motor.cmd.l_spd=fake_motor.cmd.r_spd=0;}
void servo_set(int i,int a){(void)i;(void)a;assert(0);}
void motor_get_status(motor_status_t *s){*s=fake_motor;}
void motor_shutdown(void){}
int sensors_init(void){return 0;}
void buzzer_set(int n){(void)n;}
void sensors_get_status(sensor_status_t *s){memset(s,0,sizeof(*s));}
void sensors_shutdown(void){}
int camera_init(int e,int u){(void)e;(void)u;return 0;}
void camera_get_status(camera_status_t *s){*s=fake_camera;}
void camera_shutdown(void){}
int camera_set_vision_roi(const float q[8]){(void)q;return 0;}
int web_start(int p,const char *h,ws_text_handler_t t,ws_empty_handler_t e){(void)p;(void)h;(void)t;(void)e;return 0;}
int web_client_count(void){return 1;}
void web_broadcast_text(const char *s,int n){(void)s;(void)n;}
void web_broadcast_binary(const void *s,int n){(void)s;(void)n;}
static void command(const char *s){on_ws_text(s,(int)strlen(s));}
static void fresh(void){fake_camera.ok=fake_camera.opened=fake_camera.vision_valid=1;fake_camera.vision_frame_ms=now_ms();}
int main(void){
 command("{\"cmd\":\"auto_move\",\"l\":50,\"r\":50}");assert(!fake_motor.cmd.l_spd);
 fresh();command("{\"cmd\":\"auto_arm\"}");assert(!auto_guard.tripped);
 command("{\"cmd\":\"auto_move\",\"l\":50,\"r\":50}");assert(fake_motor.cmd.l_spd==50);
 fake_camera.vision_valid=0;control_poll();assert(!fake_motor.cmd.l_spd && auto_guard.tripped);
 fresh();command("{\"cmd\":\"auto_move\",\"l\":50,\"r\":50}");assert(!fake_motor.cmd.l_spd);
 command("{\"cmd\":\"auto_arm\"}");command("{\"cmd\":\"auto_move\",\"l\":50,\"r\":50}");
 fake_camera.vision_frame_ms=now_ms()-501;control_poll();assert(!fake_motor.cmd.l_spd && auto_guard.reason==AUTO_VISION_STALE);
 fake_camera.vision_valid=0;command("{\"cmd\":\"move\",\"l\":40,\"r\":40}");control_poll();assert(fake_motor.cmd.l_spd==40 && !auto_guard.active);
 last_move_ms=now_ms()-501;control_poll();assert(!fake_motor.cmd.l_spd && wd_tripped);
 fresh();command("{\"cmd\":\"auto_arm\"}");command("{\"cmd\":\"auto_move\",\"l\":50,\"r\":50}");
 last_move_ms=now_ms()-501;control_poll();assert(!fake_motor.cmd.l_spd && auto_guard.reason==AUTO_COMMAND_TIMEOUT);
 command("{\"cmd\":\"auto_arm\"}");command("{\"cmd\":\"stop\"}");assert(auto_guard.tripped);
 char status[4096];int n=build_status_json(status,sizeof(status));assert(n>0 && n<(int)sizeof(status));assert(strstr(status,"auto_safety"));
 assert(stops>=7);puts("PASS: real auto/manual commands, loss/stale stop, explicit rearm, heartbeat timeout, status (hardware stubbed)");return 0;
}
