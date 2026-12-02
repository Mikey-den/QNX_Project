#ifndef AUTO_GUARD_H
#define AUTO_GUARD_H
#define AUTO_VISION_MAX_AGE_MS 500
/* Caller serializes policy and motor writes with the same control mutex. */
typedef enum { AUTO_OK, AUTO_LANE_LOST, AUTO_VISION_STALE, AUTO_COMMAND_TIMEOUT, AUTO_STOPPED } auto_reason_t;
typedef struct { int active, tripped; auto_reason_t reason; } auto_guard_t;
static inline int auto_guard_check(auto_guard_t *g,int valid,double frame_ms,double now) {
    if(!g->active)return 0;
    if(g->tripped)return 1;
    if(!valid){g->tripped=1;g->reason=AUTO_LANE_LOST;}
    else if(frame_ms<=0 || now<frame_ms || now-frame_ms>AUTO_VISION_MAX_AGE_MS){
        g->tripped=1;g->reason=AUTO_VISION_STALE;
    }
    return g->tripped;
}
static inline void auto_guard_arm(auto_guard_t *g,int valid,double frame_ms,double now) {
    g->active=1;g->tripped=0;g->reason=AUTO_OK;auto_guard_check(g,valid,frame_ms,now);
}
static inline void auto_guard_trip(auto_guard_t *g,auto_reason_t reason) {
    if(g->active){g->tripped=1;g->reason=reason;}
}
static inline void auto_guard_manual(auto_guard_t *g) {g->active=0;g->tripped=0;g->reason=AUTO_OK;}
static inline const char *auto_guard_reason(auto_reason_t r) {
    const char *names[]={"none","lane_lost","vision_stale","command_timeout","stopped"};
    return names[(unsigned)r<5?(unsigned)r:0];
}
#endif
