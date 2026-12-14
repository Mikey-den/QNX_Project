/* tools/lane_preview_prototype/lane_preview.c (팀원 A) 의 복사본. 통합 변경은 "통합" 주석 참고. */
#include "lane_preview.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#define BANDS LANE_BANDS
#define HISTORY_MS 500.0

struct lane_preview {
    int w,h;double transform[8];int *map;unsigned char *labels;
    double last_frame_ms,last_full_ms;int stable_frames,confirmed;
    float width_a,width_b,center_fit[3],profile_center[BANDS],train_min_y,train_max_y;
    int yellow_left;   /* 통합: 1 = 노란선이 왼쪽(바깥 차로), 0 = 오른쪽(안쪽 차로) */
};
static void reset_history(lane_preview_t *p) {
    p->last_full_ms=0;p->stable_frames=0;p->confirmed=0;
}


void lane_rgb_hsv(unsigned char r,unsigned char g,unsigned char b,unsigned char hsv[3]) {
    int max=r>g?r:g;if(b>max)max=b;
    int min=r<g?r:g;if(b<min)min=b;
    int delta=max-min;float hue=0;
    if(delta) {
        if(max==r)hue=30.0f*(g-b)/delta;
        else if(max==g)hue=60+30.0f*(b-r)/delta;
        else hue=120+30.0f*(r-g)/delta;
        if(hue<0)hue+=180;
    }
    hsv[0]=(unsigned char)((int)lroundf(hue)%180);
    hsv[1]=max?(unsigned char)lroundf(255.0f*delta/max):0;
    hsv[2]=(unsigned char)max;
}

static int homography(const float q[8],double out[8]) {
    for(int i=0;i<8;i++)if(!isfinite(q[i]) || q[i]<0 || q[i]>1)return -1;
    double sign=0,area=0;
    for(int i=0;i<4;i++) {
        int j=(i+1)%4,k=(i+2)%4;
        double cross=(q[j*2]-q[i*2])*(q[k*2+1]-q[j*2+1])-(q[j*2+1]-q[i*2+1])*(q[k*2]-q[j*2]);
        if(fabs(cross)<1e-5 || (i && cross*sign<=0))return -1;
        sign=cross;area+=q[i*2]*q[j*2+1]-q[j*2]*q[i*2+1];
    }
    if(fabs(area)<.04)return -1;
    const double corners[4][2]={{0,0},{1,0},{1,1},{0,1}};
    double a[8][9]={{0}};
    for(int i=0;i<4;i++) {
        double u=corners[i][0],v=corners[i][1],x=q[i*2],y=q[i*2+1];
        double xrow[9]={u,v,1,0,0,0,-x*u,-x*v,x};
        double yrow[9]={0,0,0,u,v,1,-y*u,-y*v,y};
        memcpy(a[i*2],xrow,sizeof(xrow));memcpy(a[i*2+1],yrow,sizeof(yrow));
    }
    for(int c=0;c<8;c++) {
        int pivot=c;for(int r=c+1;r<8;r++)if(fabs(a[r][c])>fabs(a[pivot][c]))pivot=r;
        if(fabs(a[pivot][c])<1e-10)return -1;
        for(int j=c;j<9;j++){double t=a[c][j];a[c][j]=a[pivot][j];a[pivot][j]=t;}
        double div=a[c][c];for(int j=c;j<9;j++)a[c][j]/=div;
        for(int r=0;r<8;r++)if(r!=c){double f=a[r][c];for(int j=c;j<9;j++)a[r][j]-=f*a[c][j];}
    }
    for(int i=0;i<8;i++)out[i]=a[i][8];
    return 0;
}
/* The BEV reference quad maps directly to the full rectangular output. */
int lane_preview_roi_valid(const float q[8]) { double h[8];return !q?-1:homography(q,h); }
int lane_preview_source_point(const lane_preview_t *p,int x,int y,float *sx,float *sy) {
    if(!p || !sx || !sy || x<0 || y<0 || x>=p->w || y>=p->h)return -1;
    double u=(double)x/(p->w-1),v=(double)y/(p->h-1);
    double den=p->transform[6]*u+p->transform[7]*v+1;
    if(fabs(den)<1e-9)return -1;
    *sx=(float)((p->transform[0]*u+p->transform[1]*v+p->transform[2])/den*(p->w-1));
    *sy=(float)((p->transform[3]*u+p->transform[4]*v+p->transform[5])/den*(p->h-1));
    return 0;
}
int lane_preview_set_roi(lane_preview_t *p,const float q[8]) {
    double h[8];if(!p || !q || homography(q,h))return -1;
    memcpy(p->transform,h,sizeof(h));
    reset_history(p);
    for(int y=0;y<p->h;y++)for(int x=0;x<p->w;x++) {
        float sx,sy;int index=y*p->w+x;
        if(lane_preview_source_point(p,x,y,&sx,&sy)){p->map[index]=-1;continue;}
        int ix=(int)lroundf(sx),iy=(int)lroundf(sy);
        p->map[index]=(ix<0 || iy<0 || ix>=p->w || iy>=p->h)?-1:iy*p->w+ix;
    }
    return 0;
}
lane_preview_t *lane_preview_create(int w,int h) {
    if(w<32 || h<32 || w>1920 || h>1080)return NULL;
    lane_preview_t *p=calloc(1,sizeof(*p));if(!p)return NULL;
    p->w=w;p->h=h;p->yellow_left=1;p->map=malloc((size_t)w*h*sizeof(int));p->labels=malloc((size_t)w*h);
    if(!p->map || !p->labels){lane_preview_destroy(p);return NULL;}
    const float roi[8]={0,0,1,0,1,1,0,1};
    if(lane_preview_set_roi(p,roi)){lane_preview_destroy(p);return NULL;}
    return p;
}
void lane_preview_destroy(lane_preview_t *p) { if(p){free(p->map);free(p->labels);free(p);} }

/* Each color has an independent sequence of rectangular sliding windows.
 * Histograms select a marking within each window; the next window recenters
 * on that observation. Temporal predictions never permit a global reseed. */
static float window_point(const lane_preview_t *p,int y0,int y1,int color,float target,float margin) {
    int histogram[1920]={0};
    for(int y=y0;y<y1;y++)for(int x=0;x<p->w;x++)if(p->labels[y*p->w+x]==color)histogram[x]++;
    int minimum=(y1-y0)/5;if(minimum<2)minimum=2;
    float best=1e30f,chosen=NAN,weighted=0;int start=-1,sum=0;
    for(int x=0;x<=p->w;x++) {
        if(x<p->w && histogram[x]>=minimum){if(start<0){start=x;weighted=0;sum=0;}weighted+=x*histogram[x];sum+=histogram[x];}
        else if(start>=0){
            int width=x-start;float center=weighted/sum;
            if(width<=p->w*.18f && fabsf(center-target)<=margin){
                float score=fabsf(center-target)+width*.15f;
                if(score<best){best=score;chosen=center;}
            }
            start=-1;
        }
    }
    return chosen;
}
static float modeled_center(const lane_preview_t *p,float y){float z=y/p->h;return p->center_fit[0]+z*(p->center_fit[1]+z*p->center_fit[2]);}
static float modeled_width(const lane_preview_t *p,float y){return p->width_a+p->width_b*y/p->h;}
static void trace_color(const lane_preview_t *p,int color,int history,float points[BANDS]) {
    float previous=NAN,slope=0;int previous_band=-1,misses=0;
    for(int b=0;b<BANDS;b++) {
        int y0=p->h*(BANDS-b-1)/BANDS,y1=p->h*(BANDS-b)/BANDS;float y=(y0+y1-1)*.5f;
        /* 통합: 첫 탐색 위치만 차로 배치에 따름. 나머지(폭·추정)는 부호 있는 폭이라 좌우 대칭으로 동작 */
        int left=(color==1)==(p->yellow_left!=0);
        float target=left?p->w*.25f:p->w*.75f,margin=(float)p->w;
        if(history){target=p->profile_center[b]+(color==1?-.5f:.5f)*modeled_width(p,y);margin=p->w*.13f;}
        else if(isfinite(previous)) {target=previous+slope*(b-previous_band);margin=p->w*.16f;}
        if(!history && misses>=5 && previous_band>=0){points[b]=NAN;continue;}
        float x=window_point(p,y0,y1,color,target,margin);points[b]=x;
        if(isfinite(x)) {
            if(isfinite(previous)){float delta=(x-previous)/(b-previous_band);slope=fmaxf(-p->w*.07f,fminf(p->w*.07f,delta));}
            previous=x;previous_band=b;misses=0;
        }else misses++;
    }
}
static int fit_profile(const float values[BANDS],const float ys[BANDS],int h,int degree,float out[3]) {
    double a[3][4]={{0}};int count=0,n=degree+1;
    for(int b=0;b<BANDS;b++)if(isfinite(values[b])) {
        double z=ys[b]/h,t[5]={1,z,z*z,z*z*z,z*z*z*z};count++;
        for(int i=0;i<n;i++){for(int j=0;j<n;j++)a[i][j]+=t[i+j];a[i][n]+=values[b]*t[i];}
    }
    if(count<n)return -1;
    for(int i=0;i<n;i++) {
        int pivot=i;for(int j=i+1;j<n;j++)if(fabs(a[j][i])>fabs(a[pivot][i]))pivot=j;
        if(fabs(a[pivot][i])<1e-8)return -1;
        for(int j=i;j<=n;j++){double t=a[i][j];a[i][j]=a[pivot][j];a[pivot][j]=t;}
        double divisor=a[i][i];for(int j=i;j<=n;j++)a[i][j]/=divisor;
        for(int k=0;k<n;k++)if(k!=i){double f=a[k][i];for(int j=i;j<=n;j++)a[k][j]-=f*a[i][j];}
    }
    out[0]=out[1]=out[2]=0;for(int i=0;i<n;i++)out[i]=(float)a[i][n];return 0;
}
static int supported(const float values[BANDS],const float ys[BANDS],int h,int *count) {
    float low=1e20f,high=-1e20f;*count=0;
    for(int b=0;b<BANDS;b++)if(isfinite(values[b])){(*count)++;if(ys[b]<low)low=ys[b];if(ys[b]>high)high=ys[b];}
    return *count>=6 && high-low>=h*.22f;
}
static void dot(uint8_t *out,int w,int h,int x,int y,int radius,int color) {
    for(int yy=y-radius;yy<=y+radius;yy++)for(int xx=x-radius;xx<=x+radius;xx++) {
        if(xx<0 || yy<0 || xx>=w || yy>=h)continue;
        uint8_t *d=out+3*(yy*w+xx);
        d[0]=color==1 || color==2 || color==4?255:0;d[1]=color==4?170:255;d[2]=color==2?255:0;
    }
}
static void line(uint8_t *out,int w,int h,float x0,int y0,float x1,int y1,int color) {
    int n=abs(y1-y0)+(int)fabsf(x1-x0)+1;
    for(int i=0;i<=n;i++) {float t=(float)i/n;dot(out,w,h,(int)lroundf(x0+(x1-x0)*t),(int)lroundf(y0+(y1-y0)*t),color>=3?2:1,color);}
}
/* 통합: 차로 배치 설정. 바뀌면 추적 기록(폭·경로)을 버리고 새로 학습 */
void lane_preview_set_layout(lane_preview_t *p,int yellow_left) {
    if(!p)return;
    yellow_left=yellow_left?1:0;
    if(p->yellow_left!=yellow_left){p->yellow_left=yellow_left;reset_history(p);}
}
/* 통합: 띠별 좌표를 결과로 내보냄 */
static void export_bands(lane_result_t *r,const float *ys,const float *yellow,const float *white,const float *center) {
    for(int b=0;b<BANDS;b++){r->band_y[b]=ys[b];r->yellow_x[b]=yellow[b];r->white_x[b]=white[b];r->center_x[b]=center?center[b]:NAN;}
    r->bands_ok=1;
}
int lane_preview_process_at(lane_preview_t *p,const uint8_t *rgb,int w,int h,int rotate180,
                         uint8_t *mask,uint8_t *overlay,lane_result_t *r,double timestamp_ms) {
    if(!rgb || !mask || !overlay || !r || w<32 || h<32 || w>1920 || h>1080)return -1;
    memset(r,0,sizeof(*r));
    if(!p || w!=p->w || h!=p->h) {
        memset(mask,0,(size_t)w*h*3);memset(overlay,0,(size_t)w*h*3);return -1;
    }
    unsigned white_pixels=0;
    for(int i=0;i<w*h;i++) {
        int at=p->map[i];uint8_t hsv[3];uint8_t *o=overlay+3*i,*m=mask+3*i;
        if(at<0){memset(o,0,3);memset(m,0,3);p->labels[i]=0;continue;}
        if(rotate180)at=w*h-1-at;
        memcpy(o,rgb+3*at,3);lane_rgb_hsv(o[0],o[1],o[2],hsv);
        int yellow=hsv[0]>=18 && hsv[0]<=35 && hsv[1]>=90 && hsv[2]>=90;
        /* Keep the usable white paint under red room lighting (S around 77).
         * Leave saturated floor/paint outside this range; yellow wins above. */
        int white=!yellow && hsv[1]<=100 && hsv[2]>=180;
        if(white)white_pixels++;
        p->labels[i]=yellow?1:white?2:0;
        m[0]=yellow||white?255:0;m[1]=yellow||white?255:0;m[2]=white?255:0;
    }
    /* 통합(12-07 실트랙): 흰색 오검출 제거.
     *   - 반짝이는 바닥에 비친 조명: 넓고 흐릿하게 밝은 영역 -> 좌우 WS px 바깥도 밝음
     *   - 노란선 위 반사광(채도 낮음): 바로 옆에 노란색이 있음
     *   - 횡단보도 블록: 폭이 넓어 좌우 바깥도 흰색
     * 차선 페인트는 "좁은 선"이라 좌우 WS px 바깥이 충분히 어둡다 -> 그런 흰 점만 남긴다. */
    {
        int ws=w*3/80,wy=w*3/128;              /* 640 기준 24px, 15px */
        unsigned removed=0;
        for(int y=0;y<h;y++) {
            const uint8_t *row=overlay+(size_t)3*y*w;const unsigned char *lab=p->labels+(size_t)y*w;
            for(int x=0;x<w;x++) {
                if(lab[x]!=2)continue;
                const uint8_t *c=row+3*x;int v=c[0]>c[1]?c[0]:c[1];if(c[2]>v)v=c[2];
                int ok=1;
                for(int s=-1;s<=1 && ok;s+=2) {
                    int xx=x+s*ws;if(xx<0 || xx>=w)continue;        /* 화면 밖은 검사 생략 */
                    const uint8_t *d=row+3*xx;int sv=d[0]>d[1]?d[0]:d[1];if(d[2]>sv)sv=d[2];
                    if(sv>v-50)ok=0;
                }
                for(int xx=x-wy;xx<=x+wy && ok;xx+=3)if(xx>=0 && xx<w && lab[xx]==1)ok=0;
                if(!ok){p->labels[y*w+x]=0;removed++;uint8_t *m=mask+3*(y*w+x);m[0]=m[1]=m[2]=0;if(white_pixels)white_pixels--;}
            }
        }
        (void)removed;
    }
    if(!isfinite(timestamp_ms) || timestamp_ms<=0 || (p->last_frame_ms>0 && timestamp_ms<=p->last_frame_ms)) {
        reset_history(p);return 0;
    }
    if(p->last_frame_ms>0 && timestamp_ms-p->last_frame_ms>HISTORY_MS)reset_history(p);
    p->last_frame_ms=timestamp_ms;
    if(white_pixels>(unsigned)(w*h*.55f)){reset_history(p);p->last_frame_ms=timestamp_ms;return 0;}
    int history=p->last_full_ms>0 && timestamp_ms-p->last_full_ms<=HISTORY_MS;
    if(!history){p->stable_frames=0;p->confirmed=0;}
    float yellow[BANDS],white[BANDS],center[BANDS],width[BANDS],ys[BANDS];
    trace_color(p,1,history,yellow);trace_color(p,2,history,white);
    float previous_width=0,previous_center=0;int previous_band=-1;
    for(int b=0;b<BANDS;b++) {
        ys[b]=(p->h*(BANDS-b-1)/BANDS+p->h*(BANDS-b)/BANDS-1)*.5f;
        center[b]=width[b]=NAN;
        if(isfinite(yellow[b]))r->yellow_points++;
        if(isfinite(white[b]))r->white_points++;
        if(!isfinite(yellow[b]) || !isfinite(white[b]))continue;
        float dw=white[b]-yellow[b],cx=(white[b]+yellow[b])*.5f;
        if(fabsf(dw)<w*.15f || fabsf(dw)>w*.96f)continue;
        if(history){float expected=modeled_width(p,ys[b]);if(dw*expected<=0 || fabsf(dw-expected)>fabsf(expected)*.3f)continue;}
        if(previous_band>=0){
            if(dw*previous_width<=0 || fabsf(dw)<fabsf(previous_width)*.55f || fabsf(dw)>fabsf(previous_width)*1.55f)continue;
            if(fabsf(cx-previous_center)>w*.16f*(b-previous_band))continue;
        }
        center[b]=cx;width[b]=dw;previous_width=dw;previous_center=cx;previous_band=b;
    }
    int paired=0,full=supported(center,ys,h,&paired);r->observed_pairs=paired;
    if(full) {
        float wf[3],cf[3];
        if(fit_profile(width,ys,h,1,wf) || fit_profile(center,ys,h,2,cf))full=0;
        else {
            int continuing=history && timestamp_ms-p->last_full_ms<=250;
            p->stable_frames=continuing?p->stable_frames+1:1;
            float alpha=continuing?.3f:1;
            p->width_a=p->width_a*(1-alpha)+wf[0]*alpha;p->width_b=p->width_b*(1-alpha)+wf[1]*alpha;
            memcpy(p->center_fit,cf,sizeof(cf));p->train_min_y=h;p->train_max_y=0;
            for(int b=0;b<BANDS;b++){
                p->profile_center[b]=isfinite(center[b])?center[b]:modeled_center(p,ys[b]);
                if(isfinite(center[b])){if(ys[b]<p->train_min_y)p->train_min_y=ys[b];if(ys[b]>p->train_max_y)p->train_max_y=ys[b];}
            }
            if(p->stable_frames>=3)p->confirmed=1;
            p->last_full_ms=timestamp_ms;r->valid=p->confirmed;r->points=paired;
            r->confidence=fminf(1,(float)paired/18);
        }
    }
    if(!full && !p->confirmed)p->stable_frames=0;
    if(!full && history && p->confirmed) {
        int contradictions=0;
        for(int b=0;b<BANDS;b++) {
            int have_y=isfinite(yellow[b]),have_w=isfinite(white[b]);
            if(have_y==have_w)continue;
            if(ys[b]<p->train_min_y-h*.08f || ys[b]>p->train_max_y+h*.08f)continue;
            int y0=h*(BANDS-b-1)/BANDS,y1=h*(BANDS-b)/BANDS;
            float expected=p->profile_center[b]+(have_y?.5f:-.5f)*modeled_width(p,ys[b]);
            float unexpected=window_point(p,y0,y1,have_y?2:1,expected,(float)w);
            /* A visible competing boundary is ambiguity, not occlusion.
             * Conservatively reject both inward and outward jumps. */
            if(isfinite(unexpected) && fabsf(unexpected-expected)>w*.13f)contradictions++;
        }
        if(contradictions>=3){reset_history(p);r->points=paired;export_bands(r,ys,yellow,white,NULL);return 0;}
        for(int b=0;b<BANDS;b++) {
            if(isfinite(center[b]))continue;
            if(ys[b]<p->train_min_y-h*.08f || ys[b]>p->train_max_y+h*.08f)continue;
            int have_y=isfinite(yellow[b]),have_w=isfinite(white[b]);
            if(have_y==have_w)continue; /* Both absent or contradictory: no inference. */
            float dw=modeled_width(p,ys[b]);if(fabsf(dw)<w*.15f || fabsf(dw)>w*.96f)continue;
            float cx=have_y?yellow[b]+dw*.5f:white[b]-dw*.5f;
            if(cx<w*.03f || cx>w*.97f || fabsf(cx-p->profile_center[b])>w*.13f)continue;
            center[b]=cx;
        }
        int count=0;
        if(supported(center,ys,h,&count)){
            r->valid=1;r->estimated=1;r->points=count;r->history_age_ms=(float)(timestamp_ms-p->last_full_ms);
            r->confidence=fminf(.55f,count/36.0f)*(1-.7f*r->history_age_ms/(float)HISTORY_MS);
            for(int b=0;b<BANDS;b++)if(isfinite(center[b]))p->profile_center[b]=center[b];
        }
    }
    export_bands(r,ys,yellow,white,r->valid?center:NULL);
    if(!r->valid){r->points=paired;return 0;}
    int previous=-1;
    for(int b=0;b<BANDS;b++)if(isfinite(center[b])) {
        if(previous<0)r->offset_normalized=(center[b]-w*.5f)/(w*.5f);
        if(previous>=0 && b-previous<=3){
            if(isfinite(yellow[previous]) && isfinite(yellow[b]))line(overlay,w,h,yellow[previous],(int)ys[previous],yellow[b],(int)ys[b],1);
            if(isfinite(white[previous]) && isfinite(white[b]))line(overlay,w,h,white[previous],(int)ys[previous],white[b],(int)ys[b],2);
            line(overlay,w,h,center[previous],(int)ys[previous],center[b],(int)ys[b],r->estimated?4:3);
        }
        previous=b;
    }
    return 0;
}
int lane_preview_process(lane_preview_t *p,const uint8_t *rgb,int w,int h,int rotate180,uint8_t *mask,uint8_t *overlay,lane_result_t *r) {
    struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);
    return lane_preview_process_at(p,rgb,w,h,rotate180,mask,overlay,r,t.tv_sec*1000.0+t.tv_nsec/1e6);
}
