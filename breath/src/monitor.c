/* REFLEX Breath target monitor: respiratory interlock for a SIMULATED PCA pump.
 * Built from the REFLEX 2 monitor (phase2/src/monitor.c) with the same QNX structure:
 * a P30 client loop at 100 Hz, a P14 estimator behind a private channel (MsgSend with a
 * 50 ms TimerTimeout), a P20 competitor for the 6 ms burst, the fixed/inherit channel flag,
 * CPU pinning and ClockCycles timing. Board A sits on the lower sternum (0x68), board B on
 * the upper abdomen (0x69). The pump exists only on screen; nothing here drives equipment
 * or medication. Every threshold is a bench choice, not clinical.
 *
 * stdin: "<id> <command>". One JSON snapshot answers each request after the next sample.
 * An alarm is also pushed at once, unrequested, as an {"alert":...} line by the bedside
 * notifier, which drives the alarm LED and reads the acknowledge button on GPIO.
 * Modes: synth (generated breathing with injections), imu (both boards), probe (identity
 * only), capture (step 1 raw stream).
 */
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#ifdef __QNXNTO__
#include <devctl.h>
#include <fcntl.h>
#include <hw/i2c.h>
#include <pthread.h>
#include <sched.h>
#include <semaphore.h>
#include <signal.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#endif

#define PI_ 3.141592653589793
#define D2R (PI_/180.0)
/* ---- Timing (unchanged from Phase 2) ---- */
#define PERIOD_US 10000          /* 100 Hz loop: bench choice, not clinical */
#define IPC_LIMIT 3000           /* DEADLINE: estimator request over 3 ms: bench choice, not clinical */
#define FRAME_LIMIT 15000        /* STALE: frame over 15 ms: bench choice, not clinical */
#define GAP_LIMIT 35000          /* STALE: start-to-start gap over 35 ms: bench choice, not clinical */
#define LEASE_US 250000          /* LINK: no host request for 250 ms while delivering: bench choice, not clinical */
#define FS 100.0                 /* nominal sample rate, Hz */
/* ---- Sensor validity ---- */
#define TILT_MIN_COS 0.34        /* reject a board moved over about 70° from its setup position (or flipped): bench choice, not clinical */
#define G_MIN 0.5                /* implausible acceleration magnitude, g: bench choice, not clinical */
#define G_MAX 1.5                /* implausible acceleration magnitude, g: bench choice, not clinical */
#define DRDY_STALE_MAX 5         /* frames without a new sample before a board counts as frozen: bench choice, not clinical */
/* ---- Signal chain ---- */
#define FUSION_TAU_S 1.0         /* complementary filter time constant, s: bench choice, not clinical */
#define BAND_LO_HZ 0.05          /* breathing band low edge, Hz: bench choice, not clinical */
#define BAND_HI_HZ 1.0           /* breathing band high edge, Hz: bench choice, not clinical */
#define WAVE_DECIM 4             /* 100 Hz -> 25 Hz for waveforms and rolling windows */
#define RING_N 1500              /* 60 s of 25 Hz history */
#define HYSTERESIS 0.30          /* breath turning points, fraction of calibration amplitude: bench choice, not clinical */
/* ---- Setup ---- */
/* No setup step: monitoring starts at once and the breathing pattern is learned from the first breaths. */
#define LEARN_MIN_S 10.0         /* the pattern is first tried after this much breathing without motion, s: bench choice, not clinical */
#define LEARN_MAX_S 30.0         /* longest window the pattern is learned from (the latest breathing), s: bench choice, not clinical */
#define LEARN_TYPICAL_S 15.0     /* progress display only: 3 breaths at 12/min, s */
#define LEARN_SETTLE_S 2.0       /* band-pass settling after a filter reset; breaths are not counted before, s */
#define LEARN_MIN_SWING_DEG 0.3  /* before learning, breaths smaller than this (peak to peak) are not counted, degrees: bench choice, not clinical */
#define ENV_RISE_S 2.0           /* before learning: breathing-size envelope rise time, s: bench choice, not clinical */
#define ENV_FALL_S 20.0          /* before learning: envelope fall time, slow so apnea is not scaled away, s: bench choice, not clinical */
#define GYRO_BIAS_TAU_S 10.0     /* gyro offset: running average while not moving, s: bench choice, not clinical */
#define CAL_MIN_BREATHS 3        /* clean breaths needed on each board: calibration ends as soon as both have them: bench choice, not clinical */
#define CAL_RATE_MIN 6.0         /* calibration rate range, breaths/min: bench choice, not clinical */
#define CAL_RATE_MAX 30.0        /* calibration rate range, breaths/min: bench choice, not clinical */
#define CAL_CORR_MIN 0.3         /* chest-abdomen correlation needed after polarity fix: bench choice, not clinical */
#define CAL_MIN_SWING_DEG 0.05   /* smallest usable breathing swing, degrees: bench choice, not clinical */
/* ---- Quality ---- */
#define QUALITY_TAU_S 10.0       /* averaging time for band and out-of-band power, s: bench choice, not clinical */
#define QUALITY_GOOD 10.0        /* band / out-of-band power for Good: bench choice, not clinical */
#define QUALITY_FAIR 3.0         /* band / out-of-band power for Fair: bench choice, not clinical */
#define MOTION_FLOOR_DPS 30.0    /* motion threshold floor, °/s: bench choice, not clinical */
#define MOTION_P95_FACTOR 3.0    /* motion threshold = this x calibration 95th-percentile gyro: bench choice, not clinical */
#define LOOSE_SWING_DEG 15.0     /* per-breath swing that means a loose sensor, degrees: bench choice, not clinical */
/* ---- Interlock checks ---- */
#define APNEA_S 10.0             /* APNEA: no completed breath for this long, s: bench choice, not clinical */
#define OBSTR_WINDOW_S 8.0       /* OBSTRUCTION: rolling correlation window, s: bench choice, not clinical */
#define OBSTR_CORR (-0.3)        /* OBSTRUCTION: correlation below this: bench choice, not clinical */
#define OBSTR_AMP 0.40           /* OBSTRUCTION: both rms above this fraction of calibration: bench choice, not clinical */
#define OBSTR_SUSTAIN_S 6.0      /* OBSTRUCTION: condition held this long, s: bench choice, not clinical */
#define BRADY_BPM 8.0            /* BRADYPNEA: fewer breaths per minute than this over the window: bench choice, not clinical */
#define BRADY_WINDOW_S 30.0      /* BRADYPNEA: window, s: bench choice, not clinical */
#define PHASE_BREATHS 3          /* phase angle from the last 3 breaths: bench choice, not clinical */
#define FLAT_S 10.0              /* notify mode: no breath, no movement and valid readings this long is a flat signal (minor notification), s: bench choice, not clinical */
#define SHALLOW_FRAC 0.5         /* SHALLOW advisory: breaths under this fraction of the calibrated swing (AASM hypopnea uses a 30% drop in airflow; tilt is a weaker proxy): bench choice, not clinical */
#define SHALLOW_S 10.0           /* SHALLOW advisory: shallow breathing held this long, s (AASM: 10 s): bench choice, not clinical */
/* ---- Bedside alarm LED and acknowledge button ---- */
#define BUTTON_PRESS_MS 50       /* a press counts once the button reads pressed this long (debounce): bench choice, not clinical */
#define BUTTON_STUCK_S 10        /* a button read pressed this long without release is reported stuck (wiring check), s: bench choice, not clinical */
#define NOTIFY_TICK_MS 50        /* LED pattern and button sampling period, ms: bench choice, not clinical */
#define NOTIFY_PRIO 10           /* notifier's resting priority, below the estimator (P14) */
#define NOTIFY_PULSE_PRIO 29     /* an alert pulse runs the notifier just below the P30 loop, on another CPU */
#define LED_HIGH_MS 500          /* high priority: LED flash period (2 Hz): bench choice, not clinical */
#define LED_MEDIUM_MS 1600       /* medium priority: LED flash period (0.6 Hz): bench choice, not clinical */
#define LED_BEAT_MS 2000         /* monitoring: one short blink per period: bench choice, not clinical */
#define SIM_DOSE_PER_H 2.0       /* simulated pump: simulated units per hour while delivering (no medication) */

typedef struct {double x,y,z,gx,gy,gz;} Imu;
/* Estimator request: raw samples, gyro bias and frame time. */
typedef struct {Imu a,b; int ok[2]; double bias[2][3],ref[2][3]; double dt; int reset,delay;} Pair;
/* Estimator reply per board: fused tilt and its 0.05-1 Hz band (breath detection), plus the
 * accelerometer-only angle split into band and above-band parts (quality index). */
typedef struct {double pitch[2],roll[2],bp[2][2],qb[2][2],qh[2][2],gyro[2],incl[2]; int ok[2],why[2],good,priority;} Pose;
static int fixed, live, cpu;
static const char *mode="HOST_SYNTH";
static char imu[40]="synthetic";
static inline const char *chip_name(int id){return id==0x68?"MPU-6050":id==0x70?"MPU-6500":NULL;}
static const char *WHY[]={"ok","read failed","moved over 70° from setup position","implausible acceleration","sensor frozen"};

static int64_t now_us(void) {
#ifdef __QNXNTO__
    uint64_t hz=SYSPAGE_ENTRY(qtime)->cycles_per_sec, t=ClockCycles();
    return (int64_t)((t/hz)*1000000+(t%hz)*1000000/hz);
#else
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC,&t);
    return (int64_t)t.tv_sec*1000000+t.tv_nsec/1000;
#endif
}
static void rest(int64_t us) {
    if(us<=0)return;
    struct timespec d={us/1000000,(us%1000000)*1000};
    while(nanosleep(&d,&d)<0 && errno==EINTR){}
}

/* ---- 2nd-order Butterworth sections (RBJ cookbook, Q = 1/sqrt 2) ---- */
typedef struct {double b0,b1,b2,a1,a2;} Coef;
typedef struct {double x1,x2,y1,y2;} Mem;
static Coef design(int high,double f0){
    double w=2*PI_*f0/FS,c=cos(w),al=sin(w)/sqrt(2.0),a0=1+al;
    Coef k;
    if(high){k.b0=(1+c)/2/a0;k.b1=-(1+c)/a0;}else{k.b0=(1-c)/2/a0;k.b1=(1-c)/a0;}
    k.b2=k.b0;k.a1=-2*c/a0;k.a2=(1-al)/a0;
    return k;
}
static double biquad(const Coef *k,Mem *m,double x){
    double y=k->b0*x+k->b1*m->x1+k->b2*m->x2-k->a1*m->y1-k->a2*m->y2;
    m->x2=m->x1;m->x1=x;m->y2=m->y1;m->y1=y;
    return y;
}
static Coef HP,LP;
static void init_filters(void){HP=design(1,BAND_LO_HZ);LP=design(0,BAND_HI_HZ);}
/* One channel: band-pass 0.05-1 Hz, and the residual above 1 Hz for the quality index.
 * The first value is subtracted so the high-pass does not ring on the resting tilt. */
typedef struct {Mem hp,lp,lp2; double off; int primed;} Chan;
static void channel(Chan *c,double x,double *band,double *above){
    if(!c->primed){c->off=x;c->primed=1;}
    x-=c->off;
    *band=biquad(&LP,&c->lp,biquad(&HP,&c->hp,x));
    *above=x-biquad(&LP,&c->lp2,x);
}

/* ---- Estimator (runs in the P14 thread on QNX) ---- */
static struct {int init[2],frame[2],fixed[2]; double p[2],r[2],bp[2][2],qb[2][2],qh[2][2],g0[2][3],u[2][3],v[2][3];
               Chan ch[2][2],acc[2][2];} est;
static double dot3(const double *a,const double *b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
/* Mount frame, so a board works in any orientation (flat, upright, on its side): g0 is the
 * gravity direction at setup, u the board's x axis (y if x is nearly vertical) made
 * perpendicular to g0, and v = g0 x u. Tilt 1 turns about v, tilt 2 about u. On a flat,
 * chip-up board they are pitch and roll. Computed once per setup, not per sample. */
static void mount_frame(int k,const double *g,int fixed){
    double *g0=est.g0[k],*u=est.u[k],*v=est.v[k],n=sqrt(dot3(g,g)),e[3]={1,0,0};
    for(int j=0;j<3;j++)g0[j]=g[j]/n;
    if(fabs(g0[0])>0.9){e[0]=0;e[1]=1;}
    double d=dot3(e,g0);
    for(int j=0;j<3;j++)u[j]=e[j]-d*g0[j];
    n=sqrt(dot3(u,u));
    for(int j=0;j<3;j++)u[j]/=n;
    v[0]=g0[1]*u[2]-g0[2]*u[1];v[1]=g0[2]*u[0]-g0[0]*u[2];v[2]=g0[0]*u[1]-g0[1]*u[0];
    est.frame[k]=1;est.fixed[k]=fixed;
}
/* Accelerometer-only tilts in the mount frame, degrees. */
static void accel_angles(int k,Imu v,double *a1,double *a2){
    double f[3]={v.x,v.y,v.z},c=dot3(f,est.g0[k]);
    *a1=atan2(-dot3(f,est.u[k]),c)/D2R;*a2=atan2(dot3(f,est.v[k]),c)/D2R;
}
/* Complementary filter in the mount frame: the bias-free gyro rate about v (tilt 1) and about
 * u (tilt 2) is integrated and blended with the accelerometer tilt, time constant FUSION_TAU_S,
 * dt from ClockCycles. */
static void fuse(int k,Imu v,const double *bias,double dt,double *ap,double *ar){
    double pa,ra;accel_angles(k,v,&pa,&ra);
    if(!est.init[k]){est.p[k]=pa;est.r[k]=ra;est.init[k]=1;}
    else{
        double w[3]={v.gx-bias[0],v.gy-bias[1],v.gz-bias[2]},al=FUSION_TAU_S/(FUSION_TAU_S+dt);
        est.p[k]=al*(est.p[k]+dot3(w,est.v[k])*dt)+(1-al)*pa;
        est.r[k]=al*(est.r[k]+dot3(w,est.u[k])*dt)+(1-al)*ra;
    }
    *ap=est.p[k];*ar=est.r[k];
}
/* 0 ok, 1 read failed, 2 moved over 70° from the setup position, 3 implausible magnitude. */
static int check(int k,Imu v,int ok){
    double f[3]={v.x,v.y,v.z},g=sqrt(dot3(f,f));
    if(!ok)return 1;
    if(!isfinite(g)||g<G_MIN||g>G_MAX)return 3;
    if(est.fixed[k]&&dot3(f,est.g0[k])/g<TILT_MIN_COS)return 2;
    return 0;
}
static Pose calculate(Pair in){
    Pose o; memset(&o,0,sizeof o);
    if(in.delay)rest(6000);
    if(in.reset)memset(&est,0,sizeof est);
    double dt=in.dt>0&&in.dt<0.1?in.dt:PERIOD_US/1e6;
    for(int k=0;k<2;k++){
        Imu v=k?in.b:in.a;
        double f[3]={v.x,v.y,v.z},g=sqrt(dot3(f,f));
        if(!est.frame[k]){
            if(dot3(in.ref[k],in.ref[k])>0.25)mount_frame(k,in.ref[k],1);      /* setup position */
            else if(in.ok[k]>0&&g>=G_MIN&&g<=G_MAX)mount_frame(k,f,0);        /* provisional until setup */
        }
        o.why[k]=check(k,v,in.ok[k]);
        if(in.ok[k]<0)o.why[k]=4;
        if(!o.why[k]&&!est.frame[k])o.why[k]=3;
        o.ok[k]=!o.why[k];
        o.incl[k]=g>0&&isfinite(g)?acos(fmax(-1,fmin(1,v.z/g)))/D2R:0;
        o.gyro[k]=sqrt(pow(v.gx-in.bias[k][0],2)+pow(v.gy-in.bias[k][1],2)+pow(v.gz-in.bias[k][2],2));
        if(o.ok[k]){
            double p,r,unused,pa,ra;
            fuse(k,v,in.bias[k],dt,&p,&r);
            channel(&est.ch[k][0],p,&est.bp[k][0],&unused);
            channel(&est.ch[k][1],r,&est.bp[k][1],&unused);
            accel_angles(k,v,&pa,&ra);
            channel(&est.acc[k][0],pa,&est.qb[k][0],&est.qh[k][0]);
            channel(&est.acc[k][1],ra,&est.qb[k][1],&est.qh[k][1]);
        }
        o.pitch[k]=est.p[k];o.roll[k]=est.r[k];
        memcpy(o.bp[k],est.bp[k],sizeof o.bp[k]);memcpy(o.qb[k],est.qb[k],sizeof o.qb[k]);memcpy(o.qh[k],est.qh[k],sizeof o.qh[k]);
    }
    o.good=o.ok[0]&&o.ok[1];
    return o;
}

#ifdef __QNXNTO__
static int bus=-1, chid, coid;
static sem_t ready, work;
static void die(const char *s){perror(s);exit(3);}
#define DO(x) do{if((x)==-1)die(#x);}while(0)
#define PT(x) do{int e_=(x);if(e_){errno=e_;die(#x);}}while(0)
static void fifo(int prio) {
    struct sched_param p={0};
    p.sched_priority=prio;
    DO(ThreadCtl(_NTO_TCTL_RUNMASK,(void *)(uintptr_t)(1u<<cpu)));
    PT(pthread_setschedparam(pthread_self(),SCHED_FIFO,&p));
}
static void *service(void *arg) {
    (void)arg; fifo(14); DO(sem_post(&ready));
    for(;;){
        union {Pair in; struct _pulse pulse;} req;
        rcvid_t id=MsgReceive(chid,&req,sizeof req,NULL);
        if(id==-1)die("MsgReceive");
        if(!id)continue;
        struct sched_param p={0}; int policy;
        PT(pthread_getschedparam(pthread_self(),&policy,&p));
        Pose reply=calculate(req.in);
        reply.priority=p.sched_curpriority;
        DO(MsgReply(id,0,&reply,sizeof reply));
    }
    return NULL;
}
static void *competitor(void *arg) {
    (void)arg; fifo(20); DO(sem_post(&ready));
    for(;;){
        DO(sem_wait(&work));
        int64_t until=now_us()+6000;
        while(now_us()<until){}
    }
    return NULL;
}
static void prepare(void) {
    pthread_t srv,bg;
    fifo(8);
    DO(sem_init(&ready,0,0)); DO(sem_init(&work,0,0));
    DO(chid=ChannelCreate(_NTO_CHF_PRIVATE | (fixed?_NTO_CHF_FIXED_PRIORITY:0)));
    DO(coid=ConnectAttach(0,0,chid,_NTO_SIDE_CHANNEL,0));
    PT(pthread_create(&srv,NULL,service,NULL));
    PT(pthread_create(&bg,NULL,competitor,NULL));
    DO(sem_wait(&ready)); DO(sem_wait(&ready));
    fifo(30);
}
static Pose request(Pair p,int burst){
    Pose out={0};
    uint64_t timeout=50000000;
    if(burst)DO(sem_post(&work));
    DO(TimerTimeout(CLOCK_MONOTONIC,_NTO_TIMEOUT_SEND|_NTO_TIMEOUT_REPLY,NULL,&timeout,NULL));
    DO(MsgSend(coid,&p,sizeof p,&out,sizeof out));
    return out;
}
static int read_regs(int addr,uint8_t reg,uint8_t *out,unsigned n) {
    struct {i2c_sendrecv_t h; uint8_t data[16];} q={0};
    if(!n||n>sizeof q.data)return 0;
    q.h.slave.addr=addr; q.h.slave.fmt=I2C_ADDRFMT_7BIT;
    q.h.send_len=1; q.h.recv_len=n; q.h.stop=1; q.data[0]=reg;
    int err=devctl(bus,DCMD_I2C_SENDRECV,&q,sizeof q.h+n,NULL);
    if(err){errno=err;return 0;}
    memcpy(out,q.data,n);return 1;
}
static void write_reg(int addr,uint8_t reg,uint8_t val){
    struct {i2c_send_t h; uint8_t data[2];} q={0};
    q.h.slave.addr=addr; q.h.slave.fmt=I2C_ADDRFMT_7BIT;
    q.h.len=2;q.h.stop=1;q.data[0]=reg;q.data[1]=val;
    int e=devctl(bus,DCMD_I2C_SEND,&q,sizeof q.h+2,NULL);
    if(e){errno=e;die("MPU register write");}
}
/* Respiration setup per board: accel ±2 g, gyro ±250 °/s, 100 Hz output, about 20 Hz low-pass.
 * Both chips: CONFIG 0x1A DLPF_CFG=4 (gyro 20 Hz; on the MPU-6050 also accel 21 Hz) and
 * SMPLRT_DIV 0x19 = 9 (1 kHz / 10). The MPU-6500 filters its accelerometer separately
 * through ACCEL_CONFIG2 0x1D: A_DLPF_CFG=4, about 21 Hz. */
static void configure(int a,int id){
    write_reg(a,0x6b,1);rest(50000);
    write_reg(a,0x6c,0);write_reg(a,0x1a,4);write_reg(a,0x19,9);
    write_reg(a,0x1b,0);write_reg(a,0x1c,0);
    if(id==0x70)write_reg(a,0x1d,4);
    write_reg(a,0x37,0);write_reg(a,0x38,1);
}
static void start_bus(const char *path,int probe){
    DO(bus=open(path,O_RDWR));
    int ok=1,ids[2]={-1,-1};
    for(int a=104;a<=105;a++){
        uint8_t id=0;
        int rc=read_regs(a,0x75,&id,1);
        const char *name=rc?chip_name(id):NULL;
        fprintf(stderr,"%s 0x%02x WHO_AM_I=0x%02x %s%s\n",a==104?"A":"B",a,id,
                rc?(name?"OK ":"unexpected identity"):strerror(errno),name?name:"");
        if(name)ids[a-104]=id;else ok=0;
    }
    if(!ok)exit(4);
    snprintf(imu,sizeof imu,"%s/%s",chip_name(ids[0]),chip_name(ids[1]));
    if(probe)exit(0);
    for(int a=104;a<=105;a++)configure(a,ids[a-104]);
    rest(100000);
}
static int word(const uint8_t *p){int v=(p[0]<<8)|p[1];return v>=32768?v-65536:v;}
/* 1: new sample, 2: no new sample since the last read (registers still hold the latest), 0: read failed. */
static int sample(int addr,Imu *v){
    uint8_t b[15];
    if(!read_regs(addr,0x3a,b,sizeof b))return 0;
    *v=(Imu){word(b+1)/16384.,word(b+3)/16384.,word(b+5)/16384.,
             word(b+9)/131.,word(b+11)/131.,word(b+13)/131.};
    return b[0]&1?1:2;
}
#else
static void prepare(void){}
static Pose request(Pair p,int burst){(void)burst;return calculate(p);}
#endif

/* ---- Synthetic breathing (synth mode, laptop rehearsal and host tests) ---- */
#define SYN_RATE_BPM 12.0        /* synthetic normal breathing: bench choice, not clinical */
#define SYN_SLOW_BPM 7.0         /* synthetic slow breathing: bench choice, not clinical */
#define SYN_SHALLOW 0.4          /* synthetic shallow breathing: fraction of normal size: bench choice, not clinical */
typedef struct {
    double phase,lag,rate,slow_rate,amp[2],noise,lag_normal,prev[2][2]; int apnea,obstruct,slow,still,shallow,upright,have_prev;
    double bias[2][3]; unsigned seed;
} Gen;
static void gen_default(Gen *g){
    memset(g,0,sizeof *g);
    g->rate=SYN_RATE_BPM;g->slow_rate=SYN_SLOW_BPM;g->amp[0]=0.8;g->amp[1]=1.5;g->noise=0.002;
    g->lag_normal=g->lag=0.35;g->seed=11;
    double b[2][3]={{1.2,-0.7,0.4},{-0.9,0.5,1.1}};
    memcpy(g->bias,b,sizeof b);
}
static double jitter(unsigned *s){*s=*s*1103515245u+12345u;return ((int)((*s>>16)%2001)-1000)/1000.0;}
static Imu board(double p,double r,double gp,double gr,const double *bias,double noise,unsigned *s){
    p*=D2R;r*=D2R;
    return (Imu){-sin(p)+noise*jitter(s),cos(p)*sin(r)+noise*jitter(s),cos(p)*cos(r)+noise*jitter(s),
                 gr+bias[0]+20*noise*jitter(s),gp+bias[1]+20*noise*jitter(s),bias[2]+20*noise*jitter(s)};
}
static Pair synth(Gen *g,double dt){
    Pair out; memset(&out,0,sizeof out);
    double rate=g->slow?g->slow_rate:g->rate;
    if(!g->apnea&&!g->still)g->phase+=2*PI_*rate/60*dt;
    double target=g->obstruct?PI_:g->lag_normal, step=dt*1.0;
    g->lag+=fmax(-step,fmin(step,target-g->lag));
    double s=g->still?0:g->shallow?SYN_SHALLOW:1;
    double ang[2][2]={{12+s*g->amp[0]*sin(g->phase),3+s*.2*g->amp[0]*sin(g->phase)},
                      {5+s*g->amp[1]*sin(g->phase-g->lag),-4+s*.2*g->amp[1]*sin(g->phase-g->lag)}};
    for(int k=0;k<2;k++){
        double gp=g->have_prev?(ang[k][0]-g->prev[k][0])/dt:0, gr=g->have_prev?(ang[k][1]-g->prev[k][1])/dt:0;
        Imu v=board(ang[k][0],ang[k][1],gp,gr,g->bias[k],g->noise,&g->seed);
        if(g->upright){Imu w=v;v.y=w.z;v.z=-w.y;v.gy=w.gz;v.gz=-w.gy;}   /* board stood up, chip facing forward */
        if(k)out.b=v;else out.a=v;
        out.ok[k]=1;
        g->prev[k][0]=ang[k][0];g->prev[k][1]=ang[k][1];
    }
    g->have_prev=1;
    return out;
}

/* ---- Breath detection: trough -> peak -> trough with hysteresis ---- */
typedef struct {int seek_peak,have_trough; double lo,hi,lo_t; double times[16]; int n; double swing;} Detector;
static void det_reset(Detector *d){memset(d,0,sizeof *d);d->lo=1e9;d->hi=-1e9;}
static int detect(Detector *d,double x,double t,double h){
    int done=0;
    if(!d->seek_peak){
        if(x<d->lo){d->lo=x;d->lo_t=t;}
        else if(x>d->lo+h){
            if(d->have_trough&&d->hi>-1e8){            /* trough after a peak: one breath completed */
                d->swing=d->hi-d->lo;
                d->times[d->n%16]=t;d->n++;done=1;
            }
            d->have_trough=1;d->seek_peak=1;d->hi=x;
        }
    }else{
        if(x>d->hi)d->hi=x;
        else if(x<d->hi-h){d->seek_peak=0;d->lo=x;d->lo_t=t;}
    }
    return done;
}
static double det_rate(const Detector *d){
    int k=d->n<5?d->n:5;
    if(k<2)return -1;
    double span=d->times[(d->n-1)%16]-d->times[(d->n-k)%16];
    return span>0?60.0*(k-1)/span:-1;
}
static int count_since(const Detector *d,double since){
    int c=0;
    for(int i=0;i<d->n&&i<16;i++)if(d->times[(d->n-1-i)%16]>=since)c++;
    return c;
}

/* ---- Rolling 25 Hz history ---- */
typedef struct {double t,s[2],p[2],r[2],g[2]; int motion;} Sample;
typedef struct {Sample v[RING_N]; int n;} Ring;
static Sample *at(Ring *r,int back){return &r->v[(r->n-1-back+RING_N*4)%RING_N];}
static int filled(const Ring *r){return r->n<RING_N?r->n:RING_N;}

static double pearson(const double *a,const double *b,int n){
    if(n<3)return 0;
    double ma=0,mb=0,sab=0,saa=0,sbb=0;
    for(int i=0;i<n;i++){ma+=a[i];mb+=b[i];}
    ma/=n;mb/=n;
    for(int i=0;i<n;i++){sab+=(a[i]-ma)*(b[i]-mb);saa+=(a[i]-ma)*(a[i]-ma);sbb+=(b[i]-mb)*(b[i]-mb);}
    return saa>0&&sbb>0?sab/sqrt(saa*sbb):0;
}
/* Thoraco-abdominal phase angle: lag of the cross-correlation peak over the last breaths,
 * as a fraction of the breath period. 0° = in step, 180° = see-saw. Each period is box-averaged
 * to about PHASE_PTS points and the peak refined by parabolic interpolation, so the cost is the
 * same at any breathing rate (about 65 lags x 100 points) instead of growing with period². */
#define PHASE_PTS 32
static double phase_angle(const double *a,const double *b,int n,double period_samples){
    if(period_samples<4||n<1.5*period_samples)return -1;
    int d=(int)(period_samples/PHASE_PTS);if(d<1)d=1;
    static double A[RING_N],B[RING_N];
    int m=n/d;if(m>RING_N)m=RING_N;
    for(int j=0;j<m;j++){double sa=0,sb=0;for(int i=j*d;i<j*d+d;i++){sa+=a[i];sb+=b[i];}A[j]=sa/d;B[j]=sb/d;}
    /* Peaks are searched within half a period; one lag beyond each end only serves interpolation. */
    double P=period_samples/d;int half=(int)ceil(P/2),maxlag=half+1;
    if(m<3*maxlag)return -1;
    double c[2*(PHASE_PTS+2)+3];int best=1;
    for(int L=-maxlag;L<=maxlag;L++){
        double s=0;int k=0;
        for(int i=L<0?-L:0;i<m&&i+L<m;i++){s+=A[i]*B[i+L];k++;}
        c[L+maxlag]=k?s/k:-1e18;
        if(L>=-half&&L<=half&&c[L+maxlag]>c[best])best=L+maxlag;
    }
    double lag=best-maxlag;
    {
        double y0=c[best-1],y1=c[best],y2=c[best+1],den=y0-2*y1+y2;
        if(den<0)lag+=0.5*(y0-y2)/den;
    }
    double ph=fmod(360.0*fabs(lag)/P,360.0);
    return ph>180?360-ph:ph;
}

/* ---- Calibration ---- */
typedef struct {double dir[2][2],amp[2],rms[2],p95[2],corr,rate,explained[2]; int flip,breaths[2];} Calib;
/* q-quantile by quickselect: O(n) on average, reorders v. */
static double pctl(double *v,int n,double q){
    if(n<=0)return 0;
    int k=(int)(q*(n-1)),lo=0,hi=n-1;
    while(lo<hi){
        double piv=v[(lo+hi)/2];int i=lo,j=hi;
        while(i<=j){
            while(v[i]<piv)i++;
            while(v[j]>piv)j--;
            if(i<=j){double x=v[i];v[i]=v[j];v[j]=x;i++;j--;}
        }
        if(k<=j)hi=j;else if(k>=i)lo=i;else break;
    }
    return v[k];
}
/* Principal breathing direction (PCA of band-passed pitch/roll), B polarity so the
 * chest-abdomen correlation is positive, amplitude, rate and the checks. Returns NULL if OK. */
static const char *calibrate(Ring *r,int n,Calib *c){
    static double s[2][RING_N],g[RING_N];
    memset(c,0,sizeof *c);
    for(int k=0;k<2;k++){
        double sxx=0,syy=0,sxy=0,mx=0,my=0;
        for(int i=0;i<n;i++){mx+=at(r,i)->p[k];my+=at(r,i)->r[k];}
        mx/=n;my/=n;
        for(int i=0;i<n;i++){double x=at(r,i)->p[k]-mx,y=at(r,i)->r[k]-my;sxx+=x*x;syy+=y*y;sxy+=x*y;}
        double th=0.5*atan2(2*sxy,sxx-syy);
        c->dir[k][0]=cos(th);c->dir[k][1]=sin(th);
        double tr=sxx+syy,det=sxx*syy-sxy*sxy,l1=tr/2+sqrt(fmax(0,tr*tr/4-det));
        c->explained[k]=tr>0?l1/tr:0;
        for(int i=0;i<n;i++){Sample *q=at(r,n-1-i);s[k][i]=c->dir[k][0]*q->p[k]+c->dir[k][1]*q->r[k];}
    }
    double corr=pearson(s[0],s[1],n);
    if(corr<0){c->flip=1;corr=-corr;for(int i=0;i<n;i++)s[1][i]=-s[1][i];}
    c->corr=corr;
    double rates[2]={-1,-1};
    for(int k=0;k<2;k++){
        double ms=0;for(int i=0;i<n;i++)ms+=s[k][i]*s[k][i];
        c->rms[k]=sqrt(ms/n);
        Detector d;det_reset(&d);
        double ref=2*sqrt(2.0)*c->rms[k],sw[16];int nsw=0;
        for(int i=0;i<n;i++)if(detect(&d,s[k][i],i/(FS/WAVE_DECIM),HYSTERESIS*ref)&&nsw<16)sw[nsw++]=d.swing;
        c->breaths[k]=d.n;
        c->amp[k]=nsw>=2?pctl(sw,nsw,0.5):ref;
        rates[k]=det_rate(&d);
        for(int i=0;i<n;i++)g[i]=at(r,i)->g[k];
        c->p95[k]=pctl(g,n,0.95);
    }
    c->rate=rates[0]>0?rates[0]:rates[1];
    static char why[96];
    for(int k=0;k<2;k++){
        if(c->amp[k]<CAL_MIN_SWING_DEG){snprintf(why,sizeof why,"%s: breathing swing too small",k?"B":"A");return why;}
        if(c->breaths[k]<CAL_MIN_BREATHS){snprintf(why,sizeof why,"%s: %d breaths, need %d",k?"B":"A",c->breaths[k],CAL_MIN_BREATHS);return why;}
    }
    if(c->rate<CAL_RATE_MIN||c->rate>CAL_RATE_MAX){snprintf(why,sizeof why,"rate %.1f/min outside %.0f-%.0f",c->rate,CAL_RATE_MIN,CAL_RATE_MAX);return why;}
    if(c->corr<=CAL_CORR_MIN){snprintf(why,sizeof why,"chest-abdomen correlation %.2f, need > %.1f",c->corr,CAL_CORR_MIN);return why;}
    return NULL;
}

/* ---- Alarms: priorities and categories after IEC 60601-1-8 (high / medium / low,
 * physiological / technical). High and technical alarms pause the simulated pump; the
 * SHALLOW advisory notifies without pausing. ---- */
enum {LVL_OFF,LVL_MONITOR,LVL_LOW,LVL_MEDIUM,LVL_HIGH,LVL_READY};
static const char *LEVEL[]={"none","none","low","medium","high","none"};
static int alarm_level(const char *k){
    if(!k)return LVL_OFF;
    if(!strcmp(k,"APNEA")||!strcmp(k,"OBSTRUCTION")||!strcmp(k,"BRADYPNEA"))return LVL_HIGH;
    return !strcmp(k,"MANUAL")||!strcmp(k,"FLAT")?LVL_LOW:LVL_MEDIUM;
}
static int physiological(const char *k){return alarm_level(k)==LVL_HIGH||!strcmp(k,"SHALLOW")||!strcmp(k,"FLAT");}
static const char *alarm_text(const char *k){
    static const char *t[][2]={{"APNEA","No completed breath for 10 s"},
        {"OBSTRUCTION","Chest and abdomen moving in opposition (see-saw) for 6 s"},
        {"BRADYPNEA","Fewer than 8 breaths per minute over 30 s"},
        {"SHALLOW","Breaths under half the calibrated size for 10 s"},
        {"FLAT","Breathing signal flat: no breathing movement for 10 s"},
        {"SENSOR","A sensor stopped giving a valid reading"},{"DEADLINE","Estimator reply took longer than 3 ms"},
        {"STALE","A sample arrived late"},{"LINK","Console requests stopped for 250 ms"},{"MANUAL","Paused by hand"}};
    for(unsigned i=0;i<sizeof t/sizeof t[0];i++)if(!strcmp(k,t[i][0]))return t[i][1];
    return k;
}
/* Alert sink: on QNX a pulse to the bedside notifier, on the laptop a direct line. NULL in tests. */
typedef void (*AlertFn)(const char *what,const char *kind,int64_t seq,double t);
static AlertFn on_alert;
static const char *ack_src="screen";
static void raise_alert(const char *what,const char *kind,int64_t seq,double t){if(on_alert)on_alert(what,kind,seq,t);}

/* ---- Bedside LED and button logic (pure; driven every NOTIFY_TICK_MS) ---- */
typedef struct {int64_t press_ms,flash_until; int pressed,fired,armed,stuck;} Bedside;
/* LED pattern for an alarm level, ms since the level began (so an alarm lights at once). */
static int led_pattern(int level,int64_t ms){
    switch(level){
    case LVL_HIGH:return ms%LED_HIGH_MS<LED_HIGH_MS/2;
    case LVL_MEDIUM:return ms%LED_MEDIUM_MS<LED_MEDIUM_MS/2;
    case LVL_LOW:case LVL_READY:return 1;        /* steady: stopped, press the button to start */
    case LVL_MONITOR:return ms%LED_BEAT_MS<80;
    default:return 0;
    }
}
/* raw: 1 while pressed. Returns 1 once per press, after BUTTON_PRESS_MS of stable contact. A button
 * that reads pressed before it was ever seen released (held, stuck or miswired at start) never counts;
 * one that reads pressed for BUTTON_STUCK_S is flagged stuck until it is released. */
static int bedside_button(Bedside *b,int raw,int64_t ms){
    if(!raw){b->pressed=b->fired=b->stuck=0;b->armed=1;return 0;}
    if(!b->pressed){b->pressed=1;b->fired=!b->armed;b->press_ms=ms;return 0;}
    if(ms-b->press_ms>=BUTTON_STUCK_S*1000)b->stuck=1;
    if(!b->fired&&ms-b->press_ms>=BUTTON_PRESS_MS){b->fired=1;b->flash_until=ms+600;return 1;}
    return 0;
}
/* On while the button is going down, a short flicker when a press counts, else the level pattern. */
static int bedside_led(const Bedside *b,int level,int64_t ms,int64_t since){
    if(b->pressed&&!b->fired)return 1;
    if(ms<b->flash_until)return ms%200<100;
    return led_pattern(level,ms-since);
}

/* ---- Monitor state machine (P30 client) ---- */
enum {PLACE,READY,RUN};
static const char *STAGE[]={"PLACE","READY","RUN"};
static const char *QNAME[]={"Good","Fair","Poor"};
typedef struct {
    int stage,calibrated,reset_filters,ticks;
    const char *fault; int64_t event_at,event_cost; double fault_t;
    const char *hint,*refused,*qr[2],*last_ack;
    double t,hint_t;
    /* gyro offsets: a plain mean over the first GYRO_BIAS_TAU_S still samples, then a running average */
    double bias[2][3]; int bias_n[2];
    /* the learned breathing pattern ("calibration") and history; env: size envelope before learning */
    double env2[2],settle_t,learn_t; int ref_set;
    Ring ring; int cal_n; Calib c;
    Detector det[2];
    double arm_t,obstr_since,corr,phase,rate,dose,last_breath,amp_rms[2],qx[2],axvar[2][2]; int axis[2];
    /* mount reference (gravity when monitoring started) and the SHALLOW advisory */
    double ref[2][3],rel[2],shallow_since,prev_breath; const char *advisory;
    double band_pow[2],oob_pow[2],gyro_max_1s[2],swing[2];
    int q[2],invalid_1s[2],motion_1s[2],motion;
    /* notify mode: last movement or invalid reading; a flat spell already acknowledged */
    double still_since; int flat_acked;
    /* waveform stream */
    double wave[256][3]; int wn,wsent;
} Monitor;
/* Notify-only mode (demo): nothing pauses the simulated pump and no alarm latches; the only check is
 * a flat breathing signal, which sends one low-priority notification to the nurse station. */
static int notify_only;
static void stop(Monitor *m,const char *cause,int64_t seq,int64_t cost){
    if(notify_only)return;
    if(!m->fault){m->fault=cause;m->event_at=seq;m->event_cost=cost;m->fault_t=m->t;raise_alert("raise",cause,seq,m->t);}
}
static void set_hint(Monitor *m,const char *h){m->hint=h;m->hint_t=m->t;}
/* Start monitoring (run=1), or re-learn with the pump stopped (run=0, after a SENSOR pause or a
 * restart while stopped). The mount reference and breathing pattern are learned again; the gyro
 * offsets, waveform stream and dose are kept. Starting gives APNEA_S for the first breath. */
static void begin(Monitor *m,double t,int run){
    const char *ack=m->last_ack; double dose=m->dose,bias[2][3]; int wn=m->wn,wsent=m->wsent,bn[2]={m->bias_n[0],m->bias_n[1]};
    static double wave[256][3]; memcpy(wave,m->wave,sizeof wave);memcpy(bias,m->bias,sizeof bias);
    memset(m,0,sizeof *m);
    m->stage=run?RUN:READY;m->t=m->arm_t=m->settle_t=m->still_since=t;m->reset_filters=1;m->last_breath=run?t:-1e9;
    m->obstr_since=-1;m->phase=-1;m->shallow_since=m->prev_breath=-1;
    m->last_ack=ack;m->dose=dose;m->wn=wn;m->wsent=wsent;memcpy(m->wave,wave,sizeof wave);memcpy(m->bias,bias,sizeof bias);
    for(int k=0;k<2;k++){det_reset(&m->det[k]);m->q[k]=2;m->qr[k]="waiting";m->bias_n[k]=bn[k];}
}
static void monitor_init(Monitor *m){
    memset(m,0,sizeof *m);m->stage=PLACE;m->last_breath=-1e9;m->obstr_since=-1;m->phase=-1;m->shallow_since=m->prev_breath=-1;
    for(int k=0;k<2;k++){det_reset(&m->det[k]);m->q[k]=2;m->qr[k]="waiting";}
}
/* Copy the setup results into an estimator request. */
static void attach(Monitor *m,Pair *in){
    memcpy(in->bias,m->bias,sizeof m->bias);memcpy(in->ref,m->ref,sizeof m->ref);
    in->reset=m->reset_filters;m->reset_filters=0;
}
static double motion_limit(const Monitor *m,int k){
    return m->calibrated?fmax(MOTION_FLOOR_DPS,MOTION_P95_FACTOR*m->c.p95[k]):MOTION_FLOOR_DPS;
}
static int primary(const Monitor *m){return m->q[1]<m->q[0]?1:0;}
/* Quality per board, once a second: breathing-band power against power above 1 Hz,
 * motion, swing and validity. */
static void rate_quality(Monitor *m){
    for(int k=0;k<2;k++){
        double ratio=m->band_pow[k]/(m->oob_pow[k]+1e-12);
        m->qx[k]=ratio;
        if(m->invalid_1s[k]){m->q[k]=2;m->qr[k]="no valid reading";}
        else if(m->motion_1s[k]){m->q[k]=2;m->qr[k]="motion";}
        else if(m->swing[k]>LOOSE_SWING_DEG){m->q[k]=2;m->qr[k]="loose sensor (swing over 15°)";}
        else if(ratio<QUALITY_FAIR){m->q[k]=2;m->qr[k]="weak breathing signal";}
        else if(ratio<QUALITY_GOOD){m->q[k]=1;m->qr[k]="breathing signal fair";}
        else{m->q[k]=0;m->qr[k]="clean breathing signal";}
        m->invalid_1s[k]=m->motion_1s[k]=0;
    }
}
/* Notify mode's only check: a flat signal is no completed breath, no movement and valid readings for
 * FLAT_S. One notification per flat spell; it clears when breathing movement returns. */
static void flat_check(Monitor *m,int motion,int64_t seq,double t){
    if(motion)m->still_since=t;
    double flat_s=t-fmax(m->last_breath,m->still_since);
    if(m->stage==RUN&&flat_s>=FLAT_S){
        if(!m->advisory&&!m->flat_acked){m->advisory="FLAT";raise_alert("advisory","FLAT",seq,t);}
    }else{
        if(m->advisory){raise_alert("clear",m->advisory,seq,t);m->advisory=NULL;}
        m->flat_acked=0;
    }
}
/* The pattern is learned: re-express the history along each board's breathing direction and warm
 * the detectors on it, so breath timing carries on without a gap (no false APNEA at the switch). */
static void learned(Monitor *m,int n){
    m->calibrated=1;
    int nf=filled(&m->ring);
    for(int i=0;i<nf;i++){Sample *x=at(&m->ring,i);
        for(int k=0;k<2;k++)x->s[k]=(m->c.dir[k][0]*x->p[k]+m->c.dir[k][1]*x->r[k])*(k&&m->c.flip?-1:1);}
    for(int k=0;k<2;k++){
        m->amp_rms[k]=m->c.rms[k]/m->c.amp[k];m->band_pow[k]=m->c.rms[k]*m->c.rms[k];
        det_reset(&m->det[k]);
        for(int i=n-1;i>=0;i--){Sample *x=at(&m->ring,i);if(x->motion)continue;
            if(detect(&m->det[k],x->s[k]/m->c.amp[k],x->t,HYSTERESIS)&&x->t>m->last_breath)m->last_breath=x->t;}
    }
    m->learn_t=at(&m->ring,n-1)->t;   /* BRADYPNEA's window starts at the oldest breath it can count */
    set_hint(m,"LEARNED");
}
/* Monitoring before the pattern is learned. Breaths are found on each board's stronger axis, scaled
 * by a size envelope that rises fast and falls slowly (so apnea is not scaled away), with a floor so
 * sensor noise is never a breath: APNEA works from the start. Once a second from LEARN_MIN_S on,
 * the latest breathing (at most LEARN_MAX_S) is tried as the pattern; when both boards show
 * CAL_MIN_BREATHS clean breaths, the see-saw, slow-breathing and shallow checks switch on. */
static void learn(Monitor *m,const Sample *q,int motion,int64_t seq,double t,int64_t cost){
    int settled=t-m->settle_t>=LEARN_SETTLE_S;
    if(motion||!settled)m->cal_n=0;else m->cal_n++;
    for(int k=0;k<2;k++){
        if(motion||!settled)continue;
        double x2=q->s[k]*q->s[k];
        m->env2[k]+=(x2-m->env2[k])*fmin(1,(WAVE_DECIM/FS)/(x2>m->env2[k]?ENV_RISE_S:ENV_FALL_S));
        double scale=fmax(2*sqrt(2.0)*sqrt(m->env2[k]),LEARN_MIN_SWING_DEG);
        if(detect(&m->det[k],q->s[k]/scale,t,HYSTERESIS)){m->last_breath=t;m->swing[k]=m->det[k].swing*scale;}
    }
    double rates[2]={det_rate(&m->det[0]),det_rate(&m->det[1])};
    int pk=primary(m);m->rate=rates[pk]>0?rates[pk]:rates[1-pk];
    if(m->rate>0&&t-m->last_breath>60.0/m->rate)m->rate=60.0/(t-m->last_breath);
    int lo=(int)(LEARN_MIN_S*FS/WAVE_DECIM),hi=(int)(LEARN_MAX_S*FS/WAVE_DECIM);
    if(m->cal_n>=lo&&m->cal_n%25==0){
        int n=m->cal_n<hi?m->cal_n:hi;
        const char *why=calibrate(&m->ring,n,&m->c);
        if(why)set_hint(m,why);else learned(m,n);
    }
    if(notify_only){flat_check(m,motion,seq,t);return;}
    if(m->stage==RUN&&!m->fault&&t-m->last_breath>=APNEA_S)stop(m,"APNEA",seq,cost);
}
/* One frame. cost: estimator request µs; frame: µs from frame start to reply; gap: start-to-start µs. */
static void evaluate(Monitor *m,const Pair *in,const Pose *p,int64_t seq,double t,int64_t gap,int64_t cost,int64_t frame){
    double dt=m->t>0?t-m->t:PERIOD_US/1e6;
    m->t=t;
    int good=p->good;
    if(!good)m->still_since=t;    /* an invalid reading is not a flat signal */
    /* Order: SENSOR, DEADLINE, STALE, then the breathing checks, then LINK (in the main loop).
     * The first failure latches. Signals keep flowing during a pause so the screen stays live
     * and breathing can be confirmed before Resume. */
    if(m->stage==RUN&&!m->fault)m->dose+=SIM_DOSE_PER_H*dt/3600;   /* simulated pump only */
    if(!m->fault){
        if(!good&&m->stage>=READY)stop(m,"SENSOR",seq,cost);
        else if(cost>IPC_LIMIT)stop(m,"DEADLINE",seq,cost);
        else if(frame>FRAME_LIMIT||gap>GAP_LIMIT)stop(m,"STALE",seq,cost);
    }
    for(int k=0;k<2;k++){
        if(!p->ok[k])m->invalid_1s[k]=1;
        if(p->gyro[k]>motion_limit(m,k))m->motion_1s[k]=1;
        /* Quality uses the accelerometer-only angle: the fusion would low-pass noise into the band. */
        double bpow=0,opow=p->qh[k][0]*p->qh[k][0]+p->qh[k][1]*p->qh[k][1];
        if(m->calibrated){double s=m->c.dir[k][0]*p->qb[k][0]+m->c.dir[k][1]*p->qb[k][1];bpow=s*s;}
        else bpow=p->qb[k][0]*p->qb[k][0]+p->qb[k][1]*p->qb[k][1];
        double a=fmin(1,dt/QUALITY_TAU_S);
        m->band_pow[k]+=a*(bpow-m->band_pow[k]);m->oob_pow[k]+=a*(opow-m->oob_pow[k]);
    }
    if(++m->ticks%100==0)rate_quality(m);
    if(m->stage>=READY){
        /* Mount reference: where each board sits when monitoring starts (tilt is checked against it). */
        if(!m->ref_set&&good){
            for(int k=0;k<2;k++){const Imu *v=k?&in->b:&in->a;m->ref[k][0]=v->x;m->ref[k][1]=v->y;m->ref[k][2]=v->z;}
            m->ref_set=1;m->reset_filters=1;m->settle_t=t;m->ring.n=0;m->cal_n=0;
        }
        /* Gyro offsets while a board is not moving (breathing rotation averages out): a plain mean
         * at first, so the offset is close within seconds, then a slow running average. */
        for(int k=0;k<2;k++)if(p->ok[k]&&p->gyro[k]<MOTION_FLOOR_DPS){
            const Imu *v=k?&in->b:&in->a;double g3[3]={v->gx,v->gy,v->gz};
            int cap=(int)(GYRO_BIAS_TAU_S*FS);if(m->bias_n[k]<cap)m->bias_n[k]++;
            for(int j=0;j<3;j++)m->bias[k][j]+=(g3[j]-m->bias[k][j])/m->bias_n[k];
        }
    }
    if(seq%WAVE_DECIM)return;
    {
        Sample q;memset(&q,0,sizeof q);q.t=t;
        int motion=0;
        for(int k=0;k<2;k++){
            q.p[k]=p->bp[k][0];q.r[k]=p->bp[k][1];q.g[k]=p->gyro[k];
            if(p->gyro[k]>motion_limit(m,k))motion=1;
            if(m->calibrated){
                q.s[k]=(m->c.dir[k][0]*q.p[k]+m->c.dir[k][1]*q.r[k])*(k&&m->c.flip?-1:1);
            }else{
                /* Before calibration, show the axis with more band power; switch only at 2x
                 * so the trace does not jump between pitch and roll. */
                m->axvar[k][0]+=0.02*(q.p[k]*q.p[k]-m->axvar[k][0]);
                m->axvar[k][1]+=0.02*(q.r[k]*q.r[k]-m->axvar[k][1]);
                if(m->axvar[k][1-m->axis[k]]>2*m->axvar[k][m->axis[k]])m->axis[k]=1-m->axis[k];
                q.s[k]=m->axis[k]?q.r[k]:q.p[k];
            }
        }
        q.motion=motion;m->motion=motion;
        if(m->stage>=READY){m->ring.v[m->ring.n%RING_N]=q;m->ring.n++;}
        double *w=m->wave[m->wn%256];w[0]=(double)seq;w[1]=q.s[0];w[2]=q.s[1];m->wn++;
        if(m->stage>=READY&&!m->calibrated){learn(m,&q,motion,seq,t,cost);return;}
        if(m->stage<READY)return;
        /* Breath detection on each board's normalised signal; motion frames are skipped. */
        double h=HYSTERESIS;int breath=0;
        for(int k=0;k<2;k++){
            if(motion)continue;
            if(detect(&m->det[k],q.s[k]/m->c.amp[k],t,h)){
                m->last_breath=t;m->swing[k]=m->det[k].swing*m->c.amp[k];m->rel[k]=m->det[k].swing;breath=1;
            }
        }
        /* SHALLOW: every breath under SHALLOW_FRAC of the calibrated swing on both boards. */
        if(breath){
            if(fmax(m->rel[0],m->rel[1])>=SHALLOW_FRAC){
                m->shallow_since=-1;
                if(m->advisory){raise_alert("clear",m->advisory,seq,t);m->advisory=NULL;}
            }else if(m->shallow_since<0)m->shallow_since=m->prev_breath>=0?m->prev_breath:t;
            m->prev_breath=t;
        }
        double rates[2]={det_rate(&m->det[0]),det_rate(&m->det[1])};
        int pk=primary(m);m->rate=rates[pk]>0?rates[pk]:rates[1-pk];
        /* With no breath for longer than one interval, the displayed rate falls (display only). */
        if(m->rate>0&&t-m->last_breath>60.0/m->rate)m->rate=60.0/(t-m->last_breath);
        /* Rolling correlation over OBSTR_WINDOW_S of non-motion samples. */
        int win=(int)(OBSTR_WINDOW_S*FS/WAVE_DECIM),n=0;
        static double a[RING_N],b[RING_N];
        for(int i=0;i<win&&i<filled(&m->ring);i++){Sample *x=at(&m->ring,i);if(x->motion)continue;
            a[n]=x->s[0]/m->c.amp[0];b[n]=x->s[1]/m->c.amp[1];n++;}
        m->corr=n>win/2?pearson(a,b,n):0;
        double ra=0,rb=0;for(int i=0;i<n;i++){ra+=a[i]*a[i];rb+=b[i]*b[i];}
        ra=n?sqrt(ra/n):0;rb=n?sqrt(rb/n):0;
        int obstr=n>win/2&&m->corr<OBSTR_CORR&&ra>OBSTR_AMP*m->amp_rms[0]&&rb>OBSTR_AMP*m->amp_rms[1];
        if(!obstr)m->obstr_since=-1;else if(m->obstr_since<0)m->obstr_since=t;
        /* Phase angle once a second, over the last PHASE_BREATHS breaths of the primary board. */
        if(m->ticks%100<WAVE_DECIM){
            double r=m->rate>0?m->rate:m->c.rate;
            if(r>0&&ra>OBSTR_AMP*m->amp_rms[0]&&rb>OBSTR_AMP*m->amp_rms[1]){
                double period=60.0/r*FS/WAVE_DECIM;
                int span=(int)(PHASE_BREATHS*period),cnt=0;
                if(span>filled(&m->ring))span=filled(&m->ring);
                for(int i=span-1;i>=0;i--){Sample *x=at(&m->ring,i);a[cnt]=x->s[0]/m->c.amp[0];b[cnt]=x->s[1]/m->c.amp[1];cnt++;}
                m->phase=phase_angle(a,b,cnt,period);
            }else m->phase=-1;
        }
        if(notify_only){flat_check(m,motion,seq,t);return;}
        if(m->stage!=RUN||m->fault)return;
        if(t-m->last_breath>=APNEA_S){stop(m,"APNEA",seq,cost);return;}
        if(!m->advisory&&m->shallow_since>=0&&t-m->shallow_since>=SHALLOW_S){
            m->advisory="SHALLOW";raise_alert("advisory","SHALLOW",seq,t);
        }
        if(m->obstr_since>=0&&t-m->obstr_since>=OBSTR_SUSTAIN_S){stop(m,"OBSTRUCTION",seq,cost);return;}
        if(t-fmax(m->arm_t,m->learn_t)>=BRADY_WINDOW_S){
            int best=0;for(int k=0;k<2;k++){int c=count_since(&m->det[k],t-BRADY_WINDOW_S);if(c>best)best=c;}
            if(best<BRADY_BPM*BRADY_WINDOW_S/60.0){stop(m,"BRADYPNEA",seq,cost);return;}
        }
    }
}
/* Commands that change the state machine; the Pi decides, the host only asks. */
static void command(Monitor *m,const char *cmd,int64_t seq){
    m->refused="";
    if(!strcmp(cmd,"begin")||!strcmp(cmd,"reset")){
        /* Starts monitoring from the first screen; otherwise re-learns, never restarting a stopped pump. */
        if(m->fault){m->refused="acknowledge the pause first";return;}
        begin(m,m->t,m->stage!=READY);
    }
    else if(!strcmp(cmd,"ack")){
        if(notify_only&&m->advisory){raise_alert("ack",m->advisory,seq,m->t);m->last_ack=m->advisory;m->advisory=NULL;m->flat_acked=1;return;}
        if(!m->fault){m->refused="nothing to acknowledge";return;}
        raise_alert("ack",m->fault,seq,m->t);
        m->last_ack=m->fault;
        if(!strcmp(m->fault,"SENSOR")&&m->stage>=READY)begin(m,m->t,0);   /* re-learn where the sensors are now */
        else{m->fault=NULL;if(m->stage>READY)m->stage=READY;m->obstr_since=-1;m->advisory=NULL;m->shallow_since=-1;}
    }else if(!strcmp(cmd,"arm")){
        if(m->fault)m->refused="acknowledge the pause first";
        else if(m->stage!=READY)m->refused=m->stage==RUN?"already monitoring":"start monitoring first";
        else if(m->q[0]==2||m->q[1]==2)m->refused="a sensor's quality is Poor";
        else if(m->t-m->last_breath>=APNEA_S)m->refused="no breath detected in the last 10 s";
        else{m->stage=RUN;m->arm_t=m->t;m->obstr_since=-1;m->shallow_since=-1;}
    }else if(!strcmp(cmd,"hold")&&m->stage==RUN)stop(m,"MANUAL",seq,0);
}
/* One bedside press does the next step: READY starts, RUN stops (manual pause), an alarm is
 * acknowledged, a manual pause resumes. Starting still needs every check (breath, quality).
 * Returns what it did, for the screen and the log. */
static const char *press(Monitor *m,int64_t seq){
    static char out[96];
    const char *act;
    ack_src="button";
    if(notify_only){   /* a press acknowledges the notification; it never stops anything */
        if(m->stage==PLACE){command(m,"begin",seq);act="start";}
        else if(m->advisory){command(m,"ack",seq);act="acknowledge";}
        else act="ignored: nothing to acknowledge";
        ack_src="screen";
        return act;
    }
    if(m->fault){
        int manual=!strcmp(m->fault,"MANUAL");
        command(m,"ack",seq);act="acknowledge";
        if(manual&&m->stage==READY){command(m,"arm",seq);act=m->stage==RUN?"resume":"acknowledge";}
    }else if(m->stage==READY){command(m,"arm",seq);act=m->stage==RUN?"start":NULL;}
    else if(m->stage==RUN){command(m,"hold",seq);act="stop";}
    else{command(m,"begin",seq);act="start";}
    ack_src="screen";
    if(!act){snprintf(out,sizeof out,"start refused: %s",m->refused?m->refused:"");return out;}
    return act;
}
static const char *state_name(const Monitor *m){
    return m->fault?"HOLD":m->stage==RUN?"RUN":m->stage==READY?"READY":"SETUP";
}
static int progress(const Monitor *m){
    if(m->stage<READY)return 0;
    if(m->calibrated)return 100;
    int typ=(int)(LEARN_TYPICAL_S*FS/WAVE_DECIM);return m->cal_n>=typ?95:95*m->cal_n/typ;
}

/* ---- Step 1 raw capture (kept for the signal check) ---- */
#define CAPTURE_S 60   /* capture length in seconds: bench choice, not clinical */
#define CAPTURE_FLUSH 10 /* samples per stdout flush (100 ms): bench choice, not clinical */
static int capture(const char *device){
    static char buf[1<<16];
    setvbuf(stdout,buf,_IOFBF,sizeof buf);
#ifdef __QNXNTO__
    start_bus(device,0);
    mode="QNX_IMU";
    fifo(30);
#else
    (void)device;
    Gen g;gen_default(&g);
#endif
    printf("REFLEXB CAPTURE %s %s %d\n",mode,imu,CAPTURE_S);fflush(stdout);
    int64_t t0=now_us(),last=0,maxgap=0,late=0;
#ifdef __QNXNTO__
    int64_t due=t0;
#endif
    int n=0,total=CAPTURE_S*1000000/PERIOD_US;
    for(;n<total;n++){
        struct pollfd io={STDIN_FILENO,POLLIN,0};
        if(poll(&io,1,0)>0)break;
        int64_t start=now_us();
        if(last&&start-last>maxgap)maxgap=start-last;
        last=start;
        Imu v[2];int ok[2];double t=(start-t0)/1e6;
#ifdef __QNXNTO__
        ok[0]=sample(104,&v[0])!=0;ok[1]=sample(105,&v[1])!=0;
#else
        t=n*PERIOD_US/1e6;g.apnea=t>=30&&t<45;
        Pair s=synth(&g,PERIOD_US/1e6);v[0]=s.a;v[1]=s.b;ok[0]=ok[1]=1;
#endif
        double ang[2][3];
        for(int k=0;k<2;k++){ang[k][0]=atan2(-v[k].x,hypot(v[k].y,v[k].z))/D2R;ang[k][1]=atan2(v[k].y,v[k].z)/D2R;
            ang[k][2]=sqrt(v[k].gx*v[k].gx+v[k].gy*v[k].gy+v[k].gz*v[k].gz);}
        printf("%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%d,%d\n",t,ang[0][0],ang[0][1],ang[1][0],ang[1][1],ang[0][2],ang[1][2],ok[0],ok[1]);
        if(n%CAPTURE_FLUSH==CAPTURE_FLUSH-1&&fflush(stdout)==EOF)break;
#ifdef __QNXNTO__
        due+=PERIOD_US;
        int64_t now=now_us();if(due<=now){late++;due=now+PERIOD_US;}
        rest(due-now);
#endif
    }
    printf("END %d %" PRId64 " %" PRId64 "\n",n,late,maxgap);
    return fflush(stdout)==EOF;
}

/* ---- Alert lines and the bedside notifier ---- */
typedef struct {const char *what,*kind,*src; int64_t seq,detect_us; double t;} Slot;
static int led_level,led_now,button_now,button_stuck,button_ack,acks_button,presses;
static const char *press_act="";
static int64_t virtual_from_ms,virtual_until_ms,eval_max;
/* Virtual bedside press (synthetic mode): pressed while from <= ms < until. A press asked for
 * while one is still down starts 100 ms after it, so each counts once, as with a real button. */
static int virtual_pressed(int64_t ms){
    return ms>=__atomic_load_n(&virtual_from_ms,__ATOMIC_ACQUIRE)&&ms<__atomic_load_n(&virtual_until_ms,__ATOMIC_ACQUIRE);
}
static void virtual_press(int64_t now){
    int64_t until=__atomic_load_n(&virtual_until_ms,__ATOMIC_ACQUIRE),from=now<until+100?until+100:now;
    __atomic_store_n(&virtual_from_ms,from,__ATOMIC_RELEASE);
    __atomic_store_n(&virtual_until_ms,from+BUTTON_PRESS_MS+150,__ATOMIC_RELEASE);
}
static const char *bedside="virtual (laptop)";
/* rx_us: detection to notifier; led_us: detection to LED written. */
static int alert_json(char *buf,size_t n,const Slot *s,int64_t rx_us,int64_t led_us){
    return snprintf(buf,n,"{\"alert\":{\"what\":\"%s\",\"kind\":\"%s\",\"priority\":\"%s\",\"category\":\"%s\","
        "\"text\":\"%s\",\"src\":\"%s\",\"seq\":%" PRId64 ",\"t\":%.2f,\"rx_us\":%" PRId64 ",\"led_us\":%" PRId64 ",\"bedside\":\"%s\"}}\n",
        s->what,s->kind,LEVEL[alarm_level(s->kind)],physiological(s->kind)?"physiological":"technical",
        alarm_text(s->kind),s->src,s->seq,s->t,rx_us,led_us,bedside);
}
#ifdef __QNXNTO__
/* The P30 loop never drives GPIO or writes an alarm itself: it fills a slot and sends a pulse
 * (MsgSendPulse does not block). The notifier runs pinned to another CPU. An alert pulse
 * carries priority 29, so the notifier handles it just below the loop's priority: LED first,
 * then the alert line to the nurse station. It then falls back to P10 for the 50 ms LED
 * pattern and button ticks. GPIO goes through the image's rpi_gpio resource manager
 * (/dev/gpio/msg, gpio group), with no root and no system change. */
#define CODE_ALERT (_PULSE_CODE_MINAVAIL+1)
#define CODE_TICK (_PULSE_CODE_MINAVAIL+2)
enum {GPIO_SET_SELECT=0,GPIO_WRITE=2,GPIO_READ=3,GPIO_PUD=7};   /* rpi_gpio message subtypes */
static int nchid=-1,ncoid=-1,gpio=-1,led_pin=-1,button_pin=-1;
static Slot slots[16]; static unsigned slot_w;
static pthread_mutex_t out_lock=PTHREAD_MUTEX_INITIALIZER;
#define OUT_LOCK() pthread_mutex_lock(&out_lock)
#define OUT_UNLOCK() pthread_mutex_unlock(&out_lock)
static int gpio_msg(int cmd,int pin,int value){
    struct {struct _io_msg hdr; uint32_t gpio,value;} q;
    memset(&q,0,sizeof q);
    q.hdr.type=_IO_MSG;q.hdr.mgrid=0xF023;q.hdr.subtype=(uint16_t)cmd;q.gpio=(uint32_t)pin;q.value=(uint32_t)value;
    return MsgSend(gpio,&q,sizeof q,&q,sizeof q)==-1?-1:(int)q.value;
}
static void post_alert(const char *what,const char *kind,int64_t seq,double t){
    int64_t now=now_us();
    if(!strcmp(what,"raise"))__atomic_store_n(&led_level,alarm_level(kind),__ATOMIC_RELEASE);
    else if(!strcmp(what,"advisory"))__atomic_store_n(&led_level,LVL_MEDIUM,__ATOMIC_RELEASE);
    unsigned i=slot_w++&15u;
    slots[i]=(Slot){what,kind,ack_src,seq,now,t};
    __atomic_thread_fence(__ATOMIC_RELEASE);
    if(MsgSendPulse(ncoid,NOTIFY_PULSE_PRIO,CODE_ALERT,(int)i)==-1){
        char buf[512];int n=alert_json(buf,sizeof buf,&slots[i],-1,-1);
        OUT_LOCK();fwrite(buf,1,(size_t)n,stdout);fflush(stdout);OUT_UNLOCK();
    }
}
static void led_write(int on){if(on!=led_now){if(led_pin>=0)gpio_msg(GPIO_WRITE,led_pin,on);led_now=on;}}
static void *notifier(void *arg){
    (void)arg;
    ThreadCtl(_NTO_TCTL_RUNMASK,(void *)(uintptr_t)(1u<<((cpu+1)%4)));
    struct sched_param sp={0};sp.sched_priority=NOTIFY_PRIO;
    pthread_setschedparam(pthread_self(),SCHED_FIFO,&sp);
    struct sigevent ev;timer_t tid;
    SIGEV_PULSE_INIT(&ev,ncoid,NOTIFY_PRIO,CODE_TICK,0);
    struct itimerspec its={{0,NOTIFY_TICK_MS*1000000L},{0,NOTIFY_TICK_MS*1000000L}};
    if(timer_create(CLOCK_MONOTONIC,&ev,&tid)==0)timer_settime(tid,0,&its,NULL);
    Bedside b;memset(&b,0,sizeof b);
    int64_t since=0;int last_level=-1;
    for(;;){
        struct _pulse pl;
        if(MsgReceivePulse(nchid,&pl,sizeof pl,NULL)==-1)continue;
        int64_t now=now_us(),ms=now/1000;
        int level=__atomic_load_n(&led_level,__ATOMIC_ACQUIRE);
        if(level!=last_level){last_level=level;since=ms;}
        if(pl.code==CODE_ALERT){
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            Slot sl=slots[pl.value.sival_int&15];
            led_write(bedside_led(&b,level,ms,since));
            int64_t lit=now_us();
            char buf[512];int n=alert_json(buf,sizeof buf,&sl,now-sl.detect_us,lit-sl.detect_us);
            OUT_LOCK();fwrite(buf,1,(size_t)n,stdout);fflush(stdout);OUT_UNLOCK();
        }else if(pl.code==CODE_TICK){
            int raw=virtual_pressed(ms);
            if(button_pin>=0&&gpio_msg(GPIO_READ,button_pin,0)==0)raw=1;      /* pull-up: pressed reads 0 */
            button_now=raw;
            if(bedside_button(&b,raw,ms))__atomic_store_n(&button_ack,1,__ATOMIC_RELEASE);
            button_stuck=b.stuck;
            led_write(bedside_led(&b,level,ms,since));
        }
    }
    return NULL;
}
static void bedside_start(int led,int button){
    static char desc[64];
    DO(nchid=ChannelCreate(_NTO_CHF_PRIVATE));
    DO(ncoid=ConnectAttach(0,0,nchid,_NTO_SIDE_CHANNEL,0));
    bedside="none";
    if(led>=0||button>=0){
        gpio=open("/dev/gpio/msg",O_RDWR);
        if(gpio<0)fprintf(stderr,"bedside: /dev/gpio/msg unavailable (%s): no LED or button\n",strerror(errno));
        else{
            if(led>=0&&(gpio_msg(GPIO_SET_SELECT,led,1)<0||gpio_msg(GPIO_WRITE,led,0)<0)){
                fprintf(stderr,"bedside: LED GPIO%d setup failed (%s)\n",led,strerror(errno));led=-1;}
            if(button>=0&&(gpio_msg(GPIO_SET_SELECT,button,0)<0||gpio_msg(GPIO_PUD,button,2)<0)){
                fprintf(stderr,"bedside: button GPIO%d setup failed (%s)\n",button,strerror(errno));button=-1;}
            led_pin=led;button_pin=button;
            snprintf(desc,sizeof desc,"LED GPIO%d, button GPIO%d",led,button);
            if(led>=0||button>=0)bedside=desc;
            fprintf(stderr,"bedside: %s (button pull-up, active low)\n",bedside);
        }
    }
    pthread_t th;
    PT(pthread_create(&th,NULL,notifier,NULL));
    on_alert=post_alert;
}
/* Wiring check: each LED pattern for 4 s, then 20 s of button readings. */
static int bedside_test(int led,int button){
    bedside_start(led,button);
    if(!strcmp(bedside,"none")){puts("No GPIO: nothing to test");return 6;}
    static const struct {int level; const char *name;} phase[]={{LVL_HIGH,"high priority: fast flash (2 Hz)"},
        {LVL_MEDIUM,"medium priority / advisory: slow flash"},{LVL_MONITOR,"monitoring: one short blink every 2 s"}};
    for(int i=0;i<3;i++){
        printf("LED %s\n",phase[i].name);fflush(stdout);
        __atomic_store_n(&led_level,phase[i].level,__ATOMIC_RELEASE);rest(4000000);
    }
    __atomic_store_n(&led_level,LVL_OFF,__ATOMIC_RELEASE);
    printf("Button: press it once or more within 20 s (the LED flickers on each press)\n");fflush(stdout);
    int last=-1,acks=0,down=0;
    for(int i=0;i<400;i++){
        down+=button_now;
        if(button_now!=last){last=button_now;printf("button %s\n",last?"pressed":"released");fflush(stdout);}
        if(__atomic_exchange_n(&button_ack,0,__ATOMIC_ACQ_REL)){acks++;printf("press %d counted\n",acks);fflush(stdout);}
        rest(50000);
    }
    printf("Bedside test done: %d press(es) counted\n",acks);
    if(down>=390)puts("The button read pressed for the whole 20 s: the circuit is closed all the time. With the Pi powered off,\n"
        "check the button's two wires: on a 4-leg button, the two legs on the same side are joined inside, so use two\n"
        "diagonally opposite legs (one to header pin 13, one to pin 14 GND).");
    led_write(0);
    return 0;
}
#else
#define OUT_LOCK() ((void)0)
#define OUT_UNLOCK() ((void)0)
static void print_alert(const char *what,const char *kind,int64_t seq,double t){
    Slot sl={what,kind,ack_src,seq,now_us(),t};
    char buf[512];int n=alert_json(buf,sizeof buf,&sl,0,0);
    fwrite(buf,1,(size_t)n,stdout);fflush(stdout);
}
#endif

static void print_row(Monitor *m,unsigned id,int64_t seq,int64_t end,const Pose *p,int64_t cost,int64_t frame,
                      int64_t gap,int64_t maxcost,int64_t misses){
    printf("{\"id\":%u,\"mode\":\"%s\",\"policy\":\"%s\",\"seq\":%" PRId64 ",\"us\":%" PRId64
           ",\"state\":\"%s\",\"stage\":\"%s\",\"reason\":\"%s\",\"prog\":%d,\"hint\":\"%s\",\"refused\":\"%s\","
           "\"valid\":%d,\"why\":[\"%s\",\"%s\"],\"angles\":[%.3f,%.3f,%.3f,%.3f],\"gyro\":[%.2f,%.2f],"
           "\"priority\":%d,\"ipc\":%" PRId64 ",\"frame\":%" PRId64 ",\"gap\":%" PRId64 ",\"max\":%" PRId64
           ",\"misses\":%" PRId64 ",\"trip\":%" PRId64 ",\"trip_us\":%" PRId64 ",\"held_s\":%.1f,\"ack\":\"%s\",\"imu\":\"%s\","
           "\"rate\":%.1f,\"apnea\":%.2f,\"corr\":%.3f,\"obstr\":%.1f,\"phase\":%.0f,\"motion\":%d,"
           "\"q\":[\"%s\",\"%s\"],\"qr\":[\"%s\",\"%s\"],\"qx\":[%.1f,%.1f],\"dose\":%.4f,",
           id,mode,fixed?"fixed":"inherit",seq,end,state_name(m),STAGE[m->stage],m->fault?m->fault:"",progress(m),
           m->hint&&m->t-m->hint_t<3?m->hint:"",m->refused?m->refused:"",p->good,WHY[p->why[0]],WHY[p->why[1]],
           p->pitch[0],p->roll[0],p->pitch[1],p->roll[1],p->gyro[0],p->gyro[1],
           p->priority,cost,frame,gap,maxcost,misses,m->event_at,m->event_cost,m->fault?m->t-m->fault_t:0.0,
           m->last_ack?m->last_ack:"",imu,m->stage>=READY?m->rate:-1.0,
           m->stage>=READY?fmin(99,m->t-m->last_breath):0.0,m->corr,
           m->obstr_since>=0&&m->stage>=READY?m->t-m->obstr_since:0.0,m->stage>=READY?m->phase:-1.0,m->motion,
           QNAME[m->q[0]],QNAME[m->q[1]],m->qr[0],m->qr[1],fmin(999,m->qx[0]),fmin(999,m->qx[1]),m->dose);
    printf("\"advisory\":\"%s\",\"incl\":[%.0f,%.0f],\"led\":%d,\"button\":%d,\"button_stuck\":%d,\"bedside\":\"%s\",\"acks_button\":%d,"
           "\"presses\":%d,\"press_act\":\"%s\",\"eval_us\":%" PRId64 ",\"notify\":%d,\"flat_s\":%.1f,",m->advisory&&m->stage==RUN&&!m->fault?m->advisory:"",p->incl[0],p->incl[1],
           led_now,button_now,button_stuck,bedside,acks_button,presses,press_act,eval_max,notify_only,
           m->stage==RUN?fmin(99,m->t-fmax(m->last_breath,m->still_since)):0.0);
    if(m->calibrated)
        printf("\"calib\":{\"dir\":[%.1f,%.1f],\"explained\":[%.2f,%.2f],\"amp\":[%.3f,%.3f],\"flip\":%d,\"corr\":%.2f,"
               "\"rate\":%.1f,\"breaths\":[%d,%d],\"p95\":[%.2f,%.2f],\"bias\":[[%.2f,%.2f,%.2f],[%.2f,%.2f,%.2f]]},",
               atan2(m->c.dir[0][1],m->c.dir[0][0])/D2R,atan2(m->c.dir[1][1],m->c.dir[1][0])/D2R,
               m->c.explained[0],m->c.explained[1],m->c.amp[0],m->c.amp[1],m->c.flip,m->c.corr,m->c.rate,
               m->c.breaths[0],m->c.breaths[1],m->c.p95[0],m->c.p95[1],
               m->bias[0][0],m->bias[0][1],m->bias[0][2],m->bias[1][0],m->bias[1][1],m->bias[1][2]);
    else printf("\"calib\":null,");
    printf("\"wave\":[");
    int from=m->wsent>m->wn-64?m->wsent:m->wn-64;
    if(from<m->wn-255)from=m->wn-255;
    for(int i=from;i<m->wn;i++){double *w=m->wave[i%256];printf("%s[%.0f,%.4f,%.4f]",i>from?",":"",w[0],w[1],w[2]);}
    m->wsent=m->wn;
    printf("]}\n");
}

int main(int argc,char **argv){
    int led=-1,button=-1;
    if(argc>=7){led=atoi(argv[5]);button=atoi(argv[6]);}
    if(argc==8&&strcmp(argv[7],"notify")&&strcmp(argv[7],"interlock"))argc=0;
    notify_only=argc==8&&!strcmp(argv[7],"notify");
    if((argc!=5&&argc!=7&&argc!=8)|| (strcmp(argv[1],"synth")&&strcmp(argv[1],"imu")&&strcmp(argv[1],"probe")&&strcmp(argv[1],"capture")&&
                             strcmp(argv[1],"bedside")) ||
       (strcmp(argv[2],"fixed")&&strcmp(argv[2],"inherit")) ||
       strlen(argv[3])!=1||argv[3][0]<'0'||argv[3][0]>'3'||led<-1||led>27||button<-1||button>27||(led>=0&&led==button)){
        fprintf(stderr,"monitor synth|imu|probe|capture|bedside inherit|fixed CPU DEVICE [LED_GPIO BUTTON_GPIO [interlock|notify]]\n");return 2;
    }
    if(!strcmp(argv[1],"bedside")){
        cpu=argv[3][0]-'0';
#ifdef __QNXNTO__
        return bedside_test(led,button);
#else
        fprintf(stderr,"The bedside test needs the Pi\n");return 2;
#endif
    }
    live=strcmp(argv[1],"synth")!=0;fixed=!strcmp(argv[2],"fixed");cpu=argv[3][0]-'0';
    init_filters();
    if(!strcmp(argv[1],"capture"))return capture(argv[4]);
#ifdef __QNXNTO__
    if(live)start_bus(argv[4],!strcmp(argv[1],"probe"));
    mode=live?"QNX_IMU":"QNX_SYNTH";
#else
    if(live||fixed||cpu){fprintf(stderr,"Host only supports synth inherit 0\n");return 2;}
#endif
    prepare();
#ifdef __QNXNTO__
    bedside_start(led,button);
#else
    (void)led;(void)button;
    on_alert=print_alert;
    Bedside hb;memset(&hb,0,sizeof hb);int64_t hb_since=0;int hb_level=-1;
#endif
    printf("REFLEXB %s\n",mode);fflush(stdout);
    static Monitor m;monitor_init(&m);
    Gen g;gen_default(&g);g.upright=1;   /* synthetic boards stand upright, chip facing forward */
    int drop=0;
#ifdef __QNXNTO__
    int stale[2]={0,0};
#endif
    int64_t last=0,due=now_us(),last_query=due,misses=0,maxcost=0,t0=due;
    unsigned prev=0;
    for(int64_t seq=1;;seq++){
        int burst=0,delay=0;
        struct pollfd io={STDIN_FILENO,POLLIN,0};
        int rc=poll(&io,1,0);
        if(rc<0&&errno==EINTR)continue;
        if(rc<0||io.revents&(POLLHUP|POLLERR|POLLNVAL))break;
        unsigned id=0;char cmd[24]="poll";
        if(rc>0){
            char line[80];
            if(!fgets(line,sizeof line,stdin))break;
            if(sscanf(line,"%u %23s",&id,cmd)!=2||id<=prev)return 5;
            prev=id;
            if(!strcmp(cmd,"quit"))break;
            if(!strcmp(cmd,"drop"))drop=1;
            else if(!strcmp(cmd,"delay"))delay=1;
            else if(!strcmp(cmd,"burst")&&strcmp(mode,"HOST_SYNTH"))burst=1;
            else if(!strcmp(cmd,"apnea")&&!live)g.apnea=1;
            else if(!strcmp(cmd,"obstruct")&&!live)g.obstruct=1;
            else if(!strcmp(cmd,"slow")&&!live)g.slow=1;
            else if(!strcmp(cmd,"shallow")&&!live)g.shallow=1;
            else if(!strcmp(cmd,"normal")&&!live)g.apnea=g.obstruct=g.slow=g.shallow=0;
            else if(!strcmp(cmd,"press")&&!live)   /* virtual bedside button: one ordinary press */
                virtual_press(now_us()/1000);
            else if(strcmp(cmd,"poll")&&strcmp(cmd,"begin")&&strcmp(cmd,"reset")&&strcmp(cmd,"ack")&&
                    strcmp(cmd,"arm")&&strcmp(cmd,"hold")&&strcmp(cmd,"burst")&&strcmp(cmd,"apnea")&&
                    strcmp(cmd,"obstruct")&&strcmp(cmd,"slow")&&strcmp(cmd,"normal")&&strcmp(cmd,"shallow")&&
                    strcmp(cmd,"press"))return 5;
            if(!strcmp(cmd,"ack")||!strcmp(cmd,"begin")||!strcmp(cmd,"reset"))g.apnea=g.obstruct=g.slow=g.shallow=0;
        }
        int64_t start=now_us(),gap=last?start-last:0;
        double dt=last?(start-last)/1e6:PERIOD_US/1e6;
        last=start;
        if(start-last_query>LEASE_US&&m.stage==RUN&&!m.fault)stop(&m,"LINK",seq,0);
        if(start-last_query>30000000)break;
        if(id)last_query=start;
        Pair pair;
#ifdef __QNXNTO__
        if(live){
            memset(&pair,0,sizeof pair);
            for(int k=0;k<2;k++){
                int r=sample(104+k,k?&pair.b:&pair.a);
                if(r==2)stale[k]++;else if(r==1)stale[k]=0;
                pair.ok[k]=!r?0:stale[k]>DRDY_STALE_MAX?-1:1;
            }
        }else pair=synth(&g,dt);
#else
        pair=synth(&g,dt);
#endif
        if(drop){pair.ok[0]=0;drop=0;}
        pair.delay=delay;pair.dt=dt;attach(&m,&pair);
        int64_t stamp=now_us();
        Pose p=request(pair,burst);
        int64_t end=now_us(),cost=end-stamp;
        if(cost>IPC_LIMIT)misses++;
        if(cost>maxcost)maxcost=cost;
        double t=(start-t0)/1e6;
        evaluate(&m,&pair,&p,seq,t,gap,cost,end-start);
        int64_t ev=now_us()-end;if(ev>eval_max)eval_max=ev;
#ifndef __QNXNTO__
        if(seq%(NOTIFY_TICK_MS*1000/PERIOD_US)==0){          /* laptop: the bedside logic without GPIO */
            int64_t ms=now_us()/1000;int raw=virtual_pressed(ms);
            button_now=raw;
            if(bedside_button(&hb,raw,ms))button_ack=1;
            button_stuck=hb.stuck;
            if(led_level!=hb_level){hb_level=led_level;hb_since=ms;}
            led_now=bedside_led(&hb,led_level,ms,hb_since);
        }
#endif
        if(__atomic_exchange_n(&button_ack,0,__ATOMIC_ACQ_REL)){   /* one bedside press: the next step */
            int alarm=m.fault!=NULL;
            press_act=press(&m,seq);presses++;
            if(alarm){acks_button++;if(!live)g.apnea=g.obstruct=g.slow=g.shallow=0;}   /* as an on-screen ack */
        }
        if(id)command(&m,cmd,seq);
        __atomic_store_n(&led_level,m.fault?alarm_level(m.fault):m.stage==RUN?(m.advisory?LVL_MEDIUM:LVL_MONITOR):
                         m.stage==READY?LVL_READY:LVL_OFF,
                         __ATOMIC_RELEASE);
        if(id){
            OUT_LOCK();
            print_row(&m,id,seq,end,&p,cost,end-start,gap,maxcost,misses);
            int bad=fflush(stdout)==EOF;
            OUT_UNLOCK();
            if(bad)break;
        }
        due+=PERIOD_US;
        int64_t now=now_us();if(due<=now)due=now+PERIOD_US;
        rest(due-now);
    }
    return 0;
}
