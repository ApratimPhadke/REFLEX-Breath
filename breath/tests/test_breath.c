/* Host tests for the REFLEX Breath target code, on generated signals only. */
#define main monitor_main
#include "../src/monitor.c"
#undef main
#include <assert.h>

static Monitor M;
static Gen G;
static double T;
static int64_t SEQ;
static double SPIN;   /* extra yaw rate added to both boards, °/s: motion without tilt */
static int DROP;      /* next frame: board A read fails */

static void frame(void){
    Pair in=synth(&G,0.01);
    in.a.gz+=SPIN;in.b.gz+=SPIN;
    if(DROP){in.ok[0]=0;DROP=0;}
    in.dt=0.01;attach(&M,&in);
    Pose p=calculate(in);
    SEQ++;T+=0.01;
    evaluate(&M,&in,&p,SEQ,T,10000,100,3000);
}
static void run(double s){for(int i=0;i<(int)(s*100+.5);i++)frame();}
static int run_until_fault(double s){for(int i=0;i<(int)(s*100+.5);i++){frame();if(M.fault)return 1;}return 0;}
static void fresh(void){
    memset(&est,0,sizeof est);monitor_init(&M);gen_default(&G);T=0;SEQ=0;SPIN=0;DROP=0;
}
/* Start monitoring and breathe until the pattern is learned: no pause on the way. */
static void to_run(void){
    command(&M,"begin",SEQ);assert(M.stage==RUN);
    for(int i=0;i<4000&&!M.calibrated;i++){frame();assert(!M.fault);}
    assert(M.calibrated&&M.stage==RUN&&!M.fault);
    run(2);   /* one quality update with the learned figures */
}
/* Learned, pump stopped by hand and acknowledged: READY. */
static void to_ready(void){to_run();command(&M,"hold",SEQ);command(&M,"ack",SEQ);assert(M.stage==READY&&!M.fault);}
static int raised,advised,cleared,acked;static char last_kind[16];
static void hook(const char *what,const char *kind,int64_t seq,double t){
    (void)seq;(void)t;snprintf(last_kind,sizeof last_kind,"%s",kind);
    if(!strcmp(what,"raise"))raised++;else if(!strcmp(what,"advisory"))advised++;
    else if(!strcmp(what,"clear"))cleared++;else if(!strcmp(what,"ack"))acked++;
}
static int cmpd(const void *a,const void *b){double x=*(const double*)a,y=*(const double*)b;return (x>y)-(x<y);}

static double gain(double f){
    Chan c;memset(&c,0,sizeof c);double band,above,peak=0;
    for(int i=0;i<12000;i++){channel(&c,5+sin(2*PI_*f*i/FS),&band,&above);if(i>=8000&&fabs(band)>peak)peak=fabs(band);}
    return peak;
}

int main(void){
    init_filters();
    /* Band-pass 0.05-1.0 Hz, causal biquads. */
    assert(gain(0.2)>0.95&&gain(0.2)<1.03);
    assert(gain(0.5)>0.9&&gain(0.5)<1.03);
    assert(gain(0.01)<0.05);
    assert(gain(3.0)<0.15);
    puts("band-pass: 0.2 Hz passes, 0.01 Hz and 3 Hz rejected");

    /* Complementary filter. */
    {
        double zero[3]={0,0,0},bias[3]={0,2,0},flat[3]={0,0,1},p=0,r=0;
        memset(&est,0,sizeof est);mount_frame(0,flat,1);
        Imu v=board(20,0,0,0,zero,0,&G.seed);
        for(int i=0;i<500;i++)fuse(0,v,zero,0.01,&p,&r);
        assert(fabs(p-20)<0.01&&fabs(r)<0.01);
        memset(&est,0,sizeof est);mount_frame(0,flat,1);
        Imu b=board(20,0,0,0,bias,0,&G.seed);
        for(int i=0;i<1000;i++)fuse(0,b,zero,0.01,&p,&r);
        assert(p-20>1.8&&p-20<2.2);                    /* uncorrected 2 °/s bias: about 2° error (bias x tau) */
        memset(&est,0,sizeof est);mount_frame(0,flat,1);
        for(int i=0;i<1000;i++)fuse(0,b,bias,0.01,&p,&r);
        assert(fabs(p-20)<0.01);                       /* bias subtracted */
        memset(&est,0,sizeof est);mount_frame(0,flat,1);
        double worst=0;
        for(int i=0;i<300;i++){double th=10*i*0.01;Imu m=board(th,0,10,0,zero,0,&G.seed);fuse(0,m,zero,0.01,&p,&r);
            if(fabs(p-th)>worst)worst=fabs(p-th);}
        assert(worst<0.2);                             /* tracks a 10 °/s rotation */
        /* Upright board, chip facing forward: same tracking in the mount frame. */
        /* One axis at a time (combined Euler angles are not the mount-frame tilts). */
        double up[3]={0,1,0},w1=0,w2=0;
        for(int ax=0;ax<2;ax++){
            memset(&est,0,sizeof est);mount_frame(0,up,1);
            for(int i=0;i<300;i++){double th=10*i*0.01;
                Imu w=ax?board(0,th,0,10,zero,0,&G.seed):board(th,0,10,0,zero,0,&G.seed),m=w;
                m.y=w.z;m.z=-w.y;m.gy=w.gz;m.gz=-w.gy;fuse(0,m,zero,0.01,&p,&r);
                if(ax)w2=fmax(w2,fabs(r-th)+fabs(p));else w1=fmax(w1,fabs(p-th)+fabs(r));}
        }
        printf("upright tracking error: tilt 1 %.3f°, tilt 2 %.3f°\n",w1,w2);
        assert(w1<0.2&&w2<0.2);
        puts("fusion: converges to the accelerometer, bias removal matters, tracks rotation flat and upright");
    }

    /* Phase angle on generated waves (25 Hz, 5 s period). */
    {
        static double a[400],b[400],c[400],d[400];
        for(int i=0;i<375;i++){double w=2*PI_*i/125.0;a[i]=sin(w);b[i]=sin(w);c[i]=-sin(w);d[i]=sin(w-PI_/2);}
        assert(phase_angle(a,b,375,125)<5);
        assert(phase_angle(a,c,375,125)>175);
        double q=phase_angle(a,d,375,125);
        assert(q>80&&q<100);
        puts("phase angle: in step 0°, see-saw 180°, quarter lag 90°");
    }

    /* Monitoring starts at once; the pattern (the pitch-dominated direction) is learned from the first breaths. */
    fresh();to_run();
    printf("monitoring from 0 s; pattern learned at %.1f s (3 breaths at 12/min), no pause before\n",T-2);   /* to_run runs 2 s more */
    assert(T-2<21);
    assert(fabs(atan2(M.c.dir[0][1],M.c.dir[0][0])/D2R-11.3)<2);
    assert(fabs(M.c.amp[0]-1.6)<0.15&&fabs(M.c.amp[1]-3.0)<0.25);
    assert(fabs(M.c.rate-12)<0.6&&M.c.corr>0.8&&!M.c.flip);
    assert(M.q[0]==0&&M.q[1]==0);
    run(40);
    printf("gyro offsets after 1 min: A %.2f (true 1.20), B %.2f (true 1.10) °/s\n",M.bias[0][0],M.bias[1][2]);
    assert(fabs(M.bias[0][0]-1.2)<0.2&&fabs(M.bias[1][2]-1.1)<0.2&&!M.fault);
    puts("learned pattern: direction, amplitude, rate, gyro offsets, quality Good");

    /* APNEA works before the pattern is learned. */
    fresh();command(&M,"begin",SEQ);run(5);G.apnea=1;
    assert(run_until_fault(20)&&!strcmp(M.fault,"APNEA")&&!M.calibrated);
    {double early=M.fault_t-M.last_breath;
     assert(early>=10.0&&early<10.05);
     printf("apnea before learning: HOLD APNEA %.2f s after the last breath\n",early);}

    /* 12/min for 120 s: no hold; rate and phase sensible. */
    fresh();to_run();
    assert(!run_until_fault(120));
    assert(fabs(M.rate-12)<0.6);
    assert(M.phase>=5&&M.phase<=35);                   /* generated abdomen lags by 0.35 rad = 20° */
    assert(M.dose>0);
    puts("12/min for 120 s: no hold");

    /* Breathing stops: APNEA 10 s after the last completed breath. */
    fresh();to_run();run(60);G.apnea=1;
    assert(run_until_fault(30)&&!strcmp(M.fault,"APNEA"));
    double late=M.fault_t-M.last_breath;
    assert(late>=10.0&&late<10.05);
    printf("apnea: HOLD APNEA %.2f s after the last completed breath\n",late);

    /* See-saw breathing: OBSTRUCTION, not APNEA. */
    fresh();to_run();run(30);G.obstruct=1;double t0=T;
    assert(run_until_fault(30)&&!strcmp(M.fault,"OBSTRUCTION"));
    assert(M.phase>150||M.corr<-0.3);
    printf("see-saw: HOLD OBSTRUCTION %.1f s after onset\n",M.fault_t-t0);

    /* Slow breathing at 7/min: BRADYPNEA. At 6/min breaths are 10 s apart, exactly the apnea limit,
     * so either APNEA or BRADYPNEA may latch first. */
    fresh();to_run();G.slow=1;t0=T;
    assert(run_until_fault(60)&&!strcmp(M.fault,"BRADYPNEA"));
    printf("7/min: HOLD BRADYPNEA %.1f s after Start\n",M.fault_t-t0);
    fresh();to_run();G.slow_rate=6;G.slow=1;
    assert(run_until_fault(60)&&(!strcmp(M.fault,"BRADYPNEA")||!strcmp(M.fault,"APNEA")));

    /* Sensors on a desk (noise only): noise is never a breath, so APNEA at 10 s; nothing is learned, with the reason. */
    fresh();G.still=1;G.noise=0.004;command(&M,"begin",SEQ);
    assert(run_until_fault(15)&&!strcmp(M.fault,"APNEA")&&fabs(M.fault_t-10)<0.1);
    run(60);assert(!M.calibrated&&M.hint&&*M.hint);
    printf("noise only: HOLD APNEA at %.1f s, pattern not learned (%s)\n",M.fault_t,M.hint);

    /* B fitted upside-down in the breathing direction: polarity flips, learning passes. */
    fresh();G.amp[1]=-1.5;to_run();
    assert(M.c.flip&&M.c.corr>0.8);
    puts("polarity: B flipped so the calibration correlation is positive");

    /* Motion frames are excluded from breath detection; the apnea timer keeps running. */
    fresh();to_run();run(10);SPIN=120;
    assert(run_until_fault(20)&&!strcmp(M.fault,"APNEA"));
    assert(M.q[0]==2&&!strcmp(M.qr[0],"motion"));
    puts("motion: breaths not counted, APNEA still latches, quality Poor (motion)");

    /* Loose sensor: per-breath swing over 15°. */
    fresh();to_run();G.amp[0]=9;run(20);
    assert(M.q[0]==2&&!strncmp(M.qr[0],"loose",5));
    puts("quality: loose sensor flagged");

    /* Quality before calibration: no breathing -> Poor. */
    fresh();G.still=1;G.noise=0.004;run(15);
    assert(M.q[0]==2&&!strcmp(M.qr[0],"weak breathing signal"));
    puts("quality: no breathing signal is Poor");

    /* SENSOR latches while monitoring, also before learning; Acknowledge re-learns with the pump stopped. */
    fresh();to_run();run(5);DROP=1;frame();
    assert(M.fault&&!strcmp(M.fault,"SENSOR")&&M.event_at==SEQ);
    command(&M,"ack",SEQ);assert(!M.fault&&M.stage==READY&&!M.calibrated);
    fresh();command(&M,"begin",SEQ);run(3);DROP=1;frame();
    assert(M.fault&&!strcmp(M.fault,"SENSOR")&&!M.calibrated);
    puts("sensor: latches when monitoring (also before learning); acknowledge re-learns, pump stopped");

    /* Restart re-learns but never restarts a stopped pump, and is refused during a pause. */
    fresh();to_ready();command(&M,"reset",SEQ);assert(M.stage==READY&&!M.calibrated&&!M.fault);
    fresh();to_run();G.apnea=1;assert(run_until_fault(30));
    command(&M,"reset",SEQ);assert(M.fault&&!strcmp(M.refused,"acknowledge the pause first"));
    puts("restart: re-learns; never restarts a stopped or paused pump");

    /* Acknowledge then Resume: Resume waits for a fresh breath; calibration is kept. */
    fresh();to_run();run(20);G.apnea=1;assert(run_until_fault(30));
    command(&M,"arm",SEQ);assert(M.fault&&!strcmp(M.refused,"acknowledge the pause first"));
    command(&M,"ack",SEQ);assert(!M.fault&&M.stage==READY&&M.calibrated);
    command(&M,"arm",SEQ);assert(M.stage==READY&&!strcmp(M.refused,"no breath detected in the last 10 s"));
    G.apnea=0;
    for(int i=0;i<1500&&M.stage!=RUN;i++){frame();if(i%50==0)command(&M,"arm",SEQ);}
    assert(M.stage==RUN&&!M.fault);
    puts("acknowledge and resume: resume needs a breath in the last 10 s");

    /* DEADLINE and STALE latch; Acknowledge keeps the calibration. */
    fresh();to_run();
    {Pair in=synth(&G,0.01);in.dt=0.01;attach(&M,&in);Pose p=calculate(in);SEQ++;T+=0.01;
     evaluate(&M,&in,&p,SEQ,T,10000,3001,4000);}
    assert(!strcmp(M.fault,"DEADLINE")&&M.event_cost==3001);
    command(&M,"ack",SEQ);assert(M.stage==READY&&M.calibrated);
    fresh();to_run();
    {Pair in=synth(&G,0.01);in.dt=0.01;attach(&M,&in);Pose p=calculate(in);SEQ++;T+=0.01;
     evaluate(&M,&in,&p,SEQ,T,35001,100,3000);}
    assert(!strcmp(M.fault,"STALE"));
    puts("timing: DEADLINE and STALE latch");

    /* Start is refused while a sensor is Poor, with the reason. */
    fresh();to_ready();M.q[1]=2;command(&M,"arm",SEQ);
    assert(M.stage==READY&&!strcmp(M.refused,"a sensor's quality is Poor"));
    puts("start gating: refused while a sensor is Poor");

    /* Orientation is relative to the setup position: within 70° is fine, beyond or flipped is not. */
    {double z[3]={0,0,0},flat[3]={0,0,1},up[3]={0,1,0};Imu v;
     memset(&est,0,sizeof est);mount_frame(0,flat,1);
     v=board(60,0,0,0,z,0,&G.seed);assert(check(0,v,1)==0);
     v=board(75,0,0,0,z,0,&G.seed);assert(check(0,v,1)==2);
     v=board(0,180,0,0,z,0,&G.seed);assert(check(0,v,1)==2);
     v=(Imu){0,0,0,0,0,0};assert(check(0,v,1)==3);
     memset(&est,0,sizeof est);mount_frame(0,up,1);
     v=(Imu){0,1,0,0,0,0};assert(check(0,v,1)==0);
     v=(Imu){0,0.5,0.866,0,0,0};assert(check(0,v,1)==0);           /* 60° from upright */
     v=(Imu){0,0,1,0,0,0};assert(check(0,v,1)==2);                 /* laid flat: 90° move */
     puts("orientation: relative to setup, flat or upright; 60° accepted, 75°, 90° and flipped rejected");}

    /* Upright boards (chip facing forward): setup, calibration and 60 s of monitoring. */
    fresh();G.upright=1;to_run();
    assert(fabs(atan2(M.c.dir[0][1],M.c.dir[0][0])/D2R-11.3)<2&&M.c.corr>0.8);
    assert(!run_until_fault(60));
    assert(fabs(M.ref[0][1]-1)<0.05&&fabs(M.ref[0][2])<0.3);
    puts("upright mount: calibrates and monitors with no pause");

    /* A board moved over 70°: SENSOR; Acknowledge re-learns where it now sits; then Start. */
    fresh();to_run();run(5);G.upright=1;run(0.2);assert(M.fault&&!strcmp(M.fault,"SENSOR"));
    command(&M,"ack",SEQ);assert(M.stage==READY&&!M.calibrated);
    for(int i=0;i<4000&&!M.calibrated;i++)frame();
    assert(M.calibrated&&fabs(M.ref[0][1]-1)<0.05);
    run(2);command(&M,"arm",SEQ);assert(M.stage==RUN&&!M.fault);
    puts("moved sensor: SENSOR, then re-learned where it now sits");

    /* SHALLOW advisory: breaths at 40% of calibrated size for 10 s; the pump keeps running. */
    fresh();on_alert=hook;raised=advised=cleared=acked=0;to_run();run(20);G.shallow=1;
    t0=T;for(int i=0;i<3000&&!M.advisory;i++)frame();
    assert(M.advisory&&!strcmp(M.advisory,"SHALLOW")&&!M.fault&&M.stage==RUN&&advised==1);
    double after=T-t0;
    assert(after>=10&&after<20);
    G.shallow=0;for(int i=0;i<2000&&M.advisory;i++)frame();
    assert(!M.advisory&&cleared==1&&!M.fault);
    printf("shallow: advisory %.1f s after onset, pump kept running, cleared when breathing recovered\n",after);

    /* Alerts: one raise per latched pause, then the acknowledgement. */
    fresh();raised=acked=0;to_run();run(10);G.apnea=1;assert(run_until_fault(30));run(1);
    assert(raised==1&&!strcmp(last_kind,"APNEA"));
    command(&M,"ack",SEQ);assert(acked==1);on_alert=NULL;
    puts("alerts: one raise per pause, one acknowledgement");

    /* Notify-only mode: nothing pauses; a flat signal sends one low-priority notification that clears
     * when breathing returns, both before and after the pattern is learned. */
    notify_only=1;
    for(int learned=0;learned<2;learned++){
        fresh();on_alert=hook;raised=advised=cleared=acked=0;command(&M,"begin",SEQ);
        if(learned){for(int i=0;i<4000&&!M.calibrated;i++)frame();assert(M.calibrated);}
        run(5);G.apnea=1;
        double t0=M.last_breath;int i=0;
        for(;i<3000&&!M.advisory;i++)frame();
        assert(M.advisory&&!strcmp(M.advisory,"FLAT")&&advised==1&&!strcmp(last_kind,"FLAT")&&!M.fault&&M.stage==RUN);
        printf("notify mode%s: FLAT notification %.2f s after the last breath, pump never paused\n",learned?" (pattern learned)":"",M.t-t0);
        assert(M.t-t0>=FLAT_S&&M.t-t0<FLAT_S+0.1&&alarm_level("FLAT")==LVL_LOW);
        run(30);assert(advised==1&&!M.fault&&raised==0);                       /* one notification per flat spell */
        G.apnea=0;run(15);assert(!M.advisory&&cleared==1&&!M.fault);          /* clears when breathing returns */
    }
    fresh();on_alert=hook;raised=advised=cleared=acked=0;command(&M,"begin",SEQ);run(5);
    DROP=1;run(1);DROP=0;command(&M,"hold",SEQ);run(5);
    assert(!M.fault&&M.stage==RUN&&raised==0);                                /* sensor loss, stop: no pause */
    G.apnea=1;run(12);assert(M.advisory);
    assert(!strcmp(press(&M,SEQ),"acknowledge")&&acked==1&&!M.advisory);   /* bedside press acknowledges */
    run(20);assert(!M.advisory&&advised==1);                                  /* no repeat while still flat */
    puts("notify mode: sensor loss and stop never pause; one press acknowledges; no repeat in the same flat spell");
    on_alert=NULL;notify_only=0;

    /* Bedside button and LED. */
    {Bedside b;memset(&b,0,sizeof b);
     assert(!bedside_button(&b,1,0)&&!bedside_button(&b,1,50)&&!bedside_button(&b,1,5000)&&!b.stuck);  /* down at start: never a press */
     assert(!bedside_button(&b,1,10000)&&b.stuck&&!bedside_led(&b,LVL_OFF,10000,0));          /* 10 s down: stuck, LED keeps its pattern */
     assert(!bedside_button(&b,0,10050)&&!b.stuck);                                             /* released: armed, no longer stuck */
     memset(&b,0,sizeof b);bedside_button(&b,0,-50);
     assert(!bedside_button(&b,1,0)&&bedside_button(&b,1,50)&&!bedside_button(&b,1,100)&&!bedside_button(&b,1,900)); /* once per press */
     assert(!bedside_button(&b,0,950)&&!bedside_button(&b,1,1000)&&bedside_button(&b,1,1050));    /* next press counts again */
     assert(!bedside_button(&b,0,1100)&&!bedside_button(&b,1,1150)&&!bedside_button(&b,0,1170));  /* contact under 50 ms: nothing */
     assert(led_pattern(LVL_HIGH,0)&&!led_pattern(LVL_HIGH,300)&&led_pattern(LVL_HIGH,500));
     assert(led_pattern(LVL_MEDIUM,0)&&!led_pattern(LVL_MEDIUM,900)&&led_pattern(LVL_LOW,123));
     assert(led_pattern(LVL_MONITOR,0)&&!led_pattern(LVL_MONITOR,100)&&!led_pattern(LVL_OFF,0));
     assert(led_pattern(LVL_READY,0)&&led_pattern(LVL_READY,777));                              /* steady: press to start */
     memset(&b,0,sizeof b);bedside_button(&b,0,-50);bedside_button(&b,1,0);assert(bedside_led(&b,LVL_OFF,20,0));   /* on as it goes down */
     bedside_button(&b,1,50);bedside_button(&b,0,100);
     assert(bedside_led(&b,LVL_OFF,120,0)==0&&bedside_led(&b,LVL_OFF,210,0)==1);                /* flicker when counted */
     assert(bedside_led(&b,LVL_OFF,700,0)==0);
     assert(alarm_level("APNEA")==LVL_HIGH&&alarm_level("SHALLOW")==LVL_MEDIUM&&alarm_level("LINK")==LVL_MEDIUM&&alarm_level("MANUAL")==LVL_LOW);
     puts("bedside: one count per press, bounces under 50 ms ignored, held-at-start never counts, stuck after 10 s, LED patterns by priority");}

    /* One bedside press does the next step. */
    fresh();to_ready();
    assert(!strcmp(press(&M,SEQ),"start")&&M.stage==RUN);
    run(2);assert(!strcmp(press(&M,SEQ),"stop")&&M.fault&&!strcmp(M.fault,"MANUAL"));
    run(1);assert(!strcmp(press(&M,SEQ),"resume")&&M.stage==RUN&&!M.fault);
    G.apnea=1;assert(run_until_fault(30)&&!strcmp(M.fault,"APNEA"));
    assert(!strcmp(press(&M,SEQ),"acknowledge")&&!M.fault&&M.stage==READY);
    assert(!strcmp(press(&M,SEQ),"start refused: no breath detected in the last 10 s")&&M.stage==READY);
    G.apnea=0;run(20);assert(!strcmp(press(&M,SEQ),"start")&&M.stage==RUN);
    puts("press: start, stop, resume, acknowledge, refused start, start");

    /* Quickselect percentile matches a full sort. */
    {double v[257],w[257];unsigned sd=7;
     for(int i=0;i<257;i++)v[i]=w[i]=jitter(&sd);
     qsort(w,257,sizeof w[0],cmpd);
     assert(pctl(v,257,0.95)==w[(int)(0.95*256)]);
     memcpy(v,w,sizeof v);assert(pctl(v,257,0.5)==w[128]);
     puts("percentile: quickselect equals sort");}
    puts("Breath assertions passed");
    return 0;
}
