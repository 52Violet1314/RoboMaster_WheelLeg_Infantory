// Offline MuJoCo test. Reuse the C simulator controller without changing its J test.
#define main baseline_sim_main
#include "wheelleg_sim.c"
#undef main

typedef struct {
    double q[128],time,len,fn,tau,rise,peak;
    const char *stage;
} JumpFrame;
static JumpFrame frames[2100];
static int count,preview;

static void replay(Ctrl *c){
    Gui g={0};g.running=1;g.camera_azimuth=130;g.camera_elevation=-14;g.camera_distance=1.8;g.ctrl=c;g_gui=&g;
    if(!open_window(&g))exit(4);
    SetWindowTextA(g.hwnd,"WheelLeg | MuJoCo C | 25 kg active jump | 0.5x replay");
    mjvCamera cam;mjv_defaultCamera(&cam);
    mjvOption opt;mjv_defaultOption(&opt);
    mjvScene scene;mjv_defaultScene(&scene);mjv_makeScene(c->m,&scene,3000);
    mjrContext con;mjr_defaultContext(&con);mjr_makeContext(c->m,&con,mjFONTSCALE_150);
    double last=wall_time(),time=0;
    while(g.running){
        MSG msg;
        while(PeekMessage(&msg,NULL,0,0,PM_REMOVE)){
            if(msg.message==WM_KEYDOWN){
                if(msg.wParam=='R'||msg.wParam=='J'){time=0;g.paused=0;continue;}
                if(msg.wParam!=VK_SPACE && msg.wParam!=VK_ESCAPE && msg.wParam!='C')continue;
            }
            TranslateMessage(&msg);DispatchMessage(&msg);
        }
        if(!g.running)break;
        double now=wall_time();
        if(!g.paused)time=fmod(time+.5*(now-last),count*c->dt);
        last=now;
        JumpFrame *f=&frames[(int)(time/c->dt)%count];
        mju_copy(c->d->qpos,f->q,c->m->nq);
        mj_forward(c->m,c->d);update_linkage_visual(c);mj_forward(c->m,c->d);
        cam.azimuth=g.camera_azimuth;cam.elevation=g.camera_elevation;cam.distance=g.camera_distance;
        cam.lookat[0]=1.25;cam.lookat[1]=6.75;cam.lookat[2]=.34;
        RECT r;GetClientRect(g.hwnd,&r);mjrRect full={0,0,r.right,r.bottom};
        mjv_updateScene(c->m,c->d,&opt,NULL,&cam,mjCAT_ALL,&scene);mjr_render(full,&scene,&con);
        char info[512];
        snprintf(info,sizeof info,"25 kg   |   350 N strut / leg   |   Fn target 265 N / wheel\n%s   %.3f s   %s\nLeg %.1f mm   |   Mean contact %.1f N\nMax joint %.2f Nm   |   COM rise %.1f mm   |   Peak %.1f mm",g.paused?"PAUSED":"REPLAY 0.5x",f->time,f->stage,f->len,f->fn,f->tau,f->rise,f->peak);
        mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,full,info,NULL,&con);
        mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMLEFT,full,"Space pause    J replay    Mouse rotate / zoom    Esc exit",NULL,&con);
        SwapBuffers(g.dc);Sleep(g.paused?40:12);
    }
    mjr_freeContext(&con);mjv_freeScene(&scene);close_window(&g);g_gui=NULL;
}
static void run_jump(mjModel *m,int constant,double target,double limit){
    mjData *d=mj_makeData(m);
    static Ctrl c;
    if(!init(&c,m,d,.140,0)) exit(2);
    char path[128];
    snprintf(path,sizeof path,"build_msvc/jump_%s_%.1f_%.1f.csv",constant?"350":"fit",target,limit);
    FILE *out=fopen(path,"w");
    if(!out)exit(3);
    fprintf(out,"time,phase,com_z,legL,legR,FnL,FnR,torqueMax,air_est,pitch_rad,wheelL_z,wheelR_z\n");
    double peak=0,off=-1,on=-1,z0=0,top=0,maxT=0,maxL=0,minL=1,air=-1,stop=0,clearance=0;
    int phase=0;
    double sum=0,n=0,rest=0;
    while(d->time<2.0){
        double t=d->time;
        mj_forward(m,d);
        Meas q;measure(&c,&q);
        double L=fmax(q.len[0],q.len[1]);
        if(t>=.6){maxL=fmax(maxL,L);minL=fmin(minL,fmin(q.len[0],q.len[1]));}
        if(!phase && t>=.6) phase=1;
        if(phase==1 && (L>=.329 || t>=1.0 || ground_detection_airborne(&c.ground_detector))){
            phase=2;stop=t;set_leg_target(&c,.270);
        }
        update_derivatives(&c,&q);state(&c,&q);control(&c,&q);
        double tau=0;
        for(int k=0;k<2;k++){
            double l=q.len[k],s=sqrt(.031751562+.125*l*l);
            double spring=constant?350*.125*l/s:c.spring_force[k];
            double total=c.leg_force_cmd[k]+c.spring_force[k];
            int dof=m->jnt_dofadr[c.id.slide[k]];
            if(phase==1) total=target-m->body_mass[c.id.bwheel[k]]*G+40*d->qvel[dof];
            if(phase==2 && on>=0 && t-on<.20) total+=80*fmax(0,-d->qvel[dof]);
            if(phase==2 && on<0){
                d->ctrl[c.id.awheel[k]]=0;
                d->ctrl[c.id.ahip[k]]=clip(c.tp_cmd[k],-HIP_LIMIT,HIP_LIMIT);
                c.tp_cmd[k]=d->ctrl[c.id.ahip[k]];
                c.pos_i=0;
            }
            double a=.21,b=.25,j=a*sin(acos(clip((a*a+l*l-b*b)/(2*a*l),-1,1)))*l*l/(l*l+b*b-a*a);
            double reserve=.5*fabs(c.tp_cmd[k]),cap=(limit-reserve)/j;
            double motor=clip(total-spring,-cap,cap);
            tau=fmax(tau,j*fabs(motor)+reserve);
            c.leg_force_cmd[k]=d->ctrl[c.id.aleg[k]]=motor;
            c.spring_force[k]=d->qfrc_applied[dof]=spring;
        }
        mj_forward(m,d);update_ground_detection(&c,&q);
        double z=d->subtree_com[2],fn=.5*(c.contact_fn[0]+c.contact_fn[1]);
        double wl=d->geom_xpos[3*c.id.gwheel[0]+2],wr=d->geom_xpos[3*c.id.gwheel[1]+2];
        if(!phase)rest=fmin(wl,wr);
        if(phase==1){sum+=fn;n++;}
        if(phase && fn<.01 && off<0){off=t;z0=z;top=z;}
        if(phase && air<0 && ground_detection_airborne(&c.ground_detector))air=t;
        if(off>=0 && on<0){
            top=fmax(top,z);clearance=fmax(clearance,fmin(wl,wr)-rest);
            if(fn>1)on=t;
        }
        maxT=fmax(maxT,tau);
        fprintf(out,"%.4f,%d,%.6f,%.6f,%.6f,%.2f,%.2f,%.3f,%d,%.5f,%.5f,%.5f\n",t,phase,z,q.len[0],q.len[1],c.contact_fn[0],c.contact_fn[1],tau,ground_detection_airborne(&c.ground_detector),q.pitch,wl,wr);
        peak=fmax(peak,fabs(q.pitch));
        if(preview && count<2100){
            JumpFrame *f=&frames[count++];
            mju_copy(f->q,d->qpos,m->nq);
            f->time=t;f->len=L*1000;f->fn=fn;f->tau=tau;
            f->rise=off<0 || on>=0?0:(z-z0)*1000;f->peak=(top-z0)*1000;
            f->stage=!phase?"READY":phase==1?"PUSH":on<0?"FLIGHT":"LAND / RECOVER";
        }
        mj_step(m,d);
    }
    printf("%s meanFn %.1f stop %.3f off %.3f detector %.3f on %.3f rise %.1f clearance %.1f torque %.2f length %.1f..%.1f pitchMax %.2f deg\n",path,sum/n,stop,off,air,on,1000*(top-z0),1000*clearance,maxT,minL*1000,maxL*1000,peak*57.296);
    fclose(out);if(preview)replay(&c);mj_deleteData(d);
}
int main(int argc,char **argv){
    char err[1024]={0};
    mjModel *m=mj_loadXML("../wheelbipe_lqr.xml",NULL,err,sizeof err);
    if(!m){puts(err);return 1;}
    int base=mj_name2id(m,mjOBJ_BODY,"base_link");
    m->body_mass[base]+=25-mj_getTotalmass(m);
    Ids id;if(!ids(m,&id))return 2;
    for(int k=0;k<2;k++){
        int i=id.aleg[k];
        m->actuator_ctrlrange[2*i]=-400;m->actuator_ctrlrange[2*i+1]=400;
    }
    mjData *tmp=mj_makeData(m);mj_setConst(m,tmp);mj_deleteData(tmp);
    preview=argc>1 && !strcmp(argv[1],"--gui");
    if(preview && m->nq>128)return 5;
    if(preview)run_jump(m,1,265,40);
    else for(int k=0;k<2;k++){
        run_jump(m,k,251.704,20.5);
        run_jump(m,k,251.704,40);
        run_jump(m,k,265,40);
        run_jump(m,k,330,40);
    }
    mj_deleteModel(m);return 0;
}



