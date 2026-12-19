// Offline sensitivity study. Run from c_sim. Uses the same tick as --gui.
#define main original_main
#include "wheelleg_hil.c"
#undef main

static void compare(mjModel *m, double damping, double tuck) {
    mjData *d=mj_makeData(m);
    static Ctrl c;
    if(!d || !init(&c,m,d,.270,0)) exit(2);
    c.active_model=1; c.drive_leg=.270;
    double start=0,body=0,top=0,clear=0,loss=0,work=0,shortest=1,longest=0;
    int asked=0;
    while(d->time<3.3){
        if(!asked && d->time>=1){request_jump(&c);asked=1;}
        if(c.jump.stage==FLIGHT && tuck!=.140){
            double target=d->time-c.jump.since<.26?tuck:.270;
            if(c.target_len!=target)set_leg_target(&c,target);
        }
        for(int k=0;k<2;k++)
            m->dof_damping[m->jnt_dofadr[c.id.slide[k]]]=damping;
        double z=d->qpos[2],vel[2];
        for(int k=0;k<2;k++)vel[k]=d->qvel[m->jnt_dofadr[c.id.slide[k]]];
        tick(&c);
        if(c.jump.stage==PUSH){
            if(!start){start=d->subtree_com[2];body=z;}
            for(int k=0;k<2;k++){
                loss+=m->dof_damping[m->jnt_dofadr[c.id.slide[k]]]*vel[k]*vel[k]*c.dt;
                work+=(c.leg_force_cmd[k]+c.spring_force[k])*vel[k]*c.dt;
            }
        }
        if(c.jump.stage==FLIGHT){
            top=fmax(top,z);
            double gap=1;
            for(int k=0;k<2;k++){
                int id=c.id.gwheel[k];
                double axis=d->geom_xmat[9*id+8];
                double bottom=d->geom_xpos[3*id+2]-.06*sqrt(fmax(0,1-axis*axis))-.022*fabs(axis);
                gap=fmin(gap,bottom-.010); // arena_h010_00
                shortest=fmin(shortest,c.last_len[k]);longest=fmax(longest,c.last_len[k]);
            }
            clear=fmax(clear,gap);
        }
    }
    printf("case b%.0f tuck%.0f rise%.1f comTotal%.1f body%.1f wheel%.1f work%.1f loss%.1f airLeg%.1f..%.1f\n",damping,1000*tuck,1000*c.jump.rise,1000*(c.jump.takeoff_z+c.jump.rise-start),1000*(top-body),1000*clear,work,loss,1000*shortest,1000*longest);
    mj_deleteData(d);
}
int main(int argc,char**argv){
    char err[1024]={0};
    mjModel *m=mj_loadXML("../wheelbipe_lqr.xml",NULL,err,sizeof err);
    if(!m){puts(err);return 1;}
    Ids id;if(!ids(m,&id))return 2;
    m->body_mass[mj_name2id(m,mjOBJ_BODY,"base_link")]+=25-mj_getTotalmass(m);
    for(int k=0;k<2;k++){
        int a=id.aleg[k];
        m->actuator_ctrlrange[2*a]=-400;m->actuator_ctrlrange[2*a+1]=400;
    }
    mjData *tmp=mj_makeData(m);mj_setConst(m,tmp);mj_deleteData(tmp);
    compare(m,argc>1?atof(argv[1]):5,argc>2?atof(argv[2]):.140);
    mj_deleteModel(m);return 0;
}

