// Included after the C simulator's controller and measurement helpers.
static const char *recovery_name[]={
  "DRIVE","FALLEN","FLIP","SETTLE","LIFT","SWEEP","STAND","BALANCE","FAULT"
};
static double full_pitch(const Ctrl*c){
  double r[3][3];quat_matrix(c->d->qpos+3,r);
  return atan2(-r[2][0],r[2][2]);
}
static double hip_angle(const Ctrl*c,int k){
  return c->d->qpos[c->m->jnt_qposadr[c->id.hip[k]]];
}
static void recovery_enter(Ctrl*c,RecoveryStage stage){
  Recovery*r=&c->recovery;
  recovery_limits(c,stage!=REC_IDLE);
  r->pending=0;
  r->stage=stage;r->since=c->d->time;
  printf("# %.3f %s pitch %.1f hips %.2f %.2f\n",r->since,recovery_name[stage],
         full_pitch(c)*57.29578,hip_angle(c,0),hip_angle(c,1));
  if(stage==REC_FLIP){
    // At +/-pi the pitch sign is ambiguous. Sweep toward the free side.
    double p=full_pitch(c);
    r->sign=(fabs(p)>3.0 || p<0)?-1:1;
  }
  for(int k=0;k<2;k++){
    double q=hip_angle(c,k),local=wrap(q-HIP_VERTICAL);
    if(stage==REC_LIFT){
      r->front[k]=local<-.15;
      r->goal[k]=r->front[k]?q-mjPI-local:q;
    }else if(stage==REC_SWEEP){
      double delta=wrap(mjPI/2-local);
      if(r->front[k] && delta>0)delta-=2*mjPI;
      r->goal[k]=q+delta;
    }
  }
  if(stage==REC_BALANCE){
    Meas q;measure(c,&q);
    c->pos=c->pos_i=0;c->target_yaw=q.yaw;c->derivative_valid=0;
    pid_reset(&c->anti);
    for(int k=0;k<2;k++)pid_reset(&c->length_pid[k]);
    set_leg_target(c,.150);
  }
}
// Only the test fixture changes qpos. The recovery controller never does.
static void fall_demo(Ctrl*c,double degrees,int asymmetric){
  c->drive_leg=.150;set_leg_target(c,.150);reset(c);
  double half=degrees*mjPI/360;
  c->d->qpos[2]=.4;c->d->qpos[3]=cos(half);c->d->qpos[5]=sin(half);
  for(int k=0;k<2;k++)
    c->d->qpos[c->m->jnt_qposadr[c->id.hip[k]]]=(asymmetric && k)?.4:-1.2;
  mj_forward(c->m,c->d);
  recovery_enter(c,REC_DOWN);
}
static void recover_start(Ctrl*c){
  Recovery*r=&c->recovery;
  if(r->stage!=REC_IDLE && r->stage!=REC_DOWN && r->stage!=REC_FAULT)return;
  if(r->stage==REC_DOWN && c->d->time-r->since<1){r->pending=1;return;}
  Meas q;measure(c,&q);
  memset(r,0,sizeof *r);memset(&c->jump,0,sizeof c->jump);
  c->drive_leg=.150;c->rear_pose_active=0;
  c->speed=c->turn_rate=c->target_speed=c->pos=c->pos_i=0;
  r->start=c->d->time;r->length=clip(.5*(q.len[0]+q.len[1]),.150,.30);
  double pitch=full_pitch(c);r->sign=pitch>=0?1:-1;
  for(int k=0;k<2;k++)r->ref[k]=hip_angle(c,k);
  int upright=fabs(pitch)<.35 && fabs(q.roll)<.35 && fabs(q.theta[0])<.4 && fabs(q.theta[1])<.4;
  recovery_enter(c,upright?REC_BALANCE:(fabs(pitch)>mjPI/2?REC_FLIP:REC_LIFT));
}
static int recovery_step(Ctrl*c,const Meas*q){
  Recovery*r=&c->recovery;
  double now=c->d->time,p=full_pitch(c),dt=c->dt;
  c->target_speed=c->speed=c->turn_rate=0;c->rear_pose_active=0;
  if(r->pending && now-r->since>=1)recover_start(c);
  int down=r->stage==REC_DOWN || r->stage==REC_FAULT;
  if(!down){
    int reached=1,stable=fabs(p)<.2 && fabs(q->roll)<.2,ready=stable;
    for(int k=0;k<2;k++){
      reached &= fabs(hip_angle(c,k)-r->goal[k])<.12;
      stable &= fabs(q->theta[k])<.20 && fabs(c->d->qvel[c->m->jnt_dofadr[c->id.hip[k]]])<.6;
      ready &= fabs(q->theta[k])<.25 && fabs(q->len[k]-.15)<.02;
    }
    if(now-r->start>45){recovery_enter(c,REC_FAULT);down=1;}
    else if(fabs(p)>mjPI/2+.08 && r->stage!=REC_FLIP && r->stage!=REC_SETTLE)
      recovery_enter(c,REC_FLIP);
    else if(r->stage==REC_FLIP && fabs(p)<1.2)recovery_enter(c,REC_SETTLE);
    else if(r->stage==REC_SETTLE && fabs(p)<.35)recovery_enter(c,REC_LIFT);
    else if((r->stage==REC_LIFT || r->stage==REC_SWEEP) && reached && now-r->since>.2)
      recovery_enter(c,r->stage==REC_LIFT?REC_SWEEP:REC_STAND);
    else if(r->stage==REC_STAND && stable)recovery_enter(c,REC_BALANCE);
    if(r->stage==REC_BALANCE){
      if(now-r->since>.8 && ready)recovery_enter(c,REC_IDLE);
      return 0;
    }
  }
  double length=r->stage<=REC_LIFT?.30:.150;
  r->length+=clip(length-r->length,-.06*dt,.06*dt);
  for(int k=0;k<2;k++){
    int hip=c->id.hip[k],slide=c->m->jnt_dofadr[c->id.slide[k]];
    double angle=hip_angle(c,k),v=c->d->qvel[c->m->jnt_dofadr[hip]];
    double target=r->goal[k];
    if(r->stage==REC_FLIP)target=r->ref[k]+r->sign*.6*dt;
    if(r->stage==REC_SETTLE || r->stage==REC_STAND){
      double rear=(r->stage==REC_SETTLE?.30:.08)*r->sign;
      target=angle+wrap(HIP_VERTICAL-p+rear-angle);
    }
    r->ref[k]+=clip(target-r->ref[k],-.6*dt,.6*dt);
    double torque=clip(30*(r->ref[k]-angle)-4*v,-20,20);
    if(fabs(v)>1.5 && torque*v>0)torque=-copysign(fmin(20,6*(fabs(v)-1.5)),v);
    double l=q->len[k],spring=450*.125*l/sqrt(LEG_COMP_P0_M2+LEG_COMP_P1*l*l);
    double force=clip(1800*(r->length-l)-60*c->d->qvel[slide]+50,-100,200);
    r->hip[k]+=clip(torque-r->hip[k],-400*dt,400*dt);
    r->force[k]+=clip(force-r->force[k],-400*dt,400*dt);
    double tp=down?0:r->hip[k];
    double j=.21*sin(acos(clip((.21*.21+l*l-.25*.25)/(.42*l),-1,1)))*l*l/(l*l+.25*.25-.21*.21);
    double cap=fmin(400,(40-.5*fabs(tp))/fmax(j,1e-6));
    double motor=down?0:clip(r->force[k]-spring,-cap,cap);
    c->spring_force[k]=c->d->qfrc_applied[slide]=spring;
    c->tp_cmd[k]=c->d->ctrl[c->id.ahip[k]]=tp;
    c->leg_force_cmd[k]=c->d->ctrl[c->id.aleg[k]]=motor;
    c->d->ctrl[c->id.awheel[k]]=0;
    c->joint_nm[k][0]=.5*tp-j*motor;c->joint_nm[k][1]=.5*tp+j*motor;
    c->u[k]=0;c->u[k+2]=(float)tp;
  }
  return 1;
}
