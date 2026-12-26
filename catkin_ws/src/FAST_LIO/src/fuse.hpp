#pragma once
namespace lab {
// Additional prior noise for directions without current LiDAR support.
static void adaptive_prior(double dt){
  if(!schur||!has_prev_degen_state||latest_min_weight_t>.85)return;
  auto x=kf.get_x(); auto P=kf.get_P();
  const M Q=M::Identity()-latest_D_t;
  const V a=alpha*Q*(x.rot*ema_acc_res_body);
  x.pos+=.5*dt*dt*a;x.vel+=dt*a;
  P.block<3,3>(12,12)+=Q*dt*(.0001+.0004*(1-alpha));
  kf.change_x(x);kf.change_P(P);
}
// Scalar ESKF update with cross-covariances. Noise is supplied in m/s.
static void speed_update(double observation,double sig,int source){
  auto x=kf.get_x();auto P=kf.get_P();
  const M R=x.rot.toRotationMatrix();
  const V v=R.transpose()*V(x.vel);
  const double residual=observation-v.x();
  Eigen::Matrix<double,1,23> H=Eigen::Matrix<double,1,23>::Zero();
  H.block<1,3>(0,12)=R.col(0).transpose();
  H.block<1,3>(0,3)=V::UnitX().cross(v).transpose();
  Eigen::VectorXd p=P*H.transpose();
  const double s=H.dot(p)+sig*sig;
  if(s<1e-12)return;
  Eigen::Matrix<double,23,1> dx=p*(residual/s);
  x.boxplus(dx);
  P.noalias()-=(p*p.transpose())/s;
  kf.change_P(P);kf.change_x(x);
  state_point=x; fused=source;
}

static void correct_speed(double t,double dt,const MeasureGroup &meas){
  fused=0;
  if(!wheel && !inertial)return;
  const M R=state_point.rot.toRotationMatrix();
  const V v=R.transpose()*V(state_point.vel);
  // A short-horizon, level-ground longitudinal process prior. Integrate changes
  // of speed only, using acceleration along the chassis. Forget the anchor on
  // turns, floor loss or IMU gaps. Never assumes a particular cruising speed.
  bool allow=false;bool skip_vehicle=false;
  if(inertial){
    dv=gyro_z=imu_dt=0;
    bool gap=false;
    for(auto &m:meas.imu){
      const double ts=m->header.stamp.toSec();
      const double ds=ts-last_acc_t;
      if(ds>0 && ds<.03){
        double ax_kin = m->linear_acceleration.x;
        if (x_any) {
          const V g_w(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
          if (g_w.head<2>().norm() >= 0.15) {
            ax_kin += (R.transpose() * g_w).x();
          }
        }
        dv+=ax_kin*ds;
        gyro_z+=m->angular_velocity.z*ds;
        imu_dt+=ds;
      }else gap=true;
      last_acc_t=ts;
    }
    skip_vehicle=gap;
    accel=dv/std::max(.001,imu_dt);omega=gyro_z/std::max(.001,imu_dt);
    const bool straight=plane.ok&&!gap&&imu_dt>.04&&fabs(omega)<.075&&fabs(plane.normal.x())<.01;
    const bool weak_axis=std::abs(latest_degen_dir.dot(R.col(0)))>.92 && current_ratio<opt("LIO_HOLD",.22);
    if(!straight||!initialized){
      raw_speed=v.x();steady_time=0;initialized=straight?1:0;
    } else {
      steady_time+=dt;
      if(mode!="CV" && fabs(accel)>.014)raw_speed+=dv;
      if(!weak_axis || steady_time<1.0)raw_speed=.72*raw_speed+.28*v.x();
      allow=weak_axis&&steady_time>.5;
    }
  }
  if(mode=="ALWAYS"||mode=="UNGATED"){
    static bool init=false;static double u=0;
    if(!init || (mode=="UNGATED" && (!plane.ok||imu_dt<.04||fabs(omega)>.075)))u=v.x();
    else if(fabs(accel)>.014)u+=dv;
    init=true;
    if(!allow)u=.72*u+.28*v.x();
    raw_speed=u;allow=(mode=="ALWAYS" || (plane.ok&&fabs(omega)<.075&&imu_dt>.04));
  }
  if(refined && skip_vehicle){tracker.gap_reset();allow=false;}
  else if(refined && !axes.stable){
    // An unconfirmed start cannot establish the structural frame.
    // Keep the ordinary LIO correction, and permit independent encoder data.
    tracker.gap_reset();allow=false;
  }else if(plus) tracker.refine(t,dt,R,v,allow,meas);
  if(wheel){
    double sum=0;int n=0;double last=-1;
    for(auto &p:speeds)if(p.first<=t+1e-8 && p.first>t-std::min(.08,dt)){
       sum+=p.second;++n;last=p.first;
    }
    if(n && t-last<=.046) {
      const double raw=sum/n + (((pluswheel||mode=="W2") && fabs(accel)<2.) ? .035*accel : 0.);
      if(refined){
        if(tracker.fit<.004 && tracker.quiet>1.55 && fabs(raw)>.4 && fabs(raw*scale-tracker.geo)<.08)
          scale=std::max(.85,std::min(1.15,.97*scale+.03*tracker.geo/raw));
      }else if(latest_min_weight_t>.88 && fabs(raw)>.55 && fabs(v.x()-raw*scale)<.09 && fabs(raw-last_speed)<.04)
        scale=std::max(.85,std::min(1.15,.98*scale+.02*v.x()/raw));
      last_speed=raw;
      double residual=scale*raw-v.x();
      if(fabs(residual)<((pluswheel||mode=="W2")?.18:.40) && (!allow || fabs(raw*scale-raw_speed)<.23)){
        const double sig=opt("LIO_WHEEL_STD",.012)*(1.+std::min(25.,pow(residual/.065,2)))*(1+3*latest_min_weight_t);
        speed_update(scale*raw,sig,1);
        return;
      }
    }
  }
  if(allow && fabs(raw_speed-v.x())<(temporal?2.4:.6)){
    if(plus && mode!="G12"){
      tracker.blend(t,dt,raw_speed,v.x(),R);
      return;
    }
    const double sig=opt("LIO_MOTION_STD",.009)*(1.+.01*std::min(50.,age)+.6*std::min(1.,fabs(accel)));
    speed_update(raw_speed,sig,2);
  }
}
} //lab
