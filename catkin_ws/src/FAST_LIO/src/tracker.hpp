#pragma once
// Online, local, rectilinear scenes. No world coordinates, map, commanded
// speeds, IMU quaternion or ground truth are supplied to this module.
#include <sstream>
namespace lab {
struct AxialTracker {
  // Inter-frame range differences stay usable if a stale map anchor was lost.
  // Work on the sensor-side plane sequence, with no absolute position prior.
  struct Surface{double range,lo,hi,span;int life;};
  std::vector<Surface> frame[2];
  double flow[2]={},flow_w[2]={},last_frame[2]={},rel_vel=0;
  int flow_hits=0;
  void pairwise(int k,std::vector<Surface>&now,double t){
    auto &old=frame[k];
    double dt=t-last_frame[k];
    double num=0,den=0;
    if(dt>.04&&dt<.16)for(auto &z:now){
      int j=-1;double best=.36;
      for(int i=0;i<int(old.size());i++){
        double diff=fabs(z.range-old[i].range);
        double overlap=std::min(z.hi,old[i].hi)-std::max(z.lo,old[i].lo);
        if(diff<best&&overlap>1.3){j=i;best=diff;}
      }
      if(j<0)continue;
      const Surface &prev=old[j];
      z.life=prev.life+1;
      if(z.life<5)continue;
      double u=(prev.range-z.range)/dt;
      const double w=std::min(1.,std::min(prev.span,z.span)/100.);
      num+=w*u;den+=w;
    }
    old.swap(now);last_frame[k]=t;
    flow[k]=num/std::max(den,1e-9);flow_w[k]=den;
  }
  struct Hit { double t,r; };
  struct Track {
    double world,last,low,high; int count;
    std::deque<Hit> history;
  };
  std::vector<Track> tracks[2];
  double dx[2]={}, quality[2]={}, geo=0, fit=1, plateau=0, memory=0, quiet=0, still=0;
  double last_plateau=-1, last_observation=-1;
  int n[2]={}, hits=0, sign=0, ax=-1;
  double bias=0,velocity=0,coast=0,last_turn=0,bc=0,weak_secs=0;
  double cruise_ref[3]={},refs[3]={},last_u=0;
  bool valid=false;
  struct CrossSample {
    double t,y,s,v;
  };
  std::deque<CrossSample> lane;
  double cross_delta=0,exposure=0,prev_time=0;
  int lateral=-1,cross_hits=0;
  V prev_pos=V::Zero(),prev_vel=V::Zero();
  std::string fields() const {
    std::ostringstream out;out<<","<<n[0]<<","<<n[1]<<","<<dx[0]<<","<<dx[1]<<","<<geo<<","<<fit<<","<<plateau<<","<<memory<<","<<hits<<","<<bias<<","<<weak_secs<<","<<cross_delta<<","<<exposure<<","<<cross_hits<<","<<flow_hits<<","<<rel_vel;return out.str();
  }
  double target[2]={};
  bool wallrow(int k)const{return range_rows&&n[k]>0&&quality[k]>.115&&fabs(dx[k])<.065;}
  template<class State,class Obs>void append(const State &s,Obs&o){
    for(int k=0;k<2;k++){
      if(!wallrow(k)) continue;
      const double q=opt("PL_WEIGHT",24.)*std::min(1.,sqrt(quality[k]))/(1.+pow(dx[k]/.035,2));
      int i=o.h.rows();o.h_x.conservativeResize(i+1,12);o.h.conservativeResize(i+1);
      o.h_x.row(i).setZero();o.h_x(i,k)=q;o.h(i)=q*(target[k]-s.pos(k));
    }
  }
  // Least-squares slope over a recent, single wall track. The offset of the
  // landmark cancels; only relative motion enters the velocity estimate.
  void slope(const Track &h,int k) {
    if(k!=ax || h.history.size()<9) return;
    double t0=h.history.back().t,span=t0-h.history.front().t;
    if(span<.78)return;
    double x=0,y=0,xx=0,xy=0,yy=0,c=0;
    for(auto &m:h.history){
      double t=m.t-t0;x+=t;y+=m.r;xx+=t*t;xy+=t*m.r;yy+=m.r*m.r;c++;
    }
    double s=(xy-x*y/c)/(xx-x*x/c);
    double rms=sqrt(std::max(0.,(yy-y*y/c-s*s*(xx-x*x/c))/c));
    if(rms<.011 && rms<fit && fabs(s)<5){
      geo=-s*sign;fit=rms;
    }
  }
  struct Sample{double r,l;};
  void find(const std::vector<Sample>&p,int k,double pos,double other,double t){
    std::vector<Surface> surfaces;
    auto &db=tracks[k];
    db.erase(std::remove_if(db.begin(),db.end(),[&](const Track&h){return t-h.last>30.;}),db.end());
    // Dual-bin peak search, then trim the tails and reject intersecting edges.
    const int K=1004,C=502;
    int hist[K]={};
    for(auto &v:p)hist[C+int(floor(10*v.r))]++;
    std::vector<std::pair<int,int>> peaks;
    for(int i=2;i<K-2;i++){
      int weight=hist[i]+hist[i-1];
      if(weight<14||abs(i-C)<6||hist[i]<hist[i-2]||hist[i-1]<=hist[i+1]) continue;
      peaks.emplace_back(weight,i);
    }
    std::sort(peaks.rbegin(),peaks.rend());
    int kept=0;double sum=0,q=0;
    for(auto peak:peaks){
      if(++kept>14)break;
      double r=(peak.second-C)*.1;
      double a=0,b=0,s=0,l=0,ll=0,lo=0,hi=0;
      for(int it=0;it<2;it++){
        a=b=s=l=ll=0;lo=100.;hi=-100.;
        for(auto &v:p){
          if(fabs(v.r-r)>(it?.060:.100))continue;
          a+=v.r;b+=v.r*v.r;s++;l+=v.l;ll+=v.l*v.l;
          lo=std::min(lo,v.l);hi=std::max(hi,v.l);
        }
        if(s<13)break;
        r=a/s;
      }
      if(s<13||b/s-r*r>.00096||ll/s-l*l/(s*s)<.28||hi-lo<1.7)continue;
      // False modes from lidar beams intersecting long side walls have zero
      // tangential diversity or change rapidly; insist on multi-frame support.
      if(clean){
        // A pair of side walls may yield a spurious range peak. Require
        // distributed in-plane support and reject angularly grazing views.
        bool cells[100]={};int occ=0;
        for(auto &z:p){
          if(fabs(z.r-r)>.055) continue;
          int j=std::min(99,std::max(0,int((z.l-lo)*4)));
          if(!cells[j]){cells[j]=true;occ++;}
        }
        if(occ<6||fabs(l/s)>1.5*fabs(r)+1.) continue;
      }
      if(temporal)surfaces.push_back({r,lo,hi,s,1});
      lo+=other;hi+=other;
      int j=-1;double best=clean?.072:.155;
      for(int i=0;i<int(db.size());i++){
        auto &h=db[i];double e=fabs(h.world-r-pos);
        if(e<best&&std::min(h.high,hi)-std::max(h.low,lo)>.75){best=e;j=i;}
      }
      if(j<0){
        Track h{r+pos,t,lo,hi,1,{}}; h.history.push_back({t,r});
        db.push_back(h);continue;
      }
      Track &h=db[j];if(h.last==t)continue;
      double error=h.world-r-pos;
      if(t-h.last>.24)h.history.clear();
      h.history.push_back({t,r});h.last=t;
      while(t-h.history.front().t>1.65)h.history.pop_front();
      h.low=std::min(h.low,lo);h.high=std::max(h.high,hi);
      if(++h.count<=4)h.world-=error/h.count;
      if(h.history.size()<4)continue;
      if(clean&&h.count<10 && fabs(error)>.025) {h.world-=.28*error;continue;}
      slope(h,k);
      const double w=std::min(1.,s/120.)/(1.+pow(error/.065,2));
      n[k]++;sum+=w*error;q+=w;
    }
    if(temporal)pairwise(k,surfaces,t);
    dx[k]=sum/std::max(1e-9,q);quality[k]=q;
  }
  template<class Cloud>void observe(const Cloud&raw,double t,double dt){
    cross_delta=exposure=memory=0; n[0]=n[1]=0;dx[0]=dx[1]=0;quality[0]=quality[1]=0;geo=0;fit=1;ax=-1;
    flow_w[0]=flow_w[1]=0;
    if(!plane.ok||!axes.stable)return;
    auto x=kf.get_x();
    M R=x.rot.toRotationMatrix();
    V center=x.pos;
    M A=R*x.offset_R_L_I.toRotationMatrix();V off=R*x.offset_T_L_I;
    for(int k=0;k<2;k++)if(fabs(R(k,0))>.998){ax=k;sign=R(k,0)>0?1:-1;}
    std::vector<Sample> hits0,hits1;hits0.reserve(4500);hits1.reserve(4500);
    for(auto &p:raw.points){
      const double hz = x_any ? (p.z - plane.z0) : (p.z + 0.3977);
      if(hz<0.4427||hz>3.2477)continue;
      V z=A*V(p.x,p.y,p.z)+off;
      if(!z.allFinite()||z.head<2>().squaredNorm()>2401.)continue;
      hits0.push_back({z.x(),z.y()});hits1.push_back({z.y(),z.x()});
    }
    find(hits0,0,center.x(),center.y(),t); find(hits1,1,center.y(),center.x(),t);
    if(range_rows){
      for(int k=0;k<2;k++)target[k]=center(k)+dx[k];
      return;
    }
    if(!landmarks)return;
    // The same returns can also occur in ICP. Use a bounded complementary
    // correction and do not shrink the covariance for this correlated cue.
    for(int k=0;k<2;k++){
      double gain=opt("PL_GAIN",clean?.75:(refined?.83:.43))*std::min(1.,sqrt(quality[k]));
      if(clean)gain/=1.+pow(dx[k]/.030,2);
      x.pos(k)+=gain*std::max(-.05,std::min(.05,dx[k]));
    }
    kf.change_x(x);state_point=x;
  }
  // A small bank of speeds observed during straight runs. Learn only where
  // a stationary wall yields independent range support over the fitting window.
  void bank(double u,double t){
    int j=0;
    for(int i=0;i<3;i++){
      if(refs[i]>0 && fabs(u-cruise_ref[i])<.030){j=i;break;}
      if(refs[i]<refs[j])j=i;
    }
    if(refs[j]==0 || fabs(u-cruise_ref[j])>=.030)cruise_ref[j]=u;
    else cruise_ref[j]+=.07*(u-cruise_ref[j]);
    refs[j]=t;
  }
  // Side-wall displacement constrains forward velocity on curved segments.
  // An additive speed error du yields dy = du * integral(e_side^T R e_fwd dt).
  // Integrate the measured lateral coordinate and the wheel-free body model
  // causally. Heading parallel to the wall makes this cue unobservable.
  void cross_speed(double t,const M&R){
    cross_delta=0;exposure=0;
    int k=(fabs(R(0,0))>fabs(R(1,0)))?1:0;
    if(k!=lateral || weak_secs<.28 || n[k]==0 || (!lane.empty()&&t-lane.back().t>.2))lane.clear();
    lateral=k;
    if(n[k]==0||weak_secs<.28)return;
    lane.push_back({t,state_point.pos(k),R(k,0),velocity});
    while(t-lane.front().t>1.62)lane.pop_front();
    if(lane.size()<8)return;
    double model=0,sway=0;
    for(size_t i=1;i<lane.size();i++){
      const auto &a=lane[i-1];const auto&b=lane[i];
      double dt=.5*(b.t-a.t);
      exposure+=dt*(a.s+b.s);model+=dt*(a.s*a.v+b.s*b.v);
      sway+=dt*(fabs(a.s)+fabs(b.s));
    }
    if(fabs(exposure)<.105||fabs(exposure)<.8*sway)return;
    double residual=lane.back().y-lane.front().y-model;
    if(fabs(residual)>.08)return;
    double delta=exposure*residual/(exposure*exposure+.0064);
    if(fabs(delta)>.21)return;
    cross_delta=.16*delta;
    velocity+=cross_delta;
    // The correction applies to the entire current lag window. Adjust the
    // internal velocity hypotheses only. No published pose is changed.
    for(auto &a:lane)a.v+=cross_delta;
    ++cross_hits;
  }
  void vehicle(double t,double dt,const M&R,const V&v,bool &allow,const MeasureGroup&m){
    if(axes.stable && plane.ok && bc==0){
      double b;
      if (x_any) {
        const V g_w(state_point.grav[0], state_point.grav[1], state_point.grav[2]);
        if (g_w.head<2>().norm() >= 0.15) {
          b = axes.mean.x()/axes.samples + (R.transpose() * g_w).x();
        } else {
          b = axes.mean.x()/axes.samples - 9.81*plane.normal.x();
        }
      } else {
        b = axes.mean.x()/axes.samples - 9.81*plane.normal.x();
      }
      bias=(fabs(b)>.009&&fabs(b)<.12)?b:0;bc=1;
    }
    // Keep inertial integration continuous through curved regions. The IMU
    // is centred above the axle. For a no-side-slip planar platform the
    // longitudinal component of the yaw x lateral-velocity term is small.
    const bool ready=plane.ok && axes.stable && imu_dt>.04 && imu_dt<.165
        && fabs(plane.normal.x())<.015 && fabs(omega)<1.35;
    const double along=std::abs(latest_degen_dir.dot(R.col(0)));
    const bool weak=along>.78 && current_ratio<.20;
    allow=false;
    if(!ready){lane.clear();valid=false;weak_secs=0;quiet=still=0;return;}
    double a=accel-bias;
    if(fabs(a)<.029 && fabs(omega)<.040)quiet+=dt;else quiet=0;
    if(fabs(a)<.025 && fabs(omega)<.026 && fabs(v.x())<.085)still+=dt;else still=0;
    if(!valid) {velocity=v.x();valid=true;weak_secs=0;}
    else if(fabs(a)>.014)velocity+=a*imu_dt;
    if(temporal && weak && weak_secs>.25){
      const int k=fabs(R(0,0))>fabs(R(1,0))?0:1;
      if(flow_w[k]>.11 && fabs(R(k,0))>.72){
        const double obs=flow[k]/R(k,0)+.5*a*imu_dt;
        double innov=obs-velocity;
        if(fabs(innov)<2.6&&fabs(obs)<4.){
          double gain=.24*std::min(1.,sqrt(flow_w[k]))/(1.+fabs(omega));
          if(fabs(innov)>.32 && flow_w[k]>.33)gain=.52;
          velocity+=gain*innov;rel_vel=obs;flow_hits++;
        }
      }
    }
    if(!weak){
      velocity=.55*velocity+.45*v.x();
      weak_secs=0;
    }else weak_secs+=dt;
    bool reliable=fit<.010 && ax>=0 && quiet>.75 && fabs(geo-v.x())<.4;
    if(reliable){
      velocity+=(fit<.004?.52:.22)*(geo-velocity);
      hits++;last_observation=t;
      if(quiet>1.75 && fit<.006 && fabs(geo)>.2)bank(geo,t);
    }
    if(axial&&mode!="G24N"&&mode!="G20"&&mode!="G26")cross_speed(t,R);
    double best=calibrated?.060:.045;
    memory=0;
    if(quiet>.42){
      for(int i=0;i<3;i++){
        double d=fabs(velocity-cruise_ref[i]);
        if(refs[i]>0 && t-refs[i]<82. && d<best){best=d;memory=cruise_ref[i];}
      }
      if(memory!=0&&mode!="G24M"&&mode!="G16"&&mode!="G21")velocity+=.40*(memory-velocity);
    }
    if(still>.4 && fabs(velocity)<.13)velocity=0;
    if(fabs(velocity-v.x())>(temporal?2.4:.55)){velocity=v.x();weak_secs=0;}
    allow=weak_secs>.25 || (still>.4 && fabs(velocity)<.04);
    raw_speed=velocity;
  }
  void gap_reset(){
    valid=false;lane.clear();weak_secs=0;quiet=0;still=0;
    cross_delta=0;exposure=0;memory=0;
  }
  void refine(double t,double dt,const M&R,const V&v,bool &allow,const MeasureGroup&m){
    if(refined){vehicle(t,dt,R,v,allow,m);return;}
    if(!plane.ok||imu_dt<.04||fabs(omega)>.075||!initialized){
      quiet=0;still=0;if(t-last_observation>3)memory=0;
      return;
    }
    if(fabs(accel)<.032)quiet+=dt; else quiet=0;
    if(fabs(v.x())<.065 && fabs(accel)<.024 && fabs(omega)<.02)still+=dt;else still=0;
    if(fit<.011 && quiet>.75 && ax>=0 && fabs(geo-v.x())<.32 && steady_time>.85){
      const double gain=fit<.003?.38:.18;
      raw_speed+=gain*(geo-raw_speed);hits++;last_observation=t;
      if(quiet>1.9 && fit<.006 && fabs(geo)>.18){
        if(memory==0||fabs(geo-memory)>.035)memory=geo;
        else memory+=.07*(geo-memory);
      }
    }
    if(!cruise)return;
    if(still>.4 && fabs(raw_speed)<.10){
      raw_speed=0;allow=true;
    }else if(quiet>.55 && memory!=0 && t-last_observation<50 && fabs(raw_speed-memory)<.032){
      raw_speed+=.35*(memory-raw_speed);
    }
  }
  // Do not feed the propagated IMU prior back as independent sensor evidence.
  // Apply a bounded, covariance-neutral motion correction in the weak direction.
  // In a fully lost axis propagate a short relative displacement instead
  // of accepting spurious ICP displacement. Retain the well-observed axes.
  void finish(double t,double dt){
    if(!propag)return;
    auto x=kf.get_x();
    const M R=x.rot.toRotationMatrix();
    const int k=fabs(R(0,0))>fabs(R(1,0))?0:1;
    if(prev_time>0 && t-prev_time<.18 && weak_secs>.4 && n[k]==0 && current_ratio<(calibrated?.08:.055) && fused){
       const double target=prev_pos(k)+.5*dt*(prev_vel(k)+x.vel(k));
       const double e=target-x.pos(k);
       if(fabs(e)<.04)x.pos(k)+=.94*e;
    }
    if(temporal && prev_time>0 && t-prev_time<.18 && weak_secs>.3 &&
          flow_w[k]>.12 && current_ratio<.145 && fabs(R(k,0))>.72){
      double dd=dt*flow[k]-(x.pos(k)-prev_pos(k));
      if(fabs(dd)<.22)x.pos(k)+=(fabs(dd)>.045?.88:.55)*dd;
    }
    prev_pos=x.pos;prev_vel=x.vel;prev_time=t;
    state_point=x;kf.change_x(x);
  }
  template<class S>double v_side(const S&x,const M&R){return R.col(1).dot(V(x.vel));}
  void blend(double t,double dt,double reference,double u,const M&R){
    auto x=kf.get_x();const V f=R.col(0);const double err=reference-u;
    const double g=opt("PL_BLEND",.82)/(1+pow(err/.28,2));
    const double step=(temporal&&fabs(err)>.25?.64:g)*err;
    x.vel+=step*f;x.pos+=.5*dt*step*f;
    if(refined && weak_secs>.35 && fabs(v_side(x,R))<.16){
      // Soft non-holonomic correction, relaxed when turning.
      const double side=v_side(x,R);
      x.vel-=R.col(1)*(.45*side/(1+pow(omega/.55,2)));
    }
    kf.change_x(x);state_point=x;fused=2;
  }
} tracker;
}
