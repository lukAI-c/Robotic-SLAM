#pragma once
#include <cstdlib>
#include <deque>
#include <algorithm>
#include <cmath>
#include <string>
#include <Eigen/Dense>
#include <fstream>
#include <ros/ros.h>
bool feed_sensor(const char*,bool);
namespace lab {
using V=Eigen::Vector3d;using M=Eigen::Matrix3d;
static double opt(const char *k,double d){const char *v=getenv(k);return v?atof(v):d;}
static std::string field(const char *k,const char *d=""){return getenv(k)?getenv(k):d;}
static const std::string mode=field("LIO_MODE","X2"),bag=field("LIO_BAG");
static const bool x_any=mode=="X1"||mode=="X2";
static const bool r_any=x_any||mode=="R1"||mode=="R2"||mode=="R3";
static const bool unified=r_any||mode=="U1"||mode=="U2"||mode=="U3"||mode=="U4"||mode=="U5"||mode=="U6";
static const bool tls=r_any||mode=="U2"||mode=="U3"||mode=="U4";
static const bool control=mode=="CV"||mode=="ALWAYS"||mode=="UNGATED";
// Geometry-aware front-end. No sequence name, clock, or external motion input.
static const bool precision=mode=="F6"||mode=="F7"||mode=="F8"||mode=="F9"||mode=="F10"||mode=="F11";
// P1 clipped propagation, P2 directional, P3 hybrid, P4 scale-adaptive,
// P5 hybrid/directional, P6 high-confidence surfel weighting, P7 adaptive map.
static const bool tight=mode.size()==2 && mode[0]=='T' && mode[1]>='1' && mode[1]<='9';
static const int branch=tight ? mode[1]-'0' : 0;
static const bool pmethod=tight || (mode.size()==2 && mode[0]=='P' && mode[1]>='1' && mode[1]<='9');
static const bool idw=mode=="P2"||mode=="P5";
static const bool hybrid=tight||mode=="P3"||mode=="P5";
static const bool fusion=unified||pmethod||precision||mode=="F0"||mode=="F1"||mode=="F2"||mode=="F3"||mode=="F4"||mode=="F5";
static const bool plain=unified||pmethod||mode=="F1";
static const bool local_fit=mode=="F8"||mode=="F9"||mode=="F3"||mode=="F4"||mode=="F5";
static const bool temporal=fusion||mode=="G27"||mode=="G28"||mode=="G29"||mode=="W12"||mode=="W13";
static const bool calibrated=mode=="G24N"||mode=="G24M"||temporal||mode=="G22"||mode=="G23"||mode=="G24"||mode=="G25"||mode=="G26"||mode=="W9"||mode=="W10"||mode=="W11";
static const bool range_rows=fusion||mode=="G24N"||mode=="G24M"||mode=="G28"||mode=="W13"||mode=="G24"||mode=="W10";
static const bool axial=calibrated||mode=="G17"||mode=="G18"||mode=="G19"||mode=="G20"||mode=="G21"||mode=="W7"||mode=="W8";
static const bool clean=axial&&mode!="G17"&&mode!="G22";
static const bool propag=clean&&mode!="G18"&&mode!="W7";
static const bool refined=axial||mode=="G14"||mode=="G15"||mode=="G16"||mode=="W5"||mode=="W6";
static const bool pluswheel=mode=="W12"||mode=="W13"||mode=="W9"||mode=="W10"||mode=="W11"||mode=="W7"||mode=="W8"||mode=="W5"||mode=="W6"||mode=="W3"||mode=="W4",plus=refined||pluswheel||mode=="G9"||mode=="G10"||mode=="G11"||mode=="G12"||mode=="G13";
static const bool landmarks=plus&&mode!="G29"&&mode!="G25"&&mode!="W11"&&mode!="G15"&&mode!="W6"&&mode!="G9"&&mode!="G13";
static const bool cruise=mode=="G11"||mode=="G12"||mode=="W4"||mode=="G13";
static const bool offline=!bag.empty(), old_wheel=mode=="OLD", wheel=pluswheel||mode=="W2"||mode=="U"||mode=="W"||mode=="WX";
static const bool inertial=control||plus||mode=="G8"||mode=="W2"||mode=="H"||mode=="U"||mode=="G6"||mode=="G7"||mode=="WX";
static const bool ground=inertial||mode=="G1"||mode=="G3"||mode=="G4"||mode=="G5"||mode=="W"||mode=="A";
static const bool schur=mode=="U"||mode=="H"||mode=="G6"||mode=="WX"||mode=="G5"||mode=="W";
static const int comp=(mode=="G2"||mode=="G3")?0:((inertial||mode=="G4"||schur)?2:1);
static double age=0,alpha=1,preprocess=0,shift=0,scale=1,last_speed=0;
static M hist_R=M::Identity();
static std::deque<std::pair<double,double>> speeds;
static int fused=0;
static double raw_speed=0, accel=0, omega=0, last_acc_t=-1, dv=0, current_ratio=1;
static double steady_time=0, gyro_z=0, imu_dt=0;
static int initialized=0;

static const double floor_z=opt("LIO_FLOOR_Z",-.3977),strength=opt("LIO_GROUND_WEIGHT",1.);
static const double decay=opt("LIO_TAU",3.),weak=opt("LIO_WEAK",.06);
struct Plane {
  bool ok=false;
  int frames=0,n=0;
  V normal=V::UnitZ(),ref=V::Zero();
  double height=0,h0=0,sigma=0,confidence=0,z0=0,z0_sum=0; bool z_init=false;
  template<class Cloud,class State> void fit(const Cloud& cloud,const State&s) {
    ok=false; if(!ground)return;
    // Fit z=ax+by+c on the near field. Robustly remove outliers in a second pass.
    // For x_any (Eq-LIO+): online ground-height self-calibration (zero LIO_FLOOR_Z hardcoding),
    // gated to low-speed startup so dynamic outdoor highways never falsely trigger corridor mode.
    double z_ref = floor_z;
    if (x_any) {
      if (z_init) {
        z_ref = z0;
      } else {
        if (V(s.vel).norm() > 0.5) return;
        int hist[56] = {}, htot = 0;
        for (const auto &p : cloud.points) {
          if (!std::isfinite(p.z) || p.z > -0.20 || p.z < -2.95 || p.x*p.x + p.y*p.y > 36.0) continue;
          int bin = int((-p.z - 0.20) * 20.0);
          if (bin >= 0 && bin < 56) { ++hist[bin]; ++htot; }
        }
        if (htot < 150) return;
        int best = 0, best_i = 0;
        for (int i = 1; i < 55; ++i) {
          int k = hist[i-1] + hist[i] + hist[i+1];
          if (k > best) { best = k; best_i = i; }
        }
        if (best < 120) return;
        z_ref = -(0.20 + (best_i + 0.5) / 20.0);
      }
    }
    V coef(0,0,z_ref);
    for(int pass=0;pass<2;++pass){
      M aa=M::Zero(); V ab=V::Zero(); double bb=0;n=0;
      for(const auto &p:cloud.points){
        if(p.x*p.x+p.y*p.y>36.0) continue;
        V v(p.x,p.y,1.);
        if(!std::isfinite(p.z)||!v.allFinite()||fabs(p.z-v.dot(coef))>(pass?.018:.075))continue;
        aa.noalias()+=v*v.transpose(); ab+=v*double(p.z);bb+=double(p.z)*p.z;++n;
      }
      if(n<180 || aa.determinant()<.04*n*n*n)return;
      coef=aa.ldlt().solve(ab);
      sigma=sqrt(std::max(0.,(bb-ab.dot(coef))/n));
    }
    const V nl=V(-coef.x(),-coef.y(),1.).normalized();
    normal=s.offset_R_L_I*nl;
    height=-coef.z()*nl.z()-normal.dot(s.offset_T_L_I);
    V nw=s.rot*normal;
    const double min_nz = x_any ? 0.978 : 0.99939;
    if(sigma>.012||nw.z()<min_nz||fabs(coef.z()-z_ref)>.04)return;
    // The local world frame is anchored by the startup IMU pose, never by GT.
    if(frames<8){
      if(frames>0 && nw.dot(ref.normalized())<.9998)return;
      if(x_any && frames>0 && fabs(coef.z()-z0_sum/frames)>.04)return;
      ref+=((plus||mode=="G8"||mode=="W2")?normal:nw); h0+=height; z0_sum+=coef.z();
      if(++frames<8)return;
      ref.normalize();h0/=8.; z0=z0_sum/8.; z_init=true;
    }
    const double angle=(nw-ref).norm();
    const double dz=ref.dot(s.pos)-height+h0;
    if(angle>.027||std::abs(dz)>.14)return;
    confidence=std::min(1.,n/800.)/(1.+pow(sigma/.009,2)+pow(angle/.012,2)+pow(dz/.06,2));
    ok=confidence>.08;
  }
  template<class Point> bool used(const Point&p)const{
    return ok && p.x*p.x+p.y*p.y<=36.0 && fabs(p.z-(x_any?z0:floor_z))<.08;
  }
  template<class State,class Obs> void append(const State&s,Obs&o,int k)const{
    if(!ok)return;
    o.h_x.conservativeResize(k+3,12);o.h.conservativeResize(k+3);
    o.h_x.bottomRows(3).setZero();
    const V t1=ref.unitOrthogonal(),t2=ref.cross(t1);
    const M R=s.rot.toRotationMatrix();
    // Whiten normal/distance innovations to the existing common laser noise.
    const double w=strength*sqrt(confidence);
    for(int i=0;i<2;i++){
      const V &t=(i==0?t1:t2);
      o.h_x.block(k+i,3,1,3)=w*160*normal.cross(R.transpose()*t).transpose();
      o.h(k+i)=-w*160*t.dot(R*normal);
    }
    o.h_x.block(k+2,0,1,3)=w*36*ref.transpose();
    o.h(k+2)=w*36*(height-h0-ref.dot(s.pos));
  }
} plane;
// Without trustworthy local support we leave the Kalman posterior intact.
// F0 isolates the historical acceleration compensation only.
static bool geometric(){return fusion && mode!="F0" && !plane.ok;}
// Interpolate normal density on the unoriented half-circle, without
// increasing total expected per-row information from near-vertical surfaces.
template<class Cloud, class Obs> void balance(const Cloud &cloud,Obs &o,int n){
  if(!idw||!geometric())return;
  constexpr int K=18;
  std::vector<double> bin(n,-1.);
  double count[K]={},total=0, mass=0;
  for(int i=0;i<n;++i){
    const auto&p=cloud.points[i]; if(fabs(p.z)>.5||p.normal_x<0)continue;
    double x=atan2(p.y,p.x)*K/M_PI;
    x-=K*floor(x/K);if(x>=K)x=0;
    int l=int(x);double a=x-l;
    count[l]+=1.-a;count[(l+1)%K]+=a;bin[i]=x;total++;
  }
  if(total<30)return;
  for(auto& x:bin)if(x>=0){
    int l=int(x);double a=x-l;
    x=(1-a)/(2+count[l])+a/(2+count[(l+1)%K]);mass+=x;
  }
  for(int i=0;i<n;++i)if(bin[i]>=0){
    const double w=sqrt(std::min(2.,.5+.5*bin[i]*total/mass));
    o.h_x.row(i)*=w;o.h(i)*=w;
  }
}
// Estimate uncertainty before forming the weighted Hessian. The squared
// angular lever measures first-order sensitivity to inter-sensor timing.
template<class List> float precision_factor(const Eigen::Vector4f &eq,const List &pts){
    if(!precision || mode=="F10" || mode=="F11")return 1.f;
    double err=0;
    for(const auto &p:pts){
        double r=p.x*eq[0]+p.y*eq[1]+p.z*eq[2]+eq[3];
        err+=r*r;
    }
    return float(err/(pts.size()*.001));
}
template<class List> bool local_plane(Eigen::Vector4f& out,const List& pts){
    V c=V::Zero(); M cov=M::Zero();
    for(const auto&p:pts)c+=V(p.x,p.y,p.z);
    c/=double(pts.size());
    for(const auto&p:pts){
      V q=V(p.x,p.y,p.z)-c;cov.noalias()+=q*q.transpose();
    }
    cov/=double(pts.size());
    Eigen::SelfAdjointEigenSolver<M> es;
    es.computeDirect(cov);
    const auto& e=es.eigenvalues();
    if(es.info()!=Eigen::Success||e(1)<.0004||e(0)>.0049||e(0)>.15*e(1))return false;
    const V n=es.eigenvectors().col(0);
    out.head<3>()=n.cast<float>();out(3)=-n.dot(c);return true;
}
static void wheel_sample(double t,double v){
  if(!wheel||!std::isfinite(v))return;
  speeds.emplace_back(t,v);
  while(speeds.size()>150)speeds.pop_front();
}
static double get_alpha(double weight,const M& R,double dt){
  if(weight>.85){age=0;hist_R=R;}
  else age+=dt;
  double angle=Eigen::AngleAxisd(hist_R.transpose()*R).angle();
  alpha=comp==0?0.:comp==1?1.:exp(-age/std::max(.001,decay)-pow(angle/.22,2));
  if(fusion && !plane.ok)alpha=1.;
  return alpha;
}
static M marginal(const Eigen::MatrixXd& J,const Eigen::MatrixXd& A,const M& H,const M& B){
  M C=J.transpose()*A;
  Eigen::SelfAdjointEigenSolver<M> e(B);
  V inv=e.eigenvalues();
  double eps=std::max(1e-7,inv.maxCoeff()*1e-7);
  for(int i=0;i<3;i++)inv(i)=inv(i)>eps?1./inv(i):0;
  M S=H-C*e.eigenvectors()*inv.asDiagonal()*e.eigenvectors().transpose()*C.transpose();
  return (S+S.transpose())*.5;
}
static void robust(Eigen::MatrixXd&H,Eigen::VectorXd&r,const V&u,double w){
  // Suppress spurious axial information from noisy tangential planes.
  // End walls with coherent axial normals keep their full contribution.
  for(int i=0;i<H.rows();++i) {
    double c=fabs(H.block<1,3>(i,0).dot(u));
    double a=std::min(1.,std::max(0.,(c-.25)/.55)); a=a*a*(3.-2*a);
    double q=std::max(0.,std::min(1.,w+a*(1.-w)));
    double wr=1./sqrt(1.+pow(r(i)/.09,2));
    H.block<1,3>(i,0)-=(1.-q)*H.block<1,3>(i,0).dot(u)*u.transpose();
    H.row(i)*=wr;r(i)*=wr;
  }
}
} // lab
