#pragma once
// Additional optional prior for rectilinear indoor scenes. Estimate the
// dominant wall directions in the START frame. Never query a prior map.
namespace lab {
static const bool structure=plus||mode=="G8"||mode=="W2"||mode=="H"||mode=="U";
struct Structure {
  double north=0, correction=0, theta=0, support=0;
  double seconds=0, sum=0, gyr2=0, acc2=0;
  int frames=0,samples=0;
  V mean=V::Zero(),gyro=V::Zero();
  bool stable=false;
  template<class Msg> void monitor(const Msg &m){
    if(!structure||samples>=260)return;
    for(auto &a:m.imu){
      auto l=a->linear_acceleration,w=a->angular_velocity;
      V v(l.x,l.y,l.z),r(w.x,w.y,w.z);
      mean+=v;gyro+=r;acc2+=v.squaredNorm();gyr2+=r.squaredNorm();++samples;
    }
    if(samples>=260){
      stable=(acc2/samples-(mean/samples).squaredNorm()<.006 &&
          gyr2/samples-(gyro/samples).squaredNorm()<.004 &&
          gyro.norm()/samples<.015 && fabs(mean.norm()/samples-9.81)<.12);
    }
  }
  template<class Cloud,class State> void fit(const Cloud &data,const State &s){
    support=0;
    if(!structure || !stable || !plane.ok)return;
    const M rot=s.rot.toRotationMatrix();
    theta=atan2(rot(1,0),rot(0,0));
    M mat=rot*s.offset_R_L_I.toRotationMatrix();
    std::vector<std::pair<double,double>> pts;
    int counts[2][402]={};
    for(const auto&p:data.points){
      const double hz = x_any ? (p.z - plane.z0) : (p.z + 0.3977);
      if(hz<0.4377||hz>2.9977)continue;
      V q=mat*V(p.x,p.y,p.z);
      if(!q.allFinite()||q.head<2>().squaredNorm()>625.)continue;
      pts.emplace_back(q.x(),q.y());
      for(int a=0;a<2;a++)counts[a][200+int(round(q(a)*8))]++;
    }
    // Robust 2D line fits, selecting vertical walls with long in-plane spans.
    double num=0,den=0;
    for(int a=0;a<2;a++)for(int sign:{-1,1}){
      int peak=0;
      for(int k=7;k<=198;++k){
        int i=200+sign*k;
        if(counts[a][i]>counts[a][peak])peak=i;
      }
      if(counts[a][peak]<65)continue;
      double x0=(peak-200)*.125, b=0, wt=0;
      for(int step=0;step<3;step++){
        double x=0,y=0,xy=0,xx=0,yy=0,n=0;
        for(auto &p:pts){
          double u=a?p.second:p.first,v=a?-p.first:p.second;
          if(fabs(u-x0-b*v)>(step==0?.145:.064))continue;
          x+=u;y+=v;xy+=u*v;xx+=u*u;yy+=v*v;n++;
        }
        double var=yy-y*y/std::max(1.,n);
        if(n<80||var<3*n){wt=0;break;}
        b=(xy-x*y/n)/var;x0=(x-b*y)/n;
        if(fabs(b)>.024||(xx-x*x/n-b*b*var)/n>.0018){wt=0;break;}
        wt=std::min(30000.,var);
      }
      num-=wt*atan(b);den+=wt;
    }
    if(den<1300)return;
    double ang=num/den;
    if(frames<10){
      // When the IMU has confirmed a stationary start, measure the
      // structural azimuth in the startup body, not the drifting predicted pose.
      sum+=(calibrated && fabs(theta)<.03)?ang-theta:ang;
      north=sum/++frames;return;
    }
    if(fabs(ang-north)>.015)return;
    correction=north-ang;
    support=std::min(1.,sqrt(den/7000.))/(1.+pow(correction/.008,2));
  }
  template<class State,class Obs>void append(const State&s,Obs&o)const{
    if(support<=0)return;
    int k=o.h.rows();
    o.h_x.conservativeResize(k+1,12);o.h.conservativeResize(k+1);
    o.h_x.row(k).setZero();
    M R=s.rot.toRotationMatrix();
    double err=theta+correction-atan2(R(1,0),R(0,0));
    double q=opt("LIO_WALL_WEIGHT",240.)*support;
    o.h_x.block(k,3,1,3)=q*R.row(2);
    o.h(k)=q*atan2(sin(err),cos(err));
  }
} axes;
}
