#pragma once
// Same 23D error state as FAST-LIO. No output transform, no sensor or sequence lookup.
namespace lab {
struct Joint {
 using D=Eigen::MatrixXd;
 using Z=Eigen::VectorXd;
 double rho=0, emin=0,sideInformation=0;
 int active=0;
 std::ofstream file;
 // Centered orthogonal regression. Propagate scatter into query-to-plane
 // predictive variance using the two eigengaps, including extrapolation.
 template<class Points> static bool plane_model(Eigen::Vector4f& eq,const Points& ps,const V& q,double& weight){
   V c=V::Zero();M A=M::Zero();
   for(auto &p:ps)c+=V(p.x,p.y,p.z);c/=double(ps.size());
   for(auto &p:ps){V a=V(p.x,p.y,p.z)-c;A.noalias()+=a*a.transpose();}
   A/=double(ps.size());
   Eigen::SelfAdjointEigenSolver<M> e;e.computeDirect(A);
   if(e.info()!=Eigen::Success)return false;
   V l=e.eigenvalues();M E=e.eigenvectors();
   const double flat_lim = x_any ? 0.15 : 0.5;
   if(l(1)<1e-5||l(0)>flat_lim*l(1))return false;
   V n=E.col(0);
   for(auto&p:ps) if(std::abs(n.dot(V(p.x,p.y,p.z)-c))>.1)return false;
   V a=E.transpose()*(q-c);
   double var=std::max(.0001,l(0));
   double lever=1.;
   for(int j=1;j<3;j++)lever+=a(j)*a(j)*l(j)/std::pow(l(j)-l(0),2);
   if(x_any) lever = std::min(lever, 8.0);
   weight=std::sqrt(.001/(.001+var*(1.+lever/ps.size())));
   if(x_any) weight = std::max(0.50, weight);
   eq.head<3>()=n.cast<float>();eq(3)=-n.dot(c);
   return true;
 }
 void geometry(const M& H,const M& B,const M& C,const M& R){
   M S=H-C*(B+M::Identity()*(1.e-8*B.trace()+1.e-8)).ldlt().solve(C.transpose());
   S=.5*(S+S.transpose()).eval();
   Eigen::SelfAdjointEigenSolver<M> ev(S);
   V a=ev.eigenvectors().transpose()*R.col(1);
   V l=ev.eigenvalues().cwiseMax(0.);
   emin=l(0);double eps=std::max(1e-8,1e-6*l(2));
   sideInformation=1./(a.array().square()/(l.array()+eps)).sum()-eps;
   rho=std::max(0.,std::min(1.,sideInformation/std::max(1.,l(2))));
 }
 struct Contact{double t,h,v,z;};
 std::deque<Contact> track;
 double last=0,imuStamp=-1;
 // Estimate underbody support directly in the local laser cloud. No
 // configured floor height participates in this motion compatibility test.
 template<class Cloud> double surface(const Cloud& cloud){
   int count[52]={},total=0;
   for(auto&p:cloud.points){
     if(!std::isfinite(p.z)||p.z>-.25||p.z< -2.74||p.x*p.x+p.y*p.y>36)continue;
     ++count[int(-p.z*18)];++total;
   }
   if(total<60)return 0.;
   int best=0,j=0;
   for(int i=5;i<49;i++){int k=count[i-1]+count[i]+count[i+1];if(k>best){best=k;j=i;}}
   if(best<50)return 0.;
   V sol(0,0,-(j+.5)/18.);
   for(int pass=0;pass<2;pass++){
      V b=V::Zero();M A=M::Zero();int n=0;double ss=0;
      for(auto&p:cloud.points){
         V u(p.x,p.y,1.);
         if(!u.allFinite()||!std::isfinite(p.z)||u.squaredNorm()>37||fabs(p.z-sol.dot(u))>(pass?.065:.19))continue;
         A.noalias()+=u*u.transpose();b+=p.z*u;ss+=p.z*p.z;n++;
      }
      if(n<46||A.determinant()<.4*n*n*n)return 0.;
      sol=A.ldlt().solve(b);
      if(sol.head<2>().norm()>.18||(pass&&ss-b.dot(sol)>.0011*n))return 0.;
   }
   return -sol.z();
 }
 template<class Group,class Cloud> void step(double t,const Group& m,const Cloud& cloud,int pts){
   if(!file.is_open()){
     file.open(field("LIO_OUT","/tmp/fastlio_result")+".joint");
     file<<"t,height,span,dh,rms,vertical,vy,vx,wx,wy,wz,rel,info,lmin,gate,sigma,nis,prob,ok,dp,dtheta,dv,trace0,trace1,check\n";
   }
   auto x=kf.get_x();const M R=x.rot.toRotationMatrix();
   V b=R.transpose()*V(x.vel); V w=V::Zero(); int n=0;
   double dt=t-last;last=t;
   bool valid=pts>=70&&dt>.035&&dt<.21&&!plane.ok&&!fused;
   for(auto &msg:m.imu){
     double u=msg->header.stamp.toSec();if(u<=imuStamp||u>t+1.e-6)continue;
     if(imuStamp>0&&u-imuStamp>.09)valid=false;
     auto&a=msg->angular_velocity;w+=V(a.x,a.y,a.z)-V(x.bg);n++;imuStamp=u;
   }
   if(n)w/=n;
   valid=valid&&n&&w.allFinite()&&b.allFinite()&&t-imuStamp<.06;
   const V arm(.12,0,-.53),d=V::UnitY();
   const double y=(b+w.cross(arm)).y();
   double h=valid?surface(cloud):0.;
   if(!valid||b.x()<.32||fabs(y)>.19||fabs(b.z())>.28||fabs(w.z())>.39||w.head<2>().norm()>.34)track.clear();
   else track.push_back({t,h,y,b.z()});
   while(!track.empty()&&t-track.front().t>1.55)track.pop_front();
   double span=track.empty()?0.:t-track.front().t,dh=0,sy=0,sz=0,sum=0,ss=0;int cnt=0;
   for(auto&v:track){
     sy+=v.v*v.v;sz+=v.z*v.z;
     if(v.h>0){sum+=v.h;ss+=v.h*v.h;cnt++;}
   }
   if(cnt)dh=sqrt(std::max(0.,ss/cnt-pow(sum/cnt,2)));
   sy=sqrt(sy/std::max(1.,double(track.size())));sz=sqrt(sz/std::max(1.,double(track.size())));
   bool gate=span>1.05&&cnt>=.72*track.size()&&h>0&&dh<.043&&sy<.085&&sz<.105&&fabs(y)<.135&&fabs(b.z())<.18;
   if(mode=="U5")gate=valid&&b.x()>.32&&fabs(y)<.22&&w.norm()<1.2;
   D P=kf.get_P();P=.5*(P+P.transpose()).eval();
   double before=P.trace(),sigma=0,nis=0,prob=0;bool ok=false;
   Z dx=Z::Zero(23);
   if(gate&&mode!="U3"){
     // Directional compliance of translational information after rotation
     // elimination. When lateral geometry is strong, reduce NHC information.
     const double q=sideInformation/(sideInformation+85.)*rho/(rho+.16);
     sigma=.028*sqrt(1.+9.*q+pow(w.x()/.13,2)+pow(w.z()/.22,2));
     if(mode=="U4"||mode=="U5"||mode=="U6")sigma=.045;
     D H=D::Zero(1,23);
     H.block(0,3,1,3)=d.transpose()*VehicleUpdate::cross(b);
     H.block(0,12,1,3)=d.transpose()*R.transpose();
     H.block(0,15,1,3)=d.transpose()*VehicleUpdate::cross(arm);
     Z ph=P*H.transpose(); double S=(H*ph)(0)+sigma*sigma;
     nis=y*y/S;
     // Inlier vs broad slip (no update). Moment match both branches
     // on the prior tangent space, including between-branch covariance.
     double odds=.08+pow(dh/.043,2)+pow(sy/.085,2)+pow(sz/.105,2);
     prob=1./(1.+odds*sqrt(S)/.42*exp(std::min(24.,.5*nis-.5*y*y/(.42*.42))));
     if(mode=="U5")prob=1.;
     if(nis<9.&&prob>.5){
       Z delta=-ph*(y/S);dx=prob*delta;
       D K=ph/S;D A=D::Identity(23,23)-K*H;
       D Q=prob*(A*P*A.transpose()+sigma*sigma*K*K.transpose())+(1-prob)*P
             +prob*(1.-prob)*(delta*delta.transpose());
       Eigen::Matrix<double,23,1> step=dx;
       auto post=x;post.boxplus(step);
       D G=D::Identity(23,23);
       for(int j:{3,6}){vect3 a=dx.segment<3>(j);G.block(j,j,3,3)=MTK::A_matrix(a).transpose();}
       Eigen::Matrix<double,2,3>N;Eigen::Matrix<double,3,2>J;
       vect2 dg=dx.tail<2>();x.S2_Mx(J,dg,21);post.S2_Nx_yy(N,21);
       G.block(21,21,2,2)=N*J;
       Q=(G*Q*G.transpose()).eval();Q=(.5*(Q+Q.transpose())).eval();
       if(dx.allFinite()&&dx.head<3>().norm()<.05&&dx.segment<3>(3).norm()<.006&&dx.segment<3>(12).norm()<.15&&Q.allFinite()&&Eigen::LDLT<D>(Q).isPositive()){
          Eigen::Matrix<double,23,23> cov=Q;kf.change_P(cov);kf.change_x(post);
          state_point=post;ok=true;P=Q;active++;
       }
     }
   }
   auto current=kf.get_x();
   double check=(state_point.pos-current.pos).norm()+(state_point.rot.toRotationMatrix()-current.rot.toRotationMatrix()).norm();
   file<<std::setprecision(16)<<t<<std::setprecision(8);
   for(double v:{h,span,dh,sy,sz,y,b.x(),w.x(),w.y(),w.z(),rho,sideInformation,emin,double(gate),sigma,nis,prob,double(ok),dx.head<3>().norm(),dx.segment<3>(3).norm(),dx.segment<3>(12).norm(),before,P.trace(),check})file<<","<<v;
   file<<"\n";
 }
};
static Joint joint;
}
