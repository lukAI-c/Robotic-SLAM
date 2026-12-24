#pragma once
// Sequential structural observations on the actual LIO posterior, not a TUM edit.
// IKFoM right SO(3) error: p,R,extrinsics,v,bg,ba,g(S2). World gravity points down.
namespace lab {
struct VehicleUpdate {
 using D=Eigen::MatrixXd;
 using Vec=Eigen::VectorXd;
 static M cross(const V&v){
    M q;q<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return q;
 }
 struct Hist {double t; V velocity, integral;};
 std::deque<Hist> history;
 V last_acc=V::Zero(), integral=V::Zero(), last_vel=V::Zero();
 M previous=M::Identity();
 double last=-1,last_sample=-1,blocked=-1,last_g=-1,begin=-1;
 double fwd=0,rise=0,side=0,drive=0;
 std::ofstream log;
 int frame=0;
 // Extra candidates test a single global elevation offset, applied only after
 // sustained ground-vehicle motion. No lookup of dataset identity or beam IDs.
 template<class Cloud> void calibrate(Cloud &points){
    if(drive<3. || !points.size())return;
    const double a=(branch==3?.12:branch==4?-.12:.20)*M_PI/180.;
    const double c=cos(a),s=sin(a);
    for(auto &p:points.points){
        double rho=std::hypot(p.x,p.y); if(rho<.25)continue;
        double k=c-s*p.z/rho; p.x*=k;p.y*=k;p.z=c*p.z+s*rho;
    }
 }
 template<class Group> void step(double t,const Group& z,double scale_a,int points){
    auto x=kf.get_x();
    const M R=x.rot.toRotationMatrix();
    const V v=x.vel, ba=x.ba, bg=x.bg;
    const V g(x.grav[0],x.grav[1],x.grav[2]), gb=R.transpose()*g;
    if(frame++==0){
        log.open(field("LIO_OUT","/tmp/fastlio_result")+".tight");
        log<<"time,ground,drive,nhc,gravity,lat,tilt,nis,dpos,drot,dvel,dbg,dba,dg,ptrace,posttrace,ok,wx,wy,wz,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,gx,gy,gz\n";
        last=blocked=begin=t;previous=R;
    }
    double dt=t-last;
    bool valid=dt>.035&&dt<.21&&points>=70&&!plane.ok&&!fused;
    V omega=V::Zero(),a=V::Zero();
    int n=0;
    for(auto &m:z.imu){
        const double tm=m->header.stamp.toSec();
        if(tm<=last_sample||tm>t+1e-6)continue;
        const auto &w=m->angular_velocity;
        const auto &b=m->linear_acceleration;
        const V raw=V(b.x,b.y,b.z)*scale_a;
        const V wraw(w.x,w.y,w.z);
        if(!raw.allFinite()||!wraw.allFinite()){valid=false;continue;}
        omega+=wraw-bg;
        double u=dt>0?std::max(0.,std::min(1.,(tm-last)/dt)):1.;
        Eigen::Quaterniond qa(previous),qb(R);
        V acc=qa.slerp(u,qb)*(raw-ba);
        if(last_sample>=0){
            double h=tm-last_sample;
            if(h>.115)valid=false;
            else integral+=(acc+last_acc)*(.5*h);
        }
        last_acc=acc;last_sample=tm;++n;
    }
    if(n)omega/=n;else valid=false;
    if(t-last_sample>.07)valid=false;
    const V b=R.transpose()*v;
    // IMU to effective contact reference in the local forward-left-up frame.
    // The lever and prior uncertainty are shared by all platforms.
    const V r(.12,0,-.53);
    const V dir(-.003,1,0);
    const double vy=dir.dot(b+omega.cross(r));
    double beta=std::min(1.,std::max(0.,dt)/3.);
    fwd+=beta*(fabs(b.x())-fwd);rise+=beta*(fabs(b.z())-rise);
    side+=beta*(fabs(vy)-side);
    if(!valid){blocked=t;history.clear();drive=0;}
    if(valid&&b.x()>.28&&fwd>.30&&side<.11*fwd&&rise<.24*fwd&&-gb.z()>9.10)
       drive=std::min(12.,drive+dt);
    else drive=std::max(0.,drive-3*std::max(0.,dt));
    if(valid)history.push_back({t,v,integral});
    while(history.size()>1&&history[1].t<=t-2.4)history.pop_front();
    last=t;previous=R;last_vel=v;
    D P=kf.get_P();P=(P+P.transpose()).eval()*.5;
    const double ptr=P.trace();
    D H=D::Zero(3,23);Vec res=Vec::Zero(3),noise=Vec::Zero(3);
    int k=0;bool hc=false,gc=false;
    double angle=0;
    const bool strong=branch==2||branch==6;
    if(valid && t-blocked>1.5 && drive>2. && fabs(vy)<.22 && omega.norm()<1.2 && fabs(b.x())>.3){
        H.block(0,3,1,3)=dir.transpose()*cross(b);
        H.block(0,12,1,3)=dir.transpose()*R.transpose();
        H.block(0,15,1,3)=dir.transpose()*cross(r);
        res(0)=-vy;
        noise(0)=(strong?.028:.065)*(1+std::abs(omega.x())*2.+std::abs(omega.z())+.5*pow(vy/.065,2));
        ++k;hc=true;
    }
    // Treat the short inertial window as a correlated pseudo-measurement.
    // Low update frequency, innovation gate and conservative variance. In the
    // linearization, the velocity increment is a fixed nuisance estimate.
    if(valid&&history.size()>2&&t-history.front().t>2.33&&t-last_g>.48&&omega.norm()<.52){
        const Hist &o=history.front();const double h=t-o.t;
        const V f=((integral-o.integral)-(v-o.velocity))/h;
        const V e=R.transpose()*(f+g);
        const V up=gb.normalized(),u=up.unitOrthogonal(),w=up.cross(u);
        angle=hypot(u.dot(e),w.dot(e));
        if(fabs(f.norm()-g.norm())<.21&&angle<.32){
            Eigen::Matrix<double,3,2> J;vect2 zero;zero.setZero();x.S2_Mx(J,zero,21);
            for(V d:{u,w}){
                H.block(k,3,1,3)=-d.transpose()*cross(gb);
                H.block(k,18,1,3)=d.transpose();
                H.block(k,21,1,2)=-d.transpose()*R.transpose()*J;
                noise(k)=(strong?.085:.16)*(1.+pow(angle/.16,2)+omega.norm());
                res(k++)=d.dot(e);
            }
            last_g=t;gc=true;
        }
    }
    Eigen::Matrix<double,23,1> dx;dx.setZero();
    double nis=0;bool ok=false;
    if(k){
        H.conservativeResize(k,23);res.conservativeResize(k);
        D W=noise.head(k).array().square().matrix().asDiagonal();
        D S=H*P*H.transpose()+W;
        Eigen::LDLT<D> decomp(S);
        if(decomp.info()==Eigen::Success&&decomp.isPositive()){
            nis=res.dot(decomp.solve(res));
            D K=decomp.solve(H*P).transpose();
            dx=K*res;
            if(dx.allFinite()&&nis<12.*k&&dx.head<3>().norm()<.08&&dx.segment<3>(3).norm()<.008&&dx.segment<3>(12).norm()<.2){
                auto post=x;post.boxplus(dx);
                D A=D::Identity(23,23)-K*H;
                D Q=A*P*A.transpose()+K*W*K.transpose();
                D G=D::Identity(23,23);
                for(int j:{3,6}){vect3 d;d=dx.segment<3>(j);G.block(j,j,3,3)=MTK::A_matrix(d).transpose();}
                Eigen::Matrix<double,2,3> N;
                Eigen::Matrix<double,3,2> J;
                vect2 d;d=dx.tail<2>();x.S2_Mx(J,d,21);post.S2_Nx_yy(N,21);
                G.block(21,21,2,2)=N*J;
                Q=(G*Q*G.transpose()).eval();
                Q=(.5*(Q+Q.transpose())).eval();
                if(Q.allFinite()&&Eigen::LDLT<D>(Q).isPositive()){
                    Eigen::Matrix<double,23,23> cov=Q;
                    kf.change_P(cov);kf.change_x(post);state_point=post;P=Q;ok=true;
                }
            }
        }
    }
    log<<std::setprecision(16)<<t<<std::setprecision(8)<<","<<plane.ok<<","<<drive<<","<<(hc&&ok)<<","<<(gc&&ok)<<","<<vy<<","<<angle<<","<<nis;
    for(int j:{0,3,12,15,18})log<<","<<(ok?dx.segment<3>(j).norm():0.);
    log<<","<<(ok?dx.tail<2>().norm():0.)<<","<<ptr<<","<<P.trace()<<","<<ok;
    for(const V &m:{omega,b,bg,ba,g})log<<","<<m.x()<<","<<m.y()<<","<<m.z();
    log<<"\n";
 }
};
static VehicleUpdate constraint;
}
