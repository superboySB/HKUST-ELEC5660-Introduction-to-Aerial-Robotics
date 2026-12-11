#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>

namespace navigation {
using V3=Eigen::Vector3d;
using V6=Eigen::Matrix<double,6,1>;
using V12=Eigen::Matrix<double,12,1>;
using V15=Eigen::Matrix<double,15,1>;
using M3=Eigen::Matrix3d;
using Dyn=Eigen::MatrixXd;
inline double wrap(double a) { return std::atan2(std::sin(a),std::cos(a)); }
inline M3 rotation(const V3& a) {
    return (Eigen::AngleAxisd(a.z(),V3::UnitZ())*Eigen::AngleAxisd(a.x(),V3::UnitX())*
            Eigen::AngleAxisd(a.y(),V3::UnitY())).toRotationMatrix();
}
inline V3 angles(const M3& r) {
    return V3(std::asin(std::max(-1.,std::min(1.,r(2,1)))),std::atan2(-r(2,0),r(2,2)),std::atan2(-r(0,1),r(1,1)));
}
inline M3 rateMap(const V3& a) {
    const double c=std::cos(a.y()), s=std::sin(a.y()), t=std::tan(a.x()), sec=1./std::cos(a.x());
    M3 E; E<<c,0,s,t*s,1,-t*c,-sec*s,0,sec*c;
    return E;
}
inline V15 dynamics(const V15& x,const V6& u,const V12& noise) {
    V15 f=V15::Zero(); const V3 a=x.segment<3>(3);
    f.head<3>()=x.segment<3>(6);
    f.segment<3>(3)=rateMap(a)*(u.head<3>()-x.segment<3>(9)-noise.head<3>());
    f.segment<3>(6)=rotation(a)*(u.tail<3>()-x.tail<3>()-noise.segment<3>(3))-V3(0,0,9.81);
    f.tail<6>()=noise.tail<6>();
    return f;
}
inline Dyn jacState(const V15& x,const V6& u,const V12& noise) {
    Dyn F=Dyn::Zero(15,15);
    F.block<3,3>(0,6).setIdentity();
    for(int j=3;j<6;++j) {
        V15 delta=V15::Zero(); delta(j)=1e-5;
        F.col(j)=(dynamics(x+delta,u,noise)-dynamics(x-delta,u,noise))/(2e-5);
    }
    F.block<3,3>(3,9)=-rateMap(x.segment<3>(3));
    F.block<3,3>(6,12)=-rotation(x.segment<3>(3));
    return F;
}
inline Dyn noiseMap(const V15& x) {
    Dyn G=Dyn::Zero(15,12);
    G.block<3,3>(3,0)=-rateMap(x.segment<3>(3));
    G.block<3,3>(6,3)=-rotation(x.segment<3>(3));
    G.block<6,6>(9,6).setIdentity();
    return G;
}
template<class X,class P,class Q>
void propagate(X& x,P& cov,const V6& u,double dt,const Q& noise) {
    if(dt<=0) return;
    int n=x.size();
    Dyn F=Dyn::Identity(n,n), G=Dyn::Zero(n,12);
    F.topLeftCorner(15,15)+=dt*jacState(x.template head<15>(),u,V12::Zero());
    G.topRows(15)=noiseMap(x.template head<15>());
    x.template head<15>()+=dt*dynamics(x.template head<15>(),u,V12::Zero());
    for(int j=3;j<6;++j)x(j)=wrap(x(j));
    cov=F*cov*F.transpose()+dt*G*noise*G.transpose();
}
template<class X,class P>
void correct(X& x,P& cov,V6 innovation,const Dyn& H,const Dyn& V) {
    for(int j=3;j<6;++j)innovation(j)=wrap(innovation(j));
    Dyn S=H*cov*H.transpose()+V;
    Dyn K=S.ldlt().solve(H*cov).transpose();
    x+=K*innovation;
    for(int j=3;j<6;++j)x(j)=wrap(x(j));
    if(x.size()==21)for(int j=18;j<21;++j)x(j)=wrap(x(j));
    Dyn L=Dyn::Identity(x.size(),x.size())-K*H;
    Dyn post=L*cov*L.transpose()+K*V*K.transpose();
    cov=0.5*(post+post.transpose());
}
}
