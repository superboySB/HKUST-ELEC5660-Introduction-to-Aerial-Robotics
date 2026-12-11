#include "ekf_model.h"
#include "rigid_ekf.hpp"
namespace ekf_imu_vision {
Vec15 modelF(const Vec15& x,const Vec6& u,const Vec12& n){return navigation::dynamics(x,u,n);}
Mat15x15 jacobiFx(const Vec15& x,const Vec6& u,const Vec12& n){return navigation::jacState(x,u,n);}
Mat15x12 jacobiFn(const Vec15& x,const Vec6&,const Vec12&){return navigation::noiseMap(x);}
Vec6 modelG1(const Vec15& x,const Vec6& v){return x.head<6>()+v;}
Mat6x15 jacobiG1x(const Vec15&,const Vec6&){return Mat6x15::Identity();}
Mat6x6 jacobiG1v(const Vec15&,const Vec6&){return Mat6x6::Identity();}
Vec6 modelG2(const Vec21& x,const Vec6& v){
    Mat3x3 Rk=navigation::rotation(x.tail<3>()).transpose();
    Vec6 z; z.head<3>()=Rk*(x.head<3>()-x.segment<3>(15));
    z.tail<3>()=navigation::angles(Rk*navigation::rotation(x.segment<3>(3)));
    return z+v;
}
Mat6x21 jacobiG2x(const Vec21& x,const Vec6& v){
    Mat6x21 J=Mat6x21::Zero();
    for(int j=0;j<21;++j){
        if(j>=6 && j<15)continue;
        Vec21 d=Vec21::Zero();d(j)=1e-5;
        Vec6 e=modelG2(x+d,v)-modelG2(x-d,v);
        for(int k=3;k<6;++k)e(k)=navigation::wrap(e(k));
        J.col(j)=e/(2e-5);
    }
    return J;
}
Mat6x6 jacobiG2v(const Vec21&,const Vec6&){return Mat6x6::Identity();}
}
