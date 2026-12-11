#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include "rigid_ekf.hpp"
#include <deque>
#include <algorithm>
using namespace navigation;
namespace {
V15 state=V15::Zero();
Dyn cov=Dyn::Identity(15,15)*.08;
Dyn process=Dyn::Identity(12,12), obs=Dyn::Identity(6,6);
bool have_pose=false;
ros::Publisher publisher;

void publish(const ros::Time& now){
    nav_msgs::Odometry msg;
    msg.header.stamp=now; msg.header.frame_id="world"; msg.child_frame_id="body";
    auto& p=msg.pose.pose;
    p.position.x=state(0);p.position.y=state(1);p.position.z=state(2);
    Eigen::Quaterniond q(rotation(state.segment<3>(3)));
    p.orientation.w=q.w();p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();
    const V3 vb=q.conjugate()*state.segment<3>(6);
    msg.twist.twist.linear.x=vb.x();msg.twist.twist.linear.y=vb.y();msg.twist.twist.linear.z=vb.z();
    for(int i=0;i<6;++i)for(int j=0;j<6;++j)msg.pose.covariance[6*i+j]=cov(i,j);
    publisher.publish(msg);
}
struct Event {
    ros::Time t;
    bool visual;
    V6 value;
    V15 x;
    Dyn P;
    V6 input;
};
std::deque<Event> history;
V15 anchor_x=V15::Zero();
Dyn anchor_P=Dyn::Identity(15,15)*.08;
V6 anchor_input=V6::Zero();
ros::Time anchor_t;
void ingest(Event event) {
    if(have_pose && event.t < anchor_t)return;
    auto earlier=[](const Event& a,const Event& b){return a.t<b.t || (a.t==b.t && a.visual<b.visual);};
    auto at=std::lower_bound(history.begin(),history.end(),event,earlier);
    if(at!=history.end() && !earlier(event,*at))return;
    size_t begin=at-history.begin();
    history.insert(at,event);
    if(!have_pose){
        if(!event.visual){while(history.size()>4000)history.pop_front();return;}
        anchor_x.head<6>()=event.value;
        anchor_t=event.t;
        anchor_input << 0,0,0,0,0,9.81;
        while(!history.empty() && history.front().t<=anchor_t){
            if(!history.front().visual)anchor_input=history.front().value;
            history.pop_front();
        }
        have_pose=true;begin=0;
    }
    state=begin?history[begin-1].x:anchor_x;
    cov=begin?history[begin-1].P:anchor_P;
    V6 input=begin?history[begin-1].input:anchor_input;
    ros::Time t=begin?history[begin-1].t:anchor_t;
    for(size_t i=begin;i<history.size();++i){
        Event& e=history[i];
        propagate(state,cov,input,(e.t-t).toSec(),process);
        if(e.visual)correct(state,cov,e.value-state.head<6>(),Dyn::Identity(6,15),obs);
        else input=e.value;
        e.x=state;e.P=cov;e.input=input;t=e.t;
    }
    publish(t);
    while(!history.empty() && (t-history.front().t).toSec()>2.){
        const auto& e=history.front();anchor_t=e.t;anchor_x=e.x;anchor_P=e.P;anchor_input=e.input;
        history.pop_front();
    }
}
void imuCallback(const sensor_msgs::ImuConstPtr& m){
    Event e;e.t=m->header.stamp;e.visual=false;
    auto w=m->angular_velocity;auto a=m->linear_acceleration;
    e.value<<w.x,w.y,w.z,a.x,a.y,a.z;
    if(e.value.allFinite())ingest(e);
}
void odomCallback(const nav_msgs::OdometryConstPtr& m){
    auto p=m->pose.pose;
    Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
    if(q.norm()<1e-8)return;
    M3 flip=V3(1,-1,-1).asDiagonal();
    M3 Rwc=flip*q.normalized().toRotationMatrix().transpose(),Rwb=Rwc*flip;
    Event e;e.t=m->header.stamp;e.visual=true;
    e.value.head<3>()=-Rwc*V3(p.position.x,p.position.y,p.position.z)-Rwb*V3(.05,.05,0);
    e.value.tail<3>()=angles(Rwb);
    if(e.value.allFinite())ingest(e);
}
}
int main(int argc,char**argv){
    ros::init(argc,argv,"ekf");ros::NodeHandle node("~");
    process.diagonal()<<.000225,.000225,.000225,.04,.04,.04,.000001,.000001,.000001,.0001,.0001,.0001;
    obs.diagonal()<<.0016,.0016,.0016,.000625,.000625,.000625;
    auto a=node.subscribe("imu",1000,imuCallback);auto b=node.subscribe("tag_odom",1000,odomCallback);
    publisher=node.advertise<nav_msgs::Odometry>("ekf_odom",100);
    ros::spin();
}
