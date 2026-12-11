#include <ekf_filter.h>
#include "rigid_ekf.hpp"
#include <algorithm>

namespace ekf_imu_vision {
EKFImuVision::EKFImuVision(/* args */) {}

EKFImuVision::~EKFImuVision() {}

void EKFImuVision::init(ros::NodeHandle& nh) {
  node_ = nh;

  /* ---------- parameter ---------- */
  Qt_.setZero();
  Rt1_.setZero();
  Rt2_.setZero();

  M_r_.setIdentity();
  M_a_.setZero();
  M_a_.topRows<15>().setIdentity();
  M_a_.bottomRows<6>().leftCols<6>().setIdentity();

  for (int i = 0; i < 3; i++) {
    /* process noise */
    node_.param("aug_ekf/ng", Qt_(i, i), 0.01);
    node_.param("aug_ekf/na", Qt_(i + 3, i + 3), 0.01);
    node_.param("aug_ekf/nbg", Qt_(i + 6, i + 6), 0.01);
    node_.param("aug_ekf/nba", Qt_(i + 9, i + 9), 0.01);
    node_.param("aug_ekf/pnp_p", Rt1_(i, i), 0.01);
    node_.param("aug_ekf/pnp_q", Rt1_(i + 3, i + 3), 0.01);
    node_.param("aug_ekf/vo_pos", Rt2_(i, i), 0.01);
    node_.param("aug_ekf/vo_rot", Rt2_(i + 3, i + 3), 0.01);
  }

  init_ = false;

  path_.poses.clear();



  /* ---------- subscribe and publish ---------- */
  imu_sub_ =
      node_.subscribe<sensor_msgs::Imu>("imu", 100, &EKFImuVision::imuCallback, this);
  pnp_sub_ = node_.subscribe<nav_msgs::Odometry>("tag_odom", 10, &EKFImuVision::PnPCallback, this);
  // opti_tf_sub_ = node_.subscribe<geometry_msgs::PointStamped>("opti_tf_odom", 10,
  // &EKFImuVision::opticalCallback, this);
  stereo_sub_ = node_.subscribe<stereo_vo::relative_pose>("/vo/Relative_pose", 10,
                                                          &EKFImuVision::stereoVOCallback, this);
  fuse_odom_pub_ = node_.advertise<nav_msgs::Odometry>("ekf_fused_odom", 10);
  path_pub_ = node_.advertise<nav_msgs::Path>("/aug_ekf/Path", 100);

  ros::Duration(0.5).sleep();

  ROS_INFO("Start ekf.");
}

static Vec6 readPose(const geometry_msgs::Pose& p) {
  Vec6 z;
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);
  z.head<3>()=Vec3(p.position.x,p.position.y,p.position.z);
  z.tail<3>()=navigation::angles(q.normalized().toRotationMatrix());
  return z;
}
static AugState makeEvent(int type,ros::Time t) {
  AugState e;
  e.type=type;e.time_stamp=t;e.mean.setZero();e.covariance.setZero();
  e.ut.setZero();e.held.setZero();e.key_frame_time_stamp=ros::Time(0);e.active_key=ros::Time(0);
  return e;
}
void EKFImuVision::PnPCallback(const nav_msgs::OdometryConstPtr& msg) {
  AugState e=makeEvent(pnp,msg->header.stamp);
  e.ut=readPose(msg->pose.pose);
  if(e.ut.allFinite())processNewState(e,false);
}
void EKFImuVision::imuCallback(const sensor_msgs::ImuConstPtr& msg) {
  AugState e=makeEvent(imu,msg->header.stamp);
  auto a=msg->linear_acceleration;auto w=msg->angular_velocity;
  e.ut<<w.x,w.y,w.z,a.x,a.y,a.z;
  if(e.ut.allFinite())processNewState(e,false);
}
void EKFImuVision::stereoVOCallback(const stereo_vo::relative_poseConstPtr& msg) {
  if(msg->key_stamp.isZero() || msg->key_stamp>=msg->header.stamp)return;
  AugState e=makeEvent(vo,msg->header.stamp);
  e.key_frame_time_stamp=msg->key_stamp;e.ut=readPose(msg->relative_pose);
  if(e.ut.allFinite())processNewState(e,true);
}
void EKFImuVision::predictIMU(AugState& cur,AugState& prev,Vec6 held) {
  cur.mean=prev.mean;cur.covariance=prev.covariance;cur.held=held;cur.active_key=prev.active_key;
  navigation::propagate(cur.mean,cur.covariance,held,(cur.time_stamp-prev.time_stamp).toSec(),Qt_);
}
void EKFImuVision::updatePnP(AugState& cur,AugState&) {
  Mat6x21 H=Mat6x21::Identity();
  navigation::correct(cur.mean,cur.covariance,cur.ut-cur.mean.head<6>(),H,Rt1_);
}
void EKFImuVision::updateVO(AugState& cur,AugState&) {
  if(cur.key_frame_time_stamp!=cur.active_key)return;
  auto H=jacobiG2x(cur.mean,Vec6::Zero());
  navigation::correct(cur.mean,cur.covariance,cur.ut-modelG2(cur.mean,Vec6::Zero()),H,Rt2_);
}
void EKFImuVision::changeAugmentedState(AugState& cur) {
  Eigen::MatrixXd J=M_a_*M_r_;
  cur.mean=(J*cur.mean).eval();
  cur.covariance=(J*cur.covariance*J.transpose()).eval();
  cur.active_key=cur.time_stamp;
}
static bool beforeEvent(const AugState& a,const AugState& b){
  return a.time_stamp<b.time_stamp || (a.time_stamp==b.time_stamp && a.type<b.type);
}
deque<AugState>::iterator EKFImuVision::insertNewState(AugState& e) {
  auto it=std::lower_bound(aug_state_hist_.begin(),aug_state_hist_.end(),e,beforeEvent);
  return aug_state_hist_.insert(it,e);
}
bool EKFImuVision::processNewState(AugState& e,bool with_key) {
  auto& hist=aug_state_hist_;
  if(init_ && (e.time_stamp<=hist.front().time_stamp ||
              (with_key && e.key_frame_time_stamp<hist.front().time_stamp && e.key_frame_time_stamp!=hist.front().active_key)))return false;
  auto existing=std::lower_bound(hist.begin(),hist.end(),e,beforeEvent);
  if(existing!=hist.end() && !beforeEvent(e,*existing))return false;
  AugState earliest=e;
  if(with_key && (!init_ || e.key_frame_time_stamp>hist.front().time_stamp)){
    AugState k=makeEvent(keyframe,e.key_frame_time_stamp);
    auto it=std::lower_bound(hist.begin(),hist.end(),k,beforeEvent);
    if(it==hist.end() || beforeEvent(k,*it)){insertNewState(k);earliest=k;}
  }
  insertNewState(e);
  if(!init_){
    init_=initFilter();
    if(!init_){removeOldState();return false;}
  } else {
    auto it=std::lower_bound(hist.begin(),hist.end(),earliest,beforeEvent);
    bool initializing=false;repropagate(it,initializing);
  }
  removeOldState();publishFusedOdom();
  return true;
}
bool EKFImuVision::initUsingPnP(deque<AugState>::iterator it) {
  if(it==aug_state_hist_.end() || it->type!=pnp)return false;
  it->mean.setZero();it->mean.head<6>()=it->ut;
  it->covariance.setZero();it->covariance.topLeftCorner<15,15>().diagonal().setConstant(.08);
  it->held<<0,0,0,0,0,9.81;
  for(auto q=it;q!=aug_state_hist_.begin();){
    --q;if(q->type==imu){it->held=q->ut;break;}
  }
  return true;
}
bool EKFImuVision::initFilter() {
  auto& h=aug_state_hist_;
  auto p=std::find_if(h.begin(),h.end(),[](const AugState& e){return e.type==pnp;});
  if(p==h.end())return false;
  auto k=std::find_if(p,h.end(),[](const AugState& e){return e.type==keyframe;});
  if(k==h.end() || !initUsingPnP(p))return false;
  h.erase(h.begin(),p);
  auto it=h.begin()+1;bool initializing=true;repropagate(it,initializing);
  return true;
}
void EKFImuVision::repropagate(deque<AugState>::iterator& it,bool&) {
  auto& h=aug_state_hist_;
  if(it==h.begin())++it;
  for(;it!=h.end();++it){
    auto& prev=*(it-1);
    predictIMU(*it,prev,prev.held);
    if(it->type==imu)it->held=it->ut;
    else if(it->type==pnp)updatePnP(*it,prev);
    else if(it->type==vo)updateVO(*it,prev);
    else changeAugmentedState(*it);
  }
}
void EKFImuVision::removeOldState() {
  auto& h=aug_state_hist_;
  while(h.size()>1 && (h.back().time_stamp-h[1].time_stamp).toSec()>8.)h.pop_front();
}

void EKFImuVision::publishFusedOdom() {
  if (aug_state_hist_.empty()) return;

  AugState last_state = aug_state_hist_.back();

  double phi, theta, psi;
  phi = last_state.mean(3);
  theta = last_state.mean(4);
  psi = last_state.mean(5);

  if (last_state.mean.head(3).norm() > 20) {
    ROS_ERROR_STREAM("error state: " << last_state.mean.head(3).transpose());
    return;
  }

  // using the zxy euler angle
  Eigen::Quaterniond q = Eigen::AngleAxisd(psi, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(phi, Eigen::Vector3d::UnitX()) *
                         Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitY());
  nav_msgs::Odometry odom;
  odom.header.frame_id = "world";
  odom.header.stamp = last_state.time_stamp;

  odom.pose.pose.position.x = last_state.mean(0);
  odom.pose.pose.position.y = last_state.mean(1);
  odom.pose.pose.position.z = last_state.mean(2);

  odom.pose.pose.orientation.w = q.w();
  odom.pose.pose.orientation.x = q.x();
  odom.pose.pose.orientation.y = q.y();
  odom.pose.pose.orientation.z = q.z();

  odom.child_frame_id="body";
  Vec3 vb=q.conjugate()*last_state.mean.segment<3>(6);
  odom.twist.twist.linear.x = vb.x();
  odom.twist.twist.linear.y = vb.y();
  odom.twist.twist.linear.z = vb.z();

  fuse_odom_pub_.publish(odom);

  geometry_msgs::PoseStamped path_pose;
  path_pose.header.frame_id = path_.header.frame_id = "world";
  path_pose.pose.orientation = odom.pose.pose.orientation;
  path_pose.pose.position.x = last_state.mean(0);
  path_pose.pose.position.y = last_state.mean(1);
  path_pose.pose.position.z = last_state.mean(2);
  if (!path_.poses.empty() && path_.poses.back().header.stamp == path_pose.header.stamp) path_.poses.back()=path_pose;
  else path_.poses.push_back(path_pose);
  path_pub_.publish(path_);
}

Vec3 EKFImuVision::rotation2Euler(const Mat3x3& R) {
  double phi = asin(R(2, 1));
  double theta = atan2(-R(2, 0), R(2, 2));
  double psi = atan2(-R(0, 1), R(1, 1));
  return Vec3(phi, theta, psi);
}

}  // namespace ekf_imu_vision
