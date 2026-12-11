#include "estimator.h"

void drawImage(const cv::Mat &img, const vector<cv::Point2f> &pts, string name)
{
  auto draw = img.clone();
  for (unsigned int i = 0; i < pts.size(); i++)
  {
    cv::circle(draw, pts[i], 2, cv::Scalar(0, 255, 0), -1, 8);
  }
  cv::imshow(name, draw);
  cv::waitKey(1);
}

Estimator::Estimator()
{
  ROS_INFO("Estimator init begins.");
  prev_frame.frame_time = ros::Time(0.0);
  prev_frame.w_t_c = Eigen::Vector3d(0, 0, 0);
  prev_frame.w_R_c = Eigen::Matrix3d::Identity();
  fail_cnt = 0;
  init_finish = false;
}

void Estimator::reset()
{
  ROS_ERROR("Lost, reset!");
  key_frame = prev_frame;
  fail_cnt = 0;
  init_finish = false;
}

void Estimator::setParameter()
{
  for (int i = 0; i < 2; i++)
  {
    tic[i] = TIC[i];
    ric[i] = RIC[i];
    cout << " exitrinsic cam " << i << endl
         << ric[i] << endl
         << tic[i].transpose() << endl;
  }

  prev_frame.frame_time = ros::Time(0.0);
  prev_frame.w_t_c = tic[0];
  prev_frame.w_R_c = ric[0];
  key_frame = prev_frame;

  readIntrinsicParameter(CAM_NAMES);

  // transform between left and right camera
  Matrix4d Tl, Tr;
  Tl.setIdentity();
  Tl.block(0, 0, 3, 3) = ric[0];
  Tl.block(0, 3, 3, 1) = tic[0];
  Tr.setIdentity();
  Tr.block(0, 0, 3, 3) = ric[1];
  Tr.block(0, 3, 3, 1) = tic[1];
  Tlr = Tl.inverse() * Tr;
}

void Estimator::readIntrinsicParameter(const vector<string> &calib_file)
{
  for (size_t i = 0; i < calib_file.size(); i++)
  {
    ROS_INFO("reading paramerter of camera %s", calib_file[i].c_str());
    camodocal::CameraPtr camera =
        camodocal::CameraFactory::instance()->generateCameraFromYamlFile(calib_file[i]);
    m_camera.push_back(camera);
  }
}

bool Estimator::inputImage(ros::Time stamp, const cv::Mat &left, const cv::Mat &right)
{
  if (left.empty() || right.empty()) return false;
  if (fail_cnt > 20) reset();
  frame cur;
  cur.frame_time=stamp;
  cur.img=left.clone();
  cur.w_R_c=prev_frame.w_R_c;
  cur.w_t_c=prev_frame.w_t_c;
  vector<cv::Point3f> landmarks;
  vector<cv::Point2f> tracked;
  c_R_k.setIdentity();
  c_t_k.setZero();
  if (init_finish) {
    if (!trackFeatureBetweenFrames(key_frame,left,landmarks,tracked)) { ++fail_cnt; return false; }
    tracked=undistortedPts(tracked,m_camera[0]);
    if (!estimateTBetweenFrames(landmarks,tracked,c_R_k,c_t_k)) { ++fail_cnt; return false; }
    cur.w_R_c=key_frame.w_R_c*c_R_k.transpose();
    cur.w_t_c=key_frame.w_t_c-cur.w_R_c*c_t_k;
  }
  vector<cv::Point2f> lp,rp;
  extractNewFeatures(left,lp);
  if (trackFeatureLeftRight(left,right,lp,rp)) {
    cur.uv=lp;
    generate3dPoints(undistortedPts(lp,m_camera[0]),undistortedPts(rp,m_camera[1]),cur.xyz,cur.uv);
  }
  if (!init_finish && cur.xyz.size()<6) { ++fail_cnt; return false; }
  if (!init_finish) key_frame=cur;
  updateLatestStates(cur);
  const double rot=Eigen::AngleAxisd(c_R_k).angle();
  if (cur.xyz.size()>=6 && (c_t_k.norm()>TRANSLATION_THRESHOLD || rot>ROTATION_THRESHOLD || landmarks.size()<FEATURE_THRESHOLD))
    key_frame=cur;
  prev_frame=cur;
  fail_cnt=0;
  init_finish=true;
  return true;
}

static vector<uchar> flowPairs(const cv::Mat &a,const cv::Mat &b,
                                const vector<cv::Point2f>& src,vector<cv::Point2f>& dst)
{
  vector<uchar> valid;
  if (src.empty()) return valid;
  vector<float> err;
  cv::calcOpticalFlowPyrLK(a,b,src,dst,valid,err);
  vector<cv::Point2f> back;
  vector<uchar> good;
  if (FLOW_BACK) cv::calcOpticalFlowPyrLK(b,a,dst,back,good,err);
  for (size_t i=0; i<src.size(); ++i)
    valid[i]=valid[i] && dst[i].x>=1 && dst[i].x<b.cols-1 && dst[i].y>=1 && dst[i].y<b.rows-1 &&
             (!FLOW_BACK || (good[i] && cv::norm(src[i]-back[i])<1.));
  return valid;
}

bool Estimator::trackFeatureBetweenFrames(const frame &key,const cv::Mat &img,
                                          vector<cv::Point3f>& xyz,vector<cv::Point2f>& uv)
{
  xyz=key.xyz;
  auto valid=flowPairs(key.img,img,key.uv,uv);
  reduceVector(xyz,valid);
  reduceVector(uv,valid);
  return uv.size()>=6;
}

bool Estimator::estimateTBetweenFrames(vector<cv::Point3f>& xyz,vector<cv::Point2f>& uv,
                                        Matrix3d& R,Vector3d& t)
{
  if (xyz.size()<6) return false;
  cv::Mat rv,tv,indices,rot;
  if (!cv::solvePnPRansac(xyz,uv,cv::Mat::eye(3,3,CV_64F),cv::noArray(),rv,tv,false,150,
                          0.008,0.99,indices,cv::SOLVEPNP_EPNP) || indices.total()<6) return false;
  vector<cv::Point3f> x;
  vector<cv::Point2f> u;
  for (int j=0;j<indices.rows;++j) {
    int idx=indices.at<int>(j);
    x.push_back(xyz[idx]); u.push_back(uv[idx]);
  }
  cv::solvePnP(x,u,cv::Mat::eye(3,3,CV_64F),cv::noArray(),rv,tv,true,cv::SOLVEPNP_ITERATIVE);
  cv::Rodrigues(rv,rot);
  cv::cv2eigen(rot,R); cv::cv2eigen(tv,t);
  xyz.swap(x); uv.swap(u);
  return true;
}

void Estimator::extractNewFeatures(const cv::Mat& img,vector<cv::Point2f>& uv)
{
  cv::goodFeaturesToTrack(img,uv,MAX_CNT,0.01,MIN_DIST);
}

bool Estimator::trackFeatureLeftRight(const cv::Mat& left,const cv::Mat& right,
                                      vector<cv::Point2f>& lp,vector<cv::Point2f>& rp)
{
  auto valid=flowPairs(left,right,lp,rp);
  reduceVector(lp,valid);
  reduceVector(rp,valid);
  return !lp.empty();
}

void Estimator::generate3dPoints(const vector<cv::Point2f> &left_pts,
                                 const vector<cv::Point2f> &right_pts,
                                 vector<cv::Point3f> &cur_pts_3d,
                                 vector<cv::Point2f> &cur_pts_2d)
{

  Eigen::Matrix<double, 3, 4> P1, P2;

  P1 << 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0;
  P2.block(0, 0, 3, 3) = (Tlr.block(0, 0, 3, 3).transpose());
  P2.block(0, 3, 3, 1) = -P2.block(0, 0, 3, 3) * Tlr.block(0, 3, 3, 1);

  vector<uchar> status;

  for (unsigned int i = 0; i < left_pts.size(); ++i)
  {
    Vector2d pl(left_pts[i].x, left_pts[i].y);
    Vector2d pr(right_pts[i].x, right_pts[i].y);
    Vector3d pt3;
    triangulatePoint(P1, P2, pl, pr, pt3);

    Eigen::Vector3d pr3=P2.leftCols<3>()*pt3+P2.col(3);
    if (pt3.allFinite() && pt3.z()>0.1 && pt3.z()<100 && pr3.z()>0 &&
        (pt3.head<2>()/pt3.z()-pl).norm()<0.008 && (pr3.head<2>()/pr3.z()-pr).norm()<0.008)
    {
      cur_pts_3d.push_back(cv::Point3f(pt3[0], pt3[1], pt3[2]));
      status.push_back(1);
    }
    else
    {
      status.push_back(0);
    }
  }

  reduceVector<cv::Point2f>(cur_pts_2d, status);
}

bool Estimator::inBorder(const cv::Point2f &pt, const int &row, const int &col)
{
  const int BORDER_SIZE = 1;
  int img_x = cvRound(pt.x);
  int img_y = cvRound(pt.y);
  return BORDER_SIZE <= img_x && img_x < col - BORDER_SIZE && BORDER_SIZE <= img_y &&
         img_y < row - BORDER_SIZE;
}

double Estimator::distance(cv::Point2f pt1, cv::Point2f pt2)
{
  double dx = pt1.x - pt2.x;
  double dy = pt1.y - pt2.y;
  return sqrt(dx * dx + dy * dy);
}

template <typename Derived>
void Estimator::reduceVector(vector<Derived> &v, vector<uchar> status)
{
  int j = 0;
  for (int i = 0; i < int(v.size()); i++)
    if (status[i])
      v[j++] = v[i];
  v.resize(j);
}

void Estimator::updateLatestStates(frame &latest_frame)
{

  latest_time=latest_frame.frame_time;
  rel_key_time=key_frame.frame_time;
  Matrix3d Rwb=latest_frame.w_R_c*ric[0].transpose();
  Matrix3d Rwk=key_frame.w_R_c*ric[0].transpose();
  latest_Q=Quaterniond(Rwb);
  latest_P=latest_frame.w_t_c-Rwb*tic[0];
  Vector3d key_pos=key_frame.w_t_c-Rwk*tic[0];
  latest_rel_P=Rwk.transpose()*(latest_P-key_pos);
  latest_rel_Q=Quaterniond(Rwk.transpose()*Rwb);
  latest_pointcloud=latest_frame.xyz;
}

void Estimator::triangulatePoint(Eigen::Matrix<double, 3, 4> &Pose0, Eigen::Matrix<double, 3, 4> &Pose1,
                                 Eigen::Vector2d &point0, Eigen::Vector2d &point1,
                                 Eigen::Vector3d &point_3d)
{
  Eigen::Matrix4d design_matrix = Eigen::Matrix4d::Zero();
  design_matrix.row(0) = point0[0] * Pose0.row(2) - Pose0.row(0);
  design_matrix.row(1) = point0[1] * Pose0.row(2) - Pose0.row(1);
  design_matrix.row(2) = point1[0] * Pose1.row(2) - Pose1.row(0);
  design_matrix.row(3) = point1[1] * Pose1.row(2) - Pose1.row(1);
  Eigen::Vector4d triangulated_point;
  triangulated_point = design_matrix.jacobiSvd(Eigen::ComputeFullV).matrixV().rightCols<1>();
  point_3d(0) = triangulated_point(0) / triangulated_point(3);
  point_3d(1) = triangulated_point(1) / triangulated_point(3);
  point_3d(2) = triangulated_point(2) / triangulated_point(3);
}

double Estimator::reprojectionError(Matrix3d &R, Vector3d &t, cv::Point3f &key_pts_3d, cv::Point2f &cur_pts_2d)
{
  Vector3d pt1(key_pts_3d.x, key_pts_3d.y, key_pts_3d.z);
  Vector3d pt2 = R * pt1 + t;
  pt2 = pt2 / pt2[2];
  return sqrt(pow(pt2[0] - cur_pts_2d.x, 2) + pow(pt2[1] - cur_pts_2d.y, 2));
}

vector<cv::Point2f> Estimator::undistortedPts(vector<cv::Point2f> &pts, camodocal::CameraPtr cam)
{
  vector<cv::Point2f> un_pts;
  for (unsigned int i = 0; i < pts.size(); i++)
  {
    Eigen::Vector2d a(pts[i].x, pts[i].y);
    Eigen::Vector3d b;
    cam->liftProjective(a, b);
    un_pts.push_back(cv::Point2f(b.x() / b.z(), b.y() / b.z()));
  }
  return un_pts;
}
