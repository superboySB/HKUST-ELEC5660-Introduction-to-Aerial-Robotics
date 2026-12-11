#pragma once
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <vector>
#include <cmath>

// Input pixels must already be undistorted with the supplied intrinsic matrix.
inline bool solvePnP(const std::vector<cv::Point3f>& points, const std::vector<cv::Point2f>& pixels,
                     const cv::Mat& K, Eigen::Matrix3d& R, Eigen::Vector3d& T) {
    const int n = static_cast<int>(points.size());
    if (pixels.size() != points.size() || n < 4) return false;
    Eigen::MatrixXd world(n, 3);
    for (int i=0; i<n; ++i) world.row(i) << points[i].x, points[i].y, points[i].z;
    const Eigen::RowVector3d center = world.colwise().mean();
    Eigen::JacobiSVD<Eigen::MatrixXd> shape(world.rowwise()-center,Eigen::ComputeFullV);
    if (shape.singularValues()(1) < 1e-9) return false;
    const bool planar = shape.singularValues()(2) < 1e-7*shape.singularValues()(0);
    if (!planar && n < 6) return false;
    Eigen::Matrix3d basis = shape.matrixV();
    basis.col(2) = basis.col(0).cross(basis.col(1));
    const int dim = planar ? 3 : 4;
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(2*n,3*dim);
    cv::Mat invK = K.inv();
    for (int i=0; i<n; ++i) {
        cv::Mat pixel = (cv::Mat_<double>(3,1) << pixels[i].x,pixels[i].y,1.);
        cv::Mat ray = invK*pixel;
        Eigen::RowVectorXd X(dim);
        if (planar) X.head(2) = (world.row(i)-center)*basis.leftCols(2);
        else X.head(3) = world.row(i)-center;
        X(dim-1) = 1.;
        A.block(i*2,0,1,dim)=X;
        A.block(i*2+1,dim,1,dim)=X;
        A.block(i*2,2*dim,1,dim)=-ray.at<double>(0)/ray.at<double>(2)*X;
        A.block(i*2+1,2*dim,1,dim)=-ray.at<double>(1)/ray.at<double>(2)*X;
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A,Eigen::ComputeFullV);
    Eigen::VectorXd h=svd.matrixV().rightCols(1);
    Eigen::MatrixXd P=Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>>(h.data(),3,dim);
    if (P(2,dim-1)<0) P=-P;
    Eigen::Matrix3d guess;
    double scale;
    if (planar) {
        scale=(P.col(0).norm()+P.col(1).norm())/2.;
        guess.leftCols(2)=P.leftCols(2)/scale;
        guess.col(2)=guess.col(0).cross(guess.col(1));
        guess=guess*basis.transpose();
    } else {
        guess=P.leftCols(3);
        scale=guess.jacobiSvd().singularValues().mean();
    }
    Eigen::JacobiSVD<Eigen::Matrix3d> rigid(guess,Eigen::ComputeFullU|Eigen::ComputeFullV);
    Eigen::Matrix3d sign=Eigen::Matrix3d::Identity();
    sign(2,2)=(rigid.matrixU()*rigid.matrixV().transpose()).determinant();
    R=rigid.matrixU()*sign*rigid.matrixV().transpose();
    T=P.col(dim-1)/scale-R*center.transpose();
    return R.allFinite() && T.allFinite();
}
