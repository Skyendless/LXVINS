#pragma once
#include <ceres/ceres.h>
#include <eigen3/Eigen/Dense>
#include <iostream>
#include <ros/assert.h>

#include "../estimator/parameters.h"
#include "../utility/utility.h"

class ZUPTError : public ceres::SizedCostFunction<12, 7, 9, 7, 9>
{
public:
    ZUPTError(double weight) : weight_(weight) {}

    virtual bool Evaluate(double const *const *parameters,
                          double *residuals,
                          double **jacobians) const override
    {
        Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
        Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

        Eigen::Vector3d Vi(parameters[1][0], parameters[1][1], parameters[1][2]);
        Eigen::Vector3d Bai(parameters[1][3], parameters[1][4], parameters[1][5]);
        Eigen::Vector3d Bgi(parameters[1][6], parameters[1][7], parameters[1][8]);

        Eigen::Vector3d Pj(parameters[2][0], parameters[2][1], parameters[2][2]);
        Eigen::Quaterniond Qj(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);

        Eigen::Vector3d Vj(parameters[3][0], parameters[3][1], parameters[3][2]);
        Eigen::Vector3d Baj(parameters[3][3], parameters[3][4], parameters[3][5]);
        Eigen::Vector3d Bgj(parameters[3][6], parameters[3][7], parameters[3][8]);

        Eigen::Map<Eigen::Matrix<double, 12, 1>> res(residuals);
        res.block<3, 1>(0, 0) = weight_ * 2 * ((Qi.inverse() * Qj)).vec();
        res.block<3, 1>(3, 0) = weight_ * Vi;
        res.block<3, 1>(6, 0) = weight_ * Vj;
        res.block<3, 1>(9, 0) = weight_ * (Pj - Pi);

        if (jacobians)
        {
            if (jacobians[0])
            {
                Eigen::Map<Eigen::Matrix<double, 12, 7, Eigen::RowMajor>> J_pose_i(jacobians[0]);
                J_pose_i.setZero();
                J_pose_i.block<3, 3>(0, 3) = -weight_ * (Utility::Qleft(Qj.inverse() * Qi)).bottomRightCorner<3, 3>();
                J_pose_i.block<3, 3>(9, 0) = -weight_ * Eigen::Matrix3d::Identity();
            }
            if (jacobians[1])
            {
                Eigen::Map<Eigen::Matrix<double, 12, 9, Eigen::RowMajor>> J_speed_bias_i(jacobians[1]);
                J_speed_bias_i.setZero();
                J_speed_bias_i.block<3, 3>(3, 0) = weight_ * Eigen::Matrix3d::Identity();
            }
            if (jacobians[2])
            {
                Eigen::Map<Eigen::Matrix<double, 12, 7, Eigen::RowMajor>> J_pose_j(jacobians[2]);
                J_pose_j.setZero();
                J_pose_j.block<3, 3>(0, 3) = weight_ * Utility::Qleft(Qi.inverse() * Qj).bottomRightCorner<3, 3>();
                J_pose_j.block<3, 3>(9, 0) = weight_ * Eigen::Matrix3d::Identity();
            }
            if (jacobians[3])
            {
                Eigen::Map<Eigen::Matrix<double, 12, 9, Eigen::RowMajor>> J_speed_bias_j(jacobians[3]);
                J_speed_bias_j.setZero();
                J_speed_bias_j.block<3, 3>(3, 0) = weight_ * Eigen::Matrix3d::Identity();
            }
        }

        // LOG(INFO) << "aaaaaaaaaa:" << res;

        return true;
    }

private:
    double weight_;
};
