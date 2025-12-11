//
// created by huws 2025.11.27
//

#pragma once
#include <ceres/ceres.h>
#include <eigen3/Eigen/Dense>
#include <iostream>
// #include <ros/assert.h>

#include "../estimator/parameters.h"
#include "../utility/utility.h"

struct WheelVelMeasurement
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    double t;                        // 关键帧时间（不是必须，调试方便）
    Eigen::Vector3d vel_imu;         // IMU坐标系下的线速度 (vx, vy, vz)
    Eigen::Matrix3d sqrt_info;       // 3x3 信息矩阵的平方根

    WheelVelMeasurement()
    {
        t = 0.0;
        vel_imu.setZero();
        sqrt_info.setIdentity();
    }
};

// 残差维度 3，参数块：Pose(7) + SpeedBias(9)
class WheelVelFactor : public ceres::SizedCostFunction<3, 7, 9>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    WheelVelFactor(const Eigen::Vector3d &vel_meas_I,
                   const Eigen::Matrix3d &sqrt_info)
        : vel_meas_I_(vel_meas_I), sqrt_info_(sqrt_info)
    {}

    virtual bool Evaluate(double const *const *parameters,
                          double *residuals,
                          double **jacobians) const
    {
        // ---------------------------
        // 1. 解析参数
        // pose: [Px, Py, Pz, qx, qy, qz, qw]
        const double *pose = parameters[0];
        Eigen::Vector3d P(pose[0], pose[1], pose[2]);
        Eigen::Quaterniond Q(pose[6], pose[3], pose[4], pose[5]); // 注意顺序要和工程一致
        // Q.normalize();

        // speedbias: [Vx, Vy, Vz, Bax, Bay, Baz, Bgx, Bgy, Bgz]
        const double *speedbias = parameters[1];
        Eigen::Vector3d V(speedbias[0], speedbias[1], speedbias[2]);

        // ---------------------------
        // 2. 预测量：IMU坐标系下的速度
        Eigen::Matrix3d R_WI = Q.toRotationMatrix();
        Eigen::Vector3d v_pred_I = R_WI.transpose() * V;  // v^I = R^T * V^W

        // ---------------------------
        // 3. 残差 = v_pred_I - v_meas_I
        Eigen::Map<Eigen::Matrix<double, 3, 1>> res(residuals);
        res = v_pred_I - vel_meas_I_;

        // 加权
        res = sqrt_info_ * res;

        // ---------------------------
        // 4. Jacobians（如果 ceres 不需要，可以不填；但 VINS 一般会手写）
        if (jacobians)
        {
            // 对 pose 的 Jacobian（只对 Q 有影响，P 与速度观测无关）
            // v_pred_I = R^T * V
            // 对小旋转 δθ（右乘扰动）有：
            // R(δθ)^T ≈ (I - [δθ]_x) * R^T
            // => δv_pred = - [R^T * V]_x * δθ
            Eigen::Vector3d v_I = v_pred_I; // = R^T * V

            Eigen::Matrix3d J_v_q = -Utility::skewSymmetric(v_I); // w.r.t.小旋转(3)

            // 对速度的 Jacobian：
            // v_pred_I = R^T * V  =>  dv/dV = R^T
            Eigen::Matrix3d J_v_V = R_WI.transpose();

            // 乘上 sqrt_info
            J_v_q   = sqrt_info_ * J_v_q;
            J_v_V   = sqrt_info_ * J_v_V;

            // ---------------- pose (7) ----------------
            if (jacobians[0])
            {
                Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J(jacobians[0]);
                J.setZero();
                // [Px, Py, Pz, qx, qy, qz, qw]
                // 这里只对旋转的3维增量有导数，怎么填到4元数参数的 4 维上，
                // 要跟工程中使用的 local parameterization 对齐。
                //
                // 在 VINS 中 pose 通常绑定了一个 LocalParameterization，
                // 它内部处理 4元数的“3维扰动”。所以这里可以只填前3列为0，
                // 后4列用 J_v_q * ∂θ/∂q 的近似方式，或者简单粗暴：把
                // J_v_q 写到 [3..5]，剩下给0，让 local parameterization 去搞。
                //
                // 简化做法：假设 LocalParameterization 只使用 qx,qy,qz 的扰动，
                // 忽略 qw 的导数：
                J.block<3, 3>(0, 3) = J_v_q;
                // 其余保持 0
            }

            // ---------------- speedbias (9) ----------------
            if (jacobians[1])
            {
                Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>> J(jacobians[1]);
                J.setZero();
                // [Vx, Vy, Vz, Bax, Bay, Baz, Bgx, Bgy, Bgz]
                J.block<3, 3>(0, 0) = J_v_V;
                // 对 bias 暂不施加约束
            }
        }

        return true;

    }

private:
    Eigen::Vector3d vel_meas_I_;   // 轮速在 IMU 坐标系下的速度观测
    Eigen::Matrix3d sqrt_info_;    // 信息矩阵的平方根
};