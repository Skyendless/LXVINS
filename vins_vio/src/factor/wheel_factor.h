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

struct WheelDrState
{
    double t;                        // 时间戳
    Eigen::Vector3d Pw_I;           // DR 推出来的 IMU 在 world 下的位置
    Eigen::Quaterniond Qw_I;        // DR 推出来的 IMU 姿态 (world<-IMU)
    // 可选：如果你有速度也可以加上
    // Eigen::Vector3d Vw_I;
};

// 轮速测量结构：注意这里的 delta_p_imu / delta_v_imu
// 已经是在 IMU 坐标系下的量（你外面算好再塞进来）
struct WheelOdomMeasurement {
    Eigen::Vector3d    delta_p_imu;   // IMU_i frame 下的 ΔP(i->j)
    Eigen::Vector3d    delta_v_imu;   // IMU_i frame 下的 ΔV(i->j) / 或平均速度
    Eigen::Quaterniond delta_q_imu;   // IMU_i frame 下的 ΔQ(i->j)
    double             dt;            // t_j - t_i
    
    Eigen::Matrix<double, 9, 9> sqrt_info;
};

class WheelDrFactor : public ceres::SizedCostFunction<9, 7, 9, 7, 9>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    WheelDrFactor(const WheelOdomMeasurement& meas)
        : meas_(meas)
    {}

    virtual ~WheelDrFactor() {}

    // Ceres 调用接口
    virtual bool Evaluate(double const* const* parameters,
                          double* residuals,
                          double** jacobians) const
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

        double dt = meas_.dt;
        // if (dt <= 1e-6)
        // {
        //     residuals.setZero();
        //     return;
        // }

        // --- 预测 ΔP / ΔV ---
        Eigen::Vector3d dp_w = Pj - Pi - Vi * dt - 0.5 * G * dt * dt;
        Eigen::Vector3d dv_w = Vj - Vi - G * dt;

        Eigen::Matrix3d R_wi = Qi.toRotationMatrix();  // world <- IMU_i
        Eigen::Matrix3d R_iw = R_wi.transpose();       // IMU_i <- world

        Eigen::Vector3d dp_i_pred = R_iw * dp_w;
        Eigen::Vector3d dv_i_pred = R_iw * dv_w;

        // --- 测量项（独立 DR 已经转到了 IMU_i 系） ---
        Eigen::Vector3d dp_i_meas = meas_.delta_p_imu;
        Eigen::Vector3d dv_i_meas = meas_.delta_v_imu;

        Eigen::Quaterniond dQ_meas = meas_.delta_q_imu;

        // --- 预测旋转 ΔQ_pred = Qi^* * Qj ---
        Eigen::Quaterniond dQ_pred = Qi.inverse() * Qj;

        // 旋转残差：dq = dQ_meas^{-1} * dQ_pred
        Eigen::Quaterniond dq = dQ_meas.inverse() * dQ_pred;
        Eigen::Vector3d r_q = 2.0 * dq.vec();

        // --- 位置 / 速度残差 ---
        Eigen::Vector3d r_p = dp_i_pred - dp_i_meas;
        Eigen::Vector3d r_v = dv_i_pred - dv_i_meas;

        Eigen::Map<Eigen::Matrix<double, 9, 1>> residual(residuals);
        residual.block<3, 1>(O_P, 0) = r_p;
        residual.block<3, 1>(O_R, 0) = r_q;
        residual.block<3, 1>(O_V, 0) = r_v;
        Eigen::Matrix<double, 9, 9> sqrt_info_tmp = meas_.sqrt_info;
        residual = sqrt_info_tmp * residual;
        // std::cout<<"Wheel Factor residual: "<<residual.transpose()<<std::endl;

        if (jacobians)
        {
            if (jacobians[0])
            {
                Eigen::Map<Eigen::Matrix<double, 9, 7, Eigen::RowMajor>> J_pose_i(jacobians[0]);
                J_pose_i.setZero();
                // r_p w.r.t Pi：-R_i^T
                J_pose_i.block<3,3>(O_P, O_P) = -R_iw;

                // r_p w.r.t Qi：完全照 imu factor 写
                J_pose_i.block<3,3>(O_P, O_R) = Utility::skewSymmetric(Qi.inverse() * (0.5 * G * dt * dt + Pj - Pi - Vi * dt));

                // r_q w.r.t Qi：小角度近似 -I
                J_pose_i.block<3,3>(O_R, O_R) = -Eigen::Matrix3d::Identity();
                // J_pose_i.block<3,3>(O_R, O_R) = -(Utility::Qleft(Qj.inverse() * Qi) * Utility::Qright(dQ_meas)).bottomRightCorner<3, 3>();

                // r_v w.r.t Qi：- [ Qi^{-1} * (Vj - Vi - G*dt) ]_x  == -skew(dv_i_pred)
                // Eigen::Vector3d term_v = Qi.inverse() * (Vj - Vi - G * dt);
                J_pose_i.block<3,3>(O_V, O_R) = -Utility::skewSymmetric(Qi.inverse() * (G * dt + Vj - Vi));

                J_pose_i = sqrt_info_tmp * J_pose_i;
            }
            if (jacobians[1])
            {
                Eigen::Map<Eigen::Matrix<double, 9, 9, Eigen::RowMajor>> J_speed_bias_i(jacobians[1]);
                J_speed_bias_i.setZero();

                // r_p 对 Vi：-R_i^T * dt
                J_speed_bias_i.block<3,3>(O_P, 0) = -R_iw * dt;

                // r_v 对 Vi：-R_i^T
                J_speed_bias_i.block<3,3>(O_V, 0) = -R_iw;

                // 本 factor 没用 Ba/Bg，就全 0
                J_speed_bias_i = sqrt_info_tmp * J_speed_bias_i;
            }
            if (jacobians[2])
            {
                Eigen::Map<Eigen::Matrix<double, 9, 7, Eigen::RowMajor>> J_pose_j(jacobians[2]);
                J_pose_j.setZero();

                // r_p 对 Pj：R_i^T
                J_pose_j.block<3,3>(O_P, O_P) = R_iw;

                // r_q 对 Qj：+I
                J_pose_j.block<3,3>(O_R, O_R) = Eigen::Matrix3d::Identity();

                J_pose_j = sqrt_info_tmp * J_pose_j;
            }
            if (jacobians[3])
            {
                Eigen::Map<Eigen::Matrix<double, 9, 9, Eigen::RowMajor>> J_speed_bias_j(jacobians[3]);
                J_speed_bias_j.setZero();

                // r_v 对 Vj：R_i^T
                J_speed_bias_j.block<3,3>(O_V, 0) = R_iw;

                J_speed_bias_j = sqrt_info_tmp * J_speed_bias_j;
            }
        }

        // LOG(INFO) << "aaaaaaaaaa:" << res;

        return true;
    }

private:
    WheelOdomMeasurement meas_;
};

