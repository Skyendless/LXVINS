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

// AutoDiff functor：只负责算残差，Jacobian 交给 ceres 自动算
struct WheelOdomFactorAutoDiff {
    WheelOdomFactorAutoDiff(const WheelOdomMeasurement& meas)
        : meas_(meas) {}

    template <typename T>
    bool operator()(const T* const para_Pose_i,
                    const T* const para_SpeedBias_i,
                    const T* const para_Pose_j,
                    const T* const para_SpeedBias_j,
                    T* residuals) const
    {
        using Vec3T  = Eigen::Matrix<T,3,1>;
        using Mat3T  = Eigen::Matrix<T,3,3>;
        using Vec9T  = Eigen::Matrix<T,9,1>;
        using Mat9T  = Eigen::Matrix<T,9,9>;

        // --- 1) 解析状态 ---
        // Pose i
        Vec3T Pi(para_Pose_i[0], para_Pose_i[1], para_Pose_i[2]);
        Eigen::Quaterniond Qi(para_Pose_i[6], para_Pose_i[3], para_Pose_i[4], para_Pose_i[5]); // w, x, y, z

        // Pose j
        Vec3T Pj(para_Pose_j[0], para_Pose_j[1], para_Pose_j[2]);
        Eigen::Quaterniond Qj(para_Pose_j[6], para_Pose_j[3], para_Pose_j[4], para_Pose_j[5]);

        // Speed i / j
        Vec3T Vi(para_SpeedBias_i[0], para_SpeedBias_i[1], para_SpeedBias_i[2]);
        Vec3T Vj(para_SpeedBias_j[0], para_SpeedBias_j[1], para_SpeedBias_j[2]);

        // 重力（世界系）
        Vec3T g_w(T(G(0)), T(G(1)), T(G(2)));

        T dt = T(meas_.dt);
        if (dt <= T(1e-6))
        {
            // 时间间隔太小，残差直接设为 0，避免数值问题
            for (int k = 0; k < 9; ++k)
                residuals[k] = T(0);
            return true;
        }

        // --- 2) 预测项：从状态预测 ΔP/ΔV/ΔQ ---

        // 世界系下 ΔP、ΔV
        //   Pj = Pi + Vi*dt + 0.5*g*dt^2 + R_i * ΔP_imu
        // => ΔP_world = Pj - Pi - Vi*dt - 0.5*g*dt^2
        Vec3T dp_w = Pj - Pi - Vi * dt - T(0.5) * g_w * dt * dt;

        //   Vj = Vi + g*dt + R_i * ΔV_imu
        // => ΔV_world = Vj - Vi - g*dt
        Vec3T dv_w = Vj - Vi - g_w * dt;

        // 转到 IMU_i 坐标系下
        Mat3T R_wi = Qi.toRotationMatrix();   // world <- IMU_i
        Mat3T R_iw = R_wi.transpose();        // IMU_i <- world

        Vec3T dp_i_pred = R_iw * dp_w;
        Vec3T dv_i_pred = R_iw * dv_w;

        // 预测相对旋转 ΔQ_pred = Q_i^* * Q_j
        Eigen::Quaterniond dQ_pred = Qi.inverse() * Qj;
        dQ_pred.normalize();

        // --- 3) 测量项（外部独立 DR 提供，已在 IMU_i 坐标系下） ---
        Vec3T dp_i_meas = meas_.delta_p_imu.cast<T>();
        Vec3T dv_i_meas = meas_.delta_v_imu.cast<T>();

        Eigen::Quaternion<T> dQ_meas(
            T(meas_.delta_q_imu.w()),
            T(meas_.delta_q_imu.x()),
            T(meas_.delta_q_imu.y()),
            T(meas_.delta_q_imu.z()));
        dQ_meas.normalize();

        // --- 4) 残差：预测 - 测量 ---

        // 位置 / 速度残差（都在 IMU_i frame）
        Vec3T r_p = dp_i_pred - dp_i_meas;
        Vec3T r_v = dv_i_pred - dv_i_meas;

        // 旋转残差：类似 IMUFactor，2 * (dq.vec())
        // err_q = ΔQ_meas^{-1} * ΔQ_pred
        Eigen::Quaterniond dq = dQ_meas.conjugate() * dQ_pred;
        // dq.normalize();
        Vec3T r_q = T(2.0) * Vec3T(dq.vec().x(), dq.vec().y(), dq.vec().z());

        // 拼成 9 维残差
        Vec9T r;
        r.template segment<3>(0) = r_p;
        r.template segment<3>(3) = r_q;
        r.template segment<3>(6) = r_v;

        std::cout << "WheelOdom Factor residual 1111: " << r.transpose() << std::endl;

        // --- 5) 信息矩阵（sqrt_info）加权 ---
        Mat9T sqrt_info_T = meas_.sqrt_info.cast<T>();
        std::cout << "WheelOdom Factor sqrt_info: \n" << sqrt_info_T << std::endl;    

        Vec9T r2 = sqrt_info_T * r;

        std::cout << "WheelOdom Factor residual 2222: " << r2.transpose() << std::endl;
        
        for (int k = 0; k < 9; ++k)
            residuals[k] = r2[k];

        return true;
    }

    WheelOdomMeasurement meas_;
};

// 方便创建的工厂函数
inline ceres::CostFunction* CreateWheelOdomFactorAutoDiff(const WheelOdomMeasurement& meas)
{
    // 残差维度 9，参数块维度：7,9,7,9（和 IMUFactor 完全一致）
    return new ceres::AutoDiffCostFunction<WheelOdomFactorAutoDiff, 9, 7, 9, 7, 9>(
        new WheelOdomFactorAutoDiff(meas));
}
