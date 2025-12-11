/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "estimator.h"
#include "../utility/visualization.h"

// Vector3d odom_velocity_in_world;

Estimator::Estimator(): f_manager{Rs}
{
    LOG(INFO) << "init begins";

    for (int i = 0; i < WINDOW_SIZE + 1; i++)
    {
        pre_integrations[i] = nullptr;
    }
    
    tmp_pre_integration = nullptr;
    last_marginalization_info = nullptr;

    initThreadFlag = false;
    clearState();

    LOG(INFO) << "estimator init success";
}

Estimator::~Estimator()
{
    if (MULTIPLE_THREAD)
    {
        processThread.join();
        printf("join thread \n");
    }
}

void Estimator::clearState()
{
    mProcess.lock();
    clearStateWithoutLock(true);
    dynamic_init = false;
    mProcess.unlock();
}

void Estimator::clearStateWithoutLock(bool is_clear_extrinsic_param)
{
    // sleep 500 ms
    // log_info("system reboot sleep 0.8s.\n");
    usleep(5*1000);

    while(!accBuf.empty())
        accBuf.pop();
    while(!gyrBuf.empty())
        gyrBuf.pop();
    while(!featureBuf.empty())
        featureBuf.pop();

    prevTime = -1;
    curTime = 0;
    openExEstimation = 0;
    initP = Eigen::Vector3d(0, 0, 0);
    initR = Eigen::Matrix3d::Identity();
    inputImageCnt = 0;
    initFirstPoseFlag = false;

    init_acc_deque_.clear();
    init_gyro_deque_.clear();

    for (int i = 0; i < WINDOW_SIZE + 1; i++)
    {
        Rs[i].setIdentity();
        Ps[i].setZero();
        Vs[i].setZero();
        Bas[i].setZero();
        Bgs[i].setZero();
        dt_buf[i].clear();
        linear_acceleration_buf[i].clear();
        angular_velocity_buf[i].clear();

        if (pre_integrations[i] != nullptr)
        {
            delete pre_integrations[i];
        }
        pre_integrations[i] = nullptr;
    }

    if (is_clear_extrinsic_param)
    {
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            tic[i] = Vector3d::Zero();
            ric[i] = Matrix3d::Identity();
        }
    }

    first_imu = false,
    sum_of_back = 0;
    sum_of_front = 0;
    frame_count = 0;
    solver_flag = INITIAL;
    initial_timestamp = 0;
    all_image_frame.clear();

    if (tmp_pre_integration != nullptr)
        delete tmp_pre_integration;
    if (last_marginalization_info != nullptr)
        delete last_marginalization_info;

    tmp_pre_integration = nullptr;
    last_marginalization_info = nullptr;
    last_marginalization_parameter_blocks.clear();

    f_manager.clearState();

    // failure_occur = 0;

    first_start_non_linear = true;
}

void Estimator::setParameter()
{
    mProcess.lock();
    setParameterWithoutLock();
    dynamic_init_g = G;
    mProcess.unlock();
}

void Estimator::setParameterWithoutLock()
{
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        tic[i] = TIC[i];
        ric[i] = RIC[i];
        cout << " exitrinsic cam " << i << endl  << ric[i] << endl << tic[i].transpose() << endl;
    }
    f_manager.setRic(ric);
    ProjectionTwoFrameOneCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionTwoFrameTwoCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    ProjectionOneFrameTwoCamFactor::sqrt_info = FOCAL_LENGTH / 1.5 * Matrix2d::Identity();
    td = TD;
    g = G;
    cout << "set g " << g.transpose() << endl;
    featureTracker.readIntrinsicParameter(CAM_NAMES);

    std::cout << "MULTIPLE_THREAD is " << MULTIPLE_THREAD << '\n';
    if (MULTIPLE_THREAD && !initThreadFlag)
    {
        initThreadFlag = true;
        processThread = std::thread(&Estimator::processMeasurements, this);
        LOG(INFO) << "init process thread";
    }
}

void Estimator::changeSensorType(int use_imu, int use_stereo)
{
    bool restart = false;
    mProcess.lock();
    if(!use_imu && !use_stereo)
        printf("at least use two sensors! \n");
    else
    {
        if(USE_IMU != use_imu)
        {
            USE_IMU = use_imu;
            if(USE_IMU)
            {
                // reuse imu; restart system
                restart = true;
            }
            else
            {
                if (last_marginalization_info != nullptr)
                    delete last_marginalization_info;

                tmp_pre_integration = nullptr;
                last_marginalization_info = nullptr;
                last_marginalization_parameter_blocks.clear();
            }
        }
        
        STEREO = use_stereo;
        printf("use imu %d use stereo %d\n", USE_IMU, STEREO);
    }
    mProcess.unlock();
    if(restart)
    {
        clearState();
        setParameter();
    }
}

void Estimator::inputImage(double t, const cv::Mat &_img, const cv::Mat &_img1, int img_seq)
{
    inputImageCnt++;
    map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> featureFrame;

    // TicToc featureTrackerTime;
    if(_img1.empty())
        featureFrame = featureTracker.trackImage(t, _img);
    else
        featureFrame = featureTracker.trackImage(t, _img, _img1);
    // printf("featureTracker time: %f\n", featureTrackerTime.toc());

    if (SHOW_TRACK)
    {
        cv::Mat imgTrack = featureTracker.getTrackImage();
        pubTrackImage(imgTrack, t);
    }
    
    if(MULTIPLE_THREAD)  
    {     
        if(inputImageCnt % 2 == 0)
        {
            // printf("img_seq is %d.\n", img_seq);
            mBuf.lock();
            featureBuf.push(make_pair(t, featureFrame));
            if(featureBuf.size()>2)
            {
                printf("featureBuf.size() is : %d.\n", featureBuf.size());
            }
            mBuf.unlock();
        }
    }
    else
    {
        mBuf.lock();
        featureBuf.push(make_pair(t, featureFrame));
        mBuf.unlock();
        TicToc processTime;
        processMeasurements();
        printf("process time: %f\n", processTime.toc());
    }
    
}

void Estimator::inputIMU(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity)
{
    mBuf.lock();
    accBuf.push(make_pair(t, linearAcceleration));
    gyrBuf.push(make_pair(t, angularVelocity));
    //printf("input imu with time %f \n", t);
    mBuf.unlock();

    if (solver_flag == NON_LINEAR)
    {
        mPropagate.lock();
        fastPredictIMU(t, linearAcceleration, angularVelocity);
        pubLatestOdometry(latest_P, latest_Q, latest_V, t);

        // std_msgs::Header header;
        // header.frame_id = "world";
        // header.stamp = ros::Time(t);
        // pubCurTF(*this, header);

        // double cur_time = ros::Time::now().toSec();
        // // OUTPUT_FOLDER = "/userdata/vins_output/imu_predict_pose.csv";
        // std::string OUTPUT_PATH = OUTPUT_FOLDER + "imu_predict_pose.csv";
        // ofstream foutC(OUTPUT_PATH, ios::app);
        // foutC.setf(ios::fixed, ios::floatfield);
        // foutC.precision(6);
        // foutC << header.stamp.toSec() << ","
        //     << cur_time << ","
        //     << latest_P.x() << ","
        //     << latest_P.y() << ","
        //     << latest_P.z() << ","
        //     << latest_V.x() << ","
        //     << latest_V.y() << ","
        //     << latest_V.z() << ","
        //     << latest_Q.x() << ","
        //     << latest_Q.y() << ","
        //     << latest_Q.z() << ","
        //     << latest_Q.w() << endl;
        // foutC.close();

        mPropagate.unlock();

    }
}

void Estimator::inputWheelOdom(double t, const Eigen::Vector3d &wheel_P, const Eigen::Quaterniond &wheel_Q)
{
    static Eigen::Vector3d last_Odom_Pred = Eigen::Vector3d::Zero();
    if (solver_flag == NON_LINEAR)
    {
        double dt = t - latest_odom_time;
        Eigen::Matrix3d R_WI = latest_Q.toRotationMatrix();
        Eigen::Matrix3d R_WB = R_WI * RIB;
        Cal_Odom_Q = R_WB;
        Eigen::Vector3d delta_P;
        Eigen::Vector3d delta_P_tmp = latest_odom_Q.inverse() * (wheel_P - latest_odom_P);
        if (delta_P_tmp.x()>=0) {
            delta_P = {delta_P_tmp.norm(), 0, 0};
        }
        else {
            delta_P = {-delta_P_tmp.norm(), 0, 0};
        }
        Cal_Odom_P += Cal_Odom_Q*delta_P;
        // Odom_Q_pred = latest_Q
        Odom_P_pred = Cal_Odom_Q * (-RIB.transpose()*TIB) + Cal_Odom_P;

        // fastPredictWheelOdom(t, wheel_P, wheel_Q);
        // pubWheelOdomPredict(Cal_Odom_P, Cal_Odom_Q, t);
        pubWheelOdomPredict(Odom_P_pred, latest_Q, t);
        std::lock_guard<std::mutex> lock(m_wheel_dr);
        wheel_dr_buf_.emplace_back(WheelDrState{t, Odom_P_pred, latest_Q});
        if (wheel_dr_buf_.size() > 500)
        {
            wheel_dr_buf_.pop_front();
        }
        // Eigen::Vector3d v_wi = (Odom_P_pred - last_Odom_Pred) / dt;
        // WheelVelMeasurement cur_odom_vel;
        // cur_odom_vel.t = t;
        // cur_odom_vel.vel_imu = v_wi;
        // wheel_vel_buf_.emplace_back(cur_odom_vel);
        // if (wheel_vel_buf_.size() > 500)
        // {
        //     wheel_vel_buf_.pop_front();
        // }
    }

    // mBuf.lock();
    // WheelVelocityBuf.push(make_pair(t, wheel_pose));
    // mBuf.unlock();

    last_Odom_Pred = Odom_P_pred;
    latest_odom_P = wheel_P;
    latest_odom_Q = wheel_Q;
    latest_odom_time = t;
}

void Estimator::inputFeature(double t, const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &featureFrame)
{
    mBuf.lock();
    featureBuf.push(make_pair(t, featureFrame));
    mBuf.unlock();

    if(!MULTIPLE_THREAD)
        processMeasurements();
}


bool Estimator::getIMUInterval(double t0, double t1, vector<pair<double, Eigen::Vector3d>> &accVector, 
                                vector<pair<double, Eigen::Vector3d>> &gyrVector)
{
    if(accBuf.empty())
    {
        printf("not receive imu\n");
        return false;
    }
    //printf("get imu from %f %f\n", t0, t1);
    //printf("imu fornt time %f   imu end time %f\n", accBuf.front().first, accBuf.back().first);
    if(t1 <= accBuf.back().first)
    {
        while (accBuf.front().first <= t0)
        {
            accBuf.pop();
            gyrBuf.pop();
        }
        while (accBuf.front().first < t1)
        {
            accVector.push_back(accBuf.front());
            accBuf.pop();
            gyrVector.push_back(gyrBuf.front());
            gyrBuf.pop();
        }
        accVector.push_back(accBuf.front());
        gyrVector.push_back(gyrBuf.front());
    }
    else
    {
        printf("wait for imu\n");
        return false;
    }
    return true;
}

bool Estimator::computeWheelDeltaFromDr(double t0, double t1,
                                        Eigen::Vector3d& delta_p_imu,
                                        Eigen::Vector3d& delta_v_imu,
                                        Eigen::Quaterniond& delta_q_imu,
                                        double& dt_total)
{
    std::lock_guard<std::mutex> lock(m_wheel_dr);
    if (wheel_dr_buf_.size() < 2)
    {
        printf("[WheelFactor] wheel_dr_buf_ too small, size=%lu\n",
               wheel_dr_buf_.size());
        return false;
    }
    double t_first = wheel_dr_buf_.front().t;
    double t_last  = wheel_dr_buf_.back().t;
    printf("[WheelFactor] wheel_dr_buf_ size=%lu, first=%.6f, last=%.6f, request [%.6f, %.6f]\n",
           wheel_dr_buf_.size(), t_first, t_last, t0, t1);
    // 1) 所有 DR 都在 t1 之后（说明 DR 开始得比图像/IMU 晚）
    if (t_first > t1)
    {
        printf("[WheelFactor] ERROR: all DR states AFTER requested interval "
               "(first=%.6f > t1=%.6f)\n", t_first, t1);
        return false;
    }
    // 2) DR 数据还不够，最新的还没到 t1
    if (t_last < t1)
    {
        printf("[WheelFactor] DR not enough: last=%.6f < t1=%.6f, wait...\n",
               t_last, t1);
        return false;
    }
    // 3) 丢掉 t < t0 的旧数据
    // while (!wheel_dr_buf_.empty() && wheel_dr_buf_.front().t < t0)
    // {
    //     printf("[WheelFactor] pop front: old_t=%.6f (t0=%.6f)\n",
    //            wheel_dr_buf_.front().t, t0);
    //     wheel_dr_buf_.pop_front();
    // }
    // if (wheel_dr_buf_.size() < 2)
    // {
    //     printf("[WheelFactor] after pop, too small: size=%lu\n",
    //            wheel_dr_buf_.size());
    //     return false;
    // }
    // 4) 找 idx0 / idx1：满足 t >= t0, t >= t1 的第一个状态
    int idx0 = -1, idx1 = -1;
    for (int i = 0; i < (int)wheel_dr_buf_.size(); ++i)
    {
        if (wheel_dr_buf_[i].t >= t0)
        {
            idx0 = i;
            break;
        }
    }
    for (int i = 0; i < (int)wheel_dr_buf_.size(); ++i)
    {
        if (wheel_dr_buf_[i].t >= t1)
        {
            idx1 = i;
            break;
        }
    }
    if (idx0 == -1 || idx1 == -1 || idx1 <= idx0)
    {
        printf("[WheelFactor] cannot find valid DR segment: idx0=%d idx1=%d\n", idx0, idx1);
        return false;
    }
    const WheelDrState& s0 = wheel_dr_buf_[idx0];
    const WheelDrState& s1 = wheel_dr_buf_[idx1];
    dt_total = s1.t - s0.t;
    if (dt_total <= 1e-6)
    {
        printf("[WheelFactor] dt_total too small: %.9f\n", dt_total);
        return false;
    }
    // --- 位置/速度部分（和之前一致） ---
    // world 下位移
    Eigen::Vector3d dP_world = s1.Pw_I - s0.Pw_I;
    // R_wi0: world <- IMU_i
    Eigen::Matrix3d R_wi0 = s0.Qw_I.toRotationMatrix();
    Eigen::Matrix3d R_iw0 = R_wi0.transpose();   // IMU_i <- world
    // ΔP, ΔV 都在 ti 的 IMU 坐标系下
    delta_p_imu = R_iw0 * dP_world;
    delta_v_imu = delta_p_imu / dt_total;
    // --- 旋转部分 ΔQ (IMU_i frame) ---
    // 这里假设 Qw_I 表示 "IMU -> world"（和 VINS 的 Qi 含义一致）
    const Eigen::Quaterniond& Qw_i = s0.Qw_I;
    const Eigen::Quaterniond& Qw_j = s1.Qw_I;
    // 相对旋转：ΔQ_ij = Q_i^w * Q_w^j   （都为 IMU->world）
    Eigen::Quaterniond dq_ij = Qw_i.conjugate() * Qw_j;
    dq_ij.normalize();
    // 为了数值稳定，可以约定 w >= 0（可选）
    if (dq_ij.w() < 0.0)
        dq_ij.coeffs() *= -1.0;
    delta_q_imu = dq_ij;
    printf("[WheelFactor] OK dt=%.6f dP_world=[%.4f %.4f %.4f] dP_imu=[%.4f %.4f %.4f] "
           "dQ_imu=[w=%.5f x=%.5f y=%.5f z=%.5f]\n",
           dt_total,
           dP_world.x(), dP_world.y(), dP_world.z(),
           delta_p_imu.x(), delta_p_imu.y(), delta_p_imu.z(),
           delta_q_imu.w(), delta_q_imu.x(), delta_q_imu.y(), delta_q_imu.z());
    return true;
}

// bool Estimator::getWheelVelAt(const double query_t, Eigen::Vector3d &vel_imu, double t_tolerance)
// {
//     if (wheel_vel_buf_.empty())
//         return false;
//     // 记录当前找到的“最近时间差”
//     double best_dt = std::numeric_limits<double>::max();
//     int best_idx   = -1;
//     for (size_t k = 0; k < wheel_vel_buf_.size(); ++k)
//     {
//         double dt = std::fabs(wheel_vel_buf_[k].t - query_t);
//         if (dt < best_dt)
//         {
//             best_dt  = dt;
//             best_idx = static_cast<int>(k);
//         }
//     }
//     // 最近的那个如果还在容差范围内，就用它，否则认为没有合适的数据
//     if (best_idx >= 0 && best_dt <= t_tolerance)
//     {
//         vel_imu = wheel_vel_buf_[best_idx].vel_imu;  // 或 vel_B
//         printf("getWheelVelAt ok.\n");
//         return true;
//     }
//     else
//     {
//         printf("wheel odom data match failed!\n");
//         return false;
//     }
// }

bool Estimator::IMUAvailable(double t)
{
    // 如果我们处于 IMU 断流模式，就不等待 IMU，直接允许继续
    // if (is_in_imu_gap_)
    //     return true;

    if(!accBuf.empty() && t <= accBuf.back().first)
        return true;
    else
        return false;
}

void Estimator::processMeasurements()
{
    while (1)
    {
        //printf("process measurments\n");
        pair<double, map<int, vector<pair<int, Eigen::Matrix<double, 7, 1> > > > > feature;
        vector<pair<double, Eigen::Vector3d>> accVector, gyrVector;
        vector<pair<double, Eigen::Vector3d>> odomVelVector;
        if(!featureBuf.empty())
        {
            feature = featureBuf.front();
            curTime = feature.first + td;
            while(1)
            {
                if ((!USE_IMU  || IMUAvailable(feature.first + td)))
                    break;
                else
                {
                    printf("wait for imu ... \n");
                    if (! MULTIPLE_THREAD)
                        return;
                    std::chrono::milliseconds dura(5);
                    std::this_thread::sleep_for(dura);
                }
                // if (!USE_IMU)
                //     break;
                // if (IMUAvailable(curTime))
                //     break;
                // //如果图像时间已经比 last_imu_time 领先太多，就认为IMU卡住，不等了
                // if (curTime - latest_time >= IMU_GAP_THRESHOLD_FOR_WAIT)
                // {
                //     ROS_WARN("[IMU] stuck detected when waiting for imu (img_t - latest_time = %.3f). "
                //             "Process this frame as visual-only.", curTime - latest_time);
                //     break;
                // }
                // printf("wait for imu ... \n");
                // if (!MULTIPLE_THREAD)
                //     return;
                // std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }

            mBuf.lock();
            if(USE_IMU) {
                getIMUInterval(prevTime, curTime, accVector, gyrVector);
                // std::cout << " accVector size is : " << accVector.size() << std::endl;
            }
            // if (USE_ODOM) {
            //     getOdomInterval(prevTime, curTime, odomVelVector);
            //     // std::cout << " odomVelVector size is : " << odomVelVector.size() << std::endl;
            // }
            featureBuf.pop();
            mBuf.unlock();

            if(USE_IMU)
            {
                if(!initFirstPoseFlag)
                {
                    // initFirstPoseFlag = initFirstIMUPose(accVector, gyrVector);
                    if (!initFirstIMUPose(accVector, gyrVector))
                    {
                        if (MULTIPLE_THREAD)
                            continue;
                        else
                            break;
                    }
                }
                // processIMU data
                for(size_t i = 0; i < accVector.size(); i++)
                {
                    double dt;
                    if(i == 0)
                        dt = accVector[i].first - prevTime; //TODO:maybe lead a mistake
                    else if (i == accVector.size() - 1)
                        dt = curTime - accVector[i - 1].first;
                    else
                        dt = accVector[i].first - accVector[i - 1].first;
                    
                    processIMU(accVector[i].first, dt, accVector[i].second, gyrVector[i].second);
                }
            }

            mProcess.lock();
            processImage(feature.second, feature.first);
            prevTime = curTime;
            printStatistics(*this, 0);

            // std_msgs::Header header;
            // header.frame_id = "world";
            // header.stamp = ros::Time(feature.first);

            pubOdometry(*this, feature.first);
            // pubKeyPoses(*this, feature.first);
            // pubCameraPose(*this, header);
            pubPointCloud(*this, feature.first);
            pubKeyframe(*this);
            pubTF(*this, feature.first);

            mProcess.unlock();
        }

        if (! MULTIPLE_THREAD)
            break;

        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);
    }
}

bool Estimator::initFirstIMUPose(vector<pair<double, Eigen::Vector3d>> &accVector, vector<pair<double, Eigen::Vector3d>> &gyroVector)
{
    // log_info("init first imu pose\n");
    //return;
    if (dynamic_init)
    {
        printf("dynamic init \n");
        // 动态初始化
        // dynamic_init = false;
        // printf("averge acc %f %f %f\n", dynamic_init_g.x(), dynamic_init_g.y(), dynamic_init_g.z());
        // Matrix3d R0 = Utility::g2R(dynamic_init_g.normalized());
        // // double yaw = Utility::R2ypr(R0).x();
        // // R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
        // Rs[0] = R0;
        // // log_info("init R0:%f \n", Rs[0]);
        // LOG(INFO) << "init R0 " << endl << Rs[0] << endl;
        Eigen::Vector3d averAcc(0, 0, 0);
        int n = (int)accVector.size();
        for (size_t i = 0; i < accVector.size(); i++)
        {
            averAcc = averAcc + accVector[i].second;
        }
        averAcc = averAcc / n;
        if (fabs(averAcc.norm() - G.norm()) > 0.5)
        {
            printf("static init, large acc, init fail, delta g:%f \n", fabs(averAcc.norm() - G.norm()));
            initFirstPoseFlag = false;
            return false;
        }
        printf("averge acc %f %f %f\n", averAcc.x(), averAcc.y(), averAcc.z());
        Matrix3d R0 = Utility::g2R(averAcc);
        // double yaw = Utility::R2ypr(R0).x();
        // R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
        Rs[0] = R0;
        initFirstPoseFlag = true;
        dynamic_init = false;
    }
    else
    {
        // 静态初始化
        printf("static init \n");
        initFirstPoseFlag = StaticInitFirstIMUPose(accVector, gyroVector);
        if (!initFirstPoseFlag) {
            return false;
        }
        
        Eigen::Vector3d averAcc(0, 0, 0);
        int n = (int)accVector.size();
        for (size_t i = 0; i < accVector.size(); i++)
        {
            averAcc = averAcc + accVector[i].second;
        }
        averAcc = averAcc / n;
        if (fabs(averAcc.norm() - G.norm()) > 0.5)
        {
            printf("static init, large acc, init fail, delta g:%f \n", fabs(averAcc.norm() - G.norm()));
            initFirstPoseFlag = false;
            return false;
        }
        printf("averge acc %f %f %f\n", averAcc.x(), averAcc.y(), averAcc.z());
        Matrix3d R0 = Utility::g2R(averAcc);
        // double yaw = Utility::R2ypr(R0).x();
        // R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
        Rs[0] = R0;
    }

    return true;
}

bool Estimator::StaticInitFirstIMUPose(vector<pair<double, Eigen::Vector3d>> &accVector, vector<pair<double, Eigen::Vector3d>> &gyroVector)
{
    int init_imu_queue_max_size_ = 100;  // 初始化IMU队列最大长度
    double max_static_gyro_var = 0.5;     // 静态下陀螺测量方差
    double max_static_gyro_mean = 0.05;     // 静态下陀螺测量方差
    double max_static_acce_var = 0.05;    // 静态下加计测量方差
    double gravity_norm_ = 9.8;           // 重力大小

    // push 数据
    for(size_t i = 0; i < accVector.size(); i++)
    {
        init_acc_deque_.push_back(accVector[i].second);
        init_gyro_deque_.push_back(gyroVector[i].second);
    }
    // check data is enough
    if (init_acc_deque_.size() < init_imu_queue_max_size_) {
        printf(" Static IMU Init. Please wait 1 second imu data.\n");
        return false;
    }

    int len = init_acc_deque_.size();
    Eigen::Vector3d mean_acce = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
    for (const auto &imu_msg_i_tmp : init_acc_deque_) {
        mean_acce += imu_msg_i_tmp;
    }
    for (const auto &imu_msg_i_tmp : init_gyro_deque_) {
        mean_gyro += imu_msg_i_tmp;
    }
    mean_acce = mean_acce/len;
    mean_gyro = mean_gyro/len;

    LOG(INFO) << "去重力之前的 mean acce, 也就是加速度计的原始测量值: " << mean_acce.transpose();
    LOG(INFO) << "mean_acce.norm() is : " << mean_acce.norm();
    LOG(INFO) << "mean_gyro, 也就bg: " << mean_gyro.transpose();

    // 以acce均值为方向，取9.8长度为重力
    Eigen::Vector3d gravity_ = -mean_acce / mean_acce.norm() * gravity_norm_;

    Eigen::Vector3d guess_ba = Eigen::Vector3d::Zero();
    for (const auto &imu_msg_i_tmp : init_acc_deque_) {
        guess_ba = imu_msg_i_tmp + gravity_;
    }
    guess_ba = guess_ba/len;
    LOG(INFO) << "去重力之后的 mean acce, 也就是ba: " << guess_ba.transpose();

    // 计算方差
    Eigen::Vector3d cov_acce_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d cov_gyro_ = Eigen::Vector3d::Zero();
    for (const auto &imu_msg_i_tmp : init_acc_deque_) {
        cov_acce_ += (imu_msg_i_tmp + gravity_ - guess_ba).cwiseAbs2();
    }
    for (const auto &imu_msg_i_tmp : init_gyro_deque_) {
        cov_gyro_ += (imu_msg_i_tmp - mean_gyro).cwiseAbs2();
    }
    cov_acce_ = cov_acce_/(len - 1);
    cov_gyro_ = cov_gyro_/(len - 1);

    // 维持初始化队列长度
    while (init_acc_deque_.size() > init_imu_queue_max_size_) {
        init_acc_deque_.pop_front();
    }
    while (init_gyro_deque_.size() > init_imu_queue_max_size_) {
        init_gyro_deque_.pop_front();
    }

    // 检查IMU噪声
    if (cov_gyro_.norm() > max_static_gyro_var) {
        LOG(ERROR) << "陀螺仪测量噪声太大" << cov_gyro_.norm() << " > " << max_static_gyro_var;
        return false;
    }

    if (cov_acce_.norm() > max_static_acce_var) {
        LOG(ERROR) << "加计测量噪声太大" << cov_acce_.norm() << " > " << max_static_acce_var;
        return false;
    }

    // 检查是否在转动
    if (mean_gyro.norm() > max_static_gyro_mean) {
        LOG(ERROR) << "陀螺仪均值太大，可能小车已经在转动。" << mean_gyro.norm() << " > " << max_static_gyro_mean;
        return false;
    }
    
    // printf("averge acc %f %f %f\n", mean_acce.x(), mean_acce.y(), mean_acce.z());
    // Matrix3d R0 = Utility::g2R(mean_acce);
    // // double yaw = Utility::R2ypr(R0).x();
    // // printf("yaw2 is %f.\n", yaw);
    // // R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
    // Rs[0] = R0;
    // Bas[0] = guess_ba;
    // Bgs[0] = mean_gyro;

    // cout << "init R0 " << endl << Rs[0] << endl;

    return true;
}

void Estimator::initFirstPose(Eigen::Vector3d p, Eigen::Matrix3d r)
{
    Ps[0] = p;
    Rs[0] = r;
    initP = p;
    initR = r;
}

void Estimator::processIMU(double t, double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity)
{
    if (!first_imu)
    {
        first_imu = true;
        acc_0 = linear_acceleration;
        gyr_0 = angular_velocity;
    }

    if (!pre_integrations[frame_count])
    {
        pre_integrations[frame_count] = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};
    }
    if (frame_count != 0)
    {
        pre_integrations[frame_count]->push_back(dt, linear_acceleration, angular_velocity);
        //if(solver_flag != NON_LINEAR)
            tmp_pre_integration->push_back(dt, linear_acceleration, angular_velocity);

        dt_buf[frame_count].push_back(dt);
        linear_acceleration_buf[frame_count].push_back(linear_acceleration);
        angular_velocity_buf[frame_count].push_back(angular_velocity);

        if (dt < 0.15)
        {
            int j = frame_count;         
            Vector3d un_acc_0 = Rs[j] * (acc_0 - Bas[j]) - g;
            Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - Bgs[j];
            Rs[j] *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();
            Vector3d un_acc_1 = Rs[j] * (linear_acceleration - Bas[j]) - g;
            Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
            Ps[j] += dt * Vs[j] + 0.5 * dt * dt * un_acc;
            Vs[j] += dt * un_acc;
        }
        else
        {
            LOG(WARNING) << "IMU large gap detected: dt = " << dt << "s. Skip state propagation.";
        }
    }
    acc_0 = linear_acceleration;
    gyr_0 = angular_velocity; 
}

// void Estimator::processWheelOdom(double t, double dt, const Vector3d &linear_acceleration, const Vector3d &angular_velocity)
// {
//     if (!first_imu)
//     {
//         first_imu = true;
//         acc_0 = linear_acceleration;
//         gyr_0 = angular_velocity;
//     }

//     if (!pre_integrations[frame_count])
//     {
//         pre_integrations[frame_count] = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};
//     }
//     if (frame_count != 0)
//     {
//         pre_integrations[frame_count]->push_back(dt, linear_acceleration, angular_velocity);
//         //if(solver_flag != NON_LINEAR)
//             tmp_pre_integration->push_back(dt, linear_acceleration, angular_velocity);

//         dt_buf[frame_count].push_back(dt);
//         linear_acceleration_buf[frame_count].push_back(linear_acceleration);
//         angular_velocity_buf[frame_count].push_back(angular_velocity);

//         int j = frame_count;         
//         Vector3d un_acc_0 = Rs[j] * (acc_0 - Bas[j]) - g;
//         Vector3d un_gyr = 0.5 * (gyr_0 + angular_velocity) - Bgs[j];
//         Rs[j] *= Utility::deltaQ(un_gyr * dt).toRotationMatrix();
//         Vector3d un_acc_1 = Rs[j] * (linear_acceleration - Bas[j]) - g;
//         Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
//         Ps[j] += dt * Vs[j] + 0.5 * dt * dt * un_acc;
//         Vs[j] += dt * un_acc;
//     }
//     acc_0 = linear_acceleration;
//     gyr_0 = angular_velocity; 
// }

void Estimator::processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image, const double header)
{
    // LOG(INFO)("new image coming ------------------------------------------");
    // LOG(INFO)("Adding feature points %lu", image.size());
    if (f_manager.addFeatureCheckParallax(frame_count, image, td))
    {
        marginalization_flag = MARGIN_OLD;
        // printf("keyframe\n");
    }
    else
    {
        marginalization_flag = MARGIN_SECOND_NEW;
        // printf("non-keyframe\n");
    }

    // LOG(INFO)("%s", marginalization_flag ? "Non-keyframe" : "Keyframe");
    // LOG(INFO)("Solving frame_count: %d", frame_count);
    // LOG(INFO)("number of feature: %d", f_manager.getFeatureCount());
    // LOG(INFO)("last_track_num: %d", f_manager.last_track_num);

    Headers[frame_count] = header;

    ImageFrame imageframe(image, header);
    std::shared_ptr<IntegrationBase> ptr_pre_integration(tmp_pre_integration);
    imageframe.pre_integration = ptr_pre_integration;
    // imageframe.pre_integration = tmp_pre_integration;
    all_image_frame.insert(make_pair(header, imageframe));
    tmp_pre_integration = new IntegrationBase{acc_0, gyr_0, Bas[frame_count], Bgs[frame_count]};

    if(ESTIMATE_EXTRINSIC == 2)
    {
        LOG(INFO) << "calibrating extrinsic param, rotation movement is needed";
        if (frame_count != 0)
        {
            vector<pair<Vector3d, Vector3d>> corres = f_manager.getCorresponding(frame_count - 1, frame_count);
            Matrix3d calib_ric;
            if (initial_ex_rotation.CalibrationExRotation(corres, pre_integrations[frame_count]->delta_q, calib_ric))
            {
                // ROS_WARN("initial extrinsic rotation calib success");
                LOG(WARNING) << "initial extrinsic rotation calib success";
                // ROS_WARN_STREAM("initial extrinsic rotation: " << endl << calib_ric);
                LOG(WARNING) << "initial extrinsic rotation: " << endl << calib_ric;
                ric[0] = calib_ric;
                RIC[0] = calib_ric;
                ESTIMATE_EXTRINSIC = 1;
            }
        }
    }

    if (solver_flag == INITIAL)
    {
        // monocular + IMU initilization
        if (!STEREO && USE_IMU)
        {
            if (frame_count == WINDOW_SIZE)
            {
                bool result = false;
                if(ESTIMATE_EXTRINSIC != 2 && (header - initial_timestamp) > 0.1)
                {
                    result = initialStructure();
                    initial_timestamp = header;   
                }
                if(result)
                {
                    optimization();
                    updateLatestStates();
                    solver_flag = NON_LINEAR;
                    slideWindow();
                    LOG(INFO) << "monocular + IMU Initialization finish!";
                }
                else
                    slideWindow();
            }
        }

        // stereo + IMU initilization
        if(STEREO && USE_IMU)
        {
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
            f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
            if (frame_count == WINDOW_SIZE)
            {
                // const int kMinInitFeatureCount = 80;  // 你自己的阈值
                // LOG(INFO)<<"Solving frame_count: %d", frame_count;
                // int valid_feature_count = f_manager.getFeatureCount();
                // if (valid_feature_count < kMinInitFeatureCount)
                // {
                //     printf("Stereo VIO init failed: init feature %d <  %d.", valid_feature_count, kMinInitFeatureCount);
                //     // 1) 滑动视觉帧窗
                //     slideWindow();
                //     // 2) 同步滑动 IMU 预积分 & 缓存
                //     for (int i = 0; i < WINDOW_SIZE; i++)
                //     {
                //         // 移动积分器
                //         pre_integrations[i] = pre_integrations[i + 1];
                //         // 如果用 tmp_pre_integration 且指向同一个对象，也要重置它
                //         // tmp_pre_integration = pre_integrations[frame_count];
                //         // 移动 IMU 缓存
                //         dt_buf[i]    = std::move(dt_buf[i + 1]);
                //         linear_acceleration_buf[i] = std::move(linear_acceleration_buf[i + 1]);
                //         angular_velocity_buf[i]   = std::move(angular_velocity_buf[i + 1]);
                //         // 移动偏置
                //         Bas[i] = Bas[i + 1];
                //         Bgs[i] = Bgs[i + 1];
                //     }
                //     // 3) 在尾部插入一个“空”的积分器和空缓存
                //     pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};
                //     dt_buf[WINDOW_SIZE].clear();
                //     linear_acceleration_buf[WINDOW_SIZE].clear();
                //     angular_velocity_buf[WINDOW_SIZE].clear();
                //     return;
                // }

                map<double, ImageFrame>::iterator frame_it;
                int i = 0;
                for (frame_it = all_image_frame.begin(); frame_it != all_image_frame.end(); frame_it++)
                {
                    frame_it->second.R = Rs[i];
                    frame_it->second.T = Ps[i];
                    i++;
                }
                solveGyroscopeBias(all_image_frame, Bgs);
                std::cout << "Bas[0] is : " << Bas[0].transpose() << std::endl;
                std::cout << "Bgs[0] is : " << Bgs[0].transpose() << std::endl;
                std::cout << "Bgs[WINDOW_SIZE-1] is : " << Bgs[WINDOW_SIZE-1].transpose() << std::endl;

                for (int i = 0; i <= WINDOW_SIZE; i++)
                {
                    pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
                    // pre_integrations[i]->repropagate(Bas[0], Bgs[0]);
                }
                optimization();
                updateLatestStates();

                std::cout << "latest_Ba is : " << latest_Ba.transpose() << std::endl;
                std::cout << "latest_Bg is : " << latest_Bg.transpose() << std::endl;

                solver_flag = NON_LINEAR;
                slideWindow();
                last_R = Rs[frame_count];
                Cal_Odom_P = latest_Q * TIB + latest_P;
                LOG(INFO) << "stereo + IMU Initialization finish!";
            }
        }

        // stereo only initilization
        if(STEREO && !USE_IMU)
        {
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
            f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
            optimization();

            if(frame_count == WINDOW_SIZE)
            {
                optimization();
                updateLatestStates();
                solver_flag = NON_LINEAR;
                slideWindow();
                LOG(INFO)<<"stereo only Initialization finish!";
            }
        }

        if(frame_count < WINDOW_SIZE)
        {
            frame_count++;
            int prev_frame = frame_count - 1;
            Ps[frame_count] = Ps[prev_frame];
            Vs[frame_count] = Vs[prev_frame];
            Rs[frame_count] = Rs[prev_frame];
            Bas[frame_count] = Bas[prev_frame];
            Bgs[frame_count] = Bgs[prev_frame];
            last_td = td;
        }

    }
    else
    {
        // TicToc t_solve;
        if(!USE_IMU)
            f_manager.initFramePoseByPnP(frame_count, Ps, Rs, tic, ric);
        f_manager.triangulate(frame_count, Ps, Rs, tic, ric);
        optimization();
        set<int> removeIndex;
        outliersRejection(removeIndex);
        f_manager.removeOutlier(removeIndex);
        if (! MULTIPLE_THREAD)
        {
            featureTracker.removeOutliers(removeIndex);
            predictPtsInNextFrame();
        }
        // LOG(INFO)("solver costs: %fms.\n", t_solve.toc());

        // static int cnt = 0;
        // cnt++;
        // if (failureDetection() || cnt>100)
        if (failureDetection())
        {
            LOG(WARNING) << "failure detection!";
            // map<double, ImageFrame> sub_image_frame;
            // if (all_image_frame.size() > WINDOW_SIZE + 1)
            // {
            //     auto it = std::next(all_image_frame.begin(), all_image_frame.size() - WINDOW_SIZE - 1);
            //     sub_image_frame.insert(it, all_image_frame.end());
            // }
            // else
            // {
            //     sub_image_frame = all_image_frame;
            // }
            // map<double, ImageFrame>::iterator frame_it;
            // int i = 0;
            // for (frame_it = sub_image_frame.begin(); frame_it != sub_image_frame.end(); frame_it++)
            // {
            //     frame_it->second.R = Rs[i];
            //     frame_it->second.T = Ps[i];
            //     i++;
            // }
            // VectorXd x;
            // if (DynamicInitLinearAlignment(sub_image_frame, dynamic_init_g, x)) {
            //     // 动态初始化
            //     printf("dynamic init \n");
            //     dynamic_init = true;
            //     dynamic_init_g = Rs[WINDOW_SIZE].inverse() * dynamic_init_g;
            // }
            // else {
            //     // 静态初始化
            //     printf("static init \n");
            //     dynamic_init = false;
            // }
            dynamic_init = true;
            printf("failure clear! \n");
            failure_occur = 1;
            clearStateWithoutLock(false);
            setParameterWithoutLock();
            return;
        }

        slideWindow();
        f_manager.removeFailures();
        // prepare output of VINS
        // key_poses.clear();
        // for (int i = 0; i <= WINDOW_SIZE; i++)
        //     key_poses.push_back(Ps[i]);

        last_R = Rs[WINDOW_SIZE];
        last_P = Ps[WINDOW_SIZE];
        last_R0 = Rs[0];
        last_P0 = Ps[0];
        last_td = td;
        updateLatestStates();
        // std::cout << "latest_Ba is : " << latest_Ba.transpose() << std::endl;
        // std::cout << "latest_Bg is : " << latest_Bg.transpose() << std::endl;
    }  
}

bool Estimator::initialStructure()
{
    TicToc t_sfm;
    //check imu observibility
    {
        map<double, ImageFrame>::iterator frame_it;
        Vector3d sum_g;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            sum_g += tmp_g;
        }
        Vector3d aver_g;
        aver_g = sum_g * 1.0 / ((int)all_image_frame.size() - 1);
        double var = 0;
        for (frame_it = all_image_frame.begin(), frame_it++; frame_it != all_image_frame.end(); frame_it++)
        {
            double dt = frame_it->second.pre_integration->sum_dt;
            Vector3d tmp_g = frame_it->second.pre_integration->delta_v / dt;
            var += (tmp_g - aver_g).transpose() * (tmp_g - aver_g);
            //cout << "frame g " << tmp_g.transpose() << endl;
        }
        var = sqrt(var / ((int)all_image_frame.size() - 1));
        //ROS_WARN("IMU variation %f!", var);
        if(var < 0.25)
        {
            LOG(INFO)<<"IMU excitation not enouth!";
            //return false;
        }
    }

    // global sfm
    Quaterniond Q[frame_count + 1];
    Vector3d T[frame_count + 1];
    map<int, Vector3d> sfm_tracked_points;
    vector<SFMFeature> sfm_f;
    for (auto &it_per_id : f_manager.feature)
    {
        int imu_j = it_per_id.start_frame - 1;
        SFMFeature tmp_feature;
        tmp_feature.state = false;
        tmp_feature.id = it_per_id.feature_id;
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            Vector3d pts_j = it_per_frame.point;
            tmp_feature.observation.push_back(make_pair(imu_j, Eigen::Vector2d{pts_j.x(), pts_j.y()}));
        }
        sfm_f.push_back(tmp_feature);
    } 
    Matrix3d relative_R;
    Vector3d relative_T;
    int l;
    if (!relativePose(relative_R, relative_T, l))
    {
        LOG(INFO)<<"Not enough features or parallax; Move device around";
        return false;
    }
    GlobalSFM sfm;
    if(!sfm.construct(frame_count + 1, Q, T, l,
              relative_R, relative_T,
              sfm_f, sfm_tracked_points))
    {
        // ROS_DEBUG("global SFM failed!");
        marginalization_flag = MARGIN_OLD;
        return false;
    }

    //solve pnp for all frame
    map<double, ImageFrame>::iterator frame_it;
    map<int, Vector3d>::iterator it;
    frame_it = all_image_frame.begin( );
    for (int i = 0; frame_it != all_image_frame.end( ); frame_it++)
    {
        // provide initial guess
        cv::Mat r, rvec, t, D, tmp_r;
        if((frame_it->first) == Headers[i])
        {
            frame_it->second.is_key_frame = true;
            frame_it->second.R = Q[i].toRotationMatrix() * RIC[0].transpose();
            frame_it->second.T = T[i];
            i++;
            continue;
        }
        if((frame_it->first) > Headers[i])
        {
            i++;
        }
        Matrix3d R_inital = (Q[i].inverse()).toRotationMatrix();
        Vector3d P_inital = - R_inital * T[i];
        cv::eigen2cv(R_inital, tmp_r);
        cv::Rodrigues(tmp_r, rvec);
        cv::eigen2cv(P_inital, t);

        frame_it->second.is_key_frame = false;
        vector<cv::Point3f> pts_3_vector;
        vector<cv::Point2f> pts_2_vector;
        for (auto &id_pts : frame_it->second.points)
        {
            int feature_id = id_pts.first;
            for (auto &i_p : id_pts.second)
            {
                it = sfm_tracked_points.find(feature_id);
                if(it != sfm_tracked_points.end())
                {
                    Vector3d world_pts = it->second;
                    cv::Point3f pts_3(world_pts(0), world_pts(1), world_pts(2));
                    pts_3_vector.push_back(pts_3);
                    Vector2d img_pts = i_p.second.head<2>();
                    cv::Point2f pts_2(img_pts(0), img_pts(1));
                    pts_2_vector.push_back(pts_2);
                }
            }
        }
        cv::Mat K = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, 1, 0, 0, 0, 1);     
        if(pts_3_vector.size() < 6)
        {
            cout << "pts_3_vector size " << pts_3_vector.size() << endl;
            // ROS_DEBUG("Not enough points for solve pnp !");
            return false;
        }
        if (! cv::solvePnP(pts_3_vector, pts_2_vector, K, D, rvec, t, 1))
        {
            // ROS_DEBUG("solve pnp fail!");
            return false;
        }
        cv::Rodrigues(rvec, r);
        MatrixXd R_pnp,tmp_R_pnp;
        cv::cv2eigen(r, tmp_R_pnp);
        R_pnp = tmp_R_pnp.transpose();
        MatrixXd T_pnp;
        cv::cv2eigen(t, T_pnp);
        T_pnp = R_pnp * (-T_pnp);
        frame_it->second.R = R_pnp * RIC[0].transpose();
        frame_it->second.T = T_pnp;
    }

    if (visualInitialAlign())
        return true;
    else
    {
        LOG(INFO)<<"misalign visual structure with IMU";
        return false;
    }

}

bool Estimator::visualInitialAlign()
{
    TicToc t_g;
    VectorXd x;
    //solve scale
    bool result = VisualIMUAlignment(all_image_frame, Bgs, g, x);
    if(!result)
    {
        // ROS_DEBUG("solve g failed!");
        return false;
    }

    // change state
    for (int i = 0; i <= frame_count; i++)
    {
        Matrix3d Ri = all_image_frame[Headers[i]].R;
        Vector3d Pi = all_image_frame[Headers[i]].T;
        Ps[i] = Pi;
        Rs[i] = Ri;
        all_image_frame[Headers[i]].is_key_frame = true;
    }

    double s = (x.tail<1>())(0);
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        pre_integrations[i]->repropagate(Vector3d::Zero(), Bgs[i]);
    }
    for (int i = frame_count; i >= 0; i--)
        Ps[i] = s * Ps[i] - Rs[i] * TIC[0] - (s * Ps[0] - Rs[0] * TIC[0]);
    int kv = -1;
    map<double, ImageFrame>::iterator frame_i;
    for (frame_i = all_image_frame.begin(); frame_i != all_image_frame.end(); frame_i++)
    {
        if(frame_i->second.is_key_frame)
        {
            kv++;
            Vs[kv] = frame_i->second.R * x.segment<3>(kv * 3);
        }
    }

    Matrix3d R0 = Utility::g2R(g);
    double yaw = Utility::R2ypr(R0 * Rs[0]).x();
    R0 = Utility::ypr2R(Eigen::Vector3d{-yaw, 0, 0}) * R0;
    g = R0 * g;
    //Matrix3d rot_diff = R0 * Rs[0].transpose();
    Matrix3d rot_diff = R0;
    for (int i = 0; i <= frame_count; i++)
    {
        Ps[i] = rot_diff * Ps[i];
        Rs[i] = rot_diff * Rs[i];
        Vs[i] = rot_diff * Vs[i];
    }
    // ROS_DEBUG_STREAM("g0     " << g.transpose());
    // ROS_DEBUG_STREAM("my R0  " << Utility::R2ypr(Rs[0]).transpose()); 

    f_manager.clearDepth();
    f_manager.triangulate(frame_count, Ps, Rs, tic, ric);

    return true;
}

bool Estimator::relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l)
{
    // find previous frame which contians enough correspondance and parallex with newest frame
    for (int i = 0; i < WINDOW_SIZE; i++)
    {
        vector<pair<Vector3d, Vector3d>> corres;
        corres = f_manager.getCorresponding(i, WINDOW_SIZE);
        if (corres.size() > 20)
        {
            double sum_parallax = 0;
            double average_parallax;
            for (int j = 0; j < int(corres.size()); j++)
            {
                Vector2d pts_0(corres[j].first(0), corres[j].first(1));
                Vector2d pts_1(corres[j].second(0), corres[j].second(1));
                double parallax = (pts_0 - pts_1).norm();
                sum_parallax = sum_parallax + parallax;

            }
            average_parallax = 1.0 * sum_parallax / int(corres.size());
            if(average_parallax * 460 > 30 && m_estimator.solveRelativeRT(corres, relative_R, relative_T))
            {
                l = i;
                // ROS_DEBUG("average_parallax %f choose l %d and newest frame to triangulate the whole structure", average_parallax * 460, l);
                return true;
            }
        }
    }
    return false;
}

void Estimator::vector2double()
{
    for (int i = 0; i <= WINDOW_SIZE; i++)
    {
        para_Pose[i][0] = Ps[i].x();
        para_Pose[i][1] = Ps[i].y();
        para_Pose[i][2] = Ps[i].z();
        Quaterniond q{Rs[i]};
        para_Pose[i][3] = q.x();
        para_Pose[i][4] = q.y();
        para_Pose[i][5] = q.z();
        para_Pose[i][6] = q.w();

        if(USE_IMU)
        {
            para_SpeedBias[i][0] = Vs[i].x();
            para_SpeedBias[i][1] = Vs[i].y();
            para_SpeedBias[i][2] = Vs[i].z();

            para_SpeedBias[i][3] = Bas[i].x();
            para_SpeedBias[i][4] = Bas[i].y();
            para_SpeedBias[i][5] = Bas[i].z();

            para_SpeedBias[i][6] = Bgs[i].x();
            para_SpeedBias[i][7] = Bgs[i].y();
            para_SpeedBias[i][8] = Bgs[i].z();
        }
    }

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        para_Ex_Pose[i][0] = tic[i].x();
        para_Ex_Pose[i][1] = tic[i].y();
        para_Ex_Pose[i][2] = tic[i].z();
        Quaterniond q{ric[i]};
        para_Ex_Pose[i][3] = q.x();
        para_Ex_Pose[i][4] = q.y();
        para_Ex_Pose[i][5] = q.z();
        para_Ex_Pose[i][6] = q.w();
    }


    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        para_Feature[i][0] = dep(i);

    para_Td[0][0] = td;
}

void Estimator::double2vector()
{
    Vector3d origin_R0 = Utility::R2ypr(Rs[0]);
    Vector3d origin_P0 = Ps[0];

    if (failure_occur)
    {
        origin_R0 = Utility::R2ypr(last_R0);
        origin_P0 = last_P0;
        failure_occur = 0;
    }

    if(USE_IMU)
    {
        Vector3d origin_R00 = Utility::R2ypr(Quaterniond(para_Pose[0][6],
                                                          para_Pose[0][3],
                                                          para_Pose[0][4],
                                                          para_Pose[0][5]).toRotationMatrix());
        double y_diff = origin_R0.x() - origin_R00.x();
        //TODO
        Matrix3d rot_diff = Utility::ypr2R(Vector3d(y_diff, 0, 0));
        if (abs(abs(origin_R0.y()) - 90) < 1.0 || abs(abs(origin_R00.y()) - 90) < 1.0)
        {
            // ROS_DEBUG("euler singular point!");
            rot_diff = Rs[0] * Quaterniond(para_Pose[0][6],
                                           para_Pose[0][3],
                                           para_Pose[0][4],
                                           para_Pose[0][5]).toRotationMatrix().transpose();
        }

        for (int i = 0; i <= WINDOW_SIZE; i++)
        {

            Rs[i] = rot_diff * Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();
            
            Ps[i] = rot_diff * Vector3d(para_Pose[i][0] - para_Pose[0][0],
                                    para_Pose[i][1] - para_Pose[0][1],
                                    para_Pose[i][2] - para_Pose[0][2]) + origin_P0;

            Vs[i] = rot_diff * Vector3d(para_SpeedBias[i][0],
                                        para_SpeedBias[i][1],
                                        para_SpeedBias[i][2]);

            Bas[i] = Vector3d(para_SpeedBias[i][3],
                                para_SpeedBias[i][4],
                                para_SpeedBias[i][5]);

            Bgs[i] = Vector3d(para_SpeedBias[i][6],
                                para_SpeedBias[i][7],
                                para_SpeedBias[i][8]);
            
        }
    }
    else
    {
        for (int i = 0; i <= WINDOW_SIZE; i++)
        {
            Rs[i] = Quaterniond(para_Pose[i][6], para_Pose[i][3], para_Pose[i][4], para_Pose[i][5]).normalized().toRotationMatrix();
            
            Ps[i] = Vector3d(para_Pose[i][0], para_Pose[i][1], para_Pose[i][2]);
        }
    }

    if(USE_IMU)
    {
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            tic[i] = Vector3d(para_Ex_Pose[i][0],
                              para_Ex_Pose[i][1],
                              para_Ex_Pose[i][2]);
            ric[i] = Quaterniond(para_Ex_Pose[i][6],
                                 para_Ex_Pose[i][3],
                                 para_Ex_Pose[i][4],
                                 para_Ex_Pose[i][5]).normalized().toRotationMatrix();
        }
    }

    VectorXd dep = f_manager.getDepthVector();
    for (int i = 0; i < f_manager.getFeatureCount(); i++)
        dep(i) = para_Feature[i][0];
    f_manager.setDepth(dep);

    if(USE_IMU)
        td = para_Td[0][0];

}

bool Estimator::failureDetection()
{
    // return false;
    if (f_manager.last_track_num < 2)
    {
        LOG(INFO) << " little feature " << f_manager.last_track_num;
        //return true;
    }
    if (Bas[WINDOW_SIZE].norm() > 2.5)
    {
        LOG(INFO) << " big IMU acc bias estimation " << Bas[WINDOW_SIZE].norm();
        // return true;
    }
    if (Bgs[WINDOW_SIZE].norm() > 1.0)
    {
        LOG(INFO) << " big IMU gyr bias estimation " << Bgs[WINDOW_SIZE].norm();
        // return true;
    }
    /*
    if (tic(0) > 1)
    {
        LOG(INFO)(" big extri param estimation %d", tic(0) > 1);
        return true;
    }
    */
    if(ceres_opt_final_cost>1e9)
    {
        LOG(INFO) << " big final cost " << ceres_opt_final_cost;
        return true;
    }

    // Vector3d tmp_P = Ps[WINDOW_SIZE];
    // if ((tmp_P - last_P).norm() > 5)
    // {
    //     LOG(INFO) << " big translation:" << (tmp_P - last_P).norm();
    //     return true;
    // }
    // if (fabs(tmp_P.z() - last_P.z()) > 1)
    // {
    //     LOG(INFO) << " big z translation:" << fabs(tmp_P.z() - last_P.z());
    //     // return true; 
    // }

    Vector3d tmp_v = Vs[WINDOW_SIZE];
    if ((tmp_v).norm() > 2.5)
    {
        LOG(INFO) << " big velocity:" << (tmp_v).norm();
        return true;
    }

    Matrix3d tmp_R = Rs[WINDOW_SIZE];
    Matrix3d delta_R = tmp_R.transpose() * last_R;
    Quaterniond delta_Q(delta_R);
    double delta_angle;
    delta_angle = acos(delta_Q.w()) * 2.0 / 3.14 * 180.0;
    if (delta_angle > 50)
    {
        LOG(INFO) << " big delta_angle:" << delta_angle;
        return true;
    }
    return false;
}

void Estimator::optimization()
{
    TicToc t_whole, t_prepare;
    vector2double();

    ceres::Problem problem;
    ceres::LossFunction *loss_function;
    //loss_function = NULL;
    loss_function = new ceres::HuberLoss(1.0);
    //loss_function = new ceres::CauchyLoss(1.0 / FOCAL_LENGTH);
    //ceres::LossFunction* loss_function = new ceres::HuberLoss(1.0);
    for (int i = 0; i < frame_count + 1; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Pose[i], SIZE_POSE, local_parameterization);
        if(USE_IMU)
            problem.AddParameterBlock(para_SpeedBias[i], SIZE_SPEEDBIAS);
    }
    if(!USE_IMU)
        problem.SetParameterBlockConstant(para_Pose[0]);

    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
        problem.AddParameterBlock(para_Ex_Pose[i], SIZE_POSE, local_parameterization);
        if ((ESTIMATE_EXTRINSIC && frame_count == WINDOW_SIZE && Vs[0].norm() > 0.2) || openExEstimation)
        {
            //LOG(INFO)("estimate extinsic param");
            openExEstimation = 1;
        }
        else
        {
            //LOG(INFO)("fix extinsic param");
            problem.SetParameterBlockConstant(para_Ex_Pose[i]);
        }
    }
    problem.AddParameterBlock(para_Td[0], 1);
    
    if (!ESTIMATE_TD || Vs[0].norm() < 0.2)
        problem.SetParameterBlockConstant(para_Td[0]);

    if (last_marginalization_info && last_marginalization_info->valid)
    {
        // construct new marginlization_factor
        MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
        problem.AddResidualBlock(marginalization_factor, NULL,
                                 last_marginalization_parameter_blocks);
    }

    if(USE_IMU)
    {
        for (int i = 0; i < frame_count; i++)
        {
            int j = i + 1;
            if (!pre_integrations[j])
                continue;
            if (pre_integrations[j]->sum_dt > 10.0)
                continue;
            IMUFactor* imu_factor = new IMUFactor(pre_integrations[j]);
            problem.AddResidualBlock(imu_factor, NULL, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);
        }
    }

    if(0)
    // if (USE_ODOM)
    {
        if(f_manager.last_track_num < 10)
        {
            LOG(INFO) << "wheel odom factor add due to little feature number: " << f_manager.last_track_num;
            for (int i = 0; i < frame_count; i++)
            {
                // double t_i = Headers[i];
                // Eigen::Vector3d vel_imu;
                // // 这里 0.01 就是 10ms 容差，你也可以改成参数
                // if (!getWheelVelAt(t_i, vel_imu, 0.01))
                //     continue;
                // WheelVelMeasurement meas;
                // meas.t = t_i;
                // meas.vel_imu = vel_imu;
                // double wv = 100;
                // meas.sqrt_info = wv * Eigen::Matrix3d::Identity();    
                // WheelVelFactor* wheel_vel_factor = new WheelVelFactor(meas.vel_imu, meas.sqrt_info);
                // problem.AddResidualBlock(wheel_vel_factor, loss_function, para_Pose[i], para_SpeedBias[i]);

                int j = i + 1;
                double t_i = Headers[i];
                double t_j = Headers[j];
                Eigen::Vector3d dp_imu, dv_imu;
                Eigen::Quaterniond dq_imu;
                double dt;
                // 计算 DR 给的整体 delta_p, delta_v
                if (computeWheelDeltaFromDr(t_i, t_j, dp_imu, dv_imu, dq_imu, dt))
                {
                    WheelOdomMeasurement meas;
                    meas.delta_p_imu = dp_imu;
                    meas.delta_v_imu = dv_imu;
                    meas.delta_q_imu = dq_imu;
                    meas.dt          = dt;
                    // 简单例子：各向同性权重（实际建议按方向/角度拆开调）
                    // double wp = 1000.0;   // 位置/速度权重
                    // double wv = 1000.0;   // 位置/速度权重
                    // double wq = 500.0;    // 旋转权重（可以先小一点）
                    // meas.sqrt_info.setZero();
                    // meas.sqrt_info.block<3,3>(0,0) = wp * Eigen::Matrix3d::Identity(); // ΔP
                    // meas.sqrt_info.block<3,3>(3,3) = wq * Eigen::Matrix3d::Identity(); // ΔQ
                    // meas.sqrt_info.block<3,3>(6,6) = wv * Eigen::Matrix3d::Identity(); // ΔV
                    meas.sqrt_info = 1000 * Eigen::Matrix<double, 9, 9>::Identity();
                    WheelDrFactor* wheel_factor = new WheelDrFactor(meas);
                    problem.AddResidualBlock(wheel_factor, loss_function, para_Pose[i], para_SpeedBias[i], para_Pose[j], para_SpeedBias[j]);
                    // ceres::CostFunction *cost_function = CreateWheelOdomFactorAutoDiff(meas);
                    // // ceres::LossFunction *loss_function = new ceres::HuberLoss(1.0); // 防止打滑导致爆残差

                    // problem.AddResidualBlock(
                    //     cost_function,
                    //     loss_function,
                    //     para_Pose[i], para_SpeedBias[i],
                    //     para_Pose[j], para_SpeedBias[j]
                    // );
                }
                else
                {
                    printf("[WheelFactor] skip frame cout i=%d j=%d (can not match DR data)\n", i, j);
                }
            }
        }
    }

    // if(1)
    // {
    //     bool is_body_static = false;
    //     // if (isIMUStatic(imu_linear_acceleration_buf, imu_angular_velocity_buf) && isVisualStatic())
    //     if (isIMUStatic(imu_linear_acceleration_buf, imu_angular_velocity_buf))
    //     {
    //         LOG(WARNING) << "静止！！！";
    //         is_body_static = true;
    //         for (int i = 0; i < frame_count; i++)
    //         {
    //             int j = i + 1;
    //             ceres::CostFunction *zupt_cost = new ZUPTError(100.0);
    //             problem.AddResidualBlock(
    //                 zupt_cost,
    //                 nullptr,
    //                 para_Pose[i], para_SpeedBias[i], para_Pose[j]
    //             );
    //         }
    //         ceres::CostFunction *zupt_velocity_cost = new ZUPTVelocityError(100.0);
    //         problem.AddResidualBlock(
    //             zupt_velocity_cost,
    //             nullptr,
    //             para_SpeedBias[frame_count]);
    //     }
    //     else
    //     {
    //         LOG(ERROR) << "运动！！！";
    //     }
    // }
    
    int f_m_cnt = 0;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (it_per_id.used_num < 4)
            continue;
 
        ++feature_index;

        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;

        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i != imu_j)
            {
                Vector3d pts_j = it_per_frame.point;
                ProjectionTwoFrameOneCamFactor *f_td = new ProjectionTwoFrameOneCamFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                problem.AddResidualBlock(f_td, loss_function, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]);
            }

            if(STEREO && it_per_frame.is_stereo)
            {
                Vector3d pts_j_right = it_per_frame.pointRight;
                if(imu_i != imu_j)
                {
                    ProjectionTwoFrameTwoCamFactor *f = new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                    problem.AddResidualBlock(f, loss_function, para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]);
                }
                else
                {
                    ProjectionOneFrameTwoCamFactor *f = new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                 it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                    problem.AddResidualBlock(f, loss_function, para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]);
                }
            }
            f_m_cnt++;
        }
    }

    // ROS_DEBUG("visual measurement count: %d", f_m_cnt);
    //printf("prepare for ceres: %f \n", t_prepare.toc());

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_SCHUR;
    //options.num_threads = 2;
    options.trust_region_strategy_type = ceres::DOGLEG;
    options.max_num_iterations = NUM_ITERATIONS;
    //options.use_explicit_schur_complement = true;
    //options.minimizer_progress_to_stdout = true;
    //options.use_nonmonotonic_steps = true;
    if (marginalization_flag == MARGIN_OLD)
        options.max_solver_time_in_seconds = SOLVER_TIME * 4.0 / 5.0;
    else
        options.max_solver_time_in_seconds = SOLVER_TIME;
    //
    // TicToc t_solver;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    // cout << summary.BriefReport() << endl;
    ceres_opt_final_cost = summary.final_cost;
    printf("ceres final cost: %f \n", ceres_opt_final_cost);
    // ROS_DEBUG("Iterations : %d", static_cast<int>(summary.iterations.size()));
    // printf("ceres solver costs time : %f ms\n", t_solver.toc());

    double2vector();
    //printf("frame_count: %d \n", frame_count);

    if(frame_count < WINDOW_SIZE)
        return;
    
    TicToc t_whole_marginalization;
    if (marginalization_flag == MARGIN_OLD)
    {
        MarginalizationInfo *marginalization_info = new MarginalizationInfo();
        vector2double();

        if (last_marginalization_info && last_marginalization_info->valid)
        {
            vector<int> drop_set;
            for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
            {
                if (last_marginalization_parameter_blocks[i] == para_Pose[0] ||
                    last_marginalization_parameter_blocks[i] == para_SpeedBias[0])
                    drop_set.push_back(i);
            }
            // construct new marginlization_factor
            MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                           last_marginalization_parameter_blocks,
                                                                           drop_set);
            marginalization_info->addResidualBlockInfo(residual_block_info);
        }

        if(USE_IMU)
        {
            if (pre_integrations[1]->sum_dt < 10.0)
            {
                IMUFactor* imu_factor = new IMUFactor(pre_integrations[1]);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(imu_factor, NULL,
                                                                           vector<double *>{para_Pose[0], para_SpeedBias[0], para_Pose[1], para_SpeedBias[1]},
                                                                           vector<int>{0, 1});
                marginalization_info->addResidualBlockInfo(residual_block_info);
            }
        }

        {
            int feature_index = -1;
            for (auto &it_per_id : f_manager.feature)
            {
                it_per_id.used_num = it_per_id.feature_per_frame.size();
                if (it_per_id.used_num < 4)
                    continue;

                ++feature_index;

                int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
                if (imu_i != 0)
                    continue;

                Vector3d pts_i = it_per_id.feature_per_frame[0].point;

                for (auto &it_per_frame : it_per_id.feature_per_frame)
                {
                    imu_j++;
                    if(imu_i != imu_j)
                    {
                        Vector3d pts_j = it_per_frame.point;
                        ProjectionTwoFrameOneCamFactor *f_td = new ProjectionTwoFrameOneCamFactor(pts_i, pts_j, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocity,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                        ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f_td, loss_function,
                                                                                        vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Feature[feature_index], para_Td[0]},
                                                                                        vector<int>{0, 3});
                        marginalization_info->addResidualBlockInfo(residual_block_info);
                    }
                    if(STEREO && it_per_frame.is_stereo)
                    {
                        Vector3d pts_j_right = it_per_frame.pointRight;
                        if(imu_i != imu_j)
                        {
                            ProjectionTwoFrameTwoCamFactor *f = new ProjectionTwoFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, loss_function,
                                                                                           vector<double *>{para_Pose[imu_i], para_Pose[imu_j], para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]},
                                                                                           vector<int>{0, 4});
                            marginalization_info->addResidualBlockInfo(residual_block_info);
                        }
                        else
                        {
                            ProjectionOneFrameTwoCamFactor *f = new ProjectionOneFrameTwoCamFactor(pts_i, pts_j_right, it_per_id.feature_per_frame[0].velocity, it_per_frame.velocityRight,
                                                                          it_per_id.feature_per_frame[0].cur_td, it_per_frame.cur_td);
                            ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(f, loss_function,
                                                                                           vector<double *>{para_Ex_Pose[0], para_Ex_Pose[1], para_Feature[feature_index], para_Td[0]},
                                                                                           vector<int>{2});
                            marginalization_info->addResidualBlockInfo(residual_block_info);
                        }
                    }
                }
            }
        }

        TicToc t_pre_margin;
        marginalization_info->preMarginalize();
        // ROS_DEBUG("pre marginalization %f ms", t_pre_margin.toc());
        
        TicToc t_margin;
        marginalization_info->marginalize();
        // ROS_DEBUG("marginalization %f ms", t_margin.toc());

        std::unordered_map<long, double *> addr_shift;
        for (int i = 1; i <= WINDOW_SIZE; i++)
        {
            addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
            if(USE_IMU)
                addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
        }
        for (int i = 0; i < NUM_OF_CAM; i++)
            addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];

        addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];

        vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);

        if (last_marginalization_info)
            delete last_marginalization_info;
        last_marginalization_info = marginalization_info;
        last_marginalization_parameter_blocks = parameter_blocks;
        
    }
    else
    {
        if (last_marginalization_info &&
            std::count(std::begin(last_marginalization_parameter_blocks), std::end(last_marginalization_parameter_blocks), para_Pose[WINDOW_SIZE - 1]))
        {

            MarginalizationInfo *marginalization_info = new MarginalizationInfo();
            vector2double();
            if (last_marginalization_info && last_marginalization_info->valid)
            {
                vector<int> drop_set;
                for (int i = 0; i < static_cast<int>(last_marginalization_parameter_blocks.size()); i++)
                {
                    // ROS_ASSERT(last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]);
                    CHECK(last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]) 
                        << "last_marginalization_parameter_blocks[i] != para_SpeedBias[WINDOW_SIZE - 1]";
                    if (last_marginalization_parameter_blocks[i] == para_Pose[WINDOW_SIZE - 1])
                        drop_set.push_back(i);
                }
                // construct new marginlization_factor
                MarginalizationFactor *marginalization_factor = new MarginalizationFactor(last_marginalization_info);
                ResidualBlockInfo *residual_block_info = new ResidualBlockInfo(marginalization_factor, NULL,
                                                                               last_marginalization_parameter_blocks,
                                                                               drop_set);

                marginalization_info->addResidualBlockInfo(residual_block_info);
            }

            TicToc t_pre_margin;
            // ROS_DEBUG("begin marginalization");
            marginalization_info->preMarginalize();
            // ROS_DEBUG("end pre marginalization, %f ms", t_pre_margin.toc());

            TicToc t_margin;
            // ROS_DEBUG("begin marginalization");
            marginalization_info->marginalize();
            // ROS_DEBUG("end marginalization, %f ms", t_margin.toc());
            
            std::unordered_map<long, double *> addr_shift;
            for (int i = 0; i <= WINDOW_SIZE; i++)
            {
                if (i == WINDOW_SIZE - 1)
                    continue;
                else if (i == WINDOW_SIZE)
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i - 1];
                    if(USE_IMU)
                        addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i - 1];
                }
                else
                {
                    addr_shift[reinterpret_cast<long>(para_Pose[i])] = para_Pose[i];
                    if(USE_IMU)
                        addr_shift[reinterpret_cast<long>(para_SpeedBias[i])] = para_SpeedBias[i];
                }
            }
            for (int i = 0; i < NUM_OF_CAM; i++)
                addr_shift[reinterpret_cast<long>(para_Ex_Pose[i])] = para_Ex_Pose[i];

            addr_shift[reinterpret_cast<long>(para_Td[0])] = para_Td[0];

            
            vector<double *> parameter_blocks = marginalization_info->getParameterBlocks(addr_shift);
            if (last_marginalization_info)
                delete last_marginalization_info;
            last_marginalization_info = marginalization_info;
            last_marginalization_parameter_blocks = parameter_blocks;
            
        }
    }
    //printf("whole marginalization costs: %f \n", t_whole_marginalization.toc());
    //printf("whole time for ceres: %f \n", t_whole.toc());
}

void Estimator::slideWindow()
{
    TicToc t_margin;
    if (marginalization_flag == MARGIN_OLD)
    {
        double t_0 = Headers[0];
        back_R0 = Rs[0];
        back_P0 = Ps[0];
        if (frame_count == WINDOW_SIZE)
        {
            for (int i = 0; i < WINDOW_SIZE; i++)
            {
                Headers[i] = Headers[i + 1];
                Rs[i].swap(Rs[i + 1]);
                Ps[i].swap(Ps[i + 1]);
                if(USE_IMU)
                {
                    std::swap(pre_integrations[i], pre_integrations[i + 1]);

                    dt_buf[i].swap(dt_buf[i + 1]);
                    linear_acceleration_buf[i].swap(linear_acceleration_buf[i + 1]);
                    angular_velocity_buf[i].swap(angular_velocity_buf[i + 1]);

                    Vs[i].swap(Vs[i + 1]);
                    Bas[i].swap(Bas[i + 1]);
                    Bgs[i].swap(Bgs[i + 1]);
                }
            }
            Headers[WINDOW_SIZE] = Headers[WINDOW_SIZE - 1];
            Ps[WINDOW_SIZE] = Ps[WINDOW_SIZE - 1];
            Rs[WINDOW_SIZE] = Rs[WINDOW_SIZE - 1];

            if(USE_IMU)
            {
                Vs[WINDOW_SIZE] = Vs[WINDOW_SIZE - 1];
                Bas[WINDOW_SIZE] = Bas[WINDOW_SIZE - 1];
                Bgs[WINDOW_SIZE] = Bgs[WINDOW_SIZE - 1];

                delete pre_integrations[WINDOW_SIZE];
                pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

                dt_buf[WINDOW_SIZE].clear();
                linear_acceleration_buf[WINDOW_SIZE].clear();
                angular_velocity_buf[WINDOW_SIZE].clear();
            }

            if (true || solver_flag == INITIAL)
            {
                map<double, ImageFrame>::iterator it_0;
                it_0 = all_image_frame.find(t_0);
                // delete it_0->second.pre_integration;
                all_image_frame.erase(all_image_frame.begin(), it_0);
            }
            slideWindowOld();
        }
    }
    else
    {
        if (frame_count == WINDOW_SIZE)
        {
            double t_0 = Headers[frame_count-1];

            Headers[frame_count - 1] = Headers[frame_count];
            Ps[frame_count - 1] = Ps[frame_count];
            Rs[frame_count - 1] = Rs[frame_count];

            if(USE_IMU)
            {
                for (unsigned int i = 0; i < dt_buf[frame_count].size(); i++)
                {
                    double tmp_dt = dt_buf[frame_count][i];
                    Vector3d tmp_linear_acceleration = linear_acceleration_buf[frame_count][i];
                    Vector3d tmp_angular_velocity = angular_velocity_buf[frame_count][i];

                    pre_integrations[frame_count - 1]->push_back(tmp_dt, tmp_linear_acceleration, tmp_angular_velocity);

                    dt_buf[frame_count - 1].push_back(tmp_dt);
                    linear_acceleration_buf[frame_count - 1].push_back(tmp_linear_acceleration);
                    angular_velocity_buf[frame_count - 1].push_back(tmp_angular_velocity);
                }

                Vs[frame_count - 1] = Vs[frame_count];
                Bas[frame_count - 1] = Bas[frame_count];
                Bgs[frame_count - 1] = Bgs[frame_count];

                delete pre_integrations[WINDOW_SIZE];
                pre_integrations[WINDOW_SIZE] = new IntegrationBase{acc_0, gyr_0, Bas[WINDOW_SIZE], Bgs[WINDOW_SIZE]};

                dt_buf[WINDOW_SIZE].clear();
                linear_acceleration_buf[WINDOW_SIZE].clear();
                angular_velocity_buf[WINDOW_SIZE].clear();
            }

            map<double, ImageFrame>::iterator it_0;
            it_0 = all_image_frame.find(t_0);
            // delete it_0->second.pre_integration;
            all_image_frame.erase(it_0);

            slideWindowNew();
        }
    }
}

void Estimator::slideWindowNew()
{
    sum_of_front++;
    f_manager.removeFront(frame_count);
}

void Estimator::slideWindowOld()
{
    sum_of_back++;

    bool shift_depth = solver_flag == NON_LINEAR ? true : false;
    if (shift_depth)
    {
        Matrix3d R0, R1;
        Vector3d P0, P1;
        R0 = back_R0 * ric[0];
        R1 = Rs[0] * ric[0];
        P0 = back_P0 + back_R0 * tic[0];
        P1 = Ps[0] + Rs[0] * tic[0];
        f_manager.removeBackShiftDepth(R0, P0, R1, P1);
    }
    else
        f_manager.removeBack();
}


void Estimator::getPoseInWorldFrame(Eigen::Matrix4d &T)
{
    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = Rs[frame_count];
    T.block<3, 1>(0, 3) = Ps[frame_count];
}

void Estimator::getPoseInWorldFrame(int index, Eigen::Matrix4d &T)
{
    T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = Rs[index];
    T.block<3, 1>(0, 3) = Ps[index];
}

void Estimator::predictPtsInNextFrame()
{
    //printf("predict pts in next frame\n");
    if(frame_count < 2)
        return;
    // predict next pose. Assume constant velocity motion
    Eigen::Matrix4d curT, prevT, nextT;
    getPoseInWorldFrame(curT);
    getPoseInWorldFrame(frame_count - 1, prevT);
    nextT = curT * (prevT.inverse() * curT);  // Twc2 * Tc1c2
    map<int, Eigen::Vector3d> predictPts;

    for (auto &it_per_id : f_manager.feature)
    {
        if(it_per_id.estimated_depth > 0)
        {
            int firstIndex = it_per_id.start_frame;
            int lastIndex = it_per_id.start_frame + it_per_id.feature_per_frame.size() - 1;
            //printf("cur frame index  %d last frame index %d\n", frame_count, lastIndex);
            if((int)it_per_id.feature_per_frame.size() >= 2 && lastIndex == frame_count)
            {
                double depth = it_per_id.estimated_depth;
                Vector3d pts_j = ric[0] * (depth * it_per_id.feature_per_frame[0].point) + tic[0];
                Vector3d pts_w = Rs[firstIndex] * pts_j + Ps[firstIndex];
                Vector3d pts_local = nextT.block<3, 3>(0, 0).transpose() * (pts_w - nextT.block<3, 1>(0, 3));
                Vector3d pts_cam = ric[0].transpose() * (pts_local - tic[0]);
                int ptsIndex = it_per_id.feature_id;
                predictPts[ptsIndex] = pts_cam;
            }
        }
    }
    featureTracker.setPrediction(predictPts);
    //printf("estimator output %d predict pts\n",(int)predictPts.size());
}

double Estimator::reprojectionError(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                                 Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj, 
                                 double depth, Vector3d &uvi, Vector3d &uvj)
{
    Vector3d pts_w = Ri * (rici * (depth * uvi) + tici) + Pi;
    Vector3d pts_cj = ricj.transpose() * (Rj.transpose() * (pts_w - Pj) - ticj);
    Vector2d residual = (pts_cj / pts_cj.z()).head<2>() - uvj.head<2>();
    double rx = residual.x();
    double ry = residual.y();
    return sqrt(rx * rx + ry * ry);
}

void Estimator::outliersRejection(set<int> &removeIndex)
{
    //return;
    int feature_index = -1;
    for (auto &it_per_id : f_manager.feature)
    {
        double err = 0;
        int errCnt = 0;
        it_per_id.used_num = it_per_id.feature_per_frame.size();
        if (it_per_id.used_num < 4)
            continue;
        feature_index ++;
        int imu_i = it_per_id.start_frame, imu_j = imu_i - 1;
        Vector3d pts_i = it_per_id.feature_per_frame[0].point;
        double depth = it_per_id.estimated_depth;
        for (auto &it_per_frame : it_per_id.feature_per_frame)
        {
            imu_j++;
            if (imu_i != imu_j)
            {
                Vector3d pts_j = it_per_frame.point;             
                double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                    Rs[imu_j], Ps[imu_j], ric[0], tic[0],
                                                    depth, pts_i, pts_j);
                err += tmp_error;
                errCnt++;
                //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
            }
            // need to rewrite projecton factor.........
            if(STEREO && it_per_frame.is_stereo)
            {
                
                Vector3d pts_j_right = it_per_frame.pointRight;
                if(imu_i != imu_j)
                {            
                    double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                        Rs[imu_j], Ps[imu_j], ric[1], tic[1],
                                                        depth, pts_i, pts_j_right);
                    err += tmp_error;
                    errCnt++;
                    //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
                }
                else
                {
                    double tmp_error = reprojectionError(Rs[imu_i], Ps[imu_i], ric[0], tic[0], 
                                                        Rs[imu_j], Ps[imu_j], ric[1], tic[1],
                                                        depth, pts_i, pts_j_right);
                    err += tmp_error;
                    errCnt++;
                    //printf("tmp_error %f\n", FOCAL_LENGTH / 1.5 * tmp_error);
                }       
            }
        }
        double ave_err = err / errCnt;
        if(ave_err * FOCAL_LENGTH > 3)
            removeIndex.insert(it_per_id.feature_id);

    }
}

void Estimator::fastPredictIMU(double t, Eigen::Vector3d linear_acceleration, Eigen::Vector3d angular_velocity)
{
    double dt = t - latest_time;
    latest_time = t;
    Eigen::Vector3d un_acc_0 = latest_Q * (latest_acc_0 - latest_Ba) - g;
    Eigen::Vector3d un_gyr = 0.5 * (latest_gyr_0 + angular_velocity) - latest_Bg;
    latest_Q = latest_Q * Utility::deltaQ(un_gyr * dt);
    Eigen::Vector3d un_acc_1 = latest_Q * (linear_acceleration - latest_Ba) - g;
    Eigen::Vector3d un_acc = 0.5 * (un_acc_0 + un_acc_1);
    latest_P = latest_P + dt * latest_V + 0.5 * dt * dt * un_acc;
    latest_V = latest_V + dt * un_acc;
    latest_acc_0 = linear_acceleration;
    latest_gyr_0 = angular_velocity;
}

void Estimator::fastPredictWheelOdom(double t, Eigen::Vector3d wheelodom_P, Eigen::Quaterniond wheelodom_Q)
{


}

void Estimator::updateLatestStates()
{
    mPropagate.lock();
    latest_time = Headers[frame_count] + td;
    latest_P = Ps[frame_count];
    latest_Q = Rs[frame_count];
    latest_V = Vs[frame_count];
    latest_Ba = Bas[frame_count];
    latest_Bg = Bgs[frame_count];
    latest_acc_0 = acc_0;
    latest_gyr_0 = gyr_0;
    mBuf.lock();
    queue<pair<double, Eigen::Vector3d>> tmp_accBuf = accBuf;
    queue<pair<double, Eigen::Vector3d>> tmp_gyrBuf = gyrBuf;
    mBuf.unlock();
    while(!tmp_accBuf.empty())
    {
        double t = tmp_accBuf.front().first;
        Eigen::Vector3d acc = tmp_accBuf.front().second;
        Eigen::Vector3d gyr = tmp_gyrBuf.front().second;
        fastPredictIMU(t, acc, gyr);
        tmp_accBuf.pop();
        tmp_gyrBuf.pop();
    }
    mPropagate.unlock();
}
