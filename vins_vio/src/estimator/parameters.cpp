/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 * 
 * This file is part of VINS.
 * 
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#include "parameters.h"

double INIT_DEPTH;
double MIN_PARALLAX;
double ACC_N, ACC_W;
double GYR_N, GYR_W;

Eigen::Matrix3d RIB;
Eigen::Vector3d TIB;

std::vector<Eigen::Matrix3d> RIC;
std::vector<Eigen::Vector3d> TIC;

Eigen::Vector3d G{0.0, 0.0, 9.8};

double BIAS_ACC_THRESHOLD;
double BIAS_GYR_THRESHOLD;
double SOLVER_TIME;
int NUM_ITERATIONS;
int ESTIMATE_EXTRINSIC;
int ESTIMATE_TD;
int ROLLING_SHUTTER;
std::string EX_CALIB_RESULT_PATH;
std::string VINS_RESULT_PATH;
std::string OUTPUT_FOLDER;
std::string IMU_TOPIC;
std::string ODOM_TOPIC;
std::string ODOM_LINK_NAME;
int ROW, COL;
double TD;
int NUM_OF_CAM;
int STEREO;
int USE_IMU, USE_ODOM;
int MULTIPLE_THREAD;
map<int, Eigen::Vector3d> pts_gt;
std::string IMAGE0_TOPIC, IMAGE1_TOPIC;
std::string FISHEYE_MASK;
std::vector<std::string> CAM_NAMES;

int USE_LOOP;
int USE_GFTT;
int USE_CLAHE;
int MAX_CNT;
int MIN_DIST;
int BORDER_SIZE;
double F_THRESHOLD;
int SHOW_TRACK;
int FLOW_BACK;
int HALF_FPS, HALF_SIZE;
int KLT_WIN_SIZE;
int KLT_PLY_LVL;

// template <typename T>
// T readParam(ros::NodeHandle &n, std::string name)
// {
//     T ans;
//     if (n.getParam(name, ans))
//     {
//         ROS_INFO_STREAM("Loaded " << name << ": " << ans);
//     }
//     else
//     {
//         ROS_ERROR_STREAM("Failed to load " << name);
//         n.shutdown();
//     }
//     return ans;
// }

void readParameters(std::string config_file)
{
    FILE *fh = fopen(config_file.c_str(),"r");
    if(fh == NULL){
        LOG(WARNING) << "config_file dosen't exist; wrong config_file path";
        assert(0);
        return;          
    }
    fclose(fh);

    cv::FileStorage fsSettings(config_file, cv::FileStorage::READ);
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    fsSettings["image0_topic"] >> IMAGE0_TOPIC;
    fsSettings["image1_topic"] >> IMAGE1_TOPIC;
    
    HALF_FPS = fsSettings["half_img_fps"];
    HALF_SIZE = fsSettings["half_img_size"];
    LOG(INFO) << " HALF_FPS is : " << HALF_FPS;
    LOG(INFO) << " HALF_SIZE is : " << HALF_SIZE;

    USE_LOOP = fsSettings["use_loop"];
    USE_GFTT = fsSettings["use_gftt"];
    USE_CLAHE = fsSettings["use_clahe"];
    MAX_CNT = fsSettings["max_cnt"];
    MIN_DIST = fsSettings["min_dist"];
    F_THRESHOLD = fsSettings["F_threshold"];
    SHOW_TRACK = fsSettings["show_track"];
    FLOW_BACK = fsSettings["flow_back"];
    KLT_WIN_SIZE = fsSettings["klt_win_size"];
    KLT_PLY_LVL = fsSettings["klt_pyr_lvl"];
    BORDER_SIZE = fsSettings["border_size"];
    MULTIPLE_THREAD = fsSettings["multiple_thread"];

    LOG(INFO) << "WINDOW_SIZE: " << WINDOW_SIZE;

    USE_IMU = fsSettings["imu"];
    // USE_IMU = 1;
    LOG(INFO) << "USE_IMU: " << USE_IMU;
    if(USE_IMU)
    {
        fsSettings["imu_topic"] >> IMU_TOPIC;
        printf("IMU_TOPIC: %s\n", IMU_TOPIC.c_str());
        ACC_N = fsSettings["acc_n"];
        ACC_W = fsSettings["acc_w"];
        GYR_N = fsSettings["gyr_n"];
        GYR_W = fsSettings["gyr_w"];
        G.z() = fsSettings["g_norm"];
    }

    USE_ODOM = fsSettings["odom"];
    LOG(INFO) << "USE_IMU: " << USE_IMU;
    if (USE_ODOM)
    {
        fsSettings["odom_topic"] >> ODOM_TOPIC;
        fsSettings["odom_link_name"] >> ODOM_LINK_NAME;
        std::cout << "odom_link_name is : " << ODOM_LINK_NAME << std::endl;
        cv::Mat cv_T;
        fsSettings["body_T_imu"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        Eigen::Matrix3d RBI = T.block<3, 3>(0, 0);
        Eigen::Vector3d TBI = T.block<3, 1>(0, 3);
        RIB = RBI.transpose();
        TIB = -RBI.transpose()*TBI;
        // LOG(INFO) << "RIB: \n" << RIB;
        // LOG(INFO) << "TIB: \n" << TIB;
    }

    SOLVER_TIME = fsSettings["max_solver_time"];
    NUM_ITERATIONS = fsSettings["max_num_iterations"];
    MIN_PARALLAX = fsSettings["keyframe_parallax"];
    MIN_PARALLAX = MIN_PARALLAX / FOCAL_LENGTH;

    fsSettings["output_path"] >> OUTPUT_FOLDER;
    VINS_RESULT_PATH = OUTPUT_FOLDER + "vio_tum.txt";
    std::cout << "result path " << VINS_RESULT_PATH << std::endl;
    std::ofstream fout(VINS_RESULT_PATH, std::ios::out);
    fout.close();

    ESTIMATE_EXTRINSIC = fsSettings["estimate_extrinsic"];
    if (ESTIMATE_EXTRINSIC == 2)
    {
        LOG(WARNING) << "have no prior about extrinsic param, calibrate extrinsic param";
        RIC.push_back(Eigen::Matrix3d::Identity());
        TIC.push_back(Eigen::Vector3d::Zero());
        EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
    }
    else 
    {
        if ( ESTIMATE_EXTRINSIC == 1)
        {
            LOG(WARNING) << " Optimize extrinsic param around initial guess!";
            EX_CALIB_RESULT_PATH = OUTPUT_FOLDER + "/extrinsic_parameter.csv";
        }
        if (ESTIMATE_EXTRINSIC == 0)
            LOG(WARNING) << " fix extrinsic param ";

        cv::Mat cv_T;
        fsSettings["imu_T_cam0"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC.push_back(T.block<3, 3>(0, 0));
        TIC.push_back(T.block<3, 1>(0, 3));
    } 
    
    NUM_OF_CAM = fsSettings["num_of_cam"];
    LOG(INFO) << "camera number " << NUM_OF_CAM;

    if(NUM_OF_CAM != 1 && NUM_OF_CAM != 2)
    {
        LOG(INFO) << "num_of_cam should be 1 or 2";
        assert(0);
    }

    int pn = config_file.find_last_of('/');
    std::string configPath = config_file.substr(0, pn);
    
    std::string cam0Calib;
    fsSettings["cam0_calib"] >> cam0Calib;
    std::string cam0Path = configPath + "/" + cam0Calib;
    CAM_NAMES.push_back(cam0Path);

    if(NUM_OF_CAM == 2)
    {
        STEREO = 1;
        std::string cam1Calib;
        fsSettings["cam1_calib"] >> cam1Calib;
        std::string cam1Path = configPath + "/" + cam1Calib; 
        //printf("%s cam1 path\n", cam1Path.c_str() );
        CAM_NAMES.push_back(cam1Path);
        
        cv::Mat cv_T;
        fsSettings["imu_T_cam1"] >> cv_T;
        Eigen::Matrix4d T;
        cv::cv2eigen(cv_T, T);
        RIC.push_back(T.block<3, 3>(0, 0));
        TIC.push_back(T.block<3, 1>(0, 3));
    }

    INIT_DEPTH = 5.0;
    BIAS_ACC_THRESHOLD = 0.1;
    BIAS_GYR_THRESHOLD = 0.1;

    TD = fsSettings["td"];
    ESTIMATE_TD = fsSettings["estimate_td"];
    if (ESTIMATE_TD)
        LOG(INFO) << "Unsynchronized sensors, online estimate time offset, initial td: " << TD;
    else
        LOG(INFO) << "Synchronized sensors, fix time offset: " << TD;

    ROW = fsSettings["image_height"];
    COL = fsSettings["image_width"];
    LOG(INFO) << "ROW: " << ROW << " COL: " << COL;

    if(!USE_IMU)
    {
        ESTIMATE_EXTRINSIC = 0;
        ESTIMATE_TD = 0;
        LOG(INFO) << "no imu, fix extrinsic param; no time offset calibration";
    }

    fsSettings.release();
}
