/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 *
 * This file is part of VINS.
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *
 * Author: Qin Tong (qintonguav@gmail.com)
 *******************************************************/

#include <stdio.h>
#include <queue>
#include <map>
#include <thread>
#include <mutex>
#include <ros/ros.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

// #include <fibocom_msgs/FibocomOdom.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_listener.h>
// #include <geometry_msgs/TransformStamped.h>

#include "estimator/estimator.h"
#include "estimator/parameters.h"
#include "utility/visualization.h"

Estimator estimator;

queue<sensor_msgs::ImuConstPtr> imu_buf;
queue<fibocom_msgs::FibocomOdomConstPtr> odom_buf;
queue<sensor_msgs::PointCloudConstPtr> feature_buf;
queue<sensor_msgs::ImageConstPtr> img0_buf;
queue<sensor_msgs::ImageConstPtr> img1_buf;
std::mutex m_buf;

double last_imu_time = -1;
double last_image_time = -1;
static bool first_img = true;

void imu_callback(const sensor_msgs::ImuConstPtr &imu_msg)
{
    if (imu_msg->header.stamp.toSec() <= last_imu_time)
    {
        ROS_WARN("imu message in disorder!");
        return;
    }

    double cur_time = imu_msg->header.stamp.toSec();
    double dx = imu_msg->linear_acceleration.x;
    double dy = imu_msg->linear_acceleration.y;
    double dz = imu_msg->linear_acceleration.z;
    double rx = imu_msg->angular_velocity.x;
    double ry = imu_msg->angular_velocity.y;
    double rz = imu_msg->angular_velocity.z;

    Vector3d acc(dx, dy, dz);
    Vector3d gyr(rx, ry, rz);

    if (first_img)
    {
        last_imu_time = cur_time;
        return;
    }

    if (cur_time - last_imu_time > 0.01)
    {
        ROS_WARN("imu dt is %f, over 10ms!", cur_time - last_imu_time);
    }

    // printf("gyr.norm() is %f.\n", gyr.norm());
    // if (gyr.norm() < 0.02) {
    //     gyr = {0,0,0};
    // }

    estimator.inputIMU(cur_time, acc, gyr);
    last_imu_time = cur_time;
    return;
}

void img0_callback(const sensor_msgs::ImageConstPtr &img_msg)
{
    double img_cur_time = img_msg->header.stamp.toSec();

    if (img_cur_time <= last_image_time)
    {
        ROS_WARN("image message in disorder! img_cur_time is : %f , last_image_time is : %f .", img_cur_time, last_image_time);
        return;
    }

    if (first_img)
    {
        first_img = false;
        // first_image_time = img_msg->header.stamp.toSec();
        last_image_time = img_cur_time;
        return;
    }

    if (img_cur_time - last_image_time > 0.1)
    {
        ROS_WARN("Image dt is %f, over 100ms!", img_cur_time - last_image_time);
    }

    last_image_time = img_cur_time;

    m_buf.lock();
    img0_buf.push(img_msg);

    if (img0_buf.size() > 6)
    {
        ROS_WARN("img left buf size is over 6!, throw old data.");
        img0_buf.pop();
    }

    m_buf.unlock();
}

void img1_callback(const sensor_msgs::ImageConstPtr &img_msg)
{

    // if (first_img)
    // {
    //     first_img = false;
    //     // first_image_time = img_msg->header.stamp.toSec();
    //     last_image_time = img_cur_time;
    //     return;
    // }

    m_buf.lock();
    img1_buf.push(img_msg);

    if (img1_buf.size() > 6)
    {
        ROS_WARN("img right buf size is over 6!, throw old data.");
        img1_buf.pop();
    }

    m_buf.unlock();
}

cv::Mat getImageFromMsg(const sensor_msgs::ImageConstPtr &img_msg)
{
    cv_bridge::CvImageConstPtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    cv::Mat img = ptr->image.clone();
    return img;
}

// extract images with same timestamp from two topics
void sync_process()
{
    static double max_diff_time = 0.005;
    static int img_cnt = 0;
    static int image_seq = 0;
    while (1)
    {
        if (STEREO)
        {
            cv::Mat image0, image1;
            std_msgs::Header header;
            double time = 0;
            m_buf.lock();
            if (!img0_buf.empty() && !img1_buf.empty())
            {
                double time0 = img0_buf.front()->header.stamp.toSec();
                double time1 = img1_buf.front()->header.stamp.toSec();
                // 0.003s sync tolerance
                if (time0 < time1 - max_diff_time)
                {
                    img0_buf.pop();
                    printf("throw img0\n");
                }
                else if (time0 > time1 + max_diff_time)
                {
                    img1_buf.pop();
                    printf("throw img1\n");
                }
                else
                {
                    img_cnt++;
                    time = img0_buf.front()->header.stamp.toSec();
                    header = img0_buf.front()->header;
                    image_seq = header.seq;
                    image0 = getImageFromMsg(img0_buf.front());
                    img0_buf.pop();
                    image1 = getImageFromMsg(img1_buf.front());
                    img1_buf.pop();
                    // printf("find img0 and img1\n");
                }
            }
            m_buf.unlock();
            // 处理数据
            if (!image0.empty())
            {
                // 图像降采样
                if (HALF_SIZE)
                {
                    cv::pyrDown(image0, image0);
                    cv::pyrDown(image1, image1);
                }

                if (HALF_FPS)
                {
                    if (img_cnt % 2 == 0)
                    {
                        estimator.inputImage(time, image0, image1, image_seq);
                    }
                }
                else
                {
                    // if (first_img)
                    // {
                    //     if (image_seq % 2 == 0)
                    //     {
                    //         first_img = false;
                    //     }
                    //     std::chrono::milliseconds dura(2);
                    //     std::this_thread::sleep_for(dura);
                    //     continue;
                    // }

                    estimator.inputImage(time, image0, image1, image_seq);
                }
            }
        }
        else
        {
            cv::Mat image;
            std_msgs::Header header;
            double time = 0;
            m_buf.lock();
            if (!img0_buf.empty())
            {
                img_cnt++;
                time = img0_buf.front()->header.stamp.toSec();
                header = img0_buf.front()->header;
                image_seq = header.seq;
                image = getImageFromMsg(img0_buf.front());
                img0_buf.pop();
            }
            m_buf.unlock();

            if (!image.empty())
            {
                // first_img = false;
                if (HALF_SIZE)
                {
                    cv::pyrDown(image, image);
                }
                if (HALF_FPS)
                {
                    if (img_cnt % 2 == 0)
                    {
                        estimator.inputImage(time, image);
                    }
                }
                else
                {
                    estimator.inputImage(time, image);
                }
            }
        }

        std::chrono::milliseconds dura(2);
        std::this_thread::sleep_for(dura);
    }
}

// void odom_callback(const fibocom_msgs::FibocomOdomConstPtr &odom_msg)
void odom_callback(const nav_msgs::OdometryConstPtr &odom_msg)
{
    double t = odom_msg->header.stamp.toSec();
    // double
    Eigen::Vector3d wheel_odom_P;
    Eigen::Quaterniond wheel_odom_Q;
    wheel_odom_P.x() = odom_msg->pose.pose.position.x;
    wheel_odom_P.y() = odom_msg->pose.pose.position.y;
    wheel_odom_P.z() = odom_msg->pose.pose.position.z;
    wheel_odom_Q.x() = odom_msg->pose.pose.orientation.x;
    wheel_odom_Q.y() = odom_msg->pose.pose.orientation.y;
    wheel_odom_Q.z() = odom_msg->pose.pose.orientation.z;
    wheel_odom_Q.w() = odom_msg->pose.pose.orientation.w;
    // double wheel_velocity = odom_msg->twist.linear.x;
    estimator.inputWheelOdom(t, wheel_odom_P, wheel_odom_Q);
    return;
}

void feature_callback(const sensor_msgs::PointCloudConstPtr &feature_msg)
{
    map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> featureFrame;
    for (unsigned int i = 0; i < feature_msg->points.size(); i++)
    {
        int feature_id = feature_msg->channels[0].values[i];
        int camera_id = feature_msg->channels[1].values[i];
        double x = feature_msg->points[i].x;
        double y = feature_msg->points[i].y;
        double z = feature_msg->points[i].z;
        double p_u = feature_msg->channels[2].values[i];
        double p_v = feature_msg->channels[3].values[i];
        double velocity_x = feature_msg->channels[4].values[i];
        double velocity_y = feature_msg->channels[5].values[i];
        if (feature_msg->channels.size() > 5)
        {
            double gx = feature_msg->channels[6].values[i];
            double gy = feature_msg->channels[7].values[i];
            double gz = feature_msg->channels[8].values[i];
            pts_gt[feature_id] = Eigen::Vector3d(gx, gy, gz);
            // printf("receive pts gt %d %f %f %f\n", feature_id, gx, gy, gz);
        }
        ROS_ASSERT(z == 1);
        Eigen::Matrix<double, 7, 1> xyz_uv_velocity;
        xyz_uv_velocity << x, y, z, p_u, p_v, velocity_x, velocity_y;
        featureFrame[feature_id].emplace_back(camera_id, xyz_uv_velocity);
    }
    double t = feature_msg->header.stamp.toSec();
    estimator.inputFeature(t, featureFrame);
    return;
}

void restart_callback(const std_msgs::BoolConstPtr &restart_msg)
{
    if (restart_msg->data == true)
    {
        ROS_WARN("restart the estimator!");
        estimator.clearState();
        estimator.setParameter();
    }
    return;
}

void imu_switch_callback(const std_msgs::BoolConstPtr &switch_msg)
{
    if (switch_msg->data == true)
    {
        // ROS_WARN("use IMU!");
        estimator.changeSensorType(1, STEREO);
    }
    else
    {
        // ROS_WARN("disable IMU!");
        estimator.changeSensorType(0, STEREO);
    }
    return;
}

void cam_switch_callback(const std_msgs::BoolConstPtr &switch_msg)
{
    if (switch_msg->data == true)
    {
        // ROS_WARN("use stereo!");
        estimator.changeSensorType(USE_IMU, 1);
    }
    else
    {
        // ROS_WARN("use mono camera (left)!");
        estimator.changeSensorType(USE_IMU, 0);
    }
    return;
}

int main(int argc, char **argv)
{
    google::InitGoogleLogging(argv[0]);
    google::SetStderrLogging(google::INFO);
    google::InstallFailureSignalHandler();

    FLAGS_alsologtostderr = true;
    FLAGS_colorlogtostderr = true;
    FLAGS_minloglevel = google::INFO;
    FLAGS_logbufsecs = 0;
    FLAGS_max_log_size = 100; // 日志大小100M
    
    ros::init(argc, argv, "vins_vio");
    ros::NodeHandle n("~");
    ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Info);

    if (argc != 2)
    {
        printf("please intput: rosrun vins vins_node [config file] \n"
               "for example: rosrun vins vins_node "
               "~/catkin_ws/src/VINS-Fusion/config/euroc/euroc_stereo_imu_config.yaml \n");
        return 1;
    }

    string config_file = argv[1];
    printf("config_file: %s\n", argv[1]);

    readParameters(config_file);
    estimator.setParameter();

#ifdef EIGEN_DONT_PARALLELIZE
    ROS_DEBUG("EIGEN_DONT_PARALLELIZE");
#endif

    ROS_WARN("waiting for image and imu...");

    registerPub(n);

    ros::Subscriber sub_imu, sub_odom;
    if (USE_IMU)
    {
        sub_imu = n.subscribe(IMU_TOPIC, 2000, imu_callback, ros::TransportHints().tcpNoDelay());
    }

    if (USE_ODOM)
    {
        sub_odom = n.subscribe(ODOM_TOPIC, 100, odom_callback, ros::TransportHints().tcpNoDelay());
    }

    // ros::Subscriber sub_feature = n.subscribe("/feature_tracker/feature", 2000, feature_callback);
    ros::Subscriber sub_img0 = n.subscribe(IMAGE0_TOPIC, 100, img0_callback);
    // ros::Subscriber sub_img0_info = n.subscribe(IMAGE0_TOPIC, 100, img0_info_callback);
    ros::Subscriber sub_img1;
    if (STEREO)
    {
        sub_img1 = n.subscribe(IMAGE1_TOPIC, 100, img1_callback);
    }

    // ros::Subscriber sub_restart = n.subscribe("/vio_offline_pose", 100, vio_offline_pose_callback);
    ros::Subscriber sub_restart = n.subscribe("/fibo_slam_set/all_restart", 100, restart_callback);
    ros::Subscriber sub_imu_switch = n.subscribe("/fibo_slam_set/imu_switch", 100, imu_switch_callback);
    ros::Subscriber sub_cam_switch = n.subscribe("/fibo_slam_set/cam_switch", 100, cam_switch_callback);

    if (USE_LOOP)
    {
        /* code */
    }
    
    std::thread sync_thread{sync_process};
    ros::spin();

    return 0;
}
