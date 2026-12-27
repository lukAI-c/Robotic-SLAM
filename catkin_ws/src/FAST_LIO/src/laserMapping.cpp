// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include "corridor.hpp"
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <ros/ros.h>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64MultiArray.h>
#include <Eigen/Eigenvalues>
#include <sys/stat.h>
#include <iomanip>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include <livox_ros_driver/CustomMsg.h>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;

/*** Degeneracy Handling & Keyframe Export ***/
bool   degen_enable = false;
bool   degen_skip_map_update_on_severe = true;
double degen_trans_eig_low = 50.0;
double degen_trans_eig_high = 200.0;
double degen_rot_eig_low = 20.0;
double degen_rot_eig_high = 100.0;
double degen_severe_thresh = 0.2;
double degen_trans_ratio_low = 0.14;
double degen_trans_ratio_high = 0.24;
Eigen::Matrix3d latest_D_t = Eigen::Matrix3d::Identity();
double last_scan_time_degen = -1.0;
bool   degen_use_wheel_odom = false;
bool   has_prev_degen_state = false;
Eigen::Vector3d prev_pos_world = Eigen::Vector3d::Zero();
Eigen::Vector3d prev_vel_world = Eigen::Vector3d::Zero();
Eigen::Vector3d ema_acc_res_body = Eigen::Vector3d::Zero();

std::mutex mtx_wheel;
double wheel_vx = 0.0;
double last_wheel_time = -1.0;
void wheel_odom_cbk(const nav_msgs::Odometry::ConstPtr &msg)
{
    std::lock_guard<std::mutex> lk(mtx_wheel);
    wheel_vx = msg->twist.twist.linear.x;
    last_wheel_time = msg->header.stamp.toSec();
    lab::wheel_sample(last_wheel_time,wheel_vx);
}
Eigen::Vector3d latest_trans_eigs = Eigen::Vector3d::Zero();
Eigen::Vector3d latest_rot_eigs = Eigen::Vector3d::Zero();
Eigen::Vector3d latest_degen_dir = Eigen::Vector3d::UnitX();
double latest_min_weight_t = 1.0;
double latest_min_weight_r = 1.0;
bool   latest_is_degenerate = false;
int    degen_map_skip_counter = 0;

bool   kf_save_en = false;
string kf_save_dir = "";
double kf_dist_thresh = 2.0;
double kf_angle_thresh = 0.26;
double kf_map_voxel_size = 0.15;
int    kf_count = 0;
V3D    last_kf_pos(0, 0, 0);
Eigen::Quaterniond last_kf_rot = Eigen::Quaterniond::Identity();
ofstream kf_pose_out;
PointCloudXYZI::Ptr prior_map_accum(new PointCloudXYZI());
/**************************/

std::vector<float> res_last;
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
std::vector<unsigned char> point_selected_surf;
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
int lidar_type;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::Imu::ConstPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::Path path;
nav_msgs::Odometry odomAftMapped;
geometry_msgs::Quaternion geoQuat;
geometry_msgs::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    lab::shift++;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg) 
{
    mtx_buffer.lock();
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lab::preprocess=omp_get_wtime()-preprocess_start_time;
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(msg->header.stamp.toSec());
    last_timestamp_lidar = msg->header.stamp.toSec();
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg) 
{
    mtx_buffer.lock();
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }
    last_timestamp_lidar = msg->header.stamp.toSec();
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in) 
{
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    msg->header.stamp = ros::Time().fromSec(msg_in->header.stamp.toSec() - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        ros::Time().fromSec(timediff_lidar_wrt_imu + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        ROS_WARN("imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();


        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            ROS_WARN("Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }
        if(lidar_type == MARSIM)
            lidar_end_time = meas.lidar_beg_time;

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = imu_buffer.front()->header.stamp.toSec();
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = imu_buffer.front()->header.stamp.toSec();
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    meas.right.reset(); if((lab::pmethod || lab::r_any) && !imu_buffer.empty())meas.right=imu_buffer.front();
    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const ros::Publisher & pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull.publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const ros::Publisher & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body.publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(const ros::Publisher & pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudFullRes3.header.frame_id = "camera_init";
    pubLaserCloudEffect.publish(laserCloudFullRes3);
}

void publish_map(const ros::Publisher & pubLaserCloudMap)
{
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";
    pubLaserCloudMap.publish(laserCloudMap);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const ros::Publisher & pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);// ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        for(int j=0;j<6;++j) odomAftMapped.pose.covariance[i*6+j]=P(i,j);
    }
    pubOdomAftMapped.publish(odomAftMapped);
    static tf::TransformBroadcaster br;
    tf::Transform                   transform;
    tf::Quaternion                  q;
    transform.setOrigin(tf::Vector3(odomAftMapped.pose.pose.position.x, \
                                    odomAftMapped.pose.pose.position.y, \
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation( q );
    br.sendTransform( tf::StampedTransform( transform, odomAftMapped.header.stamp, "camera_init", "body" ) );
}

void publish_path(const ros::Publisher pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath.publish(path);
    }
}

#include "structure.hpp"
#include "tracker.hpp"
#include "fuse.hpp"
#include "tight.hpp"
#include "joint.hpp"
void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->resize(feats_down_size); 
    corr_normvect->resize(feats_down_size); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        double precisionWeight=1.;
        if (lab::tls && lab::geometric() ? lab::Joint::plane_model(pabcd,points_near,p_global,precisionWeight) : lab::geometric() && lab::local_fit ? lab::local_plane(pabcd, points_near) : esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                normvec->points[i].normal_x = lab::tls ? precisionWeight : lab::precision_factor(pabcd,points_near);
                res_last[i] = abs(pd2);
                if(lab::geometric() && lab::mode=="P6"){
                  double energy=0;
                  for(const auto &v:points_near){
                    double r=pabcd(0)*v.x+pabcd(1)*v.y+pabcd(2)*v.z+pabcd(3);
                    energy+=r*r;
                  }
                  normvec->points[i].normal_x=1./sqrt(1.+energy/(points_near.size()*.0016));
                }
            }
        } else if(lab::geometric() && lab::hybrid){
            // Only fallback for failed fitting, never for rejected moving planes.
            const auto&q=points_near.front();
            V3D delta=p_global-V3D(q.x,q.y,q.z);double r=delta.norm();
            const double radius=.6*filter_size_map_min;
            if(r>1.e-5&&r<radius){
                delta/=r;
                point_selected_surf[i]=true;
                auto &v=normvec->points[i];
                v.x=delta.x();v.y=delta.y();v.z=delta.z();v.intensity=r;
                v.normal_x=-.38*(1.-r*r/(radius*radius));res_last[i]=r;
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i] && !lab::plane.used(feats_down_body->points[i]))
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        lab::current_ratio=1.; latest_min_weight_t=1.;latest_D_t=Eigen::Matrix3d::Identity();
        latest_is_degenerate=false;lab::tracker.gap_reset();
        ROS_WARN("No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
        if(lab::geometric() && (lab::tls || (lab::pmethod && (norm_p.normal_x<0 || lab::mode=="P6")))){
            const double w=std::abs(norm_p.normal_x);
            ekfom_data.h_x.row(i)*=w;ekfom_data.h(i)*=w;
        }
        if(lab::geometric() && !lab::plain){
            // IRLS: whiten each residual and its complete tangent row jointly.
            const double sigma=lab::mode=="F4"?.04:lab::mode=="F5"?.15:.08;
            const double u=ekfom_data.h(i)/sigma;
            double inflation=0;
            if(lab::precision && lab::mode!="F10" && lab::mode!="F11"){
                inflation=norm_p.normal_x;
                if(lab::mode=="F7" || lab::mode=="F9")
                    inflation+=.004*A.squaredNorm();
            }
            const double weight=1./sqrt(1.+inflation+u*u);
            ekfom_data.h_x.row(i)*=weight;ekfom_data.h(i)*=weight;
        }
    }

    lab::balance(*corr_normvect,ekfom_data,effct_feat_num);
    /*** Degeneracy Detection & Subspace Projection ***/
    {
        Eigen::MatrixXd J_t = ekfom_data.h_x.block(0, 0, effct_feat_num, 3);
        Eigen::MatrixXd J_r = ekfom_data.h_x.block(0, 3, effct_feat_num, 3);
        Eigen::Matrix3d H_tt = J_t.transpose() * J_t;
        Eigen::Matrix3d H_rr = J_r.transpose() * J_r;

        if(lab::unified) lab::joint.geometry(H_tt,H_rr,J_t.transpose()*J_r,s.rot.toRotationMatrix());
        if (lab::r_any && lab::geometric() && effct_feat_num > 0) {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es_sat(H_tt);
            if (es_sat.info() == Eigen::Success) {
                Eigen::Vector3d l = es_sat.eigenvalues().cwiseMax(1e-6);
                Eigen::Matrix3d V = es_sat.eigenvectors();
                Eigen::Vector3d leff = l;
                if (lab::x_any) {
                    leff(2) = std::max(l(1), 0.50 * l(2));
                } else if (lab::mode == "R1") {
                    leff(2) = l(1);
                } else if (lab::mode == "R2") {
                    const double sat = l(2) / std::sqrt(1.0 + std::pow(l(2) / 120.0, 2));
                    leff(2) = std::min(l(2), std::max(0.75 * l(1), sat));
                } else if (lab::mode == "R3") {
                    const double d = std::max(0.0, l(2) - l(1));
                    leff(2) = l(1) + d / std::sqrt(1.0 + std::pow(d / 80.0, 2));
                }
                if (leff(2) < l(2) - 1e-6) {
                    for (int i = 0; i < effct_feat_num; ++i) {
                        Eigen::Vector3d jt = ekfom_data.h_x.block<1, 3>(i, 0).transpose();
                        double n2 = jt.squaredNorm();
                        if (n2 < 1e-12) continue;
                        Eigen::Vector3d c = V.transpose() * (jt / std::sqrt(n2));
                        Eigen::Vector3d c2 = c.array().square();
                        double num = c2.dot(leff);
                        double den = c2.dot(l);
                        if (den > 1e-12) {
                            double w = std::sqrt(std::max(0.05, std::min(1.0, num / den)));
                            ekfom_data.h_x.row(i) *= w;
                            ekfom_data.h(i) *= w;
                        }
                    }
                }
            }
        }
        if(lab::schur) H_tt=lab::marginal(J_t,J_r,H_tt,H_rr);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_t(H_tt);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_r(H_rr);

        latest_trans_eigs = eig_t.eigenvalues();
        latest_rot_eigs   = eig_r.eigenvalues();
        Eigen::Matrix3d V_t = eig_t.eigenvectors();
        Eigen::Matrix3d V_r = eig_r.eigenvectors();
        latest_degen_dir = V_t.col(0);

        auto compute_axis_weight = [](double eig, double low, double high) -> double {
            if (high <= low) return (eig >= low) ? 1.0 : 0.0;
            double w = (eig - low) / (high - low);
            return std::max(0.0, std::min(1.0, w));
        };

        double lam_max_t = std::max(latest_trans_eigs(2), 1e-3);
        Eigen::Vector3d w_t, w_r;
        for (int k = 0; k < 3; k++)
        {
            double w_abs = compute_axis_weight(latest_trans_eigs(k), degen_trans_eig_low, degen_trans_eig_high);
            double w_rat = compute_axis_weight(latest_trans_eigs(k) / lam_max_t, degen_trans_ratio_low, degen_trans_ratio_high);
            double wt = std::min(w_abs, w_rat);
            w_t(k) = wt * wt;
            w_r(k) = compute_axis_weight(latest_rot_eigs(k), degen_rot_eig_low, degen_rot_eig_high);
        }
        lab::current_ratio=latest_trans_eigs(0)/lam_max_t;
        if(lab::schur){
            double q=(latest_trans_eigs(0)/lam_max_t-lab::weak)/.10;
            q=std::min(1.,std::max(0.,q));
            w_t(0)=q*q*(3-2*q);
            w_t(1)=w_t(2)=1;
        }
        latest_min_weight_t = w_t(0);
        latest_min_weight_r = w_r(0);
        latest_is_degenerate = (latest_min_weight_t < 0.99 || latest_min_weight_r < 0.99);
        latest_D_t = V_t * w_t.asDiagonal() * V_t.transpose();

        if(lab::schur){
            lab::robust(ekfom_data.h_x,ekfom_data.h,latest_degen_dir,latest_min_weight_t);
        } else if (degen_enable && !lab::geometric())
        {
            Eigen::Matrix3d D_r = V_r * w_r.asDiagonal() * V_r.transpose();
            ekfom_data.h_x.block(0, 0, effct_feat_num, 3) = J_t * latest_D_t;
            ekfom_data.h_x.block(0, 3, effct_feat_num, 3) = J_r * D_r;
        }
    }

    lab::plane.append(s,ekfom_data,effct_feat_num);
    lab::axes.append(s,ekfom_data);
    if(lab::range_rows)lab::tracker.append(s,ekfom_data);
    solve_time += omp_get_wtime() - solve_start_;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "laserMapping",ros::init_options::AnonymousName);
    ros::NodeHandle nh;

    nh.param<bool>("publish/path_en",path_en, true);
    nh.param<bool>("publish/scan_publish_en",scan_pub_en, true);
    nh.param<bool>("publish/dense_publish_en",dense_pub_en, true);
    nh.param<bool>("publish/scan_bodyframe_pub_en",scan_body_pub_en, true);
    nh.param<int>("max_iteration",NUM_MAX_ITERATIONS,4);
    nh.param<string>("map_file_path",map_file_path,"");
    nh.param<string>("common/lid_topic",lid_topic,"/livox/lidar");
    nh.param<string>("common/imu_topic", imu_topic,"/livox/imu");
    nh.param<bool>("common/time_sync_en", time_sync_en, false);
    nh.param<double>("common/time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
    nh.param<double>("filter_size_corner",filter_size_corner_min,0.5);
    nh.param<double>("filter_size_surf",filter_size_surf_min,0.5);
    nh.param<double>("filter_size_map",filter_size_map_min,0.5);
    nh.param<double>("cube_side_length",cube_len,200);
    nh.param<float>("mapping/det_range",DET_RANGE,300.f);
    nh.param<double>("mapping/fov_degree",fov_deg,180);
    nh.param<double>("mapping/gyr_cov",gyr_cov,0.1);
    nh.param<double>("mapping/acc_cov",acc_cov,0.1);
    nh.param<double>("mapping/b_gyr_cov",b_gyr_cov,0.0001);
    nh.param<double>("mapping/b_acc_cov",b_acc_cov,0.0001);
    nh.param<double>("preprocess/blind", p_pre->blind, 0.01);
    nh.param<int>("preprocess/lidar_type", lidar_type, AVIA);
    nh.param<int>("preprocess/scan_line", p_pre->N_SCANS, 16);
    nh.param<int>("preprocess/timestamp_unit", p_pre->time_unit, US);
    nh.param<int>("preprocess/scan_rate", p_pre->SCAN_RATE, 10);
    nh.param<int>("point_filter_num", p_pre->point_filter_num, 2);
    nh.param<bool>("feature_extract_enable", p_pre->feature_enabled, false);
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
    nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en, true);
    nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en, false);
    nh.param<int>("pcd_save/interval", pcd_save_interval, -1);
    nh.param<bool>("degeneracy/enable", degen_enable, false);
    nh.param<bool>("degeneracy/skip_map_update_on_severe", degen_skip_map_update_on_severe, true);
    nh.param<double>("degeneracy/trans_eig_low", degen_trans_eig_low, 50.0);
    nh.param<double>("degeneracy/trans_eig_high", degen_trans_eig_high, 200.0);
    nh.param<double>("degeneracy/rot_eig_low", degen_rot_eig_low, 20.0);
    nh.param<double>("degeneracy/rot_eig_high", degen_rot_eig_high, 100.0);
    nh.param<double>("degeneracy/severe_thresh", degen_severe_thresh, 0.2);
    nh.param<double>("degeneracy/trans_ratio_low", degen_trans_ratio_low, 0.14);
    nh.param<double>("degeneracy/trans_ratio_high", degen_trans_ratio_high, 0.24);
    nh.param<bool>("degeneracy/use_wheel_odom", degen_use_wheel_odom, false);
    nh.param<bool>("preprocess/disable_fake_deskew", p_pre->disable_fake_deskew, false);
    nh.param<bool>("keyframe_save/enable", kf_save_en, false);
    nh.param<string>("keyframe_save/dir", kf_save_dir, "");
    nh.param<double>("keyframe_save/dist_thresh", kf_dist_thresh, 2.0);
    nh.param<double>("keyframe_save/angle_thresh", kf_angle_thresh, 0.26);
    nh.param<double>("keyframe_save/map_voxel_size", kf_map_voxel_size, 0.15);
    nh.param<vector<double>>("mapping/extrinsic_T", extrinT, vector<double>());
    nh.param<vector<double>>("mapping/extrinsic_R", extrinR, vector<double>());

    p_pre->lidar_type = lidar_type;
    cout<<"p_pre->lidar_type "<<p_pre->lidar_type<<endl;
    
    path.header.stamp    = ros::Time::now();
    path.header.frame_id ="camera_init";

    /*** variables definition ***/
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    
    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

    Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    cube_len=lab::opt("LIO_MAP",cube_len);
    degen_use_wheel_odom=lab::old_wheel;
    if(lab::offline){path_en=scan_pub_en=scan_body_pub_en=pcd_save_en=false;}
    if(getenv("LIO_KF")){kf_save_en=true;kf_save_dir=lab::field("LIO_KF");}
    std::string prefix=lab::field("LIO_OUT","/tmp/fastlio_result");
    std::ofstream traj(prefix+".tum"),diag(prefix+".csv");
    if(!traj||!diag)return 3;
    traj<<std::fixed<<std::setprecision(9);
    diag<<"time,ms,pre_ms,weight,lambda1,points,plane,confidence,alpha,age,ema_x,speed,wheel,scale,shifts,pitch,z,grav_x,ratio,raw_speed,accel,omega,wall,stable,nx,ny,cx,cy,geo_speed,fit_rms,plateau,mem,grid_uses,bias_ax,weak_secs,cross_delta,exposure,cross_hits,flow_hits,flow_v\n";
    p_imu->lidar_type = lidar_type;
    double epsi[23] = {0.001};
    fill(epsi, epsi+23, 0.001);
    kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = "/dev/null";
    fp = fopen(pos_log_dir.c_str(),"w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open("/dev/null",ios::out);
    fout_out.open("/dev/null",ios::out);
    fout_dbg.open("/dev/null",ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    ros::Subscriber sub_pcl = p_pre->lidar_type == AVIA ? \
        nh.subscribe(lid_topic, 200000, livox_pcl_cbk) : \
        nh.subscribe(lid_topic, 200000, standard_pcl_cbk);
    ros::Subscriber sub_imu = nh.subscribe(imu_topic, 200000, imu_cbk);
    ros::Subscriber sub_wheel = nh.subscribe("/wheel_odom", 1000, wheel_odom_cbk);
    ros::Publisher pubLaserCloudFull = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered", 100000);
    ros::Publisher pubLaserCloudFull_body = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered_body", 100000);
    ros::Publisher pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_effected", 100000);
    ros::Publisher pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>
            ("/Laser_map", 100000);
    ros::Publisher pubOdomAftMapped = nh.advertise<nav_msgs::Odometry> 
            ("/Odometry", 100000);
    ros::Publisher pubPath          = nh.advertise<nav_msgs::Path> 
            ("/path", 100000);
    ros::Publisher pubDegenEig      = nh.advertise<std_msgs::Float64MultiArray>
            ("/degeneracy/eigenvalues", 1000);
    ros::Publisher pubDegenFlag     = nh.advertise<std_msgs::Bool>
            ("/degeneracy/is_degenerate", 1000);
    ros::Publisher pubDegenMarker   = nh.advertise<visualization_msgs::Marker>
            ("/degeneracy/direction_marker", 1000);

    if (kf_save_en && !kf_save_dir.empty())
    {
        string mkdir_cmd = "mkdir -p " + kf_save_dir;
        int ret = system(mkdir_cmd.c_str());
        (void)ret;
        kf_pose_out.open((kf_save_dir + "/keyframes.txt").c_str());
        ROS_INFO("[FAST_LIO] Keyframe & prior map saving enabled at: %s", kf_save_dir.c_str());
    }
    ROS_INFO("[FAST_LIO] Degeneracy handling=%s (trans=[%.1f, %.1f], rot=[%.1f, %.1f])",
             degen_enable ? "ON" : "OFF", degen_trans_eig_low, degen_trans_eig_high,
             degen_rot_eig_low, degen_rot_eig_high);
//------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);
    bool status = ros::ok();
    while (status)
    {
        if (flg_exit) break;
        if (!lab::offline) ros::spinOnce();
        bool ready=sync_packages(Measures);
        if(lab::offline){
            while(!ready && feed_sensor(lab::bag.c_str(),lab::wheel||lab::old_wheel))ready=sync_packages(Measures);
            if(!ready)break;
        }
        if(ready) 
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                continue;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();
            lab::adaptive_prior(std::min(.25,std::max(.01,lidar_end_time-last_scan_time_degen)));
            p_imu->Process(Measures, kf, feats_undistort);
            if(lab::tight && (lab::branch==3 || lab::branch==4 || lab::branch==5) && !lab::plane.ok)
                lab::constraint.calibrate(*feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                ROS_WARN("No point, skip this scan!\n");
                continue;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            if(lab::mode=="P4" || lab::mode=="P7"){
                // Median range controls near-field detail. The shared yaml leaf
                // sizes remain upper bounds. Hold map resolution fixed after init.
                std::vector<float> r;
                for(size_t i=0;i<feats_undistort->size();i+=8){
                   const auto&p=feats_undistort->points[i];r.push_back(p.x*p.x+p.y*p.y+p.z*p.z);
                }
                auto mid=r.begin()+r.size()/2;std::nth_element(r.begin(),mid,r.end());
                double f=std::max(.48,std::min(1.,sqrt(*mid)/16.));
                float leaf=filter_size_surf_min*(lab::plane.ok?1.:f);
                if(lab::mode=="P4")downSizeFilterSurf.setLeafSize(leaf,leaf,leaf);
                if(lab::mode=="P7" && ikdtree.Root_Node==nullptr)filter_size_map_min*=f;
            }
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                continue;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                ROS_WARN("No point, skip this scan!\n");
                continue;
            }
            
            res_last.resize(feats_down_size);
            point_selected_surf.assign(feats_down_size,1);
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double dt_scan = (last_scan_time_degen > 0.0) ? (lidar_end_time - last_scan_time_degen) : 0.1;
            dt_scan = std::max(0.02, std::min(0.3, dt_scan));
            last_scan_time_degen = lidar_end_time;

            lab::axes.monitor(Measures);
            if (!lab::x_any || lab::axes.stable) lab::plane.fit(*feats_undistort,state_point);
            else lab::plane.ok = false;
            lab::axes.fit(*feats_undistort,state_point);
            if(lab::range_rows) lab::tracker.observe(*feats_undistort,lidar_end_time,dt_scan);
            state_ikfom x_pred = kf.get_x();
            Eigen::Matrix<double, 23, 23> P_pred = kf.get_P();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();

            auto to_v3d = [](const auto& v) -> Eigen::Vector3d {
                return Eigen::Vector3d(v(0), v(1), v(2));
            };

            Eigen::Matrix3d R_wb = state_point.rot.toRotationMatrix();
            if (latest_min_weight_t > 0.85)
            {
                Eigen::Vector3d dv = to_v3d(state_point.vel) - to_v3d(x_pred.vel);
                Eigen::Vector3d acc_res_body = R_wb.transpose() * (dv / dt_scan);
                for (int k = 0; k < 3; k++)
                {
                    acc_res_body(k) = std::max(-0.20, std::min(0.20, acc_res_body(k)));
                }
                ema_acc_res_body = 0.85 * ema_acc_res_body + 0.15 * acc_res_body;
            }

            lab::get_alpha(latest_min_weight_t,R_wb,dt_scan);
            if (!lab::geometric() && !lab::schur && degen_enable && latest_min_weight_t < 0.99)
            {
                Eigen::Matrix3d P_degen = Eigen::Matrix3d::Identity() - latest_D_t;
                Eigen::Vector3d dp = to_v3d(state_point.pos) - to_v3d(x_pred.pos);
                Eigen::Vector3d dv = to_v3d(state_point.vel) - to_v3d(x_pred.vel);

                double cur_w_vx = 0.0;
                bool wheel_fresh = false;
                if (degen_use_wheel_odom && latest_min_weight_t < 0.5 && has_prev_degen_state)
                {
                    std::lock_guard<std::mutex> lk(mtx_wheel);
                    if (last_wheel_time > 0.0 && std::abs(lidar_end_time - last_wheel_time) < 0.5)
                    {
                        cur_w_vx = wheel_vx;
                        wheel_fresh = true;
                    }
                }

                Eigen::Vector3d p_new, v_new;
                if (wheel_fresh)
                {
                    ROS_INFO_THROTTLE(5.0, "WHEEL_FUSION_APPLIED vx=%.3f", cur_w_vx);
                    Eigen::Vector3d v_world_wheel = R_wb * Eigen::Vector3d(cur_w_vx, 0.0, 0.0);
                    v_new = P_degen * v_world_wheel + latest_D_t * to_v3d(state_point.vel);
                    p_new = prev_pos_world + P_degen * (0.5 * (prev_vel_world + v_world_wheel) * dt_scan)
                          + latest_D_t * (to_v3d(state_point.pos) - prev_pos_world);
                }
                else
                {
                    Eigen::Vector3d comp_a = lab::alpha * P_degen * (R_wb * ema_acc_res_body);
                    p_new = to_v3d(x_pred.pos) + 0.5 * comp_a * dt_scan * dt_scan + latest_D_t * dp;
                    v_new = to_v3d(x_pred.vel) + comp_a * dt_scan + latest_D_t * dv;
                }

                for (int k = 0; k < 3; k++)
                {
                    // Keep both Kalman posterior components where a validated
                    // structural range observation supplied axial information.
                    if(k<2 && lab::tracker.wallrow(k)) continue;
                    state_point.pos(k) = p_new(k);
                    state_point.vel(k) = v_new(k);
                }
                if (latest_min_weight_t < 0.5)
                {
                    for (int k = 0; k < 3; k++) state_point.ba(k) = x_pred.ba(k);
                    state_point.grav = x_pred.grav;
                }
                kf.change_x(state_point);
                if (lab::mode == "X2")
                {
                    // Cross-Covariance-Preserving SPD Degenerate-Subspace Restoration:
                    // P_sync = P_post + Q * (P_pred - P_post)_+ * Q^T, where Q = I - M.
                    Eigen::Matrix<double, 23, 23> P_post = kf.get_P();
                    Eigen::Matrix<double, 23, 23> Q_op = Eigen::Matrix<double, 23, 23>::Zero();
                    Eigen::Matrix3d Q_t = Eigen::Matrix3d::Identity() - latest_D_t;
                    for (int k = 0; k < 2; ++k) {
                        if (lab::tracker.wallrow(k)) {
                            Q_t.row(k).setZero(); Q_t.col(k).setZero();
                        }
                    }
                    Q_op.block<3, 3>(0, 0) = Q_t;
                    Q_op.block<3, 3>(12, 12) = Q_t;
                    if (latest_min_weight_t < 0.5) {
                        Q_op.block<3, 3>(18, 18) = Eigen::Matrix3d::Identity();
                        Q_op.block<2, 2>(21, 21) = Eigen::Matrix2d::Identity();
                    }
                    Eigen::Matrix<double, 23, 23> dP = 0.5 * ((P_pred - P_post) + (P_pred - P_post).transpose());
                    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 23, 23>> es_dp(dP);
                    if (es_dp.info() == Eigen::Success) {
                        Eigen::Matrix<double, 23, 1> evals = es_dp.eigenvalues().cwiseMax(0.0);
                        Eigen::Matrix<double, 23, 23> dP_psd = es_dp.eigenvectors() * evals.asDiagonal() * es_dp.eigenvectors().transpose();
                        Eigen::Matrix<double, 23, 23> P_sync = P_post + Q_op * dP_psd * Q_op.transpose();
                        P_sync = 0.5 * (P_sync + P_sync.transpose());
                        if (P_sync.allFinite() && Eigen::LDLT<Eigen::Matrix<double, 23, 23>>(P_sync).isPositive()) {
                            kf.change_P(P_sync);
                        }
                    }
                }
            }
            if(lab::plus&&!lab::range_rows) lab::tracker.observe(*feats_undistort,lidar_end_time,dt_scan);
            lab::correct_speed(lidar_end_time,dt_scan,Measures);
            if(lab::tight) lab::constraint.step(lidar_end_time,Measures,p_imu->measured_scale(),effct_feat_num);
            lab::tracker.finish(lidar_end_time,dt_scan);
            if(lab::unified)lab::joint.step(lidar_end_time,Measures,*feats_undistort,effct_feat_num);
            prev_pos_world = to_v3d(state_point.pos);
            prev_vel_world = to_v3d(state_point.vel);
            has_prev_degen_state = true;
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            if(!lab::offline){
            publish_odometry(pubOdomAftMapped);

            /******* Publish degeneracy diagnostics *******/
            {
                std_msgs::Float64MultiArray eig_msg;
                eig_msg.data = {latest_trans_eigs(0), latest_trans_eigs(1), latest_trans_eigs(2),
                                latest_rot_eigs(0),   latest_rot_eigs(1),   latest_rot_eigs(2),
                                latest_min_weight_t,  latest_min_weight_r};
                pubDegenEig.publish(eig_msg);

                std_msgs::Bool flag_msg;
                flag_msg.data = latest_is_degenerate;
                pubDegenFlag.publish(flag_msg);

                visualization_msgs::Marker mk;
                mk.header.frame_id = "camera_init";
                mk.header.stamp = ros::Time().fromSec(lidar_end_time);
                mk.ns = "degeneracy_direction";
                mk.id = 0;
                mk.type = visualization_msgs::Marker::ARROW;
                mk.action = visualization_msgs::Marker::ADD;
                geometry_msgs::Point p0, p1;
                p0.x = state_point.pos(0); p0.y = state_point.pos(1); p0.z = state_point.pos(2) + 0.6;
                double arrow_len = latest_is_degenerate ? 3.5 : 1.0;
                p1.x = p0.x + arrow_len * latest_degen_dir(0);
                p1.y = p0.y + arrow_len * latest_degen_dir(1);
                p1.z = p0.z + arrow_len * latest_degen_dir(2);
                mk.points.push_back(p0);
                mk.points.push_back(p1);
                mk.scale.x = latest_is_degenerate ? 0.15 : 0.06;
                mk.scale.y = latest_is_degenerate ? 0.30 : 0.12;
                mk.scale.z = 0.30;
                mk.color.a = latest_is_degenerate ? 0.95 : 0.25;
                mk.color.r = latest_is_degenerate ? 1.0 : 0.1;
                mk.color.g = latest_is_degenerate ? 0.15 : 0.85;
                mk.color.b = 0.1;
                pubDegenMarker.publish(mk);
            }
            }

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            static Eigen::Vector3d previous_insert=Eigen::Vector3d::Zero();
            static double last_insert=-1.;
            bool have_support=effct_feat_num>200 && !lab::plane.ok;
            if((lab::mode=="F10" || lab::mode=="F11") && have_support
                && (previous_insert-Eigen::Vector3d(state_point.pos)).norm()<(lab::mode=="F10"?.28:.65)
                && lidar_end_time-last_insert<.8) {
                // Keep the most recent keyframe as the reference over short steps.
            }
            else if (!lab::geometric() && degen_enable && degen_skip_map_update_on_severe && latest_min_weight_t < degen_severe_thresh)
            {
                degen_map_skip_counter++;
                if (degen_map_skip_counter % 5 == 0)
                {
                    map_incremental();
                }
            }
            else
            {
                degen_map_skip_counter = 0;
                last_insert=lidar_end_time;previous_insert=state_point.pos;
                map_incremental();
            }
            t5 = omp_get_wtime();
            traj<<lidar_end_time<<" "<<state_point.pos.transpose()<<" "<<geoQuat.x<<" "<<geoQuat.y<<" "<<geoQuat.z<<" "<<geoQuat.w<<"\n";
            diag<<std::setprecision(9)<<lidar_end_time<<","<<1000*(t5-t0+lab::preprocess)<<","<<1000*lab::preprocess<<","<<latest_min_weight_t<<","<<latest_trans_eigs(0)<<","<<effct_feat_num<<","<<lab::plane.ok<<","<<lab::plane.confidence<<","<<lab::alpha<<","<<lab::age<<","<<ema_acc_res_body.x()<<","<<(state_point.rot.inverse()*state_point.vel).x()<<","<<lab::fused<<","<<lab::scale<<","<<lab::shift<<","<<euler_cur(1)<<","<<state_point.pos(2)<<","<<state_point.grav[0]<<","<<lab::current_ratio<<","<<lab::raw_speed<<","<<lab::accel<<","<<lab::omega<<","<<lab::axes.support<<","<<lab::axes.stable<<lab::tracker.fields()<<"\n";

            /******* Keyframe & Prior Map Export *******/
            if (kf_save_en && !kf_save_dir.empty() && feats_undistort->size() > 0)
            {
                Eigen::Quaterniond cur_q(state_point.rot.coeffs()[3], state_point.rot.coeffs()[0],
                                         state_point.rot.coeffs()[1], state_point.rot.coeffs()[2]);
                double d_pos = (state_point.pos - last_kf_pos).norm();
                double d_ang = cur_q.angularDistance(last_kf_rot);
                if (kf_count == 0 || d_pos >= kf_dist_thresh || d_ang >= kf_angle_thresh)
                {
                    int sz = feats_undistort->points.size();
                    PointCloudXYZI::Ptr kf_body(new PointCloudXYZI(sz, 1));
                    PointCloudXYZI::Ptr kf_world(new PointCloudXYZI(sz, 1));
                    for (int i = 0; i < sz; i++)
                    {
                        RGBpointBodyLidarToIMU(&feats_undistort->points[i], &kf_body->points[i]);
                        RGBpointBodyToWorld(&feats_undistort->points[i], &kf_world->points[i]);
                    }
                    PointCloudXYZI::Ptr kf_body_ds(new PointCloudXYZI());
                    pcl::VoxelGrid<PointType> vg_kf;
                    vg_kf.setLeafSize(0.2f, 0.2f, 0.2f);
                    vg_kf.setInputCloud(kf_body);
                    vg_kf.filter(*kf_body_ds);

                    std::ostringstream oss;
                    oss << kf_save_dir << "/kf_" << std::setw(4) << std::setfill('0') << kf_count << ".pcd";
                    pcl::io::savePCDFileBinary(oss.str(), *kf_body_ds);

                    kf_pose_out << kf_count << " " << std::fixed << std::setprecision(9) << lidar_end_time << " "
                                << std::setprecision(6)
                                << state_point.pos(0) << " " << state_point.pos(1) << " " << state_point.pos(2) << " "
                                << cur_q.x() << " " << cur_q.y() << " " << cur_q.z() << " " << cur_q.w() << "\n";
                    kf_pose_out.flush();

                    PointCloudXYZI::Ptr kf_world_ds(new PointCloudXYZI());
                    vg_kf.setLeafSize(kf_map_voxel_size, kf_map_voxel_size, kf_map_voxel_size);
                    vg_kf.setInputCloud(kf_world);
                    vg_kf.filter(*kf_world_ds);
                    *prior_map_accum += *kf_world_ds;

                    if (prior_map_accum->size() > 1500000)
                    {
                        PointCloudXYZI::Ptr tmp_map(new PointCloudXYZI());
                        vg_kf.setInputCloud(prior_map_accum);
                        vg_kf.filter(*tmp_map);
                        prior_map_accum.swap(tmp_map);
                    }

                    last_kf_pos = state_point.pos;
                    last_kf_rot = cur_q;
                    kf_count++;
                }
            }
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body);
            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }

        status = ros::ok();
        if (!lab::offline) rate.sleep();
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    if (kf_save_en && !kf_save_dir.empty())
    {
        if (kf_pose_out.is_open()) kf_pose_out.close();
        if (prior_map_accum->size() > 0)
        {
            PointCloudXYZI::Ptr prior_map_ds(new PointCloudXYZI());
            pcl::VoxelGrid<PointType> vg_final;
            vg_final.setLeafSize(kf_map_voxel_size, kf_map_voxel_size, kf_map_voxel_size);
            vg_final.setInputCloud(prior_map_accum);
            vg_final.filter(*prior_map_ds);
            string map_out = kf_save_dir + "/prior_map.pcd";
            pcl::io::savePCDFileBinary(map_out, *prior_map_ds);
            cout << "[FAST_LIO] Saved " << kf_count << " keyframes and prior_map.pcd ("
                 << prior_map_ds->size() << " pts) to " << kf_save_dir << endl;
        }
    }

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
