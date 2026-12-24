#include <fstream>
#include <chrono>
#include <thread>
#include <sys/stat.h>
#include <ros/ros.h>
// Only these three sensor topics are exposed to the estimator.
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>
#include <nav_msgs/Odometry.h>
#include <stdexcept>
#include <memory>
void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr&);
void imu_cbk(const sensor_msgs::Imu::ConstPtr&);
void wheel_odom_cbk(const nav_msgs::Odometry::ConstPtr&);
bool feed_sensor(const char *path,bool wheel) {
  static rosbag::Bag b;
  static std::unique_ptr<rosbag::View> v;
  static rosbag::View::iterator it;
  static int part=0;
  static const bool multi=[](const char *file){
    struct stat info;
    return stat(file,&info)==0 && S_ISDIR(info.st_mode);
  }(path);
  if(v && it==v->end()){
    if(!multi)return false;
    it=rosbag::View::iterator();v.reset();b.close();
  }
  if (!v) {
    std::string file(path);
    if(multi){
      file+="/"+std::to_string(part)+".bag";
      for(int tick=0;!std::ifstream(file);++tick){
        int total;
        if(std::ifstream(std::string(path)+"/complete")>>total){
          if(part==total)return false;
          if(!std::ifstream(file))throw std::runtime_error("missing bag part");
          break;
        }
        if(tick>14400||!ros::ok())throw std::runtime_error("timeout for bag part");
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
      ++part;
    }
    b.open(file,rosbag::bagmode::Read);
    std::vector<std::string> topics{"/velodyne_points","/imu/data"};
    if (wheel) topics.push_back("/wheel_odom");
    v.reset(new rosbag::View(b,rosbag::TopicQuery(topics)));
    it=v->begin();
  }
  if(it==v->end())return false;
  auto &m=*it;
  if(m.getTopic()=="/velodyne_points") standard_pcl_cbk(m.instantiate<sensor_msgs::PointCloud2>());
  else if(m.getTopic()=="/imu/data") imu_cbk(m.instantiate<sensor_msgs::Imu>());
  else wheel_odom_cbk(m.instantiate<nav_msgs::Odometry>());
  ++it;return true;
}
