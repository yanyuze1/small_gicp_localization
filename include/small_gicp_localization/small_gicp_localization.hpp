#ifndef SMALL_GICP_LOCALIZATION_HPP
#define SMALL_GICP_LOCALIZATION_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>

#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

namespace small_gicp_localization
{

class SmallGicpLocalization : public rclcpp::Node
{
public:
  explicit SmallGicpLocalization(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SmallGicpLocalization() = default;

private:
  // 加载PCD点云地图并预处理
  bool loadMap(const std::string & pcd_path);
  
  // 实时点云回调函数
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  
  // 点云配准核心函数
  Eigen::Isometry3d alignPointClouds(const small_gicp::PointCloud::Ptr & source);
  
  // 发布位姿和TF变换
  void publishPose(const Eigen::Isometry3d & pose, const rclcpp::Time & stamp);
  void publishTF(const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp);

  // 初始位姿校准函数
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  
  // 周期性发布PCD地图定时器
  rclcpp::TimerBase::SharedPtr map_pub_timer_;

  // 缓存PCD地图点云
  sensor_msgs::msg::PointCloud2::SharedPtr map_cloud_msg_cache_;

  // ROS2 通信接口
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;
  // ROS2 tf广播
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // 地图与配准相关
  small_gicp::PointCloud::Ptr map_cloud_;       // 全局点云地图
  small_gicp::KdTree<small_gicp::PointCloud>::Ptr map_tree_;  // 地图KDTree
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> registration_;  // small_gicp配准器

  // ROS2参数配置
  int tf_mode_;                         // 坐标系变换模式
  std::string map_frame_;               // 地图坐标系
  std::string odom_frame_;              // 里程计坐标系
  std::string base_frame_;              // 机器人基坐标系
  std::string pcd_path_;                // PCD地图路径
  std::string input_pointcloud_topic_;  // 输入点云话题名
  std::string initial_pose_topic_;      // 2D初始位姿话题名
  Eigen::Isometry3d init_pose_;         // 初始位姿

  // small_gicp核心参数
  int num_threads_;                     // 线程数
  double downsample_resolution_;        // 下采样分辨率
  int num_neighbors_;                   // 法向/协方差估计邻域数
  double max_corr_dist_;                // 最大匹配距离
};

} 

#endif  
