#include "small_gicp_localization/small_gicp_localization.hpp"

namespace small_gicp_localization
{

using namespace small_gicp;

SmallGicpLocalization::SmallGicpLocalization(const rclcpp::NodeOptions & options)
: Node("small_gicp_localization_node", options)
{
  // 加载参数
  this->declare_parameter<int>("tf_mode", 0);
  this->declare_parameter<std::string>("map_frame", "map");
  this->declare_parameter<std::string>("odom_frame", "odom");
  this->declare_parameter<std::string>("base_frame", "base_link");
  this->declare_parameter<std::string>("pcd_path", "map.pcd");
  this->declare_parameter<std::string>("initial_pose_topic", "/initialpose");
  this->declare_parameter<std::string>("input_pointcloud_topic", "/livox/lidar");  
  this->declare_parameter<int>("num_threads", 4);
  this->declare_parameter<double>("downsample_resolution", 0.25);
  this->declare_parameter<int>("num_neighbors", 10);
  this->declare_parameter<double>("max_correspondence_distance", 1.0);
  
  // 读取参数到成员变量
  tf_mode_ = this->get_parameter("tf_mode").as_int();
  pcd_path_ = this->get_parameter("pcd_path").as_string();
  map_frame_ = this->get_parameter("map_frame").as_string();
  odom_frame_ = this->get_parameter("odom_frame").as_string();
  base_frame_ = this->get_parameter("base_frame").as_string();
  initial_pose_topic_ = this->get_parameter("initial_pose_topic").as_string();
  input_pointcloud_topic_ = this->get_parameter("input_pointcloud_topic").as_string();  
  //small_gicp核心参数
  num_threads_ = this->get_parameter("num_threads").as_int();
  num_neighbors_ = this->get_parameter("num_neighbors").as_int();
  max_corr_dist_ = this->get_parameter("max_correspondence_distance").as_double();
  downsample_resolution_ = this->get_parameter("downsample_resolution").as_double();


  // 初始化ROS2发布者订阅者和tf广播
  point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    input_pointcloud_topic_,  
    10, 
    std::bind(&SmallGicpLocalization::pointCloudCallback, this, std::placeholders::_1)
  );
  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    initial_pose_topic_,
    10,
    std::bind(&SmallGicpLocalization::initialPoseCallback, this, std::placeholders::_1)
  );
  pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("localization_pose", 10);
  map_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_pointcloud", 10);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // 加载并预处理地图
  if (!loadMap(pcd_path_)) {
    RCLCPP_ERROR(this->get_logger(), "Failed to load map from %s", pcd_path_.c_str());
    rclcpp::shutdown();
    return;
  }

  // 配置small_gicp配准器
  registration_.reduction.num_threads = num_threads_;
  registration_.rejector.max_dist_sq = max_corr_dist_ * max_corr_dist_;
  init_pose_ = Eigen::Isometry3d::Identity();

  // 周期性发布PCD地图
  map_pub_timer_ = this->create_wall_timer(
    std::chrono::seconds(1),  
    [this]() {  
      if (map_cloud_msg_cache_) {  
        map_cloud_msg_cache_->header.stamp = this->now();
        map_cloud_pub_->publish(*map_cloud_msg_cache_);
        RCLCPP_DEBUG(this->get_logger(), "Republished map pointcloud");
      }
    }
  );

  // 打印初始化信息
  RCLCPP_INFO(this->get_logger(), "SmallGicpLocalization initialized successfully!");
}

bool SmallGicpLocalization::loadMap(const std::string & pcd_path)
{
  // 读取PCD点云地图
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_map(new pcl::PointCloud<pcl::PointXYZ>);
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path, *pcl_map) == -1) {
    RCLCPP_ERROR(this->get_logger(), "Could not load PCD file: %s", pcd_path.c_str());
    return false;
  }
  RCLCPP_INFO(this->get_logger(), "Loaded map with %d points", (int)pcl_map->size());
  //ROS2的RVIZ2可视化
  sensor_msgs::msg::PointCloud2 map_cloud_msg;
  pcl::toROSMsg(*pcl_map, map_cloud_msg);
  map_cloud_msg.header.frame_id = map_frame_;  
  map_cloud_msg.header.stamp = this->now();    
  map_cloud_msg_cache_ = std::make_shared<sensor_msgs::msg::PointCloud2>(map_cloud_msg);
  map_cloud_pub_->publish(*map_cloud_msg_cache_);      
  RCLCPP_INFO(this->get_logger(), "Published map pointcloud to topic: /map_pointcloud");

  // PCD点云地图转换为small_gicp::PointCloud
  std::vector<Eigen::Vector4f> map_points;
  for (const auto & p : pcl_map->points) {
    map_points.emplace_back(p.x, p.y, p.z, 1.0f);
  }
  map_cloud_ = std::make_shared<PointCloud>(map_points);

  // PCD点云地图下采样
  map_cloud_ = voxelgrid_sampling_omp(*map_cloud_, downsample_resolution_, num_threads_);
  RCLCPP_INFO(this->get_logger(), "Downsampled map to %d points", (int)map_cloud_->size());

  // 构建KDTree
  map_tree_ = std::make_shared<KdTree<PointCloud>>(map_cloud_, KdTreeBuilderOMP(num_threads_));

  // 估计法向和协方差
  estimate_covariances_omp(*map_cloud_, *map_tree_, num_neighbors_, num_threads_);
  RCLCPP_INFO(this->get_logger(), "Estimated map normals and covariances");

  return true;
}

void SmallGicpLocalization::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  // 将ROS2的PointCloud2转换为PCL点云
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_source(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::fromROSMsg(*msg, *pcl_source);
  if (pcl_source->empty()) {
    RCLCPP_WARN(this->get_logger(), "Received empty point cloud");
    return;
  }

  // PCL点云转换为small_gicp::PointCloud
  std::vector<Eigen::Vector4f> source_points;
  for (const auto & p : pcl_source->points) {
    source_points.emplace_back(p.x, p.y, p.z, 1.0f);
  }
  PointCloud::Ptr source_cloud = std::make_shared<PointCloud>(source_points);

  // 实时点云预处理（下采样+协方差估计）
  source_cloud = voxelgrid_sampling_omp(*source_cloud, downsample_resolution_, num_threads_);
  auto source_tree = std::make_shared<KdTree<PointCloud>>(source_cloud, KdTreeBuilderOMP(num_threads_));
  estimate_covariances_omp(*source_cloud, *source_tree, num_neighbors_, num_threads_);

  // small_gicp点云配准
  Eigen::Isometry3d pose = alignPointClouds(source_cloud);

  // 发布位姿和TF
  publishPose(pose, msg->header.stamp);
  publishTF(pose, msg->header.stamp);
}

// small_gicp点云配准函数
Eigen::Isometry3d SmallGicpLocalization::alignPointClouds(const PointCloud::Ptr & source)
{
  // 调用small_gicp配准
  auto result = registration_.align(*map_cloud_, *source, *map_tree_, init_pose_);
  
  // 更新初始位姿
  if (result.converged) {
    init_pose_ = result.T_target_source;
    RCLCPP_INFO(this->get_logger(), "Registration converged (error: %.4f, inliers: %d)", 
                result.error, (int)result.num_inliers);
  } else {
    RCLCPP_WARN(this->get_logger(), "Registration not converged");
  }
  return result.T_target_source;
}

// RVIZ2位姿校准函数
void SmallGicpLocalization::initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  // 校验frame_id是否匹配地图坐标系
  if (msg->header.frame_id != map_frame_) {
    RCLCPP_WARN(
      this->get_logger(),
      "Initial pose frame [%s] does not match map frame [%s], ignore!",
      msg->header.frame_id.c_str(), map_frame_.c_str()
    );
    return;
  }

  // 解析2D位姿（RViz2的2D Pose是平面位姿，z=0，roll/pitch=0，仅yaw有效）
  Eigen::Isometry3d new_init_pose = Eigen::Isometry3d::Identity();
  
  // 平移部分（x,y来自消息，z固定为0）
  new_init_pose.translation() << 
    msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    0.0;  // z轴设为0

  // 旋转部分：仅保留yaw角（roll/pitch=0）
  Eigen::Quaterniond q(
    msg->pose.pose.orientation.w,
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z
  );
  Eigen::Vector3d euler = q.toRotationMatrix().eulerAngles(0, 1, 2);  // roll, pitch, yaw
  Eigen::AngleAxisd roll_angle(0.0, Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd pitch_angle(0.0, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_angle(euler[2], Eigen::Vector3d::UnitZ());
  new_init_pose.rotate(roll_angle * pitch_angle * yaw_angle);

  // 更新初始位姿
  init_pose_ = new_init_pose;
  RCLCPP_INFO(
    this->get_logger(),
    "Updated initial pose from 2D Pose Estimate: x=%.2f, y=%.2f, yaw=%.2f°",
    new_init_pose.translation().x(),
    new_init_pose.translation().y(),
    euler[2] * 180.0 / M_PI
  );
}

// 广播位姿TF关系函数
void SmallGicpLocalization::publishTF(const Eigen::Isometry3d & map_to_base, const rclcpp::Time & stamp)
{
  if (tf_mode_ == 0) {
    // 模式0：直接发布map→base_link
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = map_frame_;
    tf_msg.child_frame_id = base_frame_;

    tf_msg.transform.translation.x = map_to_base.translation().x();
    tf_msg.transform.translation.y = map_to_base.translation().y();
    tf_msg.transform.translation.z = map_to_base.translation().z();
    
    Eigen::Quaterniond q(map_to_base.linear());
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(tf_msg);
    RCLCPP_DEBUG(this->get_logger(), "Mode 0: Published map→%s TF", base_frame_.c_str());
  } 
  else if (tf_mode_ == 1) {
    // 模式1：发布map→odom（依赖外部odom→base_link TF）
    try {
      // 获取外部发布的odom→base_link TF
      geometry_msgs::msg::TransformStamped odom_to_base_tf = tf_buffer_->lookupTransform(
        odom_frame_, base_frame_, 
        tf2::TimePointZero,  
        tf2::durationFromSec(0.5)  
      );

      // 将odom→base_link转换为Eigen::Isometry3d
      Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
      odom_to_base.translation() << 
        odom_to_base_tf.transform.translation.x,
        odom_to_base_tf.transform.translation.y,
        odom_to_base_tf.transform.translation.z;
      odom_to_base.rotate(Eigen::Quaterniond(
        odom_to_base_tf.transform.rotation.w,
        odom_to_base_tf.transform.rotation.x,
        odom_to_base_tf.transform.rotation.y,
        odom_to_base_tf.transform.rotation.z
      ));

      // 计算map→odom = map→base_link * (odom→base_link)^-1
      Eigen::Isometry3d map_to_odom = map_to_base * odom_to_base.inverse();

      // 发布map→odom TF
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = stamp;
      tf_msg.header.frame_id = map_frame_;
      tf_msg.child_frame_id = odom_frame_;

      tf_msg.transform.translation.x = map_to_odom.translation().x();
      tf_msg.transform.translation.y = map_to_odom.translation().y();
      tf_msg.transform.translation.z = map_to_odom.translation().z();
      
      Eigen::Quaterniond q(map_to_odom.linear());
      tf_msg.transform.rotation.x = q.x();
      tf_msg.transform.rotation.y = q.y();
      tf_msg.transform.rotation.z = q.z();
      tf_msg.transform.rotation.w = q.w();

      tf_broadcaster_->sendTransform(tf_msg);
      RCLCPP_DEBUG(this->get_logger(), "Mode 1: Published map→%s TF (odom→%s from external)", odom_frame_.c_str(), base_frame_.c_str());
    } 
    // 寻找外部odom→base_link TF
    catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "Failed to get %s→%s TF: %s", odom_frame_.c_str(), base_frame_.c_str(), ex.what());
    }
  }
  else {
    RCLCPP_WARN(this->get_logger(), "Invalid TF mode: %d, use mode 0", tf_mode_);
    tf_mode_ = 0; 
  }
}

// 发布map到base_link的位姿关系函数
void SmallGicpLocalization::publishPose(const Eigen::Isometry3d & pose, const rclcpp::Time & stamp)
{
  // 发布PoseStamped（map→base_link）的位姿关系，TF发布在publishTF函数
  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = stamp;
  pose_msg.header.frame_id = map_frame_;
  
  pose_msg.pose.position.x = pose.translation().x();
  pose_msg.pose.position.y = pose.translation().y();
  pose_msg.pose.position.z = pose.translation().z();
  
  Eigen::Quaterniond q(pose.linear());
  pose_msg.pose.orientation.x = q.x();
  pose_msg.pose.orientation.y = q.y();
  pose_msg.pose.orientation.z = q.z();
  pose_msg.pose.orientation.w = q.w();
  
  pose_pub_->publish(pose_msg);
}
}  

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<small_gicp_localization::SmallGicpLocalization>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
