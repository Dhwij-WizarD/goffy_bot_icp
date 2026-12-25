#ifndef GOFFY_BOT__ICP_MAPPER_H_
#define GOFFY_BOT__ICP_MAPPER_H_

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

class IcpMapper : public rclcpp::Node {
public:
  struct Point2D {
    double x = 0.0;
    double y = 0.0;
  };

  struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
  };

  IcpMapper();

  bool hasMapData() const;
  const std::string &mapDir() const;
  const std::string &defaultMapName() const;
  bool saveMap(const std::string &dir, const std::string &name) const;

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan);

  bool scanToPoints(const sensor_msgs::msg::LaserScan &scan,
                    std::vector<Point2D> &pts) const;

  // Aligns `scan_pts` (in base_link) directly against `map_points_` (in map
  // frame) using 2D point-to-plane (with point-to-point fallback) ICP.
  bool alignScanToMap(const std::vector<Point2D> &scan_pts,
                      Pose2D &pose_inout) const;

  bool estimateNormal(size_t map_idx, double &nx, double &ny) const;

  static int64_t packGridKey(int gx, int gy);
  static double wrapAngle(double angle);
  static Pose2D composePose(const Pose2D &a, double dx, double dy, double dyaw);
  static void relativePose(const Pose2D &from, const Pose2D &to, double &dx,
                           double &dy, double &dyaw);

  void broadcastPoseTf(const rclcpp::Time &stamp) const;
  void appendToMap(const std::vector<Point2D> &scan_pts);
  void publishMap(const rclcpp::Time &stamp) const;
  void publishTrajectory(const rclcpp::Time &stamp);

  std::string scan_topic_;
  std::string map_frame_;
  std::string base_frame_;
  std::string map_dir_;
  std::string map_name_;
  double min_point_spacing_{0.05};
  double keyframe_dist_{0.20};
  double keyframe_angle_{0.15};
  static constexpr double kMapCellSize = 0.30;

  Pose2D pose_;
  Pose2D keyframe_pose_;
  Pose2D last_traj_pose_;
  double vel_dx_{0.0};
  double vel_dy_{0.0};
  double vel_dyaw_{0.0};
  bool has_map_{false};
  bool has_last_traj_{false};
  bool map_dirty_{false};
  rclcpp::Time last_scan_stamp_{0, 0, RCL_ROS_TIME};

  std::vector<Point2D> map_points_;
  std::unordered_set<int64_t> occupied_voxels_;
  std::unordered_map<int64_t, std::vector<size_t>> map_grid_;
  nav_msgs::msg::Path trajectory_msg_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  rclcpp::TimerBase::SharedPtr map_pub_timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

#endif // GOFFY_BOT__ICP_MAPPER_H_
