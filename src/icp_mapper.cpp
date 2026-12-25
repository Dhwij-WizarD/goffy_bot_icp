#include "goffy_bot_icp/icp_mapper.h"

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2/exceptions.h"

IcpMapper::IcpMapper() : Node("icp_mapper") {
  this->declare_parameter("scan_topic", std::string("/scan"));
  this->declare_parameter("map_frame", std::string("map"));
  this->declare_parameter("base_frame", std::string("base_link"));
  this->declare_parameter("min_point_spacing", 0.05);
  this->declare_parameter("keyframe_dist", 0.20);
  this->declare_parameter("keyframe_angle", 0.15);
  this->declare_parameter("map_publish_rate", 2.0);
  this->declare_parameter(
      "map_dir",
      std::string("/home/wizard/workspaces/slam_nav_ws/src/goffy_bot_icp/maps"));
  this->declare_parameter("map_name", std::string("icp_map"));

  scan_topic_ = this->get_parameter("scan_topic").as_string();
  map_frame_ = this->get_parameter("map_frame").as_string();
  base_frame_ = this->get_parameter("base_frame").as_string();
  map_dir_ = this->get_parameter("map_dir").as_string();
  map_name_ = this->get_parameter("map_name").as_string();
  min_point_spacing_ =
      std::max(0.01, this->get_parameter("min_point_spacing").as_double());
  keyframe_dist_ = this->get_parameter("keyframe_dist").as_double();
  keyframe_angle_ = this->get_parameter("keyframe_angle").as_double();
  double map_publish_rate =
      this->get_parameter("map_publish_rate").as_double();
  if (map_publish_rate <= 0.0) {
    map_publish_rate = 2.0;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&IcpMapper::scanCallback, this, std::placeholders::_1));

  map_cloud_pub_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("/icp_map", 10);
  trajectory_pub_ =
      this->create_publisher<nav_msgs::msg::Path>("/icp_trajectory", 10);

  trajectory_msg_.header.frame_id = map_frame_;

  double period = 1.0 / map_publish_rate;
  map_pub_timer_ = rclcpp::create_timer(
      this, this->get_clock(), std::chrono::duration<double>(period), [this]() {
        if (map_dirty_ && last_scan_stamp_.nanoseconds() > 0) {
          publishMap(last_scan_stamp_);
          map_dirty_ = false;
        }
      });

  RCLCPP_INFO(this->get_logger(),
              "IcpMapper (Scan-to-Map Point-to-Plane) started (scan: '%s').",
              scan_topic_.c_str());
}

int64_t IcpMapper::packGridKey(int gx, int gy) {
  return (static_cast<int64_t>(gx) << 32) |
         (static_cast<int64_t>(gy) & 0xFFFFFFFFLL);
}

double IcpMapper::wrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

IcpMapper::Pose2D IcpMapper::composePose(const Pose2D &a, double dx, double dy,
                                         double dyaw) {
  const double c = std::cos(a.yaw);
  const double s = std::sin(a.yaw);
  return {a.x + c * dx - s * dy, a.y + s * dx + c * dy,
          wrapAngle(a.yaw + dyaw)};
}

void IcpMapper::relativePose(const Pose2D &from, const Pose2D &to, double &dx,
                             double &dy, double &dyaw) {
  const double wx = to.x - from.x;
  const double wy = to.y - from.y;
  const double c = std::cos(from.yaw);
  const double s = std::sin(from.yaw);
  dx = c * wx + s * wy;
  dy = -s * wx + c * wy;
  dyaw = wrapAngle(to.yaw - from.yaw);
}

bool IcpMapper::scanToPoints(const sensor_msgs::msg::LaserScan &scan,
                             std::vector<Point2D> &pts) const {
  double lx = 0.0, ly = 0.0, lyaw = 0.0;
  if (!scan.header.frame_id.empty() && scan.header.frame_id != base_frame_) {
    try {
      auto tf = tf_buffer_->lookupTransform(base_frame_, scan.header.frame_id,
                                            tf2::TimePointZero);
      lx = tf.transform.translation.x;
      ly = tf.transform.translation.y;
      const auto &q = tf.transform.rotation;
      lyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "Waiting for TF %s -> %s: %s", base_frame_.c_str(),
                           scan.header.frame_id.c_str(), ex.what());
      return false;
    }
  }

  pts.clear();
  pts.reserve(scan.ranges.size());
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    float r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r >= scan.range_max) {
      continue;
    }
    double angle =
        lyaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    pts.push_back({lx + r * std::cos(angle), ly + r * std::sin(angle)});
  }
  return true;
}

bool IcpMapper::estimateNormal(size_t map_idx, double &nx, double &ny) const {
  const auto &pt = map_points_[map_idx];
  const int cgx = static_cast<int>(std::floor(pt.x / kMapCellSize));
  const int cgy = static_cast<int>(std::floor(pt.y / kMapCellSize));

  double mean_x = 0.0, mean_y = 0.0;
  int count = 0;
  constexpr double kNeighSq = 0.25 * 0.25;

  for (int ox = -1; ox <= 1; ++ox) {
    for (int oy = -1; oy <= 1; ++oy) {
      auto it = map_grid_.find(packGridKey(cgx + ox, cgy + oy));
      if (it == map_grid_.end()) {
        continue;
      }
      for (size_t j : it->second) {
        double dx = map_points_[j].x - pt.x;
        double dy = map_points_[j].y - pt.y;
        if (dx * dx + dy * dy <= kNeighSq) {
          mean_x += map_points_[j].x;
          mean_y += map_points_[j].y;
          ++count;
        }
      }
    }
  }

  if (count < 3) {
    return false;
  }
  mean_x /= count;
  mean_y /= count;

  double cxx = 0.0, cxy = 0.0, cyy = 0.0;
  for (int ox = -1; ox <= 1; ++ox) {
    for (int oy = -1; oy <= 1; ++oy) {
      auto it = map_grid_.find(packGridKey(cgx + ox, cgy + oy));
      if (it == map_grid_.end()) {
        continue;
      }
      for (size_t j : it->second) {
        double dx = map_points_[j].x - pt.x;
        double dy = map_points_[j].y - pt.y;
        if (dx * dx + dy * dy <= kNeighSq) {
          double rx = map_points_[j].x - mean_x;
          double ry = map_points_[j].y - mean_y;
          cxx += rx * rx;
          cxy += rx * ry;
          cyy += ry * ry;
        }
      }
    }
  }

  Eigen::Matrix2d cov;
  cov << cxx, cxy, cxy, cyy;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
  if (eig.info() != Eigen::Success) {
    return false;
  }
  // Smallest eigenvector = normal to the local wall line
  nx = eig.eigenvectors()(0, 0);
  ny = eig.eigenvectors()(1, 0);
  return true;
}

bool IcpMapper::alignScanToMap(const std::vector<Point2D> &scan_pts,
                               Pose2D &pose_inout) const {
  if (scan_pts.size() < 10 || map_points_.size() < 10) {
    return false;
  }

  constexpr int kMaxIters = 20;
  constexpr double kMaxDistSq = kMapCellSize * kMapCellSize;
  constexpr size_t kSrcStride = 2;

  Pose2D p = pose_inout;
  const Pose2D p_init = pose_inout;

  for (int iter = 0; iter < kMaxIters; ++iter) {
    const double c = std::cos(p.yaw);
    const double s = std::sin(p.yaw);

    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    int matched = 0;

    for (size_t i = 0; i < scan_pts.size(); i += kSrcStride) {
      const double lx = scan_pts[i].x;
      const double ly = scan_pts[i].y;

      // Current world position of this scan point
      const double wx = p.x + c * lx - s * ly;
      const double wy = p.y + s * lx + c * ly;

      const int cgx = static_cast<int>(std::floor(wx / kMapCellSize));
      const int cgy = static_cast<int>(std::floor(wy / kMapCellSize));

      double best_sq = kMaxDistSq;
      int best_idx = -1;
      for (int ox = -1; ox <= 1; ++ox) {
        for (int oy = -1; oy <= 1; ++oy) {
          auto it = map_grid_.find(packGridKey(cgx + ox, cgy + oy));
          if (it == map_grid_.end()) {
            continue;
          }
          for (size_t j : it->second) {
            double ex = map_points_[j].x - wx;
            double ey = map_points_[j].y - wy;
            double d_sq = ex * ex + ey * ey;
            if (d_sq < best_sq) {
              best_sq = d_sq;
              best_idx = static_cast<int>(j);
            }
          }
        }
      }

      if (best_idx < 0) {
        continue;
      }

      const auto &q = map_points_[static_cast<size_t>(best_idx)];
      const double rx = wx - q.x;
      const double ry = wy - q.y;

      // Jacobian of (wx, wy) w.r.t. (x, y, yaw):
      // d(wx)/d(yaw) = -s*lx - c*ly,  d(wy)/d(yaw) = c*lx - s*ly
      const double j_yaw_x = -s * lx - c * ly;
      const double j_yaw_y = c * lx - s * ly;

      double nx = 0.0, ny = 0.0;
      if (estimateNormal(static_cast<size_t>(best_idx), nx, ny)) {
        // Point-to-plane residual: e = n^T * (w - q)
        double err = nx * rx + ny * ry;
        Eigen::Vector3d J(nx, ny, nx * j_yaw_x + ny * j_yaw_y);
        // Huber-like IRLS weight to down-weight outliers
        double w = 1.0 / (1.0 + std::abs(err) * 5.0);
        H += w * (J * J.transpose());
        b += w * J * err;
      } else {
        // Fallback point-to-point for isolated points
        Eigen::RowVector3d Jx(1.0, 0.0, j_yaw_x);
        Eigen::RowVector3d Jy(0.0, 1.0, j_yaw_y);
        H += 0.2 * (Jx.transpose() * Jx + Jy.transpose() * Jy);
        b += 0.2 * (Jx.transpose() * rx + Jy.transpose() * ry);
      }
      ++matched;
    }

    if (matched < 10) {
      return false;
    }

    // Small Levenberg-Marquardt damping for numerical stability
    H += Eigen::Matrix3d::Identity() * 1e-4;
    Eigen::Vector3d delta = -H.ldlt().solve(b);
    if (!delta.allFinite()) {
      return false;
    }

    p.x += delta(0);
    p.y += delta(1);
    p.yaw = wrapAngle(p.yaw + delta(2));

    if (delta(0) * delta(0) + delta(1) * delta(1) < 1e-8 &&
        std::abs(delta(2)) < 1e-4) {
      break;
    }
  }

  // Reject unphysical jumps from the predicted pose
  if (std::hypot(p.x - p_init.x, p.y - p_init.y) > 0.5 ||
      std::abs(wrapAngle(p.yaw - p_init.yaw)) > 0.5) {
    return false;
  }

  pose_inout = p;
  return true;
}

void IcpMapper::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
  const rclcpp::Time stamp(scan->header.stamp, RCL_ROS_TIME);
  std::vector<Point2D> curr_pts;
  if (!scanToPoints(*scan, curr_pts)) {
    return;
  }
  if (curr_pts.empty()) {
    broadcastPoseTf(stamp);
    return;
  }

  last_scan_stamp_ = stamp;

  if (!has_map_) {
    has_map_ = true;
    keyframe_pose_ = pose_;
    broadcastPoseTf(stamp);
    appendToMap(curr_pts);
    publishMap(stamp);
    publishTrajectory(stamp);
    return;
  }

  // Constant-velocity initial guess in base_link frame
  Pose2D predicted = composePose(pose_, vel_dx_, vel_dy_, vel_dyaw_);
  Pose2D aligned = predicted;

  if (!alignScanToMap(curr_pts, aligned)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Scan-to-Map ICP failed; holding previous pose.");
    vel_dx_ = vel_dy_ = vel_dyaw_ = 0.0;
    broadcastPoseTf(stamp);
    return;
  }

  relativePose(pose_, aligned, vel_dx_, vel_dy_, vel_dyaw_);
  pose_ = aligned;
  broadcastPoseTf(stamp);

  // Only add new points to the global map at keyframes
  double kf_dx = 0.0, kf_dy = 0.0, kf_dyaw = 0.0;
  relativePose(keyframe_pose_, pose_, kf_dx, kf_dy, kf_dyaw);
  if (std::hypot(kf_dx, kf_dy) >= keyframe_dist_ ||
      std::abs(kf_dyaw) >= keyframe_angle_) {
    keyframe_pose_ = pose_;
    appendToMap(curr_pts);
  }

  publishTrajectory(stamp);
}

void IcpMapper::broadcastPoseTf(const rclcpp::Time &stamp) const {
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = map_frame_;
  tf_msg.child_frame_id = base_frame_;
  tf_msg.transform.translation.x = pose_.x;
  tf_msg.transform.translation.y = pose_.y;
  tf_msg.transform.translation.z = 0.0;
  tf_msg.transform.rotation.z = std::sin(0.5 * pose_.yaw);
  tf_msg.transform.rotation.w = std::cos(0.5 * pose_.yaw);
  tf_broadcaster_->sendTransform(tf_msg);
}

void IcpMapper::appendToMap(const std::vector<Point2D> &scan_pts) {
  const double c = std::cos(pose_.yaw);
  const double s = std::sin(pose_.yaw);

  for (const auto &p : scan_pts) {
    double wx = pose_.x + c * p.x - s * p.y;
    double wy = pose_.y + s * p.x + c * p.y;
    int vx = static_cast<int>(std::floor(wx / min_point_spacing_));
    int vy = static_cast<int>(std::floor(wy / min_point_spacing_));
    if (occupied_voxels_.insert(packGridKey(vx, vy)).second) {
      size_t new_idx = map_points_.size();
      map_points_.push_back({wx, wy});
      int cgx = static_cast<int>(std::floor(wx / kMapCellSize));
      int cgy = static_cast<int>(std::floor(wy / kMapCellSize));
      map_grid_[packGridKey(cgx, cgy)].push_back(new_idx);
      map_dirty_ = true;
    }
  }
}

void IcpMapper::publishMap(const rclcpp::Time &stamp) const {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = map_frame_;
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(map_points_.size());
  cloud.is_dense = true;
  cloud.is_bigendian = false;
  cloud.point_step = 12; // 3 * float32 (x, y, z)
  cloud.row_step = cloud.point_step * cloud.width;

  const char *names[3] = {"x", "y", "z"};
  cloud.fields.resize(3);
  for (int i = 0; i < 3; ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = static_cast<uint32_t>(i * 4);
    cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[i].count = 1;
  }

  cloud.data.resize(cloud.row_step);
  for (size_t i = 0; i < map_points_.size(); ++i) {
    float xyz[3] = {static_cast<float>(map_points_[i].x),
                    static_cast<float>(map_points_[i].y), 0.0f};
    std::memcpy(&cloud.data[i * cloud.point_step], xyz, sizeof(xyz));
  }

  map_cloud_pub_->publish(cloud);
}

void IcpMapper::publishTrajectory(const rclcpp::Time &stamp) {
  if (has_last_traj_) {
    double d = std::hypot(pose_.x - last_traj_pose_.x,
                          pose_.y - last_traj_pose_.y);
    double da = std::abs(wrapAngle(pose_.yaw - last_traj_pose_.yaw));
    if (d < 0.05 && da < 0.05) {
      return;
    }
  }

  geometry_msgs::msg::PoseStamped ps;
  ps.header.stamp = stamp;
  ps.header.frame_id = map_frame_;
  ps.pose.position.x = pose_.x;
  ps.pose.position.y = pose_.y;
  ps.pose.orientation.z = std::sin(0.5 * pose_.yaw);
  ps.pose.orientation.w = std::cos(0.5 * pose_.yaw);

  trajectory_msg_.header.stamp = stamp;
  trajectory_msg_.poses.push_back(ps);
  trajectory_pub_->publish(trajectory_msg_);

  last_traj_pose_ = pose_;
  has_last_traj_ = true;
}

bool IcpMapper::hasMapData() const { return !map_points_.empty(); }

const std::string &IcpMapper::mapDir() const { return map_dir_; }

const std::string &IcpMapper::defaultMapName() const { return map_name_; }

bool IcpMapper::saveMap(const std::string &dir, const std::string &name) const {
  if (map_points_.empty()) {
    std::cerr << "No ICP map points recorded yet; nothing to save.\n";
    return false;
  }

  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (ec) {
    std::cerr << "Failed to create directory '" << dir << "': " << ec.message()
              << "\n";
    return false;
  }

  double min_x = map_points_[0].x, max_x = map_points_[0].x;
  double min_y = map_points_[0].y, max_y = map_points_[0].y;
  for (const auto &pt : map_points_) {
    min_x = std::min(min_x, pt.x);
    max_x = std::max(max_x, pt.x);
    min_y = std::min(min_y, pt.y);
    max_y = std::max(max_y, pt.y);
  }

  const double pad = 1.0;
  const double origin_x = min_x - pad;
  const double origin_y = min_y - pad;
  const double res = min_point_spacing_;
  const int width =
      static_cast<int>(std::ceil((max_x + pad - origin_x) / res)) + 1;
  const int height =
      static_cast<int>(std::ceil((max_y + pad - origin_y) / res)) + 1;

  std::vector<uint8_t> grid(static_cast<size_t>(width) * height, 205);
  for (const auto &pt : map_points_) {
    int gx = static_cast<int>(std::floor((pt.x - origin_x) / res));
    int gy = static_cast<int>(std::floor((pt.y - origin_y) / res));
    if (gx >= 0 && gx < width && gy >= 0 && gy < height) {
      int img_row = height - 1 - gy;
      grid[static_cast<size_t>(img_row) * width + gx] = 0;
    }
  }

  const std::string pgm_filename = name + ".pgm";
  const std::filesystem::path pgm_path = std::filesystem::path(dir) / pgm_filename;
  const std::filesystem::path yaml_path =
      std::filesystem::path(dir) / (name + ".yaml");

  std::ofstream pgm(pgm_path, std::ios::binary);
  if (!pgm) {
    std::cerr << "Failed to open '" << pgm_path << "' for writing.\n";
    return false;
  }
  pgm << "P5\n" << width << " " << height << "\n255\n";
  pgm.write(reinterpret_cast<const char *>(grid.data()),
            static_cast<std::streamsize>(grid.size()));
  pgm.close();

  std::ofstream yaml(yaml_path);
  if (!yaml) {
    std::cerr << "Failed to open '" << yaml_path << "' for writing.\n";
    return false;
  }
  yaml << "image: " << pgm_filename << "\n";
  yaml << "mode: trinary\n";
  yaml << "resolution: " << res << "\n";
  yaml << "origin: [" << origin_x << ", " << origin_y << ", 0.0]\n";
  yaml << "negate: 0\n";
  yaml << "occupied_thresh: 0.65\n";
  yaml << "free_thresh: 0.25\n";
  yaml.close();

  std::cout << "Saved ICP map to:\n  " << pgm_path << "\n  " << yaml_path
            << "\n";
  return true;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<IcpMapper>();
  rclcpp::spin(node);

  if (node->hasMapData()) {
    std::ifstream tty_in("/dev/tty");
    std::istream &in_stream = tty_in.is_open() ? tty_in : std::cin;
    if (!tty_in.is_open()) {
      std::cin.clear();
    }

    std::cout << "\nSave ICP map before exiting? [y/N]: " << std::flush;
    std::string reply;
    if (std::getline(in_stream, reply) &&
        (!reply.empty() && (reply[0] == 'y' || reply[0] == 'Y'))) {
      std::cout << "Enter map name [" << node->defaultMapName()
                << "]: " << std::flush;
      std::string name;
      std::getline(in_stream, name);
      if (name.empty()) {
        name = node->defaultMapName();
      }
      node->saveMap(node->mapDir(), name);
    }
  }

  rclcpp::shutdown();
  return 0;
}
