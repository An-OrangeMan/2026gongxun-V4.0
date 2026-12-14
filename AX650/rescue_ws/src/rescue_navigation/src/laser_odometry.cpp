#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <Eigen/Geometry>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "yalio_lib/plicp.hpp"

namespace
{
void set_planar_covariance(std::array<double, 36> & covariance, const Eigen::Matrix3d & planar)
{
  constexpr std::array<size_t, 3> axes = {0, 1, 5};
  for (size_t row = 0; row < axes.size(); ++row) {
    for (size_t column = 0; column < axes.size(); ++column) {
      covariance[6 * axes[row] + axes[column]] = planar(row, column);
    }
  }
  covariance[14] = covariance[21] = covariance[28] = 1e6;
}

class LaserOdometry : public rclcpp::Node
{
public:
  LaserOdometry()
  : Node("laser_odometry"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_),
    tf_broadcaster_(*this)
  {
    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {update(*scan);});
    const auto imu_topic = declare_parameter<std::string>("imu_topic", "");
    if (!imu_topic.empty()) {
      imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr imu) {
          const auto & stamp = imu->header.stamp;
          const auto & rate = imu->angular_velocity;
          const Eigen::Vector3d angular_velocity(rate.x, rate.y, rate.z);
          if (imu->header.frame_id.empty() || imu->angular_velocity_covariance[0] < 0.0 ||
            stamp.sec < 0 || (stamp.sec == 0 && stamp.nanosec == 0) || !angular_velocity.allFinite())
          {
            return;
          }
          gyro_samples_.push_back({rclcpp::Time(stamp), imu->header.frame_id, angular_velocity});
          if (gyro_samples_.size() > 4) {
            gyro_samples_.pop_front();
          }
        });
    }
  }

private:
  struct GyroSample
  {
    rclcpp::Time stamp;
    std::string frame;
    Eigen::Vector3d angular_velocity;
  };

  void update(const sensor_msgs::msg::LaserScan & scan)
  {
    const rclcpp::Time stamp(scan.header.stamp);
    if (stamp.nanoseconds() == 0 || (last_stamp_ && stamp <= *last_stamp_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for increasing scan timestamps");
      return;
    }

    Eigen::Isometry3d base_from_laser;
    try {
      base_from_laser = tf2::transformToEigen(
        tf_buffer_.lookupTransform("base_link", scan.header.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
      return;
    }

    // Use the full mounting rotation before projecting onto the chassis plane.
    const auto rotation_xy = base_from_laser.linear().topLeftCorner<2, 2>();
    const auto origin_xy = base_from_laser.translation().head<2>();
    yalio::PointCloud2D points;
    points.reserve(scan.ranges.size());
    double angle = scan.angle_min;
    for (const float range : scan.ranges) {
      if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max) {
        const Eigen::Vector2d point(range * std::cos(angle), range * std::sin(angle));
        points.emplace_back(origin_xy + rotation_xy * point);
      }
      angle += scan.angle_increment;
    }
    if (points.size() < 5) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Too few valid laser returns");
      return;
    }

    nav_msgs::msg::Odometry odometry;
    Eigen::Matrix3d velocity_covariance = Eigen::Matrix3d::Identity() * 1e6;
    if (last_stamp_) {
      const double dt = (stamp - *last_stamp_).seconds();
      Eigen::Isometry2d guess = Eigen::Isometry2d::Identity();
      // Pick a gyro sample near the scan interval midpoint at the nominal 10 Hz output rate.
      if (dt <= 0.25 && !gyro_samples_.empty()) {
        const auto midpoint = *last_stamp_ + rclcpp::Duration::from_seconds(dt / 2.0);
        const auto closest = std::min_element(
          gyro_samples_.begin(), gyro_samples_.end(),
          [&midpoint](const GyroSample & a, const GyroSample & b) {
            return std::abs((a.stamp - midpoint).seconds()) <
                   std::abs((b.stamp - midpoint).seconds());
          });
        if (std::abs((closest->stamp - midpoint).seconds()) <= 0.12) {
          try {
            const auto base_from_imu = tf2::transformToEigen(
              tf_buffer_.lookupTransform("base_link", closest->frame, tf2::TimePointZero));
            const double yaw = (base_from_imu.linear() * closest->angular_velocity).z() * dt;
            guess.linear() = Eigen::Rotation2Dd(yaw).toRotationMatrix();
            RCLCPP_INFO_ONCE(get_logger(), "Using IMU angular velocity to seed laser scan matching");
          } catch (const tf2::TransformException & error) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000, "IMU mounting TF unavailable: %s", error.what());
          }
        }
      }
      const auto match = matcher_.align(points, last_points_, guess);
      if (!match.converged) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Laser scan match did not converge");
        return;
      }

      const Eigen::Matrix2d base_from_previous = match.transform.linear().transpose();
      const Eigen::Vector2d velocity = base_from_previous * match.transform.translation() / dt;
      odometry.twist.twist.linear.x = velocity.x();
      odometry.twist.twist.linear.y = velocity.y();
      odometry.twist.twist.angular.z = Eigen::Rotation2Dd(match.transform.linear()).angle() / dt;

      Eigen::Matrix3d to_base = Eigen::Matrix3d::Identity();
      to_base.topLeftCorner<2, 2>() = base_from_previous;
      velocity_covariance = to_base * match.covariance * to_base.transpose() / (dt * dt);

      // Carry the previous pose uncertainty through this displacement in odom.
      const Eigen::Vector2d displacement = pose_.linear() * match.transform.translation();
      Eigen::Matrix3d carry = Eigen::Matrix3d::Identity();
      carry(0, 2) = -displacement.y();
      carry(1, 2) = displacement.x();
      Eigen::Matrix3d to_odom = Eigen::Matrix3d::Identity();
      to_odom.topLeftCorner<2, 2>() = pose_.linear();
      pose_covariance_ = carry * pose_covariance_ * carry.transpose() +
        to_odom * match.covariance * to_odom.transpose();
      pose_ = pose_ * match.transform;
    }

    last_points_ = std::move(points);
    last_stamp_ = stamp;

    odometry.header.stamp = stamp;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "base_link";
    odometry.pose.pose.position.x = pose_.translation().x();
    odometry.pose.pose.position.y = pose_.translation().y();
    const double yaw = Eigen::Rotation2Dd(pose_.linear()).angle();
    odometry.pose.pose.orientation.z = std::sin(yaw / 2.0);
    odometry.pose.pose.orientation.w = std::cos(yaw / 2.0);
    set_planar_covariance(odometry.pose.covariance, pose_covariance_);
    set_planar_covariance(odometry.twist.covariance, velocity_covariance);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odometry.header;
    transform.child_frame_id = odometry.child_frame_id;
    transform.transform.translation.x = pose_.translation().x();
    transform.transform.translation.y = pose_.translation().y();
    transform.transform.rotation = odometry.pose.pose.orientation;
    tf_broadcaster_.sendTransform(transform);
    odom_publisher_->publish(odometry);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  std::deque<GyroSample> gyro_samples_;
  yalio::PlIcp matcher_;
  yalio::PointCloud2D last_points_;
  std::optional<rclcpp::Time> last_stamp_;
  Eigen::Isometry2d pose_ = Eigen::Isometry2d::Identity();
  Eigen::Matrix3d pose_covariance_ = Eigen::Matrix3d::Zero();
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LaserOdometry>());
  rclcpp::shutdown();
  return 0;
}
