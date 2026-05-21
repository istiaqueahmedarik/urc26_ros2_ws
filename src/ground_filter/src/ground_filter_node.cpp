#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cmath>

class GroundFilterNode : public rclcpp::Node
{
public:
  GroundFilterNode() : Node("ground_filter_node")
  {
    // LiDAR position in base_link frame
    this->declare_parameter("lidar_x", 0.3);
    this->declare_parameter("lidar_y", 0.0);
    this->declare_parameter("lidar_z", 0.7);

    // Angular band to KEEP (degrees below horizontal)
    // 15° = shallow rays (near horizontal, far ground/obstacles)
    // 52° = steep rays (close ground hits)
    this->declare_parameter("angle_min_deg", 15.0);  // keep rays steeper than this
    this->declare_parameter("angle_max_deg", 52.0);  // reject rays steeper than this

    this->declare_parameter("input_topic",  "/cloud_registered_body");
    this->declare_parameter("output_topic", "/cloud_filtered");

    lidar_x_ = this->get_parameter("lidar_x").as_double();
    lidar_y_ = this->get_parameter("lidar_y").as_double();
    lidar_z_ = this->get_parameter("lidar_z").as_double();

    angle_min_ = this->get_parameter("angle_min_deg").as_double() * M_PI / 180.0;
    angle_max_ = this->get_parameter("angle_max_deg").as_double() * M_PI / 180.0;

    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      this->get_parameter("input_topic").as_string(), 10,
      std::bind(&GroundFilterNode::callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      this->get_parameter("output_topic").as_string(), 10);

    RCLCPP_INFO(this->get_logger(),
      "Angular filter ready: keeping %.1f° to %.1f° below horizontal",
      this->get_parameter("angle_min_deg").as_double(),
      this->get_parameter("angle_max_deg").as_double());
  }

private:
  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *cloud);

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>);
    filtered->header = cloud->header;

    for (const auto & pt : cloud->points)
    {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
        continue;

      // Vector from LiDAR origin to point
      double dx = pt.x - lidar_x_;
      double dy = pt.y - lidar_y_;
      double dz = pt.z - lidar_z_;

      double horiz_dist = std::sqrt(dx*dx + dy*dy);
      if (horiz_dist < 0.01) continue;

      // Elevation angle: negative = pointing down
      double elevation = std::atan2(dz, horiz_dist);

      // Keep only downward rays in [angle_min, angle_max] below horizontal
     // double elev_down = -elevation;  // positive when pointing down
      if (elevation >= angle_min_ && elevation <= angle_max_)
      {
        filtered->points.push_back(pt);
      }
    }

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*filtered, out);
    out.header = msg->header;
    pub_->publish(out);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  double lidar_x_, lidar_y_, lidar_z_;
  double angle_min_, angle_max_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundFilterNode>());
  rclcpp::shutdown();
  return 0;
}
