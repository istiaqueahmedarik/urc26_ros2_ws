#include <memory>
#include <vector>
#include <cmath>
#include <limits>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/features/boundary.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>

class CliffDetector : public rclcpp::Node {
public:
    CliffDetector() : Node("cliff_detector") {
        // --- Parameters ---
        
        // PCL Sensitivity
        this->declare_parameter("allowed_drop_radius", 0.3); // Radius to define an edge
        
        // Distance Limits
        this->declare_parameter("blind_radius", 0.8);        // Distance to ignore the rover body
        this->declare_parameter("max_detection_dist", 6.0);  // Max range of reliable sensor vision
        
        // Directional "Look Ahead" Mitigation Parameters
        this->declare_parameter("check_dist", 0.4);          // How far ahead to look for ground (meters)
        this->declare_parameter("check_radius", 0.3);        // Size of the area to check ahead (meters)
        
        // Publishers & Subscribers
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/ground", 10, std::bind(&CliffDetector::topic_callback, this, std::placeholders::_1));
        
        edge_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cliff_edges", 10);
        marker_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/cliff_marker", 10);

        RCLCPP_INFO(this->get_logger(), "Cliff Detector Node initialized with Directional Filtering.");
    }

private:
    void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        // 1. Convert ROS2 PointCloud2 to PCL
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        if (cloud->empty()) return;

        // 2. Setup KD-Tree for spatial searching
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(cloud);

        // 3. Estimate Normals
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
        ne.setInputCloud(cloud);
        ne.setSearchMethod(tree);
        ne.setKSearch(30);
        ne.compute(*normals);

        // 4. Boundary Estimation
        pcl::BoundaryEstimation<pcl::PointXYZ, pcl::Normal, pcl::Boundary> est;
        pcl::PointCloud<pcl::Boundary> boundaries;
        est.setInputCloud(cloud);
        est.setInputNormals(normals);
        est.setRadiusSearch(this->get_parameter("allowed_drop_radius").as_double());
        est.setSearchMethod(tree);
        est.compute(boundaries);

        // 5. Filter logic and Threat Tracking
        pcl::PointCloud<pcl::PointXYZ>::Ptr edge_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        bool cliff_found = false;
        pcl::PointXYZ closest_point;
        float min_dist = std::numeric_limits<float>::max();

        double blind_r = this->get_parameter("blind_radius").as_double();
        double max_d = this->get_parameter("max_detection_dist").as_double();
        double check_dist = this->get_parameter("check_dist").as_double();
        double check_radius = this->get_parameter("check_radius").as_double();

        for (size_t i = 0; i < cloud->points.size(); ++i) {
            if (boundaries[i].boundary_point > 0) {
                float x = cloud->points[i].x;
                float y = cloud->points[i].y;
                float z = cloud->points[i].z;
                float dist = std::sqrt(x*x + y*y);

                // Skip points inside the physical blind spot (the rover footprint)
                if (dist < blind_r) continue;

                // --- DIRECTIONAL MITIGATION ---
                // Create a point slightly "ahead" along the same vector
                float angle = std::atan2(y, x);
                pcl::PointXYZ test_point;
                test_point.x = x + std::cos(angle) * check_dist;
                test_point.y = y + std::sin(angle) * check_dist;
                test_point.z = z;

                std::vector<int> pointIdxRadiusSearch;
                std::vector<float> pointRadiusSquaredDistance;

                // If ground exists ahead of this boundary point, it's just the inner FOV edge. Ignore it.
                if (tree->radiusSearch(test_point, check_radius, pointIdxRadiusSearch, pointRadiusSquaredDistance) > 0) {
                    continue; 
                }

                // If we pass the check, and it's within our max sensor range, it's a real cliff
                if (dist < (max_d - 0.5)) {
                    edge_cloud->points.push_back(cloud->points[i]);
                    
                    // Track closest point for the warning marker
                    if (dist < min_dist) {
                        min_dist = dist;
                        closest_point = cloud->points[i];
                        cliff_found = true;
                    }
                }
            }
        }

        // 6. Publish Visualization and Alerts
        if (cliff_found) {
            publish_marker(closest_point, msg->header);
            
            sensor_msgs::msg::PointCloud2 output_msg;
            pcl::toROSMsg(*edge_cloud, output_msg);
            output_msg.header = msg->header;
            edge_publisher_->publish(output_msg);

            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "CRITICAL: Cliff detected at %.2f meters.", min_dist);
        }
    }

    void publish_marker(const pcl::PointXYZ& point, const std_msgs::msg::Header& header) {
        visualization_msgs::msg::Marker marker;
        marker.header = header;
        marker.ns = "cliff_threat";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        
        marker.pose.position.x = point.x;
        marker.pose.position.y = point.y;
        marker.pose.position.z = point.z;
        
        // Scale: 0.5m highly visible sphere
        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 0.5;
        
        // Color: Solid Red
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;
        
        marker.lifetime = rclcpp::Duration::from_seconds(0.5);
        marker_publisher_->publish(marker);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr edge_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CliffDetector>());
    rclcpp::shutdown();
    return 0;
}
