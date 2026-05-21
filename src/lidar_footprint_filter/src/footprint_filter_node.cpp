#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class FootprintFilterNode : public rclcpp::Node
{
public:
    FootprintFilterNode() : Node("footprint_filter_node")
    {
        // Declare and get topic parameters
        this->declare_parameter<std::string>("input_topic", "/points_raw");
        std::string input_topic = this->get_parameter("input_topic").as_string();

        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic, rclcpp::SensorDataQoS(),
            std::bind(&FootprintFilterNode::cloud_callback, this, std::placeholders::_1));

        pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/cloud_filtered", 10);
            
        RCLCPP_INFO(this->get_logger(), "Filtering footprint from %s to /cloud_filtered", input_topic.c_str());
    }

private:
    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // Create the output message with the exact same metadata/fields as input
        sensor_msgs::msg::PointCloud2 out_msg;
        out_msg.header = msg->header;
        out_msg.height = 1;
        out_msg.fields = msg->fields;
        out_msg.is_bigendian = msg->is_bigendian;
        out_msg.point_step = msg->point_step;
        out_msg.is_dense = msg->is_dense;

        // Pre-allocate memory to make it fast
        out_msg.data.reserve(msg->data.size());

        // Iterators to safely read x and y coordinates
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        
        // Raw pointer to copy the unadulterated point data (preserves time/ring fields)
        const uint8_t* raw_ptr = msg->data.data();

        uint32_t valid_points = 0;

        // Loop through all points in the cloud
        for (size_t i = 0; i < msg->width * msg->height; ++i, ++iter_x, ++iter_y, raw_ptr += msg->point_step)
        {
            float x = *iter_x;
            float y = *iter_y;

            // THE CROP BOX: Front 0.5m, Back -0.2m, Sides[-0.3m, 0.3m]
            if (x > -0.5 && x < 0.5 && y > -0.3 && y < 0.3)
            {
                continue; // Point is inside the robot, skip it!
            }

            // Point is outside the robot, copy the raw byte chunk to the output
            out_msg.data.insert(out_msg.data.end(), raw_ptr, raw_ptr + msg->point_step);
            valid_points++;
        }

        // Update final cloud dimensions
        out_msg.width = valid_points;
        out_msg.row_step = valid_points * out_msg.point_step;

        pub_->publish(out_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FootprintFilterNode>());
    rclcpp::shutdown();
    return 0;
}
