#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
namespace wato::perception
{

class TrafficLightNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit TrafficLightNode(const rclcpp::NodeOptions & options)
  : LifecycleNode("traffic_light_node", options)
  {
    declare_parameter<std::string>("image_topic", "/camera_pano_nn/image_rect_compressed");
  }

private:
  using Image = sensor_msgs::msg::CompressedImage;

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto topic = get_parameter("image_topic").as_string();
    received_image_ = false;
    camera_subscription_ = create_subscription<Image>(
      topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](Image::ConstSharedPtr image) {
        if (!received_image_ && !image->data.empty()) {
          RCLCPP_INFO(get_logger(), "Received a front-camera image");
          received_image_ = true;
        }
      });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    camera_subscription_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    camera_subscription_.reset();
    return CallbackReturn::SUCCESS;
  }

  rclcpp::Subscription<Image>::SharedPtr camera_subscription_;
  bool received_image_{false};
};

} 

RCLCPP_COMPONENTS_REGISTER_NODE(wato::perception::TrafficLightNode)
