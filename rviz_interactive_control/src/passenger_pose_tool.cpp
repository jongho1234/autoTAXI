#include <cmath>
#include <rviz_default_plugins/tools/pose/pose_tool.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rviz_interactive_control
{
class PassengerPoseTool : public rviz_default_plugins::tools::PoseTool
{
public:
  explicit PassengerPoseTool(const char * topic) : topic_(topic) {}
  void onInitialize() override
  {
    PoseTool::onInitialize();
    node_=context_->getRosNodeAbstraction().lock()->get_raw_node();
    pub_=node_->create_publisher<geometry_msgs::msg::PoseStamped>(topic_,10);
  }
protected:
  void onPoseSet(double x,double y,double theta) override
  {
    if (context_->getFixedFrame() != "map" || !std::isfinite(x) ||
      !std::isfinite(y) || !std::isfinite(theta)) { return; }
    geometry_msgs::msg::PoseStamped p; p.header.frame_id="map"; p.header.stamp=node_->now();
    p.pose.position.x=x; p.pose.position.y=y;
    // PoseTool selects on the fixed-frame XY plane. Height is deliberately
    // unvalidated here; the future Manager must resolve the ground/shoulder.
    p.pose.orientation=orientationAroundZAxis(theta); pub_->publish(p);
  }
private:
  std::string topic_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
};
class PassengerPickupTool : public PassengerPoseTool
{
public: PassengerPickupTool() : PassengerPoseTool("/interactive/passenger/pickup_pose") {}
};
class PassengerDropoffTool : public PassengerPoseTool
{
public: PassengerDropoffTool() : PassengerPoseTool("/interactive/passenger/dropoff_pose") {}
};
}
PLUGINLIB_EXPORT_CLASS(rviz_interactive_control::PassengerPickupTool, rviz_common::Tool)
PLUGINLIB_EXPORT_CLASS(rviz_interactive_control::PassengerDropoffTool, rviz_common::Tool)
