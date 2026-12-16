#pragma once
#include <QWidget>
#include <QLabel>
#include <QCheckBox>
#include <QPushButton>
#include <QJsonObject>
#include <functional>
#include <optional>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rviz_interactive_control
{
// Selection/event UI only. No vehicle, route, actor or Coordinator clients.
class PassengerControl : public QWidget
{
public:
  explicit PassengerControl(QWidget * parent = nullptr);
  void initialize(rclcpp::Node::SharedPtr node,
    std::function<bool(bool)> select_tool, std::function<void()> release_tool);
  void set_status_observer(std::function<void(const QJsonObject &)> observer);
  // Returns the map length [m] of one screen pixel at a point, or 0 if unknown.
  void set_pixel_size(std::function<double(const geometry_msgs::msg::Point &)> pixel_size);
private:
  void select(bool pickup);
  void receive(bool pickup, geometry_msgs::msg::PoseStamped pose);
  void refresh();
  void markers(bool clear = false);
  double label_height(const geometry_msgs::msg::PoseStamped & pose) const;
  void cancel();
  void request();
  rclcpp::Node::SharedPtr node_;
  std::function<bool(bool)> select_tool_;
  std::function<void()> release_tool_;
  std::function<void(const QJsonObject &)> status_observer_;
  std::function<double(const geometry_msgs::msg::Point &)> pixel_size_;
  std::vector<double> label_heights_;  // as last published, one per destination
  QCheckBox * enabled_;
  QPushButton * pickup_button_;
  QPushButton * dropoff_button_;
  QPushButton * request_button_;
  QPushButton * cancel_button_;
  QLabel * pickup_label_;
  QLabel * dropoff_label_;
  QLabel * state_label_;
  std::optional<geometry_msgs::msg::PoseStamped> pickup_;
  // One destination is P→D; two or three add ordered intermediate stops.
  std::vector<geometry_msgs::msg::PoseStamped> destinations_;
  std::optional<bool> selecting_;
  QString request_id_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr request_pub_, cancel_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pickup_sub_, dropoff_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
};
}
