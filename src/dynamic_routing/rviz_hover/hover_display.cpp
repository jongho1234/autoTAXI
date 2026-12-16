// Read-only screen-space hit testing. RViz's own camera handles zoom and pan.
#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <vector>
#include <QCursor>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QFontDatabase>
#include <QLabel>
#include <QPointer>
#include <QToolTip>
#include <OgreCamera.h>
#include <OgreVector4.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <std_msgs/msg/string.hpp>

namespace dynamic_routing_rviz {
class RoadHover : public rviz_common::Display {
  Q_OBJECT
public:
  ~RoadHover() override {
    if (!text_.isEmpty()) QToolTip::hideText();
    delete totals_.data();
  }
  void onInitialize() override {
    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    QFontDatabase::addApplicationFont("/tmp/dynamic-routing-overlay/NanumGothic.ttf");
    totals_ = new QLabel(context_->getViewManager()->getRenderPanel());
    totals_->setFont(QFont("NanumGothic", 16));
    totals_->setStyleSheet("QLabel { color: white; background: black; padding: 8px; }");
    totals_->setAlignment(Qt::AlignCenter);
    totals_->setAttribute(Qt::WA_TransparentForMouseEvents);
    // RViz's Ogre view is a native window; text needs a native sibling above it.
    totals_->setAttribute(Qt::WA_NativeWindow);
    totals_->setText(QString::fromUtf8("최적경로 : 없음\n대체경로 : 없음"));
    status_subscription_ = node->create_subscription<std_msgs::msg::String>(
      "/experimental/dynamic_routing/status", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        const auto root = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        const auto optimal = root["total_cost"], alternative = root["alternative_cost"];
        QString next = optimal.isDouble()
          ? QString::fromUtf8("최적경로 : %1 m").arg(optimal.toDouble(), 0, 'f', 1)
          : QString::fromUtf8("최적경로 : 없음");
        next += optimal.isDouble() && alternative.isDouble()
          ? QString::fromUtf8("\n대체경로 : %1 m (차이 %2 m)")
              .arg(alternative.toDouble(), 0, 'f', 1)
              .arg(alternative.toDouble() - optimal.toDouble(), 0, 'f', 1)
          : QString::fromUtf8("\n대체경로 : 없음");
        std::lock_guard<std::mutex> lock(mutex_);
        totals_text_ = next;
      });
    subscription_ = node->create_subscription<std_msgs::msg::String>(
      "/experimental/dynamic_routing/road_info", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) {
        const auto root = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        std::vector<Road> next;
        for (const auto value : root["roads"].toArray()) {
          auto object = value.toObject();
          Road road;
          road.text = QString("Road ID: %1\nAvg Cost: %2 m-eq")
                        .arg(object["id"].toInt()).arg(object["total"].toString());
          for (const auto value : object["line"].toArray()) {
            auto xyz = value.toArray();
            road.line.emplace_back(xyz[0].toDouble(), xyz[1].toDouble(), xyz[2].toDouble()+.5);
          }
          next.push_back(std::move(road));
        }
        std::lock_guard<std::mutex> lock(mutex_);
        roads_ = std::move(next);
      });
  }
  void onDisable() override {
    QToolTip::hideText(); text_.clear();
    if (totals_) totals_->hide();
  }
  void update(float, float) override {
    if (!isEnabled()) return;
    auto panel = context_->getViewManager()->getRenderPanel();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!totals_text_.isEmpty()) totals_->setText(totals_text_);
    }
    totals_->adjustSize();
    totals_->move(std::max(0, (panel->width() - totals_->width()) / 2), 10);
    totals_->show();
    totals_->raise();
    auto view = panel->getViewController();
    if (!view || context_->getFixedFrame() != "map") return;
    const auto global = QCursor::pos();
    const auto mouse = panel->mapFromGlobal(global);
    QString found;
    double nearest = 8.0;  // Pixel hit radius stays readable at every zoom level.
    if (panel->isVisible() && panel->rect().contains(mouse)) {
      const auto camera = view->getCamera();
      const auto transform = camera->getProjectionMatrix() * camera->getViewMatrix();
      auto screen = [&](const Ogre::Vector3 & p) {
        auto clip = transform * Ogre::Vector4(p.x,p.y,p.z,1);
        if (clip.w <= 0) return QPointF(-1e6,-1e6);
        return QPointF((clip.x/clip.w+1)*panel->width()/2,
                       (1-clip.y/clip.w)*panel->height()/2);
      };
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & road : roads_) {
        for (size_t i=1; i<road.line.size(); ++i) {
          auto a=screen(road.line[i-1]), b=screen(road.line[i]);
          auto d=b-a, q=QPointF(mouse)-a;
          double length2=d.x()*d.x()+d.y()*d.y();
          double t=length2>0 ? std::clamp((q.x()*d.x()+q.y()*d.y())/length2,0.,1.) : 0.;
          auto error=q-t*d;
          double distance=std::hypot(error.x(),error.y());
          if (distance<nearest) { nearest=distance; found=road.text; }
        }
      }
    }
    if (found.isEmpty()) {
      if (!text_.isEmpty()) QToolTip::hideText();
    } else if (found != text_ || !QToolTip::isVisible() || (global-last_position_).manhattanLength()>4) {
      QToolTip::showText(global+QPoint(14,16),found,panel,QRect(),10000);
      last_position_=global;
    }
    text_=found;
  }
private:
  struct Road { QString text; std::vector<Ogre::Vector3> line; };
  std::mutex mutex_;
  std::vector<Road> roads_;
  QString text_;
  QString totals_text_;
  QPointer<QLabel> totals_;
  QPoint last_position_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscription_;
};
}
PLUGINLIB_EXPORT_CLASS(dynamic_routing_rviz::RoadHover, rviz_common::Display)
#include "hover_display.moc"
