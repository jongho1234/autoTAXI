#include "passenger_control.hpp"
#include <rviz_common/tool_manager.hpp>
#include <rviz_common/tool.hpp>
#include <QFile>
#include <QButtonGroup>
#include <QCheckBox>
#include <QGroupBox>
#include <QApplication>
#include <QColor>
#include <QDockWidget>
#include <QDebug>
#include <QDateTime>
#include <QFormLayout>
#include <QGraphicsScene>
#include <QGraphicsEllipseItem>
#include <QGraphicsPathItem>
#include <QGraphicsSimpleTextItem>
#include <QGraphicsView>
#include <QHBoxLayout>
#include <QFrame>
#include <QHash>
#include <QLabel>
#include <QFileInfo>
#include <QFont>
#include <QJsonArray>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPushButton>
#include <QProcess>
#include <QPointer>
#include <QPainterPath>
#include <QPainterPathStroker>
#include <QPainter>
#include <QPen>
#include <QResizeEvent>
#include <QScrollArea>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLocale>
#include <QSaveFile>
#include <QSizePolicy>
#include <QSet>
#include <QTimer>
#include <QToolTip>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>
#include <QWheelEvent>
#include <QStringList>
#include <QMutex>
#include <QMutexLocker>
#include <QMetaObject>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
#include <mutex>

#include <rviz_common/panel.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>
#include <OgreCamera.h>
#include <OgreViewport.h>
#include <rviz_common/ros_integration/ros_node_abstraction.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <autoware_planning_msgs/msg/lanelet_route.hpp>
#include <autoware_planning_msgs/msg/route_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rviz_interactive_control
{
void update_taxi_horse_speed(double speed_mps);
void update_taxi_fare_odometry(double x, double y, double speed_mps, int64_t stamp_ns);
void update_taxi_status_from_passenger(const QJsonObject & status);

namespace
{
QPointer<QLabel> taxi_lamp_label;
QPointer<QDockWidget> taxi_status_dock;
QPointer<QWidget> taxi_fare_panel;
QString taxi_lamp_request_id;
}

bool lanelet_route_is_suffix(const std::vector<int64_t> & shorter,
  const std::vector<int64_t> & longer)
{
  if (shorter.empty() || shorter.size() > longer.size()) { return false; }
  return std::equal(shorter.rbegin(), shorter.rend(), longer.rbegin());
}

class HoverRoadItem : public QGraphicsPathItem
{
public:
  HoverRoadItem(const QPainterPath & path, const QString & tooltip)
  : QGraphicsPathItem(path), tooltip_(tooltip)
  {
    setAcceptHoverEvents(true);
    setToolTip(tooltip_);
  }

  QPainterPath shape() const override
  {
    QPainterPathStroker stroker;
    stroker.setWidth(5.0);
    stroker.setCapStyle(Qt::RoundCap);
    stroker.setJoinStyle(Qt::RoundJoin);
    return stroker.createStroke(path());
  }

private:
  QString tooltip_;
};

class DijkstraMapView : public QGraphicsView
{
public:
  explicit DijkstraMapView(QWidget * parent = nullptr)
  : QGraphicsView(parent), scene_(new QGraphicsScene(this))
  {
    setScene(scene_);
    setMinimumHeight(330);
    setMaximumHeight(360);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    setFrameShape(QFrame::StyledPanel);
    setBackgroundBrush(QColor("#171b1e"));
    setRenderHint(QPainter::Antialiasing, true);
    setDragMode(QGraphicsView::ScrollHandDrag);
    setMouseTracking(true);
    viewport()->setMouseTracking(true);
    setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    setResizeAnchor(QGraphicsView::AnchorViewCenter);
  }

  void show_map(const QJsonObject & network, const QJsonObject & status,
    const QJsonObject & costs, bool route_available, bool route_confirmed,
    bool route_last_known, bool traffic_count_fresh, const QString & unavailable_reason)
  {
    QJsonObject display_status = status;
    display_status.remove("updated_at");
    if (rendered_ && network == last_network_ && display_status == last_status_ && costs == last_costs_ &&
      route_available == last_route_available_ && route_confirmed == last_route_confirmed_ &&
      route_last_known == last_route_last_known_ && traffic_count_fresh == last_traffic_count_fresh_ &&
      unavailable_reason == last_message_) { return; }
    last_network_ = network;
    last_status_ = display_status;
    last_costs_ = costs;
    last_route_available_ = route_available;
    last_route_confirmed_ = route_confirmed;
    last_route_last_known_ = route_last_known;
    last_traffic_count_fresh_ = traffic_count_fresh;
    last_message_ = unavailable_reason;
    rendered_ = true;
    scene_->clear();
    vehicle_item_ = nullptr;
    road_highlight_ = nullptr;
    if (network.value("nodes").toObject().isEmpty() ||
      network.value("edges").toObject().isEmpty())
    {
      scene_->setSceneRect(0, 0, 360, 180);
      add_scene_message("DATA UNAVAILABLE", QColor("#b8bec4"), 18);
      fit_map();
      return;
    }

    const QJsonObject nodes = network.value("nodes").toObject();
    const QJsonObject edges = network.value("edges").toObject();
    QSet<int> blocked_roads;
    for (const auto & road : status.value("blocked_roads").toArray()) {
      if (road.isDouble()) { blocked_roads.insert(road.toInt()); }
    }
    QSet<int> optimal_edges;
    QSet<int> alternative_edges;
    if (route_available &&
      status.value("route_status").toString() == "AVAILABLE") {
      for (const auto & contribution : status.value("display_cost_contributions").toArray()) {
        const auto edge = contribution.toObject().value("edge");
        if (edge.isDouble()) { optimal_edges.insert(edge.toInt()); }
      }
      for (const auto & contribution : status.value("display_alternative_contributions").toArray()) {
        const auto edge = contribution.toObject().value("edge");
        if (edge.isDouble()) { alternative_edges.insert(edge.toInt()); }
      }
      alternative_edges.subtract(optimal_edges);
    }

    QRectF bounds;
    bool have_bounds = false;
    for (auto it = edges.begin(); it != edges.end(); ++it) {
      const QJsonArray points = it.value().toObject().value("line").toArray();
      if (points.size() < 2) { continue; }
      QPainterPath path;
      bool have_point = false;
      for (const auto & point_value : points) {
        const QJsonArray point = point_value.toArray();
        if (point.size() < 2) { continue; }
        const QPointF scene_point(point[0].toDouble(), -point[1].toDouble());
        if (!have_point) { path.moveTo(scene_point); have_point = true; }
        else { path.lineTo(scene_point); }
      }
      if (!have_point) { continue; }
      const int edge_id = it.key().toInt();
      const QJsonObject edge = it.value().toObject();
      const QString tooltip = road_tooltip(edge_id, edge, costs, status, traffic_count_fresh);
      auto * road_item = new HoverRoadItem(path, tooltip);
      const bool blocked = blocked_roads.contains(edge_id);
      QPen road_pen(blocked ? QColor("#ff4545") : QColor("#747b80"));
      road_pen.setWidthF(blocked ? 3.2 : 1.2);
      road_pen.setCosmetic(true);
      road_item->setPen(road_pen);
      road_item->setData(0, edge_id);
      road_item->setZValue(blocked ? 1.0 : 0.0);
      scene_->addItem(road_item);
      bounds = have_bounds ? bounds.united(path.boundingRect()) : path.boundingRect();
      have_bounds = true;
    }
    for (auto it = nodes.begin(); it != nodes.end(); ++it) {
      const QJsonArray xy = it.value().toArray();
      if (xy.size() < 2) { continue; }
      const QPointF point(xy[0].toDouble(), -xy[1].toDouble());
      QPen pen(QColor("#aab0b5")); pen.setCosmetic(true);
      scene_->addEllipse(point.x() - 2.2, point.y() - 2.2, 4.4, 4.4, pen,
        QBrush(QColor("#aab0b5")));
    }

    if (status.value("_show_previous_active_route").toBool()) {
      draw_route_lines(status.value("display_active_route_polylines").toArray(), {},
        QColor("#6ccfff"), 3.0, Qt::DashLine, bounds, have_bounds);
    }
    if (route_available &&
      status.value("route_status").toString() == "AVAILABLE") {
      const bool candidate_fresh = status.value("_candidate_data_fresh").toBool(true);
      const QColor primary = !candidate_fresh ? QColor("#a4adb5") :
        route_confirmed ? QColor("#27d94d") : QColor("#ffc278");
      const Qt::PenStyle primary_style = candidate_fresh && route_confirmed ?
        Qt::SolidLine : Qt::DashLine;
      draw_route_lines(status.value("display_route_polylines").toArray(), {}, primary,
        3.8, primary_style, bounds, have_bounds);
      if (status.value("alternative_status").toString() != "NO ALTERNATIVE ROUTE") {
        draw_route_lines(status.value("display_alternative_polylines").toArray(), optimal_edges,
          candidate_fresh ? QColor("#ffd54a") : QColor("#9299a0"),
          2.0, Qt::DashLine, bounds, have_bounds);
      }
      const QString goal_label = route_last_known ? "LAST GOAL" : "GOAL";
      draw_endpoint(network, status, "display_goal_xy", "goal_lanelet", false,
        goal_label, candidate_fresh ? QColor("#cf72ff") : QColor("#a4adb5"),
        bounds, have_bounds);
    }


    if (!have_bounds || bounds.width() < 1e-3 || bounds.height() < 1e-3) {
      bounds = QRectF(-100, -100, 200, 200);
    }
    scene_->setSceneRect(bounds.adjusted(-20, -20, 20, 20));
    if (vehicle_position_valid_) { draw_vehicle_marker(); }
    draw_road_highlight();
    if (auto_fit_) { fit_map(); }
  }

  void set_selected_road(int road)
  {
    if (selected_road_ == road) { return; }
    selected_road_ = road;
    draw_road_highlight();
  }

  void set_vehicle_position(double x, double y)
  {
    vehicle_x_ = x;
    vehicle_y_ = -y;
    vehicle_position_valid_ = std::isfinite(x) && std::isfinite(y);
    if (rendered_ && vehicle_position_valid_) { draw_vehicle_marker(); }
  }

  void fit_map()
  {
    if (scene_ && !scene_->items().isEmpty()) {
      fitInView(scene_->sceneRect(), Qt::KeepAspectRatio);
      auto_fit_ = true;
    }
  }

  void zoom(double factor)
  {
    scale(factor, factor);
    auto_fit_ = false;
  }

  void set_large_map(bool large)
  {
    setMinimumHeight(large ? 500 : 330);
    setMaximumHeight(large ? 520 : 360);
    if (auto_fit_) { fit_map(); }
  }

  std::function<void(int)> road_selected;

protected:
  void mouseDoubleClickEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::LeftButton && road_selected) {
      for (QGraphicsItem * item : items(event->pos())) {
        if (dynamic_cast<HoverRoadItem *>(item)) {
          road_selected(item->data(0).toInt());
          event->accept();
          return;
        }
      }
    }
    QGraphicsView::mouseDoubleClickEvent(event);
  }

  void mouseMoveEvent(QMouseEvent * event) override
  {
    QGraphicsView::mouseMoveEvent(event);
    const QPointF scene_point = mapToScene(event->pos());
    for (QGraphicsItem * item : scene_->items(scene_point)) {
      if (auto * road = dynamic_cast<HoverRoadItem *>(item)) {
        QToolTip::showText(event->globalPos(), road->toolTip(), this);
        return;
      }
    }
    QToolTip::hideText();
  }

  void wheelEvent(QWheelEvent * event) override
  {
    zoom(event->angleDelta().y() >= 0 ? 1.18 : 1.0 / 1.18);
    event->accept();
  }

  void resizeEvent(QResizeEvent * event) override
  {
    QGraphicsView::resizeEvent(event);
    if (auto_fit_) { fit_map(); }
  }

private:
  void draw_road_highlight()
  {
    delete road_highlight_;
    road_highlight_ = nullptr;
    if (selected_road_ <= 0) { return; }
    for (auto * item : scene_->items()) {
      const auto * road = dynamic_cast<HoverRoadItem *>(item);
      if (!road || road->data(0).toInt() != selected_road_) { continue; }
      QPen pen(QColor("#6ccfff"));
      pen.setWidthF(8.0);
      pen.setCapStyle(Qt::RoundCap);
      pen.setCosmetic(true);
      road_highlight_ = scene_->addPath(road->path(), pen);
      road_highlight_->setAcceptedMouseButtons(Qt::NoButton);
      road_highlight_->setZValue(-1.0);
      return;
    }
  }

  void draw_vehicle_marker()
  {
    if (vehicle_item_) { scene_->removeItem(vehicle_item_); delete vehicle_item_; }
    QPen pen(QColor("#ffffff")); pen.setCosmetic(true); pen.setWidth(2);
    vehicle_item_ = scene_->addEllipse(-2.8, -2.8, 5.6, 5.6,
      pen, QBrush(QColor("#00d7ff")));
    vehicle_item_->setPos(vehicle_x_, vehicle_y_);
    vehicle_item_->setAcceptedMouseButtons(Qt::NoButton);
    auto * label = new QGraphicsSimpleTextItem("HERE", vehicle_item_);
    label->setFont(QFont("Sans Serif", 10, QFont::Bold));
    label->setBrush(QColor("#00d7ff"));
    label->setFlag(QGraphicsItem::ItemIgnoresTransformations, true);
    label->setPos(5.0, -10.0);
    label->setAcceptedMouseButtons(Qt::NoButton);
    label->setAcceptHoverEvents(false);
    vehicle_item_->setZValue(1000.0);
    vehicle_item_->setToolTip("Current vehicle position");
  }

  QString road_tooltip(int edge_id, const QJsonObject & edge, const QJsonObject & costs,
    const QJsonObject & status, bool traffic_count_fresh) const
  {
    QStringList lines;
    // Match road_hover_info(), Marker IDs and display_cost_contributions.
    // edge.road_id is a CARLA source ID, not the displayed graph Road ID.
    lines << QString("Road ID : %1").arg(edge_id);
    const auto directions = costs.value(QString::number(edge_id)).toObject().value("directions").toArray();
    auto mean = [&directions](const QString & key) -> QString {
        double sum = 0.0; int count = 0;
        for (const auto & value : directions) {
          const auto field = value.toObject().value(key);
          if (field.isDouble()) { sum += field.toDouble(); ++count; }
        }
        return count ? QString::number(sum / count, 'f', 2) : QString("N/A");
      };
    const QString distance = mean("base");
    const QString transition = mean("transition");
    QString physical_distance = "N/A";
    if (distance != "N/A" && transition != "N/A") {
      physical_distance = QString::number(distance.toDouble() + transition.toDouble(), 'f', 2) + " m";
    }
    lines << QString("Distance : %1").arg(physical_distance);
    QString vehicle_count = "N/A";
    if (traffic_count_fresh && status.value("vehicle_count_source").toString() == "CARLA_GROUND_TRUTH") {
      const auto counts = status.value("vehicle_counts_by_lanelet").toObject();
      int total = 0;
      bool valid_counts = true;
      const auto lanelets = edge.value("lanelets").toArray();
      if (lanelets.isEmpty()) { valid_counts = false; }
      QSet<int> counted_lanelets;
      for (const auto & lane : lanelets) {
        const int lane_id = lane.toInt();
        if (counted_lanelets.contains(lane_id)) { continue; }
        counted_lanelets.insert(lane_id);
        const QJsonValue count = counts.value(QString::number(lane_id));
        if (!count.isUndefined() && !count.isDouble()) { valid_counts = false; break; }
        if (count.isDouble()) { total += count.toInt(); }
      }
      const qint64 sample_age = QDateTime::currentDateTime().toSecsSinceEpoch() -
        static_cast<qint64>(status.value("vehicle_count_sample_at").toDouble());
      if (valid_counts && sample_age >= 0 && sample_age <= 5) {
        vehicle_count = QString::number(total);
      }
    }
    lines << QString("Vehicle Count : %1").arg(vehicle_count);
    return lines.join('\n');
  }

  void add_scene_message(const QString & text, const QColor & color, int point_size, bool top = false)
  {
    auto * item = scene_->addSimpleText(text, QFont("Sans Serif", point_size, QFont::DemiBold));
    item->setBrush(color);
    item->setFlag(QGraphicsItem::ItemIgnoresTransformations, true);
    const QRectF rect = scene_->sceneRect();
    item->setPos(top ? rect.left()+2 : rect.center().x()-60, top ? rect.top()+2 : rect.center().y());
  }

  void draw_route_lines(const QJsonArray & lines, const QSet<int> & excluded,
    const QColor & color, qreal width, Qt::PenStyle style, QRectF & bounds, bool & have_bounds)
  {
    for (const auto & value : lines) {
      const auto item = value.toObject();
      if (excluded.contains(item.value("edge").toInt())) { continue; }
      const QJsonArray points = item.value("line").toArray();
      if (points.size() < 2) { continue; }
      QPainterPath path;
      bool have_point = false;
      for (const auto & point_value : points) {
        const QJsonArray point = point_value.toArray();
        if (point.size() < 2) { continue; }
        const QPointF scene_point(point[0].toDouble(), -point[1].toDouble());
        if (!have_point) { path.moveTo(scene_point); have_point = true; }
        else { path.lineTo(scene_point); }
      }
      if (!have_point) { continue; }
      QPen pen(color); pen.setWidthF(width); pen.setStyle(style); pen.setCosmetic(true);
      auto * overlay = scene_->addPath(path, pen);
      overlay->setAcceptedMouseButtons(Qt::NoButton);
      overlay->setAcceptHoverEvents(false);
      bounds = have_bounds ? bounds.united(path.boundingRect()) : path.boundingRect();
      have_bounds = true;
    }
  }

  void draw_endpoint(const QJsonObject & network, const QJsonObject & status,
    const QString & key, const QString & lane_key, bool start, const QString & label,
    const QColor & color, QRectF & bounds, bool & have_bounds)
  {
    QPointF point;
    bool have_point = false;
    const QJsonArray xy = status.value(key).toArray();
    if (xy.size() >= 2) {
      point = QPointF(xy[0].toDouble(), -xy[1].toDouble());
      have_point = true;
    } else {
      // Older status writers omit exact endpoint poses. Derive the road-node
      // endpoint from the same Lanelet2 road graph; never use a stale status.
      const int lane = status.value(lane_key).toInt(-1);
      const auto edges = network.value("edges").toObject();
      const auto graph_nodes = network.value("nodes").toObject();
      for (auto edge_it = edges.begin(); edge_it != edges.end() && !have_point; ++edge_it) {
        const QJsonObject edge = edge_it.value().toObject();
        bool contains_lane = false;
        for (const auto & item : edge.value("lanelets").toArray()) {
          if (item.toInt() == lane) { contains_lane = true; break; }
        }
        if (!contains_lane) { continue; }
        for (const auto & item : edge.value("directions").toArray()) {
          const QJsonObject direction = item.toObject();
          const QJsonArray lanes = direction.value(start ? "entries" : "exits").toArray();
          bool matches = false;
          for (const auto & lane_value : lanes) { matches = matches || lane_value.toInt() == lane; }
          if (!matches) { continue; }
          const QString node_id = QString::number(direction.value(start ? "from" : "to").toInt());
          const QJsonArray node = graph_nodes.value(node_id).toArray();
          if (node.size() >= 2) {
            point = QPointF(node[0].toDouble(), -node[1].toDouble());
            have_point = true;
            break;
          }
        }
      }
    }
    if (!have_point) { return; }
    QPen pen(color); pen.setWidthF(2.0); pen.setCosmetic(true);
    auto * marker = scene_->addEllipse(point.x() - 5, point.y() - 5, 10, 10, pen, QBrush(color));
    marker->setAcceptedMouseButtons(Qt::NoButton);
    marker->setAcceptHoverEvents(false);
    auto * text = scene_->addSimpleText(label, QFont("Sans Serif", 10, QFont::Bold));
    text->setBrush(color);
    text->setFlag(QGraphicsItem::ItemIgnoresTransformations, true);
    text->setAcceptedMouseButtons(Qt::NoButton);
    text->setAcceptHoverEvents(false);
    text->setPos(point.x() + 7, point.y() - 7);
    const QRectF endpoint(point.x() - 8, point.y() - 8, 16, 16);
    bounds = have_bounds ? bounds.united(endpoint) : endpoint;
    have_bounds = true;
  }

  QGraphicsScene * scene_;
  QJsonObject last_network_;
  QJsonObject last_status_;
  QJsonObject last_costs_;
  QGraphicsEllipseItem * vehicle_item_{};
  QGraphicsPathItem * road_highlight_{};
  int selected_road_{0};
  double vehicle_x_{0.0};
  double vehicle_y_{0.0};
  bool vehicle_position_valid_{false};
  QString last_message_;
  bool rendered_{false};
  bool last_route_available_{false};
  bool last_route_confirmed_{false};
  bool last_route_last_known_{false};
  bool last_traffic_count_fresh_{false};
  bool auto_fit_{true};
};

class InteractiveControlPanel : public rviz_common::Panel
{
public:
  InteractiveControlPanel()
  : status_(new QLabel("Waiting for interactive session")),
    pedestrian_status_(new QLabel("Actors: use 2D Dummy Pedestrian or 2D Dummy Car")),
    drive_button_(new QPushButton("Drive to selected Goal")),
    remove_pedestrians_button_(new QPushButton("Remove test actors")),
    stop_button_(new QPushButton("STOP + End session")),
    timer_(new QTimer(this))
  {
    setMinimumWidth(0);
    setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);

    auto * layout = new QVBoxLayout;
    auto * note = new QLabel(
      "2D Pose Estimate applies Start automatically. Select Goal with 2D Goal Pose, then press Drive. While Ego is stopped, use 2D Dummy Pedestrian or 2D Dummy Car to add real CARLA actors.");
    note->setWordWrap(true);
    note->setMinimumWidth(0);
    note->setMaximumWidth(340);
    note->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Minimum);
    status_->setWordWrap(true);
    status_->setMinimumWidth(0);
    status_->setMaximumWidth(340);
    status_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Minimum);
    pedestrian_status_->setWordWrap(true);
    pedestrian_status_->setMinimumWidth(0);
    pedestrian_status_->setMaximumWidth(340);
    pedestrian_status_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Minimum);
    layout->addWidget(note);
    layout->addWidget(drive_button_);
    layout->addWidget(remove_pedestrians_button_);
    layout->addWidget(stop_button_);
    layout->addWidget(status_);
    layout->addWidget(pedestrian_status_);
    build_scenarios(layout);

    pull_over_section_ = new QWidget;
    auto * pull_over_layout = new QVBoxLayout(pull_over_section_);
    pull_over_layout->setContentsMargins(0, 0, 0, 0);
    auto * pull_over_header = new QToolButton;
    pull_over_header->setText("Pull Over Manager");
    pull_over_header->setCheckable(true);
    pull_over_header->setChecked(true);
    pull_over_header->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    pull_over_header->setArrowType(Qt::DownArrow);
    pull_over_header->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    pull_over_layout->addWidget(pull_over_header);
    auto * pull_over_body = new QWidget;
    auto * pull_over_body_layout = new QVBoxLayout(pull_over_body);
    pull_over_body_layout->setContentsMargins(6, 2, 4, 4);
    auto * pull_over_form = new QFormLayout;
    pull_over_form->setContentsMargins(0, 0, 0, 0);
    pull_over_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    weather_state_ = add_field(pull_over_form, "날씨");
    pull_state_ = add_field(pull_over_form, "현재 상태");
    shoulder_ = add_field(pull_over_form, "갓길");
    parking_summary_ = add_field(pull_over_form, "정차 결과");
    recovery_summary_ = add_field(pull_over_form, "자동 복귀");
    failure_summary_label_ = new QLabel("실패 원인:");
    pull_over_form->addRow(failure_summary_label_, failure_summary_ = new QLabel(""));
    failure_summary_->setWordWrap(true);
    failure_summary_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    failure_summary_label_->setVisible(false);
    failure_summary_->setVisible(false);
    same_goal_preview_label_ = new QLabel;
    same_goal_preview_label_->setWordWrap(true);
    same_goal_preview_label_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    same_goal_preview_label_->setStyleSheet("color: #8a4b00;");
    same_goal_preview_label_->setVisible(false);
    same_goal_preview_caption_ = new QLabel("대체 경로 검토");
    same_goal_preview_caption_->setVisible(false);
    pull_over_form->addRow(same_goal_preview_caption_, same_goal_preview_label_);
    pull_over_body_layout->addLayout(pull_over_form);

    auto * detail_header = new QToolButton;
    detail_header->setText("상세 정보");
    detail_header->setCheckable(true);
    detail_header->setChecked(false);
    detail_header->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    detail_header->setArrowType(Qt::RightArrow);
    detail_header->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    pull_over_body_layout->addWidget(detail_header);
    auto * detail_body = new QWidget;
    auto * detail_form = new QFormLayout(detail_body);
    detail_form->setContentsMargins(8, 0, 0, 0);
    detail_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    state_code_ = add_field(detail_form, "상태 코드");
    candidates_ = add_field(detail_form, "갓길 후보 수");
    route_path_ = add_field(detail_form, "Route / Path");
    drive_ = add_field(detail_form, "DRIVE 승인");
    parking_ = add_field(detail_form, "정차 상태 코드");
    body_check_ = add_field(detail_form, "차체 +0.15m 검사");
    stop_ = add_field(detail_form, "Coordinator");
    strategy_ = add_field(detail_form, "정지 전략");
    rightmost_ = add_field(detail_form, "우측 차로 정차");
    recovery_ = add_field(detail_form, "복귀 상태 코드");
    mission_id_ = add_field(detail_form, "Mission ID");
    epoch_ = add_field(detail_form, "Epoch");
    failure_ = add_field(detail_form, "실패 원인");
    detail_body->setVisible(false);
    pull_over_body_layout->addWidget(detail_body);
    connect(detail_header, &QToolButton::toggled, this,
      [detail_header, detail_body](bool checked) {
        detail_body->setVisible(checked);
        detail_header->setArrowType(checked ? Qt::DownArrow : Qt::RightArrow);
      });
    pull_over_body->setVisible(true);
    pull_over_layout->addWidget(pull_over_body);
    connect(pull_over_header, &QToolButton::toggled, this,
      [pull_over_header, pull_over_body](bool checked) {
        pull_over_body->setVisible(checked);
        pull_over_header->setArrowType(checked ? Qt::DownArrow : Qt::RightArrow);
      });

    dijkstra_section_ = new QWidget;
    auto * dijkstra_layout = new QVBoxLayout(dijkstra_section_);
    dijkstra_layout->setContentsMargins(0, 0, 0, 0);
    auto * dijkstra_header = new QToolButton;
    dijkstra_header->setText("Dijkstra Routing");
    dijkstra_header->setCheckable(true);
    dijkstra_header->setChecked(true);
    dijkstra_header->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    dijkstra_header->setArrowType(Qt::DownArrow);
    dijkstra_header->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    dijkstra_layout->addWidget(dijkstra_header);
    auto * dijkstra_body = new QWidget;
    auto * dijkstra_body_layout = new QVBoxLayout(dijkstra_body);
    dijkstra_body_layout->setContentsMargins(4, 2, 4, 4);
    dijkstra_map_ = new DijkstraMapView(dijkstra_body);
    dijkstra_map_->road_selected = [this](int road) {
        selected_road_ = road;
        road_feedback_.clear();
        dijkstra_map_->set_selected_road(road);
        refresh_dijkstra_status();
      };
    dijkstra_body_layout->addWidget(dijkstra_map_);
    auto * road_controls = new QHBoxLayout;
    road_selection_ = new QLabel(tr("지도에서 도로를 두 번 클릭하세요"));
    road_selection_->setWordWrap(true);
    road_controls->addWidget(road_selection_);
    close_road_ = new QPushButton(tr("통행 불가 지정"));
    open_road_ = new QPushButton(tr("통행 불가 해제"));
    road_controls->addWidget(close_road_);
    road_controls->addWidget(open_road_);
    dijkstra_body_layout->addLayout(road_controls);
    const auto update_road = [this](const QString & action) {
        if (selected_road_ <= 0 || road_command_) { return; }
      const int road = selected_road_;
      const bool blocking = action == "block-road";
      road_feedback_.clear();
        road_command_ = new QProcess(this);
        auto * process = road_command_;
      auto finish = [this, process, road, blocking](const QString & failure) {
            if (!failure.isEmpty()) {
              road_feedback_ = tr("도로 %1 통제 요청 실패 · %2").arg(road).arg(failure);
            } else if (blocking && selected_road_ == road) {
              selected_road_ = 0;
              dijkstra_map_->set_selected_road(0);
            }
            road_command_ = nullptr;
            process->deleteLater();
            refresh_dijkstra_status();
          };
        connect(process, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
          [this, process, finish](int status, QProcess::ExitStatus result) {
            if (status == 0 && result == QProcess::NormalExit) {
              finish({});
              return;
            }
            const QString detail = QString::fromLocal8Bit(process->readAllStandardError())
              .trimmed().section('\n', -1);
            if (!detail.isEmpty()) {
              finish(detail);
            } else {
              finish(result == QProcess::CrashExit ? process->errorString() :
                tr("종료 코드 %1").arg(status));
            }
          });
        connect(process, &QProcess::errorOccurred, this, [finish](QProcess::ProcessError error) {
            if (error == QProcess::FailedToStart) { finish(tr("도로 통제 명령을 시작할 수 없습니다")); }
          });
        process->start("python3", {"/project/src/dynamic_routing/control.py",
          "/interactive_logs/dynamic-routing/overrides.json", action, QString::number(road)});
      refresh_dijkstra_status();
      };
    connect(close_road_, &QPushButton::clicked, this, [update_road]() { update_road("block-road"); });
    connect(open_road_, &QPushButton::clicked, this, [update_road]() { update_road("unblock-road"); });
    auto * map_controls = new QHBoxLayout;
    auto * zoom_out = new QPushButton("−");
    auto * zoom_in = new QPushButton("+");
    auto * fit_map = new QPushButton("Fit map");
    auto * large_map = new QPushButton("Larger map");
    zoom_out->setMaximumWidth(36); zoom_in->setMaximumWidth(36);
    map_controls->addWidget(zoom_out); map_controls->addWidget(zoom_in);
    map_controls->addWidget(fit_map); map_controls->addWidget(large_map); map_controls->addStretch(1);
    dijkstra_body_layout->addLayout(map_controls);
    auto * dijkstra_values = new QWidget;
    auto * dijkstra_form = new QFormLayout(dijkstra_values);
    dijkstra_form->setContentsMargins(6, 2, 2, 4);
    dijkstra_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    dijkstra_optimal_cost_ = add_field(dijkstra_form, "다익스트라 후보 비용");
    dijkstra_alternative_cost_ = add_field(dijkstra_form, "차순위 후보 비용");
    dijkstra_active_cost_ = add_field(dijkstra_form, "적용 경로 남은 비용");
    dijkstra_body_layout->addWidget(dijkstra_values);
    dijkstra_result_ = new QLabel;
    dijkstra_result_->setWordWrap(true);
    dijkstra_body_layout->addWidget(dijkstra_result_);
    dijkstra_body->setVisible(true);
    dijkstra_layout->addWidget(dijkstra_body);
    connect(dijkstra_header, &QToolButton::toggled, this,
      [dijkstra_header, dijkstra_body](bool checked) {
        dijkstra_body->setVisible(checked);
        dijkstra_header->setArrowType(checked ? Qt::DownArrow : Qt::RightArrow);
      });
    connect(zoom_in, &QPushButton::clicked, dijkstra_map_, [this]() { dijkstra_map_->zoom(1.2); });
    connect(zoom_out, &QPushButton::clicked, dijkstra_map_, [this]() { dijkstra_map_->zoom(1.0 / 1.2); });
    connect(fit_map, &QPushButton::clicked, dijkstra_map_, [this]() { dijkstra_map_->fit_map(); });
    connect(large_map, &QPushButton::clicked, dijkstra_map_, [this, large_map]() {
      const bool large = large_map->text() == "Larger map";
      dijkstra_map_->set_large_map(large);
      large_map->setText(large ? "Normal map" : "Larger map");
    });
    passenger_section_ = new PassengerControl(this);
    layout->addWidget(passenger_section_);
    setLayout(layout);

    connect(drive_button_, &QPushButton::clicked, this, [this]() { request("drive"); });
    connect(remove_pedestrians_button_, &QPushButton::clicked, this,
      [this]() { request("remove_actors"); });
    connect(stop_button_, &QPushButton::clicked, this, [this]() { request("stop"); });
    connect(timer_, &QTimer::timeout, this, [this]() { refresh_status(); });
    timer_->start(1000);
    refresh_status();
    attach_timer_ = new QTimer(this);
    connect(attach_timer_, &QTimer::timeout, this,
      [this]() { attach_sections_to_autoware_panel(); });
    attach_timer_->start(500);
    QTimer::singleShot(0, this, [this]() { attach_sections_to_autoware_panel(); });
    // RViz restores its saved dock layout after panels are constructed. Hide
    // the unused recognition image dock after restore so it does not reopen
    // over the Autoware map on every session start.
    QTimer::singleShot(2500, this, [this]() { hide_recognition_image(); });
  }

  void onInitialize() override
  {
    auto context = getDisplayContext();
    auto abstraction = context ? context->getRosNodeAbstraction().lock() : nullptr;
    if (!abstraction) {
      qWarning() << "Dijkstra route lifecycle subscription unavailable: RViz ROS node missing";
      return;
    }
    auto node = abstraction->get_raw_node();
    passenger_section_->set_status_observer(update_taxi_status_from_passenger);
    passenger_section_->set_pixel_size([context](const geometry_msgs::msg::Point & point) {
      auto * views = context->getViewManager();
      auto * view = views ? views->getCurrent() : nullptr;
      auto * camera = view ? view->getCamera() : nullptr;
      auto * viewport = camera ? camera->getViewport() : nullptr;
      if (!viewport || viewport->getActualHeight() <= 0) { return 0.0; }
      // Works for both the orthographic top view and perspective views.
      const auto & projection = camera->getProjectionMatrix();
      const double vertical = std::abs(static_cast<double>(projection[1][1]));
      if (vertical <= 0.0) { return 0.0; }
      const bool orthographic = std::abs(projection[3][3]) > 0.5;
      const double depth = orthographic ? 1.0 : static_cast<double>(
        camera->getDerivedPosition().distance(Ogre::Vector3(point.x, point.y, point.z)));
      return 2.0 * depth / (vertical * viewport->getActualHeight());
    });
    passenger_section_->initialize(node, [this, context](bool pickup) {
      auto * manager = context->getToolManager();
      if (!manager || context->getFixedFrame() != "map") { return false; }
      const QString name = pickup ? "rviz_interactive_control/PassengerPickupTool" :
        "rviz_interactive_control/PassengerDropoffTool";
      try {
        rviz_common::Tool * tool = nullptr;
        for (int i=0;i<manager->numTools();++i) {
          if (manager->getTool(i)->getClassId() == name) { tool=manager->getTool(i); break; }
        }
        if (!tool) { tool=manager->addTool(name); }
        if (!tool) { return false; }
        passenger_tool_ = tool; manager->setCurrentTool(tool); return true;
      } catch (const std::exception & e) {
        qWarning() << "Passenger selection tool unavailable:" << e.what(); return false;
      }
    }, [this,context]() {
      auto * manager=context->getToolManager();
      if (manager && passenger_tool_ && manager->getCurrentTool()==passenger_tool_) {
        manager->setCurrentTool(manager->getDefaultTool());
      }
      passenger_tool_=nullptr;
    });
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    active_route_subscription_ = node->create_subscription<
      autoware_planning_msgs::msg::LaneletRoute>(
      "/planning/mission_planning/route", qos,
      [this](autoware_planning_msgs::msg::LaneletRoute::ConstSharedPtr message) {
        std::vector<int64_t> ids;
        ids.reserve(message->segments.size());
        for (const auto & segment : message->segments) {
          ids.push_back(static_cast<int64_t>(segment.preferred_primitive.id));
        }
        QString uuid;
        for (const auto byte : message->uuid.uuid) {
          uuid += QString::number(static_cast<unsigned int>(byte), 16).rightJustified(2, '0');
        }
        QMutexLocker lock(&route_mutex_);
        active_route_received_ = true;
        active_route_lanelets_ = std::move(ids);
        active_route_uuid_ = uuid;
        active_route_goal_x_ = message->goal_pose.position.x;
        active_route_goal_y_ = message->goal_pose.position.y;
        active_route_goal_received_ = true;
      });
    route_state_subscription_ = node->create_subscription<
      autoware_planning_msgs::msg::RouteState>(
      "/planning/mission_planning/state", qos,
      [this](autoware_planning_msgs::msg::RouteState::ConstSharedPtr message) {
        QMutexLocker lock(&route_mutex_);
        active_route_state_received_ = true;
        active_route_state_ = message->state;
      });
    vehicle_odometry_subscription_ = node->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        const auto now = std::chrono::steady_clock::now();
        double x = message->pose.pose.position.x;
        double y = message->pose.pose.position.y;
        const int64_t stamp_ns = static_cast<int64_t>(message->header.stamp.sec) * 1000000000LL +
          static_cast<int64_t>(message->header.stamp.nanosec);
        const auto & velocity = message->twist.twist.linear;
        const double speed = std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y +
          velocity.z * velocity.z);
        {
          QMutexLocker lock(&route_mutex_);
          if (last_vehicle_update_ != std::chrono::steady_clock::time_point{} &&
            now - last_vehicle_update_ < std::chrono::milliseconds(250)) { return; }
          last_vehicle_update_ = now;
        }
        QMetaObject::invokeMethod(this, [this, x, y, speed, stamp_ns]() {
          if (dijkstra_map_) { dijkstra_map_->set_vehicle_position(x, y); }
          update_taxi_horse_speed(speed);
          update_taxi_fare_odometry(x, y, speed, stamp_ns);
        }, Qt::QueuedConnection);
      });
    qInfo() << "Dijkstra lifecycle linked to Autoware LaneletRoute and RouteState";
  }

private:
  void build_scenarios(QVBoxLayout * layout)
  {
    scenario_section_ = new QGroupBox(tr("Town03 시나리오"));
    auto * box = new QVBoxLayout(scenario_section_);
    scenario_selectors_ = new QButtonGroup(scenario_section_);
    scenario_selectors_->setExclusive(false);  // several scenarios may run together
    const QStringList names = {tr("1. 회전교차"), tr("2. 차량 소환"),
      tr("3. 장애물 회피"), tr("4. 56번 도로 차량소환"), tr("5. 9번도로 차량소환")};
    for (int i = 0; i < names.size(); ++i) {
      auto * button = new QToolButton;
      button->setProperty("scenarioName", names[i]);
      button->setCheckable(true);
      button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
      scenario_selectors_->addButton(button, i + 1);
      box->addWidget(button);
      connect(button, &QToolButton::toggled, this, [this]() { refresh_scenario(); });
    }
    blocked_variant_ = new QCheckBox(tr("옆 차로 차량 포함"));
    box->addWidget(blocked_variant_);
    connect(blocked_variant_, &QCheckBox::toggled, this, [this]() { refresh_scenario(); });

    auto * actions = new QHBoxLayout;
    apply_scenario_ = new QPushButton(tr("세팅 적용"));
    reset_scenario_ = new QPushButton(tr("초기화"));
    actions->addWidget(apply_scenario_);
    actions->addWidget(reset_scenario_);
    box->addLayout(actions);
    connect(apply_scenario_, &QPushButton::clicked, this,
      [this]() { scenario_command("apply"); });
    connect(reset_scenario_, &QPushButton::clicked, this,
      [this]() {
        scenario_command("reset");
        for (auto * button : scenario_selectors_->buttons()) { button->setChecked(false); }
      });

    scenario_status_ = new QLabel;
    scenario_status_->setWordWrap(true);
    scenario_status_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    box->addWidget(scenario_status_);
    layout->addWidget(scenario_section_);
    refresh_scenario();
  }

  void scenario_command(const QString & action)
  {
    const QString path = "/interactive_logs/scenario.request.json";
    if (QFile::exists(path)) {
      scenario_status_->setText(tr("이전 시나리오 요청 처리 중"));
      return;
    }
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly)) {
      scenario_status_->setText(tr("시나리오 요청 파일을 열 수 없습니다"));
      return;
    }
    const QJsonObject command{
      {"action", action}, {"scenarios", selected_scenarios()},
      {"variant", blocked_variant_->isChecked() ? "blocked" : "open"}};
    file.write(QJsonDocument(command).toJson(QJsonDocument::Compact));
    scenario_status_->setText(file.commit() ? tr("요청 전송 중") : tr("요청 저장 실패"));
  }

  QJsonArray selected_scenarios() const
  {
    QJsonArray selected;
    for (int id = 1; id <= scenario_selectors_->buttons().size(); ++id) {
      if (scenario_selectors_->button(id)->isChecked()) { selected.append(id); }
    }
    return selected;
  }

  void refresh_scenario()
  {
    const auto selected = selected_scenarios();
    const auto state = read_object("/interactive_logs/scenario-status.json");
    const auto verification = read_object("/project/config/demos/town03_scenario_verification.json");
    for (auto * button : scenario_selectors_->buttons()) {
      const auto id = scenario_selectors_->id(button);
      const auto runs = verification.value(QString::number(id)).toObject();
      const auto badge = [this, &runs](const QString & variant) {
          return runs.value(variant).toString().isEmpty() ? tr("미검증") : tr("이전 주행 검증 완료");
        };
      const auto status = id == 3 ?
        tr("빈 차로 %1 / 차단 %2").arg(badge("open"), badge("blocked")) : badge("open");
      // A circle marks every selected scenario; its drive evidence is a tooltip.
      const auto text = button->property("scenarioName").toString() +
        (button->isChecked() ? QString(" ●") : QString());
      if (button->text() != text) { button->setText(text); }
      if (button->toolTip() != status) { button->setToolTip(status); }
    }
    const auto phase = state.value("phase").toString("OFFLINE");
    const auto reason = state.value("reason").toString();
    const bool online = QDateTime::currentMSecsSinceEpoch() / 1000.0 -
      state.value("updated_at").toDouble() < 5.0;
    const bool applying = phase == "APPLYING_START";
    blocked_variant_->setVisible(selected.contains(3));
    for (auto * button : scenario_selectors_->buttons()) {
      button->setEnabled(online && !applying);
    }
    apply_scenario_->setEnabled(online && !selected.isEmpty() && state.value("can_apply").toBool());
    reset_scenario_->setEnabled(online && state.value("can_reset").toBool());
    static const QHash<QString, QString> labels{
      {"IDLE", tr("세팅 대기")}, {"WAITING_FOR_SETUP", tr("기존 V4 명령 완료 대기")},
      {"APPLYING_START", tr("출발 위치 적용 중")},
      {"READY", tr("배치 완료 · Goal과 주행은 수동 조작")},
      {"WEATHER_ARMED", tr("기상 이벤트 대기 · 기존 승객 패널에서 호출·픽업·승차 진행")},
      {"WEATHER_ACTIVE", tr("기상 대응 확인 중")}, {"RUNNING", tr("실행 중")}, {"STOPPING", tr("정지 확인 중")},
      {"STOPPED", tr("정지 완료")}, {"RESETTING", tr("초기화 중")},
      {"PASS", tr("완료 · 필수 단계 검증")}, {"INCOMPLETE", tr("일부 단계 미검증")},
      {"FAILED", tr("실패")}, {"RECOVERY_REQUIRED", tr("초기화 필요")},
      {"drive_started", tr("실제 출발")}, {"roundabout_entered", tr("회전교차로 진입")},
      {"following_gap_observed", tr("앞차 간격 확인")}, {"roundabout_exited", tr("출구 통과")},
      {"post_exit_lane_change", tr("출구 이후 차선 변경")},
      {"pickup_shoulder_stop", tr("픽업 갓길 정차")}, {"passenger_boarded", tr("승차")},
      {"passenger_destination_departure", tr("승차 후 목적지 출발 확인")},
      {"weather_passenger_handoff_unavailable", tr("승객·기상 운행 인계 미지원")},
      {"rain_started", tr("악천후 시작")}, {"weather_shoulder_stop", tr("기상 대응 갓길 정차")},
      {"weather_resumed", tr("운행 재개")}, {"passenger_dropoff", tr("하차")},
      {"red_stop", tr("적색 신호 정지")}, {"green", tr("녹색 전환")},
      {"waited_for_walker_on_green", tr("녹색 중 보행자 대기")},
      {"walker_cleared", tr("보행자 횡단 완료")}, {"waited_behind_blocker", tr("옆 차량 대기")},
      {"blocker_cleared", tr("옆 차량 통과")}, {"adjacent_lane_entered", tr("옆 차로 진입")},
      {"tesla_passed", tr("Tesla 통과")}, {"original_lane_restored", tr("원차로 복귀")},
      {"road_blocked", tr("통행 불가 지정")}, {"reroute_applied", tr("새 경로 적용 확인")},
      {"goal_arrived_and_hold", tr("도착·HOLD")}
    };
    QString description = online ? labels.value(phase, phase) : tr("시나리오 실행기 연결 대기");
    if (state.value("requested_speed_kmh").isDouble()) {
      description += tr(" · 시험 상한 %1 km/h").arg(state.value("requested_speed_kmh").toDouble());
    }
    if (state.value("peak_speed_mps").toDouble() > 0) {
      description += tr(" · 실측 최고 %1 km/h").arg(
        state.value("peak_speed_mps").toDouble() * 3.6, 0, 'f', 1);
    }
    const auto evidence = state.value("evidence").toArray();
    QStringList stages;
    for (const auto & item : evidence) {
      const auto stage = item.toString();
      stages << labels.value(stage, stage);
    }
    if (!stages.isEmpty()) { description += "\n" + stages.join(" → "); }
    QStringList applied;
    for (const auto & item : state.value("scenarios").toArray()) { applied << item.toString(); }
    if (!applied.isEmpty()) { description += tr("\n적용된 시나리오: %1번").arg(applied.join(", ")); }
    if (state.value("waiting").toInt() > 0) {
      description += tr("\n자리가 비면 놓을 차: %1대").arg(state.value("waiting").toInt());
    }
    if (state.value("displaced").toInt() > 0) {
      description += tr("\n정지 차와 겹쳐 뺀 달리는 차: %1대").arg(state.value("displaced").toInt());
    }
    if (!reason.isEmpty()) { description += "\n" + reason; }
    scenario_status_->setText(description);
  }

  void attach_sections_to_autoware_panel()
  {
    for (QWidget * widget : QApplication::topLevelWidgets()) {
      auto * main_window = qobject_cast<QMainWindow *>(widget);
      if (!main_window) {
        continue;
      }
      for (QDockWidget * dock : main_window->findChildren<QDockWidget *>()) {
        const QString dock_name = dock->objectName() + " " + dock->windowTitle();
        QWidget * dock_widget = dock->widget();
        const QString panel_class = dock_widget ? dock_widget->metaObject()->className() : QString{};
        if (!dock_name.contains("AutowareStatePanel", Qt::CaseInsensitive) &&
          !panel_class.contains("AutowareStatePanel", Qt::CaseInsensitive))
        {
          continue;
        }
        auto * scroll = dock->findChild<QScrollArea *>();
        QWidget * content = scroll ? scroll->widget() : nullptr;
        auto * content_layout = content ? qobject_cast<QVBoxLayout *>(content->layout()) : nullptr;
        if (!content_layout) {
          qWarning() << "AutowareStatePanel found but its scroll content is not a QVBoxLayout"
                     << "dock=" << dock_name << "class=" << panel_class;
          return;
        }
        if (content_layout->indexOf(pull_over_section_) >= 0 &&
          content_layout->indexOf(dijkstra_section_) >= 0 &&
          content_layout->indexOf(passenger_section_) >= 0 &&
          content_layout->indexOf(scenario_section_) >= 0)
        {
          attach_timer_->stop();
          qInfo() << "Pull Over Manager and Dijkstra Routing attached inside existing"
                  << "AutowareStatePanel scroll area";
          return;
        }
        // AutowareStatePanel's final direct child is the Velocity Limit group.
        // Insert before it, leaving all native controls and their order intact.
        const int velocity_index = content_layout->count() - 1;
        if (velocity_index < 2 || content_layout->indexOf(pull_over_section_) >= 0 ||
          content_layout->indexOf(dijkstra_section_) >= 0)
        {
          qWarning() << "Unexpected AutowareStatePanel layout; refusing to inject UI"
                     << "child_count=" << content_layout->count();
          return;
        }
        content_layout->insertWidget(velocity_index, pull_over_section_);
        content_layout->insertWidget(velocity_index + 1, dijkstra_section_);
        content_layout->insertWidget(velocity_index + 2, passenger_section_);
        content_layout->insertWidget(velocity_index + 3, scenario_section_);
        content->adjustSize();
        attach_timer_->stop();
        qInfo() << "Pull Over Manager and Dijkstra Routing attached before Velocity Limit"
                << "inside existing AutowareStatePanel scroll area";
        return;
      }
    }
  }

  void hide_recognition_image()
  {
    int dock_count = 0;
    for (QWidget * widget : QApplication::topLevelWidgets()) {
      auto * main_window = qobject_cast<QMainWindow *>(widget);
      if (!main_window) {
        continue;
      }
      for (QDockWidget * dock : main_window->findChildren<QDockWidget *>()) {
        ++dock_count;
        if (dock->objectName() != "RecognitionResultOnImage" &&
          dock->windowTitle() != "RecognitionResultOnImage")
        {
          continue;
        }

        dock->hide();
        qInfo() << "RecognitionResultOnImage dock hidden";
        return;
      }
    }
    qWarning() << "RecognitionResultOnImage dock not found; QDockWidget count=" << dock_count;
  }

  void request(const QString & command)
  {
    if (QFile::exists("/interactive_logs/ui-command.request")) {
      status_->setText("A control request is already queued");
      return;
    }
    QSaveFile file("/interactive_logs/ui-command.request");
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
      status_->setText("Cannot submit command: /interactive_logs is unavailable");
      return;
    }
    file.write(command.toUtf8());
    file.write("\n");
    if (!file.commit()) {
      status_->setText("Could not submit command");
      return;
    }
    status_->setText("Queued: " + command);
    drive_button_->setEnabled(false);
    remove_pedestrians_button_->setEnabled(false);
    stop_button_->setEnabled(command != "stop");
  }

  void refresh_status()
  {
    refresh_pull_over_status();
    refresh_dijkstra_status();
    refresh_scenario();
    QFile pedestrian_file("/interactive_logs/scenario-actor-tool-status.json");
    if (pedestrian_file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      const auto record = QJsonDocument::fromJson(pedestrian_file.readAll()).object();
      const QString event = record.value("event").toString();
      if (event == "pedestrian_spawn") {
        pedestrian_status_->setText(
          "CARLA pedestrian spawned: ID " + QString::number(record.value("actor_id").toInt()) +
          ", speed " + QString::number(record.value("speed_mps").toDouble(), 'f', 1) + " m/s");
      } else if (event == "pedestrian_walk_stopped") {
        pedestrian_status_->setText(record.value("result").toString() == "PASS" ?
          "CARLA pedestrian stopped after walking limit" : "Pedestrian stop check failed");
      } else if (event == "pedestrian_remove") {
        pedestrian_status_->setText("CARLA pedestrian removed");
      } else if (event == "pedestrian_spawn_failed") {
        pedestrian_status_->setText("Pedestrian spawn failed: " + record.value("reason").toString());
      } else if (event == "vehicle_spawn") {
        pedestrian_status_->setText(
          "CARLA vehicle spawned: ID " + QString::number(record.value("actor_id").toInt()) +
          ", speed " + QString::number(record.value("speed_mps").toDouble(), 'f', 1) + " m/s");
      } else if (event == "vehicle_drive_stopped") {
        pedestrian_status_->setText(record.value("result").toString() == "PASS" ?
          "CARLA vehicle stopped after travel limit" : "Vehicle stop check failed");
      } else if (event == "vehicle_spawn_failed") {
        pedestrian_status_->setText("Vehicle spawn failed: " + record.value("reason").toString());
      } else if (event == "scenario_actor_remove") {
        pedestrian_status_->setText("Test pedestrians and vehicles removed");
      }
    }
    QFile file("/interactive_logs/ui-command.status");
    if (file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      const QString result = QString::fromUtf8(file.readAll()).trimmed();
      if (!result.isEmpty()) {
        QString display = result;
        const QFileInfo request_info("/interactive_logs/ui-command.request");
        if (request_info.exists() && result.startsWith("READY")) {
          if (request_info.lastModified().secsTo(QDateTime::currentDateTime()) > 3) {
            display = "COMMAND NOT RUNNING\nHost dispatcher is offline. Run:\n"
              "./scripts/run/interactive_demo.sh start";
          } else {
            display = "Command queued — waiting for dispatcher";
          }
        }
        if (result.startsWith("DONE apply") && result.contains("PASS")) {
          display = "APPLY PASS\nLocalization: INITIALIZED\nBridge: RESTARTED\n"
            "Autoware: PERSISTENT\nRViz: PERSISTENT";
        } else if (result.startsWith("DONE drive") && result.contains("PASS")) {
          display = "DRIVE PASS\nRoute: ARRIVED\nMode: STOP\n"
            "Autoware: PERSISTENT\nRViz: PERSISTENT";
        } else if (result.startsWith("DONE stop")) {
          display = "SESSION STOPPED";
        } else if (result.startsWith("DONE remove_actors") && result.contains("PASS")) {
          display = "TEST ACTORS REMOVED";
        } else if (result.startsWith("DONE apply")) {
          display = "APPLY FAILED — see session log for details";
        } else if (result.startsWith("DONE drive")) {
          display = "DRIVE FAILED — see session log for details";
        } else if (result.startsWith("DONE remove_actors")) {
          display = "REMOVE FAILED — see session log for details";
        }
        QFile error_file("/interactive_logs/last-selection-error.json");
        if (!result.startsWith("RUNNING ") && error_file.open(QIODevice::ReadOnly | QIODevice::Text) &&
          QFileInfo(error_file).lastModified() > QFileInfo(file).lastModified())
        {
          const auto error = QJsonDocument::fromJson(error_file.readAll()).object();
          if (error.value("type").toString() == "start") {
            display = "START REJECTED: " + error.value("reason").toString();
          }
        }
        QFile iteration_file("/interactive_logs/iteration-state.json");
        if (iteration_file.open(QIODevice::ReadOnly | QIODevice::Text)) {
          const auto json = QJsonDocument::fromJson(iteration_file.readAll()).object();
          if (json.contains("iteration") && result.startsWith("DONE apply") && result.contains("PASS")) {
            display += "\nIteration: " + QString::number(json.value("iteration").toInt());
          }
        }
        status_->setText(display);
        const bool busy = result.startsWith("RUNNING ") || result.startsWith("QUEUED ") ||
          QFile::exists("/interactive_logs/ui-command.request");
        drive_button_->setEnabled(!busy);
        remove_pedestrians_button_->setEnabled(!busy);
        stop_button_->setEnabled(!result.startsWith("RUNNING stop") &&
          !result.startsWith("DONE stop") && !QFile::exists("/interactive_logs/ui-command.request"));
      }
    }
  }

  static QLabel * add_field(QFormLayout * form, const QString & name)
  {
    auto * value = new QLabel("UNKNOWN");
    value->setWordWrap(true);
    value->setTextInteractionFlags(Qt::TextSelectableByMouse);
    form->addRow(name + ":", value);
    return value;
  }

  static QJsonObject read_object(const QString & path, bool * ok = nullptr)
  {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      if (ok) { *ok = false; }
      return {};
    }
    const auto document = QJsonDocument::fromJson(file.readAll());
    const bool valid = document.isObject();
    if (ok) { *ok = valid; }
    return valid ? document.object() : QJsonObject{};
  }

  static QString number(const QJsonValue & value, int precision = 1)
  {
    return value.isDouble() ? QString::number(value.toDouble(), 'f', precision) : "N/A";
  }

  static void color_state(QLabel * label, const QString & text, const QString & color)
  {
    label->setText(text);
    label->setStyleSheet("QLabel { color: " + color + "; font-weight: 600; }");
  }

  static QString korean_weather(const QString & weather)
  {
    if (weather == "NORMAL" || weather == "CLEAR" || weather == "SAFE") { return "맑음"; }
    if (weather == "RAIN" || weather == "HEAVY_RAIN") { return "폭우"; }
    if (weather == "OUTSIDE") { return "ODD 이탈"; }
    if (weather == "UNKNOWN" || weather.isEmpty()) { return "확인 불가"; }
    return weather;
  }

  static QString korean_pull_state(const QString & state)
  {
    static const QHash<QString, QString> labels = {
      {"IDLE", "대기"}, {"NORMAL_DRIVING", "정상 주행"},
      {"WEATHER_STOPPING", "우천 감지·안전 정지 중"},
      {"SHOULDER_SEARCHING", "갓길 탐색 중"}, {"SHOULDER_FOUND", "갓길 발견"},
      {"SHOULDER_PATH_VALIDATING", "경로 검증 중"},
      {"WAITING_DRIVE_APPROVAL", "DRIVE 승인 대기"},
      {"MOVING_TO_SHOULDER", "갓길 이동 중"},
      {"SHOULDER_PARKED", "갓길 주차 완료"},
      {"RIGHTMOST_LANE_STOP", "우측 차로 정차"},
      {"MINIMUM_RISK_STOP", "최소위험 정지"},
      {"WEATHER_HOLD", "날씨 회복 대기"},
      {"RECOVERY_VALIDATING", "복귀 경로 검증 중"},
      {"RECOVERY_BLOCKED", "자동 복귀 차단"},
      {"RECOVERY_NO_MOTION", "출발 승인 후 이동 없음"},
      {"WAITING_RECOVERY_DRIVE", "복귀 DRIVE 승인 대기"},
      {"AUTO_RESUMED", "자동 재출발"},
      {"ORIGINAL_DESTINATION_ARRIVED", "목적지 도착"},
      {"ERROR", "오류"}, {"STATUS_STALE", "상태 확인 불가"}};
    return labels.value(state, state.isEmpty() ? "확인 불가" : state);
  }

  static QString korean_recovery(const QString & recovery)
  {
    static const QHash<QString, QString> labels = {
      {"IDLE", "대기"}, {"WAITING_FOR_WEATHER", "대기"},
      {"ROUTE_REQUESTED", "복귀 경로 요청"}, {"ROUTE_READY", "복귀 경로 준비"},
      {"VALIDATING", "복귀 경로 검증 중"}, {"BLOCKED", "차단"},
      {"NO_MOTION", "출발 승인 후 이동 없음"}, {"MOTION_CHECK", "이동 확인 중"},
      {"MOVING", "재출발"}, {"ARRIVED", "목적지 도착"}};
    return labels.value(recovery, recovery.isEmpty() ? "확인 불가" : recovery);
  }

  void refresh_pull_over_status()
  {
    refresh_same_goal_route_preview();
    bool valid = false;
    QJsonObject value;
    bool coordinator_valid = false;
    const auto coordinator = read_object("/interactive_logs/mode-coordinator.json", &coordinator_valid);
    const int current_epoch = coordinator.value("epoch").toInt(-2);
    for (const QString & path : {QString("/interactive_logs/pull-over-status.json"),
        QString("/interactive_logs/gui-weather-status.json"),
        QString("/interactive_logs/passenger-pull-over-status.json"),
        QString("/interactive_logs/pull-over-monitor-status.json")}) {
      bool candidate_valid = false;
      const auto candidate = read_object(path, &candidate_valid);
      const double wall = candidate.value("wall").toDouble(0.0);
      const qint64 candidate_age = wall > 0.0 ?
        QDateTime::currentDateTime().toSecsSinceEpoch() - static_cast<qint64>(wall) : 999999;
      const int candidate_epoch = candidate.value("epoch").toInt(-1);
      const int observed_epoch = candidate.value("coordinator_epoch").toInt(-3);
      const bool monitor_scope = candidate.value("scope").toString() == "NORMAL_MONITOR";
      bool passenger_current = true;
      if (candidate.value("scope").toString() == "PASSENGER_PULL_OVER") {
        bool passenger_valid = false;
        const auto passenger = read_object("/interactive_logs/passenger-simple-status.json", &passenger_valid);
        const auto passenger_state = passenger.value("state").toString();
        passenger_current = passenger_valid && coordinator_valid &&
          candidate.value("passenger_request_id").toString() == passenger.value("request_id").toString() &&
          !candidate.value("passenger_request_id").toString().isEmpty() &&
          passenger_state != "CANCELLED" && passenger_state != "BLOCKED" &&
          coordinator.value("state").toString() == "HOLD" && coordinator.value("confirmed").toBool() &&
          coordinator.value("pending").toObject().isEmpty();
      }
      if (candidate_valid && passenger_current && candidate_age >= 0 && candidate_age <= 3 &&
        candidate_epoch >= 0 && candidate_epoch == current_epoch &&
        observed_epoch == current_epoch && coordinator.value("state").toString() != "UNKNOWN" &&
        (!monitor_scope || (candidate.value("mission_id").toString() == "NORMAL_MONITOR" &&
          candidate.value("coordinator_state") == coordinator.value("state") &&
          ((coordinator.value("state").toString() == "DRIVING" &&
            candidate.value("current_state").toString() == "NORMAL_DRIVING") ||
           candidate.value("current_state").toString() == "IDLE" ||
           candidate.value("current_state").toString() == "STATUS_STALE")))) {
        value = candidate; valid = true; break;
      }
    }
    if (!valid) {
      color_state(pull_state_, "상태 확인 불가", "#777777");
      weather_state_->setText("확인 불가"); shoulder_->setText("확인 불가");
      parking_summary_->setText("확인 불가");
      recovery_summary_->setText("확인 불가");
      state_code_->setText("STATUS_STALE"); candidates_->setText("확인 불가");
      route_path_->setText("확인 불가"); drive_->setText("확인 불가");
      parking_->setText("확인 불가"); body_check_->setText("확인 불가");
      stop_->setText("확인 불가"); strategy_->setText("확인 불가");
      rightmost_->setText("NOT INTEGRATED"); recovery_->setText("확인 불가");
      mission_id_->setText("확인 불가"); epoch_->setText("확인 불가");
      failure_->setText("상태 데이터를 읽을 수 없음");
      failure_summary_->setText("상태 데이터를 읽을 수 없음");
      failure_summary_label_->setVisible(true);
      failure_summary_->setVisible(true);
      return;
    }
    const double wall = value.value("wall").toDouble(0.0);
    const qint64 age = wall > 0.0 ? QDateTime::currentDateTime().toSecsSinceEpoch() -
      static_cast<qint64>(wall) : 999999;
    const QString mission = value.value("mission_id").toString("UNKNOWN");
    const int epoch = value.value("epoch").toInt(-1);
    const int coordinator_epoch=coordinator.value("epoch").toInt(-2);
    const int observed_coordinator_epoch=value.value("coordinator_epoch").toInt(-3);
    if (age > 3 || mission == "UNKNOWN" || epoch < 0 || !coordinator_valid ||
      coordinator_epoch != observed_coordinator_epoch) {
      const QString reason = coordinator_valid && coordinator_epoch != observed_coordinator_epoch ?
        "Mission epoch does not match Coordinator" : "Mission status heartbeat is stale or unscoped";
      color_state(pull_state_, "상태 확인 불가", "#777777");
      weather_state_->setText("확인 불가"); shoulder_->setText("확인 불가");
      parking_summary_->setText("확인 불가");
      recovery_summary_->setText("확인 불가"); state_code_->setText("STATUS_STALE");
      candidates_->setText("확인 불가"); route_path_->setText("확인 불가");
      drive_->setText("확인 불가"); parking_->setText("확인 불가");
      body_check_->setText("확인 불가"); stop_->setText("확인 불가");
      strategy_->setText("확인 불가"); rightmost_->setText("NOT INTEGRATED");
      recovery_->setText("확인 불가"); mission_id_->setText("확인 불가");
      epoch_->setText("확인 불가"); failure_->setText(reason);
      failure_summary_->setText(reason);
      failure_summary_label_->setVisible(true); failure_summary_->setVisible(true);
      return;
    }
    const QString state = value.value("current_state").toString(
      value.value("state").toString("UNKNOWN"));
    const QStringList green = {"NORMAL_DRIVING", "SHOULDER_PARKED", "RIGHTMOST_LANE_STOP",
      "AUTO_RESUMED", "ORIGINAL_DESTINATION_ARRIVED"};
    const QStringList blue = {"SHOULDER_PATH_VALIDATING", "MOVING_TO_SHOULDER",
      "RECOVERY_VALIDATING"};
    const QStringList orange = {"MINIMUM_RISK_STOP"};
    const QStringList red = {"ERROR", "RECOVERY_BLOCKED", "RECOVERY_NO_MOTION"};
    const QStringList yellow = {"SHOULDER_SEARCHING", "SHOULDER_FOUND",
      "WAITING_DRIVE_APPROVAL", "WEATHER_HOLD", "WAITING_RECOVERY_DRIVE"};
    const QString color = green.contains(state) ? "#188038" : blue.contains(state) ? "#1967d2" :
      orange.contains(state) ? "#d87500" : red.contains(state) ? "#c5221f" :
      yellow.contains(state) ? "#b06000" : "#777777";
    color_state(pull_state_, korean_pull_state(state), color);
    weather_state_->setText(korean_weather(value.value("weather").toString("UNKNOWN")));
    const int index = value.value("candidate_index").toInt(0);
    const int count = value.value("candidate_count").toInt(0);
    const QString shoulder = value.value("selected_shoulder").toString();
    QString shoulder_text = shoulder.isEmpty() || shoulder == "N/A" ?
      (value.value("candidate_computation_complete").toBool() ? "주변 후보 없음" : "확인 불가") : shoulder;
    shoulder_->setText(shoulder_text);
    candidates_->setText(value.value("candidate_count").isDouble() ?
      QString::number(count) + (count > 0 ? " (" + QString::number(index) + "/" +
      QString::number(count) + ")" : "") : "확인 불가");
    if (value.value("scope").toString() == "NORMAL_MONITOR") {
      const QString search = value.value("search_status").toString();
      const bool error = !value.value("failure_reason").toString().isEmpty();
      if (error || search == "ERROR") {
        color_state(pull_state_, "갓길 탐색 오류", "#c5221f");
        shoulder_->setText("탐색 실패");
      } else if (search == "INPUT_UNAVAILABLE") {
        color_state(pull_state_, "차량 위치 수신 대기", "#777777");
        shoulder_->setText("확인 불가");
      } else if (search == "RUNNING") {
        if (value.value("candidate_computation_complete").toBool() &&
          value.value("search_completed_at").isDouble()) {
          // Continuous motion can enqueue the next search in the same tick
          // that consumes a completed result. RUNNING describes the worker,
          // not the absence of an already observed geometry candidate.
          color_state(pull_state_, "갓길 후보 갱신 중", "#1967d2");
          shoulder_->setText(count > 0 ? shoulder_text : "후보 없음");
        } else {
          color_state(pull_state_, "갓길 탐색 중", "#1967d2");
          shoulder_->setText("탐색 중");
        }
      } else if (search.startsWith("COMPLETE_")) {
        color_state(pull_state_, "갓길 탐색 정상", "#188038");
        shoulder_->setText(count > 0 ? shoulder_text : "후보 없음");
      } else {
        color_state(pull_state_, "정지 / 탐색 대기", "#777777");
        shoulder_->setText("주행 시작 후 탐색");
      }
    }
    route_path_->setText(value.value("route_status").toString("UNKNOWN") + " / " +
      value.value("path_status").toString("UNKNOWN"));
    drive_->setText(value.value("drive_status").toString("UNKNOWN"));
    const QString parking_status = value.value("parking_status").toString();
    const bool confirmed_stop = value.value("coordinator_confirmed").toBool() &&
      value.value("coordinator_state").toString() == "HOLD" &&
      value.value("stop_status").toString() == "CONFIRMED";
    QString parking_label = value.value("scope").toString() == "NORMAL_MONITOR" ? "해당 없음" : "대기";
    if (value.value("scope").toString() == "NORMAL_MONITOR") {
      parking_label = "해당 없음";
    } else if (parking_status == "SHOULDER_PARKED" &&
      (value.value("body_check").toString() == "PASS" ||
      (value.value("scope").toString() == "PASSENGER_PULL_OVER" &&
      value.value("body_check").toString() == "N/A")) && confirmed_stop) {
      parking_label = "갓길 주차 완료";
    } else if ((state == "RIGHTMOST_LANE_STOP" ||
      value.value("stop_strategy").toString() == "RIGHTMOST_LANE_STOP") && confirmed_stop) {
      parking_label = "우측 차로 정차";
    } else if (value.value("stop_strategy").toString() == "IN_LANE_WEATHER_HOLD" && confirmed_stop) {
      parking_label = "차로 내 우천 대기";
    } else if ((state == "MINIMUM_RISK_STOP" ||
      value.value("stop_strategy").toString() == "MINIMUM_RISK_STOP") && confirmed_stop) {
      parking_label = "최소위험 정지";
    } else if (parking_status == "ORIGINAL_DESTINATION_ARRIVED" || state == "ORIGINAL_DESTINATION_ARRIVED") {
      parking_label = "목적지 도착";
    } else if (parking_status != "NOT COMPLETED" && parking_status != "FAILED" &&
      !parking_status.isEmpty()) {
      parking_label = "확인 불가";
    }
    parking_summary_->setText(parking_label);
    parking_->setText(value.value("scope").toString() == "NORMAL_MONITOR" ?
      "해당 없음" : (parking_status.isEmpty() ? "확인 불가" : parking_status));
    body_check_->setText(value.value("body_check").toString("UNKNOWN"));
    stop_->setText((value.value("coordinator_confirmed").toBool() ? "CONFIRMED / " : "NOT CONFIRMED / ") +
      value.value("stop_status").toString("UNKNOWN") + " / " +
      value.value("coordinator_state").toString("UNKNOWN"));
    strategy_->setText(value.value("stop_strategy").toString("UNKNOWN"));
    rightmost_->setText(value.value("rightmost_lane_status").toString("NOT INTEGRATED"));
    const QString recovery_status = value.value("recovery_status").toString("UNKNOWN");
    recovery_summary_->setText((value.value("scope").toString() == "NORMAL_MONITOR" ||
      value.value("scope").toString() == "PASSENGER_PULL_OVER") ?
      "해당 없음" : korean_recovery(recovery_status));
    recovery_->setText(recovery_status);
    state_code_->setText(state.isEmpty() ? "확인 불가" : state);
    mission_id_->setText(mission);
    epoch_->setText(QString::number(epoch));
    QString failure_reason = value.value("failure_reason").toString().trimmed();
    const QStringList error_states = {"ERROR", "RECOVERY_BLOCKED", "RECOVERY_NO_MOTION"};
    if (failure_reason == "N/A" || failure_reason == "None") { failure_reason.clear(); }
    failure_->setText(failure_reason.isEmpty() ? "없음" : failure_reason);
    const bool show_failure = !failure_reason.isEmpty() || error_states.contains(state);
    failure_summary_->setText(failure_reason.isEmpty() ? "원인 확인 불가" : failure_reason);
    failure_summary_label_->setVisible(show_failure);
    failure_summary_->setVisible(show_failure);
  }

  void refresh_same_goal_route_preview()
  {
    const QString preview_path = "/interactive_logs/same-goal-route-preview.json";
    bool preview_valid = false;
    const auto preview = read_object(preview_path, &preview_valid);
    bool goal_valid = false;
    const auto goal = read_object("/interactive_logs/selected-goal-pose.json", &goal_valid);
    const qint64 now = QDateTime::currentDateTime().toSecsSinceEpoch();
    const qint64 wall = static_cast<qint64>(preview.value("wall").toDouble(0.0));
    const int preview_generation = preview.value("goal_generation").toInt(-1);
    const int selected_generation = goal.value("goal_generation").toInt(-2);
    const QString status = preview.value("status").toString();
    const bool active_preview = status == "PREVIEW" || status == "ROUTE_REQUESTED" ||
      status == "ROUTE_ACCEPTED" || status == "ROUTE_REJECTED";
    if (!preview_valid || !goal_valid || !active_preview || wall <= 0 ||
      now - wall < 0 || now - wall > 30 || preview_generation < 0 ||
      preview_generation != selected_generation)
    {
      same_goal_preview_label_->clear();
      same_goal_preview_label_->setVisible(false);
      same_goal_preview_caption_->setVisible(false);
      return;
    }
    const double direct = preview.value("selected_route_distance_m").toDouble(-1.0);
    const double alternative = preview.value("alternative_route_distance_m").toDouble(-1.0);
    const double detour = preview.value("detour_distance_m").toDouble(
      alternative >= 0.0 && direct >= 0.0 ? alternative - direct : -1.0);
    if (!std::isfinite(direct) || !std::isfinite(alternative) || !std::isfinite(detour) ||
      direct <= 0.0 || alternative <= 0.0) {
      same_goal_preview_label_->clear();
      same_goal_preview_label_->setVisible(false);
      same_goal_preview_caption_->setVisible(false);
      return;
    }
    const auto completion = preview.value("selected_route_completion").toObject();
    const double available = completion.value("available_completion_space_m").toDouble(-1.0);
    const double required = completion.value("required_completion_space_lower_bound_m").toDouble(-1.0);
    QString text = QString("선택 경로 %1m → 대체 경로 %2m (%3%4m). 사유: %5.")
      .arg(direct, 0, 'f', 1).arg(alternative, 0, 'f', 1)
      .arg(detour >= 0.0 ? "+" : "").arg(detour, 0, 'f', 1)
      .arg(preview.value("reason").toString("선택 경로 완료 공간 부족"));
    if (status == "PREVIEW" || status == "ROUTE_REQUESTED") {
      text += " Autoware 경로·장면 검증 대기.";
    } else if (status == "ROUTE_ACCEPTED") {
      text += " Route API 수락됨; 실제 경로 안전 검증 및 DRIVE와는 별개.";
    } else if (status == "ROUTE_REJECTED") {
      const QString api_reason = preview.value("route_response_message").toString().trimmed();
      text += " Route 요청 거부: " + (api_reason.isEmpty() ? "상세 사유 없음" : api_reason);
    }
    if (available >= 0.0 && required >= 0.0) {
      text += QString(" 완료 공간 %1m / BPP 하한 %2m.")
        .arg(available, 0, 'f', 1).arg(required, 0, 'f', 1);
    }
    const QString distance_basis = preview.value("distance_basis").toString();
    if (!distance_basis.isEmpty()) { text += " 거리 기준: " + distance_basis + "."; }
    same_goal_preview_label_->setText(text);
    same_goal_preview_label_->setVisible(true);
    same_goal_preview_caption_->setVisible(true);
  }

  void refresh_dijkstra_status()
  {
    bool valid = false;
    const auto value = read_object("/interactive_logs/dynamic-routing/status.json", &valid);
    QFileInfo info("/interactive_logs/dynamic-routing/status.json");
    if (valid) {
      last_dijkstra_status_ = value;
      last_dijkstra_status_wall_ = value.value("updated_at").toDouble(
        info.exists() ? static_cast<double>(info.lastModified().toSecsSinceEpoch()) : 0.0);
    }
    const bool have_last_status = !last_dijkstra_status_.isEmpty();
    const QJsonObject display_value = valid ? value : last_dijkstra_status_;
    const double status_wall = valid ? last_dijkstra_status_wall_ :
      (have_last_status ? last_dijkstra_status_wall_ : 0.0);
    const qint64 age = status_wall > 0.0 ?
      QDateTime::currentDateTime().toSecsSinceEpoch() - static_cast<qint64>(status_wall) : 999999;
    const bool fresh = valid && age >= 0 && age <= 5;
    bool can_block = false;
    bool can_unblock = false;
    if (selected_road_ > 0) {
      bool overrides_valid = false;
      const auto overrides = read_object("/interactive_logs/dynamic-routing/overrides.json",
        &overrides_valid);
      const bool requested = overrides.value("blocked_roads").toArray().contains(QJsonValue(selected_road_));
      const bool applied = display_value.value("blocked_roads").toArray().contains(QJsonValue(selected_road_));
      const bool overrides_available = overrides_valid ||
        !QFile::exists("/interactive_logs/dynamic-routing/overrides.json");
      const bool state_confirmed = fresh && overrides_available && requested == applied;
      can_block = state_confirmed && !applied;
      can_unblock = state_confirmed && applied;
      const auto description = !state_confirmed ? tr("제어 상태 확인 중") :
        (applied ? tr("통행 불가") : tr("통행 가능"));
      road_selection_->setText(tr("선택 도로 %1 · %2").arg(selected_road_).arg(description) +
        (road_feedback_.isEmpty() ? QString() : "\n" + road_feedback_));
    } else {
      QString prompt = tr("지도에서 도로를 두 번 클릭하세요");
      if (!road_feedback_.isEmpty()) { prompt += "\n" + road_feedback_; }
      road_selection_->setText(prompt);
    }
    close_road_->setEnabled(!road_command_ && can_block);
    open_road_->setEnabled(!road_command_ && can_unblock);
    const bool route_available = display_value.value("route_status").toString() == "AVAILABLE";
    std::vector<int64_t> active_lanes;
    QString active_uuid;
    bool active_route_received = false;
    bool route_state_received = false;
    bool active_route_goal_received = false;
    double active_route_goal_x = 0.0;
    double active_route_goal_y = 0.0;
    uint8_t active_route_state = autoware_planning_msgs::msg::RouteState::UNKNOWN;
    {
      QMutexLocker lock(&route_mutex_);
      active_lanes = active_route_lanelets_;
      active_uuid = active_route_uuid_;
      active_route_received = active_route_received_;
      route_state_received = active_route_state_received_;
      active_route_state = active_route_state_;
      active_route_goal_received = active_route_goal_received_;
      active_route_goal_x = active_route_goal_x_;
      active_route_goal_y = active_route_goal_y_;
    }
    std::vector<int64_t> dijkstra_lanes;
    for (const auto & lane : display_value.value("route_lanelets").toArray()) {
      if (lane.isDouble()) { dijkstra_lanes.push_back(static_cast<int64_t>(lane.toDouble())); }
    }
    const bool sequence_matches = !dijkstra_lanes.empty() && dijkstra_lanes == active_lanes;
    // Dynamic Routing recomputes from the moving Ego Lanelet. As the vehicle
    // advances, its route is a suffix of the original Autoware route; this is
    // route progress, not a replacement. Keep the destination check below as
    // an independent guard against rain detours and new missions.
    const bool route_progress_matches = lanelet_route_is_suffix(dijkstra_lanes, active_lanes) ||
      lanelet_route_is_suffix(active_lanes, dijkstra_lanes);
    auto road_ids = [](const QJsonArray & values) {
      std::vector<int64_t> result;
      for (const auto & value : values) {
        if (value.isDouble()) { result.push_back(static_cast<int64_t>(value.toDouble())); }
      }
      return result;
    };
    const auto candidate_roads = road_ids(display_value.value("route_road_signature").toArray());
    const auto active_roads = road_ids(display_value.value("autoware_road_signature").toArray());
    const auto candidate_directed = display_value.value("route_directed_signature").toArray();
    const auto active_directed = display_value.value("autoware_directed_signature").toArray();
    auto directed_suffix = [](const QJsonArray & suffix, const QJsonArray & full) {
      if (suffix.isEmpty() || suffix.size() > full.size()) { return false; }
      for (int i=0;i<suffix.size();++i) {
        if (suffix[i] != full[full.size()-suffix.size()+i]) { return false; }
      }
      return true;
    };
    const bool directed_match = display_value.contains("route_directed_signature") ?
      directed_suffix(candidate_directed,active_directed) :
      (!candidate_roads.empty() && (candidate_roads == active_roads || lanelet_route_is_suffix(candidate_roads,active_roads)));
    const bool road_matches = fresh && !candidate_roads.empty() &&
      active_uuid == display_value.value("autoware_route_uuid").toString() &&
      directed_match;
    const bool mission_correlated = !display_value.contains("route_geometry_schema") ||
      display_value.value("mission_route_confirmed").toBool();
    bool goal_matches = true;
    const QJsonArray dijkstra_goal = display_value.value("display_goal_xy").toArray();
    if (active_route_goal_received && dijkstra_goal.size() >= 2) {
      const double dx = active_route_goal_x - dijkstra_goal[0].toDouble();
      const double dy = active_route_goal_y - dijkstra_goal[1].toDouble();
      goal_matches = std::hypot(dx, dy) <= 0.5;
    }
    const bool route_set = route_state_received &&
      active_route_state == autoware_planning_msgs::msg::RouteState::SET;
    const bool route_terminal = route_state_received &&
      (active_route_state == autoware_planning_msgs::msg::RouteState::UNSET ||
       active_route_state == autoware_planning_msgs::msg::RouteState::ARRIVED ||
       active_route_state == autoware_planning_msgs::msg::RouteState::ABORTED ||
       active_route_state == autoware_planning_msgs::msg::RouteState::INTERRUPTED);
    const bool preview_only = display_value.value("preview_only").toBool();
    const bool route_uuid_matches = active_route_received && !active_uuid.isEmpty() &&
      active_uuid == display_value.value("autoware_route_uuid").toString();
    const bool route_confirmed = route_available && route_set && route_uuid_matches &&
      (sequence_matches || route_progress_matches || road_matches) &&
      goal_matches && mission_correlated && !preview_only;
    const bool active_route_differs = route_set && active_route_received &&
      (active_lanes.empty() || !(sequence_matches || route_progress_matches || road_matches) || !goal_matches);
    const bool replaced_or_inactive = route_terminal || active_route_differs;
    const bool last_known = have_last_status && route_available && !fresh && !route_confirmed &&
      !replaced_or_inactive;
    bool candidate_context_current = true;
    if (display_value.contains("candidate_route_uuid") && !preview_only) {
      const auto selection = read_object("/interactive_logs/selected-goal-pose.json");
      const auto iteration = read_object("/interactive_logs/iteration-state.json");
      candidate_context_current = selection.value("valid").toBool() &&
        selection.value("iteration") == iteration.value("iteration") &&
        selection.value("iteration") == display_value.value("mission_iteration") &&
        selection.value("goal_generation") == display_value.value("goal_generation") &&
        (!active_route_received || active_uuid == display_value.value("candidate_route_uuid").toString());
    }
    const bool show_route = route_available && !route_terminal &&
      candidate_context_current && (fresh || route_confirmed || last_known);
    const bool count_sample_fresh = display_value.value("vehicle_count_source").toString() ==
        "CARLA_GROUND_TRUTH" && display_value.value("vehicle_count_sample_at").isDouble() &&
      (QDateTime::currentDateTime().toSecsSinceEpoch() -
       static_cast<qint64>(display_value.value("vehicle_count_sample_at").toDouble())) <= 5;
    QString diagnosis;
    if (!have_last_status) { diagnosis = "DIJKSTRA DATA UNAVAILABLE"; }
    else if (route_terminal) { diagnosis = "NO ACTIVE AUTOWARE ROUTE"; }
    else if (display_value.value("localization_stale").toBool()) { diagnosis = "LOCALIZATION STALE"; }
    else if (route_available && active_route_differs) { diagnosis = "DIJKSTRA CANDIDATE DIFFERS FROM ACTIVE AUTOWARE ROUTE"; }
    else if (route_confirmed && !fresh) { diagnosis = "ACTIVE ROUTE PROGRESS MATCH; DIJKSTRA STATUS CACHED"; }
    else if (route_confirmed) { diagnosis = "ACTIVE AUTOWARE ROUTE (SEQUENCE / PROGRESS MATCH)"; }
    else if (last_known) { diagnosis = "LAST KNOWN / UNCONFIRMED ROUTE"; }
    else if (!fresh) { diagnosis = "DIJKSTRA STATUS STALE; ACTIVE ROUTE NOT CONFIRMED"; }
    else if (!route_confirmed) { diagnosis = "DIJKSTRA CANDIDATE; AUTOWARE APPLICATION PENDING / UNCONFIRMED"; }
    if (diagnosis != last_dijkstra_diagnosis_) {
      qInfo() << "Dijkstra route lifecycle:" << diagnosis
              << "route_uuid=" << active_uuid
              << "route_state=" << (route_state_received ? QString::number(active_route_state) : "UNKNOWN")
              << "sequence_match=" << sequence_matches
              << "progress_match=" << route_progress_matches
              << "goal_match=" << goal_matches
              << "status_age_sec=" << age;
      last_dijkstra_diagnosis_ = diagnosis;
    }
    QJsonObject map_value = display_value;
    const bool live_active = fresh && route_set && route_uuid_matches &&
      active_route_goal_received && goal_matches && mission_correlated &&
      !display_value.value("display_active_route_polylines").toArray().isEmpty() && !preview_only;
    const auto application = display_value.value("application_state").toObject();
    const auto application_state = application.value("state").toString();
    const auto application_reason = application.value("reason").toString();
    QString application_detail = application_reason;
    if (application_reason == "BPP REROUTE DENIED") {
      application_detail = tr("BPP 경로 변경 금지 중");
    } else if (application_reason == "BPP REROUTE SIGNAL STALE") {
      application_detail = tr("BPP 경로 변경 허용 신호 수신 지연");
    } else if (application_reason == "BPP REROUTE SIGNAL NOT RECEIVED") {
      application_detail = tr("BPP 경로 변경 허용 신호 대기 중");
    }
    const auto spatial = display_value.value("spatial_search").toObject();
    const auto search_reason = spatial.value("reason").toString();
    const auto route_status = display_value.value("route_status").toString();
    QString result;
    if (!fresh) {
      result = tr("재탐색 상태를 갱신하는 중입니다.");
    } else if (preview_only) {
      result = tr("미리보기 경로입니다.");
    } else if (route_status == "LOCALIZATION STALE") {
      result = tr("재탐색 대기 · 최신 Localization 위치가 필요합니다.");
    } else if (application_state == "OFF" &&
      !display_value.value("autoware_reroute_enabled").toBool())
    {
      result = tr("자동 Route 변경이 꺼져 있습니다.");
    } else if (application_state == "OFF" &&
      display_value.contains("traffic_cost_confirmed") &&
      !display_value.value("traffic_cost_confirmed").toBool())
    {
      result = tr("재탐색 대기 · 최신 교통 비용 입력이 필요합니다.");
    } else if (route_status == "SEARCH LIMIT") {
      result = tr("탐색 한도에 도달했습니다. 우회 가능 여부는 미확인입니다. (%1)")
        .arg(search_reason);
    } else if (route_status == "NO ROUTE" && !search_reason.isEmpty()) {
      const auto blocked_lanes = display_value.value("blocked_lanelets").toArray();
      if (blocked_lanes.contains(display_value.value("start_lanelet"))) {
        result = tr("우회 경로 없음 · 현재 차로가 통제 구간에 포함됩니다.");
      } else if (blocked_lanes.contains(display_value.value("goal_lanelet"))) {
        result = tr("우회 경로 없음 · 목적지 차로가 통제 구간에 포함됩니다.");
      } else {
        result = tr("현재 위치에서 같은 목적지까지 통제 구간을 제외한 경로 없음");
      }
      result += tr(" (%1)").arg(search_reason);
    } else if (application_reason == "SAME DIRECTED ROAD PATH" && route_confirmed) {
      result = tr("기존 Route 유지 · 재탐색 결과가 현재 남은 경로와 같습니다.");
      if (!display_value.value("blocked_roads").toArray().isEmpty() &&
        display_value.value("active_remaining_blocked_lanelets").isArray() &&
        display_value.value("active_remaining_blocked_lanelets").toArray().isEmpty())
      {
        result += "\n" + tr("통제 도로가 남은 Route에 포함되지 않습니다.");
      }
    } else if (route_confirmed && (application_state == "APPLIED" ||
      application_state == "ALREADY APPLIED")) {
      result = tr("Autoware Route 적용 확인");
    } else if (!application_state.isEmpty()) {
      result = application_state;
      if (!application_detail.isEmpty()) { result += " · " + application_detail; }
      if (application.contains("code")) {
        result += tr(" (코드 %1)").arg(application.value("code").toInt());
      }
    }
    if (live_active) {
      const auto blocked = display_value.value("active_remaining_blocked_lanelets").toArray();
      if (!blocked.isEmpty()) {
        QStringList roads;
        for (const auto & road : display_value.value("active_remaining_blocked_roads").toArray()) {
          roads << QString::number(road.toInt());
        }
        const bool preferred_blocked = !display_value.value(
          "active_remaining_preferred_blocked_lanelets").toArray().isEmpty();
        result += "\n" + (preferred_blocked ?
          tr("주의 · 기존 적용 Route의 남은 주 경로에 통제 구간이 남아 있습니다.") :
          tr("주의 · 기존 적용 Route의 남은 대체 차로에 통제 구간이 남아 있습니다."));
        if (!roads.isEmpty()) { result += tr(" (Road %1)").arg(roads.join(", ")); }
      }
    }
    if (live_active && !(show_route && route_confirmed)) {
      result += "\n" + tr("하늘색 점선 · 기존 적용 Route");
    }
    if (show_route && fresh && !route_confirmed && !preview_only) {
      result += "\n" + tr("주황색 점선 · 적용 미확인 후보");
    }
    dijkstra_result_->setText(result.trimmed());
    setToolTip(diagnosis + "\n" + result.trimmed());
    map_value.insert("_candidate_data_fresh", fresh);
    map_value.insert("_show_previous_active_route", live_active && !(show_route && route_confirmed));
    refresh_dijkstra_map(map_value, show_route, route_confirmed, last_known,
      count_sample_fresh, diagnosis);

    const bool current_cost_valid = show_route && fresh;
    const bool can_show_cost = current_cost_valid && display_value.value("total_cost").isDouble();
    dijkstra_optimal_cost_->setText(can_show_cost ?
      number(display_value.value("total_cost"), 2) : "확인 불가");
    const auto active_cost = display_value.value("active_remaining_cost");
    dijkstra_active_cost_->setText(live_active && active_cost.isDouble() ?
      number(active_cost, 2) : "확인 불가");
    const QString alternative_state = display_value.value("alternative_status").toString();
    if (!current_cost_valid) {
      dijkstra_alternative_cost_->setText("확인 불가");
    } else if (alternative_state == "NO ALTERNATIVE ROUTE") {
      dijkstra_alternative_cost_->setText("없음");
    } else if (alternative_state == "AVAILABLE" && display_value.value("alternative_cost").isDouble()) {
      dijkstra_alternative_cost_->setText(
        number(display_value.value("alternative_cost"), 2));
    } else {
      dijkstra_alternative_cost_->setText("확인 불가");
    }
  }

  void refresh_dijkstra_map(const QJsonObject & status, bool route_available,
    bool route_confirmed, bool route_last_known, bool traffic_count_fresh,
    const QString & route_message)
  {
    const QString network_path = "/interactive_logs/dynamic-routing/display_network.json";
    QFileInfo info(network_path);
    QJsonObject network;
    if (info.exists()) {
      const QDateTime modified = info.lastModified();
      if (modified != dijkstra_network_mtime_ || dijkstra_network_cache_.isEmpty()) {
        bool network_valid = false;
        dijkstra_network_cache_ = read_object(network_path, &network_valid);
        if (network_valid) {
          dijkstra_network_mtime_ = modified;
        } else {
          // Do not pin an empty cache to a same-second mtime if the producer
          // was still writing the file when this poll read it.
          dijkstra_network_cache_ = {};
          dijkstra_network_mtime_ = {};
        }
      }
      network = dijkstra_network_cache_;
    }
    const QString costs_path = "/interactive_logs/dynamic-routing/display_costs.json";
    QFileInfo costs_info(costs_path);
    QJsonObject costs;
    if (costs_info.exists()) {
      const QDateTime modified = costs_info.lastModified();
      if (modified != dijkstra_costs_mtime_ || dijkstra_costs_cache_.isEmpty()) {
        bool costs_valid = false;
        dijkstra_costs_cache_ = read_object(costs_path, &costs_valid);
        if (costs_valid) {
          dijkstra_costs_mtime_ = modified;
        } else {
          dijkstra_costs_cache_ = {};
          dijkstra_costs_mtime_ = {};
        }
      }
      costs = dijkstra_costs_cache_;
    }
    dijkstra_map_->show_map(network, status, costs, route_available, route_confirmed,
      route_last_known, traffic_count_fresh, route_message);
  }

  QLabel * status_;
  QLabel * pedestrian_status_;
  QPushButton * drive_button_;
  QPushButton * remove_pedestrians_button_;
  QPushButton * stop_button_;
  QLabel * pull_state_{};
  QLabel * weather_state_{};
  QLabel * shoulder_{};
  QLabel * parking_summary_{};
  QLabel * recovery_summary_{};
  QLabel * failure_summary_label_{};
  QLabel * failure_summary_{};
  QLabel * same_goal_preview_caption_{};
  QLabel * same_goal_preview_label_{};
  QLabel * state_code_{};
  QLabel * candidates_{};
  QLabel * route_path_{};
  QLabel * drive_{};
  QLabel * parking_{};
  QLabel * body_check_{};
  QLabel * stop_{};
  QLabel * strategy_{};
  QLabel * rightmost_{};
  QLabel * recovery_{};
  QLabel * mission_id_{};
  QLabel * epoch_{};
  QLabel * failure_{};
  QLabel * dijkstra_optimal_cost_{};
  QLabel * dijkstra_alternative_cost_{};
  QLabel * dijkstra_active_cost_{};
  QLabel * dijkstra_result_{};
  DijkstraMapView * dijkstra_map_{};
  QJsonObject dijkstra_network_cache_;
  QDateTime dijkstra_network_mtime_;
  QJsonObject dijkstra_costs_cache_;
  QDateTime dijkstra_costs_mtime_;
  QJsonObject last_dijkstra_status_;
  double last_dijkstra_status_wall_{0.0};
  QString last_dijkstra_diagnosis_;
  mutable QMutex route_mutex_;
  std::vector<int64_t> active_route_lanelets_;
  QString active_route_uuid_;
  bool active_route_received_{false};
  bool active_route_state_received_{false};
  bool active_route_goal_received_{false};
  double active_route_goal_x_{0.0};
  double active_route_goal_y_{0.0};
  uint8_t active_route_state_{autoware_planning_msgs::msg::RouteState::UNKNOWN};
  rclcpp::Subscription<autoware_planning_msgs::msg::LaneletRoute>::SharedPtr active_route_subscription_;
  rclcpp::Subscription<autoware_planning_msgs::msg::RouteState>::SharedPtr route_state_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr vehicle_odometry_subscription_;
  std::chrono::steady_clock::time_point last_vehicle_update_{};
  PassengerControl * passenger_section_{};
  rviz_common::Tool * passenger_tool_{};
  QWidget * pull_over_section_{};
  QWidget * dijkstra_section_{};
  QGroupBox * scenario_section_{};
  QButtonGroup * scenario_selectors_{};
  QCheckBox * blocked_variant_{};
  QPushButton * apply_scenario_{};
  QPushButton * reset_scenario_{};
  QLabel * scenario_status_{};
  QLabel * road_selection_{};
  QPushButton * close_road_{};
  QPushButton * open_road_{};
  QProcess * road_command_{};
  QString road_feedback_;
  int selected_road_{0};
  QTimer * timer_;
  QTimer * attach_timer_{};
};

class HorseIconWidget : public QWidget
{
public:
  explicit HorseIconWidget(QWidget * parent = nullptr) : QWidget(parent)
  {
    setMinimumSize(48, 42);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    animation_timer_.setInterval(100);
    connect(&animation_timer_, &QTimer::timeout, this, [this]() {
      const bool fresh = has_odometry_ &&
        std::chrono::steady_clock::now() - last_odometry_ <= std::chrono::milliseconds(750);
      const bool should_run = passenger_onboard_ && fresh && speed_mps_ >= 0.3;
      const int next_frame = should_run ? (frame_ + 1) % 8 : 0;
      if (next_frame != frame_ || should_run != running_) {
        frame_ = next_frame;
        running_ = should_run;
        update();
      }
    });
    animation_timer_.start();
  }

  void set_vehicle_speed(double speed_mps)
  {
    speed_mps_ = speed_mps;
    last_odometry_ = std::chrono::steady_clock::now();
    has_odometry_ = true;
  }

  void set_passenger_onboard(bool onboard)
  {
    passenger_onboard_ = onboard;
    if (!passenger_onboard_) {
      frame_ = 0;
      running_ = false;
      update();
    }
  }

protected:
  void paintEvent(QPaintEvent *) override
  {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    const double scale = std::min((width() - 12.0) / 100.0, (height() - 8.0) / 80.0);
    if (scale <= 0.0) { return; }
    painter.translate((width() - 100.0 * scale) * 0.5,
      (height() - 80.0 * scale) * 0.5);
    painter.scale(scale, scale);
    // The original icon faces right; mirror the complete drawing so the
    // horse faces left without changing its size or its animation geometry.
    painter.translate(100.0, 0.0);
    painter.scale(-1.0, 1.0);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor("#45f36d"));

    constexpr double pi = 3.14159265358979323846;
    const double phase = 2.0 * pi * static_cast<double>(frame_) / 8.0;
    const double bob = running_ ? 1.1 * (1.0 - std::cos(2.0 * phase)) : 0.0;
    auto draw_leg = [&painter, bob](double x, double y, double angle) {
        painter.save();
        painter.translate(x, y + bob);
        painter.rotate(angle);
        QPainterPath leg;
        leg.moveTo(0, 0);
        leg.cubicTo(3, 7, 5, 13, 2, 19);
        leg.lineTo(4, 25);
        QPainterPathStroker stroker;
        stroker.setWidth(5.2);
        stroker.setCapStyle(Qt::RoundCap);
        stroker.setJoinStyle(Qt::RoundJoin);
        painter.drawPath(stroker.createStroke(leg));
        painter.restore();
      };
    const double stride = running_ ? 34.0 : 0.0;
    draw_leg(35, 46, stride * std::sin(phase + pi));
    draw_leg(40, 46, stride * std::sin(phase));
    draw_leg(58, 45, stride * std::sin(phase));
    draw_leg(63, 45, stride * std::sin(phase + pi));

    QPainterPath horse;
    horse.addEllipse(QRectF(27, 28, 43, 22));  // body
    QPainterPath neck;
    neck.moveTo(59, 37);
    neck.cubicTo(64, 29, 66, 19, 75, 17);
    neck.cubicTo(80, 16, 83, 20, 83, 25);
    QPainterPathStroker neck_stroker;
    neck_stroker.setWidth(12);
    neck_stroker.setCapStyle(Qt::RoundCap);
    neck_stroker.setJoinStyle(Qt::RoundJoin);
    horse = horse.united(neck_stroker.createStroke(neck));
    horse.addEllipse(QRectF(75, 14, 17, 12));  // head

    QPainterPath snout;
    snout.moveTo(86, 18);
    snout.cubicTo(94, 17, 97, 20, 95, 24);
    snout.lineTo(86, 26);
    snout.closeSubpath();
    horse = horse.united(snout);

    QPainterPath mane;
    mane.moveTo(75, 16);
    mane.lineTo(71, 10);
    mane.lineTo(78, 13);
    mane.lineTo(81, 8);
    mane.lineTo(83, 16);
    mane.closeSubpath();
    horse = horse.united(mane);

    QPainterPath tail;
    tail.moveTo(30, 36);
    tail.cubicTo(21, 33, 20, 26, 15, 25);
    tail.cubicTo(15, 33, 20, 40, 29, 43);
    QPainterPathStroker tail_stroker;
    tail_stroker.setWidth(5);
    tail_stroker.setCapStyle(Qt::RoundCap);
    tail_stroker.setJoinStyle(Qt::RoundJoin);
    horse = horse.united(tail_stroker.createStroke(tail));

    painter.save();
    painter.translate(0, bob);
    painter.drawPath(horse);
    painter.setPen(QPen(QColor("#45f36d"), 1.2));
    painter.setBrush(QColor("#45f36d"));
    painter.drawEllipse(QPointF(81.5, 17.8), 1.1, 1.1);  // eye
    painter.restore();
  }

private:
  QTimer animation_timer_;
  std::chrono::steady_clock::time_point last_odometry_{};
  double speed_mps_{0.0};
  int frame_{0};
  bool has_odometry_{false};
  bool passenger_onboard_{false};
  bool running_{false};
};

namespace
{
QPointer<HorseIconWidget> taxi_horse_widget;
}

void update_taxi_horse_speed(double speed_mps)
{
  if (taxi_horse_widget) { taxi_horse_widget->set_vehicle_speed(speed_mps); }
}

void update_taxi_horse_passenger_state(bool onboard)
{
  if (taxi_horse_widget) { taxi_horse_widget->set_passenger_onboard(onboard); }
}

class TaxiStatusPanel : public rviz_common::Panel
{
public:
  TaxiStatusPanel()
  : dock_layout_timer_(new QTimer(this))
  {
    setMinimumWidth(0);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setStyleSheet(
      "QWidget#taxiStatusRoot { background-color: #08111d; color: #e8edf3; }"
      "QFrame#taxiStatusBoard { background-color: #000000; border: 1px solid #394351; border-radius: 10px; }"
      "QFrame#taxiFareCard, QFrame#taxiRunCard { background-color: #101a28; border: 1px solid #394351; border-radius: 10px; }"
      "QLabel#taxiHeading { color: #929baa; background: transparent; }"
      "QLabel#taxiVacant { color: #ff0000; background: transparent; font-weight: 900; }"
      "QLabel#taxiFare { color: #9af0da; background: transparent; font-weight: 800; }"
      "QLabel#taxiFareMetric { color: #c7d0db; background: transparent; }");

    auto * root = new QWidget(this);
    root->setObjectName("taxiStatusRoot");
    auto * layout = new QVBoxLayout(root);
    layout->setContentsMargins(7, 7, 7, 7);
    layout->setSpacing(8);

    auto * board = new QFrame(root);
    board->setObjectName("taxiStatusBoard");
    board->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    auto * board_layout = new QVBoxLayout(board);
    board_layout->setContentsMargins(8, 8, 8, 8);
    vacant_ = new QLabel("빈차", board);
    taxi_lamp_label = vacant_;
    vacant_->setObjectName("taxiVacant");
    vacant_->setAlignment(Qt::AlignCenter);
    vacant_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    board_layout->addWidget(vacant_);
    layout->addWidget(board, 5);

    auto * bottom = new QHBoxLayout;
    bottom->setSpacing(8);
    auto * fare_card = new QFrame(root);
    fare_card->setObjectName("taxiFareCard");
    auto * fare_layout = new QVBoxLayout(fare_card);
    fare_layout->setContentsMargins(8, 8, 8, 8);
    fare_layout->setSpacing(4);
    auto * fare_heading = new QLabel("택시 요금", fare_card);
    fare_heading->setObjectName("taxiHeading");
    fare_heading->setAlignment(Qt::AlignCenter);
    fare_ = new QLabel("4,800원", fare_card);
    fare_->setObjectName("taxiFare");
    fare_->setAlignment(Qt::AlignCenter);
    fare_->setMinimumWidth(0);
    distance_ = new QLabel("주행거리  0.0km", fare_card);
    distance_->setObjectName("taxiFareMetric");
    distance_->setAlignment(Qt::AlignCenter);
    duration_ = new QLabel("주행시간  00:00", fare_card);
    duration_->setObjectName("taxiFareMetric");
    duration_->setAlignment(Qt::AlignCenter);
    fare_layout->addWidget(fare_heading);
    fare_layout->addWidget(fare_, 2);
    fare_layout->addWidget(distance_);
    fare_layout->addWidget(duration_);
    bottom->addWidget(fare_card, 1);

    auto * run_card = new QFrame(root);
    run_card->setObjectName("taxiRunCard");
    auto * run_layout = new QVBoxLayout(run_card);
    run_layout->setContentsMargins(8, 8, 8, 6);
    run_layout->setSpacing(2);
    auto * run_heading = new QLabel("주행상태", run_card);
    run_heading->setObjectName("taxiHeading");
    run_heading->setAlignment(Qt::AlignCenter);
    auto * horse = new HorseIconWidget(run_card);
    taxi_horse_widget = horse;
    run_layout->addWidget(run_heading);
    run_layout->addWidget(horse, 1);
    bottom->addWidget(run_card, 1);
    layout->addLayout(bottom, 2);

    auto * weather_row = new QHBoxLayout;
    auto * rain = new QPushButton(tr("비"), root);
    auto * clear = new QPushButton(tr("맑음"), root);
    auto * weather_status = new QLabel(root);
    weather_status->setWordWrap(true);
    weather_status->setObjectName("taxiFareMetric");
    weather_row->addWidget(rain);
    weather_row->addWidget(clear);
    layout->addLayout(weather_row);
    layout->addWidget(weather_status);

    auto * weather_command = new QProcess(this);
    const auto finish_weather = [=](const QString & status) {
        weather_status->setText(status);
        rain->setEnabled(true);
        clear->setEnabled(true);
      };
    connect(weather_command, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
      [=](int code, QProcess::ExitStatus status) {
        if (code == 0 && status == QProcess::NormalExit) {
          finish_weather(weather_command->property("weatherLabel").toString());
        } else {
          finish_weather(tr("날씨 변경 실패"));
        }
      });
    connect(weather_command, &QProcess::errorOccurred, this,
      [=](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart) { finish_weather(tr("날씨 변경 명령 실행 실패")); }
      });
    const auto set_weather = [=](const QString & action, const QString & name) {
        if (weather_command->state() != QProcess::NotRunning) { return; }
        rain->setEnabled(false);
        clear->setEnabled(false);
        weather_status->setText(tr("날씨 변경 중"));
        weather_command->setProperty("weatherLabel", name);
        weather_command->start("bash", {"/project/scripts/run/weather_control.sh", action, "--local"});
      };
    connect(rain, &QPushButton::clicked, this, [=]() { set_weather("rain", tr("비")); });
    connect(clear, &QPushButton::clicked, this, [=]() { set_weather("clear", tr("맑음")); });

    auto * outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->addWidget(root);

    taxi_fare_panel = this;

    connect(dock_layout_timer_, &QTimer::timeout, this,
      [this]() { place_in_displays_area(); });
    dock_layout_timer_->start(500);
    QTimer::singleShot(1200, this, [this]() { place_in_displays_area(); });
  }

protected:
  void resizeEvent(QResizeEvent * event) override
  {
    rviz_common::Panel::resizeEvent(event);
    const int width_px = std::max(1, width());
    const int height_px = std::max(1, height());
    QFont vacant_font = vacant_->font();
    vacant_font.setBold(true);
    vacant_font.setPixelSize(std::clamp(std::min(width_px / 3, height_px / 4), 36, 112));
    vacant_->setFont(vacant_font);
    QFont heading_font = vacant_->font();
    heading_font.setBold(false);
    heading_font.setPixelSize(std::clamp(width_px / 19, 11, 19));
    for (auto * label : findChildren<QLabel *>("taxiHeading")) { label->setFont(heading_font); }
    QFont fare_font = vacant_->font();
    fare_font.setBold(true);
    fare_font.setPixelSize(std::clamp(std::min(width_px / 8, height_px / 18), 17, 34));
    fare_->setFont(fare_font);
    QFont metric_font = heading_font;
    metric_font.setPixelSize(std::clamp(width_px / 27, 9, 14));
    distance_->setFont(metric_font);
    duration_->setFont(metric_font);
  }

public:
  void updatePassengerStatus(const QJsonObject & status)
  {
    const QString state = status.value("state").toString();
    const QString request_id = status.value("request_id").toString();
    const QString target = status.value("target").toString().toLower();
    const QString leg = status.value("passenger_leg").toString().toLower();
    const bool onboard = status.value("passenger_onboard").toBool() ||
      status.value("onboard").toBool() || status.value("phase").toString() == "VIRTUAL_ONBOARD";

    // A successfully applied new Start begins a fresh UI iteration. Reset the
    // fare meter even when the previous Passenger trip ended in a failed
    // dropoff and never reached COMPLETED. This is presentation/accounting
    // state only; it does not affect the Passenger mission or vehicle.
    if (status.value("ui_reset").toBool()) {
      trip_request_id_.clear();
      trip_started_ = false;
      trip_active_ = false;
      distance_mm_ = 0;
      elapsed_ns_ = 0;
      low_speed_ns_ = 0;
      last_sample_valid_ = false;
      renderFare();
      return;
    }

    // The existing Passenger manager emits STOP_REQUESTED only after it has
    // accepted a new request. Pickup travel is excluded from the meter.
    if (state == "STOP_REQUESTED" && target == "pickup" && !request_id.isEmpty() &&
      !onboard && !trip_active_ && request_id != trip_request_id_)
    {
      trip_request_id_ = request_id;
      trip_started_ = false;
      distance_mm_ = 0;
      elapsed_ns_ = 0;
      low_speed_ns_ = 0;
      last_sample_valid_ = false;
      renderFare();
      return;
    }

    // BOARDING_COMPLETE is published after the owned pickup NPC has been
    // removed and the Passenger manager has set passenger_onboard=true.
    if (!trip_started_ && !request_id.isEmpty() && request_id == trip_request_id_ &&
      onboard && ((state == "BOARDING_COMPLETE" && target == "dropoff") ||
      ((leg == "waypoint" || leg == "dropoff") && onboard)))
    {
      trip_started_ = true;
      trip_active_ = true;
      distance_mm_ = 0;
      elapsed_ns_ = 0;
      low_speed_ns_ = 0;
      last_sample_valid_ = false;
      renderFare();
      return;
    }

    // Final amount is frozen only after the existing dropoff transaction and
    // confirmed HOLD. HOLD, BLOCKED, or temporary status loss do not end it.
    if (trip_active_ && state == "COMPLETED" && target == "dropoff" &&
      status.value("hold_confirmed").toBool() && request_id == trip_request_id_)
    {
      trip_active_ = false;
      renderFare();
    }
  }

  void updateFareOdometry(double x, double y, double speed_mps, int64_t stamp_ns)
  {
    const auto receipt = std::chrono::steady_clock::now();
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(speed_mps) ||
      speed_mps < 0.0 || speed_mps > 80.0 || stamp_ns <= 0)
    {
      last_sample_valid_ = false;
      return;
    }

    bool accepted_interval = false;
    if (last_sample_valid_ && stamp_ns > last_stamp_ns_) {
      const int64_t delta_ns = stamp_ns - last_stamp_ns_;
      const double delta_s = static_cast<double>(delta_ns) / 1.0e9;
      const double segment_m = std::hypot(x - last_x_, y - last_y_);
      const double plausible_m = std::max(0.5,
        std::max(speed_mps, last_speed_mps_) * delta_s * 2.0 + 0.25);
      const bool fresh = receipt - last_receipt_ <= std::chrono::seconds(1);
      accepted_interval = fresh && delta_ns <= 1000000000LL &&
        std::isfinite(segment_m) && segment_m <= plausible_m;
      if (trip_active_ && accepted_interval) {
        elapsed_ns_ += delta_ns;
        constexpr double slow_speed_mps = 15.72 / 3.6;
        if (speed_mps < slow_speed_mps && last_speed_mps_ < slow_speed_mps) {
          low_speed_ns_ += delta_ns;
        }
        if (std::max(speed_mps, last_speed_mps_) >= 0.1) {
          distance_mm_ += static_cast<int64_t>(std::llround(segment_m * 1000.0));
        }
      }
    }

    // Always move the odometry baseline forward. Duplicate, stale, paused,
    // teleport, and clock-reset samples therefore cannot be charged later.
    last_x_ = x;
    last_y_ = y;
    last_speed_mps_ = speed_mps;
    last_stamp_ns_ = stamp_ns;
    last_receipt_ = receipt;
    last_sample_valid_ = true;
    if (trip_active_ && accepted_interval) { renderFare(); }
  }

private:
  void renderFare()
  {
    const int64_t distance_charge_units = distance_mm_ > 35000 ?
      (distance_mm_ - 35000) / 5000 : 0;
    const int64_t time_charge_units = low_speed_ns_ / 30000000000LL;
    const int64_t fare_won = 4800 + (distance_charge_units + time_charge_units) * 100;
    const QLocale korean(QLocale::Korean, QLocale::SouthKorea);
    fare_->setText(korean.toString(static_cast<qlonglong>(fare_won)) + "원");
    distance_->setText(QString("주행거리  %1km").arg(
      static_cast<double>(distance_mm_) / 1000000.0, 0, 'f', 1));
    const int64_t total_seconds = elapsed_ns_ / 1000000000LL;
    const int64_t minutes = total_seconds / 60;
    const int64_t seconds = total_seconds % 60;
    duration_->setText(QString("주행시간  %1:%2")
      .arg(minutes, 2, 10, QChar('0')).arg(seconds, 2, 10, QChar('0')));
  }

  void place_in_displays_area()
  {
    auto * taxi_dock = qobject_cast<QDockWidget *>(parentWidget());
    QWidget * parent = parentWidget();
    while (!taxi_dock && parent) {
      taxi_dock = qobject_cast<QDockWidget *>(parent);
      parent = parent->parentWidget();
    }
    if (!taxi_dock) { return; }
    taxi_status_dock = taxi_dock;
    for (QWidget * widget : QApplication::topLevelWidgets()) {
      auto * main_window = qobject_cast<QMainWindow *>(widget);
      if (!main_window || !main_window->isAncestorOf(taxi_dock)) { continue; }
      QDockWidget * displays_dock = nullptr;
      for (QDockWidget * dock : main_window->findChildren<QDockWidget *>()) {
        if (dock == taxi_dock) { continue; }
        if (dock->objectName().compare("Displays", Qt::CaseInsensitive) == 0 ||
          dock->windowTitle().compare("Displays", Qt::CaseInsensitive) == 0)
        {
          displays_dock = dock;
          break;
        }
      }
      const Qt::DockWidgetArea area = displays_dock &&
        main_window->dockWidgetArea(displays_dock) != Qt::NoDockWidgetArea ?
        main_window->dockWidgetArea(displays_dock) : Qt::RightDockWidgetArea;
      if (main_window->dockWidgetArea(taxi_dock) == Qt::NoDockWidgetArea) {
        main_window->addDockWidget(area, taxi_dock);
      }
      if (displays_dock && main_window->dockWidgetArea(taxi_dock) != Qt::NoDockWidgetArea) {
        main_window->splitDockWidget(displays_dock, taxi_dock, Qt::Vertical);
        displays_dock->hide();
      }
      taxi_dock->show();
      taxi_dock->raise();
      if (displays_dock) {
        dock_layout_timer_->stop();
        qInfo() << "TaxiStatusPanel replaced the visible Displays dock; RViz displays remain loaded";
      }
      return;
    }
  }

  QLabel * vacant_{};
  QLabel * fare_{};
  QLabel * distance_{};
  QLabel * duration_{};
  QTimer * dock_layout_timer_{};
  QString trip_request_id_;
  int64_t distance_mm_{0};
  int64_t elapsed_ns_{0};
  int64_t low_speed_ns_{0};
  int64_t last_stamp_ns_{0};
  double last_x_{0.0};
  double last_y_{0.0};
  double last_speed_mps_{0.0};
  std::chrono::steady_clock::time_point last_receipt_{};
  bool last_sample_valid_{false};
  bool trip_started_{false};
  bool trip_active_{false};
};

void update_taxi_fare_odometry(double x, double y, double speed_mps, int64_t stamp_ns)
{
  auto * panel = static_cast<TaxiStatusPanel *>(taxi_fare_panel.data());
  if (panel) { panel->updateFareOdometry(x, y, speed_mps, stamp_ns); }
}

void update_taxi_fare_passenger_status(const QJsonObject & status)
{
  auto * panel = static_cast<TaxiStatusPanel *>(taxi_fare_panel.data());
  if (panel) { panel->updatePassengerStatus(status); }
}

void update_taxi_status_from_passenger(const QJsonObject & status)
{
  // A rejected request is not a new Passenger mission. In particular, do not
  // let the previous mission's onboard/leg fields overwrite a Start-reset UI.
  if (status.value("request_rejected").toBool()) { return; }
  update_taxi_fare_passenger_status(status);
  if (!taxi_lamp_label) { return; }

  const QString request_id = status.value("request_id").toString();
  const QString state = status.value("state").toString();
  const QString phase = status.value("phase").toString();
  const QString target = status.value("target").toString().toLower();
  const QString passenger_leg = status.value("passenger_leg").toString().toLower();
  const bool onboard = status.value("passenger_onboard").toBool() ||
    status.value("onboard").toBool() || phase == "VIRTUAL_ONBOARD";
  update_taxi_horse_passenger_state(onboard);

  auto show = [](const QString & text, const QString & color) {
      if (!taxi_lamp_label) { return; }
      taxi_lamp_label->setText(text);
      taxi_lamp_label->setStyleSheet(QString("color: %1; background: transparent; font-weight: 900;").arg(color));
    };

  // Start/Apply is a new simulation iteration. Reset the visual lamp only;
  // this UI event does not claim that a Passenger dropoff was completed.
  if (status.value("ui_reset").toBool()) {
    taxi_lamp_request_id.clear();
    if (taxi_status_dock) {
      taxi_status_dock->show();
      taxi_status_dock->raise();
    }
    show("빈차", "#ff0000");
    return;
  }

  // The existing manager publishes READY for a fresh, idle Passenger session.
  // Reset stale lamp/request state when RViz survives a simulation restart.
  if (state == "READY" && request_id.isEmpty() && !onboard &&
    !status.value("npc_cleanup_pending").toBool())
  {
    taxi_lamp_request_id.clear();
    if (taxi_status_dock) {
      taxi_status_dock->show();
      taxi_status_dock->raise();
    }
    show("빈차", "#ff0000");
    return;
  }

  // The manager emits COMPLETED only after the dropoff transaction and its
  // final confirmed HOLD. The virtual adapter carries the same phase plus
  // explicit coordinator evidence when available.
  const bool dropoff_complete =
    (state == "COMPLETED" && target == "dropoff" && status.value("hold_confirmed").toBool()) ||
    (phase == "COMPLETED" && status.value("coordinator_state").toString() == "HOLD" &&
    status.value("coordinator_confirmed").toBool());
  if (dropoff_complete && !request_id.isEmpty() && request_id == taxi_lamp_request_id) {
    show("빈차", "#ff0000");
    taxi_lamp_request_id.clear();
    return;
  }

  // While a passenger is aboard, keep the vacant label visible in gray; only
  // a confirmed dropoff/final HOLD returns it to the normal red vacant state.
  if (onboard) {
    show("빈차", "#929baa");
    return;
  }

  const bool pickup_accepted =
    ((state == "STOP_REQUESTED" || state == "STATIONARY_WAITING" ||
    state == "SELECTING_EXISTING_GOAL" || state == "GOAL_SELECTED" ||
    state == "WAITING_PICKUP_ROUTE_CONFIRMATION" || state == "WAITING_STOP_INPUT" ||
    state == "WAITING_ROUTE_PHYSICAL_HOLD" || state == "GUI_DRIVE_QUEUED" ||
    state == "DRIVING") &&
    (target == "pickup" || passenger_leg == "pickup")) ||
    phase == "PICKUP_APPROACH_PENDING" || phase == "SPAWN_PENDING" ||
    phase == "NPC_WAITING" || phase == "PICKUP_ROUTE_PENDING" ||
    phase == "PICKUP_ROUTE_READY" || phase == "PICKUP_EN_ROUTE";
  if (pickup_accepted && !request_id.isEmpty()) {
    if (taxi_lamp_request_id.isEmpty() || taxi_lamp_request_id == request_id) {
      taxi_lamp_request_id = request_id;
      show("예약", "#ffd21f");
    }
    return;
  }

  // A pre-boarding cancellation returns to vacant after cleanup. Older
  // status producers may omit npc_cleanup_confirmed; in that case a terminal
  // CANCELLED with no onboard passenger and no pending cleanup is sufficient.
  const bool cleanup_confirmed = status.value("npc_cleanup_confirmed").toBool() ||
    (!status.contains("npc_cleanup_confirmed") &&
    !status.value("npc_cleanup_pending").toBool());
  if (state == "CANCELLED" && !request_id.isEmpty() && request_id == taxi_lamp_request_id &&
    !onboard && !status.value("npc_cleanup_pending").toBool() && cleanup_confirmed)
  {
    show("빈차", "#ff0000");
    taxi_lamp_request_id.clear();
  }
}
}  // namespace rviz_interactive_control

PLUGINLIB_EXPORT_CLASS(
  rviz_interactive_control::InteractiveControlPanel,
  rviz_common::Panel)
PLUGINLIB_EXPORT_CLASS(
  rviz_interactive_control::TaxiStatusPanel,
  rviz_common::Panel)
