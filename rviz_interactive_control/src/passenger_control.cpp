#include "passenger_control.hpp"
#include <QFormLayout>
#include <QGroupBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMetaObject>
#include <QStringList>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <utility>

namespace rviz_interactive_control
{
namespace
{
QJsonObject pose_json(const geometry_msgs::msg::PoseStamped & p)
{
  return {{"frame_id", QString::fromStdString(p.header.frame_id)},
    {"x",p.pose.position.x},{"y",p.pose.position.y},{"z",p.pose.position.z},
    {"qx",p.pose.orientation.x},{"qy",p.pose.orientation.y},
    {"qz",p.pose.orientation.z},{"qw",p.pose.orientation.w}};
}
// Destinations are named by the order in which the user picked them.
QString destination_name(size_t index)
{
  return QString(QChar('A' + static_cast<int>(index)));
}
std_msgs::msg::String make_event(const QJsonObject & object)
{
  std_msgs::msg::String m;
  m.data = QJsonDocument(object).toJson(QJsonDocument::Compact).toStdString();
  return m;
}
}
PassengerControl::PassengerControl(QWidget * parent) : QWidget(parent)
{
  setObjectName("passenger_control");
  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(0,0,0,0);
  auto * group = new QGroupBox("Passenger Control");
  layout->addWidget(group);
  auto * body = new QVBoxLayout(group);
  enabled_ = new QCheckBox("승객 위치 설정 사용 (기본 OFF)");
  enabled_->setObjectName("passenger_enabled");
  body->addWidget(enabled_);
  auto * note = new QLabel("호출 후 연결된 실행기가 Goal 변경과 주행을 처리합니다. 차단 사유는 미션 상태에서 확인하세요.");
  note->setWordWrap(true); body->addWidget(note);
  auto button = [&](const char * name, const QString & text) {
      auto * b = new QPushButton(text); b->setObjectName(name); body->addWidget(b); return b;
    };
  pickup_button_ = button("passenger_pickup", "승객 위치 지정");
  dropoff_button_ = button("passenger_dropoff", "목적지 지정");
  request_button_ = button("passenger_request", "호출 시작");
  cancel_button_ = button("passenger_cancel", "호출 취소");
  auto * form = new QFormLayout;
  pickup_label_ = new QLabel; pickup_label_->setObjectName("passenger_pickup_status");
  dropoff_label_ = new QLabel; dropoff_label_->setObjectName("passenger_dropoff_status");
  state_label_ = new QLabel("비활성"); state_label_->setObjectName("passenger_state");
  state_label_->setWordWrap(true);
  form->addRow("승객 위치", pickup_label_); form->addRow("하차 목적지", dropoff_label_);
  form->addRow("미션 상태", state_label_); body->addLayout(form);
  connect(enabled_, &QCheckBox::toggled, this, [this](bool on) {
      if (!on) { cancel(); state_label_->setText("비활성"); }
      else { state_label_->setText("위치 선택 대기 — 호출 후 실행 상태 확인"); }
      refresh();
    });
  connect(pickup_button_, &QPushButton::clicked, this, [this]() { select(true); });
  connect(dropoff_button_, &QPushButton::clicked, this, [this]() { select(false); });
  connect(request_button_, &QPushButton::clicked, this, [this]() { request(); });
  connect(cancel_button_, &QPushButton::clicked, this, [this]() { cancel(); });
  refresh();
}
void PassengerControl::initialize(rclcpp::Node::SharedPtr node,
  std::function<bool(bool)> select_tool, std::function<void()> release_tool)
{
  node_ = node; select_tool_ = select_tool; release_tool_ = release_tool;
  // Request/cancel are volatile: a future Manager must never replay an old call.
  request_pub_ = node->create_publisher<std_msgs::msg::String>("/interactive/passenger/request",10);
  cancel_pub_ = node->create_publisher<std_msgs::msg::String>("/interactive/passenger/cancel",10);
  marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/interactive/passenger/markers", rclcpp::QoS(1).reliable().transient_local());
  auto subscribe = [this,node](bool pickup, const char * topic) {
      return node->create_subscription<geometry_msgs::msg::PoseStamped>(topic,10,
        [this,pickup](geometry_msgs::msg::PoseStamped::ConstSharedPtr p) {
          QMetaObject::invokeMethod(this,[this,pickup,p]() { receive(pickup,*p); },Qt::QueuedConnection);
        });
    };
  pickup_sub_ = subscribe(true,"/interactive/passenger/pickup_pose");
  dropoff_sub_ = subscribe(false,"/interactive/passenger/dropoff_pose");
  status_sub_ = node->create_subscription<std_msgs::msg::String>("/interactive/passenger/status",10,
    [this](std_msgs::msg::String::ConstSharedPtr m) {
      const auto value=QJsonDocument::fromJson(QByteArray::fromStdString(m->data)).object();
      QMetaObject::invokeMethod(this,[this,value]() {
        if (status_observer_) { status_observer_(value); }
        if (value.value("ui_reset").toBool()) {
          request_id_.clear(); pickup_.reset(); destinations_.clear(); selecting_.reset();
          if (release_tool_) { release_tool_(); }
          markers(); refresh();
          state_label_->setText("위치 선택 대기 — 호출 후 실행 상태 확인");
          return;
        }
        const auto state=value.value("state").toString();
        if (state == "COMPLETED" && value.value("target").toString() == "dropoff" &&
            value.value("hold_confirmed").toBool()) {
          // A completed, held drop-off ends this UI request. Keep the checkbox
          // as-is, but release the old request and poses so the next pickup can
          // be selected without toggling Passenger Control off and on.
          request_id_.clear(); pickup_.reset(); destinations_.clear(); selecting_.reset();
          if (release_tool_) { release_tool_(); }
          markers(); refresh();
          state_label_->setText(enabled_->isChecked()
            ? "미션 완료 — 새 승객 위치를 바로 지정할 수 있습니다" : "비활성");
          return;
        }
        if (!enabled_->isChecked()) {return;}
        const auto key=value.value("request_id").toString();
        if ((!key.isEmpty() && key!=request_id_) || (key.isEmpty() && !request_id_.isEmpty())) {return;}
        if (state == "DRIVING") {
          // The manager names the destination: the visiting order may differ
          // from the order in which the destinations were picked.
          const auto destination=value.value("destination_id").toString();
          state_label_->setText(value.value("passenger_leg").toString() == "pickup"
            ? QString("승객 위치 이동중")
            : destination.isEmpty() ? QString("목적지 이동중") : destination + "지점 이동중");
          return;
        }
        const auto reason=value.value("reason").toString();
        state_label_->setText(state + (reason.isEmpty() ? "" : " — " + reason));
      },Qt::QueuedConnection);
    });
  markers(true); refresh();
}
void PassengerControl::set_status_observer(std::function<void(const QJsonObject &)> observer)
{
  status_observer_ = std::move(observer);
}
void PassengerControl::set_pixel_size(
  std::function<double(const geometry_msgs::msg::Point &)> pixel_size)
{
  pixel_size_ = std::move(pixel_size);
  // Follow the view zoom; publish only when a letter would visibly change size.
  auto * timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, [this]() {
      // Same order as markers(): the passenger first, then the destinations.
      std::vector<const geometry_msgs::msg::PoseStamped *> labelled;
      if (pickup_) { labelled.push_back(&*pickup_); }
      for (const auto & destination : destinations_) { labelled.push_back(&destination); }
      for (size_t index=0; index<labelled.size() && index<label_heights_.size(); ++index) {
        if (std::abs(label_height(*labelled[index])/label_heights_[index]-1.) > .05) {
          markers(); return;
        }
      }
    });
  timer->start(100);
}
double PassengerControl::label_height(const geometry_msgs::msg::PoseStamped & pose) const
{
  constexpr double minimum_m = 3., minimum_px = 40.;
  const double height = pixel_size_ ? pixel_size_(pose.pose.position)*minimum_px : 0.;
  return std::isfinite(height) ? std::max(minimum_m, height) : minimum_m;
}
void PassengerControl::select(bool pickup)
{
  if (!enabled_->isChecked() || !request_id_.isEmpty() || !node_ ||
      (!pickup && destinations_.size() >= 4)) { return; }
  if (!select_tool_ || !select_tool_(pickup)) {
    state_label_->setText("지도 도구 준비 실패"); return;
  }
  selecting_ = pickup; refresh();
  state_label_->setText(pickup ? QString("지도에서 승객 위치를 클릭·드래그하세요")
    : "지도에서 목적지 " + destination_name(destinations_.size()) + "를 선택하세요");
}
void PassengerControl::receive(bool pickup, geometry_msgs::msg::PoseStamped p)
{
  // Only an explicitly armed selection may update state; ignore OFF/late/unrelated input.
  if (!enabled_->isChecked() || !request_id_.isEmpty() || !selecting_ || *selecting_ != pickup) { return; }
  const auto & a = p.pose.position; const auto & q = p.pose.orientation;
  const double norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (p.header.frame_id != "map" || !std::isfinite(a.x) || !std::isfinite(a.y) ||
    !std::isfinite(a.z) || !std::isfinite(norm) || std::abs(norm-1.) > .01)
  { state_label_->setText("잘못된 좌표/방향: map 좌표를 다시 선택하세요"); return; }
  if (pickup) { pickup_ = p; }
  else if (destinations_.size() < 4) { destinations_.push_back(p); }
  else { return; }
  selecting_.reset(); if (release_tool_) { release_tool_(); }
  state_label_->setText("위치 저장됨 — 갓길·높이·접근 가능성은 아직 미검증");
  markers(); refresh();
}
void PassengerControl::refresh()
{
  const bool ready = enabled_->isChecked() && bool(node_);
  pickup_button_->setEnabled(ready && request_id_.isEmpty());
  dropoff_button_->setEnabled(ready && request_id_.isEmpty() && destinations_.size() < 4);
  request_button_->setEnabled(ready && pickup_ && !destinations_.empty() && request_id_.isEmpty() && !selecting_);
  cancel_button_->setEnabled(ready);
  auto text = [](const geometry_msgs::msg::PoseStamped & p) {
      return QString("(%1, %2) / map").arg(p.pose.position.x,0,'f',2).arg(p.pose.position.y,0,'f',2);
    };
  pickup_label_->setText(pickup_ ? text(*pickup_) : QString("미설정"));
  QStringList names;
  for (size_t index=0; index<destinations_.size(); ++index) names << destination_name(index);
  dropoff_label_->setText(names.isEmpty() ? QString("미설정") : names.join(", "));
}
void PassengerControl::markers(bool clear)
{
  if (!marker_pub_) { return; }
  visualization_msgs::msg::MarkerArray array;
  std::vector<visualization_msgs::msg::Marker> labels;
  label_heights_.clear();
  for (int id=0;id<5;++id) {
    visualization_msgs::msg::Marker m; m.header.frame_id="map"; m.header.stamp=node_->now();
    m.ns="passenger_control_selection"; m.id=id;
    const geometry_msgs::msg::PoseStamped * p = nullptr;
    if (id == 0 && pickup_) p = &*pickup_;
    if (id > 0 && destinations_.size() >= static_cast<size_t>(id)) p = &destinations_[static_cast<size_t>(id-1)];
    m.action=clear || !p ? m.DELETE : m.ADD;
    m.type=m.SPHERE; m.pose.orientation.w=1.;
    if (p) { m.pose=p->pose; m.pose.position.z+=.6; }
    m.scale.x=.9; m.scale.y=.9; m.scale.z=1.2;
    m.color.a=1.;
    const bool final_destination = id > 0 && static_cast<size_t>(id) == destinations_.size();
    m.color.r=(final_destination || (id==3 && destinations_.size()==4)) ? 1. : 0.;
    m.color.g=(id==1 && destinations_.size()>=2) || (id==3 && destinations_.size()==4) ? 1. : 0.;
    m.color.b=(id==0 || (id==2 && destinations_.size()>=3)) ? 1. : 0.;
    array.markers.push_back(m);
    // Letter above the sphere: P for the passenger, A to D for the destinations.
    m.ns="passenger_control_label"; m.type=m.TEXT_VIEW_FACING;
    m.text=id == 0 ? std::string("P") : destination_name(static_cast<size_t>(id-1)).toStdString();
    m.pose.position.z+=2.;
    if (p) { label_heights_.push_back(label_height(*p)); m.scale.z=label_heights_.back(); }
    m.color.r=.1; m.color.g=.4; m.color.b=1.;  // blue, light enough for the dark map
    labels.push_back(m);
  }
  // P goes last, so the destination letters keep their places in the array.
  std::rotate(labels.begin(),labels.begin()+1,labels.end());
  array.markers.insert(array.markers.end(),labels.begin(),labels.end());
  marker_pub_->publish(array);
}
void PassengerControl::request()
{
  if (!request_button_->isEnabled() || !pickup_ || destinations_.empty()) { return; }
  if (request_pub_->get_subscription_count()==0) {
    state_label_->setText("호출 차단: Passenger 수신기가 없습니다. 실행 연결을 확인하세요."); return;
  }
  request_id_=QUuid::createUuid().toString(QUuid::WithoutBraces);
  // P→D remains schema 1. Every request with a waypoint uses the ordered
  // schema-2 list, including the single-waypoint P→A→D case.
  QJsonObject event{{"schema_version",destinations_.size() > 1 ? 2 : 1},{"event","PASSENGER_CALL_REQUESTED"},
    {"request_id",request_id_},{"pickup",pose_json(*pickup_)},
    {"dropoff",pose_json(destinations_.back())},
    {"execution_authorized",false},{"source","rviz_passenger_ui_phase2"}};
  if (destinations_.size() > 1) {
    QJsonArray waypoints;
    for (size_t index=0; index+1<destinations_.size(); ++index) {
      waypoints.append(pose_json(destinations_[index]));
    }
    event.insert("waypoints", waypoints);
  }
  request_pub_->publish(make_event(event));
  state_label_->setText("요청 전송됨 — 실행기 응답 대기"); refresh();
}
void PassengerControl::cancel()
{
  if (cancel_pub_ && !request_id_.isEmpty()) {
    cancel_pub_->publish(make_event({{"schema_version",1},{"event","PASSENGER_CALL_CANCELLED"},
      {"request_id",request_id_},{"execution_authorized",false}}));
  }
  selecting_.reset(); if (release_tool_) { release_tool_(); }
  pickup_.reset(); destinations_.clear(); request_id_.clear(); markers(true);
  state_label_->setText(enabled_->isChecked() ? "취소됨 — 위치 선택 대기" : "비활성"); refresh();
}
}
