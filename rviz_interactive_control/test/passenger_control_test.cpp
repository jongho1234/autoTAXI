// Real Qt widgets and ROS message transport; isolated DDS domain, no CARLA calls.
#include "passenger_control.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <QApplication>
#include <rviz_common/tool.hpp>
#include <pluginlib/class_loader.hpp>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QThread>
#include <chrono>
#include <iostream>
#include <limits>
#include <vector>

using rviz_interactive_control::PassengerControl;
int main(int argc,char ** argv)
{
  QApplication app(argc,argv); rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("passenger_ui_phase2_test");
  int checks=0;
  auto check=[&](bool ok,const char * what) {
      ++checks; if (!ok) { throw std::runtime_error(what); }
    };
  try {
    pluginlib::ClassLoader<rviz_common::Tool> loader("rviz_common","rviz_common::Tool");
    auto pickup_tool=loader.createSharedInstance("rviz_interactive_control/PassengerPickupTool");
    auto dropoff_tool=loader.createSharedInstance("rviz_interactive_control/PassengerDropoffTool");
    check(bool(pickup_tool) && bool(dropoff_tool),"both RViz tool plugins load");
    std::vector<std_msgs::msg::String> requests,cancels;
    std::vector<visualization_msgs::msg::MarkerArray> markers;
    int legacy_inputs=0;
    auto req=node->create_subscription<std_msgs::msg::String>("/interactive/passenger/request",10,
      [&](std_msgs::msg::String::ConstSharedPtr p) {requests.push_back(*p);});
    auto cancel=node->create_subscription<std_msgs::msg::String>("/interactive/passenger/cancel",10,
      [&](std_msgs::msg::String::ConstSharedPtr p) {cancels.push_back(*p);});
    auto marker=node->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/interactive/passenger/markers",rclcpp::QoS(1).reliable().transient_local(),
      [&](visualization_msgs::msg::MarkerArray::ConstSharedPtr p) {markers.push_back(*p);});
    auto start=node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/interactive/start_pose",10,[&](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr) {++legacy_inputs;});
    auto goal=node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/interactive/goal_pose",10,[&](geometry_msgs::msg::PoseStamped::ConstSharedPtr) {++legacy_inputs;});
    auto pickup_pub=node->create_publisher<geometry_msgs::msg::PoseStamped>("/interactive/passenger/pickup_pose",10);
    auto dropoff_pub=node->create_publisher<geometry_msgs::msg::PoseStamped>("/interactive/passenger/dropoff_pose",10);
    int picks=0,releases=0;
    PassengerControl ui;
    ui.initialize(node,[&](bool) {++picks;return true;},[&]() {++releases;});
    ui.show();
    auto pump=[&]() {
        for (int i=0;i<25;++i) {rclcpp::spin_some(node);app.processEvents();QThread::msleep(5);}
      };
    auto button=[&](const char * name) {auto * b=ui.findChild<QPushButton *>(name);check(b!=nullptr,name);return b;};
    auto * enabled=ui.findChild<QCheckBox *>("passenger_enabled");
    auto * pickup=button("passenger_pickup"); auto * dropoff=button("passenger_dropoff");
    auto * call=button("passenger_request");auto * stop=button("passenger_cancel");
    pump(); check(ui.isVisible(),"widget visible");
    check(enabled && !enabled->isChecked() && !call->isEnabled() && !pickup->isEnabled(),"default OFF");
    geometry_msgs::msg::PoseStamped a;a.header.frame_id="map";a.pose.orientation.w=1.;
    a.pose.position.x=10.;a.pose.position.y=20.;a.header.stamp=node->now();
    auto b=a;b.pose.position.x=40.;b.pose.position.y=50.;
    auto c=a;c.pose.position.x=60.;c.pose.position.y=70.;
    pickup_pub->publish(a);pump();
    check(ui.findChild<QLabel *>("passenger_pickup_status")->text()=="미설정","ignore input OFF");
    enabled->setChecked(true);pickup->click();pickup_pub->publish(a);pump();
    check(!call->isEnabled(),"one selection insufficient");
    dropoff->click();dropoff_pub->publish(b);pump();
    check(call->isEnabled() && picks==2,"both independent selections enable call");
    check(markers.back().markers.size()==10 && markers.back().markers[5].text=="A","pickup, four destination and five letter marker slots");
    check(markers.back().markers[9].text=="P" && markers.back().markers[9].action==visualization_msgs::msg::Marker::ADD &&
          markers.back().markers[9].pose.position.x==10.,"P stands above the passenger position");
    check(markers.back().markers[5].scale.z==3.,"letter keeps its map size without a view");
    double pixel=.5;ui.set_pixel_size([&](const geometry_msgs::msg::Point &) {return pixel;});
    pump();check(markers.back().markers[5].scale.z==20.,"zoomed out: letter grows with the view");
    check(markers.back().markers[9].scale.z==20.,"zoomed out: P grows with the view");
    const auto published=markers.size();pump();
    check(markers.size()==published,"unchanged zoom publishes nothing");
    pixel=.01;pump();check(markers.back().markers[5].scale.z==3.,"zoomed in: letter returns to its map size");
    auto m=markers.back();
    check(m.markers[0].color.b==1.f && m.markers[1].color.r==1.f,"blue pickup and legacy red final destination markers");
    check(m.markers[0].pose.position.x==10. && m.markers[1].pose.position.x==40.,"independent stored coordinates");
    check(m.markers[2].action==visualization_msgs::msg::Marker::DELETE &&
          m.markers[3].action==visualization_msgs::msg::Marker::DELETE &&
          m.markers[4].action==visualization_msgs::msg::Marker::DELETE,"unused destination marker slots remain absent");
    pickup->click();check(!call->isEnabled(),"reselection blocks call until finished");
    auto invalid=a;invalid.header.frame_id="odom";pickup_pub->publish(invalid);pump();
    check(!call->isEnabled(),"reject wrong frame");
    invalid=a;invalid.pose.position.x=std::numeric_limits<double>::quiet_NaN();pickup_pub->publish(invalid);pump();
    check(!call->isEnabled(),"reject nonfinite");
    a.pose.position.x=11.;pickup_pub->publish(a);pump();
    check(call->isEnabled() && markers.back().markers[0].pose.position.x==11.,"selection updates marker");
    call->click();call->click();pump();
    check(requests.size()==1 && !call->isEnabled() && !pickup->isEnabled(),"one request, duplicate suppressed");
    const auto payload=QJsonDocument::fromJson(QByteArray::fromStdString(requests[0].data)).object();
    check(payload["event"]=="PASSENGER_CALL_REQUESTED" && !payload["execution_authorized"].toBool(true),"event never authorizes execution");
    check(payload["pickup"].toObject()["x"].toDouble()==11. && payload["dropoff"].toObject()["x"].toDouble()==40.,"request has both poses");
    check(!payload.contains("waypoint"),"one destination preserves legacy P→D request schema");
    auto status_pub=node->create_publisher<std_msgs::msg::String>("/interactive/passenger/status",10);
    pump();
    const auto event=QJsonDocument::fromJson(QByteArray::fromStdString(requests.back().data)).object();
    std_msgs::msg::String answer;
    QJsonObject reply{{"request_id",event.value("request_id")},{"state","BLOCKED_EXECUTION_NOT_READY"},{"reason","BOARDING_STOP_PERMISSION_PROVIDER_REQUIRED"}};
    answer.data=QJsonDocument(reply).toJson(QJsonDocument::Compact).toStdString();status_pub->publish(answer);pump();
    check(ui.findChild<QLabel *>("passenger_state")->text().contains("BOARDING_STOP_PERMISSION_PROVIDER_REQUIRED"),"matching backend block shown");
    auto shown=[&](QJsonObject value) {
        value.insert("request_id",event.value("request_id"));value.insert("state","DRIVING");
        answer.data=QJsonDocument(value).toJson(QJsonDocument::Compact).toStdString();status_pub->publish(answer);pump();
        return ui.findChild<QLabel *>("passenger_state")->text();
      };
    check(shown({{"passenger_leg","pickup"}})=="승객 위치 이동중","driving to the passenger");
    check(shown({{"passenger_leg","dropoff"},{"destination_id","A"}})=="A지점 이동중","driving to A");
    check(shown({{"passenger_leg","waypoint"},{"destination_id","C"}})=="C지점 이동중","manager names the visited destination");
    check(ui.findChild<QLabel *>("passenger_dropoff_status")->text()=="A","single destination is A");
    stop->click();pump();
    check(cancels.size()==1,"cancel event");
    const auto cancelled=QJsonDocument::fromJson(QByteArray::fromStdString(cancels[0].data)).object();
    check(cancelled["request_id"]==payload["request_id"],"cancel matches request");
    check(!call->isEnabled() && ui.findChild<QLabel *>("passenger_dropoff_status")->text()=="미설정","cancel clears own state");
    for (const auto & array:markers) {for (const auto & item:array.markers) {
      check((item.ns=="passenger_control_selection" || item.ns=="passenger_control_label") && item.action!=item.DELETEALL,"never delete other markers");
    }}
    check(markers.back().markers[0].action==2 && markers.back().markers[1].action==2 &&
          markers.back().markers[2].action==2 && markers.back().markers[3].action==2 &&
          markers.back().markers[4].action==2 && markers.back().markers[9].action==2,
          "cancel deletes all selection markers");
    pickup_pub->publish(a);pump();
    check(ui.findChild<QLabel *>("passenger_pickup_status")->text()=="미설정","ignore late pose after cancel");
    pickup->click();pickup_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(b);pump();
    check(call->isEnabled() && dropoff->isEnabled(),"two destinations enable call and leave one final slot");
    const auto multi_markers=markers.back();
    check(multi_markers.markers[1].pose.position.x==11. && multi_markers.markers[2].pose.position.x==40.,
          "waypoint A and final D markers are both retained");
    call->click();pump();
    check(requests.size()==2,"one waypoint call sent exactly once");
    const auto multi_payload=QJsonDocument::fromJson(QByteArray::fromStdString(requests.back().data)).object();
    check(multi_payload["schema_version"].toInt()==2 && !multi_payload.contains("waypoint") &&
          multi_payload["waypoints"].toArray().size()==1 &&
          multi_payload["waypoints"].toArray()[0].toObject()["x"].toDouble()==11. &&
          multi_payload["dropoff"].toObject()["x"].toDouble()==40.,"P→A→D uses schema-2 ordered waypoint list");
    stop->click();pump();
    pickup->click();pickup_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(b);pump();
    check(dropoff->isEnabled(),"third destination slot remains available for B then final D");
    dropoff->click();dropoff_pub->publish(c);pump();
    check(dropoff->isEnabled() && call->isEnabled(),"three destinations are stored and fourth slot remains available");
    const auto triple_markers=markers.back();
    check(triple_markers.markers[1].pose.position.x==11. &&
          triple_markers.markers[2].pose.position.x==40. &&
          triple_markers.markers[3].pose.position.x==60.,
          "A, B, and current final destination marker slots are retained");
    call->click();pump();
    check(requests.size()==3,"two-waypoint request sent exactly once");
    const auto triple_payload=QJsonDocument::fromJson(QByteArray::fromStdString(requests.back().data)).object();
    const auto waypoints=triple_payload["waypoints"].toArray();
    check(triple_payload["schema_version"].toInt()==2 && waypoints.size()==2 &&
          waypoints[0].toObject()["x"].toDouble()==11. &&
          waypoints[1].toObject()["x"].toDouble()==40. &&
          triple_payload["dropoff"].toObject()["x"].toDouble()==60.,
          "P→A→B→D request preserves ordered waypoints and final dropoff");
    stop->click();pump();
    pickup->click();pickup_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(b);pump();
    dropoff->click();dropoff_pub->publish(c);pump();
    auto d=a;d.pose.position.x=80.;d.pose.position.y=90.;
    dropoff->click();dropoff_pub->publish(d);pump();
    check(!dropoff->isEnabled() && call->isEnabled(),"four destinations are stored without overwrite");
    check(ui.findChild<QLabel *>("passenger_dropoff_status")->text()=="A, B, C, D","letters in picked order, no coordinates");
    call->click();pump();
    check(requests.size()==4,"three-waypoint request sent exactly once");
    const auto four_payload=QJsonDocument::fromJson(QByteArray::fromStdString(requests.back().data)).object();
    const auto four_waypoints=four_payload["waypoints"].toArray();
    check(four_payload["schema_version"].toInt()==2 && four_waypoints.size()==3 &&
          four_waypoints[0].toObject()["x"].toDouble()==11. &&
          four_waypoints[1].toObject()["x"].toDouble()==40. &&
          four_waypoints[2].toObject()["x"].toDouble()==60. &&
          four_payload["dropoff"].toObject()["x"].toDouble()==80.,
          "P→A→B→C→D request preserves all ordered waypoints and final dropoff");
    std_msgs::msg::String completed;
    completed.data=QJsonDocument(QJsonObject{{"request_id",four_payload["request_id"]},
      {"state","COMPLETED"},{"target","dropoff"},{"hold_confirmed",true}})
      .toJson(QJsonDocument::Compact).toStdString();
    status_pub->publish(completed);pump();
    check(!call->isEnabled() && ui.findChild<QLabel *>("passenger_state")->text().contains("새 승객 위치"),
      "confirmed completion clears the prior UI request without restarting RViz");
    pickup->click();pickup_pub->publish(a);pump();
    dropoff->click();dropoff_pub->publish(b);pump();
    dropoff->click();dropoff_pub->publish(d);pump();
    check(call->isEnabled(),"new P→A→D request can be prepared after completion");
    call->click();pump();
    check(requests.size()==5,"second mission request publishes in the same RViz session");
    const auto next_payload=QJsonDocument::fromJson(QByteArray::fromStdString(requests.back().data)).object();
    check(next_payload["schema_version"].toInt()==2 &&
          next_payload["waypoints"].toArray().size()==1 &&
          next_payload["waypoints"].toArray()[0].toObject()["x"].toDouble()==40. &&
          next_payload["dropoff"].toObject()["x"].toDouble()==80. &&
          next_payload["request_id"]!=four_payload["request_id"],
          "second mission gets a fresh ID and only its own waypoint list");
    enabled->setChecked(false);check(!pickup->isEnabled(),"OFF disables editing");
    check(legacy_inputs==0,"no Start or Goal publications");
    check(releases>0,"selection tool released");
    ui.grab().save("/tmp/passenger-ui-phase2-widget.png");
    std::cout<<"PASS "<<checks<<" Qt/ROS assertions; no route/control/actor requests\n";
  } catch (const std::exception & e) {
    std::cerr<<"FAIL after "<<checks<<": "<<e.what()<<"\n";rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
