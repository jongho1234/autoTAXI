// Use the installed Autoware RouteHandler and actual /map/vector_map.
// This helper constructs candidates; it never calls a route service.
#include <set>
#include <autoware/lanelet2_utils/topology.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <autoware/route_handler/route_handler.hpp>
#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <lanelet2_routing/RoutingGraph.h>
#include <std_msgs/msg/string.hpp>

int main(int argc, char ** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("dynamic_route_segments");
  autoware::route_handler::RouteHandler handler;
  auto pub=node->create_publisher<std_msgs::msg::String>(
    "/experimental/dynamic_routing/segment_response",rclcpp::QoS(1).transient_local());
  auto map=node->create_subscription<autoware_map_msgs::msg::LaneletMapBin>(
    "/map/vector_map",rclcpp::QoS(1).transient_local(),
    [&](autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg) {
      handler.setMap(*msg);
      std_msgs::msg::String ready; ready.data="{\"helper_ready\":true}"; pub->publish(ready);
    });
  auto request=node->create_subscription<std_msgs::msg::String>(
    "/experimental/dynamic_routing/segment_request",rclcpp::QoS(1).transient_local(),
    [&](std_msgs::msg::String::ConstSharedPtr msg) {
      auto input=QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
      QJsonObject output; output["token"]=input["token"];
      try {
        if (!handler.isMapMsgReady()) throw std::runtime_error("Autoware map not received");
        auto routing=handler.getRoutingGraphPtr();
        auto lane_map=handler.getLaneletMapPtr();
        // Read-only audit of the map actually received by installed Autoware.
        // A disk-map test alone cannot establish live planner connectivity.
        if (input["audit"].toBool()) {
          QJsonArray ids, edges;
          for (const auto & lane : lane_map->laneletLayer) {
            if (lane.attributeOr("subtype", std::string("")) != "road") continue;
            ids.append(static_cast<double>(lane.id()));
            auto add=[&](const lanelet::ConstLanelet & target, const char * relation) {
              QJsonObject edge;
              edge["source"]=static_cast<double>(lane.id());
              edge["target"]=static_cast<double>(target.id());
              edge["relation"]=relation;
              edges.append(edge);
            };
            for (const auto & next : routing->following(lane)) add(next,"following");
            if (auto left=routing->left(lane)) add(*left,"left");
            if (auto right=routing->right(lane)) add(*right,"right");
          }
          output["lanelets"]=ids; output["connections"]=edges;
        } else if (input.contains("checkpoints")) {
          // Read-only verification through the installed planner API. This
          // RouteHandler belongs only to this helper; no live Route is set.
          const auto checkpoints=input["checkpoints"].toArray();
          if (checkpoints.size()!=2) throw std::runtime_error("Two checkpoints required");
          auto pose=[](const QJsonValue & value) {
            const auto p=value.toObject();
            geometry_msgs::msg::Pose out;
            out.position.x=p["x"].toDouble(); out.position.y=p["y"].toDouble();
            out.position.z=p["z"].toDouble();
            const double yaw=p["yaw"].toDouble();
            out.orientation.z=std::sin(yaw/2); out.orientation.w=std::cos(yaw/2);
            return out;
          };
          lanelet::ConstLanelets path;
          const bool planned=handler.planPathLaneletsBetweenCheckpoints(
            pose(checkpoints[0]),pose(checkpoints[1]),&path);
          output["planned"]=planned;
          QJsonArray ids;
          for (const auto & lane:path) ids.append(static_cast<double>(lane.id()));
          output["path_lanelets"]=ids;
          if (planned) {
            handler.setRouteLanelets(path);
            output["segment_count"]=static_cast<int>(handler.createMapSegments(path).size());
          }
        } else {
        std::set<lanelet::Id> blocked, visited;
        for (auto value : input["blocked"].toArray()) blocked.insert(value.toVariant().toLongLong());
        lanelet::ConstLanelets lanes;
        for (auto value : input["lanelets"].toArray()) {
          auto id=value.toVariant().toLongLong();
          if (blocked.count(id) || !visited.insert(id).second)
            throw std::runtime_error("Blocked or repeated lanelet");
          auto lane=lane_map->laneletLayer.get(id);
          if (!lanes.empty()) {
            auto relation=routing->routingRelation(lanes.back(),lane);
            if (!relation || (*relation!=lanelet::routing::RelationType::Successor &&
                *relation!=lanelet::routing::RelationType::Left &&
                *relation!=lanelet::routing::RelationType::Right))
              throw std::runtime_error("Candidate connection absent from Autoware RoutingGraph");
          }
          lanes.push_back(lane);
        }
        if (lanes.empty()) throw std::runtime_error("Empty path");
        const auto terminal = autoware::experimental::lanelet2_utils::all_neighbor_lanelets(lanes.back(),routing);
        bool entered=false, left=false;
        for (const auto & lane : lanes) {
          const bool inside=std::any_of(terminal.begin(),terminal.end(),[&](const auto & t){return t.id()==lane.id();});
          if (inside && left) throw std::runtime_error("AUTOWARE_TERMINAL_CORRIDOR_REENTRY");
          if (inside) entered=true; else if (entered) left=true;
        }
        handler.setRouteLanelets(lanes);
        auto segments=handler.createMapSegments(lanes);
        // Exclude blocked neighboring lanes from the published driving corridor.
        for (auto & segment : segments) {
          segment.primitives.erase(std::remove_if(segment.primitives.begin(),segment.primitives.end(),
            [&](const auto & p) { return blocked.count(p.id); }),segment.primitives.end());
          if (blocked.count(segment.preferred_primitive.id)) throw std::runtime_error("Blocked preferred lane");
        }
        if (segments.empty() || handler.isRouteLooped(segments)) throw std::runtime_error("Empty or looped route segments");
        std::set<lanelet::Id> represented;
        for (const auto & segment : segments)
          for (const auto & primitive : segment.primitives) represented.insert(primitive.id);
        for (const auto & lane : lanes)
          if (!represented.count(lane.id()))
            throw std::runtime_error("Candidate lanelet missing from Autoware route corridor");
        QJsonArray result;
        for (const auto & segment : segments) {
          QJsonObject object; object["preferred"]=static_cast<double>(segment.preferred_primitive.id);
          QJsonArray primitives;
          for (const auto & p : segment.primitives) primitives.append(static_cast<double>(p.id));
          object["primitives"]=primitives;
          result.append(object);
        }
        output["segments"]=result;
        }
      } catch (const std::exception & e) { output["error"]=e.what(); }
      std_msgs::msg::String response;
      response.data=QJsonDocument(output).toJson(QJsonDocument::Compact).toStdString();
      pub->publish(response);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
