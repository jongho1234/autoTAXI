// Read-only Passenger geometry adapter. Reuse installed Autoware parser/MapBin decoder.
#include <autoware/map_loader/lanelet2_map_loader_node.hpp>
#include <autoware_lanelet2_extension/utility/message_conversion.hpp>
#include <autoware_map_msgs/msg/map_projector_info.hpp>
#include <lanelet2_io/Io.h>
#include <rclcpp/rclcpp.hpp>
#include <nlohmann/json.hpp>
#include <iostream>
#include <thread>
using Json=nlohmann::json;
Json geometry(const lanelet::LaneletMapPtr &map){
 Json j={{"points",Json::object()},{"lanelets",Json::object()}};
 for(const auto &p:map->pointLayer)j["points"][std::to_string(p.id())]={p.x(),p.y(),p.z()};
 for(const auto &l:map->laneletLayer){
  Json left=Json::array(),right=Json::array(),polygon=Json::array();
  for(const auto&p:l.leftBound())left.push_back(p.id());
  for(const auto&p:l.rightBound())right.push_back(p.id());
  for(const auto&p:l.polygon3d())polygon.push_back({p.x(),p.y(),p.z()});
  j["lanelets"][std::to_string(l.id())]={{"subtype",l.attributeOr("subtype",std::string(""))},{"left",left},{"right",right},{"polygon",polygon}};
 }return j;
}
int main(int argc,char **argv){try{
 if(argc==3&&std::string(argv[1])=="--local-osm"){

  // Exact installed loader entry point; no node, publishers, or map replacement.
  autoware_map_msgs::msg::MapProjectorInfo info;info.projector_type="Local";
  auto map=autoware::map_loader::Lanelet2MapLoaderNode::load_map(argv[2],info);
  auto j=geometry(map);j["source"]="AUTOWARE_LOCAL_MAP_LOADER";j["projector_type"]="Local";std::cout<<j.dump()<<std::endl;return 0;
 }
 if(argc!=2||std::string(argv[1])!="--live-mapbin")throw std::runtime_error("--local-osm PATH or --live-mapbin required");
 rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("passenger_readonly_map_geometry");
 autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr msg;autoware_map_msgs::msg::MapProjectorInfo::ConstSharedPtr info;
 auto q=rclcpp::QoS(1).reliable().transient_local();
 auto sub=node->create_subscription<autoware_map_msgs::msg::LaneletMapBin>("/map/vector_map",q,[&](autoware_map_msgs::msg::LaneletMapBin::ConstSharedPtr m){msg=m;});
 auto proj=node->create_subscription<autoware_map_msgs::msg::MapProjectorInfo>("/map/map_projector_info",q,[&](autoware_map_msgs::msg::MapProjectorInfo::ConstSharedPtr m){info=m;});
 auto end=std::chrono::steady_clock::now()+std::chrono::seconds(10);
 while((!msg||!info)&&std::chrono::steady_clock::now()<end){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(20));}
 if(!msg||!info)throw std::runtime_error("LIVE_MAPBIN_AND_PROJECTOR_REQUIRED");
 auto map=std::make_shared<lanelet::LaneletMap>();lanelet::utils::conversion::fromBinMsg(*msg,map);
 auto j=geometry(map);j["source"]="LIVE_AUTOWARE_MAPBIN";j["frame_id"]=msg->header.frame_id;j["stamp"]={msg->header.stamp.sec,msg->header.stamp.nanosec};j["data_bytes"]=msg->data.size();
 j["projector_type"]=info->projector_type;j["origin"]={info->map_origin.latitude,info->map_origin.longitude,info->map_origin.altitude};j["scale_factor"]=info->scale_factor;j["vertical_datum"]=info->vertical_datum;
 std::cout<<j.dump()<<std::endl;rclcpp::shutdown();return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 2;}}
