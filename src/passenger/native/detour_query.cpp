// Passenger-only read-only query of CARLA MSET/Detour navigation data.
// Does not link CARLA RPC, create agents, or mutate the running simulator.
#include "DetourNavMesh.h"
#include "DetourNavMeshQuery.h"
#include "DetourAlloc.h"
#include <vector>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <memory>
#pragma pack(push,1)
struct SetHeader { int magic,version,tiles; dtNavMeshParams params; };
struct TileHeader { dtTileRef ref; int size; };
#pragma pack(pop)
static_assert(sizeof(SetHeader)==40 && sizeof(TileHeader)==8,"CARLA32bit MSET required");
static void point(const float* p) { std::cout<<'['<<p[0]<<','<<p[2]<<','<<p[1]<<']'; }
static int result(const char* code) { std::cout<<"{\"schema_version\":1,\"status\":\""<<code<<"\"}\n"; return 0; }
int main(int argc,char** argv) {
 try {
  if(argc!=3 && argc!=9)throw std::runtime_error("ARGUMENTS");
  std::ifstream in(argv[1],std::ios::binary);if(!in)throw std::runtime_error("MESH_UNAVAILABLE");
  std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(in)),{});
  if(bytes.size()<sizeof(SetHeader)||bytes.size()>32000000)throw std::runtime_error("MESH_SIZE");
  SetHeader h;std::memcpy(&h,bytes.data(),sizeof(h));
  if(h.magic!=0x4d534554||h.version!=1||h.tiles<1||h.tiles>4096)throw std::runtime_error("MSET_FORMAT");
  auto mesh=std::unique_ptr<dtNavMesh,void(*)(dtNavMesh*)>(dtAllocNavMesh(),dtFreeNavMesh);
  if(!mesh||dtStatusFailed(mesh->init(&h.params)))throw std::runtime_error("MESH_INIT");
  size_t offset=sizeof(h);
  for(int i=0;i<h.tiles;i++){
   if(offset+sizeof(TileHeader)>bytes.size())throw std::runtime_error("TILE_HEADER");
   TileHeader th;std::memcpy(&th,bytes.data()+offset,sizeof(th));offset+=sizeof(th);
   if(!th.ref||th.size<=0||offset+th.size>bytes.size())throw std::runtime_error("TILE_BOUNDS");
   auto* data=static_cast<unsigned char*>(dtAlloc(th.size,DT_ALLOC_PERM));if(!data)throw std::runtime_error("ALLOC");
   std::memcpy(data,bytes.data()+offset,th.size);offset+=th.size;
   if(dtStatusFailed(mesh->addTile(data,th.size,DT_TILE_FREE_DATA,th.ref,nullptr))){dtFree(data);throw std::runtime_error("TILE_VERSION_OR_REF");}
  }
  if(offset!=bytes.size())throw std::runtime_error("MSET_TRAILING_DATA");
  dtNavMeshQuery query;if(dtStatusFailed(query.init(mesh.get(),32768)))throw std::runtime_error("QUERY_INIT");
  dtQueryFilter filter;filter.setIncludeFlags(0x02|0x10);filter.setExcludeFlags(0x01|0x04|0x08);
  std::cout<<std::setprecision(10);
  if(std::string(argv[2])=="catalog"){
   std::cout<<"{\"schema_version\":1,\"status\":\"CATALOG\",\"samples_carla\":[";bool first=true;
   for(int ti=0;ti<mesh->getMaxTiles();ti++){
    const auto* tile=static_cast<const dtNavMesh*>(mesh.get())->getTile(ti);if(!tile||!tile->header)continue;
    for(int pi=0;pi<tile->header->polyCount;pi++){
     const auto& poly=tile->polys[pi];if(poly.getType()!=DT_POLYTYPE_GROUND||!(poly.flags&0x12)||(poly.flags&0x0d)||(poly.getArea()!=1&&poly.getArea()!=4))continue;
     float p[3]={};for(int j=0;j<poly.vertCount;j++)for(int k=0;k<3;k++)p[k]+=tile->verts[3*poly.verts[j]+k]/poly.vertCount;
     dtPolyRef ref=mesh->getPolyRefBase(tile)|static_cast<dtPolyRef>(pi);float height;
     if(dtStatusSucceed(query.getPolyHeight(ref,p,&height)))p[1]=height;
     if(!first)std::cout<<',';first=false;point(p);
    }
   }
   std::cout<<"]}\n";return 0;
  }
  if(std::string(argv[2])!="route"||argc!=9)throw std::runtime_error("MODE");
  float from[3],to[3];double values[6];for(int i=0;i<6;i++){values[i]=std::stod(argv[i+3]);if(!std::isfinite(values[i]))throw std::runtime_error("NONFINITE_ENDPOINT");}
  // Same axis conversion as CARLA Navigation::GetPath: CARLA(x,y,z)->(x,z,y).
  from[0]=values[0];from[1]=values[2];from[2]=values[1];to[0]=values[3];to[1]=values[5];to[2]=values[4];
  for(float v:from)if(!std::isfinite(v))throw std::runtime_error("ENDPOINT_FLOAT_OVERFLOW");
  for(float v:to)if(!std::isfinite(v))throw std::runtime_error("ENDPOINT_FLOAT_OVERFLOW");
  float ext[3]={2,4,2},start[3],goal[3];dtPolyRef sr=0,gr=0;
  if(dtStatusFailed(query.findNearestPoly(from,ext,&filter,&sr,start))||!sr||dtStatusFailed(query.findNearestPoly(to,ext,&filter,&gr,goal))||!gr)return result("ENDPOINT_UNCONFIRMED");
  constexpr int CAP=4096;std::vector<dtPolyRef> path(CAP);int count=0;
  auto status=query.findPath(sr,gr,start,goal,&filter,path.data(),&count,CAP);
  if(dtStatusFailed(status)||dtStatusDetail(status,DT_OUT_OF_NODES)||dtStatusDetail(status,DT_BUFFER_TOO_SMALL))return result("SEARCH_INCOMPLETE");
  if(!count||path[count-1]!=gr||dtStatusDetail(status,DT_PARTIAL_RESULT))return result("NO_CONNECTED_PATH");
  for(int i=0;i<count;i++){
   const dtMeshTile* tile;const dtPoly* poly;if(dtStatusFailed(mesh->getTileAndPolyByRef(path[i],&tile,&poly)))throw std::runtime_error("POLY_REF");
   if(poly->getType()!=DT_POLYTYPE_GROUND||(poly->getArea()!=1&&poly->getArea()!=4)||(poly->flags&0x0d))return result("CROSSING_OR_OFFMESH_UNCONFIRMED");
  }
  std::vector<float> straight(CAP*3);std::vector<unsigned char> flags(CAP);std::vector<dtPolyRef> refs(CAP);int n=0;
  status=query.findStraightPath(start,goal,path.data(),count,straight.data(),flags.data(),refs.data(),&n,CAP,DT_STRAIGHTPATH_ALL_CROSSINGS);
  if(dtStatusFailed(status)||dtStatusDetail(status,DT_BUFFER_TOO_SMALL)||n<1)return result("STRAIGHT_PATH_INCOMPLETE");
  std::cout<<"{\"schema_version\":1,\"status\":\"FULL_ROUTE\",\"source\":\"CARLA_DETOUR_MSET_READ_ONLY\",\"resolved_start_carla\":";point(start);
  std::cout<<",\"resolved_goal_carla\":";point(goal);std::cout<<",\"polyline_carla\":[";
  for(int i=0;i<n;i++){if(i)std::cout<<',';point(straight.data()+3*i);}std::cout<<"],\"poly_refs\":[";
  for(int i=0;i<count;i++){if(i)std::cout<<',';std::cout<<path[i];}std::cout<<"],\"areas\":[";
  for(int i=0;i<count;i++){const dtMeshTile* t;const dtPoly* p;mesh->getTileAndPolyByRef(path[i],&t,&p);if(i)std::cout<<',';std::cout<<int(p->getArea());}
  std::cout<<"],\"offmesh\":false,\"crossings_allowed\":false,\"dynamic_obstacles_checked\":false}\n";return 0;
 } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return result("QUERY_UNCONFIRMED");}
}
