#pragma once
// V4.8: bounded sparse, projective signed-distance fusion. Each exposure
// contributes at most one weighted observation regardless of the two eyes.
#include "hybrid_fusion.h"
#include <unordered_map>
#include <unordered_set>
#include <fstream>
#include <stdexcept>
#include <cstdio>
#include <chrono>
#include <string>
namespace tsdf {
using hybrid::V;
constexpr float spacing=.02f, truncation=.06f;
constexpr size_t maxSeeds=750000,maxNodes=3000000,maxVertices=1200000,maxFaces=2200000;
using Seeds=std::unordered_set<uint64_t>;
struct Grid {int x,y,z;};
inline Grid unpack(uint64_t k){
 auto signed21=[](uint64_t n){int i=int(n&2097151);return i>=1048576?i-2097152:i;};
 return {signed21(k>>42),signed21(k>>21),signed21(k)};
}
inline uint64_t key(Grid g){return hybrid::key(g.x,g.y,g.z);}
inline bool addSeed(Seeds& s,V p){
 if(!hybrid::finite(p)||std::abs(p.x)>100||std::abs(p.y)>100||std::abs(p.z)>100)return true;
 auto k=hybrid::key(p,spacing);
 if(s.count(k))return true;
 if(s.size()>=maxSeeds)return false;
 s.insert(k);return true;
}
inline V location(Grid g){return {g.x*spacing,g.y*spacing,g.z*spacing};}
inline V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
struct Observation {float sdf=0,weight=0;bool free=false;};
// Depth is axial; use bilinear samples only on consistent, confident surfaces.
// Reject discontinuities instead of blending foreground and background.
struct Projection {
 const hybrid::View* v;
 float ix=0,iy=0;bool valid=false;
 explicit Projection(const hybrid::View& view):v(&view){
  valid=v->width>2&&v->height>2&&v->right>v->l&&v->up>v->down&&
    v->depth.size()==size_t(v->width)*v->height&&
    (v->confidence.empty()||v->confidence.size()==v->depth.size());
  if(valid){ix=v->width/(v->right-v->l);iy=v->height/(v->down-v->up);}
 }
 Observation sample(V p)const{
  if(!valid)return {};
  V q=p-v->origin;
  const auto& r=v->r;
  float x=q.x*r[0]+q.y*r[3]+q.z*r[6], y=q.x*r[1]+q.y*r[4]+q.z*r[7], z=-(q.x*r[2]+q.y*r[5]+q.z*r[8]);
  if(!(z>=.1f&&z<=6.f))return {};
  float px=(x/z-v->l)*ix-.5f,py=(y/z-v->up)*iy-.5f;
  if(!(px>=0&&py>=0&&px<v->width-1&&py<v->height-1))return {};
  int u=int(px),w=int(py);size_t i=size_t(w)*v->width+u;
  size_t ids[4]={i,i+1,i+size_t(v->width),i+size_t(v->width)+1};
  float d[4],conf[4],lo=INFINITY,hi=-INFINITY;
  for(int j=0;j<4;j++){
   d[j]=v->depth[ids[j]];conf[j]=v->confidence.empty()?255.f:float(v->confidence[ids[j]]);
   if(!(d[j]>=.1f&&d[j]<=6.f&&conf[j]>=128))return {};
   lo=std::min(lo,d[j]);hi=std::max(hi,d[j]);
  }
  if(hi-lo>std::max(.045f,.018f*z))return {};
  float fx=px-u,fy=py-w,b[4]={(1-fx)*(1-fy),fx*(1-fy),(1-fx)*fy,fx*fy};
  float delta=-z,weight=0;
  for(int j=0;j<4;j++){delta+=b[j]*d[j];weight+=b[j]*conf[j]/255.f;}
  if(delta>truncation)return {0,0,true};  // observed free space beyond band
  if(delta < -truncation)return {};      // surface occludes lattice node
  return {delta,weight,false};
 }
};
struct Value {float sdf=0;uint8_t support=0,conflict=0;bool valid=false;};
inline Value integrate(V p,const std::vector<std::array<Projection,2>>& views){
 float sum=0,sq=0,weight=0;unsigned n=0,free=0;
 for(const auto& pair:views){
  auto a=pair[0].sample(p),b=pair[1].sample(p);
  // Opposing eyes from the same exposure never give independent votes.
  if(a.weight&&b.weight){
   if(std::abs(a.sdf-b.sdf)>.035f)continue;
   a.sdf=(a.sdf*a.weight+b.sdf*b.weight)/(a.weight+b.weight);
   a.weight=std::max(a.weight,b.weight);
  }else if(b.weight)a=b;
  else if(!a.weight){if(a.free||b.free)++free;continue;}
  // A single contradictory eye can be an occlusion boundary; require
  // repeated temporal evidence before suppressing the node.
  sum+=a.sdf*a.weight;sq+=a.sdf*a.sdf*a.weight;weight+=a.weight;++n;
 }
 Value result;result.support=uint8_t(std::min(n,255u));result.conflict=uint8_t(std::min(free,255u));
 if(n<2||free>=n||weight<=0)return result;
 result.sdf=sum/weight;
 float variance=std::max(0.f,sq/weight-result.sdf*result.sdf);
 result.valid=variance<=.028f*.028f;
 // Avoid exact-zero degeneracies in shared-edge extraction.
 if(std::abs(result.sdf)<1e-6f)result.sdf=result.sdf<0?-1e-6f:1e-6f;
 return result;
}
struct Surface {
 std::vector<V> vertices;
 std::vector<std::array<uint32_t,3>> faces;
 size_t candidateNodes=0,validNodes=0;
};
struct Cancelled:std::runtime_error{Cancelled():std::runtime_error("TSDF cancelled"){}};
template<typename Stop> Surface reconstruct(const Seeds& seeds,const std::vector<hybrid::Pair>& pairs,Stop stop){
 Surface out;
 if(seeds.empty()||pairs.size()<2)return out;
 if(seeds.size()>maxSeeds)throw std::runtime_error("TSDF seed budget exceeded");
 // Sparse narrow-band support around V4.7 accepted measured depth cells.
 // No nodes are seeded by gold mesh-fill samples.
 std::unordered_map<uint64_t,uint32_t> lookup;
 std::vector<uint64_t> nodes;
 lookup.reserve(std::min(maxNodes,seeds.size()*8));nodes.reserve(std::min(maxNodes,seeds.size()*8));
 size_t count=0;
 for(uint64_t seed:seeds){
  if((++count&1023)==0&&stop())throw Cancelled();
  auto g=unpack(seed);
  for(int z=-1;z<=2;z++)for(int y=-1;y<=2;y++)for(int x=-1;x<=2;x++){
   uint64_t k=key({g.x+x,g.y+y,g.z+z});
   if(lookup.count(k))continue;
   if(nodes.size()>=maxNodes)throw std::runtime_error("TSDF lattice budget exceeded; V4.7 exports preserved");
   lookup.emplace(k,uint32_t(nodes.size()));nodes.push_back(k);
  }
 }
 out.candidateNodes=nodes.size();
 std::vector<std::array<Projection,2>> views;views.reserve(pairs.size());
 for(auto& pair:pairs)views.push_back({Projection(pair.eyes[0]),Projection(pair.eyes[1])});
 std::vector<Value> values(nodes.size());
 for(size_t i=0;i<nodes.size();i++){
  if((i&4095)==0&&stop())throw Cancelled();
  values[i]=integrate(location(unpack(nodes[i])),views);
  out.validNodes+=values[i].valid;
 }
 // Global shared-edge index. Fixed six-tetrahedron subdivision is consistent
 // across neighboring cells. Do not triangulate through unobserved nodes.
 std::unordered_map<uint64_t,uint32_t> edges;
 edges.reserve(std::min(maxVertices,out.validNodes));
 auto edge=[&](uint32_t a,uint32_t b){
  if(a>b)std::swap(a,b);
  uint64_t k=(uint64_t(a)<<32)|b;
  auto it=edges.find(k);if(it!=edges.end())return it->second;
  if(out.vertices.size()>=maxVertices)throw std::runtime_error("TSDF vertex budget exceeded");
  float f=values[a].sdf/(values[a].sdf-values[b].sdf);
  V p=location(unpack(nodes[a])),q=location(unpack(nodes[b]));
  uint32_t id=uint32_t(out.vertices.size());out.vertices.push_back(p+(q-p)*f);edges.emplace(k,id);return id;
 };
 auto face=[&](uint32_t a,uint32_t b,uint32_t c,V toward){
  V n=cross(out.vertices[b]-out.vertices[a],out.vertices[c]-out.vertices[a]);
  // Retain very small but non-degenerate triangles for shared-edge continuity.
  if(hybrid::norm2(n)<1e-24f)return;
  if(hybrid::dot(n,toward)<0)std::swap(b,c);
  if(out.faces.size()>=maxFaces)throw std::runtime_error("TSDF triangle budget exceeded");
  out.faces.push_back({a,b,c});
 };
 const int tet[6][4]={{0,1,3,7},{0,3,2,7},{0,2,6,7},{0,6,4,7},{0,4,5,7},{0,5,1,7}};
 for(uint32_t i=0;i<nodes.size();i++){
  if((i&4095)==0&&stop())throw Cancelled();
  if(!values[i].valid)continue; // common corner of all tetrahedra
  auto g=unpack(nodes[i]);uint32_t ids[8];ids[0]=i;
  for(int j=1;j<8;j++){
   auto it=lookup.find(key({g.x+(j&1),g.y+((j>>1)&1),g.z+((j>>2)&1)}));
   ids[j]=(it!=lookup.end()&&values[it->second].valid)?it->second:UINT32_MAX;
  }
  if(ids[7]==UINT32_MAX)continue;
  for(auto& t:tet){
   uint32_t pos[4],neg[4];int np=0,nn=0;V cp{},cn{};bool all=true;
   for(int j:t){
    uint32_t id=ids[j];if(id==UINT32_MAX){all=false;break;}
    V p=location(unpack(nodes[id]));
    if(values[id].sdf>0){pos[np++]=id;cp=cp+p;}else{neg[nn++]=id;cn=cn+p;}
   }
   if(!all||np==0||nn==0)continue;
   V toward=cp*(1.f/np)-cn*(1.f/nn);
   if(np==1)face(edge(pos[0],neg[0]),edge(pos[0],neg[1]),edge(pos[0],neg[2]),toward);
   else if(nn==1)face(edge(neg[0],pos[0]),edge(neg[0],pos[1]),edge(neg[0],pos[2]),toward);
   else{
    auto a=edge(pos[0],neg[0]),b=edge(pos[0],neg[1]),c=edge(pos[1],neg[1]),d=edge(pos[1],neg[0]);
    face(a,b,c,toward);face(a,c,d,toward);
   }
  }
 }
 return out;
}
inline void writePly(const std::string& path,const Surface& s,bool mesh){
 const auto tmp=path+".tmp";
 std::ofstream o(tmp,std::ios::binary|std::ios::trunc);
 o<<"ply\nformat binary_little_endian 1.0\ncomment V4.8 depth-derived TSDF zero crossings; LOCAL metres; not independent sensor points\n"
  <<"element vertex "<<s.vertices.size()<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n";
 if(mesh)o<<"element face "<<s.faces.size()<<"\nproperty list uchar int vertex_indices\n";
 o<<"end_header\n";
 for(V p:s.vertices){float xyz[]={p.x,p.y,p.z};uint8_t rgb[]={65,210,235};o.write(reinterpret_cast<const char*>(xyz),12);o.write(reinterpret_cast<const char*>(rgb),3);}
 if(mesh)for(auto f:s.faces){o.put(char(3));o.write(reinterpret_cast<const char*>(f.data()),12);}
 o.close();
 if(!o||std::rename(tmp.c_str(),path.c_str())!=0){std::remove(tmp.c_str());throw std::runtime_error("TSDF PLY write failed");}
}
}
