#pragma once
// V4.9: preserve depth surfaces and recover native gaps conservatively.
// All geometry stays in the shared LOCAL space. No plane snapping or invented closure.
#include "tsdf_fusion.h"
#include <unordered_map>
namespace room {
using hybrid::V;
constexpr float overlap=.07f;
constexpr size_t maxCombinedVertices=2000000,maxCombinedFaces=3000000;
struct NativeMesh {
 std::vector<V> vertices;
 std::vector<uint8_t> labels;
 std::vector<std::array<uint32_t,3>> faces;
};
struct Surface {
 std::vector<V> vertices;
 std::vector<std::array<uint32_t,3>> faces;
 std::vector<uint8_t> source,semantic; // 0 = TSDF, 1 = native fallback; labels 0=unknown
 size_t depthVertices=0,depthFaces=0,nativeFaces=0,overlapRejected=0,conflictRejected=0,degenerate=0,split=0;
 double detailArea=0,nativeArea=0;
};
inline double area(V a,V b,V c){return .5*std::sqrt(double(hybrid::norm2(tsdf::cross(b-a,c-a))));}
inline bool conflicts(V p,const std::vector<hybrid::Pair>& pairs){
 auto v=hybrid::count(p,pairs);return v.conflict>=2&&v.conflict>v.support;
}
template<typename Stop> Surface combine(const tsdf::Surface& depth,const NativeMesh& native,const std::vector<hybrid::Pair>& pairs,Stop stop){
 if(depth.vertices.size()>maxCombinedVertices||depth.faces.size()>maxCombinedFaces)throw std::runtime_error("Combined depth budget exceeded");
 if(native.labels.size()!=native.vertices.size())throw std::runtime_error("Native label count mismatch");
 Surface out;
 out.vertices=depth.vertices;out.faces=depth.faces;out.source.assign(out.vertices.size(),0);out.semantic.assign(out.vertices.size(),0);
 out.depthVertices=depth.vertices.size();out.depthFaces=depth.faces.size();
 std::vector<hybrid::Tri> tris;tris.reserve(depth.faces.size());
 for(const auto& f:depth.faces){
  for(auto i:f)if(i>=depth.vertices.size())throw std::runtime_error("Invalid depth face");
  auto a=depth.vertices[f[0]],b=depth.vertices[f[1]],c=depth.vertices[f[2]];
  tris.push_back({a,b,c,0});out.detailArea+=area(a,b,c);
 }
 hybrid::MeshIndex index(tris);
 // Native original vertices and shared edge midpoints are reused by index.
 // Split partially overlapping triangles only once, to avoid large seam holes.
 std::vector<uint32_t> nativeMap(native.vertices.size(),UINT32_MAX);
 std::unordered_map<uint64_t,uint32_t> midMap;
 struct Corner {V p;uint8_t label;uint32_t a,b;};
 auto corner=[&](uint32_t i)->Corner{
  if(i>=native.vertices.size())throw std::runtime_error("Invalid native face");
  return {native.vertices[i],native.labels[i],i,i};
 };
 auto mid=[](Corner a,Corner b)->Corner{return {(a.p+b.p)*.5f,uint8_t(a.label==b.label?a.label:0),std::min(a.a,b.a),std::max(a.a,b.a)};};
 auto add=[&](const Corner& a){
  uint64_t k=(uint64_t(a.a)<<32)|a.b;
  if(a.a==a.b&&nativeMap[a.a]!=UINT32_MAX)return nativeMap[a.a];
  if(a.a!=a.b){auto it=midMap.find(k);if(it!=midMap.end())return it->second;}
  if(out.vertices.size()>=maxCombinedVertices)throw std::runtime_error("Combined vertex budget exceeded");
  uint32_t id=uint32_t(out.vertices.size());
  out.vertices.push_back(a.p);out.source.push_back(1);out.semantic.push_back(a.label<=4?a.label:0);
  if(a.a==a.b)nativeMap[a.a]=id;else midMap.emplace(k,id);
  return id;
 };
 auto coverage=[&](const std::array<Corner,3>& c){
  unsigned n=0;for(auto a:c)n+=index.within(a.p,overlap);
  n+=index.within((c[0].p+c[1].p+c[2].p)*(1.f/3),overlap);
  return n;
 };
 auto keep=[&](const std::array<Corner,3>& c){
  V center=(c[0].p+c[1].p+c[2].p)*(1.f/3);
  if(conflicts(center,pairs)||conflicts(c[0].p,pairs)||conflicts(c[1].p,pairs)||conflicts(c[2].p,pairs)){++out.conflictRejected;return;}
  double ar=area(c[0].p,c[1].p,c[2].p);if(!(ar>1e-10)){++out.degenerate;return;}
  if(out.faces.size()>=maxCombinedFaces)throw std::runtime_error("Combined face budget exceeded");
  out.faces.push_back({add(c[0]),add(c[1]),add(c[2])});++out.nativeFaces;out.nativeArea+=ar;
 };
 size_t i=0;
 for(const auto& f:native.faces){
  if((i++&1023)==0&&stop())throw tsdf::Cancelled();
  std::array<Corner,3> c={corner(f[0]),corner(f[1]),corner(f[2])};
  if(!hybrid::finite(c[0].p)||!hybrid::finite(c[1].p)||!hybrid::finite(c[2].p)||!(area(c[0].p,c[1].p,c[2].p)>1e-10)){++out.degenerate;continue;}
  unsigned n=coverage(c);
  if(n==0){keep(c);continue;}
  if(n==4){++out.overlapRejected;continue;}
  ++out.split;
  auto a=mid(c[0],c[1]),b=mid(c[1],c[2]),d=mid(c[2],c[0]);
  for(const std::array<Corner,3>& child:{std::array<Corner,3>{c[0],a,d},{a,c[1],b},{d,b,c[2]},{a,b,d}}){
   if(coverage(child))++out.overlapRejected;else keep(child);
  }
 }
 return out;
}
// Blue low, red high. Robust bounds from percentiles; height is LOCAL Y,
// not independently verified elevation above the floor.
inline std::array<uint8_t,3> heightColor(float y,float lo,float hi){
 constexpr std::array<std::array<float,3>,8> ramp={{{48,18,85},{44,84,198},{31,170,250},{29,221,165},{150,238,62},{249,202,47},{240,95,22},{175,18,13}}};
 float t=std::clamp((y-lo)/std::max(.01f,hi-lo),0.f,1.f)*7.f;
 int i=std::min(6,int(t));float u=t-i;std::array<uint8_t,3> c{};
 for(int j=0;j<3;j++)c[j]=uint8_t(std::lround(ramp[i][j]*(1-u)+ramp[i+1][j]*u));
 return c;
}
inline std::pair<float,float> heightBounds(const Surface& s){
 std::vector<float> y;y.reserve(s.vertices.size());
 for(V p:s.vertices)if(hybrid::finite(p))y.push_back(p.y);
 if(y.empty())return {0,1};
 size_t a=(y.size()-1)/200,b=(y.size()-1)*199/200;
 std::nth_element(y.begin(),y.begin()+a,y.end());float lo=y[a];
 std::nth_element(y.begin(),y.begin()+b,y.end());return {lo,std::max(lo+.01f,y[b])};
}
enum class ColorMode {Height,Source,Semantic};
inline const char* modeName(ColorMode m){return m==ColorMode::Height?"LOCAL Y height, blue low red high":m==ColorMode::Source?"cyan depth fusion, gold native gap fill":"native labels only; gray unlabeled depth";}
inline std::array<uint8_t,3> color(const Surface& s,size_t i,ColorMode mode,float lo,float hi){
 if(mode==ColorMode::Height)return heightColor(s.vertices[i].y,lo,hi);
 if(mode==ColorMode::Source)return s.source[i]?std::array<uint8_t,3>{235,175,70}:std::array<uint8_t,3>{65,210,235};
 constexpr std::array<std::array<uint8_t,3>,5> semantic={{{155,155,155},{70,180,90},{210,180,90},{80,145,230},{226,128,68}}};
 return semantic[s.semantic[i]<5?s.semantic[i]:0];
}
inline void write(const std::string& path,const Surface& s,ColorMode mode,std::pair<float,float> bounds){
 const auto tmp=path+".tmp";std::ofstream o(tmp,std::ios::binary|std::ios::trunc);
 o<<"ply\nformat binary_little_endian 1.0\ncomment V4.9 combined depth and native triangles; "<<modeName(mode)
  <<"\ncomment LOCAL metres; separate sources; not stitched or watertight; RGB not camera colors\n"
  <<"comment height min/max "<<bounds.first<<" "<<bounds.second<<"\n"
  <<"element vertex "<<s.vertices.size()<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
  <<"element face "<<s.faces.size()<<"\nproperty list uchar int vertex_indices\nend_header\n";
 for(size_t i=0;i<s.vertices.size();i++){
  auto p=s.vertices[i];float xyz[]={p.x,p.y,p.z};auto c=color(s,i,mode,bounds.first,bounds.second);
  o.write(reinterpret_cast<const char*>(xyz),12);o.write(reinterpret_cast<const char*>(c.data()),3);
 }
 for(auto f:s.faces){o.put(char(3));o.write(reinterpret_cast<const char*>(f.data()),12);}
 o.close();if(!o||std::rename(tmp.c_str(),path.c_str())!=0){std::remove(tmp.c_str());throw std::runtime_error("Combined PLY write failed");}
}
}
