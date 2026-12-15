#pragma once
// Header-only, platform-independent geometry and consistency tests for V4.7.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>
namespace hybrid {
struct V { float x=0,y=0,z=0; };
inline V operator+(V a,V b){return {a.x+b.x,a.y+b.y,a.z+b.z};}
inline V operator-(V a,V b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline V operator*(V a,float b){return {a.x*b,a.y*b,a.z*b};}
inline float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline float norm2(V a){return dot(a,a);}
inline V minv(V a,V b){return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};}
inline V maxv(V a,V b){return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)};}
inline float axis(V p,int i){return i==0?p.x:i==1?p.y:p.z;}
inline bool finite(V a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
inline float segment2(V p,V a,V b){
 V d=b-a;float s=norm2(d);return norm2(p-(a+d*(s>1e-18f?std::clamp(dot(p-a,d)/s,0.f,1.f):0.f)));
}
struct Tri { V a,b,c; uint8_t semantic=0; };
inline float triangle2(V p,const Tri& t){
 V ab=t.b-t.a,ac=t.c-t.a,ap=p-t.a;
 float aa=dot(ab,ab),bb=dot(ab,ac),cc=dot(ac,ac),det=aa*cc-bb*bb;
 float best=std::min({segment2(p,t.a,t.b),segment2(p,t.b,t.c),segment2(p,t.c,t.a)});
 if(det>1e-18f){
  float v=(cc*dot(ap,ab)-bb*dot(ap,ac))/det,w=(aa*dot(ap,ac)-bb*dot(ap,ab))/det;
  if(v>=0&&w>=0&&v+w<=1)best=std::min(best,norm2(ap-ab*v-ac*w));
 }
 return best;
}
struct Node {V lo,hi;size_t first=0,last=0;int left=-1,right=-1;};
class MeshIndex {
 const std::vector<Tri>& tris;
 std::vector<size_t> order;
 std::vector<Node> nodes;
 int build(size_t f,size_t l){
  V lo{INFINITY,INFINITY,INFINITY},hi{-INFINITY,-INFINITY,-INFINITY};
  V clo=lo,chi=hi;
  for(size_t i=f;i<l;i++){
   const auto& t=tris[order[i]];lo=minv(lo,minv(t.a,minv(t.b,t.c)));hi=maxv(hi,maxv(t.a,maxv(t.b,t.c)));
   V c=(t.a+t.b+t.c)*(1.f/3);clo=minv(clo,c);chi=maxv(chi,c);
  }
  int id=int(nodes.size());nodes.push_back({lo,hi,f,l});
  if(l-f>8){
   V spread=chi-clo;int a=spread.y>spread.x?1:0;if(spread.z>axis(spread,a))a=2;
   size_t mid=f+(l-f)/2;
   std::nth_element(order.begin()+f,order.begin()+mid,order.begin()+l,[&](size_t x,size_t y){
    const auto& i=tris[x];const auto& j=tris[y];return axis(i.a+i.b+i.c,a)<axis(j.a+j.b+j.c,a);
   });
   int left=build(f,mid),right=build(mid,l);nodes[id].left=left;nodes[id].right=right;
  }
  return id;
 }
 static float box2(V p,const Node& n){
  V d{std::max({n.lo.x-p.x,0.f,p.x-n.hi.x}),std::max({n.lo.y-p.y,0.f,p.y-n.hi.y}),std::max({n.lo.z-p.z,0.f,p.z-n.hi.z})};return norm2(d);
 }
 bool near(int id,V p,float r2)const{
  const auto& n=nodes[id];if(box2(p,n)>r2)return false;
  if(n.left<0){for(size_t i=n.first;i<n.last;i++)if(triangle2(p,tris[order[i]])<=r2)return true;return false;}
  int a=n.left,b=n.right;if(box2(p,nodes[b])<box2(p,nodes[a]))std::swap(a,b);
  return near(a,p,r2)||near(b,p,r2);
 }
 public:
 explicit MeshIndex(const std::vector<Tri>& t):tris(t),order(t.size()){
  std::iota(order.begin(),order.end(),0);if(!order.empty()){nodes.reserve(order.size()*2);build(0,order.size());}
 }
 bool within(V p,float metres)const{return !nodes.empty()&&near(0,p,metres*metres);}
};
struct View {
 V origin;
 // Camera-to-world row-major rotation, inverse applied by transposition.
 std::array<float,9> r{};
 float l=0,right=0,up=0,down=0;
 int width=0,height=0;
 std::vector<float> depth;
 std::vector<uint8_t> confidence;
 int vote(V p)const{
  if(width<3||height<3||depth.size()!=size_t(width)*height||right<=l||up<=down)return 0;
  V q=p-origin;
  float x=q.x*r[0]+q.y*r[3]+q.z*r[6], y=q.x*r[1]+q.y*r[4]+q.z*r[7],z=-(q.x*r[2]+q.y*r[5]+q.z*r[8]);
  if(!std::isfinite(z)||z<.1f||z>6.f)return 0;
  float px=(x/z-l)/(right-l)*width,py=(y/z-up)/(down-up)*height;
  if(!std::isfinite(px)||!std::isfinite(py)||px<1||py<1||px>=width-1||py>=height-1)return 0;
  size_t i=size_t(int(py))*width+int(px);
  float tol=std::max(.02f,.012f*z);
  auto valid=[&](size_t index){float d=depth[index];return std::isfinite(d)&&d>=.1f&&d<=6.f&&(confidence.empty()||confidence[index]>=128);};
  if(!valid(i))return 0;
  if(std::abs(depth[i]-z)<=tol)return 1;
  // Behind an observed surface is occluded, not a contradiction. Only vote
  // against a point in observed free space, with five consistent neighbours.
  if(depth[i]<=z+1.5f*tol)return 0;
  for(size_t k:{i-1,i+1,i-size_t(width),i+size_t(width)})if(!valid(k)||depth[k]<=z+1.5f*tol)return 0;
  return -1;
 }
};
struct Pair { std::array<View,2> eyes; };
struct Votes {unsigned support=0,conflict=0;};
inline Votes count(V p,const std::vector<Pair>& pairs){
 Votes v;for(const auto& pair:pairs){const int a=pair.eyes[0].vote(p),b=pair.eyes[1].vote(p);if(a>0||b>0)++v.support;else if(a<0||b<0)++v.conflict;}return v;
}
// A mesh is a prior, never absolute ground truth. Stable repeat observations
// may survive even when no mesh is near them. No coordinates are snapped.
inline bool accept(Votes votes,bool meshNear){return (votes.support>=2&&votes.conflict<votes.support)||(meshNear&&votes.support>=1&&votes.conflict==0);}
inline uint64_t key(int64_t x,int64_t y,int64_t z){
 return ((uint64_t(x)&2097151ULL)<<42)|((uint64_t(y)&2097151ULL)<<21)|(uint64_t(z)&2097151ULL);
}
inline uint64_t key(V p,float voxel){return key(int64_t(std::floor(p.x/voxel)),int64_t(std::floor(p.y/voxel)),int64_t(std::floor(p.z/voxel)));}
}
