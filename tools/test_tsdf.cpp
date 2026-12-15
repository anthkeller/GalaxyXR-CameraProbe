#include "tsdf_fusion.h"
#include <cassert>
#include <iostream>
int main(){
 hybrid::View v;
 v.origin={0,0,0};v.r={1,0,0,0,1,0,0,0,1};v.l=-.6f;v.right=.6f;v.up=.6f;v.down=-.6f;v.width=v.height=80;
 v.depth.assign(6400,1.f);v.confidence.assign(6400,255);
 hybrid::Pair p;p.eyes={v,v};
 std::vector<hybrid::Pair> ps={p,p,p};
 std::vector<std::array<tsdf::Projection,2>> proj={{tsdf::Projection(v),tsdf::Projection(v)}};
 assert(!tsdf::integrate({0,0,-.99f},proj).valid);
 proj.push_back(proj[0]);
 auto a=tsdf::integrate({0,0,-.99f},proj),b=tsdf::integrate({0,0,-1.01f},proj);
 assert(a.valid&&a.sdf>0&&b.valid&&b.sdf<0&&a.support==2);
 assert(!tsdf::integrate({0,0,-1.1f},proj).valid);
 tsdf::Seeds seeds;
 for(int x=-5;x<=5;x++)for(int y=-5;y<=5;y++)tsdf::addSeed(seeds,{x*.02f,y*.02f,-1});
 auto m=tsdf::reconstruct(seeds,ps,[]{return false;});
 assert(m.vertices.size()>100&&m.faces.size()>100);
 for(auto v:m.vertices)assert(std::abs(v.z+1)<1e-5f);
 for(auto f:m.faces){assert(f[0]<m.vertices.size()&&f[1]<m.vertices.size()&&f[2]<m.vertices.size());
  auto n=tsdf::cross(m.vertices[f[1]]-m.vertices[f[0]],m.vertices[f[2]]-m.vertices[f[0]]);assert(n.z>0);}
 // Distant contradictory free-space measurements prune an otherwise observed sample.
 hybrid::View far=v;far.depth.assign(6400,1.5f);
 proj.push_back({tsdf::Projection(far),tsdf::Projection(far)});proj.push_back(proj.back());
 assert(!tsdf::integrate({0,0,-.99f},proj).valid);
 // Confidence/dropout and discontinuity gates.
 v.confidence.assign(6400,10);assert(tsdf::Projection(v).sample({0,0,-1}).weight==0);
 bool stopped=false;try{tsdf::reconstruct(seeds,ps,[]{return true;});}catch(const tsdf::Cancelled&){stopped=true;}assert(stopped);
 std::cout<<"TSDF plane, stereo vote, orientation, confidence, free-space and cancellation tests passed: "<<m.vertices.size()<<" vertices "<<m.faces.size()<<" faces\n";
}
