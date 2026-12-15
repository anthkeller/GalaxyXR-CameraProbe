#include "tsdf_fusion.h"
#include <iostream>
template<typename T> void read(std::ifstream& in,T* p,size_t n){in.read(reinterpret_cast<char*>(p),n*sizeof(T));if(!in)throw std::runtime_error("replay input truncated");}
int main(int argc,char**argv){
 if(argc<3)return 1;
 std::ifstream in(argv[1],std::ios::binary);
 uint32_t counts[2];read(in,counts,2);tsdf::Seeds seeds;seeds.reserve(200000);
 for(uint32_t i=0;i<counts[0];i++){hybrid::V p;read(in,&p,1);if(!tsdf::addSeed(seeds,p))throw std::runtime_error("seed budget");}
 std::vector<hybrid::Pair> ps;
 for(uint32_t i=0;i<counts[1];i++){
  hybrid::Pair p;
  for(auto& v:p.eyes){
   read(in,&v.origin,1);read(in,v.r.data(),9);
   float fov[4];read(in,fov,4);v.l=fov[0];v.right=fov[1];v.up=fov[2];v.down=fov[3];
   read(in,&v.width,1);read(in,&v.height,1);
   if(v.width<=0||v.height<=0||v.width>1024||v.height>1024)throw std::runtime_error("invalid depth dimensions");
   v.depth.resize(size_t(v.width)*v.height);v.confidence.resize(v.depth.size());
   read(in,v.depth.data(),v.depth.size());read(in,v.confidence.data(),v.confidence.size());
  }
  ps.push_back(std::move(p));
 }
 std::cout<<"seeds="<<seeds.size()<<" pairs="<<ps.size()<<std::endl;
 auto begin=std::chrono::steady_clock::now();
 auto m=tsdf::reconstruct(seeds,ps,[]{return false;});
 std::cout<<"nodes="<<m.candidateNodes<<" valid="<<m.validNodes<<" vertices="<<m.vertices.size()<<" faces="<<m.faces.size()<<" seconds="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()<<std::endl;
 std::string dir=argv[2];if(m.faces.empty())return 2;
 tsdf::writePly(dir+"/tsdf_mesh.ply",m,true);tsdf::writePly(dir+"/tsdf_cloud.ply",m,false);
}
