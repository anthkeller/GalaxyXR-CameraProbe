#include "room_mesh.h"
#include <iostream>
template<typename T> void read(std::ifstream& in,T* p,size_t n){in.read(reinterpret_cast<char*>(p),n*sizeof(T));if(!in)throw std::runtime_error("replay input truncated");}
template<typename T> void vec(std::ifstream& in,std::vector<T>& v,size_t n){v.resize(n);read(in,v.data(),n);}
int main(int argc,char**argv){
 if(argc!=3)return 1;
 std::ifstream in(argv[1],std::ios::binary);uint32_t n[5];read(in,n,5);
 if(n[0]>1200000||n[1]>2200000||n[2]>2000000||n[3]>2000000||n[4]>90)return 2;
 tsdf::Surface d;room::NativeMesh native;
 vec(in,d.vertices,n[0]);vec(in,d.faces,n[1]);vec(in,native.vertices,n[2]);vec(in,native.labels,n[2]);vec(in,native.faces,n[3]);
 std::vector<hybrid::Pair> ps;
 for(uint32_t i=0;i<n[4];i++){
  hybrid::Pair p;
  for(auto& v:p.eyes){
   read(in,&v.origin,1);read(in,v.r.data(),9);
   float fov[4];read(in,fov,4);v.l=fov[0];v.right=fov[1];v.up=fov[2];v.down=fov[3];
   read(in,&v.width,1);read(in,&v.height,1);
   if(v.width<=0||v.height<=0||v.width>1024||v.height>1024)throw std::runtime_error("invalid depth dimensions");
   vec(in,v.depth,size_t(v.width)*v.height);vec(in,v.confidence,v.depth.size());
  }
  ps.push_back(std::move(p));
 }
 auto start=std::chrono::steady_clock::now();
 auto s=room::combine(d,native,ps,[]{return false;});
 std::cout<<"combinedVertices="<<s.vertices.size()<<" triangles="<<s.faces.size()<<" depthTriangles="<<s.depthFaces<<" nativeGapTriangles="<<s.nativeFaces<<" overlapRejected="<<s.overlapRejected<<" partiallyCoveredSplit="<<s.split<<" freeSpaceRejected="<<s.conflictRejected<<" degenerateSkipped="<<s.degenerate<<" depthAreaM2="<<s.detailArea<<" nativeGapAreaM2="<<s.nativeArea<<" seconds="<<std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()<<std::endl;
 const auto bounds=room::heightBounds(s);std::string dir=argv[2];
 room::write(dir+"/combined_height.ply",s,room::ColorMode::Height,bounds);
 room::write(dir+"/combined_provenance.ply",s,room::ColorMode::Source,bounds);
 room::write(dir+"/combined_semantic.ply",s,room::ColorMode::Semantic,bounds);
}
