#include "hybrid_fusion.h"
#include <cassert>
#include <iostream>
using namespace hybrid;
View view(float depth){
 View v;v.r={1,0,0,0,1,0,0,0,1};v.l=-1;v.right=1;v.up=1;v.down=-1;v.width=v.height=10;v.depth.assign(100,depth);v.confidence.assign(100,255);return v;
}
int main(){
 std::vector<Tri> t={{{0,0,0},{2,0,0},{0,2,0},1}};MeshIndex b(t);
 assert(b.within({.25,.25,.03},.05));assert(!b.within({.25,.25,.06},.05));assert(!b.within({2,2,0},.05));
 for(int i=0;i<100;i++)t.push_back({{float(i),0,0},{float(i),2,0},{float(i),0,2},3});
 MeshIndex multi(t);assert(multi.within({25.02f,.3f,.3f},.05f));assert(!multi.within({25.3f,.3f,.3f},.05f));
 auto v=view(2);assert(v.vote({0,0,-2})==1);assert(v.vote({0,0,-1.8f})==-1);assert(v.vote({0,0,-2.2f})==0);
 v.confidence[55]=0;assert(v.vote({0,0,-2})==0);
 auto q=view(2);q.origin={1,0,0};assert(q.vote({1,0,-2})==1);q.depth[54]=1.5f;assert(q.vote({1,0,-1.8f})==0);
 Pair p{{view(2),view(2)}};auto votes=count({0,0,-2},{p});assert(votes.support==1&&votes.conflict==0);assert(!accept(votes,false)&&accept(votes,true));
 votes=count({0,0,-2},{p,p});assert(votes.support==2&&accept(votes,false));assert(!accept({2,2},true));
 std::cout<<"Fusion geometry, occlusion, temporal voting and detail retention tests passed\n";
}
