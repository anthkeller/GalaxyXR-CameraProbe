#include "room_mesh.h"
#include <cassert>
#include <iostream>
int main(){
 tsdf::Surface d;
 d.vertices={{0,0,0},{1,0,0},{0,1,0}};d.faces={{0,1,2}};
 room::NativeMesh n;
 n.vertices={{0,0,.02f},{1,0,.02f},{0,1,.02f},{2,0,0},{3,0,0},{2,1,0}};
 n.labels={3,3,3,1,1,1};n.faces={{0,1,2},{3,4,5}};
 auto m=room::combine(d,n,{},[]{return false;});
 assert(m.depthFaces==1&&m.nativeFaces==1&&m.overlapRejected==1);
 assert(m.vertices.size()==6&&m.faces.size()==2&&m.semantic[3]==1&&m.source[3]==1&&m.source[0]==0);
 assert(m.faces[0]==d.faces[0]&&m.vertices[1].x==d.vertices[1].x);
 auto low=room::heightColor(0,0,1),high=room::heightColor(1,0,1);
 assert(low[2]>low[0]&&high[0]>high[2]);
 // Camera sees farther than the candidate triangle, so two independent
 // pairs must reject it as occupying observed free space.
 hybrid::View view;view.r={1,0,0,0,1,0,0,0,1};
 view.l=-1;view.right=1;view.up=1;view.down=-1;view.width=view.height=20;
 view.depth.assign(400,2.f);view.confidence.assign(400,255);
 hybrid::Pair pair;pair.eyes={view,view};
 room::NativeMesh front;front.vertices={{0,0,-1},{.1f,0,-1},{0,.1f,-1}};front.labels={3,3,3};front.faces={{0,1,2}};
 auto denied=room::combine({},front,{pair,pair},[]{return false;});
 assert(denied.faces.empty()&&denied.conflictRejected==1);
 auto one=room::combine({},front,{pair},[]{return false;});assert(one.nativeFaces==1);
 bool stopped=false;try{room::combine(d,n,{},[]{return true;});}catch(const tsdf::Cancelled&){stopped=true;}assert(stopped);
 std::cout<<"Room mesh tests passed: preserve detailed geometry, reject overlap and temporal free-space contradictions, semantic/height colors, cancellation\n";
}
