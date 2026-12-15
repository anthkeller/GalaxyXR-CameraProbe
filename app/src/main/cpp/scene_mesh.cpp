#include <jni.h>
#include <EGL/egl.h>
#define XR_USE_PLATFORM_ANDROID
#define XR_USE_GRAPHICS_API_OPENGL_ES
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include "android_depth_compat.h"
#include "hybrid_fusion.h"
#include "tsdf_fusion.h"
#include "room_mesh.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>
#include <limits>

using Clock=std::chrono::steady_clock;
static std::atomic<bool> cancelled{false};
static void check(XrResult r,const char* op) {
 if(XR_FAILED(r)) throw std::runtime_error(std::string(op)+" failed: "+std::to_string(r));
}
template<class F> F proc(XrInstance instance,const char* name) {
 PFN_xrVoidFunction f=nullptr;check(xrGetInstanceProcAddr(instance,name,&f),name);
 if(!f)throw std::runtime_error(std::string("Null function: ")+name);
 return reinterpret_cast<F>(f);
}
static XrPosef identity(){XrPosef p{};p.orientation.w=1;return p;}
static bool finite(XrVector3f v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);}
static XrVector3f rotated(XrQuaternionf q,XrVector3f p){
 float n=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
 if(!std::isfinite(n)||n<.00001f)throw std::runtime_error("Invalid submesh orientation");
 q.x/=n;q.y/=n;q.z/=n;q.w/=n;
 float x=2*(q.y*p.z-q.z*p.y),y=2*(q.z*p.x-q.x*p.z),z=2*(q.x*p.y-q.y*p.x);
 return {p.x+q.w*x+q.y*z-q.z*y,p.y+q.w*y+q.z*x-q.x*z,p.z+q.w*z+q.x*y-q.y*x};
}
struct Mesh {
 XrSceneSubmeshStateANDROID state{};
 std::vector<XrVector3f> vertices,normals;
 std::vector<uint8_t> labels;
 std::vector<uint32_t> indices;
};
struct Capture {
 std::vector<Mesh> meshes;
 size_t vertices=0,indices=0,skipped=0;
 XrTime time=0;
};
struct XrResources {
 XrInstance instance=XR_NULL_HANDLE;
 XrSession session=XR_NULL_HANDLE;
 XrSpace space=XR_NULL_HANDLE;
 XrSceneMeshingTrackerANDROID tracker=XR_NULL_HANDLE;
 PFN_xrDestroySceneMeshingTrackerANDROID destroyTracker=nullptr;
 EGLDisplay display=EGL_NO_DISPLAY;
 EGLContext context=EGL_NO_CONTEXT;
 EGLSurface surface=EGL_NO_SURFACE;
 ~XrResources(){
  if(tracker&&destroyTracker)destroyTracker(tracker);
  if(space)xrDestroySpace(space);
  if(session)xrDestroySession(session);
  if(instance)xrDestroyInstance(instance);
  if(display!=EGL_NO_DISPLAY){
   eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
   if(surface!=EGL_NO_SURFACE)eglDestroySurface(display,surface);
   if(context!=EGL_NO_CONTEXT)eglDestroyContext(display,context);
   eglTerminate(display);
  }
 }
};
struct Snapshot {
 XrSceneMeshSnapshotANDROID handle=XR_NULL_HANDLE;
 PFN_xrDestroySceneMeshSnapshotANDROID destroy=nullptr;
 ~Snapshot(){if(handle&&destroy)destroy(handle);}
};
static std::string uuidString(const XrUuid& id){
 std::ostringstream s;
 const auto* bytes=reinterpret_cast<const unsigned char*>(&id);
 for(size_t i=0;i<sizeof(id);++i)s<<std::hex<<std::setw(2)<<std::setfill('0')<<int(bytes[i]);
 return s.str();
}
static void writeMesh(const std::string& dir,const Capture& cap,std::ofstream& log){
 if(!cap.vertices||!cap.indices)return;
 std::string temp=dir+"/scene_mesh.ply.tmp";
 std::ofstream o(temp,std::ios::binary|std::ios::trunc);
 o<<"ply\nformat binary_little_endian 1.0\ncomment Android XR runtime scene mesh, local reference space, metres\n"
  <<"element vertex "<<cap.vertices<<"\nproperty float x\nproperty float y\nproperty float z\n"
  <<"property float nx\nproperty float ny\nproperty float nz\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nproperty uchar semantic\n"
  <<"element face "<<cap.indices/3<<"\nproperty list uchar int vertex_indices\nend_header\n";
 auto writeVec=[&](XrVector3f v){o.write(reinterpret_cast<const char*>(&v.x),4);o.write(reinterpret_cast<const char*>(&v.y),4);o.write(reinterpret_cast<const char*>(&v.z),4);};
 const uint8_t colors[][3]={{160,160,160},{70,180,90},{210,180,90},{80,145,230},{226,128,68}};
 for(const auto& m:cap.meshes)for(size_t i=0;i<m.vertices.size();i++){
  const auto p=m.vertices[i];const auto n=m.normals[i];
  const uint8_t label=m.labels[i],*rgb=colors[label<5?label:0];
  writeVec(p);writeVec(n);o.write(reinterpret_cast<const char*>(rgb),3);o.put(static_cast<char>(label));
 }
 uint32_t offset=0;
 for(const auto& m:cap.meshes){
  for(size_t i=0;i<m.indices.size();i+=3){
   o.put(3);
   for(int j=0;j<3;j++){uint32_t a=offset+m.indices[i+j];o.write(reinterpret_cast<const char*>(&a),4);}
  }
  offset+=static_cast<uint32_t>(m.vertices.size());
 }
 o.close();
 if(!o||std::rename(temp.c_str(),(dir+"/scene_mesh.ply").c_str())!=0)throw std::runtime_error("PLY write failed");
 std::ofstream c(dir+"/submeshes.csv");
 c<<"uuid,lastUpdatedTime,tx,ty,tz,qx,qy,qz,qw,width,height,depth,vertices,triangles\n";
 for(const auto& m:cap.meshes){
  const auto& p=m.state.submeshPoseInBaseSpace;const auto& b=m.state.bounds;
  c<<uuidString(m.state.submeshId)<<','<<m.state.lastUpdatedTime<<','<<p.position.x<<','<<p.position.y<<','<<p.position.z<<','
   <<p.orientation.x<<','<<p.orientation.y<<','<<p.orientation.z<<','<<p.orientation.w<<','<<b.width<<','<<b.height<<','<<b.depth<<','<<m.vertices.size()<<','<<m.indices.size()/3<<'\n';
 }
 c.close();if(!c)throw std::runtime_error("Submesh CSV write failed");
 log<<"Exported vertices="<<cap.vertices<<" triangles="<<cap.indices/3<<" submeshes="<<cap.meshes.size()
 <<" skipped="<<cap.skipped<<" snapshotXrTime="<<cap.time<<'\n';
}

struct DepthCell { double sx=0,sy=0,sz=0,weight=0;uint32_t left=0,right=0; uint8_t accepted=0; };
struct DepthCapture {
 int scanSeconds=30;
 size_t pointLimit=3000000,pairLimit=30;
 uint64_t rawLimit=32ULL*1024*1024;
 void configure(int seconds){
  scanSeconds=seconds;
  if(seconds>=90){pointLimit=5000000;pairLimit=64;rawLimit=80ULL*1024*1024;}
  else if(seconds>=60){pointLimit=4500000;pairLimit=48;rawLimit=64ULL*1024*1024;}
 }
 static constexpr float voxel=.01f;
 static constexpr uint8_t threshold=128;
 XrDepthSwapchainANDROID chain=XR_NULL_HANDLE;
 PFN_xrDestroyDepthSwapchainANDROID destroy=nullptr;
 PFN_xrAcquireDepthSwapchainImagesANDROID acquire=nullptr;
 std::vector<XrDepthSwapchainImageANDROID> images;
 int side=0;
 bool useSmooth=true;
 bool active=false;
 XrDepthSwapchainCreateFlagsANDROID flags=0;
 std::unordered_map<uint64_t,DepthCell> voxels;
 std::vector<hybrid::Pair> validation;
 uint64_t frames=0,attempts=0,missing=0,errors=0,repeated=0,observations=0,dropped=0;
 uint64_t leftUsed=0,rightUsed=0,savedPairs=0,savedBytes=0;
 XrTime lastExposure=0;
 Clock::time_point next=Clock::now(),lastSaved{};
 std::ofstream csv;
 std::string dir;

 ~DepthCapture(){if(chain&&destroy)destroy(chain);}
 static int sideFor(XrDepthCameraResolutionANDROID r){
  switch(r){
   case XR_DEPTH_CAMERA_RESOLUTION_80x80_ANDROID:return 80;
   case XR_DEPTH_CAMERA_RESOLUTION_160x160_ANDROID:return 160;
   case XR_DEPTH_CAMERA_RESOLUTION_320x320_ANDROID:return 320;
   default:return 0;
  }
 }
 void setup(XrInstance instance,XrSession session,const std::string& folder,std::ofstream& log){
  dir=folder;
  auto enumerate=proc<PFN_xrEnumerateDepthResolutionsANDROID>(instance,"xrEnumerateDepthResolutionsANDROID");
  auto create=proc<PFN_xrCreateDepthSwapchainANDROID>(instance,"xrCreateDepthSwapchainANDROID");
  destroy=proc<PFN_xrDestroyDepthSwapchainANDROID>(instance,"xrDestroyDepthSwapchainANDROID");
  auto enumImages=proc<PFN_xrEnumerateDepthSwapchainImagesANDROID>(instance,"xrEnumerateDepthSwapchainImagesANDROID");
  acquire=proc<PFN_xrAcquireDepthSwapchainImagesANDROID>(instance,"xrAcquireDepthSwapchainImagesANDROID");
  uint32_t n=0;
  check(enumerate(session,0,&n,nullptr),"depth resolutions count");
  if(!n||n>128)throw std::runtime_error("Invalid depth resolution count");
  std::vector<XrDepthCameraResolutionANDROID> res(n);
  check(enumerate(session,n,&n,res.data()),"depth resolutions");
  res.resize(n);
  for(auto r:res)log<<"Supported native depth resolution "<<int(r)<<" side="<<sideFor(r)<<'\n';
  // Test highest supported known resolution first; fallback if creation fails.
  std::stable_sort(res.begin(),res.end(),[](auto a,auto b){return sideFor(a)>sideFor(b);});
  const auto smooth=XR_DEPTH_SWAPCHAIN_CREATE_SMOOTH_DEPTH_IMAGE_BIT_ANDROID;
  const auto smoothConf=XR_DEPTH_SWAPCHAIN_CREATE_SMOOTH_CONFIDENCE_IMAGE_BIT_ANDROID;
  const auto raw=XR_DEPTH_SWAPCHAIN_CREATE_RAW_DEPTH_IMAGE_BIT_ANDROID;
  const auto rawConf=XR_DEPTH_SWAPCHAIN_CREATE_RAW_CONFIDENCE_IMAGE_BIT_ANDROID;
  const XrDepthSwapchainCreateFlagsANDROID options[]={smooth|smoothConf|raw|rawConf,smooth|smoothConf,raw|rawConf,smooth,raw};
  for(auto r:res){
   if(!sideFor(r))continue;
   for(auto selected:options){
    XrDepthSwapchainCreateInfoANDROID ci{XR_TYPE_DEPTH_SWAPCHAIN_CREATE_INFO_ANDROID};
    ci.resolution=r;ci.createFlags=selected;
    XrDepthSwapchainANDROID candidate=XR_NULL_HANDLE;
    auto result=create(session,&ci,&candidate);
    log<<"Create native depth side="<<sideFor(r)<<" flags="<<selected<<" result="<<result<<'\n';
    if(XR_SUCCEEDED(result)&&candidate){
     chain=candidate;flags=selected;side=sideFor(r);useSmooth=(flags&smooth)!=0;break;
    }
   }
   if(chain)break;
  }
  if(!chain)throw std::runtime_error("No native depth swapchain could be created");
  uint32_t count=0;check(enumImages(chain,0,&count,nullptr),"depth swapchain images count");
  if(!count||count>128)throw std::runtime_error("Invalid depth swapchain image count");
  images.resize(count,{XR_TYPE_DEPTH_SWAPCHAIN_IMAGE_ANDROID});
  check(enumImages(chain,count,&count,images.data()),"depth swapchain images");
  images.resize(count);
  csv.open(dir+"/depth_frames.csv",std::ios::trunc);
  if(!csv)throw std::runtime_error("Cannot write depth frame metadata");
  csv<<"frame,eye,exposureXrTime,predictedDisplayXrTime,width,height,tx,ty,tz,qx,qy,qz,qw,left,right,up,down,saved,validDepth,acceptedConfidence,confidenceAvailable\n";
  csv<<std::setprecision(9);
  voxels.reserve(250000);
  active=true;
  log<<"Native depth enabled "<<side<<"x"<<side<<" flags="<<flags<<" primary="<<(useSmooth?"smooth":"raw")<<" voxel="<<voxel<<" confidence="<<int(threshold)<<'\n';
  log.flush();
 }
 static uint64_t key(int64_t x,int64_t y,int64_t z){
  return ((uint64_t(x)&2097151ULL)<<42)|((uint64_t(y)&2097151ULL)<<21)|(uint64_t(z)&2097151ULL);
 }
 static std::string stem(uint64_t frame,int eye){
  std::ostringstream ss;ss<<"depth_frame_"<<std::setw(4)<<std::setfill('0')<<frame<<'_'<<(eye?"right":"left");return ss.str();
 }
 template<class T> static void saveBuffer(const std::string& name,const T* ptr,size_t count){
  if(!ptr)return;
  std::ofstream f(name,std::ios::binary|std::ios::trunc);
  f.write(reinterpret_cast<const char*>(ptr),count*sizeof(T));
  f.close();if(!f)throw std::runtime_error("Depth buffer write failed: "+name);
 }
 bool sample(XrSpace space,XrTime predicted,std::ofstream& log){
  if(!active||Clock::now()<next)return false;
  next=Clock::now()+std::chrono::milliseconds(200);
  ++attempts;
  XrDepthAcquireInfoANDROID ai{XR_TYPE_DEPTH_ACQUIRE_INFO_ANDROID};ai.space=space;ai.displayTime=predicted;
  XrDepthAcquireResultANDROID ar{XR_TYPE_DEPTH_ACQUIRE_RESULT_ANDROID};
  ar.views[0].type=XR_TYPE_DEPTH_VIEW_ANDROID;ar.views[1].type=XR_TYPE_DEPTH_VIEW_ANDROID;
  auto result=acquire(chain,&ai,&ar);
  if(result==XR_ERROR_DEPTH_NOT_AVAILABLE_ANDROID){++missing;return false;}
  if(XR_FAILED(result)){if(++errors<=10||errors%20==0)log<<"Depth acquire error "<<result<<'\n';return false;}
  if(ar.exposureTimestamp!=0&&ar.exposureTimestamp==lastExposure){++repeated;return false;}
  if(ar.acquiredIndex>=images.size()){++errors;log<<"Invalid depth index\n";return false;}
  const auto& im=images[ar.acquiredIndex];
  const float* depths=useSmooth?im.smoothDepthImage:im.rawDepthImage;
  const uint8_t* conf=useSmooth?im.smoothDepthConfidenceImage:im.rawDepthConfidenceImage;
  if(!depths){++errors;log<<"Null primary depth image\n";return false;}
  const size_t pixels=size_t(side)*side;
  for(int eye=0;eye<2;eye++){
   const auto& view=ar.views[eye];const auto& q=view.pose.orientation;
   float norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
   const auto& f=view.fov;
   if(!finite(view.pose.position)||!std::isfinite(norm)||norm<.5f||norm>1.5f||
      !std::isfinite(f.angleLeft)||!std::isfinite(f.angleRight)||!std::isfinite(f.angleUp)||!std::isfinite(f.angleDown)||
      f.angleRight<=f.angleLeft||f.angleUp<=f.angleDown){++errors;log<<"Invalid depth view geometry\n";return false;}
  }
  lastExposure=ar.exposureTimestamp;
  uint64_t frame=frames++;
  const auto now=Clock::now();
  uint64_t pairBytes=2*pixels*(4*uint64_t(!!im.rawDepthImage)+uint64_t(!!im.rawDepthConfidenceImage)+4*uint64_t(!!im.smoothDepthImage)+uint64_t(!!im.smoothDepthConfidenceImage));
  const uint64_t boundedPairs=pairBytes?std::min<uint64_t>(pairLimit,rawLimit/pairBytes):0;
  // Spread available keyframes over the full requested duration, including
  // when the runtime supplies both raw and smooth depth buffers.
  const auto keyInterval=std::chrono::milliseconds((1000ULL*scanSeconds+std::max<uint64_t>(1,boundedPairs)-1)/std::max<uint64_t>(1,boundedPairs));
  bool save=ar.exposureTimestamp!=0&&savedPairs<boundedPairs&&savedBytes+pairBytes<=rawLimit&&(savedPairs==0||now-lastSaved>=keyInterval);
  hybrid::Pair keyframe;
  // The runtime owns the images. Consume or copy them before the next acquire.
  for(int eye=0;eye<2;eye++){
   const auto& view=ar.views[eye];const auto& q=view.pose.orientation;const auto& p=view.pose.position;const auto& f=view.fov;
   const float l=std::tan(f.angleLeft),r=std::tan(f.angleRight),u=std::tan(f.angleUp),d=std::tan(f.angleDown);
   const float n=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w),a=q.x/n,b=q.y/n,cq=q.z/n,j=q.w/n;
   const float m00=1-2*(b*b+cq*cq),m01=2*(a*b-cq*j),m02=2*(a*cq+b*j);
   const float m10=2*(a*b+cq*j),m11=1-2*(a*a+cq*cq),m12=2*(b*cq-a*j);
   const float m20=2*(a*cq-b*j),m21=2*(b*cq+a*j),m22=1-2*(a*a+b*b);
   size_t off=size_t(eye)*pixels;
   uint64_t validDepth=0,used=0;
   for(int y=0;y<side;y++)for(int x=0;x<side;x++){
    size_t idx=off+size_t(y)*side+x;
    float z=depths[idx];
    if(!std::isfinite(z)||z<.1f||z>6.f)continue;
    ++validDepth;
    uint8_t c=conf?conf[idx]:255;
    if(conf&&c<threshold)continue;
    ++used;
    // Textual buffer layout says first row is top, while the sample's Y
    // equation is opposite. This provisional output uses top-down rows.
    // Saved native buffers permit comparison with the alternate orientation.
    XrVector3f cam{(l+(r-l)*(x+.5f)/side)*z,(u+(d-u)*(y+.5f)/side)*z,-z};
    XrVector3f w{m00*cam.x+m01*cam.y+m02*cam.z+p.x,m10*cam.x+m11*cam.y+m12*cam.z+p.y,m20*cam.x+m21*cam.y+m22*cam.z+p.z};
    if(!finite(w)||std::abs(w.x)>100||std::abs(w.y)>100||std::abs(w.z)>100)continue;
    ++observations;
    uint64_t k=key(int64_t(std::floor(w.x/voxel)),int64_t(std::floor(w.y/voxel)),int64_t(std::floor(w.z/voxel)));
    auto it=voxels.find(k);
    if(it==voxels.end()){
     if(voxels.size()>=pointLimit){++dropped;continue;}
     it=voxels.try_emplace(k).first;
    }
    auto& a=it->second;
    double weight=conf?std::max(1,int(c))/255.0:1.0;
    a.sx+=double(w.x)*weight;a.sy+=double(w.y)*weight;a.sz+=double(w.z)*weight;a.weight+=weight;
    if(eye)++a.right;else ++a.left;
   }
   if(eye)rightUsed+=used;else leftUsed+=used;
   if(save){
    auto& image=keyframe.eyes[eye];image.origin={p.x,p.y,p.z};
    image.r={m00,m01,m02,m10,m11,m12,m20,m21,m22};
    image.l=l;image.right=r;image.up=u;image.down=d;image.width=side;image.height=side;
    image.depth.assign(depths+off,depths+off+pixels);
    if(conf)image.confidence.assign(conf+off,conf+off+pixels);
    std::string prefix=dir+"/"+stem(frame,eye);
    saveBuffer(prefix+"_smooth.f32",im.smoothDepthImage?im.smoothDepthImage+off:nullptr,pixels);
    saveBuffer(prefix+"_smooth.u8",im.smoothDepthConfidenceImage?im.smoothDepthConfidenceImage+off:nullptr,pixels);
    saveBuffer(prefix+"_raw.f32",im.rawDepthImage?im.rawDepthImage+off:nullptr,pixels);
    saveBuffer(prefix+"_raw.u8",im.rawDepthConfidenceImage?im.rawDepthConfidenceImage+off:nullptr,pixels);
   }
   csv<<frame<<','<<(eye?"right":"left")<<','<<ar.exposureTimestamp<<','<<predicted<<','<<side<<','<<side<<','
      <<p.x<<','<<p.y<<','<<p.z<<','<<q.x<<','<<q.y<<','<<q.z<<','<<q.w<<','<<f.angleLeft<<','<<f.angleRight<<','<<f.angleUp<<','<<f.angleDown<<','<<int(save)<<','<<validDepth<<','<<used<<','<<int(conf!=nullptr)<<'\n';
  }
  if(save){validation.push_back(std::move(keyframe));++savedPairs;savedBytes+=pairBytes;lastSaved=now;csv.flush();}
  if(frame%15==0){log<<"Depth pairs="<<frames<<" voxels="<<voxels.size()<<" exposureXrTime="<<ar.exposureTimestamp<<'\n';log.flush();}
  return true;
 }
 void finish(std::ofstream& log){
  if(csv.is_open()){csv.flush();csv.close();}
  log<<"Native depth attempts="<<attempts<<" acceptedPairs="<<frames<<" unavailable="<<missing<<" errors="<<errors
     <<" duplicateExposure="<<repeated<<" observations="<<observations<<" capacityDrops="<<dropped
     <<" savedRawPairs="<<savedPairs<<" savedRawBytes="<<savedBytes<<" leftEligible="<<leftUsed<<" rightEligible="<<rightUsed<<'\n';
  if(voxels.empty())return;
  const std::string temp=dir+"/native_depth.ply.tmp";
  std::ofstream f(temp,std::ios::binary|std::ios::trunc);
  f<<"ply\nformat binary_little_endian 1.0\ncomment Native OpenXR depth; LOCAL metres; axial top-down projection\n"
   <<"element vertex "<<voxels.size()<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for(const auto& entry:voxels){
   const auto& c=entry.second;
   float v[]={float(c.sx/c.weight),float(c.sy/c.weight),float(c.sz/c.weight)};
   uint8_t rgb[3];double t=double(c.right)/double(uint64_t(c.left)+c.right);
   rgb[0]=uint8_t(52+203*t);rgb[1]=uint8_t(140+3*t);rgb[2]=uint8_t(255-205*t);
   f.write(reinterpret_cast<const char*>(v),sizeof(v));f.write(reinterpret_cast<const char*>(rgb),3);
  }
  f.close();if(!f||std::rename(temp.c_str(),(dir+"/native_depth.ply").c_str())!=0)throw std::runtime_error("Native depth PLY write failed");
  log<<"Native depth PLY vertices="<<voxels.size()<<"\n";
 }
};

// Mesh and depth stay in the original shared LOCAL coordinate system.
static hybrid::V hv(XrVector3f p){return {p.x,p.y,p.z};}
static hybrid::V cellPoint(const DepthCell& c){return {float(c.sx/c.weight),float(c.sy/c.weight),float(c.sz/c.weight)};}
static void writeTsdf(const std::string& dir,const Capture& mesh,DepthCapture& depth,std::ofstream& log){
 auto begin=Clock::now();
 if(cancelled||depth.validation.size()<2){log<<"TSDF skipped: cancelled or fewer than two keyframes\n";return;}
 tsdf::Seeds seeds;seeds.reserve(200000);
 for(const auto& e:depth.voxels)if(e.second.accepted){
  if(!tsdf::addSeed(seeds,cellPoint(e.second)))throw std::runtime_error("TSDF seed budget exceeded");
 }
 // Original and hybrid exports are safely written. Release big raw hash map
 // before building the sparse distance field, to lower peak memory.
 depth.voxels.clear();depth.voxels.rehash(0);
 log<<"TSDF start: seeds="<<seeds.size()<<" keyframePairs="<<depth.validation.size()<<" gridM="<<tsdf::spacing
    <<" truncationM="<<tsdf::truncation<<" maxNodes="<<tsdf::maxNodes<<"\n";log.flush();
 auto surface=tsdf::reconstruct(seeds,depth.validation,[]{return cancelled.load();});
 if(cancelled)throw tsdf::Cancelled();
 if(surface.faces.empty()){log<<"TSDF no supported triangles: candidateNodes="<<surface.candidateNodes<<" validNodes="<<surface.validNodes<<"\n";return;}
 tsdf::writePly(dir+"/tsdf_mesh.ply",surface,true);
 tsdf::writePly(dir+"/tsdf_cloud.ply",surface,false);
 log<<"TSDF result: candidateNodes="<<surface.candidateNodes<<" validNodes="<<surface.validNodes
    <<" surfaceVertices="<<surface.vertices.size()<<" triangles="<<surface.faces.size()
    <<" reconstructionMs="<<std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-begin).count()
    <<"; depth-derived zero crossings; no native triangle snapping; no pose correction; not watertight\n";log.flush();
 try{
  auto combineStart=Clock::now();
  room::NativeMesh native;
  native.vertices.reserve(mesh.vertices);native.labels.reserve(mesh.vertices);native.faces.reserve(mesh.indices/3);
  for(const auto& m:mesh.meshes){
   uint32_t offset=uint32_t(native.vertices.size());
   for(auto p:m.vertices)native.vertices.push_back(hv(p));
   native.labels.insert(native.labels.end(),m.labels.begin(),m.labels.end());
   for(size_t i=0;i<m.indices.size();i+=3)native.faces.push_back({offset+m.indices[i],offset+m.indices[i+1],offset+m.indices[i+2]});
  }
  auto merged=room::combine(surface,native,depth.validation,[]{return cancelled.load();});
  if(cancelled)throw tsdf::Cancelled();
  auto bounds=room::heightBounds(merged);
  room::write(dir+"/combined_height.ply",merged,room::ColorMode::Height,bounds);
  room::write(dir+"/combined_provenance.ply",merged,room::ColorMode::Source,bounds);
  room::write(dir+"/combined_semantic.ply",merged,room::ColorMode::Semantic,bounds);
  log<<"Combined mesh: vertices="<<merged.vertices.size()<<" triangles="<<merged.faces.size()
     <<" depthTriangles="<<merged.depthFaces<<" nativeGapTriangles="<<merged.nativeFaces
     <<" overlapRejected="<<merged.overlapRejected<<" partiallyCoveredSplit="<<merged.split
     <<" freeSpaceRejected="<<merged.conflictRejected<<" degenerateSkipped="<<merged.degenerate
     <<" depthAreaM2="<<merged.detailArea<<" nativeGapAreaM2="<<merged.nativeArea
     <<" heightLowM="<<bounds.first<<" heightHighM="<<bounds.second
     <<" processingMs="<<std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-combineStart).count()
     <<"; 7cm proximity exclusion on sampled native faces, one subdivision at partial overlap, native labels only, no alignment correction or seam stitching\n";log.flush();
 }catch(const std::exception& e){log<<"Combined mesh unavailable; TSDF and original exports retained: "<<e.what()<<"\n";log.flush();}
}
static void writeHybrid(const std::string& dir,const Capture& mesh,DepthCapture& depth,std::ofstream& log){
 if(depth.validation.empty()||depth.voxels.empty()){log<<"Hybrid fusion skipped: no usable depth keyframes\n";return;}
 auto begin=Clock::now();
 std::vector<hybrid::Tri> triangles;triangles.reserve(mesh.indices/3);
 for(const auto& m:mesh.meshes)for(size_t i=0;i<m.indices.size();i+=3){
  auto a=m.indices[i],b=m.indices[i+1],c=m.indices[i+2];uint8_t label=m.labels[a];
  if(label!=m.labels[b]||label!=m.labels[c])label=0;
  triangles.push_back({hv(m.vertices[a]),hv(m.vertices[b]),hv(m.vertices[c]),label});
 }
 hybrid::MeshIndex index(triangles);
 uint64_t keptNear=0,keptDetail=0,rejected=0,conflictReject=0,missingSupport=0;
 // Keyframes are distinct exposure times. Stereo eyes never count as two time votes.
 for(auto& entry:depth.voxels){
  auto& c=entry.second;auto p=cellPoint(c);if(!hybrid::finite(p)){++rejected;continue;}
  auto votes=hybrid::count(p,depth.validation);
  bool near=votes.support>0&&votes.conflict<votes.support&&index.within(p,.05f);
  if(hybrid::accept(votes,near)){c.accepted=near?1:2;if(near)++keptNear;else ++keptDetail;}
  else{++rejected;if(votes.conflict)++conflictReject;if(!votes.support)++missingSupport;}
 }
 log<<"Hybrid depth filter: keyframePairs="<<depth.validation.size()<<" inputVoxels="<<depth.voxels.size()
    <<" nearMesh="<<keptNear<<" independentlySupported="<<keptDetail<<" rejected="<<rejected
    <<" rejectedWithConflict="<<conflictReject<<" rejectedWithoutSupport="<<missingSupport<<"\n";log.flush();
 // Fill gaps only with explicitly marked samples from the native mesh. These
 // aren't new sensor observations. Don't fill where depth sees free space.
 constexpr float fillVoxel=.02f;
 constexpr size_t maxFill=500000,maxConsidered=1500000;
 struct Fill {hybrid::V p;uint8_t label;};
 std::vector<Fill> fill;fill.reserve(100000);
 std::unordered_set<uint64_t> visited;visited.reserve(200000);
 // Coarse occupancy avoids hundreds of hash probes per mesh sample.
 std::unordered_set<uint64_t> acceptedBins;acceptedBins.reserve(200000);
 for(const auto& e:depth.voxels)if(e.second.accepted)acceptedBins.insert(hybrid::key(cellPoint(e.second),fillVoxel));
 uint64_t fillCovered=0,fillConflict=0;
 auto depthNearby=[&](hybrid::V p){
  int64_t x=int64_t(std::floor(p.x/fillVoxel)),y=int64_t(std::floor(p.y/fillVoxel)),z=int64_t(std::floor(p.z/fillVoxel));
  // Same or face-adjacent 2cm cell: conservative gap fill, not a metric radius.
  if(acceptedBins.count(hybrid::key(x,y,z)))return true;
  for(int i=-1;i<=1;i+=2)if(acceptedBins.count(hybrid::key(x+i,y,z))||acceptedBins.count(hybrid::key(x,y+i,z))||acceptedBins.count(hybrid::key(x,y,z+i)))return true;
  return false;
 };
 auto sampleMesh=[&](hybrid::V p,uint8_t label){
  if(fill.size()>=maxFill||visited.size()>=maxConsidered||!hybrid::finite(p)||std::abs(p.x)>100||std::abs(p.y)>100||std::abs(p.z)>100)return;
  if(!visited.insert(hybrid::key(p,fillVoxel)).second)return;
  // Test against the accepted depth geometry, and reject mesh points that
  // are contradicted by two or more distinct depth views.
  auto votes=hybrid::count(p,depth.validation);
  if(votes.conflict>=2&&votes.conflict>votes.support){++fillConflict;return;}
  if(depthNearby(p)){++fillCovered;return;}
  fill.push_back({p,label});
 };
 for(const auto& t:triangles){
  if(fill.size()>=maxFill||visited.size()>=maxConsidered)break;
  float edge=std::sqrt(std::max({hybrid::norm2(t.a-t.b),hybrid::norm2(t.b-t.c),hybrid::norm2(t.c-t.a)}));
  if(!std::isfinite(edge)||edge<1e-6f)continue;
  int n=int(std::clamp(std::ceil(edge/fillVoxel),1.f,48.f));
  for(int i=0;i<=n;i++)for(int j=0;j<=n-i;j++){
   float u=float(i)/n,v=float(j)/n;sampleMesh(t.a+(t.b-t.a)*u+(t.c-t.a)*v,t.semantic);
  }
 }
 const std::string tmp=dir+"/hybrid_cloud.ply.tmp";
 std::ofstream out(tmp,std::ios::binary|std::ios::trunc);
 const auto total=keptNear+keptDetail+fill.size();
 out<<"ply\nformat binary_little_endian 1.0\ncomment V4.7 confidence-filtered native depth and separately marked native mesh gap samples; LOCAL metres\n"
    <<"comment blue=depth near mesh; green=depth supported by multiple exposures away from mesh; gold=mesh-derived sample\n"
    <<"element vertex "<<total<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
 auto write=[&](hybrid::V p,uint8_t r,uint8_t g,uint8_t b){
  float xyz[]={p.x,p.y,p.z};uint8_t rgb[]={r,g,b};
  out.write(reinterpret_cast<const char*>(xyz),sizeof(xyz));out.write(reinterpret_cast<const char*>(rgb),3);
 };
 for(const auto& entry:depth.voxels){const auto& c=entry.second;if(c.accepted==1)write(cellPoint(c),50,155,255);else if(c.accepted==2)write(cellPoint(c),45,220,125);}
 for(const auto& f:fill)write(f.p,235,175,70);
 out.close();
 if(!out||std::rename(tmp.c_str(),(dir+"/hybrid_cloud.ply").c_str())!=0)throw std::runtime_error("Hybrid PLY write failed");
 log<<"Hybrid PLY vertices="<<total<<" depthNear="<<keptNear<<" depthDetail="<<keptDetail<<" meshFill="<<fill.size()
    <<" meshFillCovered="<<fillCovered<<" meshFillConflict="<<fillConflict<<" meshFillCapReached="<<(fill.size()>=maxFill||visited.size()>=maxConsidered)
    <<" fusionMs="<<std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-begin).count()
    <<" meshDistanceThresholdM=0.05; input voxelM=0.01; mesh sample voxelM=0.02; gap fill excludes same/face-adjacent occupied cells; no point snapping; no calibrated absolute accuracy claim\n";
}

static void run(JNIEnv* env,jobject activity,const std::string& dir,int duration,bool combined,std::ofstream& log){
 XrResources x;
 DepthCapture depth;depth.configure(duration);
 log<<"Requested capture seconds="<<duration<<" rawVoxelLimit="<<depth.pointLimit<<" keyframePairLimit="<<depth.pairLimit<<" rawKeyframeByteLimit="<<depth.rawLimit<<"\n";log.flush();
 JavaVM* vm=nullptr;if(env->GetJavaVM(&vm)!=JNI_OK)throw std::runtime_error("GetJavaVM failed");
 auto init=proc<PFN_xrInitializeLoaderKHR>(XR_NULL_HANDLE,"xrInitializeLoaderKHR");
 XrLoaderInitInfoAndroidKHR li{XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};li.applicationVM=vm;li.applicationContext=activity;
 check(init(reinterpret_cast<const XrLoaderInitInfoBaseHeaderKHR*>(&li)),"xrInitializeLoaderKHR");
 uint32_t count=0;check(xrEnumerateInstanceExtensionProperties(nullptr,0,&count,nullptr),"enumerate extensions size");
 std::vector<XrExtensionProperties> exts(count,{XR_TYPE_EXTENSION_PROPERTIES});
 check(xrEnumerateInstanceExtensionProperties(nullptr,count,&count,exts.data()),"enumerate extensions");
 auto has=[&](const char* name){return std::any_of(exts.begin(),exts.end(),[&](auto& e){return !std::strcmp(e.extensionName,name);});};
 for(auto& e:exts)log<<e.extensionName<<" revision "<<e.extensionVersion<<'\n';
 const char* scene="XR_ANDROID_scene_meshing";
 if(!has(scene)){log<<"Scene meshing extension NOT advertised\n";return;}
 log<<"Scene meshing extension advertised\n";log.flush();
 const char* depthExtension="XR_ANDROID_depth_texture";
 bool depthEnabled=combined&&has(depthExtension);
 std::vector<const char*> names={XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME,XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME,scene};
 if(depthEnabled)names.push_back(depthExtension);
 log<<"Combined requested="<<combined<<" depth extension enabled="<<depthEnabled<<"\n";
 for(auto name:names)if(!has(name))throw std::runtime_error(std::string("Missing extension ")+name);
 XrInstanceCreateInfoAndroidKHR ai{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
 ai.applicationVM=vm;ai.applicationActivity=activity;
 XrInstanceCreateInfo ci{XR_TYPE_INSTANCE_CREATE_INFO};ci.next=&ai;
 std::snprintf(ci.applicationInfo.applicationName,XR_MAX_APPLICATION_NAME_SIZE,"GalaxyXR Scene Mesh");
 std::snprintf(ci.applicationInfo.engineName,XR_MAX_ENGINE_NAME_SIZE,"Native mesh probe");
 ci.applicationInfo.applicationVersion=47;ci.applicationInfo.apiVersion=XR_MAKE_VERSION(1,0,0);
 ci.enabledExtensionCount=static_cast<uint32_t>(names.size());ci.enabledExtensionNames=names.data();
 check(xrCreateInstance(&ci,&x.instance),"xrCreateInstance");
 XrSystemGetInfo gi{XR_TYPE_SYSTEM_GET_INFO};gi.formFactor=XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
 XrSystemId system=XR_NULL_SYSTEM_ID;check(xrGetSystem(x.instance,&gi,&system),"xrGetSystem");
 XrSystemSceneMeshingPropertiesANDROID mp{XR_TYPE_SYSTEM_SCENE_MESHING_PROPERTIES_ANDROID};
 XrSystemDepthTrackingPropertiesANDROID dp{XR_TYPE_SYSTEM_DEPTH_TRACKING_PROPERTIES_ANDROID};
 if(depthEnabled)mp.next=&dp;
 XrSystemProperties sp{XR_TYPE_SYSTEM_PROPERTIES};sp.next=&mp;
 check(xrGetSystemProperties(x.instance,system,&sp),"xrGetSystemProperties");
 log<<"System "<<sp.systemName<<"\nsupportsSceneMeshing="<<mp.supportsSceneMeshing<<'\n';log.flush();
 if(!mp.supportsSceneMeshing)return;
 if(depthEnabled){log<<"supportsDepthTracking="<<dp.supportsDepthTracking<<"\n";depthEnabled=dp.supportsDepthTracking!=0;}
 auto semantic=proc<PFN_xrEnumerateSupportedSemanticLabelSetsANDROID>(x.instance,"xrEnumerateSupportedSemanticLabelSetsANDROID");
 auto tracker=proc<PFN_xrCreateSceneMeshingTrackerANDROID>(x.instance,"xrCreateSceneMeshingTrackerANDROID");
 x.destroyTracker=proc<PFN_xrDestroySceneMeshingTrackerANDROID>(x.instance,"xrDestroySceneMeshingTrackerANDROID");
 auto snapshot=proc<PFN_xrCreateSceneMeshSnapshotANDROID>(x.instance,"xrCreateSceneMeshSnapshotANDROID");
 auto destroySnapshot=proc<PFN_xrDestroySceneMeshSnapshotANDROID>(x.instance,"xrDestroySceneMeshSnapshotANDROID");
 auto states=proc<PFN_xrGetAllSubmeshStatesANDROID>(x.instance,"xrGetAllSubmeshStatesANDROID");
 auto data=proc<PFN_xrGetSubmeshDataANDROID>(x.instance,"xrGetSubmeshDataANDROID");
 auto graphics=proc<PFN_xrGetOpenGLESGraphicsRequirementsKHR>(x.instance,"xrGetOpenGLESGraphicsRequirementsKHR");
 XrGraphicsRequirementsOpenGLESKHR req{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
 check(graphics(x.instance,system,&req),"xrGetOpenGLESGraphicsRequirementsKHR");
 uint32_t blendCount=0;
 check(xrEnumerateEnvironmentBlendModes(x.instance,system,XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,0,&blendCount,nullptr),"blend modes size");
 std::vector<XrEnvironmentBlendMode> blends(blendCount);
 check(xrEnumerateEnvironmentBlendModes(x.instance,system,XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO,blendCount,&blendCount,blends.data()),"blend modes");
 auto blend=XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND;
 if(std::find(blends.begin(),blends.end(),blend)==blends.end())throw std::runtime_error("No alpha-blend passthrough; not starting immersive capture");
 x.display=eglGetDisplay(EGL_DEFAULT_DISPLAY);
 if(x.display==EGL_NO_DISPLAY||!eglInitialize(x.display,nullptr,nullptr)||!eglBindAPI(EGL_OPENGL_ES_API))throw std::runtime_error("EGL initialize failed");
 EGLint attrs[]={EGL_RENDERABLE_TYPE,EGL_OPENGL_ES3_BIT,EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_ALPHA_SIZE,8,EGL_NONE};
 EGLConfig config;EGLint configs=0;
 if(!eglChooseConfig(x.display,attrs,&config,1,&configs)||!configs)throw std::runtime_error("EGL config failed");
 EGLint ctx[]={EGL_CONTEXT_CLIENT_VERSION,3,EGL_NONE};
 x.context=eglCreateContext(x.display,config,EGL_NO_CONTEXT,ctx);
 EGLint surf[]={EGL_WIDTH,16,EGL_HEIGHT,16,EGL_NONE};x.surface=eglCreatePbufferSurface(x.display,config,surf);
 if(x.context==EGL_NO_CONTEXT||x.surface==EGL_NO_SURFACE||!eglMakeCurrent(x.display,x.surface,x.surface,x.context))throw std::runtime_error("EGL context failed");
 XrGraphicsBindingOpenGLESAndroidKHR bind{XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
 bind.display=x.display;bind.config=config;bind.context=x.context;
 XrSessionCreateInfo si{XR_TYPE_SESSION_CREATE_INFO};si.next=&bind;si.systemId=system;
 check(xrCreateSession(x.instance,&si,&x.session),"xrCreateSession");
 XrReferenceSpaceCreateInfo ri{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};ri.referenceSpaceType=XR_REFERENCE_SPACE_TYPE_LOCAL;ri.poseInReferenceSpace=identity();
 check(xrCreateReferenceSpace(x.session,&ri,&x.space),"xrCreateReferenceSpace");
 uint32_t labelCount=0;check(semantic(x.instance,system,0,&labelCount,nullptr),"label sets count");
 std::vector<XrSceneMeshSemanticLabelSetANDROID> sets(labelCount);
 check(semantic(x.instance,system,labelCount,&labelCount,sets.data()),"label sets");
 auto label=XR_SCENE_MESH_SEMANTIC_LABEL_SET_NONE_ANDROID;
 if(std::find(sets.begin(),sets.end(),XR_SCENE_MESH_SEMANTIC_LABEL_SET_DEFAULT_ANDROID)!=sets.end())label=XR_SCENE_MESH_SEMANTIC_LABEL_SET_DEFAULT_ANDROID;
 log<<"Semantic label set="<<int(label)<<"\n";log.flush();
 XrSceneMeshingTrackerCreateInfoANDROID ti{XR_TYPE_SCENE_MESHING_TRACKER_CREATE_INFO_ANDROID};ti.semanticLabelSet=label;ti.enableNormals=XR_TRUE;
 bool running=false,done=false,exitRequested=false,depthSetupAttempted=false;
 XrSessionState state=XR_SESSION_STATE_UNKNOWN;
 auto start=Clock::now(),deadline=start+std::chrono::seconds(duration+20),captureStart=deadline,nextSnapshot=start;
 Capture best;
 while(!done && Clock::now()<deadline){
  XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
  XrResult e;
  while((e=xrPollEvent(x.instance,&event))==XR_SUCCESS){
   if(event.type==XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED){
    state=reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state;
    log<<"Session state="<<int(state)<<'\n';log.flush();
    if(state==XR_SESSION_STATE_READY&&!running&&!exitRequested){
     XrSessionBeginInfo bi{XR_TYPE_SESSION_BEGIN_INFO};bi.primaryViewConfigurationType=XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
     check(xrBeginSession(x.session,&bi),"xrBeginSession");running=true;
    }else if(state==XR_SESSION_STATE_STOPPING&&running){check(xrEndSession(x.session),"xrEndSession");running=false;done=true;}
    else if(state==XR_SESSION_STATE_EXITING||state==XR_SESSION_STATE_LOSS_PENDING)done=true;
   }else if(event.type==XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING)done=true;
   else if(event.type==XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING){
    const auto* change=reinterpret_cast<const XrEventDataReferenceSpaceChangePending*>(&event);
    if(change->referenceSpaceType==XR_REFERENCE_SPACE_TYPE_LOCAL&&x.tracker){log<<"LOCAL reference-space change pending; stop to avoid mixing coordinate origins\n";cancelled=true;}
   }
   event={XR_TYPE_EVENT_DATA_BUFFER};
  }
  if(XR_FAILED(e))check(e,"xrPollEvent");
  if(done)break;
  if(cancelled || Clock::now()>=captureStart+std::chrono::seconds(duration)){
   if(!running)break;
   if(!exitRequested){check(xrRequestExitSession(x.session),"xrRequestExitSession");exitRequested=true;deadline=Clock::now()+std::chrono::seconds(5);}
  }
  if(!running){std::this_thread::sleep_for(std::chrono::milliseconds(20));continue;}
  XrFrameWaitInfo wi{XR_TYPE_FRAME_WAIT_INFO};XrFrameState fs{XR_TYPE_FRAME_STATE};
  check(xrWaitFrame(x.session,&wi,&fs),"xrWaitFrame");
  XrFrameBeginInfo fi{XR_TYPE_FRAME_BEGIN_INFO};check(xrBeginFrame(x.session,&fi),"xrBeginFrame");
  if(!exitRequested&&!cancelled&&(state==XR_SESSION_STATE_FOCUSED||state==XR_SESSION_STATE_VISIBLE)){
   if(depthEnabled&&x.tracker&&!depthSetupAttempted){depthSetupAttempted=true;try{depth.setup(x.instance,x.session,dir,log);}catch(const std::exception& ex){log<<"Native depth setup failed; continue mesh-only: "<<ex.what()<<"\n";depth.active=false;}}
   if(depth.active){try{depth.sample(x.space,fs.predictedDisplayTime,log);}catch(const std::exception& ex){log<<"Native depth sampling failed; continue mesh-only: "<<ex.what()<<"\n";depth.active=false;}}
  }
  XrFrameEndInfo end{XR_TYPE_FRAME_END_INFO};end.displayTime=fs.predictedDisplayTime;end.environmentBlendMode=blend;
  // No opaque content; leave the blend background to the XR compositor.
  check(xrEndFrame(x.session,&end),"xrEndFrame");
  if(exitRequested||cancelled)continue;
  if(state!=XR_SESSION_STATE_FOCUSED && state!=XR_SESSION_STATE_VISIBLE)continue;
  if(!x.tracker){check(tracker(x.session,&ti,&x.tracker),"xrCreateSceneMeshingTrackerANDROID");captureStart=Clock::now();deadline=captureStart+std::chrono::seconds(duration+5);log<<"Tracker created\n";log.flush();}
  if(Clock::now()<nextSnapshot)continue;
  nextSnapshot=Clock::now()+std::chrono::seconds(2);
  try{
   XrSceneMeshSnapshotCreateInfoANDROID ci2{XR_TYPE_SCENE_MESH_SNAPSHOT_CREATE_INFO_ANDROID};
   ci2.baseSpace=x.space;ci2.time=fs.predictedDisplayTime;
   ci2.boundingBox.center=identity();ci2.boundingBox.extents={12.f,8.f,12.f};
   XrSceneMeshSnapshotCreationResultANDROID sr{XR_TYPE_SCENE_MESH_SNAPSHOT_CREATION_RESULT_ANDROID};
   XrResult rr=snapshot(x.tracker,&ci2,&sr);
   Snapshot snap{sr.snapshot,destroySnapshot};check(rr,"xrCreateSceneMeshSnapshotANDROID");
   log<<"Tracking state="<<int(sr.trackingState)<<'\n';
   if(!snap.handle || sr.trackingState!=XR_SCENE_MESH_TRACKING_STATE_TRACKING_ANDROID){log.flush();continue;}
   uint32_t n=0;check(states(snap.handle,0,&n,nullptr),"submesh state count");
   if(n>20000)throw std::runtime_error("Submesh count safety cap");
   std::vector<XrSceneSubmeshStateANDROID> ss(n,{XR_TYPE_SCENE_SUBMESH_STATE_ANDROID});
   if(n)check(states(snap.handle,n,&n,ss.data()),"submesh states");
   ss.resize(n);
   Capture current;current.time=fs.predictedDisplayTime;
   for(const auto& st:ss){
    if(cancelled)break;
    XrSceneSubmeshDataANDROID d{XR_TYPE_SCENE_SUBMESH_DATA_ANDROID};d.submeshId=st.submeshId;
    auto result=data(snap.handle,1,&d);
    if(XR_FAILED(result) && result!=XR_ERROR_SIZE_INSUFFICIENT){current.skipped++;continue;}
    if(!d.vertexCountOutput||!d.indexCountOutput||current.vertices+d.vertexCountOutput>2000000||current.indices+d.indexCountOutput>6000000){current.skipped++;continue;}
    Mesh m;m.state=st;
    m.vertices.resize(d.vertexCountOutput);m.normals.resize(d.vertexCountOutput);m.labels.resize(d.vertexCountOutput);
    m.indices.resize(d.indexCountOutput);
    d.vertexCapacityInput=d.vertexCountOutput;d.indexCapacityInput=d.indexCountOutput;
    d.vertexCountOutput=0;d.indexCountOutput=0;
    d.vertexPositions=m.vertices.data();d.vertexNormals=m.normals.data();d.vertexSemantics=m.labels.data();d.indices=m.indices.data();
    result=data(snap.handle,1,&d);
    if(XR_FAILED(result)||d.vertexCountOutput>m.vertices.size()||d.indexCountOutput>m.indices.size()||!d.vertexCountOutput||!d.indexCountOutput||d.indexCountOutput%3){current.skipped++;continue;}
    m.vertices.resize(d.vertexCountOutput);m.normals.resize(d.vertexCountOutput);m.labels.resize(d.vertexCountOutput);m.indices.resize(d.indexCountOutput);
    bool valid=finite(st.submeshPoseInBaseSpace.position);
    for(size_t i=0;i<m.vertices.size()&&valid;i++){
     auto p=rotated(st.submeshPoseInBaseSpace.orientation,m.vertices[i]);auto t=st.submeshPoseInBaseSpace.position;
     m.vertices[i]={p.x+t.x,p.y+t.y,p.z+t.z};
     m.normals[i]=rotated(st.submeshPoseInBaseSpace.orientation,m.normals[i]);
     valid=finite(m.vertices[i])&&finite(m.normals[i]);
    }
    if(!valid||std::any_of(m.indices.begin(),m.indices.end(),[&](uint32_t idx){return idx>=m.vertices.size();})){current.skipped++;continue;}
    current.vertices+=m.vertices.size();current.indices+=m.indices.size();current.meshes.push_back(std::move(m));
   }
   log<<"Snapshot vertices="<<current.vertices<<" triangles="<<current.indices/3<<" submeshes="<<current.meshes.size()<<" skipped="<<current.skipped<<'\n';log.flush();
   // Keep the newest complete, nonempty tracking snapshot rather than stacking duplicates.
   if(current.vertices&&current.indices&&!cancelled)best=std::move(current);
  }catch(const std::exception& e2){log<<"Snapshot error: "<<e2.what()<<'\n';log.flush();}
 }
 log<<"Cancelled="<<cancelled<<"\n";
 if(best.vertices)writeMesh(dir,best,log);else log<<"No nonempty tracking snapshot received\n";
 if(combined){
  depth.finish(log);bool hybridDone=false;
  try{writeHybrid(dir,best,depth,log);hybridDone=true;}catch(const std::exception& e){log<<"Hybrid fusion unavailable; original exports retained: "<<e.what()<<"\n";}
  if(hybridDone)try{writeTsdf(dir,best,depth,log);}catch(const std::exception& e){log<<"TSDF unavailable; original and hybrid exports retained: "<<e.what()<<"\n";}
 }
 log<<"Coordinate frame: same LOCAL XrSpace for mesh and native depth; no registration correction. Depth pose is runtime-provided, exposure and predicted display timestamps saved separately. Axial top-down projection validated against V4.6 mesh; absolute accuracy unverified.\n";
}
extern "C" JNIEXPORT void JNICALL Java_com_anthkeller_xrcameraprobe_MeshActivity_cancelNative(JNIEnv*,jobject){cancelled=true;}
extern "C" JNIEXPORT jstring JNICALL Java_com_anthkeller_xrcameraprobe_MeshActivity_scanNative(JNIEnv* env,jobject activity,jstring path,jint duration,jboolean combined){
 cancelled=false;
 const char* c=env->GetStringUTFChars(path,nullptr);if(!c)return nullptr;std::string dir(c);env->ReleaseStringUTFChars(path,c);
 std::ofstream log(dir+"/report.txt",std::ios::trunc);
 std::string result;
 try{log<<"Galaxy XR V4.9 extended capture + combined surfaces\n";run(env,activity,dir,std::clamp(int(duration),30,90),combined==JNI_TRUE,log);result="Native capture finished; see report";}
 catch(const std::exception& e){result=std::string("Native mesh probe: ")+e.what();log<<result<<'\n';}
 log.flush();return env->NewStringUTF(result.c_str());
}

