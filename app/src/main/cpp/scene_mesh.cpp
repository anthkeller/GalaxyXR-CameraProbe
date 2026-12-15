#include <jni.h>
#include <EGL/egl.h>
#define XR_USE_PLATFORM_ANDROID
#define XR_USE_GRAPHICS_API_OPENGL_ES
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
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
static void run(JNIEnv* env,jobject activity,const std::string& dir,int duration,std::ofstream& log){
 XrResources x;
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
 const char* names[]={XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME,XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME,scene};
 for(auto name:names)if(!has(name))throw std::runtime_error(std::string("Missing extension ")+name);
 XrInstanceCreateInfoAndroidKHR ai{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
 ai.applicationVM=vm;ai.applicationActivity=activity;
 XrInstanceCreateInfo ci{XR_TYPE_INSTANCE_CREATE_INFO};ci.next=&ai;
 std::snprintf(ci.applicationInfo.applicationName,XR_MAX_APPLICATION_NAME_SIZE,"GalaxyXR Scene Mesh");
 std::snprintf(ci.applicationInfo.engineName,XR_MAX_ENGINE_NAME_SIZE,"Native mesh probe");
 ci.applicationInfo.applicationVersion=45;ci.applicationInfo.apiVersion=XR_MAKE_VERSION(1,0,0);
 ci.enabledExtensionCount=3;ci.enabledExtensionNames=names;
 check(xrCreateInstance(&ci,&x.instance),"xrCreateInstance");
 XrSystemGetInfo gi{XR_TYPE_SYSTEM_GET_INFO};gi.formFactor=XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
 XrSystemId system=XR_NULL_SYSTEM_ID;check(xrGetSystem(x.instance,&gi,&system),"xrGetSystem");
 XrSystemSceneMeshingPropertiesANDROID mp{XR_TYPE_SYSTEM_SCENE_MESHING_PROPERTIES_ANDROID};
 XrSystemProperties sp{XR_TYPE_SYSTEM_PROPERTIES};sp.next=&mp;
 check(xrGetSystemProperties(x.instance,system,&sp),"xrGetSystemProperties");
 log<<"System "<<sp.systemName<<"\nsupportsSceneMeshing="<<mp.supportsSceneMeshing<<'\n';log.flush();
 if(!mp.supportsSceneMeshing)return;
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
 bool running=false,done=false,exitRequested=false;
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
}
extern "C" JNIEXPORT void JNICALL Java_com_anthkeller_xrcameraprobe_MeshActivity_cancelNative(JNIEnv*,jobject){cancelled=true;}
extern "C" JNIEXPORT jstring JNICALL Java_com_anthkeller_xrcameraprobe_MeshActivity_scanNative(JNIEnv* env,jobject activity,jstring path,jint duration){
 cancelled=false;
 const char* c=env->GetStringUTFChars(path,nullptr);if(!c)return nullptr;std::string dir(c);env->ReleaseStringUTFChars(path,c);
 std::ofstream log(dir+"/report.txt",std::ios::trunc);
 std::string result;
 try{log<<"Galaxy XR V4.5 native scene mesh\n";run(env,activity,dir,duration,log);result="Native mesh probe finished; see report";}
 catch(const std::exception& e){result=std::string("Native mesh probe: ")+e.what();log<<result<<'\n';}
 log.flush();return env->NewStringUTF(result.c_str());
}
