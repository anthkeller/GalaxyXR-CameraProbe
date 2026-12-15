#include <jni.h>
#include <vector>
#include <unordered_map>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <memory>
#include <new>
struct Cell { uint64_t key=0; float x=0,y=0,z=0,w=0; };
struct Chunk { std::vector<Cell> a; size_t n=0; };
struct Scan { std::unordered_map<uint64_t,Chunk> chunks; uint64_t n=0,obs=0,capdrop=0,memdrop=0,bytes=0,peak=0; int cap; static constexpr uint64_t budget=768ull<<20; explicit Scan(int c):cap(c){} };
static size_t slot(uint64_t k,const std::vector<Cell>& a){uint64_t z=k;z=(z^(z>>33))*0xff51afd7ed558ccdULL;z=(z^(z>>33))*0xc4ceb9fe1a85ec53ULL;z^=z>>33;size_t i=z&(a.size()-1);while(a[i].key&&a[i].key!=k)i=(i+1)&(a.size()-1);return i;}
static uint64_t pack(int64_t x,int64_t y,int64_t z){return ((uint64_t(x)&2097151)<<42)|((uint64_t(y)&2097151)<<21)|(uint64_t(z)&2097151);}
static bool grow(Scan& s,Chunk& c){size_t next=c.a.empty()?256:c.a.size()*2;uint64_t b=next*sizeof(Cell);if(s.bytes+b>Scan::budget)return false;try{std::vector<Cell> a(next);s.peak=std::max(s.peak,s.bytes+b);for(auto& v:c.a)if(v.key)a[slot(v.key,a)]=v;s.bytes+=b-c.a.size()*sizeof(Cell);c.a.swap(a);return true;}catch(const std::bad_alloc&){return false;}}
#define FN(x) Java_com_anthkeller_xrcameraprobe_NativeCloud_##x
extern "C" JNIEXPORT jlong JNICALL FN(create)(JNIEnv*,jobject,jint cap){try{return reinterpret_cast<jlong>(new Scan(cap));}catch(...){return 0;}}
extern "C" JNIEXPORT void JNICALL FN(destroy)(JNIEnv*,jobject,jlong h){delete reinterpret_cast<Scan*>(h);}
extern "C" JNIEXPORT void JNICALL FN(addNative)(JNIEnv* env,jobject,jlong handle,jfloatArray points,jint count){auto& s=*reinterpret_cast<Scan*>(handle);auto* p=env->GetFloatArrayElements(points,nullptr);if(!p)return;for(int i=0;i<count;i++){auto* v=p+i*7;int64_t x=v[0],y=v[1],z=v[2];uint64_t k=pack(x,y,z)+1,ck=pack(x>>6,y>>6,z>>6);s.obs++;try{auto it=s.chunks.find(ck);if(it==s.chunks.end()){if(s.n>=uint64_t(s.cap)){s.capdrop++;continue;}if(s.bytes+256*sizeof(Cell)>Scan::budget){s.memdrop++;continue;}it=s.chunks.try_emplace(ck).first;}auto& c=it->second;if(c.a.empty()&&!grow(s,c)){s.memdrop++;continue;}size_t j=slot(k,c.a);if(!c.a[j].key){if(s.n>=uint64_t(s.cap)){s.capdrop++;continue;}if(c.n*10>=c.a.size()*7){if(!grow(s,c)){s.memdrop++;continue;}j=slot(k,c.a);}c.a[j]={k,v[3],v[4],v[5],v[6]};c.n++;s.n++;}else{auto& a=c.a[j];float t=v[6]/(a.w+v[6]);a.x+=(v[3]-a.x)*t;a.y+=(v[4]-a.y)*t;a.z+=(v[5]-a.z)*t;a.w+=v[6];}}catch(const std::bad_alloc&){s.memdrop++;}}env->ReleaseFloatArrayElements(points,p,JNI_ABORT);}
extern "C" JNIEXPORT jlongArray JNICALL FN(stats)(JNIEnv* e,jobject,jlong h){auto& s=*reinterpret_cast<Scan*>(h);jlong v[]={jlong(s.n),jlong(s.obs),jlong(s.capdrop),jlong(s.memdrop),jlong(s.chunks.size()),jlong(s.bytes),jlong(s.peak)};auto a=e->NewLongArray(7);if(a)e->SetLongArrayRegion(a,0,7,v);return a;}
extern "C" JNIEXPORT void JNICALL FN(exportNative)(JNIEnv* e,jobject,jlong h,jobject out,jint color){auto& s=*reinterpret_cast<Scan*>(h);float lo=INFINITY,hi=-INFINITY;for(auto& kv:s.chunks)for(auto& a:kv.second.a)if(a.key){lo=std::min(lo,a.y);hi=std::max(hi,a.y);}auto cls=e->GetObjectClass(out);auto write=e->GetMethodID(cls,"write","([BII)V");auto buf=e->NewByteArray(15*4096);if(!buf||!write)return;std::vector<jbyte> data(15*4096);int n=0;auto flush=[&](){e->SetByteArrayRegion(buf,0,n,data.data());e->CallVoidMethod(out,write,buf,0,n);n=0;};for(auto& kv:s.chunks)for(auto& a:kv.second.a)if(a.key){float t=std::clamp((a.y-lo)/std::max(.001f,hi-lo),0.f,1.f);float xyz[]={a.x,a.y,a.z};for(float f:xyz){uint32_t bits;__builtin_memcpy(&bits,&f,4);for(int b=0;b<4;b++)data[n++]=jbyte(bits>>(8*b));}if(color>=0){data[n++]=jbyte(color>>16);data[n++]=jbyte(color>>8);data[n++]=jbyte(color);}else{data[n++]=jbyte(int(255*t));data[n++]=jbyte(int(255*(1-std::abs(2*t-1))));data[n++]=jbyte(int(255*(1-t)));}if(n==int(data.size())){flush();if(e->ExceptionCheck())return;}}if(n)flush();}
