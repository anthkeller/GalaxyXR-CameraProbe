package com.anthkeller.xrcameraprobe
import java.nio.FloatBuffer
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.io.OutputStream
import kotlin.math.*

class CloudScan(val voxel:Float,val threshold:Int,val sampling:Int=25,val capacity:Int=2000000) {
 private var keys=LongArray(65536)
 private var values=FloatArray(65536*4)
 private var count=0
 var observations=0L; private set
 var capped=0L; private set
 var memoryLimited=false; private set
 val size get()=count
 private fun slot(key:Long, table:LongArray):Int {
  var z=key;z=(z xor (z ushr 33))*-49064778989728563L;z=(z xor (z ushr 33))*-4265267296055464877L;z=z xor (z ushr 33)
  var i=z.toInt() and (table.size-1)
  while(table[i]!=0L && table[i]!=key)i=(i+1) and (table.size-1)
  return i
 }
 private fun grow():Boolean {
  val rt=Runtime.getRuntime();val next=keys.size*2
  if(next<=0 || rt.maxMemory()-(rt.totalMemory()-rt.freeMemory()) < next.toLong()*24+64L*1024*1024){memoryLimited=true;return false}
  val nk=LongArray(next);val nv=FloatArray(next*4)
  for(i in keys.indices)if(keys[i]!=0L){val j=slot(keys[i],nk);nk[j]=keys[i];System.arraycopy(values,i*4,nv,j*4,4)}
  keys=nk;values=nv;memoryLimited=false;return true
 }
 private fun numbers(s:String)=Regex("[-+]?(?:[0-9]*\\.[0-9]+|[0-9]+)(?:[eE][-+]?[0-9]+)?").findAll(s).map{it.value.toDouble()}.toList()
 fun add(b:FloatBuffer,c:ByteBuffer?,w:Int,h:Int,pose:String,fov:String) {
  val p=numbers(pose); val f=numbers(fov)
  require(p.size==7 && f.size==4 && w>0 && h>0 && b.limit()>=w*h) {"Unexpected pose/FOV or depth layout"}
  val (tx,ty,tz)=p
  val qx=p[3];val qy=p[4];val qz=p[5];val qw=p[6]
  val norm=sqrt(qx*qx+qy*qy+qz*qz+qw*qw); require(norm in 0.9..1.1)
  val a=qx/norm;val e=qy/norm;val g=qz/norm;val j=qw/norm
  val l=tan(f[0]);val r=tan(f[1]);val u=tan(f[2]);val d=tan(f[3])
  for(y in 0 until h step (if(sampling==25) 2 else 1)) for(x in 0 until w step (if(sampling==100) 1 else 2)){
   val sx=if(sampling==50) x+(y and 1) else x;if(sx>=w)continue
   val i=y*w+sx;val z=b.get(i).toDouble();val conf=if(c!=null&&i<c.limit()) c.get(i).toInt() and 255 else 255
   if(!z.isFinite()||z<0.1||z>6||conf<threshold)continue
   val px=(l+(r-l)*(sx+0.5)/w)*z;val py=(u+(d-u)*(y+0.5)/h)*z;val pz=-z
   val vx=2*(e*pz-g*py);val vy=2*(g*px-a*pz);val vz=2*(a*py-e*px)
   val xx=(px+j*vx+e*vz-g*vy+tx).toFloat();val yy=(py+j*vy+g*vx-a*vz+ty).toFloat();val zz=(pz+j*vz+a*vy-e*vx+tz).toFloat()
   val ix=floor(xx/voxel).toLong();val iy=floor(yy/voxel).toLong();val iz=floor(zz/voxel).toLong()
   if(ix !in -1048576L..1048575L||iy !in -1048576L..1048575L||iz !in -1048576L..1048575L)continue
   val key=((ix and 2097151L) shl 42) or ((iy and 2097151L) shl 21) or (iz and 2097151L)
   val weight=max(1,conf)/255f;val encoded=key+1;var idx=slot(encoded,keys);observations++
   if(keys[idx]==0L){
    if(count>=capacity){capped++;continue}
    if(count>=keys.size*0.7){if(!grow()){capped++;continue};idx=slot(encoded,keys)}
    keys[idx]=encoded;val o=idx*4;values[o]=xx;values[o+1]=yy;values[o+2]=zz;values[o+3]=weight;count++
   }else{val o=idx*4;val t=weight/(values[o+3]+weight);values[o]+=(xx-values[o])*t;values[o+1]+=(yy-values[o+1])*t;values[o+2]+=(zz-values[o+2])*t;values[o+3]+=weight}
  }
 }
 fun write(out:OutputStream){
  var lo=Float.POSITIVE_INFINITY;var hi=Float.NEGATIVE_INFINITY;for(i in keys.indices)if(keys[i]!=0L){lo=min(lo,values[i*4+1]);hi=max(hi,values[i*4+1])}
  out.write(("ply\nformat binary_little_endian 1.0\nelement vertex "+size+"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").toByteArray())
  val b=ByteBuffer.allocate(15).order(ByteOrder.LITTLE_ENDIAN)
  for(i in keys.indices){if(keys[i]==0L)continue;val o=i*4;val t=((values[o+1]-lo)/max(0.001f,hi-lo)).coerceIn(0f,1f);b.clear();b.putFloat(values[o]);b.putFloat(values[o+1]);b.putFloat(values[o+2]);b.put((255*t).toInt().toByte());b.put((255*(1-abs(2*t-1))).toInt().toByte());b.put((255*(1-t)).toInt().toByte());out.write(b.array())}
 }
}
