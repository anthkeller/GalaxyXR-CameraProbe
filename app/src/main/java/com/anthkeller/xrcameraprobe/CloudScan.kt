package com.anthkeller.xrcameraprobe
import java.nio.FloatBuffer
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.io.OutputStream
import kotlin.math.*
import androidx.xr.runtime.math.Pose
import androidx.xr.runtime.math.FieldOfView

class CloudScan(val voxel:Float,val threshold:Int,val sampling:Int=25,val capacity:Int=2000000, useNative:Boolean=true) {
 private val native=if(useNative) try{NativeCloud(capacity)}catch(e:LinkageError){null}catch(e:Exception){null} else null
 private var nativeStats=LongArray(7)
 val engine get()=if(native!=null) "C++" else "Kotlin"
 val nativeBytes get()=nativeStats[5]
 val nativePeak get()=nativeStats[6]
 fun close(){native?.close()}
 private class Chunk { var keys=LongArray(1024);var values=FloatArray(4096);var count=0 }
 private val chunks=HashMap<Long,Chunk>()
 private var count=0
 var observations=0L; private set
 var capacityDrops=0L; private set
 var memoryDrops=0L; private set
 val capped get()=capacityDrops+memoryDrops
 val memoryLimited get()=memoryDrops>0
 val chunkCount get()=if(native!=null)nativeStats[4].toInt() else chunks.size
 val size get()=if(native!=null)nativeStats[0].toInt() else count
 private fun slot(key:Long, table:LongArray):Int {
  var z=key;z=(z xor (z ushr 33))*-49064778989728563L;z=(z xor (z ushr 33))*-4265267296055464877L;z=z xor (z ushr 33)
  var i=z.toInt() and (table.size-1)
  while(table[i]!=0L && table[i]!=key)i=(i+1) and (table.size-1)
  return i
 }
 private fun reserve(bytes:Long):Boolean {val rt=Runtime.getRuntime();return rt.maxMemory()-(rt.totalMemory()-rt.freeMemory())>=bytes+64L*1024*1024}
 private fun grow(ch:Chunk):Boolean {
  val next=ch.keys.size*2
  if(next<=0 || !reserve(next.toLong()*24))return false
  val nk=LongArray(next);val nv=FloatArray(next*4)
  for(i in ch.keys.indices)if(ch.keys[i]!=0L){val j=slot(ch.keys[i],nk);nk[j]=ch.keys[i];System.arraycopy(ch.values,i*4,nv,j*4,4)}
  ch.keys=nk;ch.values=nv;return true
 }
 fun add(b:FloatBuffer,c:ByteBuffer?,w:Int,h:Int,pose:Pose,fov:FieldOfView) {
  require(w>0 && h>0 && b.limit()>=w.toLong()*h) {"Unexpected depth layout"}
  val tx=pose.translation.x.toDouble();val ty=pose.translation.y.toDouble();val tz=pose.translation.z.toDouble()
  val qx=pose.rotation.x.toDouble();val qy=pose.rotation.y.toDouble();val qz=pose.rotation.z.toDouble();val qw=pose.rotation.w.toDouble()
  val norm=sqrt(qx*qx+qy*qy+qz*qz+qw*qw);require(norm in 0.9..1.1)
  val a=qx/norm;val e=qy/norm;val g=qz/norm;val j=qw/norm
  val l=tan(fov.angleLeft.toDouble());val r=tan(fov.angleRight.toDouble());val u=tan(fov.angleUp.toDouble());val d=tan(fov.angleDown.toDouble())
  require(listOf(tx,ty,tz,l,r,u,d).all{it.isFinite()} && l<r && d<u) {"Invalid viewpoint"}
  val batch=if(native!=null)FloatArray(w*h*7) else null;var batchCount=0
  for(y in 0 until h step (if(sampling==25) 2 else 1)) for(x in 0 until w step (if(sampling==100) 1 else 2)){
   val sx=if(sampling==50) x+(y and 1) else x;if(sx>=w)continue
   val i=y*w+sx;val z=b.get(i).toDouble();val conf=if(c!=null&&i<c.limit()) c.get(i).toInt() and 255 else 255
   if(!z.isFinite()||z<0.1||z>6||conf<threshold)continue
   val px=(l+(r-l)*(sx+0.5)/w)*z;val py=(u+(d-u)*(y+0.5)/h)*z;val pz=-z
   val vx=2*(e*pz-g*py);val vy=2*(g*px-a*pz);val vz=2*(a*py-e*px)
   val xx=(px+j*vx+e*vz-g*vy+tx).toFloat();val yy=(py+j*vy+g*vx-a*vz+ty).toFloat();val zz=(pz+j*vz+a*vy-e*vx+tz).toFloat()
   val ix=floor(xx/voxel).toLong();val iy=floor(yy/voxel).toLong();val iz=floor(zz/voxel).toLong()
   if(ix !in -1048576L..1048575L||iy !in -1048576L..1048575L||iz !in -1048576L..1048575L)continue
   if(batch!=null){val o=batchCount++*7;batch[o]=ix.toFloat();batch[o+1]=iy.toFloat();batch[o+2]=iz.toFloat();batch[o+3]=xx;batch[o+4]=yy;batch[o+5]=zz;batch[o+6]=max(1,conf)/255f;continue}
   val key=((ix and 2097151L) shl 42) or ((iy and 2097151L) shl 21) or (iz and 2097151L)
   val weight=max(1,conf)/255f;val encoded=key+1;observations++
   val ck=((ix shr 6 and 2097151L) shl 42) or ((iy shr 6 and 2097151L) shl 21) or (iz shr 6 and 2097151L)
   var ch=chunks[ck]
   if(ch==null){if(count>=capacity){capacityDrops++;continue};if(!reserve(24576)){memoryDrops++;continue};ch=Chunk();chunks[ck]=ch}
   var idx=slot(encoded,ch.keys)
   if(ch.keys[idx]==0L){
    if(count>=capacity){capacityDrops++;continue}
    if(ch.count>=ch.keys.size*0.7){if(!grow(ch)){memoryDrops++;continue};idx=slot(encoded,ch.keys)}
    ch.keys[idx]=encoded;val o=idx*4;ch.values[o]=xx;ch.values[o+1]=yy;ch.values[o+2]=zz;ch.values[o+3]=weight;ch.count++;count++
   }else{val o=idx*4;val t=weight/(ch.values[o+3]+weight);ch.values[o]+=(xx-ch.values[o])*t;ch.values[o+1]+=(yy-ch.values[o+1])*t;ch.values[o+2]+=(zz-ch.values[o+2])*t;ch.values[o+3]+=weight}
  }
  if(batch!=null){native!!.add(batch,batchCount);nativeStats=native.snapshot();observations=nativeStats[1];capacityDrops=nativeStats[2];memoryDrops=nativeStats[3]}
 }
 fun write(out:OutputStream){
  writeHeader(out,size)
  writeVertices(out)
 }
 fun writeVertices(out:OutputStream,color:Int=-1){
  if(native!=null){native.write(out,color);return}
  var lo=Float.POSITIVE_INFINITY;var hi=Float.NEGATIVE_INFINITY;for(ch in chunks.values)for(i in ch.keys.indices)if(ch.keys[i]!=0L){lo=min(lo,ch.values[i*4+1]);hi=max(hi,ch.values[i*4+1])}
  val b=ByteBuffer.allocate(15).order(ByteOrder.LITTLE_ENDIAN)
  for(ch in chunks.values)for(i in ch.keys.indices){if(ch.keys[i]==0L)continue;val values=ch.values;val o=i*4;val t=((values[o+1]-lo)/max(0.001f,hi-lo)).coerceIn(0f,1f);b.clear();b.putFloat(values[o]);b.putFloat(values[o+1]);b.putFloat(values[o+2]);if(color>=0){b.put((color shr 16).toByte());b.put((color shr 8).toByte());b.put(color.toByte())}else{b.put((255*t).toInt().toByte());b.put((255*(1-abs(2*t-1))).toInt().toByte());b.put((255*(1-t)).toInt().toByte())};out.write(b.array())}
 }
 companion object {
  fun writeHeader(out:OutputStream,count:Int){
   out.write(("ply\nformat binary_little_endian 1.0\nelement vertex "+count+"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").toByteArray())
  }
 }
}
