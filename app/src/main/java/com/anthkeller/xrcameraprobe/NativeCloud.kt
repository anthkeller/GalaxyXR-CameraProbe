package com.anthkeller.xrcameraprobe
import java.io.OutputStream
class NativeCloud(cap:Int):AutoCloseable {
 companion object { init { System.loadLibrary("xrcloud") } }
 private var handle=create(cap).also{check(it!=0L)}
 private external fun create(cap:Int):Long
 private external fun destroy(h:Long)
 private external fun addNative(h:Long,p:FloatArray,n:Int)
 private external fun stats(h:Long):LongArray
 private external fun exportNative(h:Long,out:OutputStream,color:Int)
 fun add(p:FloatArray,n:Int)=addNative(handle,p,n)
 fun snapshot()=stats(handle)
 fun write(out:OutputStream,color:Int=-1)=exportNative(handle,out,color)
 override fun close(){if(handle!=0L){destroy(handle);handle=0}}
}
