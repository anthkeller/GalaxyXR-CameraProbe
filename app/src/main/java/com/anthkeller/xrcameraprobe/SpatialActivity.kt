package com.anthkeller.xrcameraprobe
import android.os.Bundle
import android.os.SystemClock
import android.content.pm.PackageManager
import android.widget.*
import androidx.activity.ComponentActivity
import androidx.lifecycle.lifecycleScope
import androidx.xr.runtime.*
import androidx.xr.arcore.Depth
import androidx.xr.arcore.RenderViewpoint
import kotlinx.coroutines.*
import java.io.File

class SpatialActivity : ComponentActivity() {
 private lateinit var output: TextView
 private var session: Session? = null
 private var job: Job? = null
 private val permissions = arrayOf("android.permission.SCENE_UNDERSTANDING_FINE","android.permission.HEAD_TRACKING")
 private fun log(s:String) { output.append(s+"\n"); File(filesDir,"spatial_report.txt").appendText(s+"\n") }
 override fun onCreate(savedInstanceState: Bundle?) {
  super.onCreate(savedInstanceState)
  val layout=LinearLayout(this).apply { orientation=LinearLayout.VERTICAL }
  val scroll=ScrollView(this); scroll.addView(layout); setContentView(scroll)
  fun button(label:String, action:()->Unit) { layout.addView(Button(this).apply { text=label; setOnClickListener { action() } }) }
  button("Request spatial permissions") { requestPermissions(permissions, 71) }
  button("Test raw stereo depth") { probe(false) }
  button("Test smooth stereo depth") { probe(true) }
  button("Stop spatial test") { job?.cancel() }
  button("Return to camera probe") { finish() }
  output=TextView(this); layout.addView(output)
  log("Jetpack XR spatial diagnostic; depth and viewpoint samples are not guaranteed synchronized")
 }
 private fun probe(smooth:Boolean) {
  if(job?.isActive==true)return
  if(permissions.any { checkSelfPermission(it)!=PackageManager.PERMISSION_GRANTED }) { requestPermissions(permissions,71); log("Grant permissions then retry"); return }
  job=lifecycleScope.launch {
   try {
    val s=session ?: run {
     val result=withContext(Dispatchers.IO) { Session.create(this@SpatialActivity) }
     log("Session creation: "+result)
     if(result !is SessionCreateSuccess)return@launch
     result.session.also { session=it }
    }
    val config=Config.Builder(s.config).setDepthEstimation(if(smooth) DepthEstimationMode.SMOOTH_ONLY else DepthEstimationMode.RAW_ONLY).setDeviceTracking(DeviceTrackingMode.SPATIAL).build()
    val result=s.configure(config); log("Configure: "+result)
    if(result !is SessionConfigureSuccess)return@launch
    val left=Depth.left(s); val right=Depth.right(s)
    val lv=RenderViewpoint.left(s); val rv=RenderViewpoint.right(s)
    repeat(20) {
     delay(500)
     for((eye,depth,view) in listOf(Triple("left",left,lv),Triple("right",right,rv))) {
      val d=depth.state.value; val v=view.state.value
      val b=(if(smooth)d.smoothDepthMap else d.rawDepthMap)?.duplicate()
      val c=(if(smooth)d.smoothConfidenceMap else d.rawConfidenceMap)?.duplicate()
      var valid=0; var confident=0; var min=Float.POSITIVE_INFINITY; var max=0f
      if(b!=null) for(i in 0 until b.limit()) { val x=b.get(i); if(x.isFinite()&&x>0f){valid++;min=minOf(min,x);max=maxOf(max,x);if(c!=null&&i<c.limit()&&(c.get(i).toInt() and 255)>=128)confident++} }
      log("t="+SystemClock.elapsedRealtimeNanos()+" eye="+eye+" size="+d.width+"x"+d.height+" valid="+valid+" confident="+confident+" min="+min+" max="+max+" pose="+v.pose+" fov="+v.fieldOfView)
     }
    }
    log("Spatial test complete")
   } catch(e:CancellationException){throw e} catch(e:Throwable){log("Spatial error: "+e.stackTraceToString())}
  }
 }
 override fun onPause(){job?.cancel();super.onPause()}
}
