package com.anthkeller.xrcameraprobe
import android.os.Bundle
import android.os.SystemClock
import android.content.pm.PackageManager
import android.widget.*
import androidx.activity.ComponentActivity
import androidx.lifecycle.lifecycleScope
import androidx.xr.runtime.*
import androidx.xr.runtime.math.Pose
import androidx.xr.runtime.math.FieldOfView
import androidx.xr.arcore.Depth
import androidx.xr.arcore.RenderViewpoint
import kotlinx.coroutines.*
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import android.content.Intent
import android.net.Uri
import java.util.zip.ZipOutputStream
import java.util.zip.ZipEntry

class SpatialActivity : ComponentActivity() {
 private lateinit var output: TextView
 private var session: Session? = null
 private var job: Job? = null
 private var captureDir: File? = null
 private var calibrationDir: File? = null
 private var exporting = false
 private var recording = false
 private var cloud:CloudScan?=null
 private var leftCloud:CloudScan?=null
 private var rightCloud:CloudScan?=null
 private var scanActive=false
 private var voxel=0.02f
 private var threshold=128
 private var sampling=25
 private var capacity=2000000
 private var scanSummary=""
 private var peakHeap=0L
 private var scanStarted=0L
 private lateinit var status:TextView
 private val plyPicker=registerForActivityResult(androidx.activity.result.contract.ActivityResultContracts.CreateDocument("application/octet-stream")) { uri ->
  val model=cloud
  if(uri!=null && model!=null && job?.isCompleted!=false && !exporting){
   exporting=true
   lifecycleScope.launch { try { withContext(Dispatchers.IO){ val out=contentResolver.openOutputStream(uri,"w")?:error("Cannot open PLY");out.buffered().use{model.write(it)} };log("PLY exported: "+model.size+" points") } catch(e:Throwable){log("PLY export failed: "+e.message)} finally{exporting=false} }
  }
 }
 private val picker = registerForActivityResult(androidx.activity.result.contract.ActivityResultContracts.CreateDocument("application/zip")) { uri -> if(uri!=null) exportCapture(uri) }
 private val permissions = arrayOf("android.permission.SCENE_UNDERSTANDING_FINE","android.permission.HEAD_TRACKING")
 private fun log(s:String) { output.append(s+"\n"); File(filesDir,"spatial_report.txt").appendText(s+"\n") }
 override fun onCreate(savedInstanceState: Bundle?) {
  super.onCreate(savedInstanceState)
  val layout=LinearLayout(this).apply { orientation=LinearLayout.VERTICAL }
  val scroll=ScrollView(this); scroll.addView(layout); setContentView(scroll)
  fun button(label:String, action:()->Unit) { layout.addView(Button(this).apply { text=label; setOnClickListener { action() } }) }
  status=TextView(this);layout.addView(status)
  val resolution=Spinner(this);resolution.adapter=ArrayAdapter(this,android.R.layout.simple_spinner_dropdown_item,listOf("20 mm voxel","10 mm voxel","5 mm voxel"));layout.addView(resolution)
  val confidence=Spinner(this);confidence.adapter=ArrayAdapter(this,android.R.layout.simple_spinner_dropdown_item,listOf("Confidence 128","Confidence 64","Confidence 192"));layout.addView(confidence)
  val quality=Spinner(this);quality.adapter=ArrayAdapter(this,android.R.layout.simple_spinner_dropdown_item,listOf("Standard: 25%, 2M","High detail: 50%, 5M","Maximum: 100%, 10M","Experimental: 100%, 20M"));layout.addView(quality)
  val nativeToggle=Switch(this).apply{text="Native C++ fusion (experimental)";isChecked=true};layout.addView(nativeToggle)
  val eyeMode=Spinner(this);eyeMode.adapter=ArrayAdapter(this,android.R.layout.simple_spinner_dropdown_item,listOf("Stereo","Left eye only","Right eye only"));layout.addView(eyeMode)
  val stationary=Switch(this).apply{text="Stationary diagnostic (hold headset still, 10 seconds)";isChecked=false};layout.addView(stationary)
  button("Start 3D scan (smooth depth)") { if(job?.isCompleted!=false && !exporting){voxel=listOf(0.02f,0.01f,0.005f)[resolution.selectedItemPosition];threshold=listOf(128,64,192)[confidence.selectedItemPosition];sampling=listOf(25,50,100,100)[quality.selectedItemPosition];capacity=listOf(2000000,5000000,10000000,20000000)[quality.selectedItemPosition];probe(true,false,true,nativeToggle.isChecked,eyeMode.selectedItemPosition,stationary.isChecked)} }
  button("Start V4.4 stereo calibration (10 seconds)") { if(job?.isCompleted!=false && !exporting){voxel=0.01f;threshold=128;sampling=50;capacity=2000000;probe(true,false,true,true,0,true,true)} }
  button("Export paired calibration ZIP") { if(job?.isCompleted==false||exporting)log("Wait for calibration to finish") else if((leftCloud?.size?:0)==0||(rightCloud?.size?:0)==0||calibrationDir==null)log("Run paired calibration first") else calibrationPicker.launch("XRCalibration-"+System.currentTimeMillis()+".zip") }
  button("Export point cloud PLY") { if(job?.isCompleted==false||exporting)log("Stop and wait before exporting") else if((cloud?.size?:0)==0)log("No points captured") else plyPicker.launch("GalaxyXR-"+System.currentTimeMillis()+".ply") }
  button("Show scan summary") { log(if(scanSummary.isBlank()) "No scan summary" else scanSummary) }
  button("Copy scan summary") { val summary=scanSummary.ifBlank{File(filesDir,"scan_summary.txt").takeIf{it.exists()}?.readText()?:"No scan summary"};val clipboard=getSystemService(android.content.Context.CLIPBOARD_SERVICE) as android.content.ClipboardManager;clipboard.setPrimaryClip(android.content.ClipData.newPlainText("Scan summary",summary));Toast.makeText(this,"Summary copied",Toast.LENGTH_SHORT).show() }
  button("Share scan summary") { val summary=scanSummary.ifBlank{File(filesDir,"scan_summary.txt").takeIf{it.exists()}?.readText()?:"No scan summary"};startActivity(Intent.createChooser(Intent(Intent.ACTION_SEND).apply{type="text/plain";putExtra(Intent.EXTRA_TEXT,summary)},"Share scan summary")) }
  button("Request spatial permissions") { requestPermissions(permissions, 71) }
  button("Test raw stereo depth") { probe(false) }
  button("Test smooth stereo depth") { probe(true) }
  button("Record raw stereo depth") { probe(false,true) }
  button("Record smooth stereo depth") { probe(true,true) }
  button("Export spatial recording") { if(job?.isActive==true || exporting) log("Stop recording and wait before export") else if(captureDir==null) log("No spatial recording") else picker.launch("XRSpatial-"+System.currentTimeMillis()+".zip") }
  button("Stop spatial test") { job?.cancel() }
  button("Return to camera probe") { finish() }
  output=TextView(this); layout.addView(output)
  log("Jetpack XR spatial diagnostic; depth and viewpoint samples are not guaranteed synchronized")
 }
 private fun probe(smooth:Boolean, record:Boolean=false,scan:Boolean=false,useNative:Boolean=true,eyeMode:Int=0,stationary:Boolean=false,paired:Boolean=false) {
  if(job?.isCompleted==false || exporting)return
  if(permissions.any { checkSelfPermission(it)!=PackageManager.PERMISSION_GRANTED }) { requestPermissions(permissions,71); log("Grant permissions then retry"); return }
  if(scan){calibrationDir?.deleteRecursively();calibrationDir=null;if(paired)calibrationDir=File(cacheDir,"calibration-"+System.currentTimeMillis()).apply{check(mkdirs())};leftCloud?.close();rightCloud?.close();leftCloud=null;rightCloud=null;cloud?.close();cloud=CloudScan(voxel,threshold,sampling,capacity,useNative);if(paired){leftCloud=CloudScan(voxel,threshold,sampling,capacity,useNative);rightCloud=CloudScan(voxel,threshold,sampling,capacity,useNative)};peakHeap=0;scanStarted=SystemClock.elapsedRealtime();scanSummary=""}
  scanActive=scan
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
    val dir=if(record) File(filesDir,"spatial-"+System.currentTimeMillis()).apply { mkdirs(); captureDir=this; File(this,"format.txt").writeText("Depth: float32 little endian, confidence: uint8; buffer order as supplied by XR SDK. Pose/FOV sampled separately, not synchronized. Mode="+if(smooth) "smooth" else "raw") } else null
    var frame=0
    var duplicates=0L
    var leftSamples=0;var rightSamples=0
    var rejectedPairs=0;var acceptedPairs=0;var savedPairs=0;var savedBytes=0L;var lastSaved=0L;val calibration=StringBuilder("frame,eye,readStartNs,readEndNs,width,height,tx,ty,tz,qx,qy,qz,qw,left,right,up,down\n")
    var maxTranslation=0.0;var maxRotation=0.0
    val initialPose=HashMap<String,Pose>()
    fun track(eye:String,pose:Pose):Boolean{
     val a=initialPose.getOrPut(eye){pose}
     val dx=(pose.translation.x-a.translation.x).toDouble();val dy=(pose.translation.y-a.translation.y).toDouble();val dz=(pose.translation.z-a.translation.z).toDouble()
     val translation=kotlin.math.sqrt(dx*dx+dy*dy+dz*dz)
     val q=pose.rotation;val r=a.rotation
     val dot=q.x.toDouble()*r.x+q.y.toDouble()*r.y+q.z.toDouble()*r.z+q.w.toDouble()*r.w
     val qn=kotlin.math.sqrt(q.x.toDouble()*q.x+q.y.toDouble()*q.y+q.z.toDouble()*q.z+q.w.toDouble()*q.w)
     val rn=kotlin.math.sqrt(r.x.toDouble()*r.x+r.y.toDouble()*r.y+r.z.toDouble()*r.z+r.w.toDouble()*r.w)
     val rotation=if(qn*rn>0)2*kotlin.math.acos(kotlin.math.abs(dot/(qn*rn)).coerceIn(0.0,1.0))*180/Math.PI else Double.POSITIVE_INFINITY
     maxTranslation=maxOf(maxTranslation,translation);maxRotation=maxOf(maxRotation,rotation)
     return translation<=0.02 && rotation<=2.0
    }
    var maxStereoReadNs=0L
    data class EyeSample(val eye:String,val depth:java.nio.FloatBuffer,val confidence:ByteBuffer?,val width:Int,val height:Int,val pose:Pose,val fov:FieldOfView,val readStart:Long,val readEnd:Long){
     fun csv(frame:Int):String=listOf(frame,eye,readStart,readEnd,width,height,pose.translation.x,pose.translation.y,pose.translation.z,pose.rotation.x,pose.rotation.y,pose.rotation.z,pose.rotation.w,fov.angleLeft,fov.angleRight,fov.angleUp,fov.angleDown).joinToString(",")
     fun save(dir:File,frame:Int){
      val stem="frame_%06d_%s".format(java.util.Locale.US,frame,eye)
      val n=width*height
      val bytes=ByteBuffer.allocate(n*4).order(ByteOrder.LITTLE_ENDIAN)
      for(i in 0 until n)bytes.putFloat(depth.get(i))
      File(dir,stem+".f32").writeBytes(bytes.array())
      confidence?.takeIf{it.limit()>=n}?.let{src->File(dir,stem+".u8").writeBytes(ByteArray(n){src.get(it)})}
     }
    }
    val previous=HashMap<String,Triple<Int,Pose,FieldOfView>>()
    val started=SystemClock.elapsedRealtime()
    while(isActive && (record || scan || frame<20)) {
     delay(if(record||scan) 100L else 500L)
     val frameTime=SystemClock.elapsedRealtimeNanos()
     val pending=ArrayList<EyeSample>(2)
     for((eye,depth,view) in listOf(Triple("left",left,lv),Triple("right",right,rv))) {
      if(scan && ((eyeMode==1 && eye!="left") || (eyeMode==2 && eye!="right")))continue
      val readStart=SystemClock.elapsedRealtimeNanos()
      val d=depth.state.value; val v=view.state.value
      val b=(if(smooth)d.smoothDepthMap else d.rawDepthMap)?.duplicate()
      val c=(if(smooth)d.smoothConfidenceMap else d.rawConfidenceMap)?.duplicate()
      if(scan && b!=null){
       b.position(0);val data=FloatArray(b.remaining());b.get(data)
       val copy=java.nio.FloatBuffer.wrap(data)
       val conf=c?.let{src->src.position(0);val bytes=ByteArray(src.remaining());src.get(bytes);ByteBuffer.wrap(bytes)}
       if(d.width>0 && d.height>0 && copy.limit()>=d.width.toLong()*d.height)pending.add(EyeSample(eye,copy,conf,d.width,d.height,v.pose,v.fieldOfView,readStart,SystemClock.elapsedRealtimeNanos()))
       continue
      }
      var valid=0; var confident=0; var min=Float.POSITIVE_INFINITY; var max=0f
      if(b!=null) for(i in 0 until b.limit()) { val x=b.get(i); if(x.isFinite()&&x>0f){valid++;min=minOf(min,x);max=maxOf(max,x);if(c!=null&&i<c.limit()&&(c.get(i).toInt() and 255)>=128)confident++} }
      val sampleTime=SystemClock.elapsedRealtimeNanos()
      if(dir!=null && b!=null) {
       val bytes=ByteBuffer.allocate(b.limit()*4).order(ByteOrder.LITTLE_ENDIAN)
       for(i in 0 until b.limit()) bytes.putFloat(b.get(i))
       val confidence=c?.let { src -> ByteArray(src.limit()) { i -> src.get(i) } }
       val stem="frame_%06d_%s".format(frame,eye)
       val meta="frameTimeNs=$frameTime\nsampleTimeNs=$sampleTime\neye=$eye\nwidth=${d.width}\nheight=${d.height}\npose=${v.pose}\nfov=${v.fieldOfView}\nvalid=$valid\n"
       withContext(Dispatchers.IO + NonCancellable) { File(dir,stem+".f32").writeBytes(bytes.array()); if(confidence!=null) File(dir,stem+".u8").writeBytes(confidence); File(dir,stem+".txt").writeText(meta) }
      }
      if(!record || frame%10==0) log("t="+sampleTime+" eye="+eye+" size="+d.width+"x"+d.height+" valid="+valid+" confident="+confident+" min="+min+" max="+max+" pose="+v.pose+" fov="+v.fieldOfView)
     }
     if(scan){
      maxStereoReadNs=maxOf(maxStereoReadNs,SystemClock.elapsedRealtimeNanos()-frameTime)
      withContext(Dispatchers.Default){
       if(paired){
        val motionOK=pending.map{track(it.eye,it.pose)}.all{it}
        if(pending.size!=2 || !motionOK){rejectedPairs++}
        else {acceptedPairs++
         val pairBytes=pending.sumOf{it.width.toLong()*it.height*5}
         if(savedPairs<8 && savedBytes+pairBytes<=32L*1024*1024 && (savedPairs==0 || frameTime-lastSaved>=800_000_000L)){
          val rawDir=checkNotNull(calibrationDir)
          for(sample in pending)sample.save(rawDir,frame)
          savedPairs++;savedBytes+=pairBytes;lastSaved=frameTime
         }
         for(sample in pending){
          calibration.append(sample.csv(frame)).append('\n')
          val model=if(sample.eye=="left")leftCloud else rightCloud
          model?.add(sample.depth,sample.confidence,sample.width,sample.height,sample.pose,sample.fov)
          cloud?.add(sample.depth,sample.confidence,sample.width,sample.height,sample.pose,sample.fov)
          if(sample.eye=="left")leftSamples++ else rightSamples++
         }
        }
       } else for(sample in pending){
        val signature=Triple(31*sample.depth.hashCode()+(sample.confidence?.hashCode()?:0),sample.pose,sample.fov)
        if(previous[sample.eye]==signature){duplicates++;continue}
        previous[sample.eye]=signature
        track(sample.eye,sample.pose)
        if(sample.eye=="left")leftSamples++ else rightSamples++
        cloud?.add(sample.depth,sample.confidence,sample.width,sample.height,sample.pose,sample.fov)
       }
      }
     }
     frame++
     if(scan){val seconds=(SystemClock.elapsedRealtime()-started)/1000.0;val rt=Runtime.getRuntime();val heap=rt.totalMemory()-rt.freeMemory();peakHeap=maxOf(peakHeap,heap);scanSummary="Duration seconds: $seconds\nFrames: $frame\nFPS: "+frame/maxOf(seconds,0.001)+"\nVoxel meters: $voxel\nConfidence: $threshold\nSampling percent: $sampling\nCapacity: $capacity\nPoints: "+cloud?.size+"\nObservations: "+cloud?.observations+"\nCapacity or heap drops: "+cloud?.capped+"\nCapacity drops: "+cloud?.capacityDrops+"\nMemory drops: "+cloud?.memoryDrops+"\nSpatial chunks: "+cloud?.chunkCount+"\nRepeated eye samples skipped: $duplicates\nPeak sampled heap bytes: $peakHeap\nMax heap bytes: "+rt.maxMemory()+"\nMax stereo snapshot read ms: "+maxStereoReadNs/1000000.0+"\nEngine: "+cloud?.engine+"\nNative voxel bytes: "+cloud?.nativeBytes+"\nPeak native voxel allocation bytes: "+cloud?.nativePeak+"\nEye mode: "+listOf("Stereo","Left","Right")[eyeMode]+"\nStationary diagnostic: $stationary\nLeft samples: $leftSamples\nRight samples: $rightSamples\nMax translation from initial pose m: $maxTranslation\nMax rotation from initial pose deg: $maxRotation\nPose synchronization unverified\nProjection: axial depth / top-to-bottom rows / typed render viewpoint\nPaired calibration: $paired\nAccepted pairs: $acceptedPairs\nRejected pairs: $rejectedPairs\nSaved raw stereo pairs: $savedPairs\nRaw snapshot upper-bound bytes: $savedBytes\nLeft points: "+leftCloud?.size+"\nRight points: "+rightCloud?.size
      status.text="Frames: $frame | %.1f s | %.1f FPS".format(seconds,frame/maxOf(seconds,0.001))+"\nPoints: "+cloud?.size+" | Observations: "+cloud?.observations+" | Capacity drops: "+cloud?.capped+"\nHeap: "+heap/1048576+" / "+rt.maxMemory()/1048576+" MiB | Memory guard: "+cloud?.memoryLimited}
     if(paired)withContext(Dispatchers.IO){File(checkNotNull(calibrationDir),"poses.csv").writeText(calibration.toString())}
     if(scan && stationary && SystemClock.elapsedRealtime()-started>=10000)break
    }
    log("Spatial test complete")
   } catch(e:CancellationException){log("Spatial recording stopped");throw e} catch(e:Throwable){log("Spatial error: "+e.stackTraceToString())} finally {if(scan){withContext(NonCancellable+Dispatchers.IO){File(filesDir,"scan_summary.txt").writeText(scanSummary)};log(scanSummary)};scanActive=false}
  }
 }
 private val calibrationPicker=registerForActivityResult(androidx.activity.result.contract.ActivityResultContracts.CreateDocument("application/zip")) { uri ->
  if(uri!=null && job?.isCompleted!=false && !exporting){
   exporting=true
   lifecycleScope.launch { try { withContext(Dispatchers.IO){
    val tmp=File.createTempFile("calibration-",".zip",cacheDir)
    try {
     ZipOutputStream(tmp.outputStream().buffered()).use { z ->
      for((name,model) in listOf("left.ply" to leftCloud,"right.ply" to rightCloud,"stereo.ply" to cloud)){
       check(model!=null);z.putNextEntry(ZipEntry(name));model.write(z);z.closeEntry()
      }
      z.putNextEntry(ZipEntry("summary.txt"));z.write(scanSummary.toByteArray());z.closeEntry()
      val l=checkNotNull(leftCloud);val r=checkNotNull(rightCloud)
      z.putNextEntry(ZipEntry("stereo_overlay.ply"));CloudScan.writeHeader(z,l.size+r.size);l.writeVertices(z,0x348CFF);r.writeVertices(z,0xFF8F32);z.closeEntry()
      z.putNextEntry(ZipEntry("format.txt"));z.write("V4.4: smooth depth float32 little endian, confidence uint8 (if available), packed width*height as supplied by SDK. poses.csv includes typed angles in radians and world pose xyz + quaternion xyzw. Raw snapshots are a subset of accepted frame numbers. Host monotonic read windows are not sensor exposure timestamps. Overlay: blue left, orange right. No registration correction applied.".toByteArray());z.closeEntry()
      for(f in checkNotNull(calibrationDir).listFiles().orEmpty().filter{it.isFile}.sortedBy{it.name}){
       z.putNextEntry(ZipEntry(f.name));f.inputStream().use{it.copyTo(z)};z.closeEntry()
      }
     }
     java.util.zip.ZipFile(tmp).use { z -> check(z.size()>=7 && z.getEntry("poses.csv")!=null && z.getEntry("stereo_overlay.ply")!=null);val entries=z.entries();val buf=ByteArray(65536);while(entries.hasMoreElements()){val e=entries.nextElement();val crc=java.util.zip.CRC32();z.getInputStream(e).use{input->while(true){val n=input.read(buf);if(n<0)break;crc.update(buf,0,n)}};check(crc.value==e.crc)} }
     (contentResolver.openOutputStream(uri,"w")?:error("Cannot open destination")).use{out->tmp.inputStream().use{it.copyTo(out)}}
    } finally {tmp.delete()}
   };log("Paired calibration ZIP exported") }catch(e:Throwable){log("Calibration export failed: "+e.message)}finally{exporting=false} }
  }
 }
 private fun exportCapture(uri:Uri) {
  val dir=captureDir ?: return
  exporting=true
  lifecycleScope.launch {
   try {
    log("Compressing spatial recording...")
    val count=withContext(Dispatchers.IO) {
     val tmp=File.createTempFile("spatial-", ".zip",cacheDir)
     try {
      val files=dir.listFiles()?.filter { it.isFile } ?: emptyList()
      ZipOutputStream(tmp.outputStream().buffered()).use { z -> for(f in files) { z.putNextEntry(ZipEntry(f.name)); f.inputStream().use { it.copyTo(z) }; z.closeEntry() } }
      java.util.zip.ZipFile(tmp).use { z -> check(z.size()==files.size); val buf=ByteArray(65536); val entries=z.entries(); while(entries.hasMoreElements()) { val e=entries.nextElement(); val crc=java.util.zip.CRC32(); z.getInputStream(e).use { input -> while(true){val n=input.read(buf);if(n<0)break;crc.update(buf,0,n)} }; check(crc.value==e.crc) } }
      val out=contentResolver.openOutputStream(uri,"w") ?: error("Cannot open destination")
      out.use { dest -> tmp.inputStream().use { it.copyTo(dest) } }
      files.size
     } finally { tmp.delete() }
    }
    log("Export successful: $count files")
   } catch(e:Throwable){log("Export failed: "+e.message)} finally {exporting=false}
  }
 }
 override fun onDestroy(){val model=cloud;val active=job;if(active?.isCompleted==false){active.cancel();active.invokeOnCompletion{model?.close();leftCloud?.close();rightCloud?.close()}}else if(!exporting){model?.close();leftCloud?.close();rightCloud?.close()};super.onDestroy()}
 override fun onPause(){if(!scanActive)job?.cancel();super.onPause()}
}
