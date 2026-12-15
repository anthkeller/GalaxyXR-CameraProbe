package com.anthkeller.xrcameraprobe;

import android.app.Activity;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.view.WindowManager;
import android.widget.TextView;
import android.widget.Toast;
import java.io.File;
import java.io.FileWriter;

public final class MeshActivity extends Activity {
    private boolean started;
    private volatile boolean active;
    private volatile boolean loaded;
    private native String scanNative(String directory,int seconds,boolean combined);
    private native void cancelNative();

    @Override public void onCreate(Bundle saved) {
        super.onCreate(saved);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        TextView text=new TextView(this);
        text.setText("Native scene capture: stay seated and look around slowly. Capture ends automatically; combined reconstruction may take additional time. Wait until this activity closes before exporting.");
        setContentView(text);
        if(checkSelfPermission("android.permission.SCENE_UNDERSTANDING_FINE")!=PackageManager.PERMISSION_GRANTED){
            Toast.makeText(this,"Scene understanding permission required",Toast.LENGTH_LONG).show();
            finish();
        }
    }
    @Override public void onResume() {
        super.onResume();
        if(started||isFinishing())return;
        started=true;
        File dir=new File(getFilesDir(),"native_mesh_"+System.currentTimeMillis());
        if(!dir.mkdirs()){finish();return;}
        final File marker=new File(dir,"capture_in_progress");
        try{if(!marker.createNewFile()){finish();return;}}catch(java.io.IOException e){finish();return;}
        active=true;
        new Thread(()->{
            String result;
            try{
                System.loadLibrary("xrscene_mesh");
                loaded=true;
                result=scanNative(dir.getAbsolutePath(),Math.max(30,Math.min(90,getIntent().getIntExtra("seconds",60))),getIntent().getBooleanExtra("combined",true));
            }catch(Throwable error){
                result="Native mesh error: "+error;
                try(FileWriter out=new FileWriter(new File(dir,"report.txt"),true)){out.write(result+"\n");}catch(Exception ignored){}
            }
            marker.delete();
            active=false;
            final String note=result;
            runOnUiThread(()->{
                Toast.makeText(this,note,Toast.LENGTH_LONG).show();
                finish();
            });
        },"NativeMeshCapture").start();
    }
    @Override public void onPause(){
        if(active&&loaded)try{cancelNative();}catch(Throwable ignored){}
        super.onPause();
    }
    @Override public void onBackPressed(){
        if(active&&loaded)try{cancelNative();}catch(Throwable ignored){}
        else super.onBackPressed();
    }
}

