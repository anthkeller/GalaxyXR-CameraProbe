package com.anthkeller.xrcameraprobe;

import android.app.Activity;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.WindowManager;
import android.widget.TextView;
import android.widget.Toast;
import java.io.File;
import java.io.FileWriter;

public final class MeshActivity extends Activity {
    public static final String EXTRA_MODE = "mode";
    public static final String MODE_V49_SCAN = "v49_scan";
    public static final String MODE_RAW_DEPTH = "raw_depth";
    public static final String EXTRA_INTERVAL_MS = "intervalMs";

    private boolean started;
    private volatile boolean active;
    private volatile boolean loaded;
    private String mode = MODE_V49_SCAN;
    private TextView statusView;
    private final Handler uiHandler = new Handler(Looper.getMainLooper());
    private Runnable statusPoller;

    // V4.9 backward-compatible JNI entry points (kept intact as fallback).
    private native String scanNative(String directory, int seconds, boolean combined);
    private native void cancelNative();

    // V5.1 P0 raw stereo depth recording JNI entry points.
    private native String recordRawDepthNative(String directory, int seconds, int intervalMs);
    private native String getRecordingStatusNative();

    @Override public void onCreate(Bundle saved) {
        super.onCreate(saved);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        String requestedMode = getIntent().getStringExtra(EXTRA_MODE);
        if (MODE_RAW_DEPTH.equals(requestedMode)) {
            mode = MODE_RAW_DEPTH;
        } else {
            mode = MODE_V49_SCAN;
        }
        statusView = new TextView(this);
        if (MODE_RAW_DEPTH.equals(mode)) {
            int sec = Math.max(5, Math.min(3600, getIntent().getIntExtra("seconds", 60)));
            int intervalMs = Math.max(0, Math.min(5000, getIntent().getIntExtra(EXTRA_INTERVAL_MS, 100)));
            statusView.setText("V5.1 Raw stereo depth recording (" + sec + "s, target interval "
                    + intervalMs + " ms): stay seated and look around slowly. Press Back to stop and flush safely.");
        } else {
            statusView.setText("Native scene capture: stay seated and look around slowly. Capture ends automatically; combined reconstruction may take additional time. Wait until this activity closes before exporting.");
        }
        setContentView(statusView);
        if (checkSelfPermission("android.permission.SCENE_UNDERSTANDING_FINE") != PackageManager.PERMISSION_GRANTED) {
            Toast.makeText(this, "Scene understanding permission required", Toast.LENGTH_LONG).show();
            finish();
        }
    }

    @Override public void onResume() {
        super.onResume();
        if (started || isFinishing()) return;
        started = true;
        final boolean rawDepthMode = MODE_RAW_DEPTH.equals(mode);
        final String prefix = rawDepthMode ? "raw_depth_" : "native_mesh_";
        final File dir = new File(getFilesDir(), prefix + System.currentTimeMillis());
        if (!dir.mkdirs()) {
            finish();
            return;
        }
        final File marker = new File(dir, "capture_in_progress");
        try {
            if (!marker.createNewFile()) {
                finish();
                return;
            }
        } catch (java.io.IOException e) {
            finish();
            return;
        }
        active = true;
        if (rawDepthMode) {
            statusPoller = new Runnable() {
                @Override public void run() {
                    if (!active) return;
                    if (loaded) {
                        try {
                            String live = getRecordingStatusNative();
                            if (live != null && !live.isEmpty()) {
                                statusView.setText("V5.1 Raw stereo depth recording\n" + live);
                            }
                        } catch (Throwable ignored) {}
                    }
                    uiHandler.postDelayed(this, 1000);
                }
            };
            uiHandler.postDelayed(statusPoller, 1000);
        }
        new Thread(() -> {
            String result;
            try {
                System.loadLibrary("xrscene_mesh");
                loaded = true;
                if (rawDepthMode) {
                    int sec = Math.max(5, Math.min(3600, getIntent().getIntExtra("seconds", 60)));
                    int intervalMs = Math.max(0, Math.min(5000, getIntent().getIntExtra(EXTRA_INTERVAL_MS, 100)));
                    result = recordRawDepthNative(dir.getAbsolutePath(), sec, intervalMs);
                } else {
                    result = scanNative(
                            dir.getAbsolutePath(),
                            Math.max(30, Math.min(90, getIntent().getIntExtra("seconds", 60))),
                            getIntent().getBooleanExtra("combined", true));
                }
            } catch (Throwable error) {
                result = (rawDepthMode ? "Raw depth error: " : "Native mesh error: ") + error;
                try (FileWriter out = new FileWriter(new File(dir, "report.txt"), true)) {
                    out.write(result + "\n");
                } catch (Exception ignored) {}
            }
            marker.delete();
            active = false;
            final String note = result;
            runOnUiThread(() -> {
                if (statusPoller != null) uiHandler.removeCallbacks(statusPoller);
                Toast.makeText(this, note, Toast.LENGTH_LONG).show();
                finish();
            });
        }, rawDepthMode ? "RawDepthCapture" : "NativeMeshCapture").start();
    }

    @Override public void onPause() {
        if (statusPoller != null) uiHandler.removeCallbacks(statusPoller);
        if (active && loaded) try { cancelNative(); } catch (Throwable ignored) {}
        super.onPause();
    }

    @Override public void onBackPressed() {
        if (active && loaded) try { cancelNative(); } catch (Throwable ignored) {}
        else super.onBackPressed();
    }
}
