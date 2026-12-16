package com.ynu.boxscanner;

import android.Manifest;
import android.annotation.SuppressLint;
import android.app.Activity;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.Context;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.os.Bundle;
import android.webkit.JavascriptInterface;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.widget.Toast;

import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

public class MainActivity extends Activity implements NativeProbeEngine.Callback {

    private static final int REQ_AUDIO = 1001;
    private WebView webView;
    private NativeProbeEngine probeEngine;
    private int pendingStepToStart = -1;

    @SuppressLint("SetJavaScriptEnabled")
    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        probeEngine = new NativeProbeEngine(this, this);

        webView = new WebView(this);
        webView.setBackgroundColor(Color.parseColor("#F5F5F7"));
        WebSettings ws = webView.getSettings();
        ws.setJavaScriptEnabled(true);
        ws.setDomStorageEnabled(true);
        ws.setAllowFileAccess(true);
        ws.setMediaPlaybackRequiresUserGesture(false);

        webView.addJavascriptInterface(new JsBridge(), "NativeProbe");
        setContentView(webView);
        webView.loadUrl("file:///android_asset/index.html");
    }

    @Override
    protected void onDestroy() {
        if (probeEngine != null) probeEngine.stop();
        super.onDestroy();
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == REQ_AUDIO) {
            if (grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                if (pendingStepToStart >= 0) {
                    int st = pendingStepToStart;
                    pendingStepToStart = -1;
                    probeEngine.startStep(st);
                }
            } else {
                Toast.makeText(this, "需要麦克风权限以捕捉盒壁碰撞声与声呐共振！", Toast.LENGTH_LONG).show();
                evalJs("window.onNativePermissionDenied && window.onNativePermissionDenied();");
            }
        }
    }

    private void evalJs(String js) {
        runOnUiThread(() -> {
            if (webView != null) {
                webView.evaluateJavascript(js, null);
            }
        });
    }

    @Override
    public void onTelemetry(float imuHz, float alignProg, float shakeA, float micPeak, float rollDeg, float pitchDeg) {
        evalJs(String.format(Locale.US,
                "window.onNativeTelemetry && window.onNativeTelemetry(%.1f,%.3f,%.3f,%.3f,%.2f,%.2f);",
                imuHz, alignProg, shakeA, micPeak, rollDeg, pitchDeg));
    }

    @Override
    public void onSubPhase(int stepIdx, String subPhase, String statusText) {
        String safe = JSONObject.quote(statusText == null ? "" : statusText);
        evalJs(String.format(Locale.US,
                "window.onNativeSubPhase && window.onNativeSubPhase(%d,%s,%s);",
                stepIdx, JSONObject.quote(subPhase), safe));
    }

    @Override
    public void onWallHit(int wallIdx, int negHits, int posHits) {
        evalJs(String.format(Locale.US,
                "window.onNativeWallHit && window.onNativeWallHit(%d,%d,%d);",
                wallIdx, negHits, posHits));
    }

    @Override
    public void onStepDataReady(int stepIdx, String stepJson) {
        evalJs(String.format(Locale.US,
                "window.onNativeStepFinished && window.onNativeStepFinished(%d,%s);",
                stepIdx, JSONObject.quote(stepJson)));
    }

    public class JsBridge {
        @JavascriptInterface
        public boolean isAvailable() {
            return true;
        }

        @JavascriptInterface
        public void startStep(int stepIdx) {
            runOnUiThread(() -> {
                if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) {
                    pendingStepToStart = stepIdx;
                    requestPermissions(new String[]{Manifest.permission.RECORD_AUDIO}, REQ_AUDIO);
                } else {
                    probeEngine.startStep(stepIdx);
                }
            });
        }

        @JavascriptInterface
        public void stopScan() {
            runOnUiThread(() -> probeEngine.stop());
        }

        @JavascriptInterface
        public void forceCompleteStep() {
            runOnUiThread(() -> probeEngine.forceCompleteStep());
        }

        @JavascriptInterface
        public void copyToClipboard(String text) {
            runOnUiThread(() -> {
                ClipboardManager cm = (ClipboardManager) getSystemService(Context.CLIPBOARD_SERVICE);
                cm.setPrimaryClip(ClipData.newPlainText("BoxScannerFingerprints", text));
                Toast.makeText(MainActivity.this, "已复制指纹库 JSON 到剪贴板！", Toast.LENGTH_SHORT).show();
            });
        }

        @JavascriptInterface
        public void saveFile(String name, String content) {
            try {
                File f = new File(getFilesDir(), name);
                try (FileOutputStream fos = new FileOutputStream(f)) {
                    fos.write(content.getBytes(StandardCharsets.UTF_8));
                }
            } catch (Throwable ignored) {}
        }

        @JavascriptInterface
        public String readFile(String name) {
            try {
                File f = new File(getFilesDir(), name);
                if (!f.exists()) return "";
                byte[] buf = new byte[(int) f.length()];
                try (FileInputStream fis = new FileInputStream(f)) {
                    int read = fis.read(buf);
                    return read > 0 ? new String(buf, 0, read, StandardCharsets.UTF_8) : "";
                }
            } catch (Throwable ignored) {
                return "";
            }
        }
    }
}
