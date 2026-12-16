import os
import shutil
import subprocess
import zipfile

ROOT = r"D:\AI_DIY\BoxVibroScanner"
SRC_HTML = os.path.join(ROOT, "mobile_app.html")
DST_HTML = os.path.join(ROOT, "direct_apk_src", "assets", "index.html")
SRC_ROOT = os.path.join(ROOT, "direct_apk_src")
BUILD_DIR = os.path.join(ROOT, "direct_apk_build")

JDK_BIN = r"C:\Program Files\Microsoft\jdk-17.0.11.9-hotspot\bin"
SDK_DIR = os.path.join(os.environ["LOCALAPPDATA"], "BoxScannerBuildTools", "mini-sdk")

AAPT2 = os.path.join(SDK_DIR, "aapt2.exe")
ZIPALIGN = os.path.join(SDK_DIR, "zipalign.exe")
ANDROID_JAR = os.path.join(SDK_DIR, "android.jar")
D8_JAR = os.path.join(SDK_DIR, "lib", "d8.jar")
APKSIGNER_JAR = os.path.join(SDK_DIR, "lib", "apksigner.jar")
JAVAC = os.path.join(JDK_BIN, "javac.exe")
JAVA = os.path.join(JDK_BIN, "java.exe")
KEYTOOL = os.path.join(JDK_BIN, "keytool.exe")

NATIVE_HOOK_JS = """
// ======================== NATIVE ANDROID 400Hz+ HARDWARE BRIDGE ========================
(function() {
  if (typeof window.NativeProbe === 'undefined' || !window.NativeProbe.isAvailable()) return;

  try {
    const savedFp = window.NativeProbe.readFile('fingerprints_v1.json');
    if (savedFp) fpStore = JSON.parse(savedFp);
    const savedCal = window.NativeProbe.readFile('calib_v1.txt');
    if (savedCal && !isNaN(parseFloat(savedCal))) boxCfg.calib = parseFloat(savedCal);
  } catch (_) {}

  const origConfirmSave = window.confirmSaveFp;
  window.confirmSaveFp = function() {
    origConfirmSave();
    try {
      window.NativeProbe.saveFile('fingerprints_v1.json', JSON.stringify(fpStore));
      window.NativeProbe.saveFile('calib_v1.txt', String(boxCfg.calib));
    } catch (_) {}
  };

  const origDelFp = window.delFp;
  window.delFp = function(id) {
    origDelFp(id);
    try { window.NativeProbe.saveFile('fingerprints_v1.json', JSON.stringify(fpStore)); } catch (_) {}
  };

  window.exportLibJson = function() {
    window.NativeProbe.copyToClipboard(JSON.stringify(fpStore, null, 2));
  };

  window.resetCalib = function() {
    boxCfg.calib = 1.0;
    try { window.NativeProbe.saveFile('calib_v1.txt', '1.0'); } catch (_) {}
    refreshLibUI();
  };

  window.startRealHardwareScan = function() {
    readBoxConfig();
    capturedSteps = [];
    guideWallHits = [0,0,0,0,0,0];
    guideWallDone = [false,false,false,false,false,false];
    guideWallFlash = [0,0,0,0,0,0];
    scanRunning = true;
    showPage('pageScan');
    curStepIdx = 0;
    updateStepDots(0);
    subPhase = 'WAIT_POSE';
    alignProg = 0;
    const st = STEPS[0];
    document.getElementById('scanStepTitle').textContent = st.title;
    document.getElementById('scanInstruction').textContent = st.flipText;
    document.getElementById('scanWallStatus').textContent = '平贴【' + WALLS[st.probed].short + '】保持水平';
    document.getElementById('alignBar').style.width = '0%';
    window.NativeProbe.startStep(0);
  };

  window.abortScan = function() {
    scanRunning = false;
    window.NativeProbe.stopScan();
    showPage('pageHome');
  };

  window.forceCompleteCurrentStep = function() {
    if (scanRunning) window.NativeProbe.forceCompleteStep();
  };

  window.onNativePermissionDenied = function() {
    scanRunning = false;
    showPage('pageHome');
  };

  window.onNativeTelemetry = function(imuHz, aProg, shakeA, micPeak, rollDeg, pitchDeg) {
    measuredHz = Math.round(imuHz);
    alignProg = aProg;
    liveRoll = rollDeg;
    livePitch = pitchDeg;
    document.getElementById('alignBar').style.width = Math.round(aProg * 100) + '%';
    document.getElementById('scanHzBadge').textContent = 'IMU ' + measuredHz + ' Hz · 48 kHz 无损声振';
    waveImu.shift(); waveImu.push(Math.max(-1, Math.min(1, shakeA / 18)));
    waveMic.shift(); waveMic.push(Math.min(1, micPeak * 2.2));
  };

  window.onNativeSubPhase = function(stepIdx, phase, statusText) {
    curStepIdx = stepIdx;
    updateStepDots(stepIdx);
    subPhase = phase;
    const st = STEPS[stepIdx];
    document.getElementById('scanStepTitle').textContent = st.title;
    if (phase === 'WAIT_POSE') {
      alignProg = 0;
      document.getElementById('scanInstruction').textContent = st.flipText;
      document.getElementById('scanWallStatus').textContent = '平贴【' + WALLS[st.probed].short + '】保持水平';
    } else if (phase === 'SONAR') {
      document.getElementById('scanInstruction').textContent = statusText || '已对齐 · 正在发射马达震动与声呐脉冲，请静止 1 秒';
      document.getElementById('scanWallStatus').textContent = '声振耦合探测中…';
    } else if (phase === 'SHAKE') {
      document.getElementById('scanInstruction').textContent = st.shakeText;
      document.getElementById('scanWallStatus').textContent = WALLS[st.neg].short + ' 0/3  ·  ' + WALLS[st.pos].short + ' 0/3';
    }
  };

  window.onNativeWallHit = function(wallIdx, nHits, pHits) {
    const st = STEPS[curStepIdx];
    guideWallHits[st.neg] = nHits;
    guideWallHits[st.pos] = pHits;
    if (nHits >= 3) guideWallDone[st.neg] = true;
    if (pHits >= 3) guideWallDone[st.pos] = true;
    guideWallFlash[wallIdx] = 1.0;
    document.getElementById('scanWallStatus').textContent =
      WALLS[st.neg].short + ' ' + nHits + '/3  ·  ' + WALLS[st.pos].short + ' ' + pHits + '/3';
  };

  window.onNativeStepFinished = function(stepIdx, stepJsonStr) {
    const raw = JSON.parse(stepJsonStr);
    const st = STEPS[stepIdx];
    guideWallDone[st.neg] = true;
    guideWallDone[st.pos] = true;
    capturedSteps.push({
      step: st,
      fs: raw.fs || 400,
      imu: raw.imu || [],
      audio: raw.audio || [],
      probe: raw.probe
    });
    if (stepIdx < 2) {
      window.NativeProbe.startStep(stepIdx + 1);
    } else {
      scanRunning = false;
      displayResult(solveTomography(boxCfg, capturedSteps));
    }
  };

  showPage('pageHome');
})();
"""

def run(cmd, env=None):
    print(">>", " ".join(cmd))
    res = subprocess.run(cmd, env=env, capture_output=True)
    out_txt = res.stdout.decode("utf-8", "replace")
    err_txt = res.stderr.decode("gbk", "replace")
    if out_txt.strip():
        print(out_txt.strip())
    if err_txt.strip():
        print(err_txt.strip())
    if res.returncode != 0:
        raise RuntimeError(f"Command failed ({res.returncode})")

def main():
    os.makedirs(os.path.dirname(DST_HTML), exist_ok=True)
    with open(SRC_HTML, "r", encoding="utf-8") as f:
        html = f.read()
    assert "</script>" in html
    with open(DST_HTML, "w", encoding="utf-8") as f:
        f.write(html.replace("</script>", NATIVE_HOOK_JS + "\n</script>", 1))
    print(f"[OK] Embedded assets/index.html updated ({os.path.getsize(DST_HTML)} bytes)")

    if os.path.exists(BUILD_DIR):
        shutil.rmtree(BUILD_DIR)
    gen_dir = os.path.join(BUILD_DIR, "gen")
    classes_dir = os.path.join(BUILD_DIR, "classes")
    dex_dir = os.path.join(BUILD_DIR, "dex")
    for d in [gen_dir, classes_dir, dex_dir]:
        os.makedirs(d, exist_ok=True)

    env = os.environ.copy()
    env["PATH"] = SDK_DIR + os.pathsep + JDK_BIN + os.pathsep + env.get("PATH", "")

    res_zip = os.path.join(BUILD_DIR, "res.zip")
    run([AAPT2, "compile", "--dir", os.path.join(SRC_ROOT, "res"), "-o", res_zip], env=env)

    unaligned_apk = os.path.join(BUILD_DIR, "unaligned.apk")
    run([
        AAPT2, "link", "-I", ANDROID_JAR,
        "--manifest", os.path.join(SRC_ROOT, "AndroidManifest.xml"),
        "-A", os.path.join(SRC_ROOT, "assets"),
        "--java", gen_dir, "-o", unaligned_apk, res_zip
    ], env=env)

    java_files = []
    for rd in [gen_dir, os.path.join(SRC_ROOT, "java")]:
        for dp, _, fns in os.walk(rd):
            for fn in fns:
                if fn.endswith(".java"):
                    java_files.append(os.path.join(dp, fn))

    run([JAVAC, "-source", "11", "-target", "11", "-encoding", "UTF-8", "-cp", ANDROID_JAR, "-d", classes_dir, *java_files], env=env)

    class_files = []
    for dp, _, fns in os.walk(classes_dir):
        for fn in fns:
            if fn.endswith(".class"):
                class_files.append(os.path.join(dp, fn))

    run([JAVA, "-cp", D8_JAR, "com.android.tools.r8.D8", "--min-api", "26", "--lib", ANDROID_JAR, "--output", dex_dir, *class_files], env=env)

    with zipfile.ZipFile(unaligned_apk, "a", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.write(os.path.join(dex_dir, "classes.dex"), "classes.dex")

    aligned_apk = os.path.join(BUILD_DIR, "aligned.apk")
    run([ZIPALIGN, "-p", "-f", "4", unaligned_apk, aligned_apk], env=env)

    ks_path = os.path.join(SDK_DIR, "boxscanner-release.jks")
    if not os.path.exists(ks_path):
        run([
            KEYTOOL, "-genkeypair", "-v", "-keystore", ks_path,
            "-storepass", "boxscanner123", "-keypass", "boxscanner123",
            "-alias", "boxscanner", "-keyalg", "RSA", "-keysize", "2048",
            "-validity", "10000", "-dname", "CN=BoxVibroScanner, OU=Lab, O=YNU, L=Kunming, ST=Yunnan, C=CN"
        ], env=env)

    final_apk = os.path.join(ROOT, "BoxVibroScanner.apk")
    run([
        JAVA, "-jar", APKSIGNER_JAR, "sign",
        "--ks", ks_path, "--ks-key-alias", "boxscanner",
        "--ks-pass", "pass:boxscanner123", "--key-pass", "pass:boxscanner123",
        "--v1-signing-enabled", "true", "--v2-signing-enabled", "true", "--v3-signing-enabled", "true",
        "--out", final_apk, aligned_apk
    ], env=env)
    run([JAVA, "-jar", APKSIGNER_JAR, "verify", "--verbose", final_apk], env=env)

    # Clean temporary build directory so repo stays spotless for GitHub
    shutil.rmtree(BUILD_DIR, ignore_errors=True)
    idsig = final_apk + ".idsig"
    if os.path.exists(idsig):
        os.remove(idsig)
    print(f"\n[SUCCESS] New Apple-style 3D APK compiled & verified: {final_apk} ({os.path.getsize(final_apk)/1024:.1f} KB)")

if __name__ == "__main__":
    main()
