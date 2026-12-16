package com.ynu.boxscanner;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.media.AudioAttributes;
import android.media.AudioFormat;
import android.media.AudioManager;
import android.media.AudioRecord;
import android.media.AudioTrack;
import android.media.MediaRecorder;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.VibrationEffect;
import android.os.Vibrator;
import android.os.VibratorManager;

import org.json.JSONArray;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Pure Native Android High-Rate Sensor & Vibro-Acoustic Engine:
 *  - 400-500+ Hz IMU on dedicated HandlerThread (HIGH_SAMPLING_RATE_SENSORS)
 *  - 48,000 Hz raw unprocessed PCM AudioRecord with Radix-2 FFT spectral analysis
 *  - Native LRA VibrationEffect + 130-7400 Hz log-chirp AudioTrack sonar
 */
public class NativeProbeEngine implements SensorEventListener {

    public interface Callback {
        void onTelemetry(float imuHz, float alignProg, float shakeA, float micPeak, float rollDeg, float pitchDeg);
        void onSubPhase(int stepIdx, String subPhase, String statusText);
        void onWallHit(int wallIdx, int negHits, int posHits);
        void onStepDataReady(int stepIdx, String stepJson);
    }

    private static final int SAMPLE_RATE = 48000;

    private final Context context;
    private final Callback callback;
    private final SensorManager sensorManager;
    private final Vibrator vibrator;
    private final Sensor accelSensor;
    private final Sensor linAccelSensor;
    private final Sensor gyroSensor;

    private HandlerThread sensorThread;
    private Handler sensorHandler;
    private Thread audioThread;
    private Thread probeThread;

    private volatile boolean running = false;
    private volatile boolean recording = false;
    private volatile boolean capturingChirp = false;
    private volatile int activeStepIdx = 0;
    private volatile String subPhase = "WAIT_POSE";

    // Step geometry definitions matching ScanStep
    private static final int[] STEP_PHONE_AXIS = {0, 1, 1};
    private static final int[] STEP_PROBED_FACE = {5, 2, 1};
    private static final int[] STEP_NEG_WALL = {0, 4, 2};
    private static final int[] STEP_POS_WALL = {1, 5, 3};

    // Live sensor states
    private float rawAx = 0f, rawAy = 0f, rawAz = 9.81f;
    private float linAx = 0f, linAy = 0f, linAz = 0f;
    private float lpGx = 0f, lpGy = 0f, lpGz = 9.81f;
    private float gx = 0f, gy = 0f, gz = 0f;
    private float prevAxisA = 0f;
    private float smoothVel = 0f;
    private long lastImuNs = 0L;
    private long rateWindowStartNs = 0L;
    private int rateCounter = 0;
    private volatile float measuredHz = 250f;

    private float alignedMs = 0f;
    private long lastAlignMs = 0L;
    private long lastUiEmitMs = 0L;
    private long lastHitMs = 0L;
    private int negHits = 0;
    private int posHits = 0;

    private volatile float latestMicPeak = 0f;
    private final List<float[]> imuSamples = new ArrayList<>(4096);
    private final List<float[]> audioFeatures = new ArrayList<>(1024);
    private final List<Short> chirpPcmBuf = new ArrayList<>(65536);

    private volatile float probedLraRms = 0.45f;
    private volatile float probedResHz = 420f;
    private volatile float probedDecayMs = 26f;
    private volatile float[] probedBands16 = new float[16];

    public NativeProbeEngine(Context context, Callback callback) {
        this.context = context.getApplicationContext();
        this.callback = callback;
        this.sensorManager = (SensorManager) this.context.getSystemService(Context.SENSOR_SERVICE);
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            VibratorManager vm = (VibratorManager) this.context.getSystemService(Context.VIBRATOR_MANAGER_SERVICE);
            this.vibrator = vm.getDefaultVibrator();
        } else {
            this.vibrator = (Vibrator) this.context.getSystemService(Context.VIBRATOR_SERVICE);
        }
        this.accelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        this.linAccelSensor = sensorManager.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION);
        this.gyroSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        for (int i = 0; i < 16; i++) probedBands16[i] = 0.5f;
    }

    public void startStep(int stepIdx) {
        stop();
        activeStepIdx = Math.max(0, Math.min(2, stepIdx));
        subPhase = "WAIT_POSE";
        running = true;
        recording = false;
        capturingChirp = false;
        alignedMs = 0f;
        lastAlignMs = System.currentTimeMillis();
        lastImuNs = 0L;
        rateWindowStartNs = 0L;
        rateCounter = 0;
        negHits = 0;
        posHits = 0;
        smoothVel = 0f;
        synchronized (imuSamples) { imuSamples.clear(); }
        synchronized (audioFeatures) { audioFeatures.clear(); }

        sensorThread = new HandlerThread("FastImuThread", android.os.Process.THREAD_PRIORITY_URGENT_AUDIO);
        sensorThread.start();
        sensorHandler = new Handler(sensorThread.getLooper());

        if (accelSensor != null) {
            sensorManager.registerListener(this, accelSensor, SensorManager.SENSOR_DELAY_FASTEST, sensorHandler);
        }
        if (linAccelSensor != null) {
            sensorManager.registerListener(this, linAccelSensor, SensorManager.SENSOR_DELAY_FASTEST, sensorHandler);
        }
        if (gyroSensor != null) {
            sensorManager.registerListener(this, gyroSensor, SensorManager.SENSOR_DELAY_FASTEST, sensorHandler);
        }

        startAudioThread();
        callback.onSubPhase(activeStepIdx, "WAIT_POSE", "");
    }

    public void forceCompleteStep() {
        if (!running || "DONE".equals(subPhase)) return;
        completeStepInternal();
    }

    public void stop() {
        running = false;
        recording = false;
        capturingChirp = false;
        sensorManager.unregisterListener(this);
        if (sensorThread != null) {
            sensorThread.quitSafely();
            sensorThread = null;
            sensorHandler = null;
        }
        if (probeThread != null) {
            probeThread.interrupt();
            probeThread = null;
        }
        if (audioThread != null) {
            audioThread.interrupt();
            audioThread = null;
        }
    }

    public void vibrateClick() {
        if (vibrator == null || !vibrator.hasVibrator()) return;
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            vibrator.vibrate(VibrationEffect.createPredefined(VibrationEffect.EFFECT_CLICK));
        } else {
            vibrator.vibrate(VibrationEffect.createOneShot(20L, 180));
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {}

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (!running) return;
        long nowNs = event.timestamp;
        int type = event.sensor.getType();
        if (type == Sensor.TYPE_GYROSCOPE) {
            gx = event.values[0];
            gy = event.values[1];
            gz = event.values[2];
            return;
        }
        if (type == Sensor.TYPE_LINEAR_ACCELERATION) {
            linAx = event.values[0];
            linAy = event.values[1];
            linAz = event.values[2];
            return;
        }
        if (type != Sensor.TYPE_ACCELEROMETER) return;

        rawAx = event.values[0];
        rawAy = event.values[1];
        rawAz = event.values[2];
        lpGx = 0.92f * lpGx + 0.08f * rawAx;
        lpGy = 0.92f * lpGy + 0.08f * rawAy;
        lpGz = 0.92f * lpGz + 0.08f * rawAz;
        if (linAccelSensor == null) {
            linAx = rawAx - lpGx;
            linAy = rawAy - lpGy;
            linAz = rawAz - lpGz;
        }

        if (rateWindowStartNs == 0L) rateWindowStartNs = nowNs;
        rateCounter++;
        long elNs = nowNs - rateWindowStartNs;
        if (elNs >= 400_000_000L) {
            measuredHz = Math.max(50f, Math.min(1200f, rateCounter * 1e9f / elNs));
            rateCounter = 0;
            rateWindowStartNs = nowNs;
        }

        float dt = lastImuNs > 0L ? Math.max(0.0005f, Math.min(0.04f, (nowNs - lastImuNs) * 1e-9f)) : 0.0025f;
        lastImuNs = nowNs;

        if (recording) {
            float tSec = System.nanoTime() * 1e-9f;
            synchronized (imuSamples) {
                if (imuSamples.size() < 20000) {
                    imuSamples.add(new float[]{tSec, linAx, linAy, linAz, gx, gy, gz});
                }
            }
        }

        float gNorm = Math.max(1f, (float) Math.sqrt(rawAx * rawAx + rawAy * rawAy + rawAz * rawAz));
        float cosTilt = Math.max(-1f, Math.min(1f, Math.abs(rawAz) / gNorm));
        float tiltDeg = (float) Math.toDegrees(Math.acos(cosTilt));
        float rollDeg = (float) Math.toDegrees(Math.atan2(rawAx, Math.max(0.5, Math.abs(rawAz))));
        float pitchDeg = (float) Math.toDegrees(Math.atan2(rawAy, Math.max(0.5, Math.abs(rawAz))));

        int phoneAxis = STEP_PHONE_AXIS[activeStepIdx];
        float axisA = (phoneAxis == 0) ? linAx : linAy;
        float jerk = Math.abs(axisA - prevAxisA) / dt;
        prevAxisA = axisA;
        smoothVel = smoothVel * 0.96f + axisA * dt;

        long nowMs = System.currentTimeMillis();
        float alignProg = 1f;
        if ("WAIT_POSE".equals(subPhase)) {
            float dtMs = Math.max(0f, Math.min(100f, nowMs - lastAlignMs));
            lastAlignMs = nowMs;
            float gMag = (float) Math.sqrt(gx * gx + gy * gy + gz * gz);
            if (tiltDeg <= 18f && gMag < 0.45f) alignedMs += dtMs;
            else alignedMs = Math.max(0f, alignedMs - dtMs * 1.4f);
            alignProg = Math.min(1f, alignedMs / 650f);
            if (alignProg >= 1f) {
                beginSonarProbe();
            }
        } else if ("SHAKE".equals(subPhase)) {
            if (nowMs - lastHitMs > 170L) {
                float mp = latestMicPeak;
                boolean hit = (mp > 0.06f && jerk > 240f) || (jerk > 580f && Math.abs(smoothVel) > 0.07f)
                        || (mp > 0.16f && Math.abs(axisA) > 2.2f);
                if (hit) {
                    lastHitMs = nowMs;
                    boolean hitPos = Math.abs(smoothVel) > 0.03f ? (smoothVel > 0f) : (axisA < 0f);
                    int wallIdx = hitPos ? STEP_POS_WALL[activeStepIdx] : STEP_NEG_WALL[activeStepIdx];
                    if (hitPos) posHits++; else negHits++;
                    vibrateClick();
                    callback.onWallHit(wallIdx, negHits, posHits);
                    if (negHits >= 3 && posHits >= 3) {
                        completeStepInternal();
                    }
                }
            }
        }

        if (nowMs - lastUiEmitMs >= 33L) {
            lastUiEmitMs = nowMs;
            callback.onTelemetry(measuredHz, alignProg, axisA, latestMicPeak, rollDeg, pitchDeg);
        }
    }

    private void beginSonarProbe() {
        if (!"WAIT_POSE".equals(subPhase)) return;
        subPhase = "SONAR";
        vibrateClick();
        callback.onSubPhase(activeStepIdx, "SONAR", "姿态已锁定 ✓ 正在发射线性马达脉冲与 130~7400Hz 声呐扫频…");

        probeThread = new Thread(() -> {
            try {
                Thread.sleep(130);
                // 1. LRA vibration mechanical admittance burst
                List<Float> zSamples = new ArrayList<>(128);
                if (vibrator != null && vibrator.hasVibrator()) {
                    long[] pat = {0, 130, 40, 260};
                    int[] amps = {0, 255, 0, 255};
                    vibrator.vibrate(VibrationEffect.createWaveform(pat, amps, -1));
                }
                long tEnd = System.currentTimeMillis() + 430;
                while (running && System.currentTimeMillis() < tEnd) {
                    zSamples.add(linAz);
                    Thread.sleep(4);
                }
                if (!zSamples.isEmpty()) {
                    double sumSq = 0;
                    for (float v : zSamples) sumSq += v * v;
                    probedLraRms = Math.max(0.18f, Math.min(0.85f, (float) Math.sqrt(sumSq / zSamples.size())));
                }

                Thread.sleep(80);
                // 2. 130 -> 7400 Hz log-chirp acoustic sonar
                short[] chirp = generateLogChirp(SAMPLE_RATE, 0.52f, 130f, 7400f);
                synchronized (chirpPcmBuf) { chirpPcmBuf.clear(); }
                capturingChirp = true;
                playChirpBlocking(chirp);
                Thread.sleep(75);
                capturingChirp = false;

                short[] recCopy;
                synchronized (chirpPcmBuf) {
                    recCopy = new short[chirpPcmBuf.size()];
                    for (int i = 0; i < recCopy.length; i++) recCopy[i] = chirpPcmBuf.get(i);
                }
                analyzeChirpSpectrum(chirp, recCopy);

                if (!running) return;
                synchronized (imuSamples) { imuSamples.clear(); }
                synchronized (audioFeatures) { audioFeatures.clear(); }
                negHits = 0;
                posHits = 0;
                recording = true;
                subPhase = "SHAKE";
                vibrateClick();
                callback.onSubPhase(activeStepIdx, "SHAKE", "");
            } catch (InterruptedException ignored) {
            }
        }, "SonarProbeThread");
        probeThread.start();
    }

    private void completeStepInternal() {
        if ("DONE".equals(subPhase)) return;
        subPhase = "DONE";
        recording = false;

        List<float[]> imuCopy;
        List<float[]> audCopy;
        synchronized (imuSamples) { imuCopy = new ArrayList<>(imuSamples); }
        synchronized (audioFeatures) { audCopy = new ArrayList<>(audioFeatures); }
        int finishedIdx = activeStepIdx;
        float fs = measuredHz;
        stop();

        try {
            JSONObject root = new JSONObject();
            root.put("stepIdx", finishedIdx);
            root.put("fs", fs);

            // Downsample slightly only if > 4000 samples to keep JSON serialization instant
            int stride = Math.max(1, imuCopy.size() / 3600);
            JSONArray imuArr = new JSONArray();
            for (int i = 0; i < imuCopy.size(); i += stride) {
                float[] s = imuCopy.get(i);
                JSONObject o = new JSONObject();
                o.put("tSec", s[0]);
                o.put("ax", s[1]);
                o.put("ay", s[2]);
                o.put("az", s[3]);
                o.put("gx", s[4]);
                o.put("gy", s[5]);
                o.put("gz", s[6]);
                imuArr.put(o);
            }
            root.put("imu", imuArr);

            JSONArray audArr = new JSONArray();
            for (float[] a : audCopy) {
                JSONObject o = new JSONObject();
                o.put("tSec", a[0]);
                o.put("rms", a[1]);
                o.put("peak", a[2]);
                o.put("centroid", a[3]);
                audArr.put(o);
            }
            root.put("audio", audArr);

            JSONObject probe = new JSONObject();
            probe.put("face", STEP_PROBED_FACE[finishedIdx]);
            probe.put("lraRms", probedLraRms);
            probe.put("resPeakHz", probedResHz);
            probe.put("decayMs", probedDecayMs);
            JSONArray b16 = new JSONArray();
            for (float b : probedBands16) b16.put(b);
            probe.put("bands16", b16);
            root.put("probe", probe);

            callback.onStepDataReady(finishedIdx, root.toString());
        } catch (Throwable ignored) {
        }
    }

    private void startAudioThread() {
        audioThread = new Thread(() -> {
            int minBuf = Math.max(4096, AudioRecord.getMinBufferSize(
                    SAMPLE_RATE, AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT));

            AudioManager am = (AudioManager) context.getSystemService(Context.AUDIO_SERVICE);
            String unproc = am.getProperty(AudioManager.PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED);
            int[] sources = "true".equals(unproc)
                    ? new int[]{MediaRecorder.AudioSource.UNPROCESSED, MediaRecorder.AudioSource.VOICE_RECOGNITION, MediaRecorder.AudioSource.MIC}
                    : new int[]{MediaRecorder.AudioSource.VOICE_RECOGNITION, MediaRecorder.AudioSource.MIC};

            AudioRecord rec = null;
            for (int src : sources) {
                try {
                    AudioRecord cand = new AudioRecord(src, SAMPLE_RATE, AudioFormat.CHANNEL_IN_MONO,
                            AudioFormat.ENCODING_PCM_16BIT, minBuf * 2);
                    if (cand.getState() == AudioRecord.STATE_INITIALIZED) {
                        rec = cand;
                        break;
                    }
                    cand.release();
                } catch (Throwable ignored) {}
            }
            if (rec == null) return;

            short[] buf = new short[512];
            float[] re = new float[512];
            float[] im = new float[512];
            try {
                rec.startRecording();
                while (running && !Thread.currentThread().isInterrupted()) {
                    int n = rec.read(buf, 0, buf.length);
                    if (n <= 0) continue;
                    if (capturingChirp) {
                        synchronized (chirpPcmBuf) {
                            if (chirpPcmBuf.size() + n <= 65536) {
                                for (int i = 0; i < n; i++) chirpPcmBuf.add(buf[i]);
                            }
                        }
                    }
                    double sumSq = 0;
                    float peak = 0f;
                    for (int i = 0; i < 512; i++) {
                        float v = (i < n) ? (buf[i] / 32768f) : 0f;
                        float av = Math.abs(v);
                        if (av > peak) peak = av;
                        sumSq += v * v;
                        float hann = (float) (0.5 * (1.0 - Math.cos(2.0 * Math.PI * i / 511.0)));
                        re[i] = v * hann;
                        im[i] = 0f;
                    }
                    latestMicPeak = peak;
                    if (recording) {
                        fft(re, im);
                        double wSum = 0, mSum = 0;
                        float binHz = SAMPLE_RATE / 512f;
                        for (int b = 2; b < 150; b++) {
                            double mag = Math.sqrt(re[b] * re[b] + im[b] * im[b]);
                            wSum += b * binHz * mag;
                            mSum += mag;
                        }
                        float cent = mSum > 1e-8 ? (float) (wSum / mSum) : 1100f;
                        float rms = (float) Math.sqrt(sumSq / 512.0);
                        float tSec = System.nanoTime() * 1e-9f;
                        synchronized (audioFeatures) {
                            if (audioFeatures.size() < 4000) {
                                audioFeatures.add(new float[]{tSec, rms, peak, cent});
                            }
                        }
                    }
                }
            } catch (Throwable ignored) {
            } finally {
                try { rec.stop(); } catch (Throwable ignored) {}
                rec.release();
            }
        }, "RawAudio48kThread");
        audioThread.start();
    }

    private short[] generateLogChirp(int sr, float dur, float f0, float f1) {
        int total = (int) (sr * dur);
        short[] out = new short[total];
        double k = Math.log(f1 / f0);
        int taper = Math.max(1, (int) (total * 0.08f));
        for (int i = 0; i < total; i++) {
            double t = (double) i / sr;
            double ph = 2.0 * Math.PI * f0 * dur / k * (Math.exp(k * t / dur) - 1.0);
            double env = (i < taper) ? 0.5 * (1.0 - Math.cos(Math.PI * i / taper))
                    : (i > total - taper) ? 0.5 * (1.0 - Math.cos(Math.PI * (total - i) / taper)) : 1.0;
            out[i] = (short) Math.max(-32767, Math.min(32767, (int) (Math.sin(ph) * env * 0.8 * 32767)));
        }
        return out;
    }

    private void playChirpBlocking(short[] pcm) {
        try {
            AudioTrack track = new AudioTrack.Builder()
                    .setAudioAttributes(new AudioAttributes.Builder()
                            .setUsage(AudioAttributes.USAGE_ASSISTANCE_SONIFICATION)
                            .setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION)
                            .build())
                    .setAudioFormat(new AudioFormat.Builder()
                            .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                            .setSampleRate(SAMPLE_RATE)
                            .setChannelMask(AudioFormat.CHANNEL_OUT_MONO)
                            .build())
                    .setBufferSizeInBytes(pcm.length * 2)
                    .setTransferMode(AudioTrack.MODE_STATIC)
                    .build();
            track.write(pcm, 0, pcm.length);
            track.play();
            Thread.sleep((pcm.length * 1000L / SAMPLE_RATE) + 35L);
            track.stop();
            track.release();
        } catch (Throwable ignored) {}
    }

    private void analyzeChirpSpectrum(short[] emitted, short[] recorded) {
        if (recorded.length < 1024) return;
        int n = 32768;
        float[] xr = new float[n], xi = new float[n];
        float[] yr = new float[n], yi = new float[n];
        for (int i = 0; i < Math.min(emitted.length, n); i++) xr[i] = emitted[i] / 32768f;
        for (int i = 0; i < Math.min(recorded.length, n); i++) yr[i] = recorded[i] / 32768f;
        fft(xr, xi);
        fft(yr, yi);

        float binHz = (float) SAMPLE_RATE / n;
        float bestMag = -1f, bestHz = 410f;
        double logMin = Math.log(130.0), logMax = Math.log(7200.0);
        float[] bSum = new float[16];
        int[] bCnt = new int[16];
        for (int b = 1; b < n / 2; b++) {
            float f = b * binHz;
            if (f < 130f || f > 7200f) continue;
            float den = xr[b] * xr[b] + xi[b] * xi[b] + 1e-3f;
            float hr = (yr[b] * xr[b] + yi[b] * xi[b]) / den;
            float hi = (yi[b] * xr[b] - yr[b] * xi[b]) / den;
            float mag = (float) Math.sqrt(hr * hr + hi * hi);
            if (f >= 160f && f <= 2200f && mag > bestMag) {
                bestMag = mag;
                bestHz = f;
            }
            int bi = Math.min(15, Math.max(0, (int) (((Math.log(f) - logMin) / (logMax - logMin)) * 16.0)));
            bSum[bi] += (float) (20.0 * Math.log10(Math.max(1e-5f, mag)));
            bCnt[bi]++;
        }
        float mn = 1e9f, mx = -1e9f;
        float[] out = new float[16];
        for (int i = 0; i < 16; i++) {
            out[i] = bCnt[i] > 0 ? (bSum[i] / bCnt[i]) : -60f;
            if (out[i] < mn) mn = out[i];
            if (out[i] > mx) mx = out[i];
        }
        float sp = Math.max(1e-3f, mx - mn);
        for (int i = 0; i < 16; i++) out[i] = (out[i] - mn) / sp;
        probedResHz = bestHz;
        probedBands16 = out;
    }

    private static void fft(float[] re, float[] im) {
        int n = re.length;
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; (j & bit) != 0; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                float tr = re[i]; re[i] = re[j]; re[j] = tr;
                float ti = im[i]; im[i] = im[j]; im[j] = ti;
            }
        }
        for (int len = 2; len <= n; len <<= 1) {
            double ang = -2.0 * Math.PI / len;
            float wlR = (float) Math.cos(ang), wlI = (float) Math.sin(ang);
            int half = len >> 1;
            for (int i = 0; i < n; i += len) {
                float wR = 1f, wI = 0f;
                for (int k = 0; k < half; k++) {
                    float uR = re[i + k], uI = im[i + k];
                    float vR = re[i + k + half] * wR - im[i + k + half] * wI;
                    float vI = re[i + k + half] * wI + im[i + k + half] * wR;
                    re[i + k] = uR + vR; im[i + k] = uI + vI;
                    re[i + k + half] = uR - vR; im[i + k + half] = uI - vI;
                    float nwR = wR * wlR - wI * wlI;
                    wI = wR * wlI + wI * wlR;
                    wR = nwR;
                }
            }
        }
    }
}
