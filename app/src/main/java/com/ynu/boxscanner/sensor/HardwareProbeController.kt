package com.ynu.boxscanner.sensor

import android.annotation.SuppressLint
import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioManager
import android.media.AudioRecord
import android.media.AudioTrack
import android.media.MediaRecorder
import android.os.Build
import android.os.VibrationEffect
import android.os.Vibrator
import android.os.VibratorManager
import com.ynu.boxscanner.dsp.SignalDsp
import com.ynu.boxscanner.model.AudioFrameFeature
import com.ynu.boxscanner.model.BoxWall
import com.ynu.boxscanner.model.ImuSample
import com.ynu.boxscanner.model.ScanStep
import com.ynu.boxscanner.model.StepCaptureData
import com.ynu.boxscanner.model.StepSubPhase
import com.ynu.boxscanner.model.VibroAcousticProbeResult
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.util.concurrent.CopyOnWriteArrayList
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * High-rate native hardware probe controller:
 *   - 400-500+ Hz IMU via SENSOR_DELAY_FASTEST + HIGH_SAMPLING_RATE_SENSORS
 *   - 48,000 Hz raw unprocessed PCM AudioRecord
 *   - LRA VibrationEffect mechanical admittance burst + AudioTrack 130-7400 Hz log-chirp sonar
 *   - Real-time horizontal pose alignment gate & live 6-wall collision flash feedback
 */
class HardwareProbeController(
    private val context: Context,
    private val scope: CoroutineScope
) : SensorEventListener {

    interface Listener {
        fun onLiveTelemetry(
            imuHz: Float,
            tiltErrorDeg: Float,
            alignProgress: Float,
            shakeAccelMps2: Float,
            shockAccelMps2: Float,
            micPeak: Float,
            phoneRollDeg: Float,
            phonePitchDeg: Float
        )
        fun onSubPhaseChanged(step: ScanStep, subPhase: StepSubPhase, statusText: String)
        fun onLiveWallHit(wall: BoxWall, negHits: Int, posHits: Int, intensity: Float)
        fun onStepFinished(data: StepCaptureData)
    }

    var listener: Listener? = null

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val vibrator: Vibrator = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        val vm = context.getSystemService(Context.VIBRATOR_MANAGER_SERVICE) as VibratorManager
        vm.defaultVibrator
    } else {
        @Suppress("DEPRECATION")
        context.getSystemService(Context.VIBRATOR_SERVICE) as Vibrator
    }

    private val accelSensor: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
    private val linearAccelSensor: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION)
    private val gyroSensor: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)

    private var activeStep: ScanStep? = null
    private var subPhase: StepSubPhase = StepSubPhase.WAIT_POSE_ALIGN
    private var running = false

    // Live IMU state
    private var latestRawAx = 0f
    private var latestRawAy = 0f
    private var latestRawAz = 9.81f
    private var latestLinAx = 0f
    private var latestLinAy = 0f
    private var latestLinAz = 0f
    private var lpGravX = 0f
    private var lpGravY = 0f
    private var lpGravZ = 9.81f
    private var latestGx = 0f
    private var latestGy = 0f
    private var latestGz = 0f
    private var prevShakeAxisAccel = 0f

    // Sampling rate estimation
    private var imuCounter = 0
    private var rateWindowStartNs = 0L
    private var measuredImuHz = 200f

    // Alignment gate timer
    private var alignedAccumMs = 0f
    private var lastAlignCheckMs = 0L

    // Recording buffers for the active step
    private val recordedImu = ArrayList<ImuSample>(8192)
    private val recordedAudio = CopyOnWriteArrayList<AudioFrameFeature>()
    @Volatile private var recordingStepData = false
    @Volatile private var capturingChirpPcm = false
    private val chirpRecordedBuffer = ArrayList<Short>(65536)
    private var latestVibroProbe: VibroAcousticProbeResult? = null

    // Online real-time wall-hit tracker during SHAKE_6WALL
    private var negWallHits = 0
    private var posWallHits = 0
    private var lastLiveHitTimeMs = 0L
    private var smoothedAxisVel = 0f
    private var lastImuEventNs = 0L

    private var audioJob: Job? = null
    private var probeJob: Job? = null

    fun startStep(step: ScanStep) {
        stop()
        activeStep = step
        subPhase = StepSubPhase.WAIT_POSE_ALIGN
        running = true
        alignedAccumMs = 0f
        lastAlignCheckMs = System.currentTimeMillis()
        negWallHits = 0
        posWallHits = 0
        smoothedAxisVel = 0f
        lastImuEventNs = 0L
        synchronized(recordedImu) { recordedImu.clear() }
        recordedAudio.clear()
        recordingStepData = false
        capturingChirpPcm = false

        accelSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST)
        }
        linearAccelSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST)
        }
        gyroSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST)
        }

        startAudioCaptureLoop()
        listener?.onSubPhaseChanged(step, StepSubPhase.WAIT_POSE_ALIGN, step.flipInstruction)
    }

    fun forceCompleteCurrentStep() {
        val step = activeStep ?: return
        if (!running || subPhase == StepSubPhase.STEP_COMPLETE) return
        completeStepInternal(step)
    }

    fun stop() {
        running = false
        recordingStepData = false
        capturingChirpPcm = false
        sensorManager.unregisterListener(this)
        probeJob?.cancel()
        audioJob?.cancel()
        probeJob = null
        audioJob = null
    }

    fun triggerConfirmTick() {
        if (!vibrator.hasVibrator()) return
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            vibrator.vibrate(VibrationEffect.createPredefined(VibrationEffect.EFFECT_CLICK))
        } else {
            vibrator.vibrate(VibrationEffect.createOneShot(22L, 180))
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    override fun onSensorChanged(event: SensorEvent) {
        if (!running) return
        val step = activeStep ?: return
        val nowNs = event.timestamp

        when (event.sensor.type) {
            Sensor.TYPE_GYROSCOPE -> {
                latestGx = event.values[0]
                latestGy = event.values[1]
                latestGz = event.values[2]
            }
            Sensor.TYPE_LINEAR_ACCELERATION -> {
                latestLinAx = event.values[0]
                latestLinAy = event.values[1]
                latestLinAz = event.values[2]
            }
            Sensor.TYPE_ACCELEROMETER -> {
                latestRawAx = event.values[0]
                latestRawAy = event.values[1]
                latestRawAz = event.values[2]

                // High-pass fallback if hardware TYPE_LINEAR_ACCELERATION is absent
                val alpha = 0.92f
                lpGravX = alpha * lpGravX + (1f - alpha) * latestRawAx
                lpGravY = alpha * lpGravY + (1f - alpha) * latestRawAy
                lpGravZ = alpha * lpGravZ + (1f - alpha) * latestRawAz
                if (linearAccelSensor == null) {
                    latestLinAx = latestRawAx - lpGravX
                    latestLinAy = latestRawAy - lpGravY
                    latestLinAz = latestRawAz - lpGravZ
                }

                // Update IMU Hz
                if (rateWindowStartNs == 0L) rateWindowStartNs = nowNs
                imuCounter++
                val elapsedNs = nowNs - rateWindowStartNs
                if (elapsedNs >= 400_000_000L) {
                    measuredImuHz = (imuCounter * 1_000_000_000f / elapsedNs).coerceIn(50f, 1200f)
                    imuCounter = 0
                    rateWindowStartNs = nowNs
                }

                val dt = if (lastImuEventNs > 0L) {
                    ((nowNs - lastImuEventNs) * 1e-9f).coerceIn(0.0005f, 0.05f)
                } else 0.0025f
                lastImuEventNs = nowNs

                if (recordingStepData) {
                    val sample = ImuSample(
                        timestampNs = nowNs,
                        ax = latestLinAx,
                        ay = latestLinAy,
                        az = latestLinAz,
                        gx = latestGx,
                        gy = latestGy,
                        gz = latestGz,
                        rawAx = latestRawAx,
                        rawAy = latestRawAy,
                        rawAz = latestRawAz
                    )
                    synchronized(recordedImu) {
                        recordedImu.add(sample)
                    }
                }

                // Compute tilt error from horizontal screen-up (gravity along +Z in raw accel)
                val gNorm = max(1f, sqrt(latestRawAx * latestRawAx + latestRawAy * latestRawAy + latestRawAz * latestRawAz))
                val cosTilt = (latestRawAz / gNorm).coerceIn(-1f, 1f)
                val tiltDeg = Math.toDegrees(acos(cosTilt.toDouble())).toFloat()
                val rollDeg = Math.toDegrees(kotlin.math.atan2(latestRawAx.toDouble(), max(0.5, latestRawAz.toDouble()))).toFloat()
                val pitchDeg = Math.toDegrees(kotlin.math.atan2(latestRawAy.toDouble(), max(0.5, latestRawAz.toDouble()))).toFloat()

                val axisAccel = if (step.phoneShakeAxis == 0) latestLinAx else latestLinAy
                val shockJerk = abs(axisAccel - prevShakeAxisAccel) / max(0.001f, dt)
                prevShakeAxisAccel = axisAccel

                // Leaky velocity integrator for online impact wall polarity classification
                smoothedAxisVel = smoothedAxisVel * 0.965f + axisAccel * dt

                handleStateMachineOnImu(step, tiltDeg, axisAccel, shockJerk, rollDeg, pitchDeg)
            }
        }
    }

    private fun handleStateMachineOnImu(
        step: ScanStep,
        tiltDeg: Float,
        axisAccel: Float,
        shockJerk: Float,
        rollDeg: Float,
        pitchDeg: Float
    ) {
        val nowMs = System.currentTimeMillis()
        val latestMicPeak = recordedAudio.lastOrNull()?.peakAmplitude ?: 0f

        if (subPhase == StepSubPhase.WAIT_POSE_ALIGN) {
            val dtMs = (nowMs - lastAlignCheckMs).coerceIn(0L, 100L).toFloat()
            lastAlignCheckMs = nowMs
            val gyroMag = sqrt(latestGx * latestGx + latestGy * latestGy + latestGz * latestGz)
            if (tiltDeg <= 18f && gyroMag < 0.45f) {
                alignedAccumMs += dtMs
            } else {
                alignedAccumMs = max(0f, alignedAccumMs - dtMs * 1.4f)
            }
            val progress = (alignedAccumMs / 650f).coerceIn(0f, 1f)
            listener?.onLiveTelemetry(
                imuHz = measuredImuHz,
                tiltErrorDeg = tiltDeg,
                alignProgress = progress,
                shakeAccelMps2 = axisAccel,
                shockAccelMps2 = shockJerk * 0.004f,
                micPeak = latestMicPeak,
                phoneRollDeg = rollDeg,
                phonePitchDeg = pitchDeg
            )
            if (progress >= 1f) {
                beginVibroChirpProbe(step)
            }
            return
        }

        listener?.onLiveTelemetry(
            imuHz = measuredImuHz,
            tiltErrorDeg = tiltDeg,
            alignProgress = 1f,
            shakeAccelMps2 = axisAccel,
            shockAccelMps2 = shockJerk * 0.004f,
            micPeak = latestMicPeak,
            phoneRollDeg = rollDeg,
            phonePitchDeg = pitchDeg
        )

        // Online live collision detector during SHAKE_6WALL for instant UI wall-hit flash
        if (subPhase == StepSubPhase.SHAKE_6WALL && nowMs - lastLiveHitTimeMs > 170L) {
            val recentMic = recordedAudio.takeLast(4).maxOfOrNull { it.peakAmplitude } ?: 0f
            val isImpact = (recentMic > 0.065f && shockJerk > 260f) ||
                (shockJerk > 620f && abs(smoothedAxisVel) > 0.08f) ||
                (recentMic > 0.16f && abs(axisAccel) > 2.2f)

            if (isImpact) {
                lastLiveHitTimeMs = nowMs
                // When box moves toward +axis and reverses (axisAccel < 0 or velocity was > 0), object hits +Wall
                val hitPositive = if (abs(smoothedAxisVel) > 0.03f) {
                    smoothedAxisVel > 0f
                } else {
                    axisAccel < 0f
                }
                val wall = if (hitPositive) step.positiveWall else step.negativeWall
                if (hitPositive) posWallHits++ else negWallHits++
                val intensity = min(1f, recentMic * 2.2f + shockJerk / 1800f)
                triggerConfirmTick()
                listener?.onLiveWallHit(wall, negWallHits, posWallHits, intensity)

                if (negWallHits >= step.requiredHitsPerWall && posWallHits >= step.requiredHitsPerWall) {
                    completeStepInternal(step)
                }
            }
        }
    }

    private fun beginVibroChirpProbe(step: ScanStep) {
        if (subPhase != StepSubPhase.WAIT_POSE_ALIGN) return
        subPhase = StepSubPhase.VIBRO_CHIRP_PROBE
        triggerConfirmTick()
        listener?.onSubPhaseChanged(
            step,
            StepSubPhase.VIBRO_CHIRP_PROBE,
            "姿态已锁定 ✓ 正在发射马达震动与声呐扫频脉冲，请保持贴紧静止 1.2 秒…"
        )

        probeJob = scope.launch(Dispatchers.Default) {
            delay(140L)
            // 1. LRA vibration burst (420 ms) while measuring normal-axis Z admittance
            val lraImuStart = ArrayList<Float>(256)
            if (vibrator.hasVibrator()) {
                val pattern = longArrayOf(0, 120, 40, 260)
                val amplitudes = intArrayOf(0, 255, 0, 255)
                vibrator.vibrate(VibrationEffect.createWaveform(pattern, amplitudes, -1))
            }
            val tEndLra = System.currentTimeMillis() + 430L
            while (System.currentTimeMillis() < tEndLra && isActive) {
                lraImuStart.add(latestLinAz)
                delay(4L)
            }
            val lraRms = if (lraImuStart.isNotEmpty()) {
                sqrt(lraImuStart.sumOf { (it * it).toDouble() } / lraImuStart.size).toFloat()
            } else 0.45f

            delay(90L)

            // 2. Acoustic Chirp sweep (130 -> 7400 Hz over 550 ms)
            val chirpPcm = SignalDsp.generateLogChirpPcm16(
                sampleRate = 48000,
                durationSec = 0.55f,
                f0Hz = 130f,
                f1Hz = 7400f
            )
            synchronized(chirpRecordedBuffer) { chirpRecordedBuffer.clear() }
            capturingChirpPcm = true
            playChirpBlocking(chirpPcm, 48000)
            delay(85L)
            capturingChirpPcm = false

            val recordedCopy: ShortArray
            synchronized(chirpRecordedBuffer) {
                recordedCopy = ShortArray(chirpRecordedBuffer.size) { chirpRecordedBuffer[it] }
            }

            latestVibroProbe = SignalDsp.analyzeChirpTransfer(
                face = step.probedFace,
                lraRmsAccelMps2 = lraRms,
                emittedChirp = chirpPcm,
                recordedPcm = recordedCopy,
                sampleRate = 48000
            )

            withContext(Dispatchers.Main) {
                if (!running || activeStep != step) return@withContext
                synchronized(recordedImu) { recordedImu.clear() }
                recordedAudio.clear()
                negWallHits = 0
                posWallHits = 0
                recordingStepData = true
                subPhase = StepSubPhase.SHAKE_6WALL
                triggerConfirmTick()
                listener?.onSubPhaseChanged(step, StepSubPhase.SHAKE_6WALL, step.shakeInstruction)
            }
        }
    }

    private fun completeStepInternal(step: ScanStep) {
        if (subPhase == StepSubPhase.STEP_COMPLETE) return
        subPhase = StepSubPhase.STEP_COMPLETE
        recordingStepData = false

        val imuSnapshot: List<ImuSample>
        synchronized(recordedImu) {
            imuSnapshot = recordedImu.toList()
        }
        val audioSnapshot = recordedAudio.toList()
        val probe = latestVibroProbe ?: VibroAcousticProbeResult(
            face = step.probedFace,
            lraRmsAccelMps2 = 0.45f,
            resonantPeakHz = 410f,
            decayTimeMs = 26f,
            spectralBands16 = FloatArray(16) { 0.5f }
        )

        stop()
        val data = StepCaptureData(
            step = step,
            imuSamplingRateHz = measuredImuHz,
            imuSamples = imuSnapshot,
            audioFeatures = audioSnapshot,
            vibroProbe = probe
        )
        listener?.onSubPhaseChanged(step, StepSubPhase.STEP_COMPLETE, "本面探测完成 ✓")
        listener?.onStepFinished(data)
    }

    @SuppressLint("MissingPermission")
    private fun startAudioCaptureLoop() {
        audioJob = scope.launch(Dispatchers.IO) {
            val sampleRate = 48000
            val minBuf = AudioRecord.getMinBufferSize(
                sampleRate,
                AudioFormat.CHANNEL_IN_MONO,
                AudioFormat.ENCODING_PCM_16BIT
            ).coerceAtLeast(4096)

            val sourcesToTry = buildList {
                val am = context.getSystemService(Context.AUDIO_SERVICE) as AudioManager
                val supportsUnprocessed = am.getProperty(AudioManager.PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED)
                if (supportsUnprocessed == "true") {
                    add(MediaRecorder.AudioSource.UNPROCESSED)
                }
                // VOICE_RECOGNITION disables OEM AGC & noise suppression per Android CDD
                add(MediaRecorder.AudioSource.VOICE_RECOGNITION)
                add(MediaRecorder.AudioSource.MIC)
            }

            var record: AudioRecord? = null
            for (src in sourcesToTry) {
                try {
                    val candidate = AudioRecord(
                        src,
                        sampleRate,
                        AudioFormat.CHANNEL_IN_MONO,
                        AudioFormat.ENCODING_PCM_16BIT,
                        minBuf * 2
                    )
                    if (candidate.state == AudioRecord.STATE_INITIALIZED) {
                        record = candidate
                        break
                    } else {
                        candidate.release()
                    }
                } catch (_: Throwable) {
                }
            }

            if (record == null) return@launch

            val frameSize = 512
            val readBuf = ShortArray(frameSize)
            try {
                record.startRecording()
                while (isActive && running) {
                    val read = record.read(readBuf, 0, frameSize)
                    if (read > 0) {
                        if (capturingChirpPcm) {
                            synchronized(chirpRecordedBuffer) {
                                if (chirpRecordedBuffer.size + read <= 65536) {
                                    for (i in 0 until read) chirpRecordedBuffer.add(readBuf[i])
                                }
                            }
                        }
                        if (read >= 256) {
                            val feat = SignalDsp.analyzeAudioFrame(
                                pcmWindow = readBuf,
                                offset = 0,
                                length = read,
                                sampleRate = sampleRate,
                                timestampNs = System.nanoTime()
                            )
                            if (recordingStepData || subPhase == StepSubPhase.WAIT_POSE_ALIGN) {
                                if (!recordingStepData && recordedAudio.size > 16) {
                                    recordedAudio.removeAt(0)
                                }
                                recordedAudio.add(feat)
                            }
                        }
                    }
                }
            } catch (_: Throwable) {
            } finally {
                try {
                    record.stop()
                } catch (_: Throwable) {
                }
                record.release()
            }
        }
    }

    private fun playChirpBlocking(pcm: ShortArray, sampleRate: Int) {
        try {
            val track = AudioTrack.Builder()
                .setAudioAttributes(
                    AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_ASSISTANCE_SONIFICATION)
                        .setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION)
                        .build()
                )
                .setAudioFormat(
                    AudioFormat.Builder()
                        .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                        .setSampleRate(sampleRate)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_MONO)
                        .build()
                )
                .setBufferSizeInBytes(pcm.size * 2)
                .setTransferMode(AudioTrack.MODE_STATIC)
                .build()

            track.write(pcm, 0, pcm.size)
            track.play()
            val sleepMs = (pcm.size * 1000L / sampleRate) + 40L
            Thread.sleep(sleepMs)
            track.stop()
            track.release()
        } catch (_: Throwable) {
        }
    }
}
