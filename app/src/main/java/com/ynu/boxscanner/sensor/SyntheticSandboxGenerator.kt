package com.ynu.boxscanner.sensor

import com.ynu.boxscanner.model.AudioFrameFeature
import com.ynu.boxscanner.model.BoxConfig
import com.ynu.boxscanner.model.ImuSample
import com.ynu.boxscanner.model.ScanStep
import com.ynu.boxscanner.model.StepCaptureData
import com.ynu.boxscanner.model.VibroAcousticProbeResult
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Generates physically consistent synthetic 450 Hz 6-axis IMU + 48 kHz audio frame features
 * using a 1D rigid-body sliding/rolling & momentum-recoil forward dynamic model across all 3 steps.
 * Serves both automated physics-solver verification tests and on-device sandbox demos.
 */
object SyntheticSandboxGenerator {

    enum class SandboxPreset(
        val titleCn: String,
        val trueMassG: Float,
        val trueDimCm: FloatArray,      // [dx, dy, dz]
        val trueComOffsetNorm: FloatArray, // [-1..1] relative to object size
        val rollingAxes: BooleanArray,  // [rollX, rollY, rollZ]
        val hardnessHz: Float,
        val oppositeAsymmetryZ: Float,  // e.g. figurine heavy wide base (-Z) vs sharp light head (+Z)
        val multiPartCount: Int
    ) {
        FIGURINE_85G(
            titleCn = "沙盒示例 1：偏心手办摆件 (85g · 底座重顶部轻)",
            trueMassG = 85f,
            trueDimCm = floatArrayOf(4.8f, 4.5f, 8.6f),
            trueComOffsetNorm = floatArrayOf(0.08f, -0.10f, -0.45f),
            rollingAxes = booleanArrayOf(false, false, false),
            hardnessHz = 2650f,
            oppositeAsymmetryZ = 0.58f,
            multiPartCount = 1
        ),
        STEEL_BALL_130G(
            titleCn = "沙盒示例 2：高密度实心球体 (130g · 全向滚动)",
            trueMassG = 130f,
            trueDimCm = floatArrayOf(4.2f, 4.2f, 4.2f),
            trueComOffsetNorm = floatArrayOf(0.0f, 0.0f, 0.0f),
            rollingAxes = booleanArrayOf(true, true, true),
            hardnessHz = 4800f,
            oppositeAsymmetryZ = 0.0f,
            multiPartCount = 1
        ),
        CYLINDER_CAN_70G(
            titleCn = "沙盒示例 3：圆柱体金属罐 (70g · 轴向平拍/径向滚动)",
            trueMassG = 70f,
            trueDimCm = floatArrayOf(4.6f, 4.6f, 8.2f),
            trueComOffsetNorm = floatArrayOf(0.0f, 0.0f, -0.05f),
            rollingAxes = booleanArrayOf(true, true, false),
            hardnessHz = 3600f,
            oppositeAsymmetryZ = 0.05f,
            multiPartCount = 1
        ),
        MULTI_PARTS_48G(
            titleCn = "沙盒示例 4：多组件盲盒配件包 (48g · 双独立散件)",
            trueMassG = 48f,
            trueDimCm = floatArrayOf(4.0f, 4.2f, 5.5f),
            trueComOffsetNorm = floatArrayOf(-0.15f, 0.12f, -0.18f),
            rollingAxes = booleanArrayOf(false, false, false),
            hardnessHz = 3200f,
            oppositeAsymmetryZ = 0.15f,
            multiPartCount = 2
        )
    }

    fun simulateThreeSteps(box: BoxConfig, preset: SandboxPreset): List<StepCaptureData> {
        return ScanStep.entries.map { step ->
            simulateSingleStep(box, preset, step)
        }
    }

    private fun simulateSingleStep(
        box: BoxConfig,
        preset: SandboxPreset,
        step: ScanStep
    ): StepCaptureData {
        val imuHz = 450f
        val dt = 1f / imuHz
        val durationSec = 3.2f
        val numImu = (durationSec * imuHz).toInt()

        val boxSpans = floatArrayOf(box.lengthXCm, box.widthYCm, box.heightZCm)
        val axis = step.boxShakeAxis
        val gapM = max(0.002f, (boxSpans[axis] - preset.trueDimCm[axis]) * 0.01f)
        val isRolling = preset.rollingAxes[axis]
        val mu = if (isRolling) 0.025f else 0.24f
        val restitution = (0.22f + (preset.hardnessHz / 8500f)).coerceIn(0.18f, 0.78f)
        val mSysG = box.emptyBoxMassG + box.phoneMassG
        val mObjG = preset.trueMassG

        // Forward 1D relative motion s in [-gapM/2, +gapM/2]
        var s = 0f
        var vRel = 0f
        val shakeFreq = 2.15f // ~2.15 Hz natural hand shake
        val shakeAmpMps2 = 13.5f

        val imuList = ArrayList<ImuSample>(numImu)
        val impactEvents = ArrayList<Triple<Float, Int, Float>>() // (timeSec, sign +1/-1, relSpeed)

        for (i in 0 until numImu) {
            val t = i * dt
            val handA = (shakeAmpMps2 * sin(2.0 * PI * shakeFreq * t)).toFloat()

            // Internal mass relative dynamics
            val frictionA = if (abs(vRel) > 0.002f) {
                -mu * 9.81f * kotlin.math.sign(vRel)
            } else {
                0f
            }
            val netRelA = if (abs(vRel) < 0.002f && abs(handA) < mu * 9.81f) {
                0f
            } else {
                -handA + frictionA
            }

            vRel += netRelA * dt
            s += vRel * dt

            var impactSign = 0
            var impactRelSpeed = 0f
            val halfGap = gapM * 0.5f
            if (s >= halfGap && vRel > 0.04f) {
                s = halfGap
                impactSign = +1
                impactRelSpeed = abs(vRel)
                vRel = -vRel * restitution
            } else if (s <= -halfGap && vRel < -0.04f) {
                s = -halfGap
                impactSign = -1
                impactRelSpeed = abs(vRel)
                vRel = -vRel * restitution
            }

            if (impactSign != 0) {
                impactEvents.add(Triple(t, impactSign, impactRelSpeed))
                if (preset.multiPartCount > 1) {
                    impactEvents.add(Triple(t + 0.038f, impactSign, impactRelSpeed * 0.55f))
                }
            }

            // Sum shock recoil pulses from recent impacts (3.5 ms Gaussian shock kernel)
            var recoilA = 0f
            var gyroBoxX = 0f
            var gyroBoxY = 0f
            var gyroBoxZ = 0f

            for ((tImp, sgn, vImp) in impactEvents) {
                val tau = t - tImp
                if (tau in -0.005f..0.018f) {
                    val deltaV = (1f + restitution) * (mObjG / (mSysG + mObjG)) * vImp
                    val sigma = 0.0022f
                    val gauss = (exp(-0.5 * (tau / sigma) * (tau / sigma)) / (sigma * sqrt(2.0 * PI))).toFloat()
                    val forceDirA = sgn * deltaV * gauss
                    recoilA += forceDirA

                    // Torque impulse proportional to CoM lever arm orthogonal to impact axis
                    val cx = preset.trueComOffsetNorm[0] * 0.5f * preset.trueDimCm[0] * 0.01f
                    val cy = preset.trueComOffsetNorm[1] * 0.5f * preset.trueDimCm[1] * 0.01f
                    val cz = preset.trueComOffsetNorm[2] * 0.5f * preset.trueDimCm[2] * 0.01f
                    val kTorque = 18.0f
                    when (axis) {
                        0 -> { // Force along sgn * X -> r x F = (0, cz*Fx, -cy*Fx)
                            gyroBoxY += cz * forceDirA * kTorque
                            gyroBoxZ += -cy * forceDirA * kTorque
                        }
                        1 -> { // Force along sgn * Y -> r x F = (-cz*Fy, 0, cx*Fy)
                            gyroBoxX += -cz * forceDirA * kTorque
                            gyroBoxZ += cx * forceDirA * kTorque
                        }
                        2 -> { // Force along sgn * Z -> r x F = (cy*Fz, -cx*Fz, 0)
                            gyroBoxX += cy * forceDirA * kTorque
                            gyroBoxY += -cx * forceDirA * kTorque
                        }
                    }
                }
            }

            val totalAxisA = handA + recoilA
            val phoneLinX = if (step.phoneShakeAxis == 0) totalAxisA else 0.08f * sin(9f * t)
            val phoneLinY = if (step.phoneShakeAxis == 1) totalAxisA else 0.08f * sin(7f * t)
            val phoneLinZ = 0.12f * sin(13f * t)

            // Map box gyro back to phone gyro via transpose of phoneToBox
            val (pgx, pgy, pgz) = when (step) {
                ScanStep.STEP_1_TOP_X -> Triple(gyroBoxX, gyroBoxY, gyroBoxZ)
                ScanStep.STEP_2_FRONT_Z -> Triple(gyroBoxX, gyroBoxZ, -gyroBoxY)
                ScanStep.STEP_3_RIGHT_Y -> Triple(-gyroBoxZ, gyroBoxY, gyroBoxX)
            }

            imuList.add(
                ImuSample(
                    timestampNs = (t * 1_000_000_000L).toLong(),
                    ax = phoneLinX,
                    ay = phoneLinY,
                    az = phoneLinZ,
                    gx = pgx,
                    gy = pgy,
                    gz = pgz,
                    rawAx = phoneLinX,
                    rawAy = phoneLinY,
                    rawAz = phoneLinZ + 9.81f
                )
            )
        }

        // Generate 48kHz audio frame features (~187 frames/sec)
        val audioRate = 187.5f
        val numAudio = (durationSec * audioRate).toInt()
        val audioList = ArrayList<AudioFrameFeature>(numAudio)
        for (j in 0 until numAudio) {
            val t = j / audioRate
            val rollingBg = if (isRolling) 0.035f + 0.02f * abs(sin(2.0 * PI * shakeFreq * t)).toFloat() else 0.008f
            var peak = rollingBg * 1.6f
            var rms = rollingBg
            var centroid = if (isRolling) 1450f else 900f
            var flatness = if (isRolling) 0.55f else 0.68f

            for ((tImp, sgn, vImp) in impactEvents) {
                val tau = t - tImp
                if (tau in -0.004f..0.024f) {
                    val env = exp(-max(0f, tau) / 0.0055f).toFloat()
                    val amp = min(0.95f, 0.28f * vImp * (0.6f + mObjG / 120f) * env)
                    if (amp > peak) {
                        peak = amp
                        rms = amp * 0.55f
                        val zMod = if (axis == 2) {
                            if (sgn > 0) (1f + preset.oppositeAsymmetryZ) else (1f - 0.5f * preset.oppositeAsymmetryZ)
                        } else 1f
                        centroid = (preset.hardnessHz * zMod).coerceIn(450f, 7500f)
                        flatness = 0.24f
                    }
                }
            }

            audioList.add(
                AudioFrameFeature(
                    timestampNs = (t * 1_000_000_000L).toLong(),
                    rmsEnergy = rms,
                    peakAmplitude = peak,
                    spectralCentroidHz = centroid,
                    spectralFlatness = flatness,
                    highFreqRatio = (centroid / 7500f).coerceIn(0.05f, 0.92f)
                )
            )
        }

        val trueVol = preset.trueDimCm[0] * preset.trueDimCm[1] * preset.trueDimCm[2]
        val fill = (trueVol / max(1f, box.volumeCm3)).coerceIn(0.05f, 0.92f)
        val faceProximityBias = when (step.probedFace.axisIndex) {
            0 -> 1f + 0.25f * preset.trueComOffsetNorm[0] * step.probedFace.sign
            1 -> 1f + 0.25f * preset.trueComOffsetNorm[1] * step.probedFace.sign
            else -> 1f + 0.25f * preset.trueComOffsetNorm[2] * step.probedFace.sign
        }
        val baseLra = (0.72f * (box.phoneMassG / (box.phoneMassG + box.emptyBoxMassG + mObjG * 0.55f * faceProximityBias)))
            .coerceIn(0.18f, 0.75f)

        val bands = FloatArray(16) { b ->
            val centerNorm = b / 15f
            val peakPos = (0.28f + 0.45f * fill).coerceIn(0.15f, 0.85f)
            (exp(-8.0 * (centerNorm - peakPos) * (centerNorm - peakPos))).toFloat()
        }

        val probe = VibroAcousticProbeResult(
            face = step.probedFace,
            lraRmsAccelMps2 = baseLra,
            resonantPeakHz = 280f + 520f * fill,
            decayTimeMs = (42f - 24f * fill).coerceIn(10f, 60f),
            spectralBands16 = bands
        )

        return StepCaptureData(
            step = step,
            imuSamplingRateHz = imuHz,
            imuSamples = imuList,
            audioFeatures = audioList,
            vibroProbe = probe
        )
    }
}
