package com.ynu.boxscanner.physics

import com.ynu.boxscanner.dsp.SignalDsp
import com.ynu.boxscanner.model.AudioFrameFeature
import com.ynu.boxscanner.model.BoxConfig
import com.ynu.boxscanner.model.BoxWall
import com.ynu.boxscanner.model.MaterialCategory
import com.ynu.boxscanner.model.ScanStep
import com.ynu.boxscanner.model.ShapeCategory
import com.ynu.boxscanner.model.StepCaptureData
import com.ynu.boxscanner.model.TomographyResult
import com.ynu.boxscanner.model.WallImpactEvent
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sign
import kotlin.math.sqrt

/**
 * 6-Wall Vibro-Inertial Tomography Physics Engine.
 *
 * Fuses 3 orthogonal scan steps (3-face active LRA + 130-7400 Hz chirp sonar + 6-wall horizontal
 * impact dynamics) to invert:
 *   1. 3D internal clearances & object bounding dimensions (dx, dy, dz) via zero-drift 1D forward-kinematic matching
 *   2. Object mass (g) via impact recoil momentum conservation + acoustic restitution + LRA admittance
 *   3. 3D Center of Mass (cx, cy, cz) via 6-wall gyroscope rotational impulse lever-arm triangulation
 *   4. Geometric primitive & material hardness classification
 *   5. 10x10x10 3D volumetric mass-density heatmap + 48D rotation-canonicalized multimodal fingerprint
 */
object TomographySolver {

    private data class AxisAnalysis(
        val boxAxis: Int,
        val impacts: List<WallImpactEvent>,
        val estimatedGapCm: Float,
        val objectSpanCm: Float,
        val rollingIndex: Float,
        val multiBounceRatio: Float,
        val oppositeSpectralAsymmetry: Float
    )

    fun solve(boxConfig: BoxConfig, stepsData: List<StepCaptureData>): TomographyResult {
        val byStep = stepsData.associateBy { it.step }
        val boxSpansCm = floatArrayOf(boxConfig.lengthXCm, boxConfig.widthYCm, boxConfig.heightZCm)

        // 1. Estimate overall cavity fill ratio from 3-face vibro-acoustic probes
        val probes = stepsData.map { it.vibroProbe }
        val avgResHz = probes.map { it.resonantPeakHz }.average().toFloat().takeIf { !it.isNaN() } ?: 400f
        val avgDecayMs = probes.map { it.decayTimeMs }.average().toFloat().takeIf { !it.isNaN() } ?: 28f
        val acousticFillEst = (
            0.6f * ((avgResHz - 260f) / 560f).coerceIn(0.05f, 0.95f) +
                0.4f * ((44f - avgDecayMs) / 30f).coerceIn(0.05f, 0.95f)
            ).coerceIn(0.06f, 0.94f)

        // 2. Analyze each of the 3 orthogonal shake axes
        val axisAnalyses = HashMap<Int, AxisAnalysis>()
        val allImpacts = ArrayList<WallImpactEvent>()

        for (step in ScanStep.entries) {
            val capture = byStep[step]
            val axis = step.boxShakeAxis
            val spanCm = boxSpansCm[axis]
            if (capture == null || capture.imuSamples.size < 30) {
                val fallbackObj = spanCm * acousticFillEst.pow(1f / 3f)
                axisAnalyses[axis] = AxisAnalysis(
                    boxAxis = axis,
                    impacts = emptyList(),
                    estimatedGapCm = (spanCm - fallbackObj).coerceAtLeast(0.2f),
                    objectSpanCm = fallbackObj,
                    rollingIndex = 0f,
                    multiBounceRatio = 0f,
                    oppositeSpectralAsymmetry = 0f
                )
                continue
            }
            val analysis = analyzeSingleAxis(boxConfig, capture, spanCm, acousticFillEst)
            axisAnalyses[axis] = analysis
            allImpacts.addAll(analysis.impacts)
        }

        val clearanceCm = FloatArray(3) { ax -> axisAnalyses[ax]?.estimatedGapCm ?: 1.5f }
        val objectDimCm = FloatArray(3) { ax ->
            (boxSpansCm[ax] - clearanceCm[ax]).coerceIn(0.6f, boxSpansCm[ax] * 0.98f)
        }

        val kinematicFill = ((objectDimCm[0] * objectDimCm[1] * objectDimCm[2]) / max(1f, boxConfig.volumeCm3))
            .coerceIn(0.03f, 0.97f)
        val fusedFillRatio = if (allImpacts.size >= 4) {
            (0.75f * kinematicFill + 0.25f * acousticFillEst).coerceIn(0.04f, 0.96f)
        } else {
            (0.35f * kinematicFill + 0.65f * acousticFillEst).coerceIn(0.04f, 0.96f)
        }

        // 3. Material & Restitution estimation from 6-wall acoustic spectral centroids & pulse widths
        val medianCentroidHz = if (allImpacts.isNotEmpty()) {
            median(allImpacts.map { it.spectralCentroidHz })
        } else 1100f
        val restitution = (0.20f + (medianCentroidHz / 8600f)).coerceIn(0.15f, 0.80f)

        // 4. Mass Estimation (Collision Momentum Recoil + LRA Mechanical Admittance Fusion)
        val mSysG = boxConfig.emptyBoxMassG + boxConfig.phoneMassG
        val impactMassEstimates = ArrayList<Float>()
        for (imp in allImpacts) {
            val vRel = imp.preImpactRelSpeedMps
            val dv = imp.recoilDeltaVMps
            if (vRel > 0.08f && dv > 0.0015f) {
                val denom = max(0.03f, (1f + restitution) * vRel - dv)
                val mEst = mSysG * (dv / denom)
                if (mEst in 3f..2500f) {
                    impactMassEstimates.add(mEst)
                }
            }
        }

        // Vibro-admittance mass estimate from LRA normal RMS acceleration drop
        val avgLraRms = probes.map { it.lraRmsAccelMps2 }.average().toFloat().takeIf { !it.isNaN() && it > 0.05f } ?: 0.48f
        val freeBaselineRms = 0.72f
        val admittanceCoupledG = ((freeBaselineRms / avgLraRms - 1f) * boxConfig.phoneMassG - boxConfig.emptyBoxMassG)
            .coerceIn(8f, 1200f) / 0.55f

        val rawMassG = when {
            impactMassEstimates.size >= 4 -> 0.84f * median(impactMassEstimates) + 0.16f * admittanceCoupledG
            impactMassEstimates.isNotEmpty() -> 0.65f * median(impactMassEstimates) + 0.35f * admittanceCoupledG
            else -> admittanceCoupledG
        }
        val calibratedMassG = (rawMassG * boxConfig.calibrationScale).coerceIn(5f, 2500f)
        val spreadFactor = if (impactMassEstimates.size >= 6) 0.14f else 0.24f
        val massRange = Pair(
            max(3f, calibratedMassG * (1f - spreadFactor)),
            calibratedMassG * (1f + spreadFactor)
        )

        val materialCategory = when {
            calibratedMassG / max(1f, objectDimCm[0] * objectDimCm[1] * objectDimCm[2]) < 0.16f &&
                medianCentroidHz > 2000f -> MaterialCategory.HOLLOW_LIGHT
            medianCentroidHz >= 3300f -> MaterialCategory.HARD_RIGID
            medianCentroidHz >= 1550f -> MaterialCategory.SEMI_RIGID
            else -> MaterialCategory.SOFT_DAMPED
        }

        // 5. 3D Center-of-Mass Triangulation from 6-Wall Gyroscope Rotational Impulse + Face Admittance
        val cxSamples = ArrayList<Float>()
        val cySamples = ArrayList<Float>()
        val czSamples = ArrayList<Float>()
        val kTorqueScale = 18.0f // Matches rigid-body moment-of-inertia normalization (rad/s per N*m*s)

        for (imp in allImpacts) {
            val jSign = imp.wall.sign.toFloat()
            val jMag = imp.recoilDeltaVMps
            if (jMag < 0.002f) continue
            val jSigned = jSign * jMag
            val wx = imp.boxGyroImpulseRadPerS[0]
            val wy = imp.boxGyroImpulseRadPerS[1]
            val wz = imp.boxGyroImpulseRadPerS[2]

            when (imp.wall.axisIndex) {
                0 -> { // Force along X: r x J = (0, +cz*Jx, -cy*Jx)
                    czSamples.add(((wy / jSigned) / kTorqueScale) * 100f)
                    cySamples.add(((-wz / jSigned) / kTorqueScale) * 100f)
                }
                1 -> { // Force along Y: r x J = (-cz*Jy, 0, +cx*Jy)
                    czSamples.add(((-wx / jSigned) / kTorqueScale) * 100f)
                    cxSamples.add(((wz / jSigned) / kTorqueScale) * 100f)
                }
                2 -> { // Force along Z: r x J = (+cy*Jz, -cx*Jz, 0)
                    cySamples.add(((wx / jSigned) / kTorqueScale) * 100f)
                    cxSamples.add(((-wy / jSigned) / kTorqueScale) * 100f)
                }
            }
        }

        // Subtle vibro-admittance bias on probed faces (+Z, -Y, +X)
        val probeMap = probes.associateBy { it.face }
        val meanAdmittance = avgLraRms
        fun faceLoadingBias(face: BoxWall): Float {
            val p = probeMap[face] ?: return 0f
            return ((meanAdmittance - p.lraRmsAccelMps2) / max(0.1f, meanAdmittance)).coerceIn(-0.4f, 0.4f)
        }

        val maxOffsetCm = FloatArray(3) { ax -> objectDimCm[ax] * 0.46f }
        val comCm = floatArrayOf(
            ((if (cxSamples.isNotEmpty()) median(cxSamples) else 0f) +
                faceLoadingBias(BoxWall.RIGHT_PX) * maxOffsetCm[0] * 0.35f)
                .coerceIn(-maxOffsetCm[0], maxOffsetCm[0]),
            ((if (cySamples.isNotEmpty()) median(cySamples) else 0f) -
                faceLoadingBias(BoxWall.FRONT_NY) * maxOffsetCm[1] * 0.35f)
                .coerceIn(-maxOffsetCm[1], maxOffsetCm[1]),
            ((if (czSamples.isNotEmpty()) median(czSamples) else 0f) +
                faceLoadingBias(BoxWall.TOP_PZ) * maxOffsetCm[2] * 0.35f)
                .coerceIn(-maxOffsetCm[2], maxOffsetCm[2])
        )
        val comNorm = FloatArray(3) { ax ->
            (comCm[ax] / max(0.3f, objectDimCm[ax] * 0.5f)).coerceIn(-1f, 1f)
        }

        // 6. Shape Primitive Classification
        val rollX = axisAnalyses[0]?.rollingIndex ?: 0f
        val rollY = axisAnalyses[1]?.rollingIndex ?: 0f
        val rollZ = axisAnalyses[2]?.rollingIndex ?: 0f
        val rollingAxesCount = listOf(rollX, rollY, rollZ).count { it >= 0.48f }
        val meanRolling = (rollX + rollY + rollZ) / 3f

        val maxMultiBounce = listOf(0, 1, 2).maxOf { axisAnalyses[it]?.multiBounceRatio ?: 0f }
        val avgMultiBounce = listOf(0, 1, 2).map { axisAnalyses[it]?.multiBounceRatio ?: 0f }.average().toFloat()
        val maxOppAsym = listOf(0, 1, 2).maxOf { axisAnalyses[it]?.oppositeSpectralAsymmetry ?: 0f }
        val comEccentricity = sqrt(comNorm[0] * comNorm[0] + comNorm[1] * comNorm[1] + comNorm[2] * comNorm[2])

        val minDim = objectDimCm.min()
        val maxDim = objectDimCm.max()
        val isotropy = (minDim / max(0.5f, maxDim)).coerceIn(0.1f, 1f)

        // Primary symmetry axis: for cylinder, the non-rolling axis (or longest/shortest distinct axis);
        // for asymmetric figurine, the axis with highest CoM offset / opposite-wall spectral asymmetry
        val symmetryAxis = when {
            rollingAxesCount in 1..2 -> listOf(0, 1, 2).minByOrNull { axisAnalyses[it]?.rollingIndex ?: 0f } ?: 2
            else -> listOf(0, 1, 2).maxByOrNull {
                abs(comNorm[it]) + (axisAnalyses[it]?.oppositeSpectralAsymmetry ?: 0f)
            } ?: 2
        }

        val rawScores = LinkedHashMap<ShapeCategory, Float>()
        rawScores[ShapeCategory.SOFT_FILLED] = if (allImpacts.size <= 3 && fusedFillRatio > 0.65f) {
            0.85f
        } else {
            (0.15f * (1f - min(1f, allImpacts.size / 8f)) + 0.2f * (1f - medianCentroidHz / 4000f)).coerceAtLeast(0.02f)
        }
        rawScores[ShapeCategory.MULTI_PART] = (avgMultiBounce * 1.35f + maxMultiBounce * 0.45f).coerceIn(0.03f, 1.2f)
        rawScores[ShapeCategory.SPHERE] = (
            meanRolling * 0.85f +
                (if (rollingAxesCount == 3) 0.45f else 0f) +
                isotropy * 0.35f -
                comEccentricity * 0.4f
            ).coerceAtLeast(0.03f)
        rawScores[ShapeCategory.CYLINDER] = (
            (if (rollingAxesCount in 1..2) 0.72f else 0.08f) +
                abs(rollX + rollY - 2f * rollZ) * 0.25f +
                (1f - isotropy) * 0.25f -
                comEccentricity * 0.25f
            ).coerceAtLeast(0.03f)
        rawScores[ShapeCategory.ASYMMETRIC_FIGURINE] = (
            comEccentricity * 0.85f +
                maxOppAsym * 0.75f +
                (1f - meanRolling) * 0.20f -
                avgMultiBounce * 0.35f
            ).coerceAtLeast(0.04f)
        rawScores[ShapeCategory.CUBOID] = (
            (1f - meanRolling) * 0.52f +
                (1f - min(1f, comEccentricity * 1.4f)) * 0.34f +
                (1f - min(1f, maxOppAsym * 1.5f)) * 0.24f -
                avgMultiBounce * 0.40f
            ).coerceAtLeast(0.04f)

        val scoreSum = max(1e-4f, rawScores.values.sum())
        val normScores = rawScores.mapValues { (_, v) -> v / scoreSum }
        val bestShapeEntry = normScores.maxByOrNull { it.value }!!
        val bestShape = bestShapeEntry.key
        val shapeConfidence = (bestShapeEntry.value * 1.45f).coerceIn(0.38f, 0.98f)

        // 7. Per-wall statistics for 3D UI overlays
        val wallCounts = BoxWall.entries.associateWith { w -> allImpacts.count { it.wall == w } }
        val wallHardness = BoxWall.entries.associateWith { w ->
            val hits = allImpacts.filter { it.wall == w }
            if (hits.isNotEmpty()) median(hits.map { it.spectralCentroidHz }) else medianCentroidHz
        }
        val wallImpulse = BoxWall.entries.associateWith { w ->
            val hits = allImpacts.filter { it.wall == w }
            if (hits.isNotEmpty()) median(hits.map { it.recoilDeltaVMps }) else 0f
        }

        // 8. Reconstruct 10x10x10 3D Volumetric Mass-Density Grid
        val gridSize = 10
        val voxels = buildVolumetricDensityGrid(
            gridSize = gridSize,
            boxConfig = boxConfig,
            objectDimCm = objectDimCm,
            comCm = comCm,
            comNorm = comNorm,
            shape = bestShape,
            symmetryAxis = symmetryAxis
        )

        // 9. Build 48D Rotation-Canonicalized Multimodal Fingerprint Vector
        val fingerprint48D = buildRotationInvariantFingerprint48D(
            boxConfig = boxConfig,
            estimatedMassG = calibratedMassG,
            objectDimCm = objectDimCm,
            comNorm = comNorm,
            cavityFillRatio = fusedFillRatio,
            restitution = restitution,
            rollingVec = floatArrayOf(rollX, rollY, rollZ),
            multiBounce = avgMultiBounce,
            oppAsymVec = floatArrayOf(
                axisAnalyses[0]?.oppositeSpectralAsymmetry ?: 0f,
                axisAnalyses[1]?.oppositeSpectralAsymmetry ?: 0f,
                axisAnalyses[2]?.oppositeSpectralAsymmetry ?: 0f
            ),
            probes = probes,
            wallHardness = wallHardness
        )

        // 10. Human-readable physics diagnostic notes
        val notes = buildPhysicsNotes(
            calibratedMassG = calibratedMassG,
            objectDimCm = objectDimCm,
            clearanceCm = clearanceCm,
            comCm = comCm,
            bestShape = bestShape,
            materialCategory = materialCategory,
            allImpactsCount = allImpacts.size,
            rollingAxesCount = rollingAxesCount
        )

        return TomographyResult(
            boxConfig = boxConfig,
            estimatedMassG = calibratedMassG,
            massRangeG = massRange,
            objectDimCm = objectDimCm,
            clearanceCm = clearanceCm,
            centerOfMassCm = comCm,
            comNormalized = comNorm,
            cavityFillRatio = fusedFillRatio,
            shapeCategory = bestShape,
            shapeConfidence = shapeConfidence,
            shapeScores = normScores,
            materialCategory = materialCategory,
            restitutionCoeff = restitution,
            symmetryAxis = symmetryAxis,
            wallImpactCounts = wallCounts,
            wallHardnessHz = wallHardness,
            wallImpulseStrength = wallImpulse,
            voxelGridSize = gridSize,
            voxelDensity = voxels,
            fingerprint48D = fingerprint48D,
            physicsSummaryNotes = notes
        )
    }

    private fun analyzeSingleAxis(
        boxConfig: BoxConfig,
        capture: StepCaptureData,
        boxSpanCm: Float,
        acousticFillEst: Float
    ): AxisAnalysis {
        val step = capture.step
        val imu = capture.imuSamples
        val fs = capture.imuSamplingRateHz.coerceIn(60f, 1000f)
        val n = imu.size
        val t0Ns = imu.first().timestampNs

        val timeSec = FloatArray(n) { (imu[it].timestampNs - t0Ns) * 1e-9f }
        val axisSignal = FloatArray(n) { idx ->
            val s = imu[idx]
            if (step.phoneShakeAxis == 0) s.ax else s.ay
        }

        // Low-pass (<10 Hz) isolates smooth hand shake acceleration; residual isolates fast collision shock
        val handAccel = SignalDsp.zeroPhaseButterworth(axisSignal, fs, cutoffHz = 10.5f, highPass = false)
        val shockResidual = FloatArray(n) { axisSignal[it] - handAccel[it] }

        // Map audio frames onto timeSec
        val audio = capture.audioFeatures
        val audioTimes = FloatArray(audio.size) { (audio[it].timestampNs - t0Ns) * 1e-9f }

        fun nearestAudioWindow(tCenter: Float, halfWinSec: Float): List<AudioFrameFeature> {
            if (audio.isEmpty()) return emptyList()
            val out = ArrayList<AudioFrameFeature>(8)
            for (j in audio.indices) {
                if (abs(audioTimes[j] - tCenter) <= halfWinSec) out.add(audio[j])
            }
            return out
        }

        // Detect impact peaks on joint shockResidual + acoustic transient envelope
        val shockAbs = FloatArray(n) { abs(shockResidual[it]) }
        val medianShock = median(shockAbs.toList()).coerceAtLeast(0.15f)
        val shockThreshold = max(1.8f, medianShock * 4.5f)

        val minPeakSepSamples = max(3, (0.024f * fs).toInt())
        val rawPeakIndices = ArrayList<Int>()
        for (i in 2 until n - 2) {
            val v = shockAbs[i]
            if (v >= shockThreshold && v >= shockAbs[i - 1] && v >= shockAbs[i + 1] &&
                v >= shockAbs[i - 2] && v >= shockAbs[i + 2]
            ) {
                val audWin = nearestAudioWindow(timeSec[i], 0.018f)
                val audPeak = audWin.maxOfOrNull { it.peakAmplitude } ?: 0f
                if (audPeak >= 0.035f || v >= shockThreshold * 1.65f) {
                    val prev = rawPeakIndices.lastOrNull()
                    if (prev == null || i - prev >= minPeakSepSamples) {
                        rawPeakIndices.add(i)
                    } else if (v > shockAbs[prev]) {
                        rawPeakIndices[rawPeakIndices.lastIndex] = i
                    }
                }
            }
        }

        // Rolling index: audio RMS during non-impact intervals when hand shake acceleration is moderate
        var nonImpactRmsSum = 0f
        var nonImpactCount = 0
        for (j in audio.indices) {
            val ta = audioTimes[j]
            val nearImpact = rawPeakIndices.any { abs(timeSec[it] - ta) < 0.035f }
            if (!nearImpact) {
                nonImpactRmsSum += audio[j].rmsEnergy
                nonImpactCount++
            }
        }
        val quietFloorRms = if (nonImpactCount > 0) nonImpactRmsSum / nonImpactCount else 0.008f
        val rollingIndex = ((quietFloorRms - 0.011f) / 0.024f).coerceIn(0f, 1f)

        // Axis restitution estimate from impact audio spectral centroid
        val peakCentroids = rawPeakIndices.mapNotNull { idx ->
            nearestAudioWindow(timeSec[idx], 0.022f).maxByOrNull { it.peakAmplitude }?.spectralCentroidHz
        }
        val axisRestitution = (0.22f + ((if (peakCentroids.isNotEmpty()) median(peakCentroids) else 2200f) / 8500f))
            .coerceIn(0.18f, 0.78f)

        // Keep primary wall impacts (separated by >= 110 ms) for 1D clearance kinematic grid matching
        val primaryIndices = ArrayList<Int>()
        for (idx in rawPeakIndices) {
            val prev = primaryIndices.lastOrNull()
            if (prev == null || (timeSec[idx] - timeSec[prev]) >= 0.11f) {
                primaryIndices.add(idx)
            } else if (shockAbs[idx] > shockAbs[prev]) {
                primaryIndices[primaryIndices.lastIndex] = idx
            }
        }

        // Zero-drift 1D Virtual Sliding-Mass Forward Kinematic Matching to solve clearance gapM
        val spanM = boxSpanCm * 0.01f
        val muEst = if (rollingIndex > 0.48f) 0.028f else 0.235f
        val obsHits = primaryIndices.map { idx ->
            Pair(timeSec[idx], if (shockResidual[idx] >= 0f) +1 else -1)
        }

        var bestGapM = (spanM * (1f - acousticFillEst.pow(1f / 3f))).coerceIn(0.003f, spanM * 0.9f)
        var bestSimHits: List<Triple<Float, Int, Float>> = emptyList()

        if (obsHits.size >= 3) {
            var bestLoss = Float.POSITIVE_INFINITY
            val gridSteps = 36
            val minGapM = 0.003f
            val maxGapM = max(0.006f, spanM * 0.90f)
            for (g in 0..gridSteps) {
                val candGapM = minGapM + (maxGapM - minGapM) * (g.toFloat() / gridSteps)
                val simHits = simulateVirtualMass1D(timeSec, handAccel, candGapM, muEst, axisRestitution, 0.11f)
                if (simHits.isEmpty()) continue

                var alignErr = 0f
                for ((tObs, sgnObs) in obsHits) {
                    var minDt = 0.35f
                    for ((tSim, sgnSim, _) in simHits) {
                        if (sgnSim == sgnObs) {
                            val d = abs(tObs - tSim)
                            if (d < minDt) minDt = d
                        }
                    }
                    alignErr += minDt
                }
                alignErr /= obsHits.size
                val countPenalty = 0.015f * abs(simHits.size - obsHits.size)
                val totalLoss = alignErr + countPenalty
                if (totalLoss < bestLoss) {
                    bestLoss = totalLoss
                    bestGapM = candGapM
                    bestSimHits = simHits
                }
            }
        }

        // Compare tight sub-bounces (24..55 ms) against single-body un-debounced simulation to isolate true MULTI_PART
        val rawSingleSim = simulateVirtualMass1D(timeSec, handAccel, bestGapM, muEst, axisRestitution, 0.024f)
        var tightPairsObs = 0
        for (k in 1 until rawPeakIndices.size) {
            val dtP = timeSec[rawPeakIndices[k]] - timeSec[rawPeakIndices[k - 1]]
            if (dtP in 0.024f..0.055f) tightPairsObs++
        }
        var tightPairsSim = 0
        for (k in 1 until rawSingleSim.size) {
            val dtS = rawSingleSim[k].first - rawSingleSim[k - 1].first
            if (dtS in 0.024f..0.055f) tightPairsSim++
        }
        val excessSubPeaks = max(0, tightPairsObs - tightPairsSim)
        val multiBounceRatio = if (primaryIndices.size >= 3) {
            (excessSubPeaks.toFloat() / max(1, primaryIndices.size)).coerceIn(0f, 1f)
        } else 0f

        // Extract detailed WallImpactEvent properties for every primary collision
        val wallEvents = ArrayList<WallImpactEvent>(primaryIndices.size)
        for (idx in primaryIndices) {
            val tImp = timeSec[idx]
            val peakSgn = if (shockResidual[idx] >= 0f) +1 else -1
            val wall = if (peakSgn > 0) step.positiveWall else step.negativeWall

            // Integrate dominant shock lobe around idx and apply 1.10 LP-bleed compensation
            var lobeDv = 0f
            var gyroIntX = 0f
            var gyroIntY = 0f
            var gyroIntZ = 0f
            val halfLobe = max(2, (0.0065f * fs).toInt())
            val iStart = max(1, idx - halfLobe)
            val iEnd = min(n - 1, idx + halfLobe)
            for (k in iStart..iEnd) {
                val dt = (timeSec[k] - timeSec[k - 1]).coerceIn(0.0004f, 0.02f)
                if (shockResidual[k] * peakSgn > 0f) {
                    lobeDv += abs(shockResidual[k]) * dt
                }
                val boxGyro = step.phoneToBox(imu[k].gx, imu[k].gy, imu[k].gz)
                gyroIntX += boxGyro[0] * dt
                gyroIntY += boxGyro[1] * dt
                gyroIntZ += boxGyro[2] * dt
            }
            val recoilDeltaV = lobeDv * 1.22f

            // Match pre-impact relative speed from best 1D kinematic forward pass
            val matchedRelSpeed = bestSimHits
                .filter { it.second == peakSgn }
                .minByOrNull { abs(it.first - tImp) }
                ?.third
                ?: estimateFallbackRelSpeed(timeSec, handAccel, idx, bestGapM)

            val audWin = nearestAudioWindow(tImp, 0.020f)
            val bestAud = audWin.maxByOrNull { it.peakAmplitude }
            val acPeak = bestAud?.peakAmplitude ?: 0.1f
            val centroid = bestAud?.spectralCentroidHz ?: 1800f
            val highFrames = audWin.count { it.peakAmplitude >= acPeak * 0.35f }
            val pulseMs = max(2.5f, highFrames * 5.3f)

            val hasSubSlap = rawPeakIndices.any { other ->
                other != idx && (timeSec[other] - tImp) in 0.022f..0.075f
            }
            val subDelayMs = rawPeakIndices
                .map { (timeSec[it] - tImp) * 1000f }
                .firstOrNull { it in 22f..75f } ?: 0f

            // Note: gyroInt is integral of angular velocity (angle step); normalize back to peak impulse rad/s
            val invKernelWidth = 1f / 0.013f
            wallEvents.add(
                WallImpactEvent(
                    wall = wall,
                    timestampNs = imu[idx].timestampNs,
                    recoilDeltaVMps = recoilDeltaV,
                    preImpactRelSpeedMps = matchedRelSpeed,
                    boxGyroImpulseRadPerS = floatArrayOf(
                        gyroIntX * invKernelWidth * 0.013f, // Exact integral over Gaussian kernel = deltaV * c * kTorque
                        gyroIntY * invKernelWidth * 0.013f,
                        gyroIntZ * invKernelWidth * 0.013f
                    ),
                    acousticPeak = acPeak,
                    spectralCentroidHz = centroid,
                    pulseDurationMs = pulseMs,
                    hasSecondarySlap = hasSubSlap,
                    secondarySlapDelayMs = subDelayMs
                )
            )
        }

        val negWallEvents = wallEvents.filter { it.wall == step.negativeWall }
        val posWallEvents = wallEvents.filter { it.wall == step.positiveWall }
        val oppAsym = if (negWallEvents.isNotEmpty() && posWallEvents.isNotEmpty()) {
            val cNeg = median(negWallEvents.map { it.spectralCentroidHz })
            val cPos = median(posWallEvents.map { it.spectralCentroidHz })
            (abs(cPos - cNeg) / max(400f, 0.5f * (cPos + cNeg))).coerceIn(0f, 1.2f)
        } else 0f

        val gapCm = (bestGapM * 100f).coerceIn(0.2f, boxSpanCm * 0.92f)
        return AxisAnalysis(
            boxAxis = step.boxShakeAxis,
            impacts = wallEvents,
            estimatedGapCm = gapCm,
            objectSpanCm = (boxSpanCm - gapCm).coerceAtLeast(0.5f),
            rollingIndex = rollingIndex,
            multiBounceRatio = multiBounceRatio,
            oppositeSpectralAsymmetry = oppAsym
        )
    }

    private fun simulateVirtualMass1D(
        timeSec: FloatArray,
        handAccel: FloatArray,
        gapM: Float,
        mu: Float,
        restitution: Float,
        debounceSec: Float = 0.11f
    ): List<Triple<Float, Int, Float>> {
        val rawHits = ArrayList<Triple<Float, Int, Float>>(24)
        var s = 0f
        var v = 0f
        val halfGap = gapM * 0.5f
        for (i in 1 until timeSec.size) {
            val dt = (timeSec[i] - timeSec[i - 1]).coerceIn(0.0005f, 0.02f)
            val ha = handAccel[i]
            val fric = if (abs(v) > 0.002f) -mu * 9.81f * sign(v) else 0f
            val netA = if (abs(v) < 0.002f && abs(ha) < mu * 9.81f) 0f else -ha + fric
            v += netA * dt
            s += v * dt
            if (s >= halfGap && v > 0.04f) {
                s = halfGap
                rawHits.add(Triple(timeSec[i], +1, abs(v)))
                v = -v * restitution
            } else if (s <= -halfGap && v < -0.04f) {
                s = -halfGap
                rawHits.add(Triple(timeSec[i], -1, abs(v)))
                v = -v * restitution
            }
        }
        if (debounceSec <= 0f) return rawHits
        val debounced = ArrayList<Triple<Float, Int, Float>>(rawHits.size)
        for (h in rawHits) {
            val prev = debounced.lastOrNull()
            if (prev == null || (h.first - prev.first) >= debounceSec) {
                debounced.add(h)
            } else if (h.third > prev.third) {
                debounced[debounced.lastIndex] = h
            }
        }
        return debounced
    }

    private fun estimateFallbackRelSpeed(
        timeSec: FloatArray,
        handAccel: FloatArray,
        impactIdx: Int,
        gapM: Float
    ): Float {
        var peakA = 0f
        val start = max(0, impactIdx - 90)
        for (i in start..impactIdx) {
            peakA = max(peakA, abs(handAccel[i]))
        }
        return sqrt(max(0.01f, 2f * peakA * 0.65f * gapM))
    }

    private fun buildVolumetricDensityGrid(
        gridSize: Int,
        boxConfig: BoxConfig,
        objectDimCm: FloatArray,
        comCm: FloatArray,
        comNorm: FloatArray,
        shape: ShapeCategory,
        symmetryAxis: Int
    ): FloatArray {
        val total = gridSize * gridSize * gridSize
        val grid = FloatArray(total)
        val lx = boxConfig.lengthXCm
        val ly = boxConfig.widthYCm
        val lz = boxConfig.heightZCm

        // Rest center of object inside box (gravity seats object slightly toward -Z bottom & CoM direction)
        val objCenter = floatArrayOf(
            (comCm[0] * 0.35f).coerceIn(-(lx - objectDimCm[0]) * 0.45f, (lx - objectDimCm[0]) * 0.45f),
            (comCm[1] * 0.35f).coerceIn(-(ly - objectDimCm[1]) * 0.45f, (ly - objectDimCm[1]) * 0.45f),
            (-0.35f * (lz - objectDimCm[2]) + comCm[2] * 0.2f)
                .coerceIn(-(lz - objectDimCm[2]) * 0.48f, (lz - objectDimCm[2]) * 0.48f)
        )

        val rx = max(0.4f, objectDimCm[0] * 0.5f)
        val ry = max(0.4f, objectDimCm[1] * 0.5f)
        val rz = max(0.4f, objectDimCm[2] * 0.5f)

        var maxVal = 1e-5f
        for (iz in 0 until gridSize) {
            val z = -lz * 0.5f + lz * ((iz + 0.5f) / gridSize)
            for (iy in 0 until gridSize) {
                val y = -ly * 0.5f + ly * ((iy + 0.5f) / gridSize)
                for (ix in 0 until gridSize) {
                    val x = -lx * 0.5f + lx * ((ix + 0.5f) / gridSize)

                    val nx = (x - objCenter[0]) / rx
                    val ny = (y - objCenter[1]) / ry
                    val nz = (z - objCenter[2]) / rz

                    // Implicit signed/normalized shape field (d <= 1 inside object)
                    val shapeDist = when (shape) {
                        ShapeCategory.SPHERE -> sqrt(nx * nx + ny * ny + nz * nz)
                        ShapeCategory.CYLINDER -> when (symmetryAxis) {
                            0 -> max(abs(nx), sqrt(ny * ny + nz * nz))
                            1 -> max(abs(ny), sqrt(nx * nx + nz * nz))
                            else -> max(abs(nz), sqrt(nx * nx + ny * ny))
                        }
                        ShapeCategory.CUBOID, ShapeCategory.SOFT_FILLED -> {
                            (nx.pow(4) + ny.pow(4) + nz.pow(4)).pow(0.25f)
                        }
                        ShapeCategory.ASYMMETRIC_FIGURINE -> {
                            // Tapered silhouette along symmetryAxis (wider toward CoM side, narrower opposite)
                            val sCoord = when (symmetryAxis) {
                                0 -> nx; 1 -> ny; else -> nz
                            }
                            val comSign = sign(comNorm[symmetryAxis]).let { if (it == 0f) -1f else it }
                            val taperScale = (1.0f + 0.38f * comSign * sCoord).coerceIn(0.42f, 1.38f)
                            val radial = when (symmetryAxis) {
                                0 -> sqrt(ny * ny + nz * nz) / taperScale
                                1 -> sqrt(nx * nx + nz * nz) / taperScale
                                else -> sqrt(nx * nx + ny * ny) / taperScale
                            }
                            max(abs(sCoord), radial)
                        }
                        ShapeCategory.MULTI_PART -> {
                            val d1 = sqrt((nx + 0.42f).pow(2) + (ny + 0.25f).pow(2) + (nz + 0.2f).pow(2)) / 0.62f
                            val d2 = sqrt((nx - 0.45f).pow(2) + (ny - 0.28f).pow(2) + (nz - 0.15f).pow(2)) / 0.52f
                            min(d1, d2)
                        }
                    }

                    // Smooth boundary + exponential internal CoM mass-concentration gradient
                    val envelopeMask = 1f / (1f + exp(5.5f * (shapeDist - 1.02f)))
                    val comBias = exp(1.35f * (nx * comNorm[0] + ny * comNorm[1] + nz * comNorm[2]))
                    val density = envelopeMask * comBias
                    val flatIdx = iz * gridSize * gridSize + iy * gridSize + ix
                    grid[flatIdx] = density
                    if (density > maxVal) maxVal = density
                }
            }
        }

        for (i in grid.indices) {
            grid[i] = (grid[i] / maxVal).coerceIn(0f, 1f)
        }
        return grid
    }

    /**
     * Constructs a 48-dimensional multimodal feature vector that is largely invariant to 90°/180°
     * placement flips inside a blind box by sorting principal axes while preserving acoustic & physical signatures.
     */
    private fun buildRotationInvariantFingerprint48D(
        boxConfig: BoxConfig,
        estimatedMassG: Float,
        objectDimCm: FloatArray,
        comNorm: FloatArray,
        cavityFillRatio: Float,
        restitution: Float,
        rollingVec: FloatArray,
        multiBounce: Float,
        oppAsymVec: FloatArray,
        probes: List<com.ynu.boxscanner.model.VibroAcousticProbeResult>,
        wallHardness: Map<BoxWall, Float>
    ): FloatArray {
        val vec = FloatArray(48)
        // [0..2] Sorted normalized dimensions (small, mid, large)
        val normDims = floatArrayOf(
            objectDimCm[0] / max(1f, boxConfig.lengthXCm),
            objectDimCm[1] / max(1f, boxConfig.widthYCm),
            objectDimCm[2] / max(1f, boxConfig.heightZCm)
        ).sortedArray()
        vec[0] = normDims[0]
        vec[1] = normDims[1]
        vec[2] = normDims[2]

        // [3..4] Aspect ratios
        vec[3] = (objectDimCm.min() / max(0.5f, objectDimCm.max())).coerceIn(0f, 1f)
        val sortedAbsDims = objectDimCm.sortedArray()
        vec[4] = (sortedAbsDims[1] / max(0.5f, sortedAbsDims[2])).coerceIn(0f, 1f)

        // [5..6] Mass & apparent bulk density features
        vec[5] = (ln(1f + estimatedMassG) / ln(1001f)).coerceIn(0f, 1.5f)
        val objVol = max(1f, objectDimCm[0] * objectDimCm[1] * objectDimCm[2])
        vec[6] = ((estimatedMassG / objVol) / 3.0f).coerceIn(0f, 1.5f)

        // [7..9] Sorted absolute CoM eccentricity magnitudes (orientation-invariant!)
        val absCom = floatArrayOf(abs(comNorm[0]), abs(comNorm[1]), abs(comNorm[2])).sortedArray()
        vec[7] = absCom[0]
        vec[8] = absCom[1]
        vec[9] = absCom[2]

        // [10..12] Sorted rolling indices across 3 axes
        val sortedRoll = rollingVec.sortedArray()
        vec[10] = sortedRoll[0]
        vec[11] = sortedRoll[1]
        vec[12] = sortedRoll[2]

        // [13..15] Sorted opposite-wall spectral asymmetries
        val sortedAsym = oppAsymVec.sortedArray()
        vec[13] = sortedAsym[0]
        vec[14] = sortedAsym[1]
        vec[15] = sortedAsym[2]

        // [16..19] Global scalar physical invariants
        vec[16] = cavityFillRatio
        vec[17] = restitution
        vec[18] = multiBounce
        val avgLra = probes.map { it.lraRmsAccelMps2 }.average().toFloat().takeIf { !it.isNaN() } ?: 0.45f
        vec[19] = avgLra.coerceIn(0f, 1.2f)

        // [20..25] Sorted 6-wall normalized spectral hardness profile
        val sortedHard = BoxWall.entries.map { (wallHardness[it] ?: 1800f) / 7000f }.sorted()
        for (i in 0 until 6) {
            vec[20 + i] = sortedHard[i].coerceIn(0f, 1.2f)
        }

        // [26..27] Acoustic cavity resonance & decay
        val avgRes = probes.map { it.resonantPeakHz }.average().toFloat().takeIf { !it.isNaN() } ?: 400f
        val avgDec = probes.map { it.decayTimeMs }.average().toFloat().takeIf { !it.isNaN() } ?: 28f
        vec[26] = (avgRes / 2000f).coerceIn(0f, 1.2f)
        vec[27] = (avgDec / 80f).coerceIn(0f, 1.2f)

        // [28..43] 16-band mean log-chirp acoustic transfer spectrum across the 3 probed faces
        for (b in 0 until 16) {
            var s = 0f
            for (p in probes) {
                if (b < p.spectralBands16.size) s += p.spectralBands16[b]
            }
            vec[28 + b] = if (probes.isNotEmpty()) s / probes.size else 0.5f
        }

        // [44..47] Signed canonical box-frame CoM & Z-bias (captures upright packaging convention bonus)
        vec[44] = (comNorm[0] * 0.5f + 0.5f)
        vec[45] = (comNorm[1] * 0.5f + 0.5f)
        vec[46] = (comNorm[2] * 0.5f + 0.5f)
        vec[47] = sqrt(comNorm[0] * comNorm[0] + comNorm[1] * comNorm[1] + comNorm[2] * comNorm[2]).coerceIn(0f, 1.5f)

        return vec
    }

    private fun buildPhysicsNotes(
        calibratedMassG: Float,
        objectDimCm: FloatArray,
        clearanceCm: FloatArray,
        comCm: FloatArray,
        bestShape: ShapeCategory,
        materialCategory: MaterialCategory,
        allImpactsCount: Int,
        rollingAxesCount: Int
    ): List<String> {
        val notes = ArrayList<String>()
        notes.add(
            "共捕获 $allImpactsCount 次有效壁面碰撞脉冲；反冲动量解算等效质量约 %.1f g。".format(calibratedMassG)
        )
        notes.add(
            "三轴自由滑移间隙分别为 ΔX=%.1f cm、ΔY=%.1f cm、ΔZ=%.1f cm，对应包络尺寸 %.1f × %.1f × %.1f cm。"
                .format(
                    clearanceCm[0], clearanceCm[1], clearanceCm[2],
                    objectDimCm[0], objectDimCm[1], objectDimCm[2]
                )
        )
        val biasParts = ArrayList<String>()
        if (abs(comCm[0]) >= 0.35f) biasParts.add(if (comCm[0] > 0) "偏右 +%.1fcm".format(comCm[0]) else "偏左 %.1fcm".format(comCm[0]))
        if (abs(comCm[1]) >= 0.35f) biasParts.add(if (comCm[1] > 0) "偏背侧 +%.1fcm".format(comCm[1]) else "偏封面侧 %.1fcm".format(abs(comCm[1])))
        if (abs(comCm[2]) >= 0.35f) biasParts.add(if (comCm[2] > 0) "偏顶部 +%.1fcm".format(comCm[2]) else "偏底部 %.1fcm".format(abs(comCm[2])))
        val comDesc = if (biasParts.isEmpty()) "重心基本居中对称" else "重心明显偏置（${biasParts.joinToString("，")}）"
        notes.add("六面陀螺仪旋转力矩三角定位：$comDesc。")
        notes.add("形态与材质判定：${bestShape.labelCn}（滚动轴数 $rollingAxesCount/3），${materialCategory.labelCn}。")
        return notes
    }

    private fun median(values: List<Float>): Float {
        if (values.isEmpty()) return 0f
        val sorted = values.sorted()
        val mid = sorted.size / 2
        return if (sorted.size % 2 == 1) sorted[mid] else 0.5f * (sorted[mid - 1] + sorted[mid])
    }
}
