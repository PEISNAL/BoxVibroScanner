package com.ynu.boxscanner.fingerprint

import com.ynu.boxscanner.model.FingerprintEntry
import com.ynu.boxscanner.model.FingerprintMatch
import com.ynu.boxscanner.model.TomographyResult
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.util.UUID
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.max
import kotlin.math.sqrt

/**
 * Manages the Multimodal Sample Fingerprint Library (for blind-box / known-catalog identification)
 * and persists user box/calibration preferences.
 */
class FingerprintRepository(private val storageFile: File) {

    private val entries = ArrayList<FingerprintEntry>()

    init {
        loadFromDisk()
    }

    fun getAllEntries(): List<FingerprintEntry> = entries.sortedByDescending { it.createdAtEpochMs }

    /**
     * Records a new item or merges into an existing item with matching [name] and [seriesTag]
     * to refine the 48D prototype centroid over multiple shakes.
     */
    fun recordOrMergeSample(
        name: String,
        seriesTag: String,
        knownMassG: Float?,
        result: TomographyResult
    ): FingerprintEntry {
        val cleanName = name.trim().ifEmpty { "未命名样本" }
        val cleanSeries = seriesTag.trim().ifEmpty { "默认系列" }
        val vec = result.fingerprint48D

        val existingIdx = entries.indexOfFirst {
            it.name.equals(cleanName, ignoreCase = true) &&
                it.seriesTag.equals(cleanSeries, ignoreCase = true)
        }

        val saved: FingerprintEntry
        if (existingIdx >= 0) {
            val old = entries[existingIdx]
            val n = old.sampleCount
            val mergedVec = FloatArray(48) { i ->
                val oldV = if (i < old.centroid48D.size) old.centroid48D[i] else 0f
                val newV = if (i < vec.size) vec[i] else 0f
                (oldV * n + newV) / (n + 1)
            }
            val mergedMass = when {
                knownMassG != null && old.knownMassG != null -> (old.knownMassG * n + knownMassG) / (n + 1)
                knownMassG != null -> knownMassG
                else -> old.knownMassG
            }
            saved = old.copy(
                knownMassG = mergedMass,
                shapeLabel = result.shapeCategory.labelCn,
                sampleCount = n + 1,
                centroid48D = mergedVec,
                createdAtEpochMs = System.currentTimeMillis()
            )
            entries[existingIdx] = saved
        } else {
            saved = FingerprintEntry(
                id = UUID.randomUUID().toString(),
                name = cleanName,
                seriesTag = cleanSeries,
                knownMassG = knownMassG,
                shapeLabel = result.shapeCategory.labelCn,
                sampleCount = 1,
                centroid48D = vec.copyOf(48),
                createdAtEpochMs = System.currentTimeMillis()
            )
            entries.add(saved)
        }

        saveToDisk()
        return saved
    }

    fun deleteEntry(id: String) {
        entries.removeAll { it.id == id }
        saveToDisk()
    }

    fun clearAll() {
        entries.clear()
        saveToDisk()
    }

    /**
     * Matches a scan's 48D multimodal fingerprint against saved library items
     * (optionally filtered by [seriesFilter]).
     */
    fun matchTopK(
        result: TomographyResult,
        topK: Int = 3,
        seriesFilter: String? = null
    ): List<FingerprintMatch> {
        val candidates = if (seriesFilter.isNullOrBlank()) {
            entries
        } else {
            entries.filter { it.seriesTag.equals(seriesFilter.trim(), ignoreCase = true) }
        }
        if (candidates.isEmpty()) return emptyList()

        val q = result.fingerprint48D
        val weights = featureWeights48D()

        return candidates.map { entry ->
            val p = entry.centroid48D
            var sqDist = 0.0
            var weightSum = 0.0
            var dot = 0.0
            var normQ = 0.0
            var normP = 0.0

            for (i in 0 until 48) {
                val w = weights[i].toDouble()
                val qi = if (i < q.size) q[i].toDouble() else 0.0
                val pi = if (i < p.size) p[i].toDouble() else 0.0
                val diff = qi - pi
                sqDist += w * diff * diff
                weightSum += w
                dot += w * qi * pi
                normQ += w * qi * qi
                normP += w * pi * pi
            }

            val rmsDist = sqrt(sqDist / max(1e-6, weightSum)).toFloat()
            val cosine = (dot / max(1e-8, sqrt(normQ) * sqrt(normP))).toFloat().coerceIn(-1f, 1f)

            // Gaussian radial kernel on weighted RMS feature distance + weighted cosine
            val sigma = 0.165f
            val gaussScore = exp(-(rmsDist * rmsDist) / (2f * sigma * sigma))
            val cosScore = ((cosine + 1f) * 0.5f).coerceIn(0f, 1f)

            val massDiff = entry.knownMassG?.let { abs(result.estimatedMassG - it) }
            val massPenalty = if (entry.knownMassG != null && entry.knownMassG > 5f) {
                val relErr = abs(result.estimatedMassG - entry.knownMassG) / entry.knownMassG
                exp(-1.4f * relErr * relErr)
            } else 1.0f

            val combined = ((0.68f * gaussScore + 0.32f * cosScore) * (0.78f + 0.22f * massPenalty) * 100f)
                .coerceIn(0f, 99.9f)

            FingerprintMatch(
                entry = entry,
                similarityPercent = combined,
                massDiffG = massDiff,
                featureDistance = rmsDist
            )
        }
            .sortedByDescending { it.similarityPercent }
            .take(topK)
    }

    fun exportJsonString(): String {
        val arr = JSONArray()
        for (e in entries) {
            val obj = JSONObject()
            obj.put("id", e.id)
            obj.put("name", e.name)
            obj.put("seriesTag", e.seriesTag)
            if (e.knownMassG != null) obj.put("knownMassG", e.knownMassG.toDouble())
            obj.put("shapeLabel", e.shapeLabel)
            obj.put("sampleCount", e.sampleCount)
            obj.put("createdAtEpochMs", e.createdAtEpochMs)
            val vecArr = JSONArray()
            for (v in e.centroid48D) vecArr.put(v.toDouble())
            obj.put("centroid48D", vecArr)
            arr.put(obj)
        }
        return arr.toString(2)
    }

    fun importJsonString(json: String): Int {
        val arr = JSONArray(json)
        var imported = 0
        for (i in 0 until arr.length()) {
            val obj = arr.getJSONObject(i)
            val vecArr = obj.getJSONArray("centroid48D")
            val vec = FloatArray(48) { k ->
                if (k < vecArr.length()) vecArr.getDouble(k).toFloat() else 0f
            }
            val knownMass = if (obj.has("knownMassG") && !obj.isNull("knownMassG")) {
                obj.getDouble("knownMassG").toFloat()
            } else null
            val entry = FingerprintEntry(
                id = obj.optString("id", UUID.randomUUID().toString()),
                name = obj.optString("name", "导入样本"),
                seriesTag = obj.optString("seriesTag", "默认系列"),
                knownMassG = knownMass,
                shapeLabel = obj.optString("shapeLabel", ""),
                sampleCount = obj.optInt("sampleCount", 1),
                centroid48D = vec,
                createdAtEpochMs = obj.optLong("createdAtEpochMs", System.currentTimeMillis())
            )
            entries.removeAll { it.id == entry.id }
            entries.add(entry)
            imported++
        }
        saveToDisk()
        return imported
    }

    private fun loadFromDisk() {
        entries.clear()
        if (!storageFile.exists()) return
        try {
            val text = storageFile.readText(Charsets.UTF_8)
            if (text.isNotBlank()) importJsonInPlace(text)
        } catch (_: Throwable) {
        }
    }

    private fun importJsonInPlace(json: String) {
        val arr = JSONArray(json)
        for (i in 0 until arr.length()) {
            val obj = arr.getJSONObject(i)
            val vecArr = obj.getJSONArray("centroid48D")
            val vec = FloatArray(48) { k ->
                if (k < vecArr.length()) vecArr.getDouble(k).toFloat() else 0f
            }
            val knownMass = if (obj.has("knownMassG") && !obj.isNull("knownMassG")) {
                obj.getDouble("knownMassG").toFloat()
            } else null
            entries.add(
                FingerprintEntry(
                    id = obj.optString("id", UUID.randomUUID().toString()),
                    name = obj.optString("name", "样本"),
                    seriesTag = obj.optString("seriesTag", "默认系列"),
                    knownMassG = knownMass,
                    shapeLabel = obj.optString("shapeLabel", ""),
                    sampleCount = obj.optInt("sampleCount", 1),
                    centroid48D = vec,
                    createdAtEpochMs = obj.optLong("createdAtEpochMs", 0L)
                )
            )
        }
    }

    private fun saveToDisk() {
        try {
            storageFile.parentFile?.mkdirs()
            storageFile.writeText(exportJsonString(), Charsets.UTF_8)
        } catch (_: Throwable) {
        }
    }

    companion object {
        /**
         * Updates calibration factor smoothly when user enters a ground-truth weight on a scan.
         */
        fun computeCalibratedScale(
            oldScale: Float,
            currentEstimatedMassG: Float,
            knownTrueMassG: Float
        ): Float {
            if (currentEstimatedMassG < 2f || knownTrueMassG < 2f) return oldScale
            val unscaledEst = currentEstimatedMassG / max(0.1f, oldScale)
            val targetScale = (knownTrueMassG / max(1f, unscaledEst)).coerceIn(0.25f, 4.0f)
            return (0.35f * oldScale + 0.65f * targetScale).coerceIn(0.25f, 4.0f)
        }

        private fun featureWeights48D(): FloatArray {
            val w = FloatArray(48) { 1.0f }
            // [0..6] 3D bounding size, aspect ratios, mass & bulk density (highest discriminative power)
            for (i in 0..6) w[i] = 2.6f
            // [7..15] CoM eccentricity, 3-axis rolling indices, opposite-wall spectral asymmetry
            for (i in 7..15) w[i] = 2.2f
            // [16..19] Cavity fill, restitution, multi-bounce cadence, LRA admittance
            for (i in 16..19) w[i] = 2.0f
            // [20..27] 6-wall spectral hardness & cavity resonance/decay
            for (i in 20..27) w[i] = 1.3f
            // [28..43] 16-band chirp acoustic transfer spectrum
            for (i in 28..43) w[i] = 0.75f
            // [44..47] Canonical box-frame signed CoM
            for (i in 44..47) w[i] = 0.55f
            return w
        }
    }
}
