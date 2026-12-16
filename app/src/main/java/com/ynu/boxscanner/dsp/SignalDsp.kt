package com.ynu.boxscanner.dsp

import com.ynu.boxscanner.model.AudioFrameFeature
import com.ynu.boxscanner.model.BoxWall
import com.ynu.boxscanner.model.VibroAcousticProbeResult
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.ln
import kotlin.math.log10
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.tan

object SignalDsp {

    /**
     * In-place Radix-2 Cooley-Tukey FFT.
     * [real] and [imag] must have power-of-two length N.
     */
    fun fft(real: FloatArray, imag: FloatArray, invert: Boolean = false) {
        val n = real.size
        require(n > 0 && (n and (n - 1)) == 0) { "FFT size must be power of 2, got $n" }

        var j = 0
        for (i in 1 until n) {
            var bit = n shr 1
            while (j and bit != 0) {
                j = j xor bit
                bit = bit shr 1
            }
            j = j xor bit
            if (i < j) {
                val tr = real[i]; real[i] = real[j]; real[j] = tr
                val ti = imag[i]; imag[i] = imag[j]; imag[j] = ti
            }
        }

        var len = 2
        val sign = if (invert) 1.0 else -1.0
        while (len <= n) {
            val ang = sign * 2.0 * PI / len
            val wlenR = cos(ang).toFloat()
            val wlenI = sin(ang).toFloat()
            var i = 0
            while (i < n) {
                var wR = 1f
                var wI = 0f
                val half = len shr 1
                for (k in 0 until half) {
                    val uR = real[i + k]
                    val uI = imag[i + k]
                    val vR = real[i + k + half] * wR - imag[i + k + half] * wI
                    val vI = real[i + k + half] * wI + imag[i + k + half] * wR
                    real[i + k] = uR + vR
                    imag[i + k] = uI + vI
                    real[i + k + half] = uR - vR
                    imag[i + k + half] = uI - vI
                    val nextWR = wR * wlenR - wI * wlenI
                    wI = wR * wlenI + wI * wlenR
                    wR = nextWR
                }
                i += len
            }
            len = len shl 1
        }

        if (invert) {
            val invN = 1f / n
            for (i in 0 until n) {
                real[i] *= invN
                imag[i] *= invN
            }
        }
    }

    fun nextPowerOfTwo(n: Int): Int {
        var v = max(1, n)
        v--
        v = v or (v shr 1)
        v = v or (v shr 2)
        v = v or (v shr 4)
        v = v or (v shr 8)
        v = v or (v shr 16)
        return v + 1
    }

    /**
     * Generates a logarithmic swept-sine chirp from [f0Hz] to [f1Hz] with smooth Tukey taper
     * to prevent speaker clicks while probing the box cavity & structural panel modes.
     */
    fun generateLogChirpPcm16(
        sampleRate: Int = 48000,
        durationSec: Float = 0.55f,
        f0Hz: Float = 130f,
        f1Hz: Float = 7400f,
        amplitude: Float = 0.82f
    ): ShortArray {
        val totalSamples = (sampleRate * durationSec).toInt()
        val out = ShortArray(totalSamples)
        val k = ln((f1Hz / f0Hz).toDouble())
        val dur = durationSec.toDouble()
        val taperSamples = max(1, (totalSamples * 0.08f).toInt())

        for (i in 0 until totalSamples) {
            val t = i.toDouble() / sampleRate.toDouble()
            val phase = 2.0 * PI * f0Hz * dur / k * (exp(k * t / dur) - 1.0)
            val env = when {
                i < taperSamples -> 0.5 * (1.0 - cos(PI * i / taperSamples))
                i > totalSamples - taperSamples -> 0.5 * (1.0 - cos(PI * (totalSamples - i) / taperSamples))
                else -> 1.0
            }
            val sample = (sin(phase) * env * amplitude * Short.MAX_VALUE).toInt()
                .coerceIn(Short.MIN_VALUE.toInt(), Short.MAX_VALUE.toInt())
            out[i] = sample.toShort()
        }
        return out
    }

    /**
     * Analyzes a short PCM window (e.g. 512 samples @ 48kHz = 10.67 ms) into acoustic impact/friction features.
     */
    fun analyzeAudioFrame(
        pcmWindow: ShortArray,
        offset: Int,
        length: Int,
        sampleRate: Int,
        timestampNs: Long
    ): AudioFrameFeature {
        val fftSize = nextPowerOfTwo(length)
        val real = FloatArray(fftSize)
        val imag = FloatArray(fftSize)

        var sumSq = 0.0
        var peak = 0f
        for (i in 0 until length) {
            val norm = pcmWindow[offset + i] / 32768f
            val absV = kotlin.math.abs(norm)
            if (absV > peak) peak = absV
            sumSq += norm * norm
            val hann = (0.5 * (1.0 - cos(2.0 * PI * i / max(1, length - 1)))).toFloat()
            real[i] = norm * hann
        }
        val rms = sqrt(sumSq / max(1, length)).toFloat()

        fft(real, imag, invert = false)

        val half = fftSize / 2
        val binHz = sampleRate.toFloat() / fftSize
        var weightedFreqSum = 0.0
        var magSum = 0.0
        var logPowerSum = 0.0
        var powerSum = 0.0
        var highFreqPower = 0.0
        var validBins = 0

        for (b in 2 until half) {
            val freq = b * binHz
            if (freq > 14000f) break
            val p = (real[b] * real[b] + imag[b] * imag[b]).toDouble() + 1e-12
            val m = sqrt(p)
            weightedFreqSum += freq * m
            magSum += m
            logPowerSum += ln(p)
            powerSum += p
            if (freq >= 2200f) highFreqPower += p
            validBins++
        }

        val centroid = if (magSum > 1e-9) (weightedFreqSum / magSum).toFloat() else 0f
        val arithMean = if (validBins > 0) powerSum / validBins else 1e-12
        val geomMean = if (validBins > 0) exp(logPowerSum / validBins) else 1e-12
        val flatness = (geomMean / max(1e-12, arithMean)).toFloat().coerceIn(0f, 1f)
        val highRatio = (highFreqPower / max(1e-12, powerSum)).toFloat().coerceIn(0f, 1f)

        return AudioFrameFeature(
            timestampNs = timestampNs,
            rmsEnergy = rms,
            peakAmplitude = peak,
            spectralCentroidHz = centroid,
            spectralFlatness = flatness,
            highFreqRatio = highRatio
        )
    }

    /**
     * Deconvolves the recorded box acoustic response against the emitted log-chirp
     * to extract cavity/panel transfer spectrum H(f), primary resonance peak, and impulse decay time.
     */
    fun analyzeChirpTransfer(
        face: BoxWall,
        lraRmsAccelMps2: Float,
        emittedChirp: ShortArray,
        recordedPcm: ShortArray,
        sampleRate: Int = 48000
    ): VibroAcousticProbeResult {
        if (recordedPcm.isEmpty() || emittedChirp.isEmpty()) {
            return VibroAcousticProbeResult(
                face = face,
                lraRmsAccelMps2 = lraRmsAccelMps2,
                resonantPeakHz = 420f,
                decayTimeMs = 28f,
                spectralBands16 = FloatArray(16) { 0.5f }
            )
        }

        // Sub-window up to 65536 samples (~1.36s @ 48kHz) for fast mobile FFT deconvolution
        val maxLen = min(65536, nextPowerOfTwo(max(emittedChirp.size, min(recordedPcm.size, 49152))))
        val xR = FloatArray(maxLen)
        val xI = FloatArray(maxLen)
        val yR = FloatArray(maxLen)
        val yI = FloatArray(maxLen)

        val copyX = min(emittedChirp.size, maxLen)
        for (i in 0 until copyX) xR[i] = emittedChirp[i] / 32768f
        val copyY = min(recordedPcm.size, maxLen)
        for (i in 0 until copyY) yR[i] = recordedPcm[i] / 32768f

        fft(xR, xI, invert = false)
        fft(yR, yI, invert = false)

        // Regularized Wiener deconvolution: H(f) = Y(f) * conj(X(f)) / (|X(f)|^2 + reg)
        val hR = FloatArray(maxLen)
        val hI = FloatArray(maxLen)
        val half = maxLen / 2
        val binHz = sampleRate.toFloat() / maxLen

        var peakMag = -1f
        var peakHz = 350f
        val reg = 1e-3f

        val fMin = 130f
        val fMax = 7200f
        val logMin = ln(fMin)
        val logMax = ln(fMax)
        val bandSums = FloatArray(16)
        val bandCounts = IntArray(16)

        for (b in 1 until half) {
            val freq = b * binHz
            val denom = xR[b] * xR[b] + xI[b] * xI[b] + reg
            val numR = yR[b] * xR[b] + yI[b] * xI[b]
            val numI = yI[b] * xR[b] - yR[b] * xI[b]
            val hr = numR / denom
            val hi = numI / denom
            hR[b] = hr
            hI[b] = hi
            hR[maxLen - b] = hr
            hI[maxLen - b] = -hi

            if (freq in fMin..fMax) {
                val mag = sqrt(hr * hr + hi * hi)
                if (freq in 160f..2200f && mag > peakMag) {
                    peakMag = mag
                    peakHz = freq
                }
                val normLog = ((ln(freq) - logMin) / (logMax - logMin)).coerceIn(0.0f, 0.9999f)
                val bandIdx = (normLog * 16f).toInt()
                bandSums[bandIdx] += 20f * log10(max(1e-5f, mag))
                bandCounts[bandIdx]++
            }
        }

        // Normalize 16-band spectrum into [0, 1]
        val bands16 = FloatArray(16)
        var bMin = Float.POSITIVE_INFINITY
        var bMax = Float.NEGATIVE_INFINITY
        for (i in 0 until 16) {
            bands16[i] = if (bandCounts[i] > 0) bandSums[i] / bandCounts[i] else -60f
            bMin = min(bMin, bands16[i])
            bMax = max(bMax, bands16[i])
        }
        val span = max(1e-3f, bMax - bMin)
        for (i in 0 until 16) {
            bands16[i] = ((bands16[i] - bMin) / span).coerceIn(0f, 1f)
        }

        // IFFT to obtain impulse response h(t) and measure early decay time (ms)
        fft(hR, hI, invert = true)
        var irPeakIdx = 0
        var irPeakSq = 0f
        for (i in 0 until maxLen) {
            val sq = hR[i] * hR[i]
            if (sq > irPeakSq) {
                irPeakSq = sq
                irPeakIdx = i
            }
        }
        // Schroeder backward energy decay over 80 ms window after IR peak
        val windowSamples = min((0.080f * sampleRate).toInt(), maxLen - irPeakIdx)
        var totalE = 0.0
        for (k in 0 until windowSamples) {
            val v = hR[irPeakIdx + k]
            totalE += v * v
        }
        var remE = totalE
        var decaySamples = windowSamples
        val targetE = totalE * 0.05 // -13 dB decay point
        for (k in 0 until windowSamples) {
            val v = hR[irPeakIdx + k]
            remE -= v * v
            if (remE <= targetE) {
                decaySamples = k
                break
            }
        }
        val decayMs = (decaySamples * 1000f / sampleRate).coerceIn(4f, 80f)

        return VibroAcousticProbeResult(
            face = face,
            lraRmsAccelMps2 = lraRmsAccelMps2,
            resonantPeakHz = peakHz,
            decayTimeMs = decayMs,
            spectralBands16 = bands16
        )
    }

    /**
     * Zero-phase (forward-backward) 2nd-order Butterworth filter.
     * Cleanly separates <14 Hz hand-shake motion from >35 Hz collision recoil spikes without phase lag.
     */
    fun zeroPhaseButterworth(
        signal: FloatArray,
        sampleRateHz: Float,
        cutoffHz: Float,
        highPass: Boolean
    ): FloatArray {
        if (signal.size < 6) return signal.copyOf()
        val nyquist = max(20f, sampleRateHz * 0.48f)
        val fc = cutoffHz.coerceIn(0.5f, nyquist * 0.92f)
        val omega = tan(PI * fc / sampleRateHz)
        val omega2 = omega * omega
        val sqrt2 = sqrt(2.0)

        val b0: Double
        val b1: Double
        val b2: Double
        val a1: Double
        val a2: Double

        if (!highPass) {
            val norm = 1.0 / (1.0 + sqrt2 * omega + omega2)
            b0 = omega2 * norm
            b1 = 2.0 * b0
            b2 = b0
            a1 = 2.0 * (omega2 - 1.0) * norm
            a2 = (1.0 - sqrt2 * omega + omega2) * norm
        } else {
            val norm = 1.0 / (1.0 + sqrt2 * omega + omega2)
            b0 = norm
            b1 = -2.0 * norm
            b2 = norm
            a1 = 2.0 * (omega2 - 1.0) * norm
            a2 = (1.0 - sqrt2 * omega + omega2) * norm
        }

        fun pass(input: FloatArray): FloatArray {
            val out = FloatArray(input.size)
            var x1 = input[0].toDouble()
            var x2 = x1
            var y1 = if (highPass) 0.0 else x1
            var y2 = y1
            for (i in input.indices) {
                val x0 = input[i].toDouble()
                val y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
                out[i] = y0.toFloat()
                x2 = x1; x1 = x0
                y2 = y1; y1 = y0
            }
            return out
        }

        val fwd = pass(signal)
        fwd.reverse()
        val bwd = pass(fwd)
        bwd.reverse()
        return bwd
    }
}
