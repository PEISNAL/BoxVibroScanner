package com.ynu.boxscanner.ui

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.util.AttributeSet
import android.view.View
import kotlin.math.max

/**
 * Dual-channel real-time 60fps oscilloscope HUD displaying:
 *   - Cyan trace: High-rate IMU shake & recoil shock acceleration
 *   - Magma/Amber trace: 48 kHz raw contact microphone transient envelope
 */
class WaveformHudView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    private val capacity = 140
    private val imuTrace = FloatArray(capacity)
    private val micTrace = FloatArray(capacity)
    private var cursor = 0

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(190, 11, 18, 34)
        style = Paint.Style.FILL
    }
    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(70, 0, 229, 255)
        style = Paint.Style.STROKE
        strokeWidth = 2f
    }
    private val imuPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(0, 229, 255)
        style = Paint.Style.STROKE
        strokeWidth = 2.8f
    }
    private val micPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.rgb(255, 61, 113)
        style = Paint.Style.STROKE
        strokeWidth = 2.6f
    }
    private val labelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.argb(190, 180, 200, 230)
        textSize = 22f
    }

    private val pathImu = Path()
    private val pathMic = Path()
    private var currentHz = 0f

    fun pushSample(imuAccelMps2: Float, micPeak: Float, imuHz: Float) {
        imuTrace[cursor] = (imuAccelMps2 / 22f).coerceIn(-1f, 1f)
        micTrace[cursor] = micPeak.coerceIn(0f, 1f)
        cursor = (cursor + 1) % capacity
        currentHz = imuHz
        postInvalidateOnAnimation()
    }

    fun clear() {
        imuTrace.fill(0f)
        micTrace.fill(0f)
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat()
        val h = height.toFloat()
        if (w < 10f || h < 10f) return

        canvas.drawRoundRect(2f, 2f, w - 2f, h - 2f, 18f, 18f, bgPaint)
        canvas.drawRoundRect(2f, 2f, w - 2f, h - 2f, 18f, 18f, borderPaint)

        pathImu.reset()
        pathMic.reset()
        val midY = h * 0.48f
        val bottomY = h - 10f
        val stepX = (w - 24f) / max(1, capacity - 1)

        for (i in 0 until capacity) {
            val idx = (cursor + i) % capacity
            val x = 12f + i * stepX
            val yImu = midY - imuTrace[idx] * (h * 0.36f)
            val yMic = bottomY - micTrace[idx] * (h * 0.58f)
            if (i == 0) {
                pathImu.moveTo(x, yImu)
                pathMic.moveTo(x, yMic)
            } else {
                pathImu.lineTo(x, yImu)
                pathMic.lineTo(x, yMic)
            }
        }

        canvas.drawPath(pathMic, micPaint)
        canvas.drawPath(pathImu, imuPaint)

        val hzText = if (currentHz > 10f) "%.0f Hz".format(currentHz) else "-- Hz"
        canvas.drawText("IMU反冲(青) $hzText  |  48kHz接触拾音(红)", 18f, 26f, labelPaint)
    }
}
