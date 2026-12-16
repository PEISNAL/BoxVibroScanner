package com.ynu.boxscanner.ui

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.LinearGradient
import android.graphics.Paint
import android.graphics.Path
import android.graphics.RadialGradient
import android.graphics.Shader
import android.util.AttributeSet
import android.view.MotionEvent
import android.view.View
import com.ynu.boxscanner.model.BoxConfig
import com.ynu.boxscanner.model.BoxWall
import com.ynu.boxscanner.model.ScanStep
import com.ynu.boxscanner.model.ShapeCategory
import com.ynu.boxscanner.model.StepSubPhase
import com.ynu.boxscanner.model.TomographyResult
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Custom 60fps 3D perspective engine supporting two modes:
 *   1. GUIDANCE mode:
 *      - Smoothly animates the 90° box flip between Step 1 (Top up), Step 2 (Front up), Step 3 (Right up)
 *      - Renders all 6 labeled faces, pulsing target face, hovering/docking 3D smartphone with live IMU tilt,
 *        vibro-sonar chirp ripples, animated horizontal shake arrows, and instant 6-wall collision flash
 *   2. RESULT_TOMOGRAPHY mode:
 *      - 360° touch-orbitable 3D translucent X-ray box
 *      - Back-to-front depth-sorted 10x10x10 volumetric mass-density glow cloud
 *      - Reconstructed 3D equivalent geometry wireframe (Sphere / Cylinder / Cuboid / Figurine Cone / Multi-part)
 *      - 3D Center-of-Mass crosshair + orthogonal projection plumblines
 */
class Box3DView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    enum class Mode { GUIDANCE, RESULT_TOMOGRAPHY }

    var mode: Mode = Mode.GUIDANCE
        set(value) {
            field = value
            if (value == Mode.RESULT_TOMOGRAPHY) {
                cameraYawDeg = -32f
                cameraPitchDeg = 24f
            } else {
                cameraYawDeg = -26f
                cameraPitchDeg = 26f
            }
            invalidate()
        }

    var boxConfig: BoxConfig = BoxConfig()
        set(value) {
            field = value
            invalidate()
        }

    // Guidance state
    private var currentStep: ScanStep = ScanStep.STEP_1_TOP_X
    private var subPhase: StepSubPhase = StepSubPhase.WAIT_POSE_ALIGN
    private var alignProgress: Float = 0f
    private var liveRollDeg: Float = 0f
    private var livePitchDeg: Float = 0f

    // Smooth box flip angles (degrees around World X and World Y)
    private var targetBoxRotXDeg = 0f
    private var targetBoxRotYDeg = 0f
    private var animBoxRotXDeg = 0f
    private var animBoxRotYDeg = 0f

    // Per-wall hit counts & flash decay timers
    private val wallHitCounts = IntArray(6)
    private val wallCompleted = BooleanArray(6)
    private val wallFlashAlpha = FloatArray(6)

    // Result tomography state
    var tomographyResult: TomographyResult? = null
        set(value) {
            field = value
            invalidate()
        }

    // Camera orbit angles (touch-draggable!)
    private var cameraYawDeg = -26f
    private var cameraPitchDeg = 26f
    private var lastTouchX = 0f
    private var lastTouchY = 0f

    private var startTimeMs = System.currentTimeMillis()

    // Pre-allocated paints for zero-GC 60fps rendering
    private val faceFillPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val edgePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeCap = Paint.Cap.ROUND
        strokeJoin = Paint.Join.ROUND
    }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textAlign = Paint.Align.CENTER
        isFakeBoldText = true
    }
    private val subTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textAlign = Paint.Align.CENTER
    }
    private val dashPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.4f
        pathEffect = DashPathEffect(floatArrayOf(10f, 8f), 0f)
    }
    private val voxelPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val polyPath = Path()

    fun setGuidanceStep(step: ScanStep, phase: StepSubPhase, resetAllWalls: Boolean = false) {
        if (resetAllWalls) {
            wallHitCounts.fill(0)
            wallCompleted.fill(false)
            wallFlashAlpha.fill(0f)
        }
        currentStep = step
        subPhase = phase
        when (step) {
            ScanStep.STEP_1_TOP_X -> {
                targetBoxRotXDeg = 0f
                targetBoxRotYDeg = 0f
            }
            ScanStep.STEP_2_FRONT_Z -> {
                targetBoxRotXDeg = -90f
                targetBoxRotYDeg = 0f
            }
            ScanStep.STEP_3_RIGHT_Y -> {
                targetBoxRotXDeg = 0f
                targetBoxRotYDeg = -90f
            }
        }
        postInvalidateOnAnimation()
    }

    fun updateLivePose(alignProg: Float, rollDeg: Float, pitchDeg: Float) {
        alignProgress = alignProg.coerceIn(0f, 1f)
        liveRollDeg = rollDeg.coerceIn(-35f, 35f)
        livePitchDeg = pitchDeg.coerceIn(-35f, 35f)
        postInvalidateOnAnimation()
    }

    fun notifyWallHit(wall: BoxWall, negCount: Int, posCount: Int, required: Int) {
        wallHitCounts[currentStep.negativeWall.index] = negCount
        wallHitCounts[currentStep.positiveWall.index] = posCount
        if (negCount >= required) wallCompleted[currentStep.negativeWall.index] = true
        if (posCount >= required) wallCompleted[currentStep.positiveWall.index] = true
        wallFlashAlpha[wall.index] = 1.0f
        postInvalidateOnAnimation()
    }

    fun markStepWallsComplete(step: ScanStep) {
        wallCompleted[step.negativeWall.index] = true
        wallCompleted[step.positiveWall.index] = true
        postInvalidateOnAnimation()
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                lastTouchX = event.x
                lastTouchY = event.y
                parent?.requestDisallowInterceptTouchEvent(true)
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                val dx = event.x - lastTouchX
                val dy = event.y - lastTouchY
                lastTouchX = event.x
                lastTouchY = event.y
                cameraYawDeg = (cameraYawDeg + dx * 0.38f) % 360f
                cameraPitchDeg = (cameraPitchDeg + dy * 0.32f).coerceIn(-65f, 75f)
                invalidate()
                return true
            }
        }
        return super.onTouchEvent(event)
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat()
        val h = height.toFloat()
        if (w < 10f || h < 10f) return

        val nowMs = System.currentTimeMillis()
        val tSec = (nowMs - startTimeMs) * 0.001f

        // Smooth exponential spring toward target box flip orientation
        animBoxRotXDeg += (targetBoxRotXDeg - animBoxRotXDeg) * 0.12f
        animBoxRotYDeg += (targetBoxRotYDeg - animBoxRotYDeg) * 0.12f
        if (abs(targetBoxRotXDeg - animBoxRotXDeg) < 0.15f) animBoxRotXDeg = targetBoxRotXDeg
        if (abs(targetBoxRotYDeg - animBoxRotYDeg) < 0.15f) animBoxRotYDeg = targetBoxRotYDeg

        for (i in wallFlashAlpha.indices) {
            if (wallFlashAlpha[i] > 0.01f) wallFlashAlpha[i] *= 0.90f else wallFlashAlpha[i] = 0f
        }

        // Subtle radial ambient glow behind 3D stage
        val bgGlow = RadialGradient(
            w * 0.5f, h * 0.52f, min(w, h) * 0.55f,
            intArrayOf(Color.argb(46, 0, 229, 255), Color.argb(0, 7, 11, 20)),
            null, Shader.TileMode.CLAMP
        )
        faceFillPaint.shader = bgGlow
        canvas.drawRect(0f, 0f, w, h, faceFillPaint)
        faceFillPaint.shader = null

        val maxDim = max(boxConfig.lengthXCm, max(boxConfig.widthYCm, boxConfig.heightZCm)).coerceAtLeast(1f)
        val scaleFactor = min(w, h) * 0.52f / maxDim
        val cxScreen = w * 0.5f
        val cyScreen = h * 0.54f

        if (mode == Mode.GUIDANCE) {
            drawGuidanceScene(canvas, cxScreen, cyScreen, scaleFactor, tSec)
            postInvalidateOnAnimation()
        } else {
            drawTomographyScene(canvas, cxScreen, cyScreen, scaleFactor, tSec)
            if (tomographyResult != null) {
                postInvalidateOnAnimation()
            }
        }
    }

    private data class Pt3(val x: Float, val y: Float, val z: Float)
    private data class ProjPt(val sx: Float, val sy: Float, val camDepth: Float)

    /**
     * Transforms Box Local cm (bx, by, bz) -> World (wx, wy, wz) -> Camera -> Screen (sx, sy, depth).
     */
    private fun projectBoxPoint(
        bx: Float,
        by: Float,
        bz: Float,
        worldShiftX: Float,
        worldShiftY: Float,
        rotXDeg: Float,
        rotYDeg: Float,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float
    ): ProjPt {
        val rx = Math.toRadians(rotXDeg.toDouble())
        val ry = Math.toRadians(rotYDeg.toDouble())

        // Rotate around X then Y
        val y1 = (by * cos(rx) - bz * sin(rx)).toFloat()
        val z1 = (by * sin(rx) + bz * cos(rx)).toFloat()
        val wx = (bx * cos(ry) + z1 * sin(ry)).toFloat() + worldShiftX
        val wy = y1 + worldShiftY
        val wz = (-bx * sin(ry) + z1 * cos(ry)).toFloat()

        return projectWorldPoint(wx, wy, wz, cxScreen, cyScreen, scale)
    }

    private fun projectWorldPoint(
        wx: Float,
        wy: Float,
        wz: Float,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float
    ): ProjPt {
        val yaw = Math.toRadians(cameraYawDeg.toDouble())
        val pitch = Math.toRadians(cameraPitchDeg.toDouble())

        // Camera yaw around vertical World Z, then pitch tilt
        val xYaw = (wx * cos(yaw) - wy * sin(yaw)).toFloat()
        val yYaw = (wx * sin(yaw) + wy * cos(yaw)).toFloat()

        val camX = xYaw
        val camY = (wz * cos(pitch) - yYaw * sin(pitch)).toFloat()
        val camZ = (wz * sin(pitch) + yYaw * cos(pitch)).toFloat() // Larger camZ = farther away

        val camDist = 42f
        val persp = camDist / max(12f, camDist + camZ * 0.45f)
        val sx = cxScreen + camX * scale * persp
        val sy = cyScreen - camY * scale * persp
        return ProjPt(sx, sy, camZ)
    }

    private fun buildBoxCorners(lx: Float, ly: Float, lz: Float): Array<Pt3> {
        val hx = lx * 0.5f
        val hy = ly * 0.5f
        val hz = lz * 0.5f
        return arrayOf(
            Pt3(-hx, -hy, -hz), // 0: Left-Front-Bottom
            Pt3(+hx, -hy, -hz), // 1: Right-Front-Bottom
            Pt3(+hx, +hy, -hz), // 2: Right-Back-Bottom
            Pt3(-hx, +hy, -hz), // 3: Left-Back-Bottom
            Pt3(-hx, -hy, +hz), // 4: Left-Front-Top
            Pt3(+hx, -hy, +hz), // 5: Right-Front-Top
            Pt3(+hx, +hy, +hz), // 6: Right-Back-Top
            Pt3(-hx, +hy, +hz)  // 7: Left-Back-Top
        )
    }

    private val faceVertexIndices = arrayOf(
        BoxWall.LEFT_NX to intArrayOf(0, 3, 7, 4),
        BoxWall.RIGHT_PX to intArrayOf(1, 2, 6, 5),
        BoxWall.FRONT_NY to intArrayOf(0, 1, 5, 4),
        BoxWall.BACK_PY to intArrayOf(3, 2, 6, 7),
        BoxWall.BOTTOM_NZ to intArrayOf(0, 1, 2, 3),
        BoxWall.TOP_PZ to intArrayOf(4, 5, 6, 7)
    )

    private fun drawGuidanceScene(
        canvas: Canvas,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float,
        tSec: Float
    ) {
        val lx = boxConfig.lengthXCm
        val ly = boxConfig.widthYCm
        val lz = boxConfig.heightZCm
        val maxSpan = max(lx, max(ly, lz))

        // Animated rhythmic shake displacement along horizontal World X or World Y during SHAKE_6WALL
        var shakeShiftX = 0f
        var shakeShiftY = 0f
        if (subPhase == StepSubPhase.SHAKE_6WALL) {
            val osc = sin(tSec * 7.2).toFloat() * (maxSpan * 0.13f)
            if (currentStep.phoneShakeAxis == 0) shakeShiftX = osc else shakeShiftY = osc
        }

        val corners = buildBoxCorners(lx, ly, lz)
        val projected = Array(8) { idx ->
            val c = corners[idx]
            projectBoxPoint(
                c.x, c.y, c.z,
                shakeShiftX, shakeShiftY,
                animBoxRotXDeg, animBoxRotYDeg,
                cxScreen, cyScreen, scale
            )
        }

        // Depth-sort all 6 faces back-to-front (largest camDepth drawn first)
        val sortedFaces = faceVertexIndices.map { (wall, vIdx) ->
            val avgDepth = vIdx.map { projected[it].camDepth }.average().toFloat()
            Triple(wall, vIdx, avgDepth)
        }.sortedByDescending { it.third }

        val pulse = (0.5f + 0.5f * sin(tSec * 5.0)).toFloat()

        for ((wall, vIdx, _) in sortedFaces) {
            polyPath.reset()
            polyPath.moveTo(projected[vIdx[0]].sx, projected[vIdx[0]].sy)
            for (k in 1..3) polyPath.lineTo(projected[vIdx[k]].sx, projected[vIdx[k]].sy)
            polyPath.close()

            val isProbedFace = wall == currentStep.probedFace
            val isShakeTarget = wall == currentStep.negativeWall || wall == currentStep.positiveWall
            val flash = wallFlashAlpha[wall.index]
            val isDone = wallCompleted[wall.index]

            val fillColor = when {
                flash > 0.1f -> Color.argb((70 + 165 * flash).toInt().coerceIn(0, 240), 0, 255, 200)
                isProbedFace && alignProgress >= 0.99f -> Color.argb((58 + 38 * pulse).toInt(), 0, 230, 118)
                isProbedFace -> Color.argb((52 + 48 * pulse).toInt(), 0, 229, 255)
                isShakeTarget && subPhase == StepSubPhase.SHAKE_6WALL ->
                    Color.argb((38 + 30 * pulse).toInt(), 255, 179, 0)
                isDone -> Color.argb(46, 0, 230, 118)
                else -> Color.argb(24, 100, 140, 210)
            }
            faceFillPaint.color = fillColor
            canvas.drawPath(polyPath, faceFillPaint)

            edgePaint.strokeWidth = if (isProbedFace || flash > 0.15f) 4.2f else 2.2f
            edgePaint.color = when {
                flash > 0.1f -> Color.WHITE
                isProbedFace && alignProgress >= 0.99f -> Color.rgb(0, 230, 118)
                isProbedFace -> Color.rgb(0, 229, 255)
                isShakeTarget && subPhase == StepSubPhase.SHAKE_6WALL -> Color.rgb(255, 196, 0)
                isDone -> Color.argb(190, 0, 230, 118)
                else -> Color.argb(115, 0, 200, 255)
            }
            canvas.drawPath(polyPath, edgePaint)

            // Face center label & hit counter badge
            val fcx = vIdx.map { projected[it].sx }.average().toFloat()
            val fcy = vIdx.map { projected[it].sy }.average().toFloat()

            textPaint.textSize = 28f
            textPaint.color = when {
                isProbedFace -> Color.rgb(180, 255, 255)
                isDone -> Color.rgb(120, 255, 180)
                isShakeTarget && subPhase == StepSubPhase.SHAKE_6WALL -> Color.rgb(255, 220, 120)
                else -> Color.argb(175, 210, 225, 250)
            }
            val badge = when {
                isProbedFace -> "贴此面:${wall.shortCn}"
                isShakeTarget && subPhase == StepSubPhase.SHAKE_6WALL ->
                    "${wall.shortCn} ${wallHitCounts[wall.index]}/${currentStep.requiredHitsPerWall}"
                isDone -> "${wall.shortCn} ✓"
                else -> wall.shortCn
            }
            canvas.drawText(badge, fcx, fcy + 9f, textPaint)
        }

        // Draw animated 3D Smartphone hovering/docked on top of the active top-facing world surface
        val topWorldZ = when (currentStep) {
            ScanStep.STEP_1_TOP_X -> lz * 0.5f
            ScanStep.STEP_2_FRONT_Z -> ly * 0.5f
            ScanStep.STEP_3_RIGHT_Y -> lx * 0.5f
        }
        drawDockedSmartphone3D(canvas, topWorldZ, shakeShiftX, shakeShiftY, maxSpan, cxScreen, cyScreen, scale, tSec)

        // Vibro-sonar chirp ripples during VIBRO_CHIRP_PROBE
        if (subPhase == StepSubPhase.VIBRO_CHIRP_PROBE) {
            drawVibroSonarRipples(canvas, topWorldZ, maxSpan, cxScreen, cyScreen, scale, tSec)
        }

        // Animated 3D glowing double-headed shake arrows during SHAKE_6WALL
        if (subPhase == StepSubPhase.SHAKE_6WALL) {
            drawShakeDirectionArrows(canvas, topWorldZ, maxSpan, cxScreen, cyScreen, scale, tSec)
        }

        // Flip transition hint label when box is rotating
        if (abs(targetBoxRotXDeg - animBoxRotXDeg) > 2f || abs(targetBoxRotYDeg - animBoxRotYDeg) > 2f) {
            textPaint.textSize = 32f
            textPaint.color = Color.rgb(0, 229, 255)
            canvas.drawText("↻ 请按动画翻转盒子，使目标面朝上", cxScreen, 52f, textPaint)
        } else {
            subTextPaint.textSize = 24f
            subTextPaint.color = Color.argb(150, 148, 163, 184)
            val litWalls = wallCompleted.count { it }
            canvas.drawText("已点亮盒壁: $litWalls / 6 面  (手指拖动可旋转3D视角)", cxScreen, height - 18f, subTextPaint)
        }
    }

    private fun drawDockedSmartphone3D(
        canvas: Canvas,
        topWorldZ: Float,
        shiftX: Float,
        shiftY: Float,
        maxSpan: Float,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float,
        tSec: Float
    ) {
        val hoverHeight = if (subPhase == StepSubPhase.WAIT_POSE_ALIGN) {
            (1f - alignProgress) * maxSpan * 0.24f + 0.25f + 0.15f * sin(tSec * 4.0).toFloat()
        } else {
            0.18f
        }
        val pw = maxSpan * 0.24f
        val ph = maxSpan * 0.46f
        val rollRad = if (subPhase == StepSubPhase.WAIT_POSE_ALIGN) Math.toRadians(liveRollDeg.toDouble()) else 0.0
        val pitchRad = if (subPhase == StepSubPhase.WAIT_POSE_ALIGN) Math.toRadians(livePitchDeg.toDouble()) else 0.0

        val localPts = arrayOf(
            Pair(-pw, -ph),
            Pair(+pw, -ph),
            Pair(+pw, +ph),
            Pair(-pw, +ph)
        )
        val phoneProj = localPts.map { (lx, ly) ->
            val dz = (-lx * sin(rollRad) + ly * sin(pitchRad)).toFloat()
            projectWorldPoint(
                wx = lx + shiftX,
                wy = ly + shiftY,
                wz = topWorldZ + hoverHeight + dz,
                cxScreen = cxScreen,
                cyScreen = cyScreen,
                scale = scale
            )
        }

        polyPath.reset()
        polyPath.moveTo(phoneProj[0].sx, phoneProj[0].sy)
        for (i in 1..3) polyPath.lineTo(phoneProj[i].sx, phoneProj[i].sy)
        polyPath.close()

        val aligned = alignProgress >= 0.99f || subPhase != StepSubPhase.WAIT_POSE_ALIGN
        faceFillPaint.color = if (aligned) {
            Color.argb(120, 0, 230, 118)
        } else {
            Color.argb(95, 124, 77, 255)
        }
        canvas.drawPath(polyPath, faceFillPaint)

        edgePaint.strokeWidth = 3.4f
        edgePaint.color = if (aligned) Color.rgb(0, 255, 160) else Color.rgb(179, 136, 255)
        canvas.drawPath(polyPath, edgePaint)

        val pcx = phoneProj.map { it.sx }.average().toFloat()
        val pcy = phoneProj.map { it.sy }.average().toFloat()
        subTextPaint.textSize = 23f
        subTextPaint.color = Color.WHITE
        val phoneTag = if (aligned) "手机已贴合 ✓" else "手机平贴此面 (${(alignProgress * 100).toInt()}%)"
        canvas.drawText(phoneTag, pcx, pcy + 7f, subTextPaint)
    }

    private fun drawVibroSonarRipples(
        canvas: Canvas,
        topWorldZ: Float,
        maxSpan: Float,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float,
        tSec: Float
    ) {
        val center = projectWorldPoint(0f, 0f, topWorldZ * 0.2f, cxScreen, cyScreen, scale)
        edgePaint.strokeWidth = 3.0f
        for (k in 0..2) {
            val phase = ((tSec * 1.4f + k * 0.33f) % 1.0f)
            val radiusPx = (0.12f + phase * 0.85f) * maxSpan * scale * 0.7f
            val alpha = ((1f - phase) * 220).toInt().coerceIn(0, 220)
            edgePaint.color = Color.argb(alpha, 0, 229, 255)
            canvas.drawCircle(center.sx, center.sy, radiusPx, edgePaint)
        }
    }

    private fun drawShakeDirectionArrows(
        canvas: Canvas,
        topWorldZ: Float,
        maxSpan: Float,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float,
        tSec: Float
    ) {
        val pulseShift = sin(tSec * 7.2).toFloat() * (maxSpan * 0.12f)
        val span = maxSpan * 0.78f
        val zArrow = topWorldZ + maxSpan * 0.14f

        val pNeg: ProjPt
        val pPos: ProjPt
        if (currentStep.phoneShakeAxis == 0) {
            pNeg = projectWorldPoint(-span + pulseShift, 0f, zArrow, cxScreen, cyScreen, scale)
            pPos = projectWorldPoint(+span + pulseShift, 0f, zArrow, cxScreen, cyScreen, scale)
        } else {
            pNeg = projectWorldPoint(0f, -span + pulseShift, zArrow, cxScreen, cyScreen, scale)
            pPos = projectWorldPoint(0f, +span + pulseShift, zArrow, cxScreen, cyScreen, scale)
        }

        edgePaint.color = Color.rgb(255, 213, 79)
        edgePaint.strokeWidth = 5.5f
        canvas.drawLine(pNeg.sx, pNeg.sy, pPos.sx, pPos.sy, edgePaint)

        drawArrowHead(canvas, pPos.sx, pPos.sy, pNeg.sx, pNeg.sy, Color.rgb(255, 213, 79))
        drawArrowHead(canvas, pNeg.sx, pNeg.sy, pPos.sx, pPos.sy, Color.rgb(255, 213, 79))
    }

    private fun drawArrowHead(
        canvas: Canvas,
        tipX: Float,
        tipY: Float,
        tailX: Float,
        tailY: Float,
        color: Int
    ) {
        val dx = tipX - tailX
        val dy = tipY - tailY
        val len = max(1f, sqrt(dx * dx + dy * dy))
        val ux = dx / len
        val uy = dy / len
        val px = -uy
        val py = ux
        val size = 22f

        polyPath.reset()
        polyPath.moveTo(tipX, tipY)
        polyPath.lineTo(tipX - ux * size + px * size * 0.55f, tipY - uy * size + py * size * 0.55f)
        polyPath.lineTo(tipX - ux * size - px * size * 0.55f, tipY - uy * size - py * size * 0.55f)
        polyPath.close()
        faceFillPaint.color = color
        canvas.drawPath(polyPath, faceFillPaint)
    }

    // ======================== RESULT 3D X-RAY TOMOGRAPHY RENDERER ========================

    private data class VoxelDrawItem(
        val sx: Float,
        val sy: Float,
        val depth: Float,
        val density: Float
    )

    private fun drawTomographyScene(
        canvas: Canvas,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float,
        tSec: Float
    ) {
        val res = tomographyResult ?: return
        val lx = res.boxConfig.lengthXCm
        val ly = res.boxConfig.widthYCm
        val lz = res.boxConfig.heightZCm

        val corners = buildBoxCorners(lx, ly, lz)
        val projected = Array(8) { idx ->
            val c = corners[idx]
            projectWorldPoint(c.x, c.y, c.z, cxScreen, cyScreen, scale)
        }

        val sortedFaces = faceVertexIndices.map { (wall, vIdx) ->
            val avgDepth = vIdx.map { projected[it].camDepth }.average().toFloat()
            Triple(wall, vIdx, avgDepth)
        }.sortedByDescending { it.third }

        // 1. Draw back-most 3 box faces first
        for (i in 0 until 3) {
            val (wall, vIdx, _) = sortedFaces[i]
            drawXRayBoxFace(canvas, projected, wall, vIdx, isBackFace = true)
        }

        // 2. Draw depth-sorted 10x10x10 3D volumetric mass-density glow cloud
        val g = res.voxelGridSize
        val voxList = ArrayList<VoxelDrawItem>(512)
        for (iz in 0 until g) {
            val z = -lz * 0.5f + lz * ((iz + 0.5f) / g)
            for (iy in 0 until g) {
                val y = -ly * 0.5f + ly * ((iy + 0.5f) / g)
                for (ix in 0 until g) {
                    val d = res.voxelDensity[iz * g * g + iy * g + ix]
                    if (d >= 0.22f) {
                        val x = -lx * 0.5f + lx * ((ix + 0.5f) / g)
                        val pt = projectWorldPoint(x, y, z, cxScreen, cyScreen, scale)
                        voxList.add(VoxelDrawItem(pt.sx, pt.sy, pt.camDepth, d))
                    }
                }
            }
        }
        voxList.sortByDescending { it.depth }

        val baseVoxelRadius = (min(lx, min(ly, lz)) / g) * scale * 0.72f
        for (v in voxList) {
            val col = heatmapColor(v.density)
            voxelPaint.color = col
            val r = baseVoxelRadius * (0.55f + 0.65f * v.density)
            canvas.drawCircle(v.sx, v.sy, r, voxelPaint)
        }

        // 3. Draw reconstructed equivalent 3D geometric wireframe inside box
        drawReconstructedShapeWireframe(canvas, res, cxScreen, cyScreen, scale)

        // 4. Draw 3D Center-of-Mass (CoM) crosshair + orthogonal plumblines
        drawCenterOfMassOverlay(canvas, res, cxScreen, cyScreen, scale, tSec)

        // 5. Draw front-most 3 translucent glass box faces
        for (i in 3 until 6) {
            val (wall, vIdx, _) = sortedFaces[i]
            drawXRayBoxFace(canvas, projected, wall, vIdx, isBackFace = false)
        }

        // Colorbar legend at top
        drawHeatmapLegend(canvas)
        subTextPaint.textSize = 24f
        subTextPaint.color = Color.argb(165, 148, 163, 184)
        canvas.drawText("单指拖动 360° 旋转透视内部质量云与重心 (⊕)", cxScreen, height - 16f, subTextPaint)
    }

    private fun drawXRayBoxFace(
        canvas: Canvas,
        projected: Array<ProjPt>,
        wall: BoxWall,
        vIdx: IntArray,
        isBackFace: Boolean
    ) {
        polyPath.reset()
        polyPath.moveTo(projected[vIdx[0]].sx, projected[vIdx[0]].sy)
        for (k in 1..3) polyPath.lineTo(projected[vIdx[k]].sx, projected[vIdx[k]].sy)
        polyPath.close()

        faceFillPaint.color = if (isBackFace) {
            Color.argb(20, 16, 32, 64)
        } else {
            Color.argb(10, 0, 229, 255)
        }
        canvas.drawPath(polyPath, faceFillPaint)

        edgePaint.strokeWidth = if (isBackFace) 1.6f else 2.5f
        edgePaint.color = if (isBackFace) {
            Color.argb(80, 0, 190, 240)
        } else {
            Color.argb(165, 0, 229, 255)
        }
        canvas.drawPath(polyPath, edgePaint)

        val fcx = vIdx.map { projected[it].sx }.average().toFloat()
        val fcy = vIdx.map { projected[it].sy }.average().toFloat()
        subTextPaint.textSize = 23f
        subTextPaint.color = Color.argb(if (isBackFace) 110 else 195, 180, 235, 255)
        canvas.drawText(wall.shortCn, fcx, fcy + 7f, subTextPaint)
    }

    private fun drawReconstructedShapeWireframe(
        canvas: Canvas,
        res: TomographyResult,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float
    ) {
        val lx = res.boxConfig.lengthXCm
        val ly = res.boxConfig.widthYCm
        val lz = res.boxConfig.heightZCm
        val dx = res.objectDimCm[0]
        val dy = res.objectDimCm[1]
        val dz = res.objectDimCm[2]

        val ocx = (res.centerOfMassCm[0] * 0.35f).coerceIn(-(lx - dx) * 0.45f, (lx - dx) * 0.45f)
        val ocy = (res.centerOfMassCm[1] * 0.35f).coerceIn(-(ly - dy) * 0.45f, (ly - dy) * 0.45f)
        val ocz = (-0.35f * (lz - dz) + res.centerOfMassCm[2] * 0.2f).coerceIn(-(lz - dz) * 0.48f, (lz - dz) * 0.48f)

        edgePaint.color = Color.argb(200, 255, 235, 130)
        edgePaint.strokeWidth = 2.4f

        when (res.shapeCategory) {
            ShapeCategory.SPHERE -> {
                drawWireRings3D(canvas, ocx, ocy, ocz, dx * 0.5f, dy * 0.5f, dz * 0.5f, cxScreen, cyScreen, scale)
            }
            ShapeCategory.CYLINDER -> {
                drawCylinderWire3D(canvas, ocx, ocy, ocz, dx * 0.5f, dy * 0.5f, dz * 0.5f, res.symmetryAxis, cxScreen, cyScreen, scale)
            }
            ShapeCategory.ASYMMETRIC_FIGURINE -> {
                val topScale = if (res.comNormalized[res.symmetryAxis] <= 0f) 0.52f else 1.25f
                val botScale = if (res.comNormalized[res.symmetryAxis] <= 0f) 1.22f else 0.52f
                drawFrustumWire3D(
                    canvas, ocx, ocy, ocz,
                    dx * 0.5f, dy * 0.5f, dz * 0.5f,
                    botScale, topScale, cxScreen, cyScreen, scale
                )
            }
            else -> {
                // Inner bounding cuboid wireframe
                val inner = buildBoxCorners(dx, dy, dz).map {
                    projectWorldPoint(it.x + ocx, it.y + ocy, it.z + ocz, cxScreen, cyScreen, scale)
                }
                val edges = arrayOf(
                    0 to 1, 1 to 2, 2 to 3, 3 to 0,
                    4 to 5, 5 to 6, 6 to 7, 7 to 4,
                    0 to 4, 1 to 5, 2 to 6, 3 to 7
                )
                for ((a, b) in edges) {
                    canvas.drawLine(inner[a].sx, inner[a].sy, inner[b].sx, inner[b].sy, edgePaint)
                }
            }
        }
    }

    private fun drawWireRings3D(
        canvas: Canvas,
        ox: Float, oy: Float, oz: Float,
        rx: Float, ry: Float, rz: Float,
        cxScreen: Float, cyScreen: Float, scale: Float
    ) {
        val segs = 28
        for (plane in 0..2) {
            polyPath.reset()
            for (i in 0..segs) {
                val a = 2.0 * PI * i / segs
                val px = when (plane) {
                    0 -> ox + rx * cos(a).toFloat()
                    1 -> ox + rx * cos(a).toFloat()
                    else -> ox
                }
                val py = when (plane) {
                    0 -> oy + ry * sin(a).toFloat()
                    1 -> oy
                    else -> oy + ry * cos(a).toFloat()
                }
                val pz = when (plane) {
                    0 -> oz
                    1 -> oz + rz * sin(a).toFloat()
                    else -> oz + rz * sin(a).toFloat()
                }
                val p = projectWorldPoint(px, py, pz, cxScreen, cyScreen, scale)
                if (i == 0) polyPath.moveTo(p.sx, p.sy) else polyPath.lineTo(p.sx, p.sy)
            }
            canvas.drawPath(polyPath, edgePaint)
        }
    }

    private fun drawCylinderWire3D(
        canvas: Canvas,
        ox: Float, oy: Float, oz: Float,
        rx: Float, ry: Float, rz: Float,
        axis: Int,
        cxScreen: Float, cyScreen: Float, scale: Float
    ) {
        val segs = 24
        val topRing = ArrayList<ProjPt>(segs + 1)
        val botRing = ArrayList<ProjPt>(segs + 1)
        for (i in 0..segs) {
            val a = 2.0 * PI * i / segs
            val c = cos(a).toFloat()
            val s = sin(a).toFloat()
            val (p1, p2) = when (axis) {
                0 -> Pair(
                    projectWorldPoint(ox - rx, oy + ry * c, oz + rz * s, cxScreen, cyScreen, scale),
                    projectWorldPoint(ox + rx, oy + ry * c, oz + rz * s, cxScreen, cyScreen, scale)
                )
                1 -> Pair(
                    projectWorldPoint(ox + rx * c, oy - ry, oz + rz * s, cxScreen, cyScreen, scale),
                    projectWorldPoint(ox + rx * c, oy + ry, oz + rz * s, cxScreen, cyScreen, scale)
                )
                else -> Pair(
                    projectWorldPoint(ox + rx * c, oy + ry * s, oz - rz, cxScreen, cyScreen, scale),
                    projectWorldPoint(ox + rx * c, oy + ry * s, oz + rz, cxScreen, cyScreen, scale)
                )
            }
            botRing.add(p1)
            topRing.add(p2)
        }
        for (ring in listOf(botRing, topRing)) {
            polyPath.reset()
            ring.forEachIndexed { idx, p -> if (idx == 0) polyPath.moveTo(p.sx, p.sy) else polyPath.lineTo(p.sx, p.sy) }
            canvas.drawPath(polyPath, edgePaint)
        }
        for (i in 0 until segs step 6) {
            canvas.drawLine(botRing[i].sx, botRing[i].sy, topRing[i].sx, topRing[i].sy, edgePaint)
        }
    }

    private fun drawFrustumWire3D(
        canvas: Canvas,
        ox: Float, oy: Float, oz: Float,
        rx: Float, ry: Float, rz: Float,
        botScale: Float, topScale: Float,
        cxScreen: Float, cyScreen: Float, scale: Float
    ) {
        val segs = 20
        val topRing = ArrayList<ProjPt>(segs + 1)
        val botRing = ArrayList<ProjPt>(segs + 1)
        for (i in 0..segs) {
            val a = 2.0 * PI * i / segs
            val c = cos(a).toFloat()
            val s = sin(a).toFloat()
            botRing.add(
                projectWorldPoint(
                    ox + rx * botScale * 0.8f * c,
                    oy + ry * botScale * 0.8f * s,
                    oz - rz,
                    cxScreen, cyScreen, scale
                )
            )
            topRing.add(
                projectWorldPoint(
                    ox + rx * topScale * 0.8f * c,
                    oy + ry * topScale * 0.8f * s,
                    oz + rz,
                    cxScreen, cyScreen, scale
                )
            )
        }
        for (ring in listOf(botRing, topRing)) {
            polyPath.reset()
            ring.forEachIndexed { idx, p -> if (idx == 0) polyPath.moveTo(p.sx, p.sy) else polyPath.lineTo(p.sx, p.sy) }
            canvas.drawPath(polyPath, edgePaint)
        }
        for (i in 0 until segs step 5) {
            canvas.drawLine(botRing[i].sx, botRing[i].sy, topRing[i].sx, topRing[i].sy, edgePaint)
        }
    }

    private fun drawCenterOfMassOverlay(
        canvas: Canvas,
        res: TomographyResult,
        cxScreen: Float,
        cyScreen: Float,
        scale: Float,
        tSec: Float
    ) {
        val lx = res.boxConfig.lengthXCm
        val ly = res.boxConfig.widthYCm
        val lz = res.boxConfig.heightZCm
        val dx = res.objectDimCm[0]
        val dy = res.objectDimCm[1]
        val dz = res.objectDimCm[2]

        val ocx = (res.centerOfMassCm[0] * 0.35f).coerceIn(-(lx - dx) * 0.45f, (lx - dx) * 0.45f)
        val ocy = (res.centerOfMassCm[1] * 0.35f).coerceIn(-(ly - dy) * 0.45f, (ly - dy) * 0.45f)
        val ocz = (-0.35f * (lz - dz) + res.centerOfMassCm[2] * 0.2f).coerceIn(-(lz - dz) * 0.48f, (lz - dz) * 0.48f)

        val comX = (ocx + res.centerOfMassCm[0] * 0.65f).coerceIn(-lx * 0.46f, lx * 0.46f)
        val comY = (ocy + res.centerOfMassCm[1] * 0.65f).coerceIn(-ly * 0.46f, ly * 0.46f)
        val comZ = (ocz + res.centerOfMassCm[2] * 0.65f).coerceIn(-lz * 0.46f, lz * 0.46f)

        val pCom = projectWorldPoint(comX, comY, comZ, cxScreen, cyScreen, scale)
        val pFloor = projectWorldPoint(comX, comY, -lz * 0.5f, cxScreen, cyScreen, scale)
        val pSide = projectWorldPoint(-lx * 0.5f, comY, comZ, cxScreen, cyScreen, scale)

        dashPaint.color = Color.argb(185, 255, 255, 255)
        canvas.drawLine(pCom.sx, pCom.sy, pFloor.sx, pFloor.sy, dashPaint)
        canvas.drawLine(pCom.sx, pCom.sy, pSide.sx, pSide.sy, dashPaint)

        val pulseR = 13f + 4f * sin(tSec * 5.5).toFloat()
        edgePaint.color = Color.WHITE
        edgePaint.strokeWidth = 3.2f
        canvas.drawCircle(pCom.sx, pCom.sy, pulseR, edgePaint)
        canvas.drawLine(pCom.sx - 18f, pCom.sy, pCom.sx + 18f, pCom.sy, edgePaint)
        canvas.drawLine(pCom.sx, pCom.sy - 18f, pCom.sx, pCom.sy + 18f, edgePaint)

        textPaint.textSize = 25f
        textPaint.color = Color.WHITE
        canvas.drawText("重心", pCom.sx, pCom.sy - 22f, textPaint)
    }

    private fun drawHeatmapLegend(canvas: Canvas) {
        val left = 28f
        val top = 22f
        val barW = 210f
        val barH = 14f
        faceFillPaint.shader = LinearGradient(
            left, top, left + barW, top,
            intArrayOf(
                Color.rgb(0, 180, 255),
                Color.rgb(0, 230, 118),
                Color.rgb(255, 196, 0),
                Color.rgb(255, 45, 105)
            ),
            null, Shader.TileMode.CLAMP
        )
        canvas.drawRoundRect(left, top, left + barW, top + barH, 7f, 7f, faceFillPaint)
        faceFillPaint.shader = null

        subTextPaint.textSize = 21f
        subTextPaint.color = Color.argb(190, 200, 215, 240)
        subTextPaint.textAlign = Paint.Align.LEFT
        canvas.drawText("轻/稀疏", left, top + 36f, subTextPaint)
        subTextPaint.textAlign = Paint.Align.RIGHT
        canvas.drawText("高密度核心", left + barW, top + 36f, subTextPaint)
        subTextPaint.textAlign = Paint.Align.CENTER
    }

    private fun heatmapColor(d: Float): Int {
        val t = d.coerceIn(0f, 1f)
        val alpha = (38 + 165 * t * t).toInt().coerceIn(28, 210)
        return when {
            t < 0.45f -> {
                val k = t / 0.45f
                Color.argb(alpha, 0, (180 + 50 * k).toInt(), (255 - 120 * k).toInt())
            }
            t < 0.75f -> {
                val k = (t - 0.45f) / 0.30f
                Color.argb(alpha, (255 * k).toInt(), (230 - 40 * k).toInt(), (135 * (1f - k)).toInt())
            }
            else -> {
                val k = (t - 0.75f) / 0.25f
                Color.argb(alpha, 255, (190 * (1f - k)).toInt(), (95 * k).toInt())
            }
        }
    }
}
