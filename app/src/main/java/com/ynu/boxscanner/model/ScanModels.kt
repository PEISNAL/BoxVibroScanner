package com.ynu.boxscanner.model

/**
 * Box coordinate frame B (right-handed, origin at geometric center of the box):
 *   +X = Right wall,  -X = Left wall       (span: lengthXCm)
 *   +Y = Back wall,   -Y = Front/Cover     (span: widthYCm)
 *   +Z = Top wall,    -Z = Bottom wall     (span: heightZCm)
 */
data class BoxConfig(
    val presetName: String = "标准盲盒 (7.5 × 7.5 × 11 cm)",
    val lengthXCm: Float = 7.5f,
    val widthYCm: Float = 7.5f,
    val heightZCm: Float = 11.0f,
    val emptyBoxMassG: Float = 28.0f,
    val phoneMassG: Float = 205.0f,
    val calibrationScale: Float = 1.0f
) {
    val volumeCm3: Float get() = lengthXCm * widthYCm * heightZCm

    companion object {
        val PRESETS = listOf(
            BoxConfig("标准盲盒 (7.5×7.5×11 cm)", 7.5f, 7.5f, 11.0f, 28f, 205f),
            BoxConfig("大号手办盒 (12×12×16 cm)", 12.0f, 12.0f, 16.0f, 65f, 205f),
            BoxConfig("小型礼盒/首饰盒 (9×9×6 cm)", 9.0f, 9.0f, 6.0f, 32f, 205f),
            BoxConfig("快递瓦楞纸箱 (20×14×10 cm)", 20.0f, 14.0f, 10.0f, 115f, 205f)
        )
    }
}

enum class BoxWall(
    val index: Int,
    val labelCn: String,
    val shortCn: String,
    val axisIndex: Int, // 0=X, 1=Y, 2=Z
    val sign: Int       // -1 or +1
) {
    LEFT_NX(0, "左壁 (-X)", "左", 0, -1),
    RIGHT_PX(1, "右壁 (+X)", "右", 0, +1),
    FRONT_NY(2, "正壁 (-Y)", "正(封面)", 1, -1),
    BACK_PY(3, "背壁 (+Y)", "背", 1, +1),
    BOTTOM_NZ(4, "底壁 (-Z)", "底", 2, -1),
    TOP_PZ(5, "顶壁 (+Z)", "顶", 2, +1)
}

/**
 * 3-step guided orthogonal scan sequence.
 * In all 3 steps, the target box face is rotated to face UP so the phone rests flat on top
 * with its screen facing straight toward the user's eyes, and shaking is always horizontal
 * (orthogonal to gravity so the internal item slides freely without fighting 1g).
 */
enum class ScanStep(
    val stepIndex: Int,
    val title: String,
    val flipInstruction: String,
    val shakeInstruction: String,
    val probedFace: BoxWall,
    val negativeWall: BoxWall,
    val positiveWall: BoxWall,
    val phoneShakeAxis: Int, // 0 = phone X (left-right), 1 = phone Y (forward-back)
    val boxShakeAxis: Int,   // 0 = Box X, 1 = Box Y, 2 = Box Z
    val requiredHitsPerWall: Int = 3
) {
    STEP_1_TOP_X(
        stepIndex = 0,
        title = "第 1/3 步：贴【顶面】· 左右摇晃",
        flipInstruction = "将盒子正立（封面朝向自己，【顶面】朝上），手机屏幕朝上平贴在【顶面】中央",
        shakeInstruction = "保持贴紧顶面，沿屏幕【左右箭头】水平往复摇晃，点亮左壁与右壁",
        probedFace = BoxWall.TOP_PZ,
        negativeWall = BoxWall.LEFT_NX,
        positiveWall = BoxWall.RIGHT_PX,
        phoneShakeAxis = 0,
        boxShakeAxis = 0
    ),
    STEP_2_FRONT_Z(
        stepIndex = 1,
        title = "第 2/3 步：翻贴【正面】· 前后推拉",
        flipInstruction = "将盒子向后仰倒 90° 使【正面(封面)】朝上，手机屏幕朝上平贴在【正面】中央",
        shakeInstruction = "保持贴紧正面，顺着手机长边【前后推拉】水平晃动，点亮底壁与顶壁",
        probedFace = BoxWall.FRONT_NY,
        negativeWall = BoxWall.BOTTOM_NZ,
        positiveWall = BoxWall.TOP_PZ,
        phoneShakeAxis = 1,
        boxShakeAxis = 2
    ),
    STEP_3_RIGHT_Y(
        stepIndex = 2,
        title = "第 3/3 步：侧贴【右面】· 前后推拉",
        flipInstruction = "将盒子从正立向左横倒 90°（封面仍朝自己，【右面】朝上），手机平贴【右面】中央",
        shakeInstruction = "保持贴紧右面，顺着手机长边【前后推拉】水平晃动，点亮正壁与背壁",
        probedFace = BoxWall.RIGHT_PX,
        negativeWall = BoxWall.FRONT_NY,
        positiveWall = BoxWall.BACK_PY,
        phoneShakeAxis = 1,
        boxShakeAxis = 1
    );

    /**
     * Transforms a 3D vector (e.g. acceleration or angular velocity) from Phone frame P
     * into Box frame B using the step's exact right-handed orthogonal rotation (det = +1).
     */
    fun phoneToBox(px: Float, py: Float, pz: Float): FloatArray = when (this) {
        STEP_1_TOP_X -> floatArrayOf(px, py, pz)
        STEP_2_FRONT_Z -> floatArrayOf(px, -pz, py)
        STEP_3_RIGHT_Y -> floatArrayOf(pz, py, -px)
    }
}

enum class StepSubPhase {
    WAIT_POSE_ALIGN,   // Waiting for phone to rest horizontally on the target face
    VIBRO_CHIRP_PROBE, // Firing LRA vibration + 120-7600Hz acoustic chirp sonar
    SHAKE_6WALL,       // Guided horizontal shaking until both opposite walls reach required hits
    STEP_COMPLETE
}

data class ImuSample(
    val timestampNs: Long,
    val ax: Float, // Linear / gravity-compensated acceleration in phone frame (m/s^2)
    val ay: Float,
    val az: Float,
    val gx: Float, // Raw gyroscope angular velocity in phone frame (rad/s)
    val gy: Float,
    val gz: Float,
    val rawAx: Float, // Raw accelerometer including gravity (m/s^2)
    val rawAy: Float,
    val rawAz: Float
)

data class AudioFrameFeature(
    val timestampNs: Long,
    val rmsEnergy: Float,
    val peakAmplitude: Float,
    val spectralCentroidHz: Float,
    val spectralFlatness: Float,
    val highFreqRatio: Float
)

data class VibroAcousticProbeResult(
    val face: BoxWall,
    val lraRmsAccelMps2: Float,        // Mechanical admittance response under LRA excitation
    val resonantPeakHz: Float,         // Primary cavity/panel resonance frequency
    val decayTimeMs: Float,            // Impulse response RT20/decay time
    val spectralBands16: FloatArray    // 16-band log-frequency transfer spectrum (dB normalized)
)

data class WallImpactEvent(
    val wall: BoxWall,
    val timestampNs: Long,
    val recoilDeltaVMps: Float,        // High-pass IMU shock velocity jump (m/s)
    val preImpactRelSpeedMps: Float,   // Estimated pre-collision relative velocity (m/s)
    val boxGyroImpulseRadPerS: FloatArray, // 3D angular velocity kick in Box frame (rad/s)
    val acousticPeak: Float,
    val spectralCentroidHz: Float,
    val pulseDurationMs: Float,
    val hasSecondarySlap: Boolean,
    val secondarySlapDelayMs: Float
)

data class StepCaptureData(
    val step: ScanStep,
    val imuSamplingRateHz: Float,
    val imuSamples: List<ImuSample>,
    val audioFeatures: List<AudioFrameFeature>,
    val vibroProbe: VibroAcousticProbeResult
)

enum class ShapeCategory(val labelCn: String, val descriptionCn: String) {
    SPHERE("球体 / 类球体", "三轴均易滚动，六面均为点接触脆性撞击，长宽高包络接近等轴"),
    CYLINDER("圆柱体 / 柱状物", "单轴或双轴呈曲面滚动特征，端面轴呈平拍滑移特征"),
    CUBOID("长方体 / 规则块状", "三轴均需突破静摩擦角才起滑，六面撞击具空气膜阻尼平拍特征"),
    ASYMMETRIC_FIGURINE("不对称异形体 / 手办摆件", "重心显著偏心，对立面碰撞面积/硬度不对称，伴随次级旋转拍击"),
    MULTI_PART("多组件 / 散装多件", "单次往复摇晃内出现多次异步子碰撞脉冲，内部含多个独立活动体"),
    SOFT_FILLED("满填软体 / 缓冲包裹", "自由滑移间隙极小，声振腔体阻尼高，碰撞频谱偏低频闷响")
}

enum class MaterialCategory(val labelCn: String) {
    HARD_RIGID("硬质高弹 (硬塑 / 金属 / 玻璃)"),
    SEMI_RIGID("中等硬度 (PVC手办 / 厚纸盒 / 树脂)"),
    SOFT_DAMPED("软质高阻尼 (毛绒 / 硅胶 / 泡棉包裹)"),
    HOLLOW_LIGHT("轻质薄壳 / 空心结构")
}

data class TomographyResult(
    val boxConfig: BoxConfig,
    val estimatedMassG: Float,
    val massRangeG: Pair<Float, Float>,
    val objectDimCm: FloatArray,        // [dx, dy, dz] inferred bounding dimensions in cm
    val clearanceCm: FloatArray,        // [gapX, gapY, gapZ] free travel clearance in cm
    val centerOfMassCm: FloatArray,     // [cx, cy, cz] relative to box center in cm
    val comNormalized: FloatArray,      // [nx, ny, nz] in [-1, +1]
    val cavityFillRatio: Float,         // [0, 1] estimated internal volume occupancy
    val shapeCategory: ShapeCategory,
    val shapeConfidence: Float,
    val shapeScores: Map<ShapeCategory, Float>,
    val materialCategory: MaterialCategory,
    val restitutionCoeff: Float,
    val symmetryAxis: Int,              // Primary axis (0=X, 1=Y, 2=Z) for cylinder/figurine orientation
    val wallImpactCounts: Map<BoxWall, Int>,
    val wallHardnessHz: Map<BoxWall, Float>,
    val wallImpulseStrength: Map<BoxWall, Float>,
    val voxelGridSize: Int = 10,
    val voxelDensity: FloatArray,       // 10x10x10 flattened [z*100 + y*10 + x] normalized in [0, 1]
    val fingerprint48D: FloatArray,     // 48D rotation-canonicalized multimodal fingerprint
    val physicsSummaryNotes: List<String>
)

data class FingerprintEntry(
    val id: String,
    val name: String,
    val seriesTag: String,
    val knownMassG: Float?,
    val shapeLabel: String,
    val sampleCount: Int,
    val centroid48D: FloatArray,
    val createdAtEpochMs: Long
)

data class FingerprintMatch(
    val entry: FingerprintEntry,
    val similarityPercent: Float,
    val massDiffG: Float?,
    val featureDistance: Float
)
