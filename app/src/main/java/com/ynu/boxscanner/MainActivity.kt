package com.ynu.boxscanner

import android.Manifest
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.pm.PackageManager
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.os.Bundle
import android.text.InputType
import android.util.TypedValue
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.widget.AdapterView
import android.widget.ArrayAdapter
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.ScrollView
import android.widget.Spinner
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import androidx.lifecycle.lifecycleScope
import com.ynu.boxscanner.fingerprint.FingerprintRepository
import com.ynu.boxscanner.model.BoxConfig
import com.ynu.boxscanner.model.BoxWall
import com.ynu.boxscanner.model.ScanStep
import com.ynu.boxscanner.model.ShapeCategory
import com.ynu.boxscanner.model.StepCaptureData
import com.ynu.boxscanner.model.StepSubPhase
import com.ynu.boxscanner.model.TomographyResult
import com.ynu.boxscanner.physics.TomographySolver
import com.ynu.boxscanner.sensor.HardwareProbeController
import com.ynu.boxscanner.sensor.SyntheticSandboxGenerator
import com.ynu.boxscanner.ui.Box3DView
import com.ynu.boxscanner.ui.WaveformHudView
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.io.File

class MainActivity : AppCompatActivity(), HardwareProbeController.Listener {

    private enum class ScreenPage { HOME_SETUP, GUIDED_SCAN, RESULT_REPORT, LIBRARY }

    private lateinit var rootStack: FrameLayout
    private lateinit var homePage: View
    private lateinit var scanPage: View
    private lateinit var resultPage: View
    private lateinit var libraryPage: View

    // Configuration & storage
    private var boxConfig = BoxConfig()
    private lateinit var probeController: HardwareProbeController
    private lateinit var fingerprintRepo: FingerprintRepository
    private val prefs by lazy { getSharedPreferences("box_scanner_prefs", Context.MODE_PRIVATE) }

    // Home inputs
    private lateinit var editLenX: EditText
    private lateinit var editWidY: EditText
    private lateinit var editHeiZ: EditText
    private lateinit var editBoxMass: EditText
    private lateinit var editPhoneMass: EditText
    private lateinit var tvCalibBadge: TextView

    // Guided scan widgets
    private lateinit var scan3DView: Box3DView
    private lateinit var waveformView: WaveformHudView
    private lateinit var tvStepBadge: TextView
    private lateinit var tvPhaseInstruction: TextView
    private lateinit var tvWallCounters: TextView
    private lateinit var progressAlign: ProgressBar
    private lateinit var btnForceStepDone: Button

    // Result widgets
    private lateinit var result3DView: Box3DView
    private lateinit var tvResultHeroMass: TextView
    private lateinit var tvResultHeroShape: TextView
    private lateinit var tvResultDimAndCom: TextView
    private lateinit var llTopMatchesContainer: LinearLayout
    private lateinit var llPhysicsNotesContainer: LinearLayout

    // Library widgets
    private lateinit var llLibraryList: LinearLayout
    private lateinit var tvLibrarySummary: TextView

    // Active scan session state
    private val capturedSteps = ArrayList<StepCaptureData>(3)
    private var activeStepIndex = 0
    private var latestResult: TomographyResult? = null

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val savedCalib = prefs.getFloat("calibration_scale", 1.0f)
        boxConfig = boxConfig.copy(calibrationScale = savedCalib)

        fingerprintRepo = FingerprintRepository(File(filesDir, "fingerprints_v1.json"))
        probeController = HardwareProbeController(this, lifecycleScope).also {
            it.listener = this
        }

        rootStack = FrameLayout(this).apply {
            setBackgroundColor(Color.parseColor("#070B14"))
        }

        homePage = buildHomeSetupPage()
        scanPage = buildGuidedScanPage()
        resultPage = buildResultReportPage()
        libraryPage = buildLibraryPage()

        rootStack.addView(homePage)
        rootStack.addView(scanPage)
        rootStack.addView(resultPage)
        rootStack.addView(libraryPage)
        setContentView(rootStack)

        switchPage(ScreenPage.HOME_SETUP)
    }

    override fun onDestroy() {
        probeController.stop()
        super.onDestroy()
    }

    private fun switchPage(page: ScreenPage) {
        if (page != ScreenPage.GUIDED_SCAN) {
            probeController.stop()
        }
        homePage.visibility = if (page == ScreenPage.HOME_SETUP) View.VISIBLE else View.GONE
        scanPage.visibility = if (page == ScreenPage.GUIDED_SCAN) View.VISIBLE else View.GONE
        resultPage.visibility = if (page == ScreenPage.RESULT_REPORT) View.VISIBLE else View.GONE
        libraryPage.visibility = if (page == ScreenPage.LIBRARY) View.VISIBLE else View.GONE

        if (page == ScreenPage.HOME_SETUP) {
            updateCalibBadge()
        } else if (page == ScreenPage.LIBRARY) {
            refreshLibraryList()
        }
    }

    // ======================== PAGE 1: HOME & BOX SETUP ========================

    private fun buildHomeSetupPage(): View {
        val scroll = ScrollView(this).apply { isFillViewport = true }
        val col = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(20), dp(24), dp(20), dp(28))
        }

        val title = TextView(this).apply {
            text = "盒内声振层析仪"
            setTextColor(Color.parseColor("#F0F5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 26f)
            setTypeface(typeface, Typeface.BOLD)
        }
        val subtitle = TextView(this).apply {
            text = "三步翻转贴盒 · 六面碰撞力矩反演 · 48kHz 声振指纹图鉴"
            setTextColor(Color.parseColor("#00E5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            setPadding(0, dp(4), 0, dp(16))
        }
        col.addView(title)
        col.addView(subtitle)

        // Box Dimensions Card
        val cardBox = createCardLayout()
        cardBox.addView(sectionHeader("1. 外盒尺寸与质量参数"))

        val presetSpinner = Spinner(this).apply {
            background = roundedBg("#17223B", "#2B3C63", 10)
            setPadding(dp(10), dp(8), dp(10), dp(8))
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                BoxConfig.PRESETS.map { it.presetName }
            )
        }
        cardBox.addView(presetSpinner, LinearLayout.LayoutParams(MATCH, WRAP).apply {
            bottomMargin = dp(12)
        })

        val dimRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        editLenX = createLabeledNumberInput(dimRow, "左右宽 X(cm)", boxConfig.lengthXCm)
        editWidY = createLabeledNumberInput(dimRow, "前后深 Y(cm)", boxConfig.widthYCm)
        editHeiZ = createLabeledNumberInput(dimRow, "上下高 Z(cm)", boxConfig.heightZCm)
        cardBox.addView(dimRow)

        val massRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(0, dp(10), 0, 0)
        }
        editBoxMass = createLabeledNumberInput(massRow, "空盒重(g)", boxConfig.emptyBoxMassG)
        editPhoneMass = createLabeledNumberInput(massRow, "手机重(g)", boxConfig.phoneMassG)
        cardBox.addView(massRow)

        tvCalibBadge = TextView(this).apply {
            setTextColor(Color.parseColor("#94A3B8"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 12f)
            setPadding(0, dp(10), 0, 0)
        }
        cardBox.addView(tvCalibBadge)

        presetSpinner.onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
            override fun onItemSelected(parent: AdapterView<*>?, view: View?, pos: Int, id: Long) {
                val p = BoxConfig.PRESETS[pos]
                editLenX.setText(p.lengthXCm.toString())
                editWidY.setText(p.widthYCm.toString())
                editHeiZ.setText(p.heightZCm.toString())
                editBoxMass.setText(p.emptyBoxMassG.toString())
                editPhoneMass.setText(p.phoneMassG.toString())
            }
            override fun onNothingSelected(parent: AdapterView<*>?) = Unit
        }
        col.addView(cardBox, LinearLayout.LayoutParams(MATCH, WRAP).apply { bottomMargin = dp(16) })

        // How it works 3-step summary card
        val cardHow = createCardLayout()
        cardHow.addView(sectionHeader("2. 三步碰满六面扫描法 (全程屏幕朝上)"))
        val stepsDesc = TextView(this).apply {
            text = "① 正立贴【顶面】→ 左右水平摇晃（测顶面声振 + 撞击左/右壁）\n" +
                "② 仰翻贴【正面】→ 前后水平推拉（测正面声振 + 撞击顶/底壁）\n" +
                "③ 侧翻贴【右面】→ 前后水平推拉（测右面声振 + 撞击正/背壁）\n" +
                "提示：以盒子【封面】作为正面基准，跟随 3D 翻转动画操作即可。"
            setTextColor(Color.parseColor("#CBD5E1"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            setLineSpacing(dp(3).toFloat(), 1f)
        }
        cardHow.addView(stepsDesc)
        col.addView(cardHow, LinearLayout.LayoutParams(MATCH, WRAP).apply { bottomMargin = dp(18) })

        // Primary Start Button
        val btnStartReal = createStyledButton(
            text = "开始真实贴盒 3D 扫描",
            bgHex = "#00B8D4",
            textHex = "#041019"
        ) {
            readBoxInputs()
            checkAudioPermissionAndStartScan()
        }
        col.addView(btnStartReal, LinearLayout.LayoutParams(MATCH, dp(54)).apply { bottomMargin = dp(12) })

        // Fingerprint Library Button
        val btnOpenLib = createStyledButton(
            text = "样本指纹图鉴库 (盲盒/已知物品管理)",
            bgHex = "#1E293B",
            textHex = "#00E5FF",
            strokeHex = "#00E5FF"
        ) {
            switchPage(ScreenPage.LIBRARY)
        }
        col.addView(btnOpenLib, LinearLayout.LayoutParams(MATCH, dp(48)).apply { bottomMargin = dp(12) })

        // Physics Sandbox Demo Button
        val btnSandbox = createStyledButton(
            text = "物理沙盒仿真体验 (免实物测试六面反演算法)",
            bgHex = "#172033",
            textHex = "#B388FF",
            strokeHex = "#7C4DFF"
        ) {
            readBoxInputs()
            showSandboxPickerDialog()
        }
        col.addView(btnSandbox, LinearLayout.LayoutParams(MATCH, dp(48)))

        scroll.addView(col)
        return scroll
    }

    private fun updateCalibBadge() {
        val libCount = fingerprintRepo.getAllEntries().size
        tvCalibBadge.text = "当前克重校准系数: ×%.2f  |  图鉴库已存样本: %d 款".format(
            boxConfig.calibrationScale,
            libCount
        )
    }

    private fun readBoxInputs() {
        val lx = editLenX.text.toString().toFloatOrNull()?.coerceIn(2f, 80f) ?: 7.5f
        val ly = editWidY.text.toString().toFloatOrNull()?.coerceIn(2f, 80f) ?: 7.5f
        val lz = editHeiZ.text.toString().toFloatOrNull()?.coerceIn(2f, 80f) ?: 11.0f
        val bm = editBoxMass.text.toString().toFloatOrNull()?.coerceIn(2f, 1000f) ?: 28f
        val pm = editPhoneMass.text.toString().toFloatOrNull()?.coerceIn(100f, 400f) ?: 205f
        boxConfig = boxConfig.copy(
            lengthXCm = lx,
            widthYCm = ly,
            heightZCm = lz,
            emptyBoxMassG = bm,
            phoneMassG = pm
        )
    }

    // ======================== PAGE 2: 3-STEP ANIMATED GUIDED SCAN ========================

    private fun buildGuidedScanPage(): View {
        val col = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(16), dp(18), dp(16), dp(16))
        }

        // Top Bar
        val topRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        tvStepBadge = TextView(this).apply {
            text = "第 1/3 步"
            setTextColor(Color.parseColor("#00E5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 18f)
            setTypeface(typeface, Typeface.BOLD)
            layoutParams = LinearLayout.LayoutParams(0, WRAP, 1f)
        }
        val btnCancel = createStyledButton("退出", "#1E293B", "#94A3B8") {
            switchPage(ScreenPage.HOME_SETUP)
        }
        topRow.addView(tvStepBadge)
        topRow.addView(btnCancel, LinearLayout.LayoutParams(dp(74), dp(38)))
        col.addView(topRow)

        // Instruction Banner
        val bannerCard = createCardLayout().apply {
            setPadding(dp(14), dp(10), dp(14), dp(10))
        }
        tvPhaseInstruction = TextView(this).apply {
            text = ""
            setTextColor(Color.parseColor("#F8FAFC"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 14f)
            setLineSpacing(dp(2).toFloat(), 1f)
        }
        progressAlign = ProgressBar(this, null, android.R.attr.progressBarStyleHorizontal).apply {
            max = 100
            progress = 0
            setPadding(0, dp(6), 0, dp(2))
        }
        tvWallCounters = TextView(this).apply {
            text = "等待手机平贴至高亮目标面…"
            setTextColor(Color.parseColor("#FFB300"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            setTypeface(typeface, Typeface.BOLD)
        }
        bannerCard.addView(tvPhaseInstruction)
        bannerCard.addView(progressAlign)
        bannerCard.addView(tvWallCounters)
        col.addView(bannerCard, LinearLayout.LayoutParams(MATCH, WRAP).apply {
            topMargin = dp(10)
            bottomMargin = dp(8)
        })

        // Big 3D Interactive Animated Box Stage
        scan3DView = Box3DView(this).apply {
            mode = Box3DView.Mode.GUIDANCE
            background = roundedBg("#0B1120", "#1E2D4A", 16)
        }
        col.addView(scan3DView, LinearLayout.LayoutParams(MATCH, 0, 1f).apply {
            bottomMargin = dp(8)
        })

        // Dual Oscilloscope HUD
        waveformView = WaveformHudView(this)
        col.addView(waveformView, LinearLayout.LayoutParams(MATCH, dp(78)).apply {
            bottomMargin = dp(10)
        })

        // Manual step completion button (useful for tightly filled soft boxes that don't rattle)
        btnForceStepDone = createStyledButton(
            text = "内部满填无碰撞？直接完成本面并进入下一步 →",
            bgHex = "#1A263E",
            textHex = "#CBD5E1",
            strokeHex = "#334155"
        ) {
            probeController.forceCompleteCurrentStep()
        }
        col.addView(btnForceStepDone, LinearLayout.LayoutParams(MATCH, dp(44)))

        return col
    }

    private fun checkAudioPermissionAndStartScan() {
        val granted = ContextCompat.checkSelfPermission(
            this,
            Manifest.permission.RECORD_AUDIO
        ) == PackageManager.PERMISSION_GRANTED
        if (!granted) {
            ActivityCompat.requestPermissions(
                this,
                arrayOf(Manifest.permission.RECORD_AUDIO),
                1001
            )
        } else {
            beginThreeStepGuidedScan()
        }
    }

    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<out String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == 1001) {
            if (grantResults.isNotEmpty() && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                beginThreeStepGuidedScan()
            } else {
                Toast.makeText(this, "需要麦克风权限以捕捉盒壁碰撞声与声呐共振！", Toast.LENGTH_LONG).show()
            }
        }
    }

    private fun beginThreeStepGuidedScan() {
        capturedSteps.clear()
        activeStepIndex = 0
        scan3DView.boxConfig = boxConfig
        scan3DView.mode = Box3DView.Mode.GUIDANCE
        waveformView.clear()
        switchPage(ScreenPage.GUIDED_SCAN)
        launchStep(0, resetWalls = true)
    }

    private fun launchStep(index: Int, resetWalls: Boolean) {
        val step = ScanStep.entries[index]
        tvStepBadge.text = step.title
        tvPhaseInstruction.text = step.flipInstruction
        progressAlign.progress = 0
        tvWallCounters.text = "请按 3D 动画将【${step.probedFace.shortCn}】翻至朝上，平贴手机保持水平"
        tvWallCounters.setTextColor(Color.parseColor("#00E5FF"))
        scan3DView.setGuidanceStep(step, StepSubPhase.WAIT_POSE_ALIGN, resetAllWalls = resetWalls)
        probeController.startStep(step)
    }

    override fun onLiveTelemetry(
        imuHz: Float,
        tiltErrorDeg: Float,
        alignProgress: Float,
        shakeAccelMps2: Float,
        shockAccelMps2: Float,
        micPeak: Float,
        phoneRollDeg: Float,
        phonePitchDeg: Float
    ) {
        runOnUiThread {
            progressAlign.progress = (alignProgress * 100).toInt()
            scan3DView.updateLivePose(alignProgress, phoneRollDeg, phonePitchDeg)
            waveformView.pushSample(shakeAccelMps2 + shockAccelMps2, micPeak, imuHz)
        }
    }

    override fun onSubPhaseChanged(step: ScanStep, subPhase: StepSubPhase, statusText: String) {
        runOnUiThread {
            tvPhaseInstruction.text = statusText
            scan3DView.setGuidanceStep(step, subPhase, resetAllWalls = false)
            when (subPhase) {
                StepSubPhase.WAIT_POSE_ALIGN -> {
                    tvWallCounters.text = "水平贴合对齐中… (保持手机平放静止 0.7 秒自动触发)"
                    tvWallCounters.setTextColor(Color.parseColor("#00E5FF"))
                }
                StepSubPhase.VIBRO_CHIRP_PROBE -> {
                    tvWallCounters.text = "声振耦合探测中：线性马达 + 130~7400Hz 扫频声呐…"
                    tvWallCounters.setTextColor(Color.parseColor("#B388FF"))
                }
                StepSubPhase.SHAKE_6WALL -> {
                    tvWallCounters.text = "${step.negativeWall.labelCn}: 0/${step.requiredHitsPerWall}   |   " +
                        "${step.positiveWall.labelCn}: 0/${step.requiredHitsPerWall}"
                    tvWallCounters.setTextColor(Color.parseColor("#FFB300"))
                }
                StepSubPhase.STEP_COMPLETE -> {
                    scan3DView.markStepWallsComplete(step)
                    tvWallCounters.text = "本步两壁已点亮完成 ✓"
                    tvWallCounters.setTextColor(Color.parseColor("#00E676"))
                }
            }
        }
    }

    override fun onLiveWallHit(wall: BoxWall, negHits: Int, posHits: Int, intensity: Float) {
        runOnUiThread {
            val step = ScanStep.entries[activeStepIndex]
            scan3DView.notifyWallHit(wall, negHits, posHits, step.requiredHitsPerWall)
            tvWallCounters.text = "${step.negativeWall.labelCn}: $negHits/${step.requiredHitsPerWall}   |   " +
                "${step.positiveWall.labelCn}: $posHits/${step.requiredHitsPerWall}"
        }
    }

    override fun onStepFinished(data: StepCaptureData) {
        runOnUiThread {
            capturedSteps.add(data)
            if (activeStepIndex < 2) {
                activeStepIndex++
                Toast.makeText(
                    this,
                    "第 $activeStepIndex 步完成！请按 3D 动画翻转盒子进入下一步",
                    Toast.LENGTH_SHORT
                ).show()
                launchStep(activeStepIndex, resetWalls = false)
            } else {
                solveAndDisplayTomography(capturedSteps.toList())
            }
        }
    }

    // ======================== PAGE 3: 3D TOMOGRAPHY RESULT & MATCHING ========================

    private fun buildResultReportPage(): View {
        val scroll = ScrollView(this).apply { isFillViewport = true }
        val col = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(16), dp(18), dp(16), dp(26))
        }

        val topBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val title = TextView(this).apply {
            text = "三维质量分布与形状层析报告"
            setTextColor(Color.parseColor("#F0F5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 20f)
            setTypeface(typeface, Typeface.BOLD)
            layoutParams = LinearLayout.LayoutParams(0, WRAP, 1f)
        }
        val btnBack = createStyledButton("返回首页", "#1E293B", "#00E5FF") {
            switchPage(ScreenPage.HOME_SETUP)
        }
        topBar.addView(title)
        topBar.addView(btnBack, LinearLayout.LayoutParams(dp(92), dp(38)))
        col.addView(topBar, LinearLayout.LayoutParams(MATCH, WRAP).apply { bottomMargin = dp(10) })

        // 3D Rotatable Volumetric Weight Heatmap View
        result3DView = Box3DView(this).apply {
            mode = Box3DView.Mode.RESULT_TOMOGRAPHY
            background = roundedBg("#0A1020", "#1E3A5F", 16)
        }
        col.addView(result3DView, LinearLayout.LayoutParams(MATCH, dp(310)).apply {
            bottomMargin = dp(12)
        })

        // Key Physical Metrics Card
        val metricsCard = createCardLayout()
        tvResultHeroMass = TextView(this).apply {
            setTextColor(Color.parseColor("#00E676"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 22f)
            setTypeface(typeface, Typeface.BOLD)
        }
        tvResultHeroShape = TextView(this).apply {
            setTextColor(Color.parseColor("#00E5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 15f)
            setTypeface(typeface, Typeface.BOLD)
            setPadding(0, dp(4), 0, dp(6))
        }
        tvResultDimAndCom = TextView(this).apply {
            setTextColor(Color.parseColor("#E2E8F0"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13.5f)
            setLineSpacing(dp(3).toFloat(), 1f)
        }
        metricsCard.addView(tvResultHeroMass)
        metricsCard.addView(tvResultHeroShape)
        metricsCard.addView(tvResultDimAndCom)
        col.addView(metricsCard, LinearLayout.LayoutParams(MATCH, WRAP).apply { bottomMargin = dp(12) })

        // Fingerprint Library Top-K Match Card
        val matchCard = createCardLayout()
        matchCard.addView(sectionHeader("样本指纹图鉴匹配结果"))
        llTopMatchesContainer = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        matchCard.addView(llTopMatchesContainer)

        val actionRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(0, dp(10), 0, 0)
        }
        val btnSaveFingerprint = createStyledButton(
            text = "+ 录入图鉴 / 校准真值克重",
            bgHex = "#7C4DFF",
            textHex = "#FFFFFF"
        ) {
            latestResult?.let { showSaveFingerprintDialog(it) }
        }
        val btnRescan = createStyledButton(
            text = "再来一盒",
            bgHex = "#00B8D4",
            textHex = "#041019"
        ) {
            checkAudioPermissionAndStartScan()
        }
        actionRow.addView(btnSaveFingerprint, LinearLayout.LayoutParams(0, dp(46), 1.35f).apply {
            rightMargin = dp(8)
        })
        actionRow.addView(btnRescan, LinearLayout.LayoutParams(0, dp(46), 0.85f))
        matchCard.addView(actionRow)
        col.addView(matchCard, LinearLayout.LayoutParams(MATCH, WRAP).apply { bottomMargin = dp(12) })

        // Physics Diagnostic Notes Card
        val notesCard = createCardLayout()
        notesCard.addView(sectionHeader("六面物理反演依据"))
        llPhysicsNotesContainer = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        notesCard.addView(llPhysicsNotesContainer)
        col.addView(notesCard, LinearLayout.LayoutParams(MATCH, WRAP))

        scroll.addView(col)
        return scroll
    }

    private fun solveAndDisplayTomography(steps: List<StepCaptureData>) {
        lifecycleScope.launch(Dispatchers.Default) {
            val solved = TomographySolver.solve(boxConfig, steps)
            withContext(Dispatchers.Main) {
                renderTomographyResult(solved)
            }
        }
    }

    private fun renderTomographyResult(res: TomographyResult) {
        latestResult = res
        result3DView.boxConfig = res.boxConfig
        result3DView.mode = Box3DView.Mode.RESULT_TOMOGRAPHY
        result3DView.tomographyResult = res

        tvResultHeroMass.text = "估算物品质量: %.1f g  (区间 %.0f ~ %.0f g)".format(
            res.estimatedMassG,
            res.massRangeG.first,
            res.massRangeG.second
        )
        tvResultHeroShape.text = "推断形态: ${res.shapeCategory.labelCn}  (置信度 ${(res.shapeConfidence * 100).toInt()}%)"

        val comDesc = "X=%+.1f cm, Y=%+.1f cm, Z=%+.1f cm".format(
            res.centerOfMassCm[0], res.centerOfMassCm[1], res.centerOfMassCm[2]
        )
        tvResultDimAndCom.text =
            "• 推断三维尺寸包络: %.1f × %.1f × %.1f cm  (占盒填充率 ${(res.cavityFillRatio * 100).toInt()}%)\n"
                .format(res.objectDimCm[0], res.objectDimCm[1], res.objectDimCm[2]) +
            "• 三维重心偏置 (相对中心): $comDesc\n" +
            "• 材质声学刚度: ${res.materialCategory.labelCn} (恢复系数 e≈%.2f)\n".format(res.restitutionCoeff) +
            "• 形态特征说明: ${res.shapeCategory.descriptionCn}"

        // Populate Fingerprint Matches
        llTopMatchesContainer.removeAllViews()
        val matches = fingerprintRepo.matchTopK(res, topK = 3)
        if (matches.isEmpty()) {
            val emptyTv = TextView(this).apply {
                text = "图鉴库暂无样本。点击下方【+ 录入图鉴】即可保存当前物品的 48 维声振与碰撞指纹，用于后续盲盒/同系列秒级比对！"
                setTextColor(Color.parseColor("#94A3B8"))
                setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            }
            llTopMatchesContainer.addView(emptyTv)
        } else {
            matches.forEachIndexed { idx, m ->
                val badgeColor = when {
                    m.similarityPercent >= 82f -> "#00E676"
                    m.similarityPercent >= 65f -> "#FFB300"
                    else -> "#94A3B8"
                }
                val row = TextView(this).apply {
                    val massTag = m.entry.knownMassG?.let { " | 标称 %.0fg".format(it) } ?: ""
                    text = "TOP ${idx + 1}  【${m.entry.seriesTag} · ${m.entry.name}】  匹配度 %.1f%%%s (采样×%d)"
                        .format(m.similarityPercent, massTag, m.entry.sampleCount)
                    setTextColor(Color.parseColor(badgeColor))
                    setTextSize(TypedValue.COMPLEX_UNIT_SP, if (idx == 0) 14.5f else 13f)
                    if (idx == 0) setTypeface(typeface, Typeface.BOLD)
                    setPadding(0, dp(4), 0, dp(4))
                }
                llTopMatchesContainer.addView(row)
            }
        }

        // Populate Physics Notes
        llPhysicsNotesContainer.removeAllViews()
        for (note in res.physicsSummaryNotes) {
            val tv = TextView(this).apply {
                text = "▸ $note"
                setTextColor(Color.parseColor("#CBD5E1"))
                setTextSize(TypedValue.COMPLEX_UNIT_SP, 12.5f)
                setPadding(0, dp(3), 0, dp(3))
            }
            llPhysicsNotesContainer.addView(tv)
        }

        switchPage(ScreenPage.RESULT_REPORT)
    }

    private fun showSaveFingerprintDialog(res: TomographyResult) {
        val layout = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(20), dp(12), dp(20), dp(4))
        }
        val inputSeries = EditText(this).apply {
            hint = "系列名称 (例如：太空喵盲盒第一弹)"
            setText("默认盲盒系列")
        }
        val inputName = EditText(this).apply {
            hint = "款式/物品名称 (例如：隐藏款-宇航员)"
        }
        val inputTrueMass = EditText(this).apply {
            hint = "可选：电子秤真实净重(g)，填入手机将自动校准克重！"
            inputType = InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL
        }
        layout.addView(inputSeries)
        layout.addView(inputName)
        layout.addView(inputTrueMass)

        AlertDialog.Builder(this)
            .setTitle("保存 48 维声振指纹 & 校准克重")
            .setMessage("若填写同名款式，系统会自动融合多次测量的平均指纹以提升后续识别率。")
            .setView(layout)
            .setPositiveButton("保存") { _, _ ->
                val name = inputName.text.toString().trim().ifEmpty {
                    "${res.shapeCategory.labelCn.substringBefore(" ")}_样本"
                }
                val series = inputSeries.text.toString().trim().ifEmpty { "默认系列" }
                val knownMass = inputTrueMass.text.toString().toFloatOrNull()

                if (knownMass != null && knownMass > 2f) {
                    val newScale = FingerprintRepository.computeCalibratedScale(
                        oldScale = boxConfig.calibrationScale,
                        currentEstimatedMassG = res.estimatedMassG,
                        knownTrueMassG = knownMass
                    )
                    boxConfig = boxConfig.copy(calibrationScale = newScale)
                    prefs.edit().putFloat("calibration_scale", newScale).apply()
                }

                val saved = fingerprintRepo.recordOrMergeSample(name, series, knownMass, res)
                Toast.makeText(
                    this,
                    "已存入【${saved.seriesTag} · ${saved.name}】(累计采样 ${saved.sampleCount} 次)",
                    Toast.LENGTH_LONG
                ).show()
                renderTomographyResult(
                    if (knownMass != null && knownMass > 2f) {
                        res.copy(estimatedMassG = knownMass)
                    } else res
                )
            }
            .setNegativeButton("取消", null)
            .show()
    }

    // ======================== PAGE 4: SAMPLE FINGERPRINT LIBRARY ========================

    private fun buildLibraryPage(): View {
        val scroll = ScrollView(this).apply { isFillViewport = true }
        val col = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(18), dp(20), dp(18), dp(24))
        }

        val topRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val title = TextView(this).apply {
            text = "多模态样本指纹图鉴库"
            setTextColor(Color.parseColor("#F0F5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 21f)
            setTypeface(typeface, Typeface.BOLD)
            layoutParams = LinearLayout.LayoutParams(0, WRAP, 1f)
        }
        val btnHome = createStyledButton("返回", "#1E293B", "#00E5FF") {
            switchPage(ScreenPage.HOME_SETUP)
        }
        topRow.addView(title)
        topRow.addView(btnHome, LinearLayout.LayoutParams(dp(76), dp(38)))
        col.addView(topRow)

        tvLibrarySummary = TextView(this).apply {
            setTextColor(Color.parseColor("#94A3B8"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13f)
            setPadding(0, dp(8), 0, dp(12))
        }
        col.addView(tvLibrarySummary)

        val ioRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
        }
        val btnExport = createStyledButton("复制导出 JSON", "#17223B", "#00E5FF", "#2B3C63") {
            val json = fingerprintRepo.exportJsonString()
            val cm = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            cm.setPrimaryClip(ClipData.newPlainText("BoxScannerFingerprints", json))
            Toast.makeText(this, "已复制指纹库 JSON 到剪贴板！", Toast.LENGTH_SHORT).show()
        }
        val btnImport = createStyledButton("粘贴导入 JSON", "#17223B", "#B388FF", "#2B3C63") {
            showImportJsonDialog()
        }
        val btnResetCalib = createStyledButton("重置克重校准", "#17223B", "#FFB300", "#2B3C63") {
            boxConfig = boxConfig.copy(calibrationScale = 1.0f)
            prefs.edit().putFloat("calibration_scale", 1.0f).apply()
            Toast.makeText(this, "克重校准系数已恢复为 ×1.00", Toast.LENGTH_SHORT).show()
            refreshLibraryList()
        }
        ioRow.addView(btnExport, LinearLayout.LayoutParams(0, dp(40), 1f).apply { rightMargin = dp(6) })
        ioRow.addView(btnImport, LinearLayout.LayoutParams(0, dp(40), 1f).apply { rightMargin = dp(6) })
        ioRow.addView(btnResetCalib, LinearLayout.LayoutParams(0, dp(40), 1f))
        col.addView(ioRow, LinearLayout.LayoutParams(MATCH, WRAP).apply { bottomMargin = dp(14) })

        llLibraryList = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL }
        col.addView(llLibraryList)

        scroll.addView(col)
        return scroll
    }

    private fun refreshLibraryList() {
        llLibraryList.removeAllViews()
        val items = fingerprintRepo.getAllEntries()
        tvLibrarySummary.text = "共收录 ${items.size} 款物品指纹 (同一款式多次扫描录入可自动求均值提升准确率；支持旋转不变匹配)"

        if (items.isEmpty()) {
            val emptyCard = createCardLayout()
            emptyCard.addView(TextView(this).apply {
                text = "暂无已保存样本。\n先完成一次真实贴盒扫描（或沙盒仿真），在结果页点击【+ 录入图鉴】即可建立你的专属盲盒/物品指纹库。"
                setTextColor(Color.parseColor("#94A3B8"))
                setTextSize(TypedValue.COMPLEX_UNIT_SP, 13.5f)
            })
            llLibraryList.addView(emptyCard)
            return
        }

        for (item in items) {
            val card = createCardLayout()
            val row = LinearLayout(this).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
            }
            val info = TextView(this).apply {
                val massStr = item.knownMassG?.let { "真值 %.1f g".format(it) } ?: "未标定真值重"
                text = "【${item.seriesTag}】${item.name}\n形态: ${item.shapeLabel}  |  $massStr  |  累计采样 ×${item.sampleCount}"
                setTextColor(Color.parseColor("#E2E8F0"))
                setTextSize(TypedValue.COMPLEX_UNIT_SP, 13.5f)
                setLineSpacing(dp(2).toFloat(), 1f)
                layoutParams = LinearLayout.LayoutParams(0, WRAP, 1f)
            }
            val btnDel = createStyledButton("删除", "#2A1525", "#FF5252") {
                fingerprintRepo.deleteEntry(item.id)
                refreshLibraryList()
            }
            row.addView(info)
            row.addView(btnDel, LinearLayout.LayoutParams(dp(64), dp(36)))
            card.addView(row)
            llLibraryList.addView(card, LinearLayout.LayoutParams(MATCH, WRAP).apply {
                bottomMargin = dp(10)
            })
        }
    }

    private fun showImportJsonDialog() {
        val input = EditText(this).apply {
            hint = "在此粘贴导出的 JSON 数组…"
            minLines = 4
        }
        AlertDialog.Builder(this)
            .setTitle("导入样本指纹 JSON")
            .setView(input)
            .setPositiveButton("导入") { _, _ ->
                try {
                    val count = fingerprintRepo.importJsonString(input.text.toString())
                    Toast.makeText(this, "成功导入 $count 款样本指纹！", Toast.LENGTH_SHORT).show()
                    refreshLibraryList()
                } catch (e: Throwable) {
                    Toast.makeText(this, "JSON 格式解析失败: ${e.message}", Toast.LENGTH_LONG).show()
                }
            }
            .setNegativeButton("取消", null)
            .show()
    }

    private fun showSandboxPickerDialog() {
        val presets = SyntheticSandboxGenerator.SandboxPreset.entries
        val titles = presets.map { it.titleCn }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("选择虚拟物理沙盒测试对象")
            .setItems(titles) { _, which ->
                val chosen = presets[which]
                val simBox = BoxConfig.PRESETS.first().copy(calibrationScale = 1.0f)
                boxConfig = simBox
                val simSteps = SyntheticSandboxGenerator.simulateThreeSteps(simBox, chosen)
                solveAndDisplayTomography(simSteps)
            }
            .show()
    }

    // ======================== UI STYLING HELPERS ========================

    private fun createCardLayout(): LinearLayout {
        return LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = roundedBg("#101829", "#1E2D4A", 14)
            setPadding(dp(16), dp(14), dp(16), dp(14))
        }
    }

    private fun sectionHeader(title: String): TextView {
        return TextView(this).apply {
            text = title
            setTextColor(Color.parseColor("#00E5FF"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 14.5f)
            setTypeface(typeface, Typeface.BOLD)
            setPadding(0, 0, 0, dp(8))
        }
    }

    private fun createLabeledNumberInput(parentRow: LinearLayout, label: String, defaultVal: Float): EditText {
        val wrap = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(0, WRAP, 1f).apply {
                rightMargin = dp(6)
            }
        }
        val tv = TextView(this).apply {
            text = label
            setTextColor(Color.parseColor("#94A3B8"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 11.5f)
        }
        val et = EditText(this).apply {
            setText(defaultVal.toString())
            setTextColor(Color.WHITE)
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 14f)
            inputType = InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL
            background = roundedBg("#17223B", "#2B3C63", 8)
            setPadding(dp(10), dp(6), dp(10), dp(6))
        }
        wrap.addView(tv)
        wrap.addView(et)
        parentRow.addView(wrap)
        return et
    }

    private fun createStyledButton(
        text: String,
        bgHex: String,
        textHex: String,
        strokeHex: String? = null,
        onClick: () -> Unit
    ): Button {
        return Button(this).apply {
            this.text = text
            isAllCaps = false
            setTextColor(Color.parseColor(textHex))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 13.5f)
            setTypeface(typeface, Typeface.BOLD)
            background = roundedBg(bgHex, strokeHex, 12)
            setOnClickListener { onClick() }
        }
    }

    private fun roundedBg(fillHex: String, strokeHex: String?, radiusDp: Int): GradientDrawable {
        return GradientDrawable().apply {
            shape = GradientDrawable.RECTANGLE
            cornerRadius = dp(radiusDp).toFloat()
            setColor(Color.parseColor(fillHex))
            if (strokeHex != null) {
                setStroke(dp(1), Color.parseColor(strokeHex))
            }
        }
    }

    private fun dp(v: Int): Int =
        TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v.toFloat(), resources.displayMetrics).toInt()

    companion object {
        private const val MATCH = ViewGroup.LayoutParams.MATCH_PARENT
        private const val WRAP = ViewGroup.LayoutParams.WRAP_CONTENT
    }
}
