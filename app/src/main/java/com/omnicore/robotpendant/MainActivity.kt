package com.omnicore.robotpendant

import android.annotation.SuppressLint
import android.app.AlertDialog
import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.Editable
import android.text.InputType
import android.text.TextWatcher
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.widget.*
import androidx.appcompat.app.AppCompatActivity
import androidx.core.view.ViewCompat
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import androidx.lifecycle.lifecycleScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import java.text.SimpleDateFormat
import java.util.*
import kotlin.math.roundToInt

class MainActivity : AppCompatActivity() {

    private val kin = RobotKinematics()
    private lateinit var board: RobotBoardClient
    private lateinit var plc: PlcModbusClient
    private lateinit var runner: RobotProgramEngine

    private var qCurr = doubleArrayOf(0.0, 0.0, 0.0, 0.0)
    private var gripperPct = 50
    private var activeFrame = "Base"
    private var tUser = RobotKinematics.eye4()
    private var estopActive = false
    private var potMode = false
    private var globalSpeedPct = 60
    private var stepSize = 3.0
    private var currentPpLine = 1

    private var connModeIdx = 0 // 0 = UDP 8888, 1 = Modbus TCP 502
    private var boardIp = "192.168.1.177"
    private var boardPort = 8888
    private var boardSlaveId = 1
    private val potInverted = BooleanArray(5) { false }

    // Top bar & Navigation Rail views
    private lateinit var lblStatusPill: TextView
    private lateinit var btnConnChip: TextView
    private lateinit var btnPotChip: TextView
    private val navItems = ArrayList<LinearLayout>()
    private val navIcons = ArrayList<TextView>()
    private val navLabels = ArrayList<TextView>()
    private lateinit var pageFlipper: ViewFlipper

    // Page 0: 3D Twin & Thumb Teach Deck
    private lateinit var glView: RobotGLSurfaceView
    private lateinit var lblHudPose: TextView
    private lateinit var lblHudJoints: TextView
    private val framePills = ArrayList<TextView>()
    private val stepPills = ArrayList<TextView>()
    private val jogBtnPairs = ArrayList<Pair<TextView, TextView>>()
    private lateinit var sliderGrip: SeekBar
    private lateinit var lblGripVal: TextView
    private lateinit var lblSpeedVal: TextView

    // Page 1: Split Code Editor + Vertical Action Rail
    private lateinit var edProgram: EditText
    private lateinit var tvLineGutter: TextView
    private lateinit var lblPpBadge: TextView

    // Page 2 & 3: PLC & Logs
    private lateinit var tvPlcResult: TextView
    private lateinit var tvLog: TextView
    private lateinit var logScroll: ScrollView

    private val mainHandler = Handler(Looper.getMainLooper())
    private var activeJogAxis = -1
    private var activeJogDir = 0

    private val jogRepeatRunnable = object : Runnable {
        override fun run() {
            if (activeJogAxis >= 0 && !estopActive && !potMode) {
                performSingleJogStep(activeJogAxis, activeJogDir)
                mainHandler.postDelayed(this, 65L)
            }
        }
    }

    private val potPollRunnable = object : Runnable {
        override fun run() {
            if (potMode && board.connected) {
                lifecycleScope.launch(Dispatchers.IO) {
                    board.pollIncoming()
                }
            }
            mainHandler.postDelayed(this, 45L)
        }
    }

    private val defaultDemoProgram = """# ABB OmniCore FlexPendant 安卓示教程序
# 支持 Wi-Fi/以太网 UDP 与 Modbus TCP 实时控制
HOME(80)
GRIPPER(100)
hr0 = MODBUS_READ_HR(0, 1)
PRINT("PLC HR0 =", hr0)
MOVJ(25.0, 15.0, -10.0, -5.0, 85)
GRIPPER(15)
delay(250)
MOVL(-20.0, 18.0, -15.0, -3.0, v30)
delay(250)
GRIPPER(90)
MODBUS_WRITE_HR(2, 1)
MODBUS_WRITE_COIL(1, True)
HOME(v60)"""

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        // 1. Edge-to-Edge Fullscreen + Notch / Punch-hole Cutout Adaptation
        WindowCompat.setDecorFitsSystemWindows(window, false)
        val insetsController = WindowCompat.getInsetsController(window, window.decorView)
        insetsController.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        insetsController.hide(WindowInsetsCompat.Type.systemBars())

        board = RobotBoardClient(kin)
        plc = PlcModbusClient(board)
        loadSavedSettings()

        board.onPotTelemetry = { adcs ->
            mainHandler.post { onPotTelemetryReceived(adcs) }
        }

        runner = RobotProgramEngine(
            kin = kin,
            board = board,
            plc = plc,
            getCurrentQ = { qCurr.copyOf() },
            getCurrentGripper = { gripperPct },
            getGlobalSpeedPct = { globalSpeedPct },
            onPoseUpdated = { q, g ->
                mainHandler.post {
                    qCurr = q.copyOf()
                    gripperPct = g
                    sliderGrip.progress = g
                    lblGripVal.text = "夹爪 $g%"
                    updateAllDisplays()
                }
            },
            onLineChanged = { lineNo ->
                mainHandler.post {
                    currentPpLine = lineNo
                    lblPpBadge.text = "PP 指针: 第 $lineNo 行"
                    refreshCodeGutter()
                }
            },
            onLog = { msg -> mainHandler.post { appendLog(msg) } },
            onFinished = { msg ->
                mainHandler.post {
                    appendLog(msg)
                    refreshConnectionStatusUi()
                }
            }
        )

        val rootView = buildMobileResponsiveUi()
        setContentView(rootView)

        // Apply DisplayCutout & SystemBar safe padding dynamically so notch/punch-hole never clips UI
        ViewCompat.setOnApplyWindowInsetsListener(rootView) { v, windowInsets ->
            val safe = windowInsets.getInsets(
                WindowInsetsCompat.Type.displayCutout() or WindowInsetsCompat.Type.systemBars()
            )
            v.setPadding(safe.left, safe.top, safe.right, safe.bottom)
            WindowInsetsCompat.CONSUMED
        }

        refreshCodeGutter()
        updateAllDisplays()
        mainHandler.post(potPollRunnable)
        appendLog("✅ ABB OmniCore Android v2.0 已就绪（全面屏刘海适配 + 移动端双栏布局）")
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) {
            WindowCompat.getInsetsController(window, window.decorView)
                .hide(WindowInsetsCompat.Type.systemBars())
        }
    }

    private fun dp(v: Int): Int = (v * resources.displayMetrics.density).roundToInt()

    private fun pillDrawable(fillHex: String, strokeHex: String? = null, radiusDp: Int = 8): GradientDrawable {
        return GradientDrawable().apply {
            setColor(Color.parseColor(fillHex))
            if (strokeHex != null) {
                setStroke(dp(1), Color.parseColor(strokeHex))
            }
            cornerRadius = dp(radiusDp).toFloat()
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    private fun buildMobileResponsiveUi(): View {
        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Color.parseColor("#0F172A")) // Dark frame around cutouts
        }

        // =========================================================================
        // 1. SINGLE SLIM TOP APP BAR (42dp height — fits all phone widths cleanly)
        // =========================================================================
        val topBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Color.parseColor("#161B22"))
            setPadding(dp(10), dp(4), dp(10), dp(4))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(42))
        }

        val lblLogo = TextView(this).apply {
            text = "OmniCore"
            setTextColor(Color.WHITE)
            textSize = 13f
            setTypeface(null, Typeface.BOLD)
            background = pillDrawable("#0066CC", null, 6)
            setPadding(dp(8), dp(3), dp(8), dp(3))
        }
        topBar.addView(lblLogo)
        topBar.addView(hSpace(6))

        lblStatusPill = TextView(this).apply {
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setPadding(dp(8), dp(3), dp(8), dp(3))
        }
        topBar.addView(lblStatusPill)
        topBar.addView(hSpace(6))

        // Clickable Connection Chip: opens clean Material Dialog for IP/Port/Protocol/Connect
        btnConnChip = TextView(this).apply {
            textSize = 11f
            typeface = Typeface.MONOSPACE
            setTextColor(Color.parseColor("#E2E8F0"))
            background = pillDrawable("#21262D", "#30363D", 8)
            setPadding(dp(10), dp(4), dp(10), dp(4))
            setOnClickListener { showConnectionDialog() }
        }
        topBar.addView(btnConnChip)

        // Spacer pushes safety controls firmly to the right edge
        topBar.addView(View(this).apply {
            layoutParams = LinearLayout.LayoutParams(0, dp(1), 1f)
        })

        // Potentiometer Handwheel Toggle Pill
        btnPotChip = TextView(this).apply {
            text = "🎛 手轮:关"
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#CBD5E1"))
            background = pillDrawable("#21262D", "#30363D", 8)
            setPadding(dp(9), dp(4), dp(9), dp(4))
            setOnClickListener { togglePotentiometerMode() }
        }
        topBar.addView(btnPotChip)
        topBar.addView(hSpace(6))

        // Sequential Home Button
        val btnHome = TextView(this).apply {
            text = "🏠 回零"
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.WHITE)
            background = pillDrawable("#1E3A8A", "#3B82F6", 8)
            setPadding(dp(10), dp(4), dp(10), dp(4))
            setOnClickListener { triggerSequentialHome() }
        }
        topBar.addView(btnHome)
        topBar.addView(hSpace(6))

        // Always-visible High-Contrast Red E-Stop Button
        val btnEstop = TextView(this).apply {
            text = "🛑 急停"
            textSize = 11.5f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.WHITE)
            background = pillDrawable("#DC2626", "#FCA5A5", 8)
            setPadding(dp(12), dp(4), dp(12), dp(4))
            setOnClickListener { triggerEmergencyStop() }
        }
        topBar.addView(btnEstop)
        root.addView(topBar)

        refreshConnectionStatusUi()

        // =========================================================================
        // 2. BODY: LEFT ANDROID NAVIGATION RAIL (62dp) + RIGHT CONTENT WORKSPACE
        // =========================================================================
        val bodyRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setBackgroundColor(Color.parseColor("#EEF2F6"))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f)
        }

        // Left Navigation Rail (Android Material Landscape Standard)
        val navRail = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER_HORIZONTAL
            setBackgroundColor(Color.parseColor("#1E242D"))
            setPadding(dp(4), dp(8), dp(4), dp(8))
            layoutParams = LinearLayout.LayoutParams(dp(62), LinearLayout.LayoutParams.MATCH_PARENT)
        }

        pageFlipper = ViewFlipper(this).apply {
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f)
        }

        val railDefs = listOf(
            Pair("🦾", "示教"),
            Pair("📝", "程序"),
            Pair("🔌", "PLC"),
            Pair("📋", "日志")
        )

        fun selectNavPage(idx: Int) {
            pageFlipper.displayedChild = idx
            for (i in navItems.indices) {
                val active = (i == idx)
                navItems[i].background = if (active) pillDrawable("#0066CC", null, 12) else null
                navIcons[i].setTextColor(if (active) Color.WHITE else Color.parseColor("#94A3B8"))
                navLabels[i].setTextColor(if (active) Color.WHITE else Color.parseColor("#94A3B8"))
                navLabels[i].setTypeface(null, if (active) Typeface.BOLD else Typeface.NORMAL)
            }
        }

        for (i in railDefs.indices) {
            val itemBox = LinearLayout(this).apply {
                orientation = LinearLayout.VERTICAL
                gravity = Gravity.CENTER
                setPadding(dp(2), dp(8), dp(2), dp(8))
                layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(56)).apply {
                    bottomMargin = dp(6)
                }
                setOnClickListener { selectNavPage(i) }
            }
            val tvIc = TextView(this).apply {
                text = railDefs[i].first
                textSize = 16f
                gravity = Gravity.CENTER
            }
            val tvLb = TextView(this).apply {
                text = railDefs[i].second
                textSize = 11f
                gravity = Gravity.CENTER
            }
            itemBox.addView(tvIc)
            itemBox.addView(tvLb)
            navItems.add(itemBox)
            navIcons.add(tvIc)
            navLabels.add(tvLb)
            navRail.addView(itemBox)
        }

        bodyRow.addView(navRail)

        // =========================================================================
        // PAGE 0: 3D DIGITAL TWIN STAGE (48%) + THUMB TEACH DECK (52%)
        // =========================================================================
        val page0 = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(dp(6), dp(6), dp(6), dp(6))
        }

        // Left: FrameLayout 3D Stage with Floating Camera & Telemetry HUD
        val stageCard = FrameLayout(this).apply {
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(2), dp(2), dp(2), dp(2))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.96f)
        }

        glView = RobotGLSurfaceView(this, kin)
        stageCard.addView(glView, FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT))

        // Floating Top Camera & Theme Overlay Bar
        val hudTop = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(dp(6), dp(6), dp(6), dp(4))
        }
        var darkTheme = false
        val btnThemePill = TextView(this).apply {
            text = "☀ 摄影棚"
            textSize = 10.5f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.WHITE)
            background = pillDrawable("#CC1E293B", null, 8)
            setPadding(dp(8), dp(4), dp(8), dp(4))
            setOnClickListener {
                darkTheme = !darkTheme
                glView.setThemeIndex(if (darkTheme) 1 else 0)
                text = if (darkTheme) "🌙 展厅" else "☀ 摄影棚"
            }
        }
        hudTop.addView(btnThemePill)
        hudTop.addView(hSpace(4))
        for ((lbl, code) in listOf("透视" to "iso", "正" to "front", "侧" to "side", "俯" to "top")) {
            hudTop.addView(TextView(this).apply {
                text = lbl
                textSize = 10.5f
                setTextColor(Color.WHITE)
                background = pillDrawable("#B3334155", null, 7)
                setPadding(dp(7), dp(4), dp(7), dp(4))
                setOnClickListener { glView.setCameraPreset(code) }
            })
            hudTop.addView(hSpace(3))
        }
        stageCard.addView(hudTop, FrameLayout.LayoutParams(FrameLayout.LayoutParams.WRAP_CONTENT, FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.TOP or Gravity.START))

        // Floating Bottom Live Telemetry HUD (saves vertical space on right panel!)
        val hudBot = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#CC0F172A", "#475569", 8)
            setPadding(dp(8), dp(4), dp(8), dp(4))
            layoutParams = FrameLayout.LayoutParams(FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.WRAP_CONTENT, Gravity.BOTTOM).apply {
                setMargins(dp(6), 0, dp(6), dp(6))
            }
        }
        lblHudPose = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 10.5f
            setTextColor(Color.parseColor("#7DD3FC"))
        }
        lblHudJoints = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 10.5f
            setTextColor(Color.parseColor("#6EE7B7"))
        }
        hudBot.addView(lblHudPose)
        hudBot.addView(lblHudJoints)
        stageCard.addView(hudBot)
        page0.addView(stageCard)
        page0.addView(hSpace(6))

        // Right: Thumb-Ergonomic Control Deck (fits 100% height with ZERO scrolling required!)
        val teachCard = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(8), dp(6), dp(8), dp(6))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1.04f)
        }

        // Row 1: Segmented Frame Selector + TCP Calibration Pill + Set User Pill
        val rowFrame = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(32))
        }
        val segGroup = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            background = pillDrawable("#E2E8F0", null, 8)
            setPadding(dp(2), dp(2), dp(2), dp(2))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f)
        }
        framePills.clear()
        val frameNames = listOf("Joint", "Base", "Tool", "User")
        for (fname in frameNames) {
            val pill = TextView(this).apply {
                text = fname
                textSize = 11f
                gravity = Gravity.CENTER
                layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f)
                setOnClickListener {
                    activeFrame = fname
                    refreshFramePills()
                    updateJogButtonLabels()
                    updateAllDisplays()
                }
            }
            framePills.add(pill)
            segGroup.addView(pill)
        }
        refreshFramePills()
        rowFrame.addView(segGroup)
        rowFrame.addView(hSpace(5))

        rowFrame.addView(TextView(this).apply {
            text = "🎯 TCP/限位"
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0052A3"))
            background = pillDrawable("#DBEAFE", "#93C5FD", 8)
            gravity = Gravity.CENTER
            setPadding(dp(8), 0, dp(8), 0)
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.MATCH_PARENT)
            setOnClickListener {
                TcpCalibrationDialog(
                    context = this@MainActivity,
                    kin = kin,
                    getCurrentQ = { qCurr.copyOf() },
                    onLiveUpdated = {
                        qCurr = DoubleArray(4) { i -> qCurr[i].coerceIn(kin.jointLimits[i][0], kin.jointLimits[i][1]) }
                        syncToHardware()
                        updateAllDisplays()
                    },
                    onSaveRequested = { saveSettings() },
                    onLog = { appendLog(it) }
                ).show()
            }
        })
        rowFrame.addView(hSpace(4))
        rowFrame.addView(TextView(this).apply {
            text = "设User"
            textSize = 10.5f
            setTextColor(Color.parseColor("#334155"))
            background = pillDrawable("#F1F5F9", "#CBD5E1", 8)
            gravity = Gravity.CENTER
            setPadding(dp(7), 0, dp(7), 0)
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.WRAP_CONTENT, LinearLayout.LayoutParams.MATCH_PARENT)
            setOnClickListener {
                tUser = kin.forwardKinematicsFull(qCurr).first[4]
                appendLog("⚙ 已将当前 TCP 设为 User 用户坐标系")
                updateAllDisplays()
            }
        })
        teachCard.addView(rowFrame)

        // Row 2: Step Chips (1 / 3 / 5 / 10) + Global Speed Slider
        val rowStepSpd = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(30)).apply {
                topMargin = dp(5)
            }
        }
        rowStepSpd.addView(TextView(this).apply {
            text = "步长:"
            textSize = 11f
            setTextColor(Color.parseColor("#475569"))
        })
        stepPills.clear()
        val stepVals = listOf(1.0, 3.0, 5.0, 10.0)
        for (sv in stepVals) {
            val sp = TextView(this).apply {
                text = "${sv.toInt()}"
                textSize = 11f
                gravity = Gravity.CENTER
                layoutParams = LinearLayout.LayoutParams(dp(30), dp(24)).apply { leftMargin = dp(3) }
                setOnClickListener {
                    stepSize = sv
                    refreshStepPills()
                }
            }
            stepPills.add(sp)
            rowStepSpd.addView(sp)
        }
        refreshStepPills()

        rowStepSpd.addView(hSpace(8))
        lblSpeedVal = TextView(this).apply {
            text = "速度 $globalSpeedPct%"
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0F172A"))
        }
        rowStepSpd.addView(lblSpeedVal)
        val seekSpeed = SeekBar(this).apply {
            max = 90
            progress = globalSpeedPct - 10
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
            setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(sb: SeekBar?, p: Int, fromUser: Boolean) {
                    globalSpeedPct = p + 10
                    lblSpeedVal.text = "速度 $globalSpeedPct%"
                }
                override fun onStartTrackingTouch(sb: SeekBar?) {}
                override fun onStopTrackingTouch(sb: SeekBar?) {}
            })
        }
        rowStepSpd.addView(seekSpeed)
        teachCard.addView(rowStepSpd)

        // Row 3: 4x2 Large Tactile Hold-to-Jog Buttons (fills remaining vertical height!)
        jogBtnPairs.clear()
        val jogContainer = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f).apply {
                topMargin = dp(5)
                bottomMargin = dp(5)
            }
        }
        for (ax in 0..3) {
            val jRow = LinearLayout(this).apply {
                orientation = LinearLayout.HORIZONTAL
                layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f).apply {
                    if (ax > 0) topMargin = dp(5)
                }
            }
            val bm = makeTactileJogButton(ax, -1)
            val bp = makeTactileJogButton(ax, +1)
            jRow.addView(bm, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f))
            jRow.addView(hSpace(6))
            jRow.addView(bp, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f))
            jogContainer.addView(jRow)
            jogBtnPairs.add(Pair(bp, bm))
        }
        updateJogButtonLabels()
        teachCard.addView(jogContainer)

        // Row 4: Gripper Slider Bar
        val rowGrip = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            background = pillDrawable("#F8FAFC", "#E2E8F0", 8)
            setPadding(dp(8), dp(2), dp(8), dp(2))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(34))
        }
        lblGripVal = TextView(this).apply {
            text = "夹爪 $gripperPct%"
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#334155"))
        }
        val bClose = TextView(this).apply {
            text = "闭合"
            textSize = 11f
            setTextColor(Color.parseColor("#0F172A"))
            background = pillDrawable("#E2E8F0", null, 6)
            setPadding(dp(8), dp(3), dp(8), dp(3))
            setOnClickListener {
                sliderGrip.progress = 0
                gripperPct = 0
                lblGripVal.text = "夹爪 0%"
                syncToHardware()
                updateAllDisplays()
            }
        }
        val bOpen = TextView(this).apply {
            text = "张开"
            textSize = 11f
            setTextColor(Color.parseColor("#0F172A"))
            background = pillDrawable("#E2E8F0", null, 6)
            setPadding(dp(8), dp(3), dp(8), dp(3))
            setOnClickListener {
                sliderGrip.progress = 100
                gripperPct = 100
                lblGripVal.text = "夹爪 100%"
                syncToHardware()
                updateAllDisplays()
            }
        }
        sliderGrip = SeekBar(this).apply {
            max = 100
            progress = gripperPct
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
            setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(sb: SeekBar?, p: Int, fromUser: Boolean) {
                    gripperPct = p
                    lblGripVal.text = "夹爪 $p%"
                    if (fromUser && !potMode && !estopActive && !runner.isRunning()) {
                        syncToHardware()
                        updateAllDisplays()
                    }
                }
                override fun onStartTrackingTouch(sb: SeekBar?) {}
                override fun onStopTrackingTouch(sb: SeekBar?) {}
            })
        }
        rowGrip.addView(lblGripVal)
        rowGrip.addView(hSpace(6))
        rowGrip.addView(bClose)
        rowGrip.addView(sliderGrip)
        rowGrip.addView(bOpen)
        teachCard.addView(rowGrip)

        page0.addView(teachCard)
        pageFlipper.addView(page0)

        // =========================================================================
        // PAGE 1: SPLIT CODE EDITOR (70% FULL HEIGHT) + RIGHT ACTION RAIL (30%)
        // =========================================================================
        val page1 = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(dp(6), dp(6), dp(6), dp(6))
        }

        // Left: Full-height Code Card with Line Numbers & Yellow PP Pointer Gutter
        val codeCard = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(2), dp(2), dp(2), dp(2))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.70f)
        }
        val codeScroll = ScrollView(this).apply {
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.MATCH_PARENT)
            isFillViewport = true
        }
        val codeInner = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
        }
        tvLineGutter = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 12.5f
            gravity = Gravity.END
            setTextColor(Color.parseColor("#64748B"))
            setBackgroundColor(Color.parseColor("#F1F5F9"))
            setPadding(dp(6), dp(8), dp(6), dp(8))
        }
        edProgram = EditText(this).apply {
            setText(getPrefs().getString("saved_program", defaultDemoProgram))
            typeface = Typeface.MONOSPACE
            textSize = 12.5f
            gravity = Gravity.TOP or Gravity.START
            background = null
            setTextColor(Color.parseColor("#0F172A"))
            setPadding(dp(8), dp(8), dp(8), dp(8))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
            addTextChangedListener(object : TextWatcher {
                override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) {}
                override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) { refreshCodeGutter() }
                override fun afterTextChanged(s: Editable?) {}
            })
        }
        codeInner.addView(tvLineGutter)
        codeInner.addView(edProgram)
        codeScroll.addView(codeInner)
        codeCard.addView(codeScroll)
        page1.addView(codeCard)
        page1.addView(hSpace(6))

        // Right: Vertical Execution & Quick-Insert Sidebar
        val codeSide = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(8), dp(8), dp(8), dp(8))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.30f)
        }
        lblPpBadge = TextView(this).apply {
            text = "PP 指针: 第 1 行"
            textSize = 12f
            setTypeface(null, Typeface.BOLD)
            gravity = Gravity.CENTER
            setTextColor(Color.parseColor("#92400E"))
            background = pillDrawable("#FEF3C7", "#F59E0B", 8)
            setPadding(dp(6), dp(6), dp(6), dp(6))
        }
        codeSide.addView(lblPpBadge)
        codeSide.addView(vSpace(6))

        // Play & Pause Row
        val runRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        runRow.addView(makeActionPill("▶ 运行", "#059669", "#FFFFFF") {
            if (runner.isRunning() && runner.isPaused) {
                runner.isPaused = false
                appendLog("▶ 继续运行程序")
            } else {
                runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = false)
            }
        }, LinearLayout.LayoutParams(0, dp(38), 1.3f))
        runRow.addView(hSpace(5))
        runRow.addView(makeActionPill("⏸ 暂停", "#E2E8F0", "#0F172A") {
            runner.isPaused = true
            appendLog("⏸ 程序已暂停")
        }, LinearLayout.LayoutParams(0, dp(38), 1f))
        codeSide.addView(runRow)
        codeSide.addView(vSpace(5))

        // Step & Stop Row
        val stepStopRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        stepStopRow.addView(makeActionPill("⏭ 单步", "#DBEAFE", "#1E40AF") {
            runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = true)
        }, LinearLayout.LayoutParams(0, dp(36), 1f))
        stepStopRow.addView(hSpace(5))
        stepStopRow.addView(makeActionPill("⏹ 停止", "#DC2626", "#FFFFFF") {
            runner.stop()
        }, LinearLayout.LayoutParams(0, dp(36), 1f))
        codeSide.addView(stepStopRow)
        codeSide.addView(vSpace(5))

        codeSide.addView(makeActionPill("PP 归位至第 1 行", "#F1F5F9", "#334155") {
            if (!runner.isRunning()) {
                currentPpLine = 1
                lblPpBadge.text = "PP 指针: 第 1 行"
                refreshCodeGutter()
            }
        }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(32)))
        codeSide.addView(vSpace(8))

        // Quick-insert 2x2 Grid
        val insRow1 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        insRow1.addView(makeActionPill("+ MOVJ", "#EFF6FF", "#1D4ED8") {
            appendProgramLine("MOVJ(${"%.1f".format(qCurr[0])}, ${"%.1f".format(qCurr[1])}, ${"%.1f".format(qCurr[2])}, ${"%.1f".format(qCurr[3])}, 60)")
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        insRow1.addView(hSpace(5))
        insRow1.addView(makeActionPill("+ MOVL", "#EFF6FF", "#1D4ED8") {
            appendProgramLine("MOVL(${"%.1f".format(qCurr[0])}, ${"%.1f".format(qCurr[1])}, ${"%.1f".format(qCurr[2])}, ${"%.1f".format(qCurr[3])}, v40)")
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        codeSide.addView(insRow1)
        codeSide.addView(vSpace(5))

        val insRow2 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        insRow2.addView(makeActionPill("+ 夹爪", "#F0FDF4", "#15803D") {
            appendProgramLine("GRIPPER($gripperPct)")
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        insRow2.addView(hSpace(5))
        insRow2.addView(makeActionPill("+ HOME", "#F0FDF4", "#15803D") {
            appendProgramLine("HOME(v60)")
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        codeSide.addView(insRow2)
        codeSide.addView(vSpace(5))

        codeSide.addView(makeActionPill("恢复示例程序", "#F8FAFC", "#64748B") {
            edProgram.setText(defaultDemoProgram)
            currentPpLine = 1
            lblPpBadge.text = "PP 指针: 第 1 行"
            refreshCodeGutter()
        }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(30)))

        page1.addView(codeSide)
        pageFlipper.addView(page1)

        // =========================================================================
        // PAGE 2: PLC MODBUS TCP CONSOLE (2-COLUMN MATERIAL CARDS)
        // =========================================================================
        val page2 = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(dp(8), dp(8), dp(8), dp(8))
        }

        val plcLeft = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(12), dp(10), dp(12), dp(10))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f)
        }
        plcLeft.addView(TextView(this).apply {
            text = "1. PLC Modbus TCP 通道配置"
            textSize = 13.5f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0F172A"))
        })
        plcLeft.addView(vSpace(8))

        val spPlcMode = Spinner(this).apply {
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                listOf("Android 直连 Modbus TCP (网口/Wi-Fi)", "R3/ESP32 主站代读写 TCP (W5500)")
            )
        }
        plcLeft.addView(spPlcMode)
        plcLeft.addView(vSpace(8))

        val plcNetRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val edPlcIp = EditText(this).apply {
            setText(plc.tcpIp); textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        val edPlcPort = EditText(this).apply {
            setText(plc.tcpPort.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        val edPlcId = EditText(this).apply {
            setText(plc.slaveId.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        plcNetRow.addView(labeledBox("PLC IP 地址", edPlcIp, 1.8f))
        plcNetRow.addView(labeledBox("端口", edPlcPort, 0.9f))
        plcNetRow.addView(labeledBox("从站 ID", edPlcId, 0.8f))
        plcLeft.addView(plcNetRow)
        plcLeft.addView(vSpace(10))

        plcLeft.addView(makeActionPill("保存并应用 PLC 配置", "#0066CC", "#FFFFFF") {
            plc.mode = if (spPlcMode.selectedItemPosition == 0) PlcModbusClient.Mode.DIRECT_TCP else PlcModbusClient.Mode.BOARD_RELAY_TCP
            plc.tcpIp = edPlcIp.text.toString().trim()
            plc.tcpPort = edPlcPort.text.toString().toIntOrNull() ?: 502
            plc.slaveId = edPlcId.text.toString().toIntOrNull() ?: 1
            plc.close()
            val msg = "⚙ 已更新 PLC 配置: ${plc.tcpIp}:${plc.tcpPort} (ID=${plc.slaveId})"
            tvPlcResult.text = msg
            appendLog(msg)
        }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(38)))
        page2.addView(plcLeft)
        page2.addView(hSpace(8))

        val plcRight = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(12), dp(10), dp(12), dp(10))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f)
        }
        plcRight.addView(TextView(this).apply {
            text = "2. 在线寄存器与线圈读写测试"
            textSize = 13.5f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0F172A"))
        })
        plcRight.addView(vSpace(8))

        val rwInputRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val edRegAddr = EditText(this).apply {
            setText("0"); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        val edRegVal = EditText(this).apply {
            setText("1"); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        rwInputRow.addView(labeledBox("起始地址 (HR / Coil)", edRegAddr, 1f))
        rwInputRow.addView(labeledBox("写入值 (数值 / 1或0)", edRegVal, 1f))
        plcRight.addView(rwInputRow)
        plcRight.addView(vSpace(8))

        val rwBtnRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        rwBtnRow.addView(makeActionPill("读 HR0..3", "#DBEAFE", "#1E40AF") {
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            lifecycleScope.launch(Dispatchers.IO) {
                val (vals, isSim) = plc.readHolding(addr, 4)
                withContext(Dispatchers.Main) {
                    val msg = if (vals.isEmpty()) "❌ 读取 HR$addr..${addr + 3} 失败" else "✅ HR$addr..${addr + 3} = $vals ${if (isSim) "(仿真)" else ""}"
                    tvPlcResult.text = msg
                    appendLog(msg)
                }
            }
        }, LinearLayout.LayoutParams(0, dp(38), 1f))
        rwBtnRow.addView(hSpace(6))
        rwBtnRow.addView(makeActionPill("写寄存器", "#059669", "#FFFFFF") {
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            val v = edRegVal.text.toString().toIntOrNull() ?: 0
            lifecycleScope.launch(Dispatchers.IO) {
                val (ok, isSim) = plc.writeHolding(addr, v)
                withContext(Dispatchers.Main) {
                    val msg = if (ok) "✅ 写入 HR$addr = $v 成功 ${if (isSim) "(仿真)" else ""}" else "❌ 写入 HR$addr 失败"
                    tvPlcResult.text = msg
                    appendLog(msg)
                }
            }
        }, LinearLayout.LayoutParams(0, dp(38), 1f))
        rwBtnRow.addView(hSpace(6))
        rwBtnRow.addView(makeActionPill("写线圈", "#0F766E", "#FFFFFF") {
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            val st = (edRegVal.text.toString().toIntOrNull() ?: 1) != 0
            lifecycleScope.launch(Dispatchers.IO) {
                val (ok, isSim) = plc.writeCoil(addr, st)
                withContext(Dispatchers.Main) {
                    val msg = if (ok) "✅ 写入 Coil$addr = $st 成功 ${if (isSim) "(仿真)" else ""}" else "❌ 写入 Coil$addr 失败"
                    tvPlcResult.text = msg
                    appendLog(msg)
                }
            }
        }, LinearLayout.LayoutParams(0, dp(38), 1f))
        plcRight.addView(rwBtnRow)
        plcRight.addView(vSpace(10))

        tvPlcResult = TextView(this).apply {
            text = "PLC 通信状态：就绪（未连接 PLC 时自动运行仿真反馈）"
            typeface = Typeface.MONOSPACE
            textSize = 12f
            setTextColor(Color.parseColor("#1E293B"))
            background = pillDrawable("#F8FAFC", "#E2E8F0", 8)
            setPadding(dp(10), dp(10), dp(10), dp(10))
        }
        plcRight.addView(tvPlcResult, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        page2.addView(plcRight)
        pageFlipper.addView(page2)

        // =========================================================================
        // PAGE 3: CONTROLLER EVENT LOG CONSOLE
        // =========================================================================
        val page3 = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(8), dp(8), dp(8), dp(8))
        }
        val logCard = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(10), dp(8), dp(10), dp(8))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.MATCH_PARENT)
        }
        val logHeader = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        logHeader.addView(TextView(this).apply {
            text = "控制器事件与通信日志"
            textSize = 13f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0F172A"))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
        })
        logHeader.addView(makeActionPill("清空日志", "#F1F5F9", "#475569") {
            tvLog.text = ""
        }, LinearLayout.LayoutParams(dp(84), dp(30)))
        logCard.addView(logHeader)
        logCard.addView(vSpace(6))

        logScroll = ScrollView(this).apply {
            background = pillDrawable("#0F172A", null, 8)
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f)
        }
        tvLog = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 11.5f
            setTextColor(Color.parseColor("#E2E8F0"))
            setPadding(dp(10), dp(8), dp(10), dp(8))
        }
        logScroll.addView(tvLog)
        logCard.addView(logScroll)
        page3.addView(logCard)
        pageFlipper.addView(page3)

        bodyRow.addView(pageFlipper)
        root.addView(bodyRow)

        selectNavPage(0)
        return root
    }

    // ==================== CONNECTION & POTENTIOMETER CONFIG DIALOG ====================
    private fun showConnectionDialog() {
        val box = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(16), dp(12), dp(16), dp(8))
        }

        val spMode = Spinner(this).apply {
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                listOf("Wi-Fi / 以太网 UDP (端口 8888)", "Modbus TCP (端口 502)")
            )
            setSelection(connModeIdx)
        }
        box.addView(TextView(this).apply { text = "通信协议"; textSize = 11f; setTextColor(Color.parseColor("#475569")) })
        box.addView(spMode)
        box.addView(vSpace(6))

        val netRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val edIp = EditText(this).apply {
            setText(boardIp); textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        val edPort = EditText(this).apply {
            setText(boardPort.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        val edId = EditText(this).apply {
            setText(boardSlaveId.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(6), dp(8), dp(6))
        }
        spMode.onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
            override fun onItemSelected(p: AdapterView<*>?, v: View?, pos: Int, id: Long) {
                if (pos == 0 && edPort.text.toString() == "502") edPort.setText("8888")
                if (pos == 1 && edPort.text.toString() == "8888") edPort.setText("502")
            }
            override fun onNothingSelected(p: AdapterView<*>?) {}
        }
        netRow.addView(labeledBox("控制板 IP", edIp, 1.8f))
        netRow.addView(labeledBox("端口", edPort, 0.9f))
        netRow.addView(labeledBox("站号 ID", edId, 0.7f))
        box.addView(netRow)
        box.addView(vSpace(8))

        box.addView(TextView(this).apply {
            text = "外置 5 路电位器 (A0~A4) 方向反转："
            textSize = 11.5f
            setTextColor(Color.parseColor("#334155"))
        })
        val invRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val chks = Array(5) { idx ->
            CheckBox(this).apply {
                text = listOf("A0(J1)", "A1(J2)", "A2(J3)", "A3(J4)", "A4(爪)")[idx]
                textSize = 11f
                isChecked = potInverted[idx]
                setOnCheckedChangeListener { _, isChecked -> potInverted[idx] = isChecked }
            }
        }
        for (c in chks) invRow.addView(c, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        box.addView(invRow)

        val actionLabel = if (board.connected) "🔌 断开当前连接" else "⚡ 连接控制板"
        AlertDialog.Builder(this)
            .setTitle("控制板网络连接与电位器配置")
            .setView(box)
            .setPositiveButton(actionLabel) { _, _ ->
                connModeIdx = spMode.selectedItemPosition
                boardIp = edIp.text.toString().trim().ifEmpty { "192.168.1.177" }
                boardPort = edPort.text.toString().toIntOrNull() ?: (if (connModeIdx == 0) 8888 else 502)
                boardSlaveId = edId.text.toString().toIntOrNull() ?: 1
                saveSettings()
                toggleBoardConnection()
            }
            .setNegativeButton("关闭", null)
            .show()
    }

    private fun refreshConnectionStatusUi() {
        val protoTag = if (connModeIdx == 0) "UDP" else "MB-TCP"
        btnConnChip.text = "$protoTag $boardIp:$boardPort ▾"
        when {
            estopActive -> {
                lblStatusPill.text = "🛑 急停锁定"
                lblStatusPill.background = pillDrawable("#7F1D1D", null, 8)
                lblStatusPill.setTextColor(Color.parseColor("#FCA5A5"))
            }
            potMode -> {
                lblStatusPill.text = "🎛 电位器接管"
                lblStatusPill.background = pillDrawable("#78350F", null, 8)
                lblStatusPill.setTextColor(Color.parseColor("#FDE68A"))
            }
            board.connected -> {
                val bName = if (board.isEsp32) "ESP32-S3" else "Uno R3"
                lblStatusPill.text = "● $bName 在线"
                lblStatusPill.background = pillDrawable("#064E3B", null, 8)
                lblStatusPill.setTextColor(Color.parseColor("#6EE7B7"))
            }
            else -> {
                lblStatusPill.text = "● 离线仿真"
                lblStatusPill.background = pillDrawable("#1E3A5F", null, 8)
                lblStatusPill.setTextColor(Color.parseColor("#93C5FD"))
            }
        }
        btnPotChip.text = if (potMode) "🎛 手轮:开" else "🎛 手轮:关"
        btnPotChip.background = if (potMode) pillDrawable("#D97706", "#FDE68A", 8) else pillDrawable("#21262D", "#30363D", 8)
        btnPotChip.setTextColor(if (potMode) Color.WHITE else Color.parseColor("#CBD5E1"))
    }

    private fun refreshFramePills() {
        val names = listOf("Joint", "Base", "Tool", "User")
        for (i in framePills.indices) {
            val active = (names[i] == activeFrame)
            framePills[i].background = if (active) pillDrawable("#FFFFFF", "#CBD5E1", 6) else null
            framePills[i].setTextColor(if (active) Color.parseColor("#0066CC") else Color.parseColor("#475569"))
            framePills[i].setTypeface(null, if (active) Typeface.BOLD else Typeface.NORMAL)
        }
    }

    private fun refreshStepPills() {
        val vals = listOf(1.0, 3.0, 5.0, 10.0)
        for (i in stepPills.indices) {
            val active = (kotlin.math.abs(vals[i] - stepSize) < 0.05)
            stepPills[i].background = if (active) pillDrawable("#0066CC", null, 6) else pillDrawable("#F1F5F9", "#CBD5E1", 6)
            stepPills[i].setTextColor(if (active) Color.WHITE else Color.parseColor("#334155"))
            stepPills[i].setTypeface(null, if (active) Typeface.BOLD else Typeface.NORMAL)
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    private fun makeTactileJogButton(axis: Int, dir: Int): TextView {
        val normalBg = if (dir > 0) pillDrawable("#EFF6FF", "#93C5FD", 10) else pillDrawable("#F8FAFC", "#CBD5E1", 10)
        val pressedBg = pillDrawable("#0066CC", "#0052A3", 10)
        val normalFg = if (dir > 0) Color.parseColor("#1E3A8A") else Color.parseColor("#1E293B")

        return TextView(this).apply {
            textSize = 13.5f
            setTypeface(null, Typeface.BOLD)
            gravity = Gravity.CENTER
            background = normalBg
            setTextColor(normalFg)
            setOnTouchListener { _, event ->
                when (event.actionMasked) {
                    MotionEvent.ACTION_DOWN -> {
                        if (potMode) {
                            appendLog("⚠ 当前处于电位器手轮接管模式，请先关闭顶栏[手轮]再点动")
                            return@setOnTouchListener true
                        }
                        if (estopActive || runner.isRunning()) return@setOnTouchListener true
                        background = pressedBg
                        setTextColor(Color.WHITE)
                        activeJogAxis = axis
                        activeJogDir = dir
                        performSingleJogStep(axis, dir)
                        mainHandler.postDelayed(jogRepeatRunnable, 220L)
                        true
                    }
                    MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                        background = normalBg
                        setTextColor(normalFg)
                        activeJogAxis = -1
                        mainHandler.removeCallbacks(jogRepeatRunnable)
                        true
                    }
                    else -> false
                }
            }
        }
    }

    private fun updateJogButtonLabels() {
        val labels = if (activeFrame == "Joint") {
            listOf("J1 底座 +" to "J1 底座 -", "J2 大臂 +" to "J2 大臂 -", "J3 小臂 +" to "J3 小臂 -", "J4 腕俯仰 +" to "J4 腕俯仰 -")
        } else {
            listOf("X +" to "X -", "Y +" to "Y -", "Z +" to "Z -", "俯仰 Pitch +" to "俯仰 Pitch -")
        }
        for (i in jogBtnPairs.indices) {
            jogBtnPairs[i].first.text = labels[i].first
            jogBtnPairs[i].second.text = labels[i].second
        }
    }

    private fun performSingleJogStep(axis: Int, dir: Int) {
        val step = stepSize * (globalSpeedPct / 50.0) * dir
        if (activeFrame == "Joint") {
            val lo = kin.jointLimits[axis][0]
            val hi = kin.jointLimits[axis][1]
            val raw = qCurr[axis] + step
            if (raw < lo || raw > hi) {
                qCurr[axis] = raw.coerceIn(lo, hi)
                activeJogAxis = -1
                mainHandler.removeCallbacks(jogRepeatRunnable)
                val axName = listOf("J1底座", "J2大臂", "J3小臂", "J4腕俯仰")[axis]
                lblStatusPill.text = "⚠ 限位: $axName 达极限"
                lblStatusPill.background = pillDrawable("#78350F", null, 8)
                lblStatusPill.setTextColor(Color.parseColor("#FDE68A"))
            } else {
                qCurr[axis] = raw
            }
        } else {
            val dXyz = doubleArrayOf(0.0, 0.0, 0.0)
            var dPitch = 0.0
            if (axis < 3) dXyz[axis] = step else dPitch = step
            val (pTgt, pitchTgt) = kin.applyFrameJog(qCurr, activeFrame, dXyz, dPitch, tUser)
            val ik = kin.inverseKinematics(pTgt, pitchTgt, qCurr)
            if (!ik.ok) {
                activeJogAxis = -1
                mainHandler.removeCallbacks(jogRepeatRunnable)
                lblStatusPill.text = "⚠ 限位拦截"
                lblStatusPill.background = pillDrawable("#78350F", null, 8)
                lblStatusPill.setTextColor(Color.parseColor("#FDE68A"))
                return
            }
            qCurr = ik.qDeg
        }
        syncToHardware()
        updateAllDisplays()
    }

    private fun toggleBoardConnection() {
        if (board.connected) {
            runner.stop()
            potMode = false
            board.disconnect()
            refreshConnectionStatusUi()
            appendLog("🔌 已断开与控制板的连接")
            return
        }
        lblStatusPill.text = "⏳ 连接中..."
        lifecycleScope.launch(Dispatchers.IO) {
            try {
                if (connModeIdx == 0) {
                    board.connectUdp(boardIp, boardPort)
                } else {
                    board.connectModbusTcp(boardIp, boardPort, boardSlaveId)
                }
                withContext(Dispatchers.Main) {
                    estopActive = false
                    refreshConnectionStatusUi()
                    val bName = if (board.isEsp32) "ESP32-S3" else "Uno R3"
                    val tag = if (connModeIdx == 0) "UDP $boardIp:$boardPort" else "MB-TCP $boardIp:$boardPort"
                    appendLog("✅ 已连接 $bName 控制板 ($tag, ADC量程=${board.adcMax.toInt()})")
                    syncToHardware()
                }
            } catch (e: Exception) {
                withContext(Dispatchers.Main) {
                    refreshConnectionStatusUi()
                    appendLog("❌ 连接失败: ${e.message}")
                    Toast.makeText(this@MainActivity, e.message ?: "连接失败", Toast.LENGTH_LONG).show()
                }
            }
        }
    }

    private fun togglePotentiometerMode() {
        if (!board.connected) {
            Toast.makeText(this, "请先点击顶栏连接框接入控制板", Toast.LENGTH_SHORT).show()
            return
        }
        val targetState = !potMode
        lifecycleScope.launch(Dispatchers.IO) {
            val ok = board.setPotentiometerMode(targetState)
            withContext(Dispatchers.Main) {
                if (ok) {
                    potMode = targetState
                    if (potMode) estopActive = false
                    refreshConnectionStatusUi()
                    appendLog(if (potMode) "🎛 已开启外置 5 路电位器同步控制" else "🎛 已关闭外置电位器接管")
                } else {
                    appendLog("⚠ 切换电位器模式未收到应答，请确认已烧录 v13+ 固件")
                }
            }
        }
    }

    private fun onPotTelemetryReceived(adcs: IntArray) {
        if (!potMode || adcs.size < 5) return
        val maxF = maxOf(1023.0, board.adcMax)
        val maxI = maxF.roundToInt()
        val qNew = qCurr.copyOf()
        for (i in 0..3) {
            val raw = if (potInverted[i]) (maxI - adcs[i]) else adcs[i]
            val servoDeg = (raw / maxF) * kin.servoMaxAngle
            val kinDeg = (servoDeg - kin.jointOffsets[i]) * kin.jointDirs[i]
            qNew[i] = kinDeg.coerceIn(kin.jointLimits[i][0], kin.jointLimits[i][1])
        }
        val rawG = if (potInverted[4]) (maxI - adcs[4]) else adcs[4]
        val grip = ((rawG / maxF) * 100.0).roundToInt().coerceIn(0, 100)
        qCurr = qNew
        gripperPct = grip
        sliderGrip.progress = grip
        lblGripVal.text = "夹爪 $grip%"
        updateAllDisplays()
    }

    private fun triggerSequentialHome() {
        if (estopActive) {
            appendLog("⚠ 急停锁定中，请先解除急停再回零")
            return
        }
        if (potMode) {
            potMode = false
            refreshConnectionStatusUi()
        }
        runner.start(lifecycleScope, "HOME($globalSpeedPct)", startLine = 1, singleStep = false)
    }

    private fun triggerEmergencyStop() {
        runner.stop()
        estopActive = true
        potMode = false
        refreshConnectionStatusUi()
        appendLog("🛑 触发急停 (E-STOP)，已切断运动输出！")
        if (board.connected) {
            lifecycleScope.launch(Dispatchers.IO) { board.emergencyStop() }
        }
    }

    private fun syncToHardware() {
        if (board.connected && !estopActive && !potMode) {
            val qSnap = qCurr.copyOf()
            val gSnap = gripperPct
            lifecycleScope.launch(Dispatchers.IO) { board.sendJoints(qSnap, gSnap) }
        }
    }

    private fun extractWaypointsXyz(): List<DoubleArray> {
        val list = ArrayList<DoubleArray>()
        val reJ = Regex("""MOV[JL]\s*\(\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)""")
        for (line in edProgram.text.toString().lines()) {
            val m = reJ.find(line) ?: continue
            val q = DoubleArray(4) { i -> m.groupValues[i + 1].toDoubleOrNull() ?: 0.0 }
            val pv = kin.poseVector(q)
            list.add(doubleArrayOf(pv[0], pv[1], pv[2]))
        }
        return list
    }

    private fun updateAllDisplays() {
        val (frames, flange) = kin.forwardKinematicsFull(qCurr)
        val pv = kin.poseVector(qCurr)
        lblHudPose.text = "TCP[${kin.tcpName}] X:${"%.1f".format(pv[0])} Y:${"%.1f".format(pv[1])} Z:${"%.1f".format(pv[2])} | P:${"%.1f".format(pv[3])}°"
        lblHudJoints.text = "J1:${"%.1f".format(qCurr[0])}° J2:${"%.1f".format(qCurr[1])}° J3:${"%.1f".format(qCurr[2])}° J4:${"%.1f".format(qCurr[3])}°"
        glView.updateScene(frames, activeFrame, tUser, extractWaypointsXyz(), gripperPct.toDouble(), flange)
    }

    private fun refreshCodeGutter() {
        val totalLines = maxOf(1, edProgram.text.toString().lines().size)
        val sb = StringBuilder()
        for (ln in 1..totalLines) {
            if (ln == currentPpLine) sb.append("▶$ln") else sb.append(" $ln")
            if (ln < totalLines) sb.append('\n')
        }
        tvLineGutter.text = sb.toString()
    }

    private fun appendProgramLine(stmt: String) {
        val cur = edProgram.text.toString().trimEnd()
        edProgram.setText(if (cur.isEmpty()) stmt else "$cur\n$stmt")
        refreshCodeGutter()
    }

    private fun makeActionPill(label: String, bgHex: String, fgHex: String, onClick: () -> Unit): TextView {
        return TextView(this).apply {
            text = label
            textSize = 11.5f
            setTypeface(null, Typeface.BOLD)
            gravity = Gravity.CENTER
            setTextColor(Color.parseColor(fgHex))
            background = pillDrawable(bgHex, null, 8)
            setPadding(dp(8), dp(4), dp(8), dp(4))
            setOnClickListener { onClick() }
        }
    }

    private fun labeledBox(label: String, field: View, weight: Float): LinearLayout {
        return LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, weight)
            setPadding(dp(3), 0, dp(3), 0)
            addView(TextView(this@MainActivity).apply {
                text = label
                textSize = 10.5f
                setTextColor(Color.parseColor("#475569"))
            })
            field.layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
            addView(field)
        }
    }

    private fun appendLog(msg: String) {
        val ts = SimpleDateFormat("HH:mm:ss", Locale.getDefault()).format(Date())
        tvLog.append("[$ts] $msg\n")
        logScroll.post { logScroll.fullScroll(View.FOCUS_DOWN) }
    }

    private fun hSpace(dpVal: Int): View = View(this).apply {
        layoutParams = LinearLayout.LayoutParams(dp(dpVal), dp(1))
    }

    private fun vSpace(dpVal: Int): View = View(this).apply {
        layoutParams = LinearLayout.LayoutParams(dp(1), dp(dpVal))
    }

    private fun getPrefs() = getSharedPreferences("omnicore_pendant_prefs", Context.MODE_PRIVATE)

    private fun saveSettings() {
        getPrefs().edit()
            .putInt("conn_mode", connModeIdx)
            .putString("board_ip", boardIp)
            .putInt("board_port", boardPort)
            .putInt("board_id", boardSlaveId)
            .putString("tcp_name", kin.tcpName)
            .putFloat("tcp_x", kin.tcpXyz[0].toFloat())
            .putFloat("tcp_y", kin.tcpXyz[1].toFloat())
            .putFloat("tcp_z", kin.tcpXyz[2].toFloat())
            .putFloat("tcp_rx", kin.tcpRpyDeg[0].toFloat())
            .putFloat("tcp_ry", kin.tcpRpyDeg[1].toFloat())
            .putFloat("tcp_rz", kin.tcpRpyDeg[2].toFloat())
            .putFloat("j4_zero", kin.zeroPoseDeg[3].toFloat())
            .putFloat("j4_lo", kin.jointLimits[3][0].toFloat())
            .putFloat("j4_hi", kin.jointLimits[3][1].toFloat())
            .apply()
        refreshConnectionStatusUi()
        appendLog("💾 已保存网络与 TCP [${kin.tcpName}] / J4 防撞限位 [${kin.jointLimits[3][0]}°, ${kin.jointLimits[3][1]}°]")
    }

    private fun loadSavedSettings() {
        val p = getPrefs()
        connModeIdx = p.getInt("conn_mode", 0)
        boardIp = p.getString("board_ip", "192.168.1.177") ?: "192.168.1.177"
        boardPort = p.getInt("board_port", 8888)
        boardSlaveId = p.getInt("board_id", 1)
        if (!p.contains("tcp_z")) return
        kin.jointLimits[3][0] = p.getFloat("j4_lo", -125f).toDouble()
        kin.jointLimits[3][1] = p.getFloat("j4_hi", 5f).toDouble()
        kin.setTcp(
            doubleArrayOf(p.getFloat("tcp_x", 0f).toDouble(), p.getFloat("tcp_y", 0f).toDouble(), p.getFloat("tcp_z", 65f).toDouble()),
            doubleArrayOf(p.getFloat("tcp_rx", 0f).toDouble(), p.getFloat("tcp_ry", 0f).toDouble(), p.getFloat("tcp_rz", 180f).toDouble()),
            p.getFloat("j4_zero", 90f).toDouble(),
            p.getString("tcp_name", "tool_gripper")
        )
    }

    override fun onPause() {
        super.onPause()
        glView.onPause()
        getPrefs().edit().putString("saved_program", edProgram.text.toString()).apply()
    }

    override fun onResume() {
        super.onResume()
        glView.onResume()
    }

    override fun onDestroy() {
        mainHandler.removeCallbacksAndMessages(null)
        runner.stop()
        plc.close()
        board.disconnect()
        super.onDestroy()
    }
}
