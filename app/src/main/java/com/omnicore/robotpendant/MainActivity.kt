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
import android.text.SpannableStringBuilder
import android.text.Spanned
import android.text.TextWatcher
import android.text.style.BackgroundColorSpan
import android.text.style.ForegroundColorSpan
import android.text.style.StyleSpan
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
    private lateinit var lanBinder: LanNetworkBinder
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
    private var cmdSpeedPct = 60
    private var stepSize = 3.0
    private var currentPpLine = 1
    private var programRunState = ProgramRunState.IDLE
    private var programStateNote = ""
    private var ppPulseBright = true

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
    private lateinit var codeScroll: ScrollView
    private lateinit var edProgram: PpHighlightEditText
    private lateinit var tvLineGutter: TextView
    private lateinit var lblPpBadge: TextView
    private lateinit var btnProgPlay: TextView
    private lateinit var btnProgPause: TextView

    // Page 2 & 3: PLC & Logs
    private lateinit var spPlcMode: Spinner
    private lateinit var edPlcIp: EditText
    private lateinit var edPlcPort: EditText
    private lateinit var edPlcId: EditText
    private lateinit var chkPlcBindLan: CheckBox
    private lateinit var tvLanInfo: TextView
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

    private val ppPulseRunnable = object : Runnable {
        override fun run() {
            if (programRunState == ProgramRunState.RUNNING || programRunState == ProgramRunState.WAITING) {
                ppPulseBright = !ppPulseBright
                refreshCodeGutter(autoScroll = false)
                mainHandler.postDelayed(this, 420L)
            }
        }
    }

    private val desktopInstructionTemplates: List<Pair<String, String>> = listOf(
        "MOVJ (4轴 + 自定义速度 80%)" to "MOVJ(25.0, 15.0, -10.0, -5.0, 80)",
        "MOVL (4轴 + 自定义速度 v30)" to "MOVL(-20.0, 18.0, -15.0, -3.0, v30)",
        "MOVL_POSE (笛卡尔坐标+俯仰+速度)" to "MOVL_POSE(150.0, 20.0, 130.0, -90.0, 60)",
        "GRIPPER (夹爪开合 0~100%)" to "GRIPPER(100)",
        "HOME (逐轴顺序回零, 默认 J4→J1)" to "HOME(60)",
        "HOME (指定顺序 J1→J4 逐轴回零)" to "HOME(60, order=[1, 2, 3, 4])",
        "MODBUS_READ_HR (读PLC保持寄存器)" to "vals = MODBUS_READ_HR(0, 1)\nPRINT('PLC_HR0=', vals)",
        "MODBUS_WRITE_HR (写PLC保持寄存器)" to "MODBUS_WRITE_HR(1, 100)",
        "MODBUS_WRITE_MULTI_HR (批量写寄存器)" to "MODBUS_WRITE_MULTI_HR(0, [10, 20, 30])",
        "MODBUS_READ_COIL (读PLC线圈)" to "c = MODBUS_READ_COIL(0)\nPRINT('PLC_Coil0=', c)",
        "MODBUS_WRITE_COIL (写PLC线圈)" to "MODBUS_WRITE_COIL(0, True)",
        "WAIT_MODBUS_HR (等待PLC寄存器触发)" to "WAIT_MODBUS_HR(0, 1, timeout_ms=5000)",
        "WAIT_MODBUS_COIL (等待PLC线圈触发)" to "WAIT_MODBUS_COIL(0, True, timeout_ms=5000)",
        "R3_READ_HR (读控制板Modbus寄存器)" to "st = R3_READ_HR(6, 2)\nPRINT('R3状态/量程=', st)",
        "R3_WRITE_COIL (写控制板Coil 2~9输出)" to "R3_WRITE_COIL(7, True)",
        "SET_TCP (程序内切换工具坐标系偏移)" to "SET_TCP(0.0, 0.0, 65.0, 0, 0, 180)",
        "pinMode (设置引脚模式)" to "pinMode(7, OUTPUT)",
        "digitalWrite (数字输出)" to "digitalWrite(7, HIGH)",
        "digitalRead (读取数字输入)" to "state = digitalRead(2)\nPRINT('D2=', state)",
        "WAIT_DI (等待传感器信号)" to "WAIT_DI(2, HIGH, timeout_ms=5000)",
        "analogWrite (PWM 输出)" to "analogWrite(9, 128)",
        "analogRead (模拟量采样)" to "adc = analogRead(A0)\nPRINT('A0=', adc)",
        "delay (延时 ms)" to "delay(500)",
        "servoWriteUs (舵机脉宽)" to "servoWriteUs(4, 1500)",
        "i2cWrite (Wire 写寄存器)" to "i2cWrite(0x40, 0x00, [0x01])",
        "i2cRead (Wire 读寄存器)" to "data = i2cRead(0x40, 0x00, 1)\nPRINT('I2C=', data)",
        "spiTransfer (SPI 收发)" to "rx = spiTransfer(9, [0x01, 0x02])\nPRINT('SPI=', rx)",
        "pulseIn (脉冲/超声波测距)" to "us = pulseIn(7, HIGH)\nPRINT('us=', us)",
        "tone (蜂鸣器发声)" to "tone(8, 1000, 200)",
        "noTone (关闭发声)" to "noTone(8)",
        "eepromWrite (写掉电存储)" to "eepromWrite(0, 88)",
        "eepromRead (读掉电存储)" to "v = eepromRead(0)\nPRINT('EEPROM[0]=', v)",
        "IF 条件分支 (PLC寄存器判断)" to "if MODBUS_READ_HR(0, 1)[0] == 1:\n    MOVJ(25.0, 15.0, -10.0, -5.0, 80)\nelse:\n    HOME(50)",
        "FOR 循环块 (重复动作)" to "for i in range(3):\n    MODBUS_WRITE_HR(1, i + 1)\n    delay(300)"
    )

    private val defaultDemoProgram = """# ABB OmniCore 风格示教程序 (支持外置5电位器示教同步 + 逐轴回零 + Modbus RTU/TCP)
# 拧动 A0~A4 电位器调好姿态后，点击右侧 [+ MOVJ] 即可直接录制当前物理姿态

HOME(80)
GRIPPER(100)

# 1. 读取当前配置 PLC 的保持寄存器 HR0 与线圈 Coil0
hr_vals = MODBUS_READ_HR(0, 2)
coil0 = MODBUS_READ_COIL(0)
PRINT("PLC HR0~1:", hr_vals, "Coil0:", coil0)

# 2. 快速关节移动 (J1~J4, 自定义速度 85%)
MOVJ(25.0, 15.0, -10.0, -5.0, 85)
GRIPPER(15)
delay(250)

# 3. 慢速精密直线插补 (J1~J4, 自定义速度 v30)
MOVL(-20.0, 18.0, -15.0, -3.0, v30)
delay(250)
GRIPPER(90)

# 4. 动作完成后写入 PLC 保持寄存器 HR2 = 1 与线圈 Coil1 = True
MODBUS_WRITE_HR(2, 1)
MODBUS_WRITE_COIL(1, True)
tone(8, 1000, 150)

# 5. 中速逐轴顺序回零 (J4→J3→J2→J1)
HOME(v60)"""

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        // 1. Edge-to-Edge Fullscreen + Notch / Punch-hole Cutout Adaptation
        WindowCompat.setDecorFitsSystemWindows(window, false)
        val insetsController = WindowCompat.getInsetsController(window, window.decorView)
        insetsController.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
        insetsController.hide(WindowInsetsCompat.Type.systemBars())

        lanBinder = LanNetworkBinder(this)
        board = RobotBoardClient(kin, lanBinder)
        plc = PlcModbusClient(board, lanBinder)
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
                    refreshCodeGutter(autoScroll = true)
                }
            },
            onStateChanged = { newState, note ->
                mainHandler.post {
                    setProgramRunState(newState, note)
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
        appendLog("✅ ABB OmniCore Android v2.6.1 已就绪（PP运行指针动态变色闪烁 + 当前行高亮追踪）")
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
            if (idx == 2) refreshLanInfoLabel()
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
        codeScroll = ScrollView(this).apply {
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.MATCH_PARENT)
            isFillViewport = true
        }
        val codeInner = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
        }
        tvLineGutter = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 12.5f
            includeFontPadding = false
            setLineSpacing(dp(2).toFloat(), 1.16f)
            gravity = Gravity.END
            setTextColor(Color.parseColor("#64748B"))
            setBackgroundColor(Color.parseColor("#F1F5F9"))
            setPadding(dp(4), dp(8), dp(4), dp(8))
            minWidth = dp(48)
        }
        edProgram = PpHighlightEditText(this).apply {
            setText(getPrefs().getString("saved_program", defaultDemoProgram))
            typeface = Typeface.MONOSPACE
            textSize = 12.5f
            includeFontPadding = false
            setLineSpacing(dp(2).toFloat(), 1.16f)
            setHorizontallyScrolling(true)
            gravity = Gravity.TOP or Gravity.START
            background = null
            setTextColor(Color.parseColor("#0F172A"))
            setPadding(dp(10), dp(8), dp(10), dp(8))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
            addTextChangedListener(object : TextWatcher {
                override fun beforeTextChanged(s: CharSequence?, start: Int, count: Int, after: Int) {}
                override fun onTextChanged(s: CharSequence?, start: Int, before: Int, count: Int) {
                    refreshCodeGutter(autoScroll = false)
                }
                override fun afterTextChanged(s: Editable?) {}
            })
        }
        codeInner.addView(tvLineGutter)
        codeInner.addView(edProgram)
        codeScroll.addView(codeInner)
        codeCard.addView(codeScroll)
        page1.addView(codeCard)
        page1.addView(hSpace(6))

        // Right: Scrollable Vertical Execution & Quick-Insert Sidebar
        val codeSideScroll = ScrollView(this).apply {
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.30f)
        }
        val codeSide = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(8), dp(8), dp(8), dp(8))
        }
        codeSideScroll.addView(codeSide)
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
        btnProgPlay = makeActionPill("▶ 运行", "#059669", "#FFFFFF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            if (runner.isRunning() && runner.isPaused) {
                runner.resume()
                appendLog("▶ 继续运行程序")
            } else {
                runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = false)
            }
        }
        btnProgPause = makeActionPill("⏸ 暂停", "#E2E8F0", "#0F172A") {
            if (runner.isRunning()) {
                runner.pause()
                appendLog("⏸ 程序已暂停")
            }
        }
        runRow.addView(btnProgPlay, LinearLayout.LayoutParams(0, dp(38), 1.3f))
        runRow.addView(hSpace(5))
        runRow.addView(btnProgPause, LinearLayout.LayoutParams(0, dp(38), 1f))
        codeSide.addView(runRow)
        codeSide.addView(vSpace(5))

        // Step, Loop & Stop Row (matching Desktop controls)
        val stepStopRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        stepStopRow.addView(makeActionPill("⏭ 单步", "#DBEAFE", "#1E40AF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = true, loop = false)
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        stepStopRow.addView(hSpace(4))
        stepStopRow.addView(makeActionPill("🔁 循环", "#E0E7FF", "#3730A3") {
            syncPlcConfigFromUi(saveToPrefs = true)
            runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = false, loop = true)
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        stepStopRow.addView(hSpace(4))
        stepStopRow.addView(makeActionPill("⏹ 停止", "#DC2626", "#FFFFFF") {
            runner.stop()
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        codeSide.addView(stepStopRow)
        codeSide.addView(vSpace(5))

        // PP to Main & PP to Cursor (matching Desktop!)
        val ppRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        ppRow.addView(makeActionPill("PP→Main", "#F1F5F9", "#334155") {
            if (!runner.isRunning()) {
                currentPpLine = 1
                if (programRunState == ProgramRunState.ERROR) {
                    programRunState = ProgramRunState.IDLE
                    programStateNote = ""
                }
                refreshCodeGutter(autoScroll = true)
            }
        }, LinearLayout.LayoutParams(0, dp(30), 1f))
        ppRow.addView(hSpace(4))
        ppRow.addView(makeActionPill("PP→光标", "#F1F5F9", "#334155") {
            if (!runner.isRunning()) {
                val sel = edProgram.selectionStart.coerceAtLeast(0)
                val txt = edProgram.text.toString()
                val lineIdx = txt.substring(0, sel.coerceAtMost(txt.length)).count { it == '\n' } + 1
                currentPpLine = lineIdx
                if (programRunState == ProgramRunState.ERROR) {
                    programRunState = ProgramRunState.IDLE
                    programStateNote = ""
                }
                refreshCodeGutter(autoScroll = true)
            }
        }, LinearLayout.LayoutParams(0, dp(30), 1f))
        codeSide.addView(ppRow)
        codeSide.addView(vSpace(6))

        // Command Speed Selector (for inserted MOVJ / MOVL / MOVL_POSE)
        val cmdSpdRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        cmdSpdRow.addView(TextView(this).apply {
            text = "指令速度:"
            textSize = 10.5f
            setTextColor(Color.parseColor("#475569"))
        })
        val spCmdSpd = Spinner(this).apply {
            val opts = listOf("20%", "40%", "60%", "80%", "100%")
            adapter = ArrayAdapter(this@MainActivity, android.R.layout.simple_spinner_dropdown_item, opts)
            setSelection(2)
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
            onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
                override fun onItemSelected(p: AdapterView<*>?, v: View?, pos: Int, id: Long) {
                    cmdSpeedPct = listOf(20, 40, 60, 80, 100)[pos]
                }
                override fun onNothingSelected(p: AdapterView<*>?) {}
            }
        }
        cmdSpdRow.addView(spCmdSpd)
        codeSide.addView(cmdSpdRow)
        codeSide.addView(vSpace(4))

        // Quick-insert Motion & Tool Buttons (matching Desktop toolbar!)
        val insRow1 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        insRow1.addView(makeActionPill("+ MOVJ", "#EFF6FF", "#1D4ED8") {
            insertProgramLineAtCursor("MOVJ(${"%.1f".format(qCurr[0])}, ${"%.1f".format(qCurr[1])}, ${"%.1f".format(qCurr[2])}, ${"%.1f".format(qCurr[3])}, $cmdSpeedPct)")
        }, LinearLayout.LayoutParams(0, dp(32), 1f))
        insRow1.addView(hSpace(4))
        insRow1.addView(makeActionPill("+ MOVL", "#EFF6FF", "#1D4ED8") {
            insertProgramLineAtCursor("MOVL(${"%.1f".format(qCurr[0])}, ${"%.1f".format(qCurr[1])}, ${"%.1f".format(qCurr[2])}, ${"%.1f".format(qCurr[3])}, $cmdSpeedPct)")
        }, LinearLayout.LayoutParams(0, dp(32), 1f))
        codeSide.addView(insRow1)
        codeSide.addView(vSpace(4))

        val insRow2 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        insRow2.addView(makeActionPill("+ MOVL_POSE", "#EFF6FF", "#1D4ED8") {
            val pv = kin.poseVector(qCurr)
            insertProgramLineAtCursor("MOVL_POSE(${"%.1f".format(pv[0])}, ${"%.1f".format(pv[1])}, ${"%.1f".format(pv[2])}, ${"%.1f".format(pv[3])}, $cmdSpeedPct)")
        }, LinearLayout.LayoutParams(0, dp(32), 1.3f))
        insRow2.addView(hSpace(4))
        insRow2.addView(makeActionPill("+ 夹爪", "#F0FDF4", "#15803D") {
            insertProgramLineAtCursor("GRIPPER($gripperPct)")
        }, LinearLayout.LayoutParams(0, dp(32), 0.9f))
        codeSide.addView(insRow2)
        codeSide.addView(vSpace(4))

        val insRow3 = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        insRow3.addView(makeActionPill("+ HOME", "#F0FDF4", "#15803D") {
            insertProgramLineAtCursor("HOME($cmdSpeedPct)")
        }, LinearLayout.LayoutParams(0, dp(32), 0.9f))
        insRow3.addView(hSpace(4))
        insRow3.addView(makeActionPill("+ 等线圈", "#FEF3C7", "#92400E") {
            insertProgramLineAtCursor("WAIT_MODBUS_COIL(0, True, timeout_ms=5000)")
        }, LinearLayout.LayoutParams(0, dp(32), 1.1f))
        codeSide.addView(insRow3)
        codeSide.addView(vSpace(5))

        // Full 34-Template Desktop Instruction Picker!
        codeSide.addView(makeActionPill("📚 全部 34 条指令模板 (桌面同步)", "#0066CC", "#FFFFFF") {
            showInstructionTemplatePicker()
        }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(36)))
        codeSide.addView(vSpace(5))

        codeSide.addView(makeActionPill("恢复示例程序", "#F8FAFC", "#64748B") {
            edProgram.setText(defaultDemoProgram)
            currentPpLine = 1
            if (programRunState == ProgramRunState.ERROR) {
                programRunState = ProgramRunState.IDLE
                programStateNote = ""
            }
            refreshCodeGutter(autoScroll = true)
        }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(30)))

        page1.addView(codeSideScroll)
        pageFlipper.addView(page1)

        // =========================================================================
        // PAGE 2: PLC MODBUS TCP CONSOLE (v2.1: 精准报错 + 异常码 + 单字读取 + 局域网绑定)
        // =========================================================================
        val page2 = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(dp(6), dp(6), dp(6), dp(6))
        }

        val plcLeftScroll = ScrollView(this).apply {
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.96f)
        }
        val plcLeft = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(10), dp(8), dp(10), dp(8))
        }
        plcLeftScroll.addView(plcLeft)

        val plcHdrRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        plcHdrRow.addView(TextView(this).apply {
            text = "1. PLC 通道与局域网防5G绑定"
            textSize = 13f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0F172A"))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
        })
        plcHdrRow.addView(makeActionPill("🔄 刷新网卡", "#F1F5F9", "#334155") {
            refreshLanInfoLabel()
        }, LinearLayout.LayoutParams(dp(82), dp(26)))
        plcLeft.addView(plcHdrRow)
        plcLeft.addView(vSpace(5))

        tvLanInfo = TextView(this).apply {
            text = "本机局域网: 检测中..."
            typeface = Typeface.MONOSPACE
            textSize = 10.5f
            setTextColor(Color.parseColor("#0F766E"))
            background = pillDrawable("#F0FDFA", "#99F6E4", 6)
            setPadding(dp(8), dp(5), dp(8), dp(5))
        }
        plcLeft.addView(tvLanInfo)
        plcLeft.addView(vSpace(6))

        spPlcMode = Spinner(this).apply {
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                listOf("Android 直连 Modbus TCP (网口/Wi-Fi)", "R3/ESP32 主站代读写 TCP (W5500)")
            )
            setSelection(if (plc.mode == PlcModbusClient.Mode.DIRECT_TCP) 0 else 1)
        }
        plcLeft.addView(spPlcMode)
        plcLeft.addView(vSpace(5))

        val plcNetRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        edPlcIp = EditText(this).apply {
            setText(plc.tcpIp); textSize = 12.5f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(5), dp(8), dp(5))
        }
        edPlcPort = EditText(this).apply {
            setText(plc.tcpPort.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 12.5f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(5), dp(8), dp(5))
        }
        edPlcId = EditText(this).apply {
            setText(plc.slaveId.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 12.5f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(5), dp(8), dp(5))
        }
        plcNetRow.addView(labeledBox("PLC IP (点击读写自动生效)", edPlcIp, 1.9f))
        plcNetRow.addView(labeledBox("端口", edPlcPort, 0.85f))
        plcNetRow.addView(labeledBox("站号ID", edPlcId, 0.75f))
        plcLeft.addView(plcNetRow)
        plcLeft.addView(vSpace(4))

        chkPlcBindLan = CheckBox(this).apply {
            text = "强制绑定局域网 Wi-Fi/以太网 (防 5G/4G 干扰)"
            textSize = 11.5f
            isChecked = plc.forceBindLan
            setTextColor(Color.parseColor("#1E293B"))
            setOnCheckedChangeListener { _, checked ->
                plc.forceBindLan = checked
                board.forceBindLan = checked
                refreshLanInfoLabel()
            }
        }
        plcLeft.addView(chkPlcBindLan)
        plcLeft.addView(vSpace(5))

        val plcCfgBtnRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        plcCfgBtnRow.addView(makeActionPill("🔍 测试 TCP 连通", "#0F766E", "#FFFFFF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            setPlcResultBox("⏳ 正在通过局域网测试连接 ${plc.tcpIp}:${plc.tcpPort} ...", isError = false)
            lifecycleScope.launch(Dispatchers.IO) {
                val (ok, detail) = plc.testTcpConnection()
                withContext(Dispatchers.Main) {
                    setPlcResultBox(detail, isError = !ok)
                    appendLog(detail.replace("\n", " | "))
                }
            }
        }, LinearLayout.LayoutParams(0, dp(36), 1.15f))
        plcCfgBtnRow.addView(hSpace(6))
        plcCfgBtnRow.addView(makeActionPill("💾 保存配置", "#0066CC", "#FFFFFF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            val msg = "⚙ 已保存 PLC 配置: ${plc.tcpIp}:${plc.tcpPort} (ID=${plc.slaveId})\n本机网卡: ${lanBinder.describeLocalLanInterfaces(plc.tcpIp)}"
            setPlcResultBox(msg, isError = false)
            appendLog("⚙ 已保存 PLC 配置: ${plc.tcpIp}:${plc.tcpPort} (ID=${plc.slaveId})")
        }, LinearLayout.LayoutParams(0, dp(36), 0.85f))
        plcLeft.addView(plcCfgBtnRow)

        page2.addView(plcLeftScroll)
        page2.addView(hSpace(6))

        // Right Card: Single/Multi Register & Coil R/W + Detailed Diagnostic Console
        val plcRight = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            background = pillDrawable("#FFFFFF", "#CBD5E1", 10)
            setPadding(dp(10), dp(8), dp(10), dp(8))
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1.04f)
        }
        plcRight.addView(TextView(this).apply {
            text = "2. 寄存器/线圈读写与精准诊断（自动应用左侧 IP）"
            textSize = 13f
            setTypeface(null, Typeface.BOLD)
            setTextColor(Color.parseColor("#0F172A"))
        })
        plcRight.addView(vSpace(5))

        val rwInputRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        val edRegAddr = EditText(this).apply {
            setText("0"); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 12.5f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(5), dp(8), dp(5))
        }
        val edRegVal = EditText(this).apply {
            setText("1"); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 12.5f; setSingleLine(true)
            background = pillDrawable("#F8FAFC", "#CBD5E1", 6); setPadding(dp(8), dp(5), dp(8), dp(5))
        }
        rwInputRow.addView(labeledBox("起始地址 (HR / Coil)", edRegAddr, 1f))
        rwInputRow.addView(labeledBox("写入值 (数值 / 1或0)", edRegVal, 1f))
        plcRight.addView(rwInputRow)
        plcRight.addView(vSpace(6))

        // Row 1: Read Buttons (Single HR, 4 HRs, Single Coil)
        val rwReadRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        rwReadRow.addView(makeActionPill("读单字 (FC03×1)", "#2563EB", "#FFFFFF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            setPlcResultBox("⏳ 正在读取单个保持寄存器 HR$addr (${plc.tcpIp}:${plc.tcpPort}, ID=${plc.slaveId})...", isError = false)
            lifecycleScope.launch(Dispatchers.IO) {
                val (vals, isSim) = plc.readHolding(addr, 1)
                withContext(Dispatchers.Main) {
                    if (vals.isEmpty()) {
                        val msg = plc.formatLastFailure("读单字 HR$addr (FC03×1)")
                        setPlcResultBox(msg, isError = true)
                        appendLog(msg.replace("\n", " | "))
                    } else {
                        val v = vals[0]
                        val msg = "✅ 读取单字 HR$addr 成功 (${plc.lastLatencyMs}ms) ${if (isSim) "[仿真]" else ""}\n" +
                            "数值: $v (0x%04X) | 目标: ${plc.tcpIp}:${plc.tcpPort} ID=${plc.slaveId}\n".format(v) +
                            "路由: ${plc.lastRouteInfo}"
                        setPlcResultBox(msg, isError = false)
                        appendLog("✅ 读单字 HR$addr = $v (${plc.lastLatencyMs}ms)")
                    }
                }
            }
        }, LinearLayout.LayoutParams(0, dp(34), 1.1f))
        rwReadRow.addView(hSpace(5))
        rwReadRow.addView(makeActionPill("读4字 (FC03×4)", "#DBEAFE", "#1E40AF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            setPlcResultBox("⏳ 正在读取 HR$addr..${addr + 3} (${plc.tcpIp}:${plc.tcpPort}, ID=${plc.slaveId})...", isError = false)
            lifecycleScope.launch(Dispatchers.IO) {
                val (vals, isSim) = plc.readHolding(addr, 4)
                withContext(Dispatchers.Main) {
                    if (vals.isEmpty()) {
                        val msg = plc.formatLastFailure("读4字 HR$addr..${addr + 3} (FC03×4)")
                        setPlcResultBox(msg, isError = true)
                        appendLog(msg.replace("\n", " | "))
                    } else {
                        val msg = "✅ 读取 HR$addr..${addr + 3} 成功 (${plc.lastLatencyMs}ms) ${if (isSim) "[仿真]" else ""}\n" +
                            "数值: $vals | 目标: ${plc.tcpIp}:${plc.tcpPort} ID=${plc.slaveId}\n" +
                            "路由: ${plc.lastRouteInfo}"
                        setPlcResultBox(msg, isError = false)
                        appendLog("✅ 读4字 HR$addr..${addr + 3} = $vals")
                    }
                }
            }
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        rwReadRow.addView(hSpace(5))
        rwReadRow.addView(makeActionPill("读线圈 (FC01)", "#E0F2FE", "#0369A1") {
            syncPlcConfigFromUi(saveToPrefs = true)
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            setPlcResultBox("⏳ 正在读取线圈 Coil$addr (${plc.tcpIp}:${plc.tcpPort}, ID=${plc.slaveId})...", isError = false)
            lifecycleScope.launch(Dispatchers.IO) {
                val (v, isSim) = plc.readCoil(addr)
                withContext(Dispatchers.Main) {
                    if (v < 0) {
                        val msg = plc.formatLastFailure("读线圈 Coil$addr (FC01)")
                        setPlcResultBox(msg, isError = true)
                        appendLog(msg.replace("\n", " | "))
                    } else {
                        val stateStr = if (v != 0) "ON (1)" else "OFF (0)"
                        val msg = "✅ 读取 Coil$addr 成功 (${plc.lastLatencyMs}ms) ${if (isSim) "[仿真]" else ""}\n" +
                            "状态: $stateStr | 目标: ${plc.tcpIp}:${plc.tcpPort} ID=${plc.slaveId}\n" +
                            "路由: ${plc.lastRouteInfo}"
                        setPlcResultBox(msg, isError = false)
                        appendLog("✅ 读线圈 Coil$addr = $stateStr")
                    }
                }
            }
        }, LinearLayout.LayoutParams(0, dp(34), 0.9f))
        plcRight.addView(rwReadRow)
        plcRight.addView(vSpace(5))

        // Row 2: Write Buttons (Single HR FC06, Single Coil FC05)
        val rwWriteRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        rwWriteRow.addView(makeActionPill("写单字寄存器 (FC06)", "#059669", "#FFFFFF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            val v = edRegVal.text.toString().toIntOrNull() ?: 0
            setPlcResultBox("⏳ 正在写入 HR$addr = $v (${plc.tcpIp}:${plc.tcpPort}, ID=${plc.slaveId})...", isError = false)
            lifecycleScope.launch(Dispatchers.IO) {
                val (ok, isSim) = plc.writeHolding(addr, v)
                withContext(Dispatchers.Main) {
                    if (!ok) {
                        val msg = plc.formatLastFailure("写单字 HR$addr = $v (FC06)")
                        setPlcResultBox(msg, isError = true)
                        appendLog(msg.replace("\n", " | "))
                    } else {
                        val msg = "✅ 写入 HR$addr = $v 成功 (${plc.lastLatencyMs}ms) ${if (isSim) "[仿真]" else ""}\n" +
                            "目标: ${plc.tcpIp}:${plc.tcpPort} ID=${plc.slaveId} | 路由: ${plc.lastRouteInfo}"
                        setPlcResultBox(msg, isError = false)
                        appendLog("✅ 写寄存器 HR$addr = $v")
                    }
                }
            }
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        rwWriteRow.addView(hSpace(6))
        rwWriteRow.addView(makeActionPill("写线圈 (FC05)", "#0F766E", "#FFFFFF") {
            syncPlcConfigFromUi(saveToPrefs = true)
            val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
            val st = (edRegVal.text.toString().toIntOrNull() ?: 1) != 0
            setPlcResultBox("⏳ 正在写入 Coil$addr = $st (${plc.tcpIp}:${plc.tcpPort}, ID=${plc.slaveId})...", isError = false)
            lifecycleScope.launch(Dispatchers.IO) {
                val (ok, isSim) = plc.writeCoil(addr, st)
                withContext(Dispatchers.Main) {
                    if (!ok) {
                        val msg = plc.formatLastFailure("写线圈 Coil$addr = $st (FC05)")
                        setPlcResultBox(msg, isError = true)
                        appendLog(msg.replace("\n", " | "))
                    } else {
                        val msg = "✅ 写入 Coil$addr = ${if (st) "ON" else "OFF"} 成功 (${plc.lastLatencyMs}ms) ${if (isSim) "[仿真]" else ""}\n" +
                            "目标: ${plc.tcpIp}:${plc.tcpPort} ID=${plc.slaveId} | 路由: ${plc.lastRouteInfo}"
                        setPlcResultBox(msg, isError = false)
                        appendLog("✅ 写线圈 Coil$addr = $st")
                    }
                }
            }
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        plcRight.addView(rwWriteRow)
        plcRight.addView(vSpace(6))

        val plcResScroll = ScrollView(this).apply {
            background = pillDrawable("#F8FAFC", "#CBD5E1", 8)
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f)
        }
        tvPlcResult = TextView(this).apply {
            text = "PLC 通信诊断控制台就绪：\n点击任意读/写/测试按钮将自动应用左侧 IP 与站号，并强制走局域网 Wi-Fi/以太网。"
            typeface = Typeface.MONOSPACE
            textSize = 11.5f
            setTextColor(Color.parseColor("#1E293B"))
            setPadding(dp(8), dp(8), dp(8), dp(8))
        }
        plcResScroll.addView(tvPlcResult)
        plcRight.addView(plcResScroll)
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
            programRunState == ProgramRunState.WAITING -> {
                val hint = programStateNote.ifBlank { "等待信号" }
                lblStatusPill.text = "⏳ $hint (L$currentPpLine)"
                lblStatusPill.background = pillDrawable("#B45309", "#FDE68A", 8)
                lblStatusPill.setTextColor(Color.WHITE)
            }
            programRunState == ProgramRunState.RUNNING -> {
                lblStatusPill.text = "▶ 程序运行中 (L$currentPpLine)"
                lblStatusPill.background = pillDrawable("#059669", "#6EE7B7", 8)
                lblStatusPill.setTextColor(Color.WHITE)
            }
            programRunState == ProgramRunState.PAUSED -> {
                lblStatusPill.text = "⏸ 程序已暂停 (L$currentPpLine)"
                lblStatusPill.background = pillDrawable("#1D4ED8", "#93C5FD", 8)
                lblStatusPill.setTextColor(Color.WHITE)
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
        runner.start(lifecycleScope, "HOME($globalSpeedPct)", startLine = 1, singleStep = false, updateEditorPp = false)
    }

    private fun triggerEmergencyStop() {
        runner.stop()
        estopActive = true
        potMode = false
        setProgramRunState(ProgramRunState.ERROR, "急停中断")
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
        val reP = Regex("""MOVL_POSE\s*\(\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)""")
        val reJ = Regex("""MOV[JL]\s*\(\s*\[?\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)\s*,\s*([-+0-9.]+)""")
        for (raw in edProgram.text.toString().lines()) {
            val s = raw.trim()
            if (s.isEmpty() || s.startsWith("#")) continue
            val mp = reP.find(s)
            if (mp != null) {
                val x = mp.groupValues[1].toDoubleOrNull() ?: continue
                val y = mp.groupValues[2].toDoubleOrNull() ?: continue
                val z = mp.groupValues[3].toDoubleOrNull() ?: continue
                list.add(doubleArrayOf(x, y, z))
                continue
            }
            val mj = reJ.find(s) ?: continue
            val q = DoubleArray(4) { i -> mj.groupValues[i + 1].toDoubleOrNull() ?: 0.0 }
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

    private fun setProgramRunState(state: ProgramRunState, note: String = "") {
        programRunState = state
        programStateNote = note
        mainHandler.removeCallbacks(ppPulseRunnable)
        ppPulseBright = true

        val lockEdit = (state == ProgramRunState.RUNNING || state == ProgramRunState.WAITING)
        if (::edProgram.isInitialized) {
            edProgram.isFocusable = !lockEdit
            edProgram.isFocusableInTouchMode = !lockEdit
            edProgram.isCursorVisible = !lockEdit
        }

        if (state == ProgramRunState.RUNNING || state == ProgramRunState.WAITING) {
            mainHandler.postDelayed(ppPulseRunnable, 420L)
        }
        refreshCodeGutter(autoScroll = (state == ProgramRunState.RUNNING || state == ProgramRunState.WAITING))
        refreshConnectionStatusUi()
    }

    private fun refreshCodeGutter(autoScroll: Boolean = false) {
        if (!::edProgram.isInitialized || !::tvLineGutter.isInitialized) return
        val totalLines = maxOf(1, edProgram.text.toString().lines().size)
        val clampedPp = currentPpLine.coerceIn(1, totalLines)

        // 1. 左侧行号与动态状态指针（颜色 + 图标 + 运行呼吸闪烁）
        val (ptrIcon, ptrBgHex, ptrFgHex) = when (programRunState) {
            ProgramRunState.IDLE -> Triple("▷", "#E2E8F0", "#475569")
            ProgramRunState.RUNNING -> if (ppPulseBright) Triple("▶", "#10B981", "#FFFFFF") else Triple("▸", "#059669", "#D1FAE5")
            ProgramRunState.WAITING -> if (ppPulseBright) Triple("⏳", "#F59E0B", "#FFFFFF") else Triple("◆", "#D97706", "#FEF3C7")
            ProgramRunState.PAUSED -> Triple("⏸", "#2563EB", "#FFFFFF")
            ProgramRunState.ERROR -> Triple("✖", "#DC2626", "#FFFFFF")
        }

        val ssb = SpannableStringBuilder()
        val widthDigits = totalLines.toString().length.coerceAtLeast(2)
        for (ln in 1..totalLines) {
            val start = ssb.length
            val numStr = ln.toString().padStart(widthDigits, ' ')
            if (ln == clampedPp) {
                ssb.append(" $ptrIcon$numStr ")
                val end = ssb.length
                ssb.setSpan(BackgroundColorSpan(Color.parseColor(ptrBgHex)), start, end, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                ssb.setSpan(ForegroundColorSpan(Color.parseColor(ptrFgHex)), start, end, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                ssb.setSpan(StyleSpan(Typeface.BOLD), start, end, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
            } else {
                ssb.append("  $numStr ")
            }
            if (ln < totalLines) ssb.append('\n')
        }
        tvLineGutter.text = ssb

        // 2. 代码区当前执行行整行背景色 + 左侧彩色状态竖条 + 自动滚屏追踪
        edProgram.setPpVisual(clampedPp, programRunState, ppPulseBright)
        if (autoScroll && ::codeScroll.isInitialized) {
            edProgram.post { edProgram.scrollToCurrentPp(codeScroll) }
        }

        // 3. 右侧 PP 状态牌随运行状态切换颜色与文字
        if (::lblPpBadge.isInitialized) {
            when (programRunState) {
                ProgramRunState.IDLE -> {
                    lblPpBadge.text = "▷ 待机 | PP: 第 ${clampedPp} 行"
                    lblPpBadge.setTextColor(Color.parseColor("#475569"))
                    lblPpBadge.background = pillDrawable("#F1F5F9", "#CBD5E1", 8)
                }
                ProgramRunState.RUNNING -> {
                    val dot = if (ppPulseBright) "▶" else "●"
                    val tag = programStateNote.ifBlank { "运行中" }
                    lblPpBadge.text = "$dot $tag | 第 ${clampedPp} 行"
                    lblPpBadge.setTextColor(Color.WHITE)
                    lblPpBadge.background = pillDrawable(if (ppPulseBright) "#059669" else "#10B981", "#6EE7B7", 8)
                }
                ProgramRunState.WAITING -> {
                    val tag = programStateNote.ifBlank { "等待信号" }
                    lblPpBadge.text = "⏳ $tag | 第 ${clampedPp} 行"
                    lblPpBadge.setTextColor(Color.WHITE)
                    lblPpBadge.background = pillDrawable(if (ppPulseBright) "#D97706" else "#F59E0B", "#FDE68A", 8)
                }
                ProgramRunState.PAUSED -> {
                    val tag = programStateNote.ifBlank { "已暂停" }
                    lblPpBadge.text = "⏸ $tag | 第 ${clampedPp} 行"
                    lblPpBadge.setTextColor(Color.WHITE)
                    lblPpBadge.background = pillDrawable("#2563EB", "#93C5FD", 8)
                }
                ProgramRunState.ERROR -> {
                    val tag = programStateNote.ifBlank { "异常中断" }
                    lblPpBadge.text = "✖ $tag | 第 ${clampedPp} 行"
                    lblPpBadge.setTextColor(Color.WHITE)
                    lblPpBadge.background = pillDrawable("#DC2626", "#FCA5A5", 8)
                }
            }
        }

        // 4. 运行/暂停按钮状态联动反馈
        if (::btnProgPlay.isInitialized && ::btnProgPause.isInitialized) {
            when (programRunState) {
                ProgramRunState.RUNNING, ProgramRunState.WAITING -> {
                    btnProgPlay.text = "● 运行中"
                    btnProgPlay.background = pillDrawable("#047857", "#6EE7B7", 8)
                    btnProgPlay.setTextColor(Color.parseColor("#D1FAE5"))
                    btnProgPause.text = "⏸ 暂停"
                    btnProgPause.background = pillDrawable("#F59E0B", null, 8)
                    btnProgPause.setTextColor(Color.WHITE)
                }
                ProgramRunState.PAUSED -> {
                    btnProgPlay.text = "▶ 继续"
                    btnProgPlay.background = pillDrawable("#059669", "#6EE7B7", 8)
                    btnProgPlay.setTextColor(Color.WHITE)
                    btnProgPause.text = "⏸ 暂停中"
                    btnProgPause.background = pillDrawable("#2563EB", null, 8)
                    btnProgPause.setTextColor(Color.WHITE)
                }
                else -> {
                    btnProgPlay.text = "▶ 运行"
                    btnProgPlay.background = pillDrawable("#059669", null, 8)
                    btnProgPlay.setTextColor(Color.WHITE)
                    btnProgPause.text = "⏸ 暂停"
                    btnProgPause.background = pillDrawable("#E2E8F0", null, 8)
                    btnProgPause.setTextColor(Color.parseColor("#0F172A"))
                }
            }
        }

        // 5. 顶栏在运行/等待/暂停时同步实时更新行号
        if (programRunState == ProgramRunState.RUNNING || programRunState == ProgramRunState.WAITING || programRunState == ProgramRunState.PAUSED) {
            refreshConnectionStatusUi()
        }
    }

    private fun insertProgramLineAtCursor(stmt: String) {
        val editable = edProgram.text
        val curText = editable.toString()
        val sel = edProgram.selectionEnd.coerceIn(0, curText.length)
        val lineEnd = curText.indexOf('\n', sel).let { if (it < 0) curText.length else it }
        val lineStart = curText.lastIndexOf('\n', (sel - 1).coerceAtLeast(0)).let { if (it < 0) 0 else it + 1 }
        val currentLineText = curText.substring(lineStart, lineEnd)
        if (currentLineText.isBlank()) {
            editable.insert(lineEnd, stmt)
            edProgram.setSelection((lineEnd + stmt.length).coerceAtMost(editable.length))
        } else {
            val ins = "\n$stmt"
            editable.insert(lineEnd, ins)
            edProgram.setSelection((lineEnd + ins.length).coerceAtMost(editable.length))
        }
        refreshCodeGutter()
        updateAllDisplays()
    }

    private fun showInstructionTemplatePicker() {
        val titles = desktopInstructionTemplates.map { it.first }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("📚 选择插入指令（与桌面端 34 条完全一致）")
            .setItems(titles) { _, which ->
                val (_, snippet) = desktopInstructionTemplates[which]
                insertProgramLineAtCursor(snippet)
                appendLog("📝 已插入指令模板: ${desktopInstructionTemplates[which].first}")
            }
            .setNegativeButton("取消", null)
            .show()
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

    private fun refreshLanInfoLabel() {
        if (!::tvLanInfo.isInitialized) return
        val ipHint = if (::edPlcIp.isInitialized) edPlcIp.text.toString().trim() else plc.tcpIp
        tvLanInfo.text = "本机网卡: ${lanBinder.describeLocalLanInterfaces(ipHint)}"
    }

    private fun setPlcResultBox(msg: String, isError: Boolean) {
        tvPlcResult.text = msg
        tvPlcResult.setTextColor(Color.parseColor(if (isError) "#991B1B" else "#065F46"))
    }

    private fun syncPlcConfigFromUi(saveToPrefs: Boolean = true) {
        if (!::edPlcIp.isInitialized) return
        val mode = if (spPlcMode.selectedItemPosition == 0) PlcModbusClient.Mode.DIRECT_TCP else PlcModbusClient.Mode.BOARD_RELAY_TCP
        val ip = edPlcIp.text.toString().trim()
        val port = edPlcPort.text.toString().toIntOrNull() ?: 502
        val sid = edPlcId.text.toString().toIntOrNull() ?: 1
        val bindLan = chkPlcBindLan.isChecked
        plc.applyConfig(mode, ip, port, sid, bindLan)
        board.forceBindLan = bindLan
        refreshLanInfoLabel()
        if (saveToPrefs) {
            getPrefs().edit()
                .putInt("plc_mode", spPlcMode.selectedItemPosition)
                .putString("plc_ip", ip)
                .putInt("plc_port", port)
                .putInt("plc_id", sid)
                .putBoolean("force_bind_lan", bindLan)
                .apply()
        }
    }

    private fun saveSettings() {
        getPrefs().edit()
            .putInt("conn_mode", connModeIdx)
            .putString("board_ip", boardIp)
            .putInt("board_port", boardPort)
            .putInt("board_id", boardSlaveId)
            .putInt("plc_mode", if (plc.mode == PlcModbusClient.Mode.DIRECT_TCP) 0 else 1)
            .putString("plc_ip", plc.tcpIp)
            .putInt("plc_port", plc.tcpPort)
            .putInt("plc_id", plc.slaveId)
            .putBoolean("force_bind_lan", plc.forceBindLan)
            .putString("tcp_name", kin.tcpName)
            .putFloat("tcp_x", kin.tcpXyz[0].toFloat())
            .putFloat("tcp_y", kin.tcpXyz[1].toFloat())
            .putFloat("tcp_z", kin.tcpXyz[2].toFloat())
            .putFloat("tcp_rx", kin.tcpRpyDeg[0].toFloat())
            .putFloat("tcp_ry", kin.tcpRpyDeg[1].toFloat())
            .putFloat("tcp_rz", kin.tcpRpyDeg[2].toFloat())
            .putFloat("j4_zero", kin.zeroPoseDeg[3].toFloat())
            .putFloat("j1_lo", kin.jointLimits[0][0].toFloat())
            .putFloat("j1_hi", kin.jointLimits[0][1].toFloat())
            .putFloat("j2_lo", kin.jointLimits[1][0].toFloat())
            .putFloat("j2_hi", kin.jointLimits[1][1].toFloat())
            .putFloat("j3_lo", kin.jointLimits[2][0].toFloat())
            .putFloat("j3_hi", kin.jointLimits[2][1].toFloat())
            .putFloat("j4_lo", kin.jointLimits[3][0].toFloat())
            .putFloat("j4_hi", kin.jointLimits[3][1].toFloat())
            .apply()
        refreshConnectionStatusUi()
        appendLog("💾 已保存 TCP [${kin.tcpName}] / J3限位[${kin.jointLimits[2][0]}°,${kin.jointLimits[2][1]}°] / J4限位[${kin.jointLimits[3][0]}°,${kin.jointLimits[3][1]}°]")
    }

    private fun loadSavedSettings() {
        val p = getPrefs()
        connModeIdx = p.getInt("conn_mode", 0)
        boardIp = p.getString("board_ip", "192.168.1.177") ?: "192.168.1.177"
        boardPort = p.getInt("board_port", 8888)
        boardSlaveId = p.getInt("board_id", 1)
        val savedPlcMode = if (p.getInt("plc_mode", 0) == 0) PlcModbusClient.Mode.DIRECT_TCP else PlcModbusClient.Mode.BOARD_RELAY_TCP
        val savedPlcIp = p.getString("plc_ip", "192.168.1.10") ?: "192.168.1.10"
        val savedPlcPort = p.getInt("plc_port", 502)
        val savedPlcId = p.getInt("plc_id", 1)
        val savedBindLan = p.getBoolean("force_bind_lan", true)
        plc.applyConfig(savedPlcMode, savedPlcIp, savedPlcPort, savedPlcId, savedBindLan)
        board.forceBindLan = savedBindLan
        if (!p.contains("tcp_z")) return
        kin.jointLimits[0][0] = p.getFloat("j1_lo", -125f).toDouble()
        kin.jointLimits[0][1] = p.getFloat("j1_hi", 125f).toDouble()
        kin.jointLimits[1][0] = p.getFloat("j2_lo", -85f).toDouble()
        kin.jointLimits[1][1] = p.getFloat("j2_hi", 85f).toDouble()
        kin.jointLimits[2][0] = p.getFloat("j3_lo", -110f).toDouble()
        kin.jointLimits[2][1] = p.getFloat("j3_hi", 30f).toDouble()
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
        syncPlcConfigFromUi(saveToPrefs = true)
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
        lanBinder.unregister()
        super.onDestroy()
    }
}
