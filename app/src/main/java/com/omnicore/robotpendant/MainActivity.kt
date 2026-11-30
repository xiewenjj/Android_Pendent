package com.omnicore.robotpendant

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.widget.*
import androidx.appcompat.app.AppCompatActivity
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

    private lateinit var glView: RobotGLSurfaceView
    private lateinit var lblStatusPill: TextView
    private lateinit var btnConnect: Button
    private lateinit var btnPotMode: Button
    private lateinit var lblPose: TextView
    private lateinit var lblJoints: TextView
    private lateinit var lblPotAdc: TextView
    private lateinit var sliderGrip: SeekBar
    private lateinit var jogBtnPairs: MutableList<Pair<Button, Button>>
    private lateinit var potInvChecks: MutableList<CheckBox>
    private lateinit var edProgram: EditText
    private lateinit var lblPpInfo: TextView
    private lateinit var tvLog: TextView
    private lateinit var logScroll: ScrollView
    private lateinit var tvPlcResult: TextView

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
                    updateAllDisplays()
                }
            },
            onLineChanged = { lineNo ->
                mainHandler.post {
                    currentPpLine = lineNo
                    lblPpInfo.text = "PP 指针: 第 $lineNo 行"
                }
            },
            onLog = { msg -> mainHandler.post { appendLog(msg) } },
            onFinished = { msg ->
                mainHandler.post {
                    appendLog(msg)
                    updateStatusPill(
                        if (board.connected) "● 控制板在线" else "● 离线仿真 (Motors SIM)",
                        if (board.connected) "#064E3B" else "#1E3A5F",
                        if (board.connected) "#6EE7B7" else "#93C5FD"
                    )
                }
            }
        )

        setContentView(buildRootUi())
        updateAllDisplays()
        mainHandler.post(potPollRunnable)
        appendLog("✅ ABB OmniCore FlexPendant Android v1.0 已就绪（支持 Wi-Fi UDP & Modbus TCP）")
    }

    @SuppressLint("ClickableViewAccessibility")
    private fun buildRootUi(): View {
        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Color.parseColor("#ECEFF3"))
        }

        // ==================== 1. TOP INDUSTRIAL STATUS BAR ====================
        val topBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Color.parseColor("#1E232A"))
            setPadding(16, 8, 16, 8)
        }

        val lblBrand = TextView(this).apply {
            text = "ABB OmniCore  |  MANUAL  "
            setTextColor(Color.WHITE)
            textSize = 13f
            setTypeface(null, Typeface.BOLD)
        }
        topBar.addView(lblBrand)

        lblStatusPill = TextView(this).apply {
            text = "● 离线仿真 (Motors SIM)"
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            setPadding(14, 6, 14, 6)
        }
        updateStatusPill("● 离线仿真 (Motors SIM)", "#1E3A5F", "#93C5FD")
        topBar.addView(lblStatusPill)

        val spMode = Spinner(this).apply {
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                listOf("Wi-Fi/网口 UDP (8888)", "Modbus TCP (502)")
            )
            setBackgroundColor(Color.parseColor("#2E343D"))
        }
        val edIp = EditText(this).apply {
            setText(getPrefs().getString("board_ip", "192.168.1.177"))
            setTextColor(Color.WHITE)
            setHintTextColor(Color.LTGRAY)
            textSize = 12f
            setSingleLine(true)
            setPadding(10, 4, 10, 4)
            setBackgroundColor(Color.parseColor("#2E343D"))
        }
        val edPort = EditText(this).apply {
            setText(getPrefs().getInt("board_port", 8888).toString())
            setTextColor(Color.WHITE)
            textSize = 12f
            inputType = InputType.TYPE_CLASS_NUMBER
            setSingleLine(true)
            setPadding(10, 4, 10, 4)
            setBackgroundColor(Color.parseColor("#2E343D"))
        }
        spMode.onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
            override fun onItemSelected(p: AdapterView<*>?, v: View?, pos: Int, id: Long) {
                if (pos == 0 && edPort.text.toString() == "502") edPort.setText("8888")
                if (pos == 1 && edPort.text.toString() == "8888") edPort.setText("502")
            }
            override fun onNothingSelected(p: AdapterView<*>?) {}
        }

        btnConnect = Button(this).apply {
            text = "连接板卡"
            textSize = 11f
            setOnClickListener { toggleBoardConnection(spMode.selectedItemPosition, edIp.text.toString(), edPort.text.toString().toIntOrNull() ?: 8888) }
        }
        btnPotMode = Button(this).apply {
            text = "🎛 电位器: 关"
            textSize = 11f
            setOnClickListener { togglePotentiometerMode() }
        }
        val btnHome = Button(this).apply {
            text = "逐轴回零"
            textSize = 11f
            setOnClickListener { triggerSequentialHome() }
        }
        val btnEstop = Button(this).apply {
            text = "🛑 急停"
            textSize = 11f
            setBackgroundColor(Color.parseColor("#DC2626"))
            setTextColor(Color.WHITE)
            setOnClickListener { triggerEmergencyStop() }
        }

        topBar.addView(space(8))
        topBar.addView(spMode)
        topBar.addView(space(6))
        topBar.addView(edIp, LinearLayout.LayoutParams(210, LinearLayout.LayoutParams.WRAP_CONTENT))
        topBar.addView(space(4))
        topBar.addView(edPort, LinearLayout.LayoutParams(95, LinearLayout.LayoutParams.WRAP_CONTENT))
        topBar.addView(space(6))
        topBar.addView(btnConnect)
        topBar.addView(btnPotMode)
        topBar.addView(btnHome)
        topBar.addView(btnEstop)
        root.addView(topBar)

        // ==================== 2. NAVIGATION TABS + GLOBAL SPEED ====================
        val navBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setBackgroundColor(Color.parseColor("#2A303A"))
            setPadding(16, 4, 16, 4)
        }
        val tabFlipper = ViewFlipper(this)
        val tabNames = listOf("🦾 3D 孪生 & 点动示教", "📝 程序编辑器 (ABB Code)", "🔌 PLC Modbus 联调", "📋 运行日志")
        val tabButtons = ArrayList<Button>()

        fun selectTab(idx: Int) {
            tabFlipper.displayedChild = idx
            for (i in tabButtons.indices) {
                tabButtons[i].setBackgroundColor(if (i == idx) Color.parseColor("#0066CC") else Color.parseColor("#3B4250"))
                tabButtons[i].setTextColor(Color.WHITE)
            }
        }

        for (i in tabNames.indices) {
            val b = Button(this).apply {
                text = tabNames[i]
                textSize = 11f
                setOnClickListener { selectTab(i) }
            }
            tabButtons.add(b)
            navBar.addView(b)
            navBar.addView(space(6))
        }

        val lblSpd = TextView(this).apply {
            text = "  全局速度: $globalSpeedPct%"
            setTextColor(Color.parseColor("#FDE68A"))
            textSize = 12f
            setTypeface(null, Typeface.BOLD)
        }
        val seekSpd = SeekBar(this).apply {
            max = 90
            progress = globalSpeedPct - 10
            layoutParams = LinearLayout.LayoutParams(220, LinearLayout.LayoutParams.WRAP_CONTENT)
            setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(sb: SeekBar?, p: Int, fromUser: Boolean) {
                    globalSpeedPct = p + 10
                    lblSpd.text = "  全局速度: $globalSpeedPct%"
                }
                override fun onStartTrackingTouch(sb: SeekBar?) {}
                override fun onStopTrackingTouch(sb: SeekBar?) {}
            })
        }
        navBar.addView(lblSpd)
        navBar.addView(seekSpd)
        root.addView(navBar)

        // ==================== TAB 0: 3D TWIN + TOUCH JOG ====================
        val tab0 = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(8, 8, 8, 8)
        }

        // Left: OpenGL ES 3.0 3D Viewport + Camera Bar
        val leftPane = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1.15f)
            setBackgroundColor(Color.WHITE)
            setPadding(6, 6, 6, 6)
        }
        val camBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val spTheme = Spinner(this).apply {
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                listOf("☀ 工业摄影棚 PBR", "🌙 暗夜科技展厅")
            )
            onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
                override fun onItemSelected(p: AdapterView<*>?, v: View?, pos: Int, id: Long) {
                    glView.setThemeIndex(pos)
                }
                override fun onNothingSelected(p: AdapterView<*>?) {}
            }
        }
        camBar.addView(spTheme)
        for ((lbl, code) in listOf("透视" to "iso", "正视" to "front", "侧视" to "side", "俯视" to "top")) {
            camBar.addView(Button(this).apply {
                text = lbl
                textSize = 11f
                setOnClickListener { glView.setCameraPreset(code) }
            })
        }
        leftPane.addView(camBar)

        glView = RobotGLSurfaceView(this, kin)
        leftPane.addView(glView, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        tab0.addView(leftPane)
        tab0.addView(space(8))

        // Right: Frame + TCP Calibration + 8 Jog Buttons + Gripper + Telemetry
        val rightScroll = ScrollView(this).apply {
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1.0f)
            setBackgroundColor(Color.WHITE)
        }
        val rightPane = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(12, 10, 12, 10)
        }
        rightScroll.addView(rightPane)

        // Frame selector + TCP calibration button
        val frameRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val rgFrame = RadioGroup(this).apply { orientation = RadioGroup.HORIZONTAL }
        for (fname in listOf("Joint", "Base", "Tool", "User")) {
            val rb = RadioButton(this).apply {
                text = fname
                textSize = 12f
                isChecked = (fname == activeFrame)
                setOnCheckedChangeListener { _, checked ->
                    if (checked) {
                        activeFrame = fname
                        updateJogButtonLabels()
                        updateAllDisplays()
                    }
                }
            }
            rgFrame.addView(rb)
        }
        frameRow.addView(rgFrame)
        frameRow.addView(Button(this).apply {
            text = "🎯 TCP与限位标定"
            textSize = 11f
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
        frameRow.addView(Button(this).apply {
            text = "标定用户系"
            textSize = 11f
            setOnClickListener {
                tUser = kin.forwardKinematicsFull(qCurr).first[4]
                appendLog("⚙ 已将当前 TCP 位姿设为 User 用户坐标系")
                updateAllDisplays()
            }
        })
        rightPane.addView(frameRow)

        // Step selector row
        val stepRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        stepRow.addView(TextView(this).apply { text = "点动步长(mm/°): "; textSize = 12f })
        for (st in listOf(1.0, 3.0, 5.0, 10.0)) {
            stepRow.addView(Button(this).apply {
                text = "${st.toInt()}"
                textSize = 11f
                setOnClickListener {
                    stepSize = st
                    appendLog("⚙ 点动步长已设为 $st mm/°")
                }
            })
        }
        rightPane.addView(stepRow)

        // 4 Motion Axis Jog Button Pairs (Press & Hold)
        jogBtnPairs = ArrayList()
        for (ax in 0..3) {
            val jRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
            val bp = makeHoldJogButton(ax, +1)
            val bm = makeHoldJogButton(ax, -1)
            jRow.addView(bp, LinearLayout.LayoutParams(0, 96, 1f))
            jRow.addView(space(8))
            jRow.addView(bm, LinearLayout.LayoutParams(0, 96, 1f))
            rightPane.addView(jRow)
            jogBtnPairs.add(Pair(bp, bm))
        }
        updateJogButtonLabels()

        // Gripper Slider
        val gripRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        gripRow.addView(TextView(this).apply { text = "夹爪开合: "; textSize = 12f })
        val bOpen = Button(this).apply { text = "张开100%"; textSize = 11f; setOnClickListener { sliderGrip.progress = 100 } }
        val bClose = Button(this).apply { text = "闭合0%"; textSize = 11f; setOnClickListener { sliderGrip.progress = 0 } }
        sliderGrip = SeekBar(this).apply {
            max = 100
            progress = gripperPct
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f)
            setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(sb: SeekBar?, p: Int, fromUser: Boolean) {
                    gripperPct = p
                    if (fromUser && !potMode && !estopActive && !runner.isRunning()) {
                        syncToHardware()
                        updateAllDisplays()
                    }
                }
                override fun onStartTrackingTouch(sb: SeekBar?) {}
                override fun onStopTrackingTouch(sb: SeekBar?) {}
            })
        }
        gripRow.addView(bClose)
        gripRow.addView(sliderGrip)
        gripRow.addView(bOpen)
        rightPane.addView(gripRow)

        // Potentiometer inversion checkboxes
        val potRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        potRow.addView(TextView(this).apply { text = "电位器反向: "; textSize = 11f })
        potInvChecks = ArrayList()
        for (lbl in listOf("A0", "A1", "A2", "A3", "A4")) {
            val cb = CheckBox(this).apply { text = lbl; textSize = 11f }
            potInvChecks.add(cb)
            potRow.addView(cb)
        }
        rightPane.addView(potRow)

        // Telemetry Labels
        lblPose = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 12f
            setTextColor(Color.parseColor("#0052A3"))
            setBackgroundColor(Color.parseColor("#F0F6FC"))
            setPadding(12, 8, 12, 8)
        }
        lblJoints = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 12f
            setTextColor(Color.parseColor("#065F46"))
            setBackgroundColor(Color.parseColor("#ECFDF5"))
            setPadding(12, 8, 12, 8)
        }
        lblPotAdc = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 11f
            text = "电位器 ADC | A0:--- A1:--- A2:--- A3:--- A4:--- (未开启接管)"
            setTextColor(Color.parseColor("#92400E"))
            setBackgroundColor(Color.parseColor("#FFFBEB"))
            setPadding(12, 8, 12, 8)
        }
        rightPane.addView(lblPose)
        rightPane.addView(lblJoints)
        rightPane.addView(lblPotAdc)
        tab0.addView(rightScroll)
        tabFlipper.addView(tab0)

        // ==================== TAB 1: PROGRAM EDITOR (ABB CODE) ====================
        val tab1 = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(12, 10, 12, 10)
            setBackgroundColor(Color.WHITE)
        }
        val progCtrlBar = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        lblPpInfo = TextView(this).apply {
            text = "PP 指针: 第 1 行"
            setTextColor(Color.parseColor("#B45309"))
            setTypeface(null, Typeface.BOLD)
            textSize = 13f
            setPadding(0, 0, 16, 0)
        }
        val btnPlay = Button(this).apply {
            text = "▶ 运行 (Play)"
            setBackgroundColor(Color.parseColor("#059669"))
            setTextColor(Color.WHITE)
            setOnClickListener {
                if (runner.isRunning() && runner.isPaused) {
                    runner.isPaused = false
                    appendLog("▶ 继续运行程序")
                } else {
                    runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = false)
                }
            }
        }
        val btnPause = Button(this).apply {
            text = "⏸ 暂停"
            setOnClickListener {
                runner.isPaused = true
                appendLog("⏸ 程序已暂停")
            }
        }
        val btnStep = Button(this).apply {
            text = "⏭ 单步"
            setOnClickListener {
                runner.start(lifecycleScope, edProgram.text.toString(), startLine = currentPpLine, singleStep = true)
            }
        }
        val btnPpMain = Button(this).apply {
            text = "PP 移至 Main"
            setOnClickListener {
                if (!runner.isRunning()) {
                    currentPpLine = 1
                    lblPpInfo.text = "PP 指针: 第 1 行"
                }
            }
        }
        val btnStopProg = Button(this).apply {
            text = "⏹ 停止"
            setBackgroundColor(Color.parseColor("#DC2626"))
            setTextColor(Color.WHITE)
            setOnClickListener { runner.stop() }
        }
        progCtrlBar.addView(lblPpInfo)
        progCtrlBar.addView(btnPlay)
        progCtrlBar.addView(btnPause)
        progCtrlBar.addView(btnStep)
        progCtrlBar.addView(btnPpMain)
        progCtrlBar.addView(btnStopProg)
        tab1.addView(progCtrlBar)

        val insBar = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        insBar.addView(Button(this).apply {
            text = "+ 插入 MOVJ"
            textSize = 11f
            setOnClickListener {
                appendProgramLine("MOVJ(${"%.1f".format(qCurr[0])}, ${"%.1f".format(qCurr[1])}, ${"%.1f".format(qCurr[2])}, ${"%.1f".format(qCurr[3])}, 60)")
            }
        })
        insBar.addView(Button(this).apply {
            text = "+ 插入 MOVL"
            textSize = 11f
            setOnClickListener {
                appendProgramLine("MOVL(${"%.1f".format(qCurr[0])}, ${"%.1f".format(qCurr[1])}, ${"%.1f".format(qCurr[2])}, ${"%.1f".format(qCurr[3])}, v40)")
            }
        })
        insBar.addView(Button(this).apply {
            text = "+ 插入 GRIPPER"
            textSize = 11f
            setOnClickListener { appendProgramLine("GRIPPER($gripperPct)") }
        })
        insBar.addView(Button(this).apply {
            text = "+ 插入 HOME"
            textSize = 11f
            setOnClickListener { appendProgramLine("HOME(v60)") }
        })
        insBar.addView(Button(this).apply {
            text = "恢复示例程序"
            textSize = 11f
            setOnClickListener { edProgram.setText(defaultDemoProgram) }
        })
        tab1.addView(insBar)

        edProgram = EditText(this).apply {
            setText(getPrefs().getString("saved_program", defaultDemoProgram))
            typeface = Typeface.MONOSPACE
            textSize = 13f
            gravity = Gravity.TOP or Gravity.START
            setBackgroundColor(Color.parseColor("#F8FAFC"))
            setPadding(14, 12, 14, 12)
        }
        tab1.addView(edProgram, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        tabFlipper.addView(tab1)

        // ==================== TAB 2: PLC MODBUS CONSOLE ====================
        val tab2 = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(16, 14, 16, 14)
            setBackgroundColor(Color.WHITE)
        }
        val plcCfgRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val spPlcMode = Spinner(this).apply {
            adapter = ArrayAdapter(
                this@MainActivity,
                android.R.layout.simple_spinner_dropdown_item,
                listOf("Android 直连 Modbus TCP (网口/Wi-Fi)", "R3/ESP32 主站代读写 TCP (W5500)")
            )
        }
        val edPlcIp = EditText(this).apply { setText(plc.tcpIp); textSize = 13f }
        val edPlcPort = EditText(this).apply { setText(plc.tcpPort.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f }
        val edPlcId = EditText(this).apply { setText(plc.slaveId.toString()); inputType = InputType.TYPE_CLASS_NUMBER; textSize = 13f }
        val btnApplyPlc = Button(this).apply {
            text = "应用 PLC 配置"
            setOnClickListener {
                plc.mode = if (spPlcMode.selectedItemPosition == 0) PlcModbusClient.Mode.DIRECT_TCP else PlcModbusClient.Mode.BOARD_RELAY_TCP
                plc.tcpIp = edPlcIp.text.toString().trim()
                plc.tcpPort = edPlcPort.text.toString().toIntOrNull() ?: 502
                plc.slaveId = edPlcId.text.toString().toIntOrNull() ?: 1
                plc.close()
                appendLog("⚙ 已更新 PLC 配置: ${plc.mode} -> ${plc.tcpIp}:${plc.tcpPort} (ID=${plc.slaveId})")
            }
        }
        plcCfgRow.addView(spPlcMode)
        plcCfgRow.addView(space(8))
        plcCfgRow.addView(TextView(this).apply { text = "PLC IP:" })
        plcCfgRow.addView(edPlcIp, LinearLayout.LayoutParams(240, LinearLayout.LayoutParams.WRAP_CONTENT))
        plcCfgRow.addView(TextView(this).apply { text = "端口:" })
        plcCfgRow.addView(edPlcPort, LinearLayout.LayoutParams(110, LinearLayout.LayoutParams.WRAP_CONTENT))
        plcCfgRow.addView(TextView(this).apply { text = "站号:" })
        plcCfgRow.addView(edPlcId, LinearLayout.LayoutParams(90, LinearLayout.LayoutParams.WRAP_CONTENT))
        plcCfgRow.addView(btnApplyPlc)
        tab2.addView(plcCfgRow)

        val plcRwRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val edRegAddr = EditText(this).apply { setText("0"); inputType = InputType.TYPE_CLASS_NUMBER }
        val edRegVal = EditText(this).apply { setText("1"); inputType = InputType.TYPE_CLASS_NUMBER }
        val btnReadHr = Button(this).apply {
            text = "读保持寄存器 (FC03)"
            setOnClickListener {
                val addr = edRegAddr.text.toString().toIntOrNull() ?: 0
                lifecycleScope.launch(Dispatchers.IO) {
                    val (vals, isSim) = plc.readHolding(addr, 4)
                    withContext(Dispatchers.Main) {
                        val msg = if (vals.isEmpty()) "❌ 读取 HR$addr..${addr + 3} 失败" else "✅ HR$addr..${addr + 3} = $vals ${if (isSim) "(仿真)" else ""}"
                        tvPlcResult.text = msg
                        appendLog(msg)
                    }
                }
            }
        }
        val btnWriteHr = Button(this).apply {
            text = "写寄存器 (FC06)"
            setOnClickListener {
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
            }
        }
        val btnWriteCoil = Button(this).apply {
            text = "写线圈 ON (FC05)"
            setOnClickListener {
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
            }
        }
        plcRwRow.addView(TextView(this).apply { text = "地址:" })
        plcRwRow.addView(edRegAddr, LinearLayout.LayoutParams(100, LinearLayout.LayoutParams.WRAP_CONTENT))
        plcRwRow.addView(TextView(this).apply { text = "写入值:" })
        plcRwRow.addView(edRegVal, LinearLayout.LayoutParams(120, LinearLayout.LayoutParams.WRAP_CONTENT))
        plcRwRow.addView(btnReadHr)
        plcRwRow.addView(btnWriteHr)
        plcRwRow.addView(btnWriteCoil)
        tab2.addView(plcRwRow)

        tvPlcResult = TextView(this).apply {
            text = "PLC 通信状态：就绪"
            typeface = Typeface.MONOSPACE
            textSize = 13f
            setBackgroundColor(Color.parseColor("#F1F5F9"))
            setPadding(16, 14, 16, 14)
        }
        tab2.addView(tvPlcResult)
        tabFlipper.addView(tab2)

        // ==================== TAB 3: CONTROLLER EVENT LOG ====================
        val tab3 = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(10, 10, 10, 10)
            setBackgroundColor(Color.WHITE)
        }
        tab3.addView(Button(this).apply {
            text = "清空日志"
            setOnClickListener { tvLog.text = "" }
        })
        logScroll = ScrollView(this)
        tvLog = TextView(this).apply {
            typeface = Typeface.MONOSPACE
            textSize = 12f
            setTextColor(Color.parseColor("#1E293B"))
            setPadding(10, 10, 10, 10)
        }
        logScroll.addView(tvLog)
        tab3.addView(logScroll, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        tabFlipper.addView(tab3)

        root.addView(tabFlipper, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f))
        selectTab(0)
        return root
    }

    @SuppressLint("ClickableViewAccessibility")
    private fun makeHoldJogButton(axis: Int, dir: Int): Button {
        return Button(this).apply {
            textSize = 13f
            setTypeface(null, Typeface.BOLD)
            setOnTouchListener { v, event ->
                when (event.actionMasked) {
                    MotionEvent.ACTION_DOWN -> {
                        if (potMode) {
                            appendLog("⚠ 当前处于电位器手轮接管模式，请先关闭顶栏[电位器]开关再点动")
                            return@setOnTouchListener true
                        }
                        if (estopActive || runner.isRunning()) return@setOnTouchListener true
                        v.isPressed = true
                        activeJogAxis = axis
                        activeJogDir = dir
                        performSingleJogStep(axis, dir)
                        mainHandler.postDelayed(jogRepeatRunnable, 220L)
                        true
                    }
                    MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                        v.isPressed = false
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
                updateStatusPill("⚠ 防撞限位拦截: $axName 已达极限", "#78350F", "#FDE68A")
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
                updateStatusPill("⚠ 限位拦截: ${ik.message}", "#78350F", "#FDE68A")
                return
            }
            qCurr = ik.qDeg
        }
        syncToHardware()
        updateAllDisplays()
    }

    private fun toggleBoardConnection(modeIdx: Int, ip: String, port: Int) {
        if (board.connected) {
            runner.stop()
            potMode = false
            btnPotMode.text = "🎛 电位器: 关"
            board.disconnect()
            btnConnect.text = "连接板卡"
            updateStatusPill("● 离线仿真 (Motors SIM)", "#1E3A5F", "#93C5FD")
            appendLog("🔌 已断开与控制板的连接")
            return
        }
        getPrefs().edit().putString("board_ip", ip.trim()).putInt("board_port", port).apply()
        btnConnect.isEnabled = false
        lifecycleScope.launch(Dispatchers.IO) {
            try {
                if (modeIdx == 0) {
                    board.connectUdp(ip, port)
                } else {
                    board.connectModbusTcp(ip, port, 1)
                }
                withContext(Dispatchers.Main) {
                    btnConnect.isEnabled = true
                    btnConnect.text = "断开板卡"
                    estopActive = false
                    val bName = if (board.isEsp32) "ESP32-S3" else "Uno R3"
                    val tag = if (modeIdx == 0) "UDP $ip:$port" else "MB-TCP $ip:$port"
                    updateStatusPill("● $bName ON ($tag)", "#064E3B", "#6EE7B7")
                    appendLog("✅ 已连接 $bName 控制板 ($tag, ADC量程=${board.adcMax.toInt()})")
                    syncToHardware()
                }
            } catch (e: Exception) {
                withContext(Dispatchers.Main) {
                    btnConnect.isEnabled = true
                    appendLog("❌ 连接失败: ${e.message}")
                    Toast.makeText(this@MainActivity, e.message ?: "连接失败", Toast.LENGTH_LONG).show()
                }
            }
        }
    }

    private fun togglePotentiometerMode() {
        if (!board.connected) {
            Toast.makeText(this, "请先通过 Wi-Fi UDP 或 Modbus TCP 连接控制板", Toast.LENGTH_SHORT).show()
            return
        }
        val targetState = !potMode
        lifecycleScope.launch(Dispatchers.IO) {
            val ok = board.setPotentiometerMode(targetState)
            withContext(Dispatchers.Main) {
                if (ok) {
                    potMode = targetState
                    btnPotMode.text = if (potMode) "🎛 电位器: 开" else "🎛 电位器: 关"
                    if (potMode) {
                        estopActive = false
                        updateStatusPill("🎛 电位器手轮接管中 (A0~A4 同步3D)", "#92400E", "#FDE68A")
                        appendLog("🎛 已开启外置 5 路电位器同步控制 (A0~A4 -> 舵机 + 3D孪生)")
                    } else {
                        updateStatusPill("● 控制板在线", "#064E3B", "#6EE7B7")
                        appendLog("🎛 已关闭外置电位器接管")
                    }
                } else {
                    appendLog("⚠ 切换电位器模式未收到控制板应答，请确认已烧录 v13+ 固件")
                }
            }
        }
    }

    private fun onPotTelemetryReceived(adcs: IntArray) {
        if (!potMode || adcs.size < 5) return
        lblPotAdc.text = "电位器 ADC | A0:${adcs[0]}  A1:${adcs[1]}  A2:${adcs[2]}  A3:${adcs[3]}  A4:${adcs[4]}"
        val maxF = maxOf(1023.0, board.adcMax)
        val maxI = maxF.roundToInt()
        val qNew = qCurr.copyOf()
        for (i in 0..3) {
            val raw = if (potInvChecks[i].isChecked) (maxI - adcs[i]) else adcs[i]
            val servoDeg = (raw / maxF) * kin.servoMaxAngle
            val kinDeg = (servoDeg - kin.jointOffsets[i]) * kin.jointDirs[i]
            qNew[i] = kinDeg.coerceIn(kin.jointLimits[i][0], kin.jointLimits[i][1])
        }
        val rawG = if (potInvChecks[4].isChecked) (maxI - adcs[4]) else adcs[4]
        val grip = ((rawG / maxF) * 100.0).roundToInt().coerceIn(0, 100)
        qCurr = qNew
        gripperPct = grip
        sliderGrip.progress = grip
        updateAllDisplays()
    }

    private fun triggerSequentialHome() {
        if (estopActive) {
            appendLog("⚠ 急停锁定中，请先解除急停再回零")
            return
        }
        if (potMode) {
            potMode = false
            btnPotMode.text = "🎛 电位器: 关"
        }
        runner.start(lifecycleScope, "HOME($globalSpeedPct)", startLine = 1, singleStep = false)
    }

    private fun triggerEmergencyStop() {
        runner.stop()
        estopActive = true
        potMode = false
        btnPotMode.text = "🎛 电位器: 关"
        updateStatusPill("🛑 急停锁定 E-STOP", "#7F1D1D", "#FCA5A5")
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
        lblPose.text = "TCP[${kin.tcpName}] | X:${"%.1f".format(pv[0])} Y:${"%.1f".format(pv[1])} Z:${"%.1f".format(pv[2])}mm | Pitch:${"%.1f".format(pv[3])}°"
        lblJoints.text = "关节 | J1:${"%.1f".format(qCurr[0])}° J2:${"%.1f".format(qCurr[1])}° J3:${"%.1f".format(qCurr[2])}° J4:${"%.1f".format(qCurr[3])}° | 夹爪:$gripperPct%"
        glView.updateScene(frames, activeFrame, tUser, extractWaypointsXyz(), gripperPct.toDouble(), flange)
    }

    private fun appendProgramLine(stmt: String) {
        val cur = edProgram.text.toString().trimEnd()
        edProgram.setText(if (cur.isEmpty()) stmt else "$cur\n$stmt")
    }

    private fun updateStatusPill(text: String, bgHex: String, fgHex: String) {
        lblStatusPill.text = text
        lblStatusPill.setBackgroundColor(Color.parseColor(bgHex))
        lblStatusPill.setTextColor(Color.parseColor(fgHex))
    }

    private fun appendLog(msg: String) {
        val ts = SimpleDateFormat("HH:mm:ss", Locale.getDefault()).format(Date())
        tvLog.append("[$ts] $msg\n")
        logScroll.post { logScroll.fullScroll(View.FOCUS_DOWN) }
    }

    private fun space(dp: Int): View = View(this).apply {
        layoutParams = LinearLayout.LayoutParams(dp, dp)
    }

    private fun getPrefs() = getSharedPreferences("omnicore_pendant_prefs", Context.MODE_PRIVATE)

    private fun saveSettings() {
        getPrefs().edit()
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
        appendLog("💾 已保存 TCP [${kin.tcpName}] 与 J4 防撞软限位 [${kin.jointLimits[3][0]}°, ${kin.jointLimits[3][1]}°]")
    }

    private fun loadSavedSettings() {
        val p = getPrefs()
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
