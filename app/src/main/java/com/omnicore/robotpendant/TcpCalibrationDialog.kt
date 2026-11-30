package com.omnicore.robotpendant

import android.app.AlertDialog
import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.text.InputType
import android.view.Gravity
import android.view.View
import android.widget.*
import kotlin.math.abs

class TcpCalibrationDialog(
    private val context: Context,
    private val kin: RobotKinematics,
    private val getCurrentQ: () -> DoubleArray,
    private val onLiveUpdated: () -> Unit,
    private val onSaveRequested: () -> Unit,
    private val onLog: (String) -> Unit
) {
    private val recordedPoses = arrayOfNulls<DoubleArray>(4)
    private var dialog: AlertDialog? = null

    fun show() {
        val scroll = ScrollView(context)
        val root = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(24, 20, 24, 20)
        }
        scroll.addView(root)

        val tip = TextView(context).apply {
            text = "• 修改 TCP 偏置 / 轴向模板 / J4 零位角 / 软限位后实时同步 3D 视口。\n" +
                   "• 四点法标定：用实物夹爪尖端以 4 种不同俯仰角度触碰桌面同一固定尖点并记录 P1~P4。"
            textSize = 12f
            setTextColor(Color.parseColor("#1E3A5F"))
            setBackgroundColor(Color.parseColor("#F0F6FC"))
            setPadding(16, 12, 16, 12)
        }
        root.addView(tip)

        // Section 1: TCP Offset, Orientation Preset & J4 Zero
        root.addView(sectionHeader("1. 工具 TCP 偏置、三轴方向与 J4 机械零位（相对 J4 腕轴中心）"))

        val row1 = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        val edName = makeEditText(kin.tcpName, InputType.TYPE_CLASS_TEXT, 1.0f)
        val spPreset = Spinner(context).apply {
            adapter = ArrayAdapter(
                context,
                android.R.layout.simple_spinner_dropdown_item,
                RobotKinematics.TCP_PRESETS.map { it.label }
            )
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.8f)
        }
        row1.addView(makeLabeledField("工具名", edName, 1.0f))
        row1.addView(spPreset)
        root.addView(row1)

        val rowXyz = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        val edTx = makeEditText("%.2f".format(kin.tcpXyz[0]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        val edTy = makeEditText("%.2f".format(kin.tcpXyz[1]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        val edTz = makeEditText("%.2f".format(kin.tcpXyz[2]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        rowXyz.addView(makeLabeledField("TCP X (mm)", edTx, 1f))
        rowXyz.addView(makeLabeledField("TCP Y (mm)", edTy, 1f))
        rowXyz.addView(makeLabeledField("TCP Z (mm)", edTz, 1f))
        root.addView(rowXyz)

        val rowRpy = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        val edRx = makeEditText("%.1f".format(kin.tcpRpyDeg[0]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        val edRy = makeEditText("%.1f".format(kin.tcpRpyDeg[1]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        val edRz = makeEditText("%.1f".format(kin.tcpRpyDeg[2]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        rowRpy.addView(makeLabeledField("Rx (°)", edRx, 1f))
        rowRpy.addView(makeLabeledField("Ry (°)", edRy, 1f))
        rowRpy.addView(makeLabeledField("Rz (°)", edRz, 1f))
        root.addView(rowRpy)

        // Match initial preset
        var initPresetIdx = RobotKinematics.TCP_PRESETS.lastIndex
        for (i in RobotKinematics.TCP_PRESETS.indices) {
            val v = RobotKinematics.TCP_PRESETS[i].rpyDeg ?: continue
            if (abs(v[0] - kin.tcpRpyDeg[0]) < 0.2 && abs(v[1] - kin.tcpRpyDeg[1]) < 0.2 && abs(v[2] - kin.tcpRpyDeg[2]) < 0.2) {
                initPresetIdx = i
                break
            }
        }
        spPreset.setSelection(initPresetIdx)
        spPreset.onItemSelectedListener = object : AdapterView.OnItemSelectedListener {
            override fun onItemSelected(parent: AdapterView<*>?, view: View?, pos: Int, id: Long) {
                val vals = RobotKinematics.TCP_PRESETS[pos].rpyDeg ?: return
                edRx.setText("%.1f".format(vals[0]))
                edRy.setText("%.1f".format(vals[1]))
                edRz.setText("%.1f".format(vals[2]))
            }
            override fun onNothingSelected(parent: AdapterView<*>?) {}
        }

        // J4 Zero + Safe Limits Row
        val rowJ4 = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val edJ4Zero = makeEditText("%.1f".format(kin.zeroPoseDeg[3]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        val edJ4Lo = makeEditText("%.1f".format(kin.jointLimits[3][0]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)
        val edJ4Hi = makeEditText("%.1f".format(kin.jointLimits[3][1]), InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED, 1f)

        val btnJ4Safe0 = Button(context).apply {
            text = "J4零位0°+防撞限位"
            textSize = 11f
            setOnClickListener {
                edJ4Zero.setText("0.0")
                val (lo, hi) = RobotKinematics.computeSafeJ4Limits(0.0, 95.0)
                edJ4Lo.setText("%.1f".format(lo))
                edJ4Hi.setText("%.1f".format(hi))
            }
        }
        val btnJ4Safe90 = Button(context).apply {
            text = "J4零位90°+防撞限位"
            textSize = 11f
            setOnClickListener {
                edJ4Zero.setText("90.0")
                val (lo, hi) = RobotKinematics.computeSafeJ4Limits(90.0, 95.0)
                edJ4Lo.setText("%.1f".format(lo))
                edJ4Hi.setText("%.1f".format(hi))
            }
        }
        rowJ4.addView(makeLabeledField("J4零位(°)", edJ4Zero, 0.9f))
        rowJ4.addView(makeLabeledField("J4下限(°)", edJ4Lo, 0.9f))
        rowJ4.addView(makeLabeledField("J4上限(°)", edJ4Hi, 0.9f))
        rowJ4.addView(btnJ4Safe0)
        rowJ4.addView(btnJ4Safe90)
        root.addView(rowJ4)

        val rowCapJ4 = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        val btnCapLo = Button(context).apply {
            text = "以当前J4设为下限"
            textSize = 11f
            setOnClickListener { edJ4Lo.setText("%.1f".format(getCurrentQ()[3])) }
        }
        val btnCapHi = Button(context).apply {
            text = "以当前J4设为上限"
            textSize = 11f
            setOnClickListener { edJ4Hi.setText("%.1f".format(getCurrentQ()[3])) }
        }
        rowCapJ4.addView(btnCapLo)
        rowCapJ4.addView(btnCapHi)
        root.addView(rowCapJ4)

        // Section 2: 4-Point TCP Auto-Calibration
        root.addView(sectionHeader("2. 四点法自动标定 TCP（4 种俯仰角度触碰同一固定尖点）"))
        val ptLabels = Array(4) {
            TextView(context).apply {
                text = "未记录"
                textSize = 11f
                typeface = Typeface.MONOSPACE
                setTextColor(Color.parseColor("#64748B"))
                setPadding(12, 0, 12, 0)
            }
        }
        for (i in 0..3) {
            val r = LinearLayout(context).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
            }
            val bRec = Button(context).apply {
                text = "📍 记录 P${i + 1}"
                textSize = 11f
                setOnClickListener {
                    val q = getCurrentQ().copyOf()
                    recordedPoses[i] = q
                    val pv = kin.poseVector(q)
                    ptLabels[i].text = "J=[${"%.1f".format(q[0])}, ${"%.1f".format(q[1])}, ${"%.1f".format(q[2])}, ${"%.1f".format(q[3])}]° | Pitch=${"%.1f".format(pv[3])}°"
                    ptLabels[i].setTextColor(Color.parseColor("#065F46"))
                }
            }
            val bClr = Button(context).apply {
                text = "清除"
                textSize = 11f
                setOnClickListener {
                    recordedPoses[i] = null
                    ptLabels[i].text = "未记录"
                    ptLabels[i].setTextColor(Color.parseColor("#64748B"))
                }
            }
            r.addView(bRec)
            r.addView(ptLabels[i], LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            r.addView(bClr)
            root.addView(r)
        }

        val chkLockY = CheckBox(context).apply {
            text = "锁定侧向偏置 Y = 0（4轴对称夹爪推荐）"
            isChecked = true
            textSize = 12f
        }
        val lblResult = TextView(context).apply {
            text = "标定结果：请至少记录 3 个不同俯仰姿态的标定点（推荐 4 个）。"
            textSize = 12f
            typeface = Typeface.MONOSPACE
            setTextColor(Color.parseColor("#334155"))
            setBackgroundColor(Color.parseColor("#F8FAFC"))
            setPadding(14, 10, 14, 10)
        }
        val btnSolve = Button(context).apply {
            text = "⚡ 四点法计算 TCP"
            setBackgroundColor(Color.parseColor("#0066CC"))
            setTextColor(Color.WHITE)
            setOnClickListener {
                val valid = recordedPoses.filterNotNull()
                val res = kin.calibrateTcpFromPoses(valid, lockYZero = chkLockY.isChecked)
                if (!res.ok) {
                    lblResult.text = "❌ 标定失败：${res.message}"
                    lblResult.setTextColor(Color.parseColor("#B91C1C"))
                } else {
                    edTx.setText("%.2f".format(res.tcpXyz[0]))
                    edTy.setText("%.2f".format(res.tcpXyz[1]))
                    edTz.setText("%.2f".format(res.tcpXyz[2]))
                    val grade = if (res.rmsMm <= 2.0) "✅ 精度优良" else "⚠ 建议复测"
                    lblResult.text = "$grade | TCP=(${"%.2f".format(res.tcpXyz[0])}, ${"%.2f".format(res.tcpXyz[1])}, ${"%.2f".format(res.tcpXyz[2])})mm | RMS=${"%.2f".format(res.rmsMm)}mm"
                    lblResult.setTextColor(Color.parseColor("#065F46"))
                    onLog("🎯 四点法 TCP 标定完成: RMS=${"%.2f".format(res.rmsMm)}mm")
                }
            }
        }
        val solveRow = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        solveRow.addView(chkLockY, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        solveRow.addView(btnSolve)
        root.addView(solveRow)
        root.addView(lblResult)

        dialog = AlertDialog.Builder(context)
            .setTitle("🎯 工具坐标系 (TCP) 与防撞软限位标定")
            .setView(scroll)
            .setPositiveButton("💾 保存并应用") { _, _ ->
                val tx = edTx.text.toString().toDoubleOrNull() ?: 0.0
                val ty = edTy.text.toString().toDoubleOrNull() ?: 0.0
                val tz = edTz.text.toString().toDoubleOrNull() ?: 65.0
                val rx = edRx.text.toString().toDoubleOrNull() ?: 0.0
                val ry = edRy.text.toString().toDoubleOrNull() ?: 0.0
                val rz = edRz.text.toString().toDoubleOrNull() ?: 180.0
                val j4z = edJ4Zero.text.toString().toDoubleOrNull() ?: 90.0
                val lo4 = edJ4Lo.text.toString().toDoubleOrNull() ?: -125.0
                val hi4 = edJ4Hi.text.toString().toDoubleOrNull() ?: 5.0
                if (lo4 < hi4) {
                    kin.jointLimits[3][0] = lo4
                    kin.jointLimits[3][1] = hi4
                }
                kin.setTcp(doubleArrayOf(tx, ty, tz), doubleArrayOf(rx, ry, rz), j4z, edName.text.toString())
                onLiveUpdated()
                onSaveRequested()
            }
            .setNeutralButton("恢复默认") { _, _ ->
                kin.jointLimits[3][0] = -125.0
                kin.jointLimits[3][1] = 5.0
                kin.setTcp(doubleArrayOf(0.0, 0.0, 65.0), doubleArrayOf(0.0, 0.0, 180.0), 90.0, "tool_gripper")
                onLiveUpdated()
                onSaveRequested()
            }
            .setNegativeButton("关闭", null)
            .show()
    }

    private fun sectionHeader(title: String): TextView = TextView(context).apply {
        text = title
        textSize = 13f
        setTypeface(null, Typeface.BOLD)
        setTextColor(Color.parseColor("#0F172A"))
        setPadding(0, 16, 0, 6)
    }

    private fun makeEditText(initVal: String, inputType: Int, weight: Float): EditText = EditText(context).apply {
        setText(initVal)
        this.inputType = inputType
        textSize = 13f
        layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, weight)
    }

    private fun makeLabeledField(label: String, field: View, weight: Float): LinearLayout {
        return LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, weight)
            setPadding(4, 2, 4, 2)
            addView(TextView(context).apply {
                text = label
                textSize = 11f
                setTextColor(Color.parseColor("#475569"))
            })
            if (field.parent == null) {
                field.layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
                addView(field)
            }
        }
    }
}
