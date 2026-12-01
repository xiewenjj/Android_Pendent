package com.omnicore.robotpendant

import android.app.AlertDialog
import android.content.Context
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.text.InputType
import android.view.Gravity
import android.view.View
import android.widget.*
import kotlin.math.abs
import kotlin.math.roundToInt

class TcpCalibrationDialog(
    private val context: Context,
    private val kin: RobotKinematics,
    private val getCurrentQ: () -> DoubleArray,
    private val onLiveUpdated: () -> Unit,
    private val onSaveRequested: () -> Unit,
    private val onLog: (String) -> Unit
) {
    private val recordedPoses = arrayOfNulls<DoubleArray>(4)

    private fun dp(v: Int): Int = (v * context.resources.displayMetrics.density).roundToInt()

    private fun cardBg(fillHex: String, strokeHex: String = "#CBD5E1", radiusDp: Int = 10): GradientDrawable {
        return GradientDrawable().apply {
            setColor(Color.parseColor(fillHex))
            setStroke(dp(1), Color.parseColor(strokeHex))
            cornerRadius = dp(radiusDp).toFloat()
        }
    }

    fun show() {
        val scroll = ScrollView(context).apply {
            setBackgroundColor(Color.parseColor("#F1F5F9"))
        }
        val root = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(dp(14), dp(12), dp(14), dp(12))
        }
        scroll.addView(root)

        val tip = TextView(context).apply {
            text = "• 修改 TCP 偏置 / 三轴模板 / J4 零位 / J1~J4 防撞软限位后点击【保存并应用】立即生效。\n" +
                   "• 默认已锁定 J3≤+30°（防小臂撞大臂）与 J4≤+5°（防腕部撞小臂），可按实物实测微调。"
            textSize = 11.5f
            setTextColor(Color.parseColor("#1E3A5F"))
            background = cardBg("#EFF6FF", "#BFDBFE", 8)
            setPadding(dp(10), dp(8), dp(10), dp(8))
        }
        root.addView(tip)

        val numDecSigned = InputType.TYPE_CLASS_NUMBER or InputType.TYPE_NUMBER_FLAG_DECIMAL or InputType.TYPE_NUMBER_FLAG_SIGNED

        // Card 1: TCP Offset, Orientation Preset & J4 Zero
        val card1 = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            background = cardBg("#FFFFFF", "#E2E8F0", 10)
            setPadding(dp(10), dp(8), dp(10), dp(10))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(8)
            }
        }
        card1.addView(sectionHeader("1. 工具 TCP 偏置、轴向模板与 J4 机械零位"))

        val row1 = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        val edName = makeEditText(kin.tcpName, InputType.TYPE_CLASS_TEXT)
        val spPreset = Spinner(context).apply {
            adapter = ArrayAdapter(
                context,
                android.R.layout.simple_spinner_dropdown_item,
                RobotKinematics.TCP_PRESETS.map { it.label }
            )
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.8f)
        }
        row1.addView(makeLabeledField("工具名称", edName, 1.0f))
        row1.addView(spPreset)
        card1.addView(row1)

        val rowXyz = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        val edTx = makeEditText("%.2f".format(kin.tcpXyz[0]), numDecSigned)
        val edTy = makeEditText("%.2f".format(kin.tcpXyz[1]), numDecSigned)
        val edTz = makeEditText("%.2f".format(kin.tcpXyz[2]), numDecSigned)
        rowXyz.addView(makeLabeledField("TCP X (mm)", edTx, 1f))
        rowXyz.addView(makeLabeledField("TCP Y (mm)", edTy, 1f))
        rowXyz.addView(makeLabeledField("TCP Z (mm)", edTz, 1f))
        card1.addView(rowXyz)

        val rowRpy = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
        val edRx = makeEditText("%.1f".format(kin.tcpRpyDeg[0]), numDecSigned)
        val edRy = makeEditText("%.1f".format(kin.tcpRpyDeg[1]), numDecSigned)
        val edRz = makeEditText("%.1f".format(kin.tcpRpyDeg[2]), numDecSigned)
        rowRpy.addView(makeLabeledField("姿态 Rx (°)", edRx, 1f))
        rowRpy.addView(makeLabeledField("姿态 Ry (°)", edRy, 1f))
        rowRpy.addView(makeLabeledField("姿态 Rz (°)", edRz, 1f))
        card1.addView(rowRpy)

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

        val edJ4Zero = makeEditText("%.1f".format(kin.zeroPoseDeg[3]), numDecSigned)
        val limLoEds = Array(4) { i -> makeEditText("%.1f".format(kin.jointLimits[i][0]), numDecSigned) }
        val limHiEds = Array(4) { i -> makeEditText("%.1f".format(kin.jointLimits[i][1]), numDecSigned) }

        val rowJ4Zero = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
        }
        rowJ4Zero.addView(makeLabeledField("J4 零位角 (°)", edJ4Zero, 1.0f))
        rowJ4Zero.addView(makePillBtn("设为 0° (顺直+防撞)", "#E2E8F0", "#0F172A") {
            edJ4Zero.setText("0.0")
            val (lo, hi) = RobotKinematics.computeSafeJ4Limits(0.0, 95.0)
            limLoEds[3].setText("%.1f".format(lo))
            limHiEds[3].setText("%.1f".format(hi))
        }, LinearLayout.LayoutParams(0, dp(34), 1.1f).apply { leftMargin = dp(4) })
        rowJ4Zero.addView(makePillBtn("设为 90° (朝下+防撞)", "#E2E8F0", "#0F172A") {
            edJ4Zero.setText("90.0")
            val (lo, hi) = RobotKinematics.computeSafeJ4Limits(90.0, 95.0)
            limLoEds[3].setText("%.1f".format(lo))
            limHiEds[3].setText("%.1f".format(hi))
        }, LinearLayout.LayoutParams(0, dp(34), 1.1f).apply { leftMargin = dp(4) })
        card1.addView(rowJ4Zero)
        root.addView(card1)

        // Card 2: J1~J4 Full Joint Soft-Limit Anti-Collision Panel
        val cardLim = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            background = cardBg("#FFFFFF", "#E2E8F0", 10)
            setPadding(dp(10), dp(8), dp(10), dp(10))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(8)
            }
        }
        cardLim.addView(sectionHeader("2. J1~J4 全轴防撞软限位（防小臂撞大臂 / 防腕部撞小臂）"))

        val axisLabels = listOf("J1 底座", "J2 大臂", "J3 小臂", "J4 腕俯仰")
        for (pairRow in 0..1) {
            val r = LinearLayout(context).apply { orientation = LinearLayout.HORIZONTAL }
            for (col in 0..1) {
                val ax = pairRow * 2 + col
                r.addView(makeLabeledField("${axisLabels[ax]} 下限(°)", limLoEds[ax], 1f))
                r.addView(makeLabeledField("${axisLabels[ax]} 上限(°)", limHiEds[ax], 1f))
            }
            cardLim.addView(r)
        }

        val capRow = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(6)
            }
        }
        capRow.addView(makePillBtn("当前J3设上限", "#FEF3C7", "#92400E") {
            limHiEds[2].setText("%.1f".format(getCurrentQ()[2]))
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        capRow.addView(View(context).apply { layoutParams = LinearLayout.LayoutParams(dp(5), dp(1)) })
        capRow.addView(makePillBtn("当前J3设下限", "#FEF3C7", "#92400E") {
            limLoEds[2].setText("%.1f".format(getCurrentQ()[2]))
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        capRow.addView(View(context).apply { layoutParams = LinearLayout.LayoutParams(dp(5), dp(1)) })
        capRow.addView(makePillBtn("当前J4设上限", "#FFEDD5", "#9A3412") {
            limHiEds[3].setText("%.1f".format(getCurrentQ()[3]))
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        capRow.addView(View(context).apply { layoutParams = LinearLayout.LayoutParams(dp(5), dp(1)) })
        capRow.addView(makePillBtn("当前J4设下限", "#FFEDD5", "#9A3412") {
            limLoEds[3].setText("%.1f".format(getCurrentQ()[3]))
        }, LinearLayout.LayoutParams(0, dp(34), 1f))
        cardLim.addView(capRow)
        root.addView(cardLim)

        // Card 3: 4-Point TCP Auto-Calibration
        val card2 = LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            background = cardBg("#FFFFFF", "#E2E8F0", 10)
            setPadding(dp(10), dp(8), dp(10), dp(10))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(8)
            }
        }
        card2.addView(sectionHeader("3. 四点法自动标定 TCP（4 种俯仰角度触碰同一固定尖点）"))

        val ptLabels = Array(4) {
            TextView(context).apply {
                text = "未记录"
                textSize = 11f
                typeface = Typeface.MONOSPACE
                setTextColor(Color.parseColor("#64748B"))
                setPadding(dp(8), 0, dp(8), 0)
            }
        }
        for (i in 0..3) {
            val r = LinearLayout(context).apply {
                orientation = LinearLayout.HORIZONTAL
                gravity = Gravity.CENTER_VERTICAL
                layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                    topMargin = dp(4)
                }
            }
            val bRec = makePillBtn("📍 记录 P${i + 1}", "#DBEAFE", "#1E40AF") {
                val q = getCurrentQ().copyOf()
                recordedPoses[i] = q
                val pv = kin.poseVector(q)
                ptLabels[i].text = "J=[${"%.1f".format(q[0])}, ${"%.1f".format(q[1])}, ${"%.1f".format(q[2])}, ${"%.1f".format(q[3])}]° | Pitch=${"%.1f".format(pv[3])}°"
                ptLabels[i].setTextColor(Color.parseColor("#065F46"))
            }
            val bClr = makePillBtn("清除", "#F1F5F9", "#475569") {
                recordedPoses[i] = null
                ptLabels[i].text = "未记录"
                ptLabels[i].setTextColor(Color.parseColor("#64748B"))
            }
            r.addView(bRec, LinearLayout.LayoutParams(dp(92), dp(32)))
            r.addView(ptLabels[i], LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            r.addView(bClr, LinearLayout.LayoutParams(dp(56), dp(32)))
            card2.addView(r)
        }

        val chkLockY = CheckBox(context).apply {
            text = "锁定侧向偏置 Y = 0（对称夹爪推荐）"
            isChecked = true
            textSize = 11.5f
        }
        val lblResult = TextView(context).apply {
            text = "标定结果：请至少记录 3 个不同俯仰姿态的标定点（推荐 4 个）。"
            textSize = 11.5f
            typeface = Typeface.MONOSPACE
            setTextColor(Color.parseColor("#334155"))
            background = cardBg("#F8FAFC", "#E2E8F0", 6)
            setPadding(dp(10), dp(8), dp(10), dp(8))
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(6)
            }
        }
        val btnSolve = makePillBtn("⚡ 四点法计算 TCP", "#0066CC", "#FFFFFF") {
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
        val solveRow = LinearLayout(context).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT).apply {
                topMargin = dp(6)
            }
        }
        solveRow.addView(chkLockY, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
        solveRow.addView(btnSolve, LinearLayout.LayoutParams(dp(145), dp(36)))
        card2.addView(solveRow)
        card2.addView(lblResult)
        root.addView(card2)

        AlertDialog.Builder(context)
            .setTitle("🎯 工具坐标系 (TCP) 与全轴防撞软限位标定")
            .setView(scroll)
            .setPositiveButton("💾 保存并应用") { _, _ ->
                val tx = edTx.text.toString().toDoubleOrNull() ?: 0.0
                val ty = edTy.text.toString().toDoubleOrNull() ?: 0.0
                val tz = edTz.text.toString().toDoubleOrNull() ?: 65.0
                val rx = edRx.text.toString().toDoubleOrNull() ?: 0.0
                val ry = edRy.text.toString().toDoubleOrNull() ?: 0.0
                val rz = edRz.text.toString().toDoubleOrNull() ?: 180.0
                val j4z = edJ4Zero.text.toString().toDoubleOrNull() ?: 90.0
                for (i in 0..3) {
                    val lo = limLoEds[i].text.toString().toDoubleOrNull() ?: kin.jointLimits[i][0]
                    val hi = limHiEds[i].text.toString().toDoubleOrNull() ?: kin.jointLimits[i][1]
                    if (lo < hi) {
                        kin.jointLimits[i][0] = lo
                        kin.jointLimits[i][1] = hi
                    }
                }
                kin.setTcp(doubleArrayOf(tx, ty, tz), doubleArrayOf(rx, ry, rz), j4z, edName.text.toString())
                onLiveUpdated()
                onSaveRequested()
            }
            .setNeutralButton("恢复默认防撞限位") { _, _ ->
                kin.jointLimits[0][0] = -125.0; kin.jointLimits[0][1] = 125.0
                kin.jointLimits[1][0] = -85.0;  kin.jointLimits[1][1] = 85.0
                kin.jointLimits[2][0] = -110.0; kin.jointLimits[2][1] = 30.0
                kin.jointLimits[3][0] = -125.0; kin.jointLimits[3][1] = 5.0
                kin.setTcp(doubleArrayOf(0.0, 0.0, 65.0), doubleArrayOf(0.0, 0.0, 180.0), 90.0, "tool_gripper")
                onLiveUpdated()
                onSaveRequested()
            }
            .setNegativeButton("关闭", null)
            .show()
    }

    private fun makePillBtn(label: String, bgHex: String, fgHex: String, onClick: () -> Unit): TextView {
        return TextView(context).apply {
            text = label
            textSize = 11f
            setTypeface(null, Typeface.BOLD)
            gravity = Gravity.CENTER
            setTextColor(Color.parseColor(fgHex))
            background = cardBg(bgHex, bgHex, 8)
            setPadding(dp(6), dp(4), dp(6), dp(4))
            setOnClickListener { onClick() }
        }
    }

    private fun sectionHeader(title: String): TextView = TextView(context).apply {
        text = title
        textSize = 12.5f
        setTypeface(null, Typeface.BOLD)
        setTextColor(Color.parseColor("#0F172A"))
        setPadding(0, 0, 0, dp(4))
    }

    private fun makeEditText(initVal: String, inputType: Int): EditText = EditText(context).apply {
        setText(initVal)
        this.inputType = inputType
        textSize = 12.5f
        setSingleLine(true)
        background = cardBg("#F8FAFC", "#CBD5E1", 6)
        setPadding(dp(8), dp(6), dp(8), dp(6))
    }

    private fun makeLabeledField(label: String, field: View, weight: Float): LinearLayout {
        return LinearLayout(context).apply {
            orientation = LinearLayout.VERTICAL
            layoutParams = LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, weight)
            setPadding(dp(3), dp(2), dp(3), dp(2))
            addView(TextView(context).apply {
                text = label
                textSize = 10.5f
                setTextColor(Color.parseColor("#475569"))
            })
            field.layoutParams = LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
            addView(field)
        }
    }
}
