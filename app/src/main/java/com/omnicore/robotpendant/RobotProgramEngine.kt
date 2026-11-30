package com.omnicore.robotpendant

import kotlinx.coroutines.*
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.max
import kotlin.math.roundToInt

class RobotProgramEngine(
    private val kin: RobotKinematics,
    private val board: RobotBoardClient,
    private val plc: PlcModbusClient,
    private val getCurrentQ: () -> DoubleArray,
    private val getCurrentGripper: () -> Int,
    private val getGlobalSpeedPct: () -> Int,
    private val onPoseUpdated: (DoubleArray, Int) -> Unit,
    private val onLineChanged: (Int) -> Unit,
    private val onLog: (String) -> Unit,
    private val onFinished: (String) -> Unit
) {
    private var job: Job? = null
    @Volatile var isPaused = false
    @Volatile var stepOnce = false
    @Volatile var stopRequested = false

    fun isRunning(): Boolean = job?.isActive == true

    fun start(
        scope: CoroutineScope,
        codeText: String,
        startLine: Int = 1,
        singleStep: Boolean = false
    ) {
        if (isRunning()) {
            if (singleStep) {
                stepOnce = true
                isPaused = false
            }
            return
        }
        stopRequested = false
        isPaused = false
        stepOnce = singleStep

        job = scope.launch(Dispatchers.Default) {
            val lines = codeText.lines()
            var pc = (startLine - 1).coerceIn(0, maxOf(0, lines.size - 1))
            val vars = HashMap<String, Double>()
            val simTag = if (board.connected) "" else "[仿真]"

            try {
                while (pc < lines.size && isActive && !stopRequested) {
                    val raw = lines[pc].trim()
                    if (raw.isEmpty() || raw.startsWith("#")) {
                        pc++
                        continue
                    }

                    onLineChanged(pc + 1)

                    // Pause / Single-Step Gate
                    while (isPaused && !stepOnce && !stopRequested && isActive) {
                        delay(30)
                    }
                    if (stopRequested || !isActive) break
                    if (stepOnce) {
                        stepOnce = false
                        isPaused = true
                    }

                    // Handle simple `for i in range(N):` loop block
                    val forMatch = Regex("""^for\s+([A-Za-z_]\w*)\s+in\s+range\(([^)]+)\)\s*:$""").find(raw)
                    if (forMatch != null) {
                        val varName = forMatch.groupValues[1]
                        val count = evalNum(forMatch.groupValues[2], vars).roundToInt().coerceIn(0, 1000)
                        val bodyStart = pc + 1
                        var bodyEnd = bodyStart
                        while (bodyEnd < lines.size) {
                            val l = lines[bodyEnd]
                            if (l.trim().isEmpty() || l.trim().startsWith("#") || l.startsWith(" ") || l.startsWith("\t")) {
                                bodyEnd++
                            } else {
                                break
                            }
                        }
                        for (iter in 0 until count) {
                            if (stopRequested || !isActive) break
                            vars[varName] = iter.toDouble()
                            for (bIdx in bodyStart until bodyEnd) {
                                val bline = lines[bIdx].trim()
                                if (bline.isEmpty() || bline.startsWith("#")) continue
                                onLineChanged(bIdx + 1)
                                while (isPaused && !stepOnce && !stopRequested && isActive) delay(30)
                                if (stopRequested || !isActive) break
                                if (stepOnce) { stepOnce = false; isPaused = true }
                                executeSingleLine(bline, vars, simTag)
                            }
                        }
                        pc = bodyEnd
                        continue
                    }

                    executeSingleLine(raw, vars, simTag)
                    pc++
                }
                onFinished(if (stopRequested) "⏹ 程序已手动停止" else "✅ 程序执行完成")
            } catch (e: CancellationException) {
                onFinished("⏹ 程序已中断")
            } catch (e: Exception) {
                onLog("❌ 运行报错 (第 ${pc + 1} 行): ${e.message}")
                onFinished("⚠ 程序异常终止")
            }
        }
    }

    fun stop() {
        stopRequested = true
        isPaused = false
        job?.cancel()
    }

    private suspend fun executeSingleLine(line: String, vars: MutableMap<String, Double>, simTag: String) {
        // Variable assignment: `x = MODBUS_READ_HR(0, 1)` or `x = 25.0`
        val assignMatch = Regex("""^([A-Za-z_]\w*)\s*=\s*(.+)$""").find(line)
        if (assignMatch != null && !line.startsWith("if ") && !line.startsWith("while ")) {
            val vName = assignMatch.groupValues[1]
            val rhs = assignMatch.groupValues[2].trim()
            if (rhs.startsWith("MODBUS_READ_HR")) {
                val args = parseArgs(rhs)
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val cnt = evalNum(args.getOrElse(1) { "1" }, vars).roundToInt()
                val (vals, isSim) = plc.readHolding(reg, cnt)
                val tag = if (isSim) "[PLC仿真]" else "[PLC]"
                onLog(if (vals.isEmpty()) "• $tag MODBUS_READ_HR(HR$reg, cnt=$cnt) 失败: ${plc.lastErrorDetail}" else "• $tag MODBUS_READ_HR(HR$reg, cnt=$cnt) -> $vals")
                vars[vName] = vals.firstOrNull()?.toDouble() ?: 0.0
                return
            } else if (rhs.startsWith("MODBUS_READ_COIL")) {
                val args = parseArgs(rhs)
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val (v, isSim) = plc.readCoil(reg)
                val tag = if (isSim) "[PLC仿真]" else "[PLC]"
                onLog(if (v < 0) "• $tag MODBUS_READ_COIL(Coil$reg) 失败: ${plc.lastErrorDetail}" else "• $tag MODBUS_READ_COIL(Coil$reg) -> $v")
                vars[vName] = if (v < 0) 0.0 else v.toDouble()
                return
            } else if (rhs.startsWith("R3_READ_HR")) {
                val args = parseArgs(rhs)
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val cnt = evalNum(args.getOrElse(1) { "1" }, vars).roundToInt()
                val vals = if (!board.connected) List(cnt) { 0 } else board.mbReadHr(reg, cnt)
                onLog("• $simTag R3_READ_HR(HR$reg, cnt=$cnt) -> $vals")
                vars[vName] = vals.firstOrNull()?.toDouble() ?: 0.0
                return
            } else if (rhs.startsWith("R3_READ_COIL")) {
                val args = parseArgs(rhs)
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val v = if (!board.connected) 0 else board.mbReadCoil(reg)
                onLog("• $simTag R3_READ_COIL(Coil$reg) -> $v")
                vars[vName] = v.toDouble()
                return
            } else {
                vars[vName] = evalNum(rhs, vars)
                return
            }
        }

        val fnName = line.substringBefore("(").trim()
        val args = parseArgs(line)

        when (fnName) {
            "MOVJ" -> {
                if (args.size < 4) throw IllegalArgumentException("MOVJ 需要 4 个关节角 (J1~J4)")
                val qTarget = DoubleArray(4) { i ->
                    evalNum(args[i], vars).coerceIn(kin.jointLimits[i][0], kin.jointLimits[i][1])
                }
                val cmdSpd = if (args.size >= 5) parseSpeed(args[4], vars) else 100.0
                val effSpd = max(4.0, cmdSpd * (getGlobalSpeedPct().coerceIn(5, 100) / 100.0))
                val qStart = getCurrentQ()
                val maxDelta = (0..3).maxOf { abs(qTarget[it] - qStart[it]) }
                val durationSec = max(0.06, maxDelta / (effSpd * 1.4))
                val steps = max(4, ceil(durationSec / 0.025).toInt())
                onLog("▶ $simTag MOVJ -> [${qTarget.joinToString(", ") { "%.1f°".format(it) }}] (速度 ${effSpd.roundToInt()}%)")

                val grip = getCurrentGripper()
                for (s in 1..steps) {
                    if (stopRequested) return
                    while (isPaused && !stopRequested) delay(30)
                    val t = s.toDouble() / steps
                    val qInterp = DoubleArray(4) { i -> (1.0 - t) * qStart[i] + t * qTarget[i] }
                    if (board.connected) board.sendJoints(qInterp, grip)
                    onPoseUpdated(qInterp, grip)
                    delay(25)
                }
            }

            "MOVL" -> {
                if (args.size < 4) throw IllegalArgumentException("MOVL 需要 4 个关节角 (J1~J4)")
                val qTarget = DoubleArray(4) { i ->
                    evalNum(args[i], vars).coerceIn(kin.jointLimits[i][0], kin.jointLimits[i][1])
                }
                val cmdSpd = if (args.size >= 5) parseSpeed(args[4], vars) else 60.0
                val effSpd = max(4.0, cmdSpd * (getGlobalSpeedPct().coerceIn(5, 100) / 100.0))
                val qStart = getCurrentQ()
                val pv0 = kin.poseVector(qStart)
                val pv1 = kin.poseVector(qTarget)
                val distMm = kotlin.math.sqrt((pv1[0]-pv0[0])*(pv1[0]-pv0[0]) + (pv1[1]-pv0[1])*(pv1[1]-pv0[1]) + (pv1[2]-pv0[2])*(pv1[2]-pv0[2]))
                val durationSec = max(0.08, distMm / (effSpd * 1.8))
                val steps = max(5, ceil(durationSec / 0.025).toInt())
                onLog("▶ $simTag MOVL -> [${qTarget.joinToString(", ") { "%.1f°".format(it) }}] (速度 ${effSpd.roundToInt()}%)")

                var qCurr = qStart.copyOf()
                val grip = getCurrentGripper()
                for (s in 1..steps) {
                    if (stopRequested) return
                    while (isPaused && !stopRequested) delay(30)
                    val t = s.toDouble() / steps
                    val p = doubleArrayOf(
                        (1.0 - t) * pv0[0] + t * pv1[0],
                        (1.0 - t) * pv0[1] + t * pv1[1],
                        (1.0 - t) * pv0[2] + t * pv1[2]
                    )
                    val pitch = (1.0 - t) * pv0[3] + t * pv1[3]
                    val ik = kin.inverseKinematics(p, pitch, qCurr)
                    if (!ik.ok) throw IllegalStateException("MOVL 直线插补奇异/超限: ${ik.message}")
                    qCurr = ik.qDeg
                    if (board.connected) board.sendJoints(qCurr, grip)
                    onPoseUpdated(qCurr, grip)
                    delay(25)
                }
            }

            "MOVL_POSE" -> {
                if (args.size < 4) throw IllegalArgumentException("MOVL_POSE 需要 X, Y, Z, Pitch")
                val x = evalNum(args[0], vars)
                val y = evalNum(args[1], vars)
                val z = evalNum(args[2], vars)
                val pitch = evalNum(args[3], vars)
                val cmdSpd = if (args.size >= 6) parseSpeed(args[5], vars) else if (args.size == 5) parseSpeed(args[4], vars) else 60.0
                val ikEnd = kin.inverseKinematics(doubleArrayOf(x, y, z), pitch, getCurrentQ())
                if (!ikEnd.ok) throw IllegalStateException("MOVL_POSE 目标不可达: ${ikEnd.message}")
                val qLine = "MOVL(${ikEnd.qDeg[0]}, ${ikEnd.qDeg[1]}, ${ikEnd.qDeg[2]}, ${ikEnd.qDeg[3]}, $cmdSpd)"
                executeSingleLine(qLine, vars, simTag)
            }

            "GRIPPER" -> {
                val pct = evalNum(args.getOrElse(0) { "50" }, vars).roundToInt().coerceIn(0, 100)
                val q = getCurrentQ()
                if (board.connected) board.sendJoints(q, pct)
                onPoseUpdated(q, pct)
                onLog("▶ $simTag GRIPPER($pct%)")
                delay(180)
            }

            "HOME" -> {
                val cmdSpd = if (args.isNotEmpty()) parseSpeed(args[0], vars) else 60.0
                val effSpd = max(5.0, cmdSpd * (getGlobalSpeedPct().coerceIn(5, 100) / 100.0))
                onLog("🏠 $simTag HOME 逐轴顺序回零 (J4→J3→J2→J1, 速度 ${effSpd.roundToInt()}%)")
                val qWork = getCurrentQ().copyOf()
                val grip = getCurrentGripper()
                for (ax in intArrayOf(3, 2, 1, 0)) {
                    val startVal = qWork[ax]
                    val delta = abs(startVal)
                    if (delta < 0.05) continue
                    val steps = max(4, ceil((delta / (effSpd * 1.1)) / 0.025).toInt())
                    for (s in 1..steps) {
                        if (stopRequested) return
                        while (isPaused && !stopRequested) delay(30)
                        val t = s.toDouble() / steps
                        qWork[ax] = (1.0 - t) * startVal
                        if (board.connected) board.sendJoints(qWork, grip)
                        onPoseUpdated(qWork.copyOf(), grip)
                        delay(25)
                    }
                    qWork[ax] = 0.0
                }
            }

            "SET_TCP" -> {
                val tx = evalNum(args.getOrElse(0) { "0" }, vars)
                val ty = evalNum(args.getOrElse(1) { "0" }, vars)
                val tz = evalNum(args.getOrElse(2) { "65" }, vars)
                val rx = evalNum(args.getOrElse(3) { "0" }, vars)
                val ry = evalNum(args.getOrElse(4) { "0" }, vars)
                val rz = evalNum(args.getOrElse(5) { "180" }, vars)
                kin.setTcp(doubleArrayOf(tx, ty, tz), doubleArrayOf(rx, ry, rz))
                onPoseUpdated(getCurrentQ(), getCurrentGripper())
                onLog("• $simTag SET_TCP(XYZ=($tx, $ty, $tz)mm, RPY=($rx, $ry, $rz)°)")
            }

            "MODBUS_WRITE_HR" -> {
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val v = evalNum(args.getOrElse(1) { "0" }, vars).roundToInt()
                val (ok, isSim) = plc.writeHolding(reg, v)
                val tag = if (isSim) "[PLC仿真]" else "[PLC]"
                onLog(if (ok) "• $tag MODBUS_WRITE_HR(HR$reg = $v) -> 成功" else "• $tag MODBUS_WRITE_HR(HR$reg = $v) -> 失败: ${plc.lastErrorDetail}")
            }

            "MODBUS_WRITE_COIL" -> {
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val st = parseBool(args.getOrElse(1) { "0" }, vars)
                val (ok, isSim) = plc.writeCoil(reg, st)
                val tag = if (isSim) "[PLC仿真]" else "[PLC]"
                onLog(if (ok) "• $tag MODBUS_WRITE_COIL(Coil$reg = $st) -> 成功" else "• $tag MODBUS_WRITE_COIL(Coil$reg = $st) -> 失败: ${plc.lastErrorDetail}")
            }

            "R3_WRITE_HR" -> {
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val v = evalNum(args.getOrElse(1) { "0" }, vars).roundToInt()
                val ok = if (!board.connected) true else board.mbWriteHr(reg, v)
                onLog("• $simTag R3_WRITE_HR(HR$reg = $v) -> ${if (ok) "成功" else "失败"}")
            }

            "R3_WRITE_COIL" -> {
                val reg = evalNum(args.getOrElse(0) { "0" }, vars).roundToInt()
                val st = parseBool(args.getOrElse(1) { "0" }, vars)
                val ok = if (!board.connected) true else board.mbWriteCoil(reg, st)
                onLog("• $simTag R3_WRITE_COIL(Coil$reg = $st) -> ${if (ok) "成功" else "失败"}")
            }

            "digitalWrite" -> {
                val pin = evalNum(args.getOrElse(0) { "13" }, vars).roundToInt()
                val v = if (parseBool(args.getOrElse(1) { "0" }, vars)) 1 else 0
                if (board.connected) board.digitalWrite(pin, v)
                onLog("• $simTag digitalWrite(D$pin, $v)")
            }

            "delay" -> {
                val ms = evalNum(args.getOrElse(0) { "100" }, vars).toLong().coerceIn(0L, 60000L)
                var rem = ms
                while (rem > 0 && !stopRequested) {
                    while (isPaused && !stopRequested) delay(30)
                    val stepMs = minOf(50L, rem)
                    delay(stepMs)
                    rem -= stepMs
                }
            }

            "PRINT" -> {
                val msg = args.joinToString(" ") { a ->
                    val t = a.trim()
                    if ((t.startsWith("\"") && t.endsWith("\"")) || (t.startsWith("'") && t.endsWith("'"))) {
                        t.substring(1, t.length - 1)
                    } else if (vars.containsKey(t)) {
                        "%.2f".format(vars[t])
                    } else {
                        t
                    }
                }
                onLog("💬 $msg")
            }

            else -> {
                onLog("• 跳过未知指令: $line")
            }
        }
    }

    private fun parseArgs(callExpr: String): List<String> {
        val openIdx = callExpr.indexOf('(')
        val closeIdx = callExpr.lastIndexOf(')')
        if (openIdx < 0 || closeIdx <= openIdx) return emptyList()
        val inner = callExpr.substring(openIdx + 1, closeIdx).trim()
        if (inner.isEmpty()) return emptyList()
        return inner.split(",").map { it.trim() }
    }

    private fun parseSpeed(token: String, vars: Map<String, Double>): Double {
        var s = token.trim().removePrefix("speed=").trim().trim('"', '\'')
        if (s.equals("vmax", ignoreCase = true)) return 100.0
        if (s.startsWith("v", ignoreCase = true)) s = s.substring(1)
        if (s.endsWith("%")) s = s.dropLast(1)
        return evalNum(s, vars).coerceIn(5.0, 100.0)
    }

    private fun parseBool(token: String, vars: Map<String, Double>): Boolean {
        val t = token.trim()
        if (t.equals("True", ignoreCase = true) || t.equals("HIGH", ignoreCase = true)) return true
        if (t.equals("False", ignoreCase = true) || t.equals("LOW", ignoreCase = true)) return false
        return evalNum(t, vars) != 0.0
    }

    private fun evalNum(expr: String, vars: Map<String, Double>): Double {
        val s = expr.trim()
        s.toDoubleOrNull()?.let { return it }
        vars[s]?.let { return it }
        if (s.contains("+")) {
            val parts = s.split("+")
            return parts.sumOf { evalNum(it, vars) }
        }
        if (s.contains("*") && !s.startsWith("-")) {
            val parts = s.split("*")
            var prod = 1.0
            for (p in parts) prod *= evalNum(p, vars)
            return prod
        }
        return 0.0
    }
}
