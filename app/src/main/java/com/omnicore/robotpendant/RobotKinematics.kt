package com.omnicore.robotpendant

import kotlin.math.*

data class TcpPreset(val label: String, val rpyDeg: DoubleArray?)

data class TcpCalibrationResult(
    val ok: Boolean,
    val tcpXyz: DoubleArray,
    val pRef: DoubleArray,
    val rmsMm: Double,
    val maxMm: Double,
    val message: String
)

class RobotKinematics {
    val d1 = 95.0     // 底座高度 (mm)
    val l2 = 120.0    // 大臂长度 (mm)
    val l3 = 115.0    // 小臂长度 (mm)
    var l4 = 65.0     // 兼容字段：沿法兰 +Z 的工具长度 (mm)

    val numJoints = 4
    val servoMaxAngle = 270.0
    val jointOffsets = doubleArrayOf(135.0, 135.0, 135.0, 135.0)
    val jointDirs = doubleArrayOf(1.0, 1.0, 1.0, 1.0)
    val zeroPoseDeg = doubleArrayOf(0.0, 15.0, 75.0, 90.0)

    // 防撞软限位默认值：
    // - J3 零位 75°，上限 +30° 对应相对大臂最大折角 105°，避免小臂穿模/碰撞大臂
    // - J4 零位 90°，上限 +5° 对应相对小臂最大折角 95°，避免夹爪撞击小臂
    val jointLimits = arrayOf(
        doubleArrayOf(-125.0, 125.0),
        doubleArrayOf(-85.0, 85.0),
        doubleArrayOf(-110.0, 30.0),
        doubleArrayOf(-125.0, 5.0)
    )

    var tcpName = "tool_gripper"
    var tcpXyz = doubleArrayOf(0.0, 0.0, 65.0)
    var tcpRpyDeg = doubleArrayOf(0.0, 0.0, 180.0) // 默认 ABB 标准: Z+ 沿夹爪向前, X+ 朝上

    companion object {
        val TCP_PRESETS = listOf(
            TcpPreset("ABB 标准 (Z+向前, X+朝上, Y+朝右)", doubleArrayOf(0.0, 0.0, 180.0)),
            TcpPreset("前向 X 规范 (X+向前, Z+朝上, Y+朝左)", doubleArrayOf(0.0, -90.0, 0.0)),
            TcpPreset("旧版默认 (Z+向前, X+朝下, Y+朝左)", doubleArrayOf(0.0, 0.0, 0.0)),
            TcpPreset("自定义工具姿态 (手动输入 Rx/Ry/Rz)", null)
        )

        fun computeSafeJ4Limits(j4ZeroDeg: Double, maxRelBendDeg: Double = 95.0): Pair<Double, Double> {
            var lo = max(-125.0, round((-maxRelBendDeg - j4ZeroDeg) * 10.0) / 10.0)
            var hi = min(125.0, round((maxRelBendDeg - j4ZeroDeg) * 10.0) / 10.0)
            if (lo >= hi) {
                lo = -90.0
                hi = 90.0
            }
            return Pair(lo, hi)
        }

        fun eye4(): DoubleArray = doubleArrayOf(
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
        )

        fun rx4(rad: Double): DoubleArray {
            val c = cos(rad); val s = sin(rad)
            return doubleArrayOf(
                1.0, 0.0, 0.0, 0.0,
                0.0, c, -s, 0.0,
                0.0, s, c, 0.0,
                0.0, 0.0, 0.0, 1.0
            )
        }

        fun ry4(rad: Double): DoubleArray {
            val c = cos(rad); val s = sin(rad)
            return doubleArrayOf(
                c, 0.0, s, 0.0,
                0.0, 1.0, 0.0, 0.0,
                -s, 0.0, c, 0.0,
                0.0, 0.0, 0.0, 1.0
            )
        }

        fun rz4(rad: Double): DoubleArray {
            val c = cos(rad); val s = sin(rad)
            return doubleArrayOf(
                c, -s, 0.0, 0.0,
                s, c, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
                0.0, 0.0, 0.0, 1.0
            )
        }

        fun trans4(x: Double, y: Double, z: Double): DoubleArray = doubleArrayOf(
            1.0, 0.0, 0.0, x,
            0.0, 1.0, 0.0, y,
            0.0, 0.0, 1.0, z,
            0.0, 0.0, 0.0, 1.0
        )

        fun mul4(a: DoubleArray, b: DoubleArray): DoubleArray {
            val r = DoubleArray(16)
            for (row in 0..3) {
                for (col in 0..3) {
                    var sum = 0.0
                    for (k in 0..3) {
                        sum += a[row * 4 + k] * b[k * 4 + col]
                    }
                    r[row * 4 + col] = sum
                }
            }
            return r
        }

        fun toGlFloatMatrix(rowMajor: DoubleArray): FloatArray {
            val colMajor = FloatArray(16)
            for (r in 0..3) {
                for (c in 0..3) {
                    colMajor[c * 4 + r] = rowMajor[r * 4 + c].toFloat()
                }
            }
            return colMajor
        }
    }

    fun setTcp(xyz: DoubleArray, rpyDeg: DoubleArray? = null, j4ZeroDeg: Double? = null, name: String? = null) {
        tcpXyz = doubleArrayOf(xyz[0], xyz[1], xyz[2])
        l4 = tcpXyz[2]
        if (rpyDeg != null) {
            tcpRpyDeg = doubleArrayOf(rpyDeg[0], rpyDeg[1], rpyDeg[2])
        }
        if (j4ZeroDeg != null) {
            zeroPoseDeg[3] = j4ZeroDeg
        }
        if (!name.isNullOrBlank()) {
            tcpName = name.trim()
        }
    }

    fun toolTransform(): DoubleArray {
        val rx = Math.toRadians(tcpRpyDeg[0])
        val ry = Math.toRadians(tcpRpyDeg[1])
        val rz = Math.toRadians(tcpRpyDeg[2])
        return mul4(mul4(mul4(trans4(tcpXyz[0], tcpXyz[1], tcpXyz[2]), rz4(rz)), ry4(ry)), rx4(rx))
    }

    fun forwardKinematicsFull(qDeg: DoubleArray): Pair<Array<DoubleArray>, DoubleArray> {
        val q0 = Math.toRadians(qDeg[0] + zeroPoseDeg[0])
        val q1 = Math.toRadians(qDeg[1] + zeroPoseDeg[1])
        val q2 = Math.toRadians(qDeg[2] + zeroPoseDeg[2])
        val q3 = Math.toRadians(qDeg[3] + zeroPoseDeg[3])

        val t0 = eye4()
        val t1 = mul4(rz4(q0), trans4(0.0, 0.0, d1))
        val t2 = mul4(mul4(t1, ry4(q1)), trans4(0.0, 0.0, l2))
        val t3 = mul4(mul4(t2, ry4(q2)), trans4(0.0, 0.0, l3))
        val tFlange = mul4(t3, ry4(q3))
        val tTcp = mul4(tFlange, toolTransform())
        return Pair(arrayOf(t0, t1, t2, t3, tTcp), tFlange)
    }

    fun poseVector(qDeg: DoubleArray): DoubleArray {
        val (frames, _) = forwardKinematicsFull(qDeg)
        val tTcp = frames[4]
        val qEff1 = qDeg[1] + zeroPoseDeg[1]
        val qEff2 = qDeg[2] + zeroPoseDeg[2]
        val qEff3 = qDeg[3] + zeroPoseDeg[3]
        val pitch = 90.0 - (qEff1 + qEff2 + qEff3)
        val yaw = qDeg[0] + zeroPoseDeg[0]
        return doubleArrayOf(tTcp[3], tTcp[7], tTcp[11], pitch, yaw)
    }

    fun applyFrameJog(
        qCurr: DoubleArray,
        frameMode: String,
        deltaXyz: DoubleArray,
        deltaPitch: Double,
        tUser: DoubleArray
    ): Pair<DoubleArray, Double> {
        val (frames, _) = forwardKinematicsFull(qCurr)
        val tCurr = frames[4]
        val pv = poseVector(qCurr)
        val rot = when (frameMode) {
            "Tool" -> tCurr
            "User" -> tUser
            else -> eye4()
        }
        val dx = rot[0] * deltaXyz[0] + rot[1] * deltaXyz[1] + rot[2] * deltaXyz[2]
        val dy = rot[4] * deltaXyz[0] + rot[5] * deltaXyz[1] + rot[6] * deltaXyz[2]
        val dz = rot[8] * deltaXyz[0] + rot[9] * deltaXyz[1] + rot[10] * deltaXyz[2]
        return Pair(doubleArrayOf(pv[0] + dx, pv[1] + dy, pv[2] + dz), pv[3] + deltaPitch)
    }

    data class IkResult(val ok: Boolean, val qDeg: DoubleArray, val message: String)

    fun inverseKinematics(targetXyz: DoubleArray, targetPitchDeg: Double, qInitDeg: DoubleArray): IkResult {
        val x = targetXyz[0]; val y = targetXyz[1]; val z = targetXyz[2]
        val tx = tcpXyz[0]; val ty = tcpXyz[1]; val tz = tcpXyz[2]

        val rSq = x * x + y * y
        if (rSq < ty * ty - 1e-6) {
            return IkResult(false, qInitDeg.copyOf(), "目标在工具侧向偏置死区内 (|Y_tcp|=${"%.1f".format(abs(ty))}mm)")
        }

        val rAbs = sqrt(max(0.0, rSq - ty * ty))
        val betaRad = Math.toRadians(90.0 - targetPitchDeg)
        val rTool = tx * cos(betaRad) + tz * sin(betaRad)
        val zTool = -tx * sin(betaRad) + tz * cos(betaRad)
        val zw = (z - d1) - zTool

        var bestCost = Double.POSITIVE_INFINITY
        var bestCand: DoubleArray? = null

        for (rSign in doubleArrayOf(1.0, -1.0)) {
            if (rSign < 0.0 && rAbs < 1e-4) continue
            val rTotal = rSign * rAbs
            val q1EffDeg = if (rSq < 1e-8) {
                qInitDeg[0] + zeroPoseDeg[0]
            } else {
                Math.toDegrees(atan2(y, x) - atan2(ty, rTotal))
            }

            val rw = rTotal - rTool
            val distSq = rw * rw + zw * zw
            val dist = sqrt(distSq)
            if (dist > (l2 + l3) - 1e-6 || dist < abs(l2 - l3) + 1e-6) continue

            val cosQ3 = ((distSq - l2 * l2 - l3 * l3) / (2.0 * l2 * l3)).coerceIn(-1.0, 1.0)
            for (sign in doubleArrayOf(1.0, -1.0)) {
                val q3Eff = sign * acos(cosQ3)
                val k1 = l2 + l3 * cos(q3Eff)
                val k2 = l3 * sin(q3Eff)
                val q2Eff = atan2(rw, zw) - atan2(k2, k1)
                val q4Eff = betaRad - q2Eff - q3Eff

                val candEff = doubleArrayOf(
                    q1EffDeg,
                    Math.toDegrees(q2Eff),
                    Math.toDegrees(q3Eff),
                    Math.toDegrees(q4Eff)
                )
                val cand = DoubleArray(4)
                var valid = true
                var cost = 0.0
                for (i in 0..3) {
                    var v = (candEff[i] - zeroPoseDeg[i] + 180.0) % 360.0
                    if (v < 0.0) v += 360.0
                    v -= 180.0
                    val lo = jointLimits[i][0]; val hi = jointLimits[i][1]
                    if (v < lo - 1e-4 || v > hi + 1e-4) {
                        valid = false
                        break
                    }
                    v = v.coerceIn(lo, hi)
                    cand[i] = v
                    val d = v - qInitDeg[i]
                    cost += d * d
                }
                if (valid && cost < bestCost) {
                    bestCost = cost
                    bestCand = cand
                }
            }
        }

        return if (bestCand != null) {
            IkResult(true, bestCand, "OK")
        } else {
            IkResult(false, qInitDeg.copyOf(), "超出工作空间或关节防撞软限位")
        }
    }

    fun calibrateTcpFromPoses(qList: List<DoubleArray>, lockYZero: Boolean = true): TcpCalibrationResult {
        if (qList.size < 3) {
            return TcpCalibrationResult(false, tcpXyz, doubleArrayOf(0.0, 0.0, 0.0), 0.0, 0.0, "至少需要记录 3 个不同俯仰姿态的标定点（推荐 4 个）")
        }
        val cols = if (lockYZero) 5 else 6
        val rows = qList.size * 3
        val aMat = Array(rows) { DoubleArray(cols) }
        val bVec = DoubleArray(rows)
        val flanges = ArrayList<DoubleArray>()

        for ((idx, q) in qList.withIndex()) {
            val (_, tf) = forwardKinematicsFull(q)
            flanges.add(tf)
            for (r in 0..2) {
                val rowIdx = idx * 3 + r
                if (lockYZero) {
                    aMat[rowIdx][0] = tf[r * 4 + 0]
                    aMat[rowIdx][1] = tf[r * 4 + 2]
                    aMat[rowIdx][2 + r] = -1.0
                } else {
                    aMat[rowIdx][0] = tf[r * 4 + 0]
                    aMat[rowIdx][1] = tf[r * 4 + 1]
                    aMat[rowIdx][2] = tf[r * 4 + 2]
                    aMat[rowIdx][3 + r] = -1.0
                }
                bVec[rowIdx] = -tf[r * 4 + 3]
            }
        }

        // Solve Normal Equations (A^T A + 1e-9 I) x = A^T b via Gaussian Elimination with Partial Pivoting
        val ata = Array(cols) { DoubleArray(cols) }
        val atb = DoubleArray(cols)
        for (i in 0 until cols) {
            for (j in 0 until cols) {
                var sum = 0.0
                for (k in 0 until rows) sum += aMat[k][i] * aMat[k][j]
                ata[i][j] = sum + if (i == j) 1e-8 else 0.0
            }
            var sumB = 0.0
            for (k in 0 until rows) sumB += aMat[k][i] * bVec[k]
            atb[i] = sumB
        }

        val sol = solveLinearSystem(ata, atb)
            ?: return TcpCalibrationResult(false, tcpXyz, doubleArrayOf(0.0, 0.0, 0.0), 0.0, 0.0, "矩阵奇异：各标定点的腕部俯仰角度差异太小，请让 J4 俯仰角在各点间变化 20° 以上。")

        val estTcp = if (lockYZero) doubleArrayOf(sol[0], 0.0, sol[1]) else doubleArrayOf(sol[0], sol[1], sol[2])
        val pRef = if (lockYZero) doubleArrayOf(sol[2], sol[3], sol[4]) else doubleArrayOf(sol[3], sol[4], sol[5])

        var sumSq = 0.0
        var maxErr = 0.0
        for (tf in flanges) {
            val px = tf[0] * estTcp[0] + tf[1] * estTcp[1] + tf[2] * estTcp[2] + tf[3]
            val py = tf[4] * estTcp[0] + tf[5] * estTcp[1] + tf[6] * estTcp[2] + tf[7]
            val pz = tf[8] * estTcp[0] + tf[9] * estTcp[1] + tf[10] * estTcp[2] + tf[11]
            val err = sqrt((px - pRef[0]).pow(2) + (py - pRef[1]).pow(2) + (pz - pRef[2]).pow(2))
            sumSq += err * err
            if (err > maxErr) maxErr = err
        }
        val rms = sqrt(sumSq / flanges.size)
        return TcpCalibrationResult(true, estTcp, pRef, rms, maxErr, "OK")
    }

    private fun solveLinearSystem(a: Array<DoubleArray>, b: DoubleArray): DoubleArray? {
        val n = b.size
        val m = Array(n) { i -> DoubleArray(n + 1) { j -> if (j < n) a[i][j] else b[i] } }
        for (col in 0 until n) {
            var pivot = col
            for (row in col + 1 until n) {
                if (abs(m[row][col]) > abs(m[pivot][col])) pivot = row
            }
            if (abs(m[pivot][col]) < 1e-6) return null
            val tmp = m[col]; m[col] = m[pivot]; m[pivot] = tmp
            val div = m[col][col]
            for (j in col..n) m[col][j] /= div
            for (row in 0 until n) {
                if (row != col) {
                    val factor = m[row][col]
                    for (j in col..n) m[row][j] -= factor * m[col][j]
                }
            }
        }
        return DoubleArray(n) { i -> m[i][n] }
    }

    fun computeLinkTransformsGl(
        frames: Array<DoubleArray>,
        gripperPct: Double,
        flangeFrame: DoubleArray? = null
    ): Map<String, FloatArray> {
        val t0 = frames[0]
        val t1 = frames[1]
        val t2 = frames[2]
        val t3 = frames[3]
        val t4 = frames[4]
        val halfGap = 2.0 + (gripperPct.coerceIn(0.0, 100.0) / 100.0) * 16.0
        val m4 = flangeFrame ?: mul4(t4, trans4(0.0, 0.0, -l4))

        return mapOf(
            "base" to toGlFloatMatrix(t0),
            "j1_turret" to toGlFloatMatrix(mul4(t1, trans4(0.0, 0.0, -d1))),
            "j2_arm" to toGlFloatMatrix(mul4(t2, trans4(0.0, 0.0, -l2))),
            "j3_forearm" to toGlFloatMatrix(mul4(t3, trans4(0.0, 0.0, -l3))),
            "j4_wrist" to toGlFloatMatrix(m4),
            "gripper_left" to toGlFloatMatrix(mul4(m4, trans4(0.0, halfGap, 0.0))),
            "gripper_right" to toGlFloatMatrix(mul4(m4, trans4(0.0, -halfGap, 0.0)))
        )
    }
}
