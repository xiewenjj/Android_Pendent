package com.omnicore.robotpendant

import java.io.DataInputStream
import java.io.EOFException
import java.net.ConnectException
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.NoRouteToHostException
import java.net.Socket
import java.net.SocketException
import java.net.SocketTimeoutException
import java.net.UnknownHostException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.roundToInt

data class ModbusExchangeResult(
    val ok: Boolean,
    val respPdu: ByteArray = ByteArray(0),
    val errorDetail: String = "",
    val exceptionCode: Int = 0,
    val rawTxHex: String = "",
    val rawRxHex: String = ""
)

object ModbusTcpCodec {

    fun toHex(bytes: ByteArray): String = bytes.joinToString(" ") { "%02X".format(it.toInt() and 0xFF) }

    fun exceptionCodeName(code: Int): String = when (code) {
        0x01 -> "非法功能码 (PLC不支持该功能码)"
        0x02 -> "非法数据地址 (寄存器地址越界/未映射或读取长度超限，请尝试[读单字]或核对地址)"
        0x03 -> "非法数据值 (写入数据超出PLC允许范围)"
        0x04 -> "从站设备故障 (PLC内部故障或未处于RUN运行态)"
        0x05 -> "确认 (PLC正在处理长耗时指令)"
        0x06 -> "从站设备忙 (PLC忙，请稍后重试)"
        0x0A -> "网关路径不可用"
        0x0B -> "网关目标设备无响应 (从站ID错误或下级设备离线)"
        else -> "未知 Modbus 异常码"
    }

    fun explainNetworkException(e: Throwable, ip: String, port: Int): String {
        val rawMsg = e.message ?: ""
        return when (e) {
            is ConnectException -> {
                "TCP 端口拒绝连接 (ECONNREFUSED) -> $ip:$port。\n" +
                    "常见原因：① PLC 未启用 Modbus TCP 从站(Server)服务或端口不是 $port；" +
                    "② PLC 单连接通道已被电脑/触摸屏占满；③ 防火墙拒绝。[$rawMsg]"
            }
            is SocketTimeoutException -> {
                "通信超时 (Timeout) -> $ip:$port。\n" +
                    "常见原因：① 手机与 PLC 不在同一网段或网线松动；② 5G/4G 移动数据抢占了路由；" +
                    "③ PLC 已连上但从站 ID 不匹配导致不回复报文。[$rawMsg]"
            }
            is NoRouteToHostException -> {
                "无到达目标主机的路由 (NoRouteToHost) -> $ip。\n" +
                    "请检查手机 Wi-Fi/以太网 IP 是否与 PLC 在同一子网，并确认已勾选[绑定局域网网卡]。[$rawMsg]"
            }
            is UnknownHostException -> {
                "非法 IP 或无法解析主机名: $ip [$rawMsg]"
            }
            is EOFException -> {
                "TCP 连接刚建立即被 PLC 主动断开 (EOF / RST)。\n" +
                    "常见原因：① 西门子/信捷 PLC 的 502 端口只允许 1 个主站连接，已被其他设备占满；" +
                    "② PLC 拒绝当前从站 ID（请尝试改为 1 或 255）；③ PLC 未处于 RUN 状态。"
            }
            is SecurityException -> {
                "安卓系统拒绝了局域网访问权限 (SecurityException)。请在系统设置中允许本应用的本地网络权限。[$rawMsg]"
            }
            is SocketException -> {
                val lower = rawMsg.lowercase()
                val hint = when {
                    "eperm" in lower || "eacces" in lower || "permission" in lower ->
                        "系统拦截局域网 Socket 权限 (EPERM/EACCES)，请检查应用网络权限或关闭 VPN/代理。"
                    "enetunreach" in lower || "network is unreachable" in lower ->
                        "局域网不可达 (ENETUNREACH)，请确认 Wi-Fi 或 Type-C 以太网已连上并获取到同网段 IP。"
                    "ehostunreach" in lower || "host is unreachable" in lower ->
                        "目标主机不可达 (EHOSTUNREACH)，请核对 PLC IP ($ip) 是否正确且已上电。"
                    "reset" in lower || "broken pipe" in lower ->
                        "连接被 PLC 强制重置 (Connection Reset)，请检查是否有其他主站抢占 502 端口或站号冲突。"
                    else -> "底层 Socket 异常 (${e.javaClass.simpleName})。"
                }
                "$hint [$rawMsg]"
            }
            else -> "${e.javaClass.simpleName}: $rawMsg"
        }
    }

    fun exchange(
        sock: Socket,
        tid: Int,
        unit: Int,
        pdu: ByteArray,
        ip: String = "",
        port: Int = 502
    ): ModbusExchangeResult {
        // 关键修复：将 7 字节 MBAP 头 + PDU 合并为单个连续 ADU 数组一次性发送，杜绝 TCP 分包导致 PLC 误读 FC00！
        val aduBuf = ByteBuffer.allocate(7 + pdu.size).order(ByteOrder.BIG_ENDIAN)
        aduBuf.putShort((tid and 0xFFFF).toShort())
        aduBuf.putShort(0)
        aduBuf.putShort((pdu.size + 1).toShort())
        aduBuf.put((unit and 0xFF).toByte())
        aduBuf.put(pdu)
        val adu = aduBuf.array()
        val txHex = toHex(adu)

        return try {
            try { sock.tcpNoDelay = true } catch (_: Exception) {}
            val rawIn = sock.getInputStream()
            // 发送新请求前排空旧残留字节，防止半包/错位污染
            val stale = rawIn.available()
            if (stale > 0) {
                rawIn.skip(stale.toLong())
            }

            val out = sock.getOutputStream()
            val inp = DataInputStream(rawIn)
            out.write(adu)
            out.flush()

            val hdr = ByteArray(7)
            inp.readFully(hdr)
            val rxTid = ((hdr[0].toInt() and 0xFF) shl 8) or (hdr[1].toInt() and 0xFF)
            val rxProto = ((hdr[2].toInt() and 0xFF) shl 8) or (hdr[3].toInt() and 0xFF)
            val len = ((hdr[4].toInt() and 0xFF) shl 8) or (hdr[5].toInt() and 0xFF)
            if (rxProto != 0 || len < 2 || len > 256) {
                return ModbusExchangeResult(
                    ok = false,
                    errorDetail = "收到非标准 Modbus TCP 报文头 (Proto=$rxProto, Len=$len)",
                    rawTxHex = txHex,
                    rawRxHex = toHex(hdr)
                )
            }
            val respPdu = ByteArray(len - 1)
            inp.readFully(respPdu)
            val rawAll = hdr + respPdu

            if ((respPdu[0].toInt() and 0x80) != 0) {
                val exCode = if (respPdu.size >= 2) (respPdu[1].toInt() and 0xFF) else 0
                val fc = respPdu[0].toInt() and 0x7F
                return ModbusExchangeResult(
                    ok = false,
                    respPdu = respPdu,
                    errorDetail = "PLC 返回 Modbus 异常码 0x%02X (功能码 FC%02d)：%s".format(
                        exCode, fc, exceptionCodeName(exCode)
                    ),
                    exceptionCode = exCode,
                    rawTxHex = txHex,
                    rawRxHex = toHex(rawAll)
                )
            }
            if (rxTid != (tid and 0xFFFF)) {
                return ModbusExchangeResult(
                    ok = false,
                    respPdu = respPdu,
                    errorDetail = "事务号不匹配 (发送 TID=${tid and 0xFFFF}, 收到 TID=$rxTid)",
                    rawTxHex = txHex,
                    rawRxHex = toHex(rawAll)
                )
            }
            ModbusExchangeResult(ok = true, respPdu = respPdu, rawTxHex = txHex, rawRxHex = toHex(rawAll))
        } catch (e: Exception) {
            ModbusExchangeResult(ok = false, errorDetail = explainNetworkException(e, ip, port), rawTxHex = txHex)
        }
    }
}

class RobotBoardClient(
    private val kin: RobotKinematics,
    private val lanBinder: LanNetworkBinder? = null
) {
    companion object {
        const val HEADER: Byte = 0xAA.toByte()
    }

    enum class Transport { UDP, MODBUS_TCP }

    @Volatile var connected = false
        private set
    @Volatile var transport = Transport.UDP
        private set
    @Volatile var adcMax = 1023.0
        private set
    @Volatile var isEsp32 = false
        private set
    @Volatile var forceBindLan = true
    @Volatile var lastRouteInfo = ""
        private set

    private val lock = Any()
    private var udpSock: DatagramSocket? = null
    private var udpAddr: InetAddress? = null
    private var udpPort: Int = 8888

    private var tcpSock: Socket? = null
    private var tcpIp: String = "192.168.1.177"
    private var tcpPort: Int = 502
    private var mbUnit: Int = 1
    private var mbTid: Int = 1

    var onPotTelemetry: ((IntArray) -> Unit)? = null

    fun connectUdp(ipStr: String, port: Int = 8888) {
        disconnect()
        val cleanIp = ipStr.trim()
        val addr = InetAddress.getByName(cleanIp)
        val s = DatagramSocket()
        s.soTimeout = 450
        lastRouteInfo = lanBinder?.bindUdpSocket(s, cleanIp, forceBindLan) ?: "系统默认路由"
        synchronized(lock) {
            udpSock = s
            udpAddr = addr
            udpPort = port
            transport = Transport.UDP
            connected = true
            adcMax = 1023.0
            isEsp32 = false
        }

        var ok = false
        var reply = ByteArray(0)
        for (attempt in 0..1) {
            val res = sendBinaryAndWait(0x00, ByteArray(0), waitReply = true)
            if (res.first) {
                ok = true
                reply = res.second
                break
            }
        }
        if (!ok) {
            disconnect()
            throw IllegalStateException(
                "无法通过 UDP 连接控制板 ($cleanIp:$port) [路由: $lastRouteInfo]，请检查同网段 IP 及 v13+ 固件。"
            )
        }
        if (reply.size >= 3) {
            val rawAdc = (reply[1].toInt() and 0xFF) or ((reply[2].toInt() and 0xFF) shl 8)
            adcMax = maxOf(1023, rawAdc).toDouble()
            isEsp32 = adcMax > 2000.0
        }
    }

    fun connectModbusTcp(ipStr: String, port: Int = 502, slaveId: Int = 1) {
        disconnect()
        val cleanIp = ipStr.trim()
        val (s, routeInfo) = lanBinder?.createTcpSocket(cleanIp, forceBindLan) ?: Pair(Socket(), "系统默认路由")
        lastRouteInfo = routeInfo
        try {
            s.connect(InetSocketAddress(cleanIp, port), 1500)
            s.soTimeout = 600
        } catch (e: Exception) {
            try { s.close() } catch (_: Exception) {}
            throw IllegalStateException("连接控制板失败 [$routeInfo]：\n${ModbusTcpCodec.explainNetworkException(e, cleanIp, port)}")
        }
        synchronized(lock) {
            tcpSock = s
            tcpIp = cleanIp
            tcpPort = port
            mbUnit = slaveId
            transport = Transport.MODBUS_TCP
            connected = true
        }

        val vals = mbReadHr(6, 2)
        if (vals.size < 2) {
            disconnect()
            throw IllegalStateException("Modbus TCP 已连接 ($cleanIp:$port)，但控制板(ID=$slaveId)未响应 HR6~7，请核对站号及 v13+ 固件。")
        }
        isEsp32 = (vals[0] and (1 shl 3)) != 0
        adcMax = if (vals[1] >= 1000) vals[1].toDouble() else 1023.0
    }

    fun disconnect() {
        synchronized(lock) {
            connected = false
            try { udpSock?.close() } catch (_: Exception) {}
            udpSock = null
            udpAddr = null
            try { tcpSock?.close() } catch (_: Exception) {}
            tcpSock = null
        }
    }

    private fun buildBinaryFrame(cmd: Int, payload: ByteArray): ByteArray {
        val out = ByteArray(4 + payload.size)
        out[0] = HEADER
        out[1] = (payload.size and 0xFF).toByte()
        out[2] = (cmd and 0xFF).toByte()
        var sum = (HEADER.toInt() and 0xFF) + (payload.size and 0xFF) + (cmd and 0xFF)
        for (i in payload.indices) {
            out[3 + i] = payload[i]
            sum += (payload[i].toInt() and 0xFF)
        }
        out[3 + payload.size] = (sum and 0xFF).toByte()
        return out
    }

    private fun parseUdpPacket(buf: ByteArray, len: Int): Triple<Boolean, Int, ByteArray> {
        if (len < 4 || buf[0] != HEADER) return Triple(false, 0, ByteArray(0))
        val rLen = buf[1].toInt() and 0xFF
        val rCmd = buf[2].toInt() and 0xFF
        if (rLen > 30 || len < rLen + 4) return Triple(false, 0, ByteArray(0))
        var sum = (HEADER.toInt() and 0xFF) + rLen + rCmd
        val pay = ByteArray(rLen)
        for (i in 0 until rLen) {
            pay[i] = buf[3 + i]
            sum += (pay[i].toInt() and 0xFF)
        }
        val rChk = buf[3 + rLen].toInt() and 0xFF
        return if ((sum and 0xFF) == rChk) Triple(true, rCmd, pay) else Triple(false, 0, ByteArray(0))
    }

    private fun dispatchAsync(rcmd: Int, rpay: ByteArray) {
        if (rcmd == 0x81 && rpay.size == 10) {
            val adcs = IntArray(5) { i ->
                (rpay[i * 2].toInt() and 0xFF) or ((rpay[i * 2 + 1].toInt() and 0xFF) shl 8)
            }
            onPotTelemetry?.invoke(adcs)
        }
    }

    private fun drainUdpNoLock(sock: DatagramSocket) {
        val prev = sock.soTimeout
        try {
            sock.soTimeout = 1
            val rx = ByteArray(64)
            while (true) {
                val pkt = DatagramPacket(rx, rx.size)
                sock.receive(pkt)
                val (ok, rcmd, rpay) = parseUdpPacket(pkt.data, pkt.length)
                if (ok) dispatchAsync(rcmd, rpay)
            }
        } catch (_: Exception) {
        } finally {
            try { sock.soTimeout = prev } catch (_: Exception) {}
        }
    }

    fun pollIncoming() {
        if (!connected) return
        if (transport == Transport.MODBUS_TCP) {
            val vals = mbReadHr(10, 5)
            if (vals.size == 5) {
                onPotTelemetry?.invoke(vals.toIntArray())
            }
            return
        }
        synchronized(lock) {
            val s = udpSock ?: return
            if (connected) drainUdpNoLock(s)
        }
    }

    private fun sendBinaryAndWait(cmd: Int, payload: ByteArray, waitReply: Boolean): Pair<Boolean, ByteArray> {
        if (!connected || transport != Transport.UDP) return Pair(false, ByteArray(0))
        val frame = buildBinaryFrame(cmd, payload)
        synchronized(lock) {
            val s = udpSock ?: return Pair(false, ByteArray(0))
            val addr = udpAddr ?: return Pair(false, ByteArray(0))
            return try {
                drainUdpNoLock(s)
                s.send(DatagramPacket(frame, frame.size, addr, udpPort))
                if (!waitReply) return Pair(true, ByteArray(0))

                val deadline = System.currentTimeMillis() + 500L
                val rx = ByteArray(64)
                while (System.currentTimeMillis() < deadline) {
                    val rem = maxOf(20, (deadline - System.currentTimeMillis()).toInt())
                    s.soTimeout = rem
                    val pkt = DatagramPacket(rx, rx.size)
                    try {
                        s.receive(pkt)
                    } catch (_: SocketTimeoutException) {
                        break
                    }
                    val (ok, rcmd, rpay) = parseUdpPacket(pkt.data, pkt.length)
                    if (!ok) continue
                    if (rcmd == cmd) return Pair(true, rpay)
                    dispatchAsync(rcmd, rpay)
                }
                Pair(false, ByteArray(0))
            } catch (_: Exception) {
                Pair(false, ByteArray(0))
            }
        }
    }

    // ---- Control Board Modbus TCP Methods ----
    private fun mbExchange(pdu: ByteArray): ModbusExchangeResult {
        if (!connected || transport != Transport.MODBUS_TCP) {
            return ModbusExchangeResult(false, errorDetail = "控制板未以 Modbus TCP 模式连接")
        }
        synchronized(lock) {
            if (!connected) return ModbusExchangeResult(false, errorDetail = "控制板已断开")
            mbTid = ((mbTid + 1) and 0xFFFF).let { if (it == 0) 1 else it }
            val s = tcpSock
            if (s != null && s.isConnected && !s.isClosed) {
                val res = ModbusTcpCodec.exchange(s, mbTid, mbUnit, pdu, tcpIp, tcpPort)
                if (res.ok || res.exceptionCode != 0) return res
            }
            return try {
                try { tcpSock?.close() } catch (_: Exception) {}
                val (ns, route) = lanBinder?.createTcpSocket(tcpIp, forceBindLan) ?: Pair(Socket(), "系统默认路由")
                lastRouteInfo = route
                ns.connect(InetSocketAddress(tcpIp, tcpPort), 800)
                ns.soTimeout = 500
                tcpSock = ns
                ModbusTcpCodec.exchange(ns, mbTid, mbUnit, pdu, tcpIp, tcpPort)
            } catch (e: Exception) {
                ModbusExchangeResult(false, errorDetail = ModbusTcpCodec.explainNetworkException(e, tcpIp, tcpPort))
            }
        }
    }

    fun mbReadHr(addr: Int, count: Int = 1): List<Int> {
        val cnt = count.coerceIn(1, 12)
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x03).putShort((addr and 0xFFFF).toShort()).putShort(cnt.toShort()).array()
        val res = mbExchange(pdu)
        if (!res.ok || res.respPdu.size < 2 + cnt * 2) return emptyList()
        return List(cnt) { i ->
            ((res.respPdu[2 + i * 2].toInt() and 0xFF) shl 8) or (res.respPdu[2 + i * 2 + 1].toInt() and 0xFF)
        }
    }

    fun mbWriteHr(addr: Int, value: Int): Boolean {
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x06).putShort((addr and 0xFFFF).toShort()).putShort((value and 0xFFFF).toShort()).array()
        return mbExchange(pdu).ok
    }

    fun mbWriteMultiHr(addr: Int, values: IntArray): Boolean {
        val cnt = values.size
        val pdu = ByteBuffer.allocate(6 + cnt * 2).order(ByteOrder.BIG_ENDIAN)
            .put(0x10).putShort((addr and 0xFFFF).toShort()).putShort(cnt.toShort()).put((cnt * 2).toByte())
        for (v in values) pdu.putShort((v and 0xFFFF).toShort())
        return mbExchange(pdu.array()).ok
    }

    fun mbReadCoil(addr: Int): Int {
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x01).putShort((addr and 0xFFFF).toShort()).putShort(1).array()
        val res = mbExchange(pdu)
        if (!res.ok || res.respPdu.size < 3) return 0
        return res.respPdu[2].toInt() and 0x01
    }

    fun mbWriteCoil(addr: Int, state: Boolean): Boolean {
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x05).putShort((addr and 0xFFFF).toShort()).putShort(if (state) 0xFF00.toShort() else 0x0000).array()
        return mbExchange(pdu).ok
    }

    // ---- High-level Unified Robot Actuation API ----
    fun sendJoints(qDeg: DoubleArray, gripperPct: Int): Boolean {
        val raw = IntArray(4) { i ->
            val deg = (kin.jointOffsets[i] + kin.jointDirs[i] * qDeg[i]).coerceIn(0.0, kin.servoMaxAngle)
            (deg * 100.0).roundToInt()
        }
        val grip = gripperPct.coerceIn(0, 100)
        if (transport == Transport.MODBUS_TCP) {
            return mbWriteMultiHr(0, intArrayOf(raw[0], raw[1], raw[2], raw[3], grip))
        }
        val pay = ByteBuffer.allocate(9).order(ByteOrder.LITTLE_ENDIAN)
        for (v in raw) pay.putShort(v.toShort())
        pay.put(grip.toByte())
        return sendBinaryAndWait(0x01, pay.array(), waitReply = false).first
    }

    fun setPotentiometerMode(enabled: Boolean): Boolean {
        if (transport == Transport.MODBUS_TCP) return mbWriteCoil(1, enabled)
        return sendBinaryAndWait(0x80, byteArrayOf(if (enabled) 1 else 0), waitReply = true).first
    }

    fun emergencyStop(): Boolean {
        if (transport == Transport.MODBUS_TCP) return mbWriteCoil(0, true)
        return sendBinaryAndWait(0x02, ByteArray(0), waitReply = true).first
    }

    fun pinMode(pin: Int, mode: Int): Boolean {
        if (transport == Transport.MODBUS_TCP) return true
        return sendBinaryAndWait(0x10, byteArrayOf((pin and 0xFF).toByte(), (mode and 0xFF).toByte()), waitReply = true).first
    }

    fun digitalWrite(pin: Int, value: Int): Boolean {
        if (transport == Transport.MODBUS_TCP) {
            return if (pin in 2..9) mbWriteCoil(pin, value != 0) else false
        }
        return sendBinaryAndWait(0x11, byteArrayOf((pin and 0xFF).toByte(), if (value != 0) 1 else 0), waitReply = true).first
    }

    fun digitalRead(pin: Int): Int {
        if (transport == Transport.MODBUS_TCP) {
            return if (pin in 2..9) mbReadCoil(pin) else 0
        }
        val (ok, data) = sendBinaryAndWait(0x12, byteArrayOf((pin and 0xFF).toByte()), waitReply = true)
        return if (ok && data.size >= 2) (data[1].toInt() and 0xFF) else 0
    }

    fun analogWrite(pin: Int, duty: Int): Boolean {
        val d = duty.coerceIn(0, 255)
        return sendBinaryAndWait(0x13, byteArrayOf((pin and 0xFF).toByte(), d.toByte()), waitReply = true).first
    }

    fun analogRead(pin: Int): Int {
        if (transport == Transport.MODBUS_TCP) {
            if (pin in 14..18) {
                val vals = mbReadHr(10 + (pin - 14), 1)
                return vals.firstOrNull() ?: 0
            }
            return 0
        }
        val (ok, data) = sendBinaryAndWait(0x14, byteArrayOf((pin and 0xFF).toByte()), waitReply = true)
        return if (ok && data.size >= 3) {
            (data[1].toInt() and 0xFF) or ((data[2].toInt() and 0xFF) shl 8)
        } else 0
    }

    fun pulseIn(pin: Int, state: Int, timeoutUs: Int = 30000): Long {
        val t10 = (timeoutUs / 10).coerceIn(0, 65535)
        val pay = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN)
            .put((pin and 0xFF).toByte())
            .put(if (state != 0) 1 else 0)
            .putShort(t10.toShort())
            .array()
        val (ok, data) = sendBinaryAndWait(0x15, pay, waitReply = true)
        if (!ok || data.size < 4) return 0L
        return ByteBuffer.wrap(data, 0, 4).order(ByteOrder.LITTLE_ENDIAN).int.toLong() and 0xFFFFFFFFL
    }

    fun servoWriteUs(channel: Int, us: Int): Boolean {
        val clamped = us.coerceIn(500, 2500)
        val pay = ByteBuffer.allocate(3).order(ByteOrder.LITTLE_ENDIAN)
            .put((channel and 0xFF).toByte())
            .putShort(clamped.toShort())
            .array()
        return sendBinaryAndWait(0x20, pay, waitReply = true).first
    }

    fun i2cWrite(addr: Int, reg: Int, dataBytes: ByteArray): Int {
        val pay = ByteArray(2 + dataBytes.size)
        pay[0] = (addr and 0xFF).toByte()
        pay[1] = (reg and 0xFF).toByte()
        System.arraycopy(dataBytes, 0, pay, 2, dataBytes.size)
        val (ok, data) = sendBinaryAndWait(0x30, pay, waitReply = true)
        return if (ok && data.isNotEmpty()) (data[0].toInt() and 0xFF) else -1
    }

    fun i2cRead(addr: Int, reg: Int, length: Int = 1): List<Int> {
        val pay = byteArrayOf((addr and 0xFF).toByte(), (reg and 0xFF).toByte(), (length and 0xFF).toByte())
        val (ok, data) = sendBinaryAndWait(0x31, pay, waitReply = true)
        return if (ok) data.map { it.toInt() and 0xFF } else emptyList()
    }

    fun spiTransfer(csPin: Int, txBytes: ByteArray): List<Int> {
        val pay = ByteArray(1 + txBytes.size)
        pay[0] = (csPin and 0xFF).toByte()
        System.arraycopy(txBytes, 0, pay, 1, txBytes.size)
        val (ok, data) = sendBinaryAndWait(0x40, pay, waitReply = true)
        return if (ok) data.map { it.toInt() and 0xFF } else emptyList()
    }

    fun tone(pin: Int, freq: Int, durationMs: Int = 0): Boolean {
        val pay = ByteBuffer.allocate(5).order(ByteOrder.LITTLE_ENDIAN)
            .put((pin and 0xFF).toByte())
            .putShort((freq and 0xFFFF).toShort())
            .putShort((durationMs and 0xFFFF).toShort())
            .array()
        return sendBinaryAndWait(0x50, pay, waitReply = true).first
    }

    fun noTone(pin: Int): Boolean = tone(pin, 0, 0)

    fun eepromWrite(addr: Int, value: Int): Boolean {
        val pay = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN)
            .put(1)
            .putShort((addr and 0xFFFF).toShort())
            .put((value and 0xFF).toByte())
            .array()
        return sendBinaryAndWait(0x60, pay, waitReply = true).first
    }

    fun eepromRead(addr: Int): Int {
        val pay = ByteBuffer.allocate(3).order(ByteOrder.LITTLE_ENDIAN)
            .put(0)
            .putShort((addr and 0xFFFF).toShort())
            .array()
        val (ok, data) = sendBinaryAndWait(0x60, pay, waitReply = true)
        return if (ok && data.isNotEmpty()) (data[0].toInt() and 0xFF) else 0
    }

    fun w5500ModbusRelay(ipStr: String, port: Int, unit: Int, func: Int, reg: Int, valOrCnt: Int): Pair<Boolean, ByteArray> {
        if (transport != Transport.UDP) return Pair(false, ByteArray(0))
        val parts = ipStr.trim().split(".")
        if (parts.size != 4) return Pair(false, ByteArray(0))
        val pay = ByteBuffer.allocate(12).order(ByteOrder.LITTLE_ENDIAN)
        for (p in parts) pay.put((p.toInt() and 0xFF).toByte())
        pay.putShort((port and 0xFFFF).toShort())
        pay.put((unit and 0xFF).toByte())
        pay.put((func and 0xFF).toByte())
        pay.putShort((reg and 0xFFFF).toShort())
        pay.putShort((valOrCnt and 0xFFFF).toShort())
        val (ok, data) = sendBinaryAndWait(0x70, pay.array(), waitReply = true)
        if (!ok || data.isEmpty() || (data[0].toInt() and 0xFF) != 1) return Pair(false, ByteArray(0))
        return Pair(true, data.copyOfRange(1, data.size))
    }
}

class PlcModbusClient(
    private val board: RobotBoardClient,
    private val lanBinder: LanNetworkBinder? = null
) {
    enum class Mode { DIRECT_TCP, BOARD_RELAY_TCP }

    var mode = Mode.DIRECT_TCP
    var tcpIp = "192.168.1.10"
    var tcpPort = 502
    var slaveId = 1
    @Volatile var forceBindLan = true

    @Volatile var lastErrorDetail = ""
        private set
    @Volatile var lastExceptionCode = 0
        private set
    @Volatile var lastRawTxHex = ""
        private set
    @Volatile var lastRawRxHex = ""
        private set
    @Volatile var lastRouteInfo = ""
        private set
    @Volatile var lastLatencyMs = 0L
        private set

    private val lock = Any()
    private var sock: Socket? = null
    private var tid = 1

    fun applyConfig(newMode: Mode, newIp: String, newPort: Int, newSlaveId: Int, bindLan: Boolean) {
        val cleanIp = newIp.trim()
        synchronized(lock) {
            val needReconnect = (mode != newMode || tcpIp != cleanIp || tcpPort != newPort || forceBindLan != bindLan)
            mode = newMode
            tcpIp = cleanIp
            tcpPort = newPort
            slaveId = newSlaveId
            forceBindLan = bindLan
            if (needReconnect) {
                try { sock?.close() } catch (_: Exception) {}
                sock = null
            }
        }
    }

    fun close() {
        synchronized(lock) {
            try { sock?.close() } catch (_: Exception) {}
            sock = null
        }
    }

    /** 独立 TCP 握手连通性诊断（测试后立即断开，避免占用单连接 PLC 端口） */
    fun testTcpConnection(): Pair<Boolean, String> {
        val ip = tcpIp.trim()
        val port = tcpPort
        if (ip.isBlank()) {
            return Pair(false, "❌ PLC IP 地址为空，请先输入 PLC 的局域网 IP。")
        }
        val t0 = System.currentTimeMillis()
        val (s, routeInfo) = lanBinder?.createTcpSocket(ip, forceBindLan) ?: Pair(Socket(), "系统默认路由")
        lastRouteInfo = routeInfo
        return try {
            s.connect(InetSocketAddress(ip, port), 1500)
            val dt = System.currentTimeMillis() - t0
            lastLatencyMs = dt
            val localIp = s.localAddress?.hostAddress ?: "未知"
            try { s.close() } catch (_: Exception) {}
            Pair(
                true,
                "✅ TCP 端口连通成功！\n" +
                    "目标: $ip:$port | 耗时: ${dt}ms\n" +
                    "本机路由: $routeInfo (源IP: $localIp)\n" +
                    "说明网络与 502 端口正常，若读写仍报错请查看 Modbus 异常码或从站 ID。"
            )
        } catch (e: Exception) {
            val dt = System.currentTimeMillis() - t0
            lastLatencyMs = dt
            try { s.close() } catch (_: Exception) {}
            val reason = ModbusTcpCodec.explainNetworkException(e, ip, port)
            lastErrorDetail = reason
            Pair(
                false,
                "❌ TCP 握手失败 (${dt}ms)\n" +
                    "目标: $ip:$port | 本机路由: $routeInfo\n" +
                    "错误原因: $reason"
            )
        }
    }

    private fun directExchange(ip: String, port: Int, unit: Int, pdu: ByteArray): ModbusExchangeResult {
        synchronized(lock) {
            val cleanIp = ip.trim()
            val t0 = System.currentTimeMillis()
            var lastRes = ModbusExchangeResult(false, errorDetail = "未知通信错误")
            for (attempt in 0..1) {
                var reusedExisting = false
                try {
                    var s = sock
                    if (s == null || !s.isConnected || s.isClosed) {
                        val (newSock, routeInfo) = lanBinder?.createTcpSocket(cleanIp, forceBindLan)
                            ?: Pair(Socket(), "系统默认路由")
                        lastRouteInfo = routeInfo
                        newSock.connect(InetSocketAddress(cleanIp, port), 1200)
                        newSock.soTimeout = 700
                        sock = newSock
                        s = newSock
                    } else {
                        reusedExisting = true
                    }
                    tid = ((tid + 1) and 0xFFFF).let { if (it == 0) 1 else it }
                    val res = ModbusTcpCodec.exchange(s, tid, unit, pdu, cleanIp, port)
                    lastLatencyMs = System.currentTimeMillis() - t0
                    lastRawTxHex = res.rawTxHex
                    lastRawRxHex = res.rawRxHex
                    lastExceptionCode = res.exceptionCode
                    if (res.ok) {
                        lastErrorDetail = ""
                        return res
                    }
                    lastRes = res
                    // 若 PLC 返回明确的 Modbus 异常码，TCP 本身是通的，直接返回异常码无需重连！
                    if (res.exceptionCode != 0) {
                        lastErrorDetail = res.errorDetail
                        return res
                    }
                    // 清理旧连接，若刚才复用旧连接断开则重试一次；若是全新连接被拒绝则直接汇报
                    try { sock?.close() } catch (_: Exception) {}
                    sock = null
                    if (!reusedExisting && attempt == 0) {
                        // 全新连接直接失败（如 EOF / 报文异常），再尝试一次确保不是瞬态
                        continue
                    }
                } catch (e: Exception) {
                    lastLatencyMs = System.currentTimeMillis() - t0
                    try { sock?.close() } catch (_: Exception) {}
                    sock = null
                    val detail = ModbusTcpCodec.explainNetworkException(e, cleanIp, port)
                    lastRes = ModbusExchangeResult(false, errorDetail = detail)
                    lastErrorDetail = detail
                    // 若端口明确拒绝 (ECONNREFUSED) 或权限拒绝，无需重复等待第二次
                    if (e is ConnectException || e is SecurityException || e is UnknownHostException || e is NoRouteToHostException) {
                        return lastRes
                    }
                }
            }
            lastErrorDetail = lastRes.errorDetail
            return lastRes
        }
    }

    private fun exchange(
        func: Int,
        reg: Int,
        valOrCnt: Int,
        unitOverride: Int? = null,
        ipOverride: String? = null
    ): Triple<Boolean, ByteArray, Boolean> {
        val unit = unitOverride ?: slaveId
        val targetIp = ipOverride?.trim()?.takeIf { it.isNotEmpty() } ?: tcpIp.trim()
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put((func and 0xFF).toByte())
            .putShort((reg and 0xFFFF).toShort())
            .putShort((valOrCnt and 0xFFFF).toShort())
            .array()

        lastErrorDetail = ""
        lastExceptionCode = 0
        lastRawTxHex = ""
        lastRawRxHex = ""

        return if (mode == Mode.DIRECT_TCP) {
            if (targetIp.isBlank()) {
                lastRouteInfo = "离线仿真模式 (IP为空)"
                return Triple(true, ByteArray(20), true)
            }
            if (!ipOverride.isNullOrBlank() && targetIp != tcpIp.trim()) {
                close()
            }
            val res = directExchange(targetIp, tcpPort, unit, pdu)
            if (!res.ok) Triple(false, ByteArray(0), false)
            else Triple(true, if (func == 0x01 || func == 0x03) res.respPdu.copyOfRange(2, res.respPdu.size) else byteArrayOf(1), false)
        } else {
            lastRouteInfo = "经 R3/ESP32 主站代发 (UDP 0x70)"
            if (!board.connected) {
                lastErrorDetail = "控制板未在线，已回退离线仿真"
                return Triple(true, ByteArray(20), true)
            }
            if (board.transport != RobotBoardClient.Transport.UDP) {
                lastErrorDetail = "主站代读写模式要求顶栏先以 [Wi-Fi/网口 UDP 8888] 连接控制板；若手机直连 PLC 请选[Android 直连 Modbus TCP]。"
                return Triple(false, ByteArray(0), false)
            }
            val t0 = System.currentTimeMillis()
            val (ok, data) = board.w5500ModbusRelay(targetIp, tcpPort, unit, func, reg, valOrCnt)
            lastLatencyMs = System.currentTimeMillis() - t0
            if (!ok) {
                lastErrorDetail = "R3/ESP32 控制板代读写 PLC ($targetIp:$tcpPort, ID=$unit) 失败或超时，请检查 W5500 网线及 PLC 502 端口。"
            }
            Triple(ok, data, false)
        }
    }

    fun formatLastFailure(opTitle: String): String {
        val sb = StringBuilder()
        sb.append("❌ $opTitle 失败 (${lastLatencyMs}ms)\n")
        sb.append("目标: $tcpIp:$tcpPort (ID=$slaveId) | 路由: $lastRouteInfo\n")
        sb.append("原因: ${lastErrorDetail.ifBlank { "未知通信失败" }}")
        if (lastRawTxHex.isNotBlank()) {
            sb.append("\n发送报文 HEX: $lastRawTxHex")
        }
        if (lastRawRxHex.isNotBlank()) {
            sb.append("\n原始响应 HEX: $lastRawRxHex")
        }
        return sb.toString()
    }

    fun readHolding(addr: Int, count: Int = 1, unitOverride: Int? = null, ipOverride: String? = null): Pair<List<Int>, Boolean> {
        val cnt = count.coerceIn(1, 10)
        val (ok, raw, isSim) = exchange(0x03, addr, cnt, unitOverride, ipOverride)
        if (isSim) return Pair(List(cnt) { 0 }, true)
        if (!ok || raw.size < cnt * 2) return Pair(emptyList(), false)
        return Pair(List(cnt) { i -> ((raw[i * 2].toInt() and 0xFF) shl 8) or (raw[i * 2 + 1].toInt() and 0xFF) }, false)
    }

    fun writeHolding(addr: Int, value: Int, unitOverride: Int? = null, ipOverride: String? = null): Pair<Boolean, Boolean> {
        val (ok, _, isSim) = exchange(0x06, addr, value and 0xFFFF, unitOverride, ipOverride)
        return Pair(ok, isSim)
    }

    fun readCoil(addr: Int, unitOverride: Int? = null, ipOverride: String? = null): Pair<Int, Boolean> {
        val (ok, raw, isSim) = exchange(0x01, addr, 1, unitOverride, ipOverride)
        if (isSim) return Pair(0, true)
        if (!ok || raw.isEmpty()) return Pair(-1, false)
        return Pair(raw[0].toInt() and 0x01, false)
    }

    fun writeCoil(addr: Int, state: Boolean, unitOverride: Int? = null, ipOverride: String? = null): Pair<Boolean, Boolean> {
        val (ok, _, isSim) = exchange(0x05, addr, if (state) 0xFF00 else 0x0000, unitOverride, ipOverride)
        return Pair(ok, isSim)
    }
}
