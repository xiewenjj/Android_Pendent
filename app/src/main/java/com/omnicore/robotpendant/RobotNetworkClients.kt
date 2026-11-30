package com.omnicore.robotpendant

import java.io.DataInputStream
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.Socket
import java.net.SocketTimeoutException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.roundToInt

object ModbusTcpCodec {
    fun exchange(sock: Socket, tid: Int, unit: Int, pdu: ByteArray): Pair<Boolean, ByteArray> {
        return try {
            val out = sock.getOutputStream()
            val inp = DataInputStream(sock.getInputStream())
            val mbap = ByteBuffer.allocate(7).order(ByteOrder.BIG_ENDIAN)
            mbap.putShort((tid and 0xFFFF).toShort())
            mbap.putShort(0)
            mbap.putShort((pdu.size + 1).toShort())
            mbap.put((unit and 0xFF).toByte())

            out.write(mbap.array())
            out.write(pdu)
            out.flush()

            val hdr = ByteArray(7)
            inp.readFully(hdr)
            val len = ((hdr[4].toInt() and 0xFF) shl 8) or (hdr[5].toInt() and 0xFF)
            if (len < 2 || len > 256) return Pair(false, ByteArray(0))
            val respPdu = ByteArray(len - 1)
            inp.readFully(respPdu)
            if ((respPdu[0].toInt() and 0x80) != 0) return Pair(false, ByteArray(0))
            Pair(true, respPdu)
        } catch (_: Exception) {
            Pair(false, ByteArray(0))
        }
    }
}

class RobotBoardClient(private val kin: RobotKinematics) {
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
            throw IllegalStateException("无法通过 Wi-Fi/以太网 UDP 连接控制板 ($cleanIp:$port)，请检查路由器同网段 IP 及 v13+ 固件。")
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
        val s = Socket()
        s.connect(InetSocketAddress(cleanIp, port), 1200)
        s.soTimeout = 450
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
            throw IllegalStateException("Modbus TCP 已连接，但控制板(ID=$slaveId)未响应 HR6~7，请核对站号及 v13+ 固件。")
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
    private fun mbExchange(pdu: ByteArray): Pair<Boolean, ByteArray> {
        if (!connected || transport != Transport.MODBUS_TCP) return Pair(false, ByteArray(0))
        synchronized(lock) {
            if (!connected) return Pair(false, ByteArray(0))
            mbTid = ((mbTid + 1) and 0xFFFF).let { if (it == 0) 1 else it }
            val s = tcpSock
            if (s != null && s.isConnected && !s.isClosed) {
                val res = ModbusTcpCodec.exchange(s, mbTid, mbUnit, pdu)
                if (res.first) return res
            }
            return try {
                try { tcpSock?.close() } catch (_: Exception) {}
                val ns = Socket()
                ns.connect(InetSocketAddress(tcpIp, tcpPort), 600)
                ns.soTimeout = 450
                tcpSock = ns
                ModbusTcpCodec.exchange(ns, mbTid, mbUnit, pdu)
            } catch (_: Exception) {
                Pair(false, ByteArray(0))
            }
        }
    }

    fun mbReadHr(addr: Int, count: Int = 1): List<Int> {
        val cnt = count.coerceIn(1, 12)
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x03).putShort((addr and 0xFFFF).toShort()).putShort(cnt.toShort()).array()
        val (ok, resp) = mbExchange(pdu)
        if (!ok || resp.size < 2 + cnt * 2) return emptyList()
        return List(cnt) { i ->
            ((resp[2 + i * 2].toInt() and 0xFF) shl 8) or (resp[2 + i * 2 + 1].toInt() and 0xFF)
        }
    }

    fun mbWriteHr(addr: Int, value: Int): Boolean {
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x06).putShort((addr and 0xFFFF).toShort()).putShort((value and 0xFFFF).toShort()).array()
        return mbExchange(pdu).first
    }

    fun mbWriteMultiHr(addr: Int, values: IntArray): Boolean {
        val cnt = values.size
        val pdu = ByteBuffer.allocate(6 + cnt * 2).order(ByteOrder.BIG_ENDIAN)
            .put(0x10).putShort((addr and 0xFFFF).toShort()).putShort(cnt.toShort()).put((cnt * 2).toByte())
        for (v in values) pdu.putShort((v and 0xFFFF).toShort())
        return mbExchange(pdu.array()).first
    }

    fun mbReadCoil(addr: Int): Int {
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x01).putShort((addr and 0xFFFF).toShort()).putShort(1).array()
        val (ok, resp) = mbExchange(pdu)
        if (!ok || resp.size < 3) return 0
        return resp[2].toInt() and 0x01
    }

    fun mbWriteCoil(addr: Int, state: Boolean): Boolean {
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put(0x05).putShort((addr and 0xFFFF).toShort()).putShort(if (state) 0xFF00.toShort() else 0x0000).array()
        return mbExchange(pdu).first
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

    fun digitalWrite(pin: Int, value: Int): Boolean {
        if (transport == Transport.MODBUS_TCP) {
            return if (pin in 2..9) mbWriteCoil(pin, value != 0) else false
        }
        return sendBinaryAndWait(0x11, byteArrayOf((pin and 0xFF).toByte(), if (value != 0) 1 else 0), waitReply = true).first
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

class PlcModbusClient(private val board: RobotBoardClient) {
    enum class Mode { DIRECT_TCP, BOARD_RELAY_TCP }

    var mode = Mode.DIRECT_TCP
    var tcpIp = "192.168.1.10"
    var tcpPort = 502
    var slaveId = 1

    private val lock = Any()
    private var sock: Socket? = null
    private var tid = 1

    fun close() {
        synchronized(lock) {
            try { sock?.close() } catch (_: Exception) {}
            sock = null
        }
    }

    private fun directExchange(ip: String, port: Int, unit: Int, pdu: ByteArray): Pair<Boolean, ByteArray> {
        synchronized(lock) {
            for (attempt in 0..1) {
                try {
                    var s = sock
                    if (s == null || !s.isConnected || s.isClosed) {
                        s = Socket()
                        s.connect(InetSocketAddress(ip.trim(), port), 800)
                        s.soTimeout = 450
                        sock = s
                    }
                    tid = ((tid + 1) and 0xFFFF).let { if (it == 0) 1 else it }
                    val res = ModbusTcpCodec.exchange(s, tid, unit, pdu)
                    if (res.first) return res
                    try { sock?.close() } catch (_: Exception) {}
                    sock = null
                } catch (_: Exception) {
                    try { sock?.close() } catch (_: Exception) {}
                    sock = null
                }
            }
            return Pair(false, ByteArray(0))
        }
    }

    private fun exchange(func: Int, reg: Int, valOrCnt: Int, unitOverride: Int? = null): Triple<Boolean, ByteArray, Boolean> {
        val unit = unitOverride ?: slaveId
        val pdu = ByteBuffer.allocate(5).order(ByteOrder.BIG_ENDIAN)
            .put((func and 0xFF).toByte())
            .putShort((reg and 0xFFFF).toShort())
            .putShort((valOrCnt and 0xFFFF).toShort())
            .array()

        return if (mode == Mode.DIRECT_TCP) {
            if (tcpIp.isBlank()) return Triple(true, ByteArray(20), true)
            val (ok, resp) = directExchange(tcpIp, tcpPort, unit, pdu)
            if (!ok) Triple(false, ByteArray(0), false)
            else Triple(true, if (func == 0x01 || func == 0x03) resp.copyOfRange(2, resp.size) else byteArrayOf(1), false)
        } else {
            if (!board.connected) return Triple(true, ByteArray(20), true)
            val (ok, data) = board.w5500ModbusRelay(tcpIp, tcpPort, unit, func, reg, valOrCnt)
            Triple(ok, data, false)
        }
    }

    fun readHolding(addr: Int, count: Int = 1, unitOverride: Int? = null): Pair<List<Int>, Boolean> {
        val cnt = count.coerceIn(1, 10)
        val (ok, raw, isSim) = exchange(0x03, addr, cnt, unitOverride)
        if (isSim) return Pair(List(cnt) { 0 }, true)
        if (!ok || raw.size < cnt * 2) return Pair(emptyList(), false)
        return Pair(List(cnt) { i -> ((raw[i * 2].toInt() and 0xFF) shl 8) or (raw[i * 2 + 1].toInt() and 0xFF) }, false)
    }

    fun writeHolding(addr: Int, value: Int, unitOverride: Int? = null): Pair<Boolean, Boolean> {
        val (ok, _, isSim) = exchange(0x06, addr, value and 0xFFFF, unitOverride)
        return Pair(ok, isSim)
    }

    fun readCoil(addr: Int, unitOverride: Int? = null): Pair<Int, Boolean> {
        val (ok, raw, isSim) = exchange(0x01, addr, 1, unitOverride)
        if (isSim) return Pair(0, true)
        if (!ok || raw.isEmpty()) return Pair(0, false)
        return Pair(raw[0].toInt() and 0x01, false)
    }

    fun writeCoil(addr: Int, state: Boolean, unitOverride: Int? = null): Pair<Boolean, Boolean> {
        val (ok, _, isSim) = exchange(0x05, addr, if (state) 0xFF00 else 0x0000, unitOverride)
        return Pair(ok, isSim)
    }
}
