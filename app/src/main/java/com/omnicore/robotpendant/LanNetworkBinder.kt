package com.omnicore.robotpendant

import android.content.Context
import android.net.ConnectivityManager
import android.net.LinkAddress
import android.net.Network
import android.net.NetworkCapabilities
import android.net.NetworkRequest
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetAddress
import java.net.NetworkInterface
import java.net.Socket
import java.util.concurrent.ConcurrentHashMap

class LanNetworkBinder(context: Context) {

    private val cm = context.applicationContext.getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
    private val trackedNetworks = ConcurrentHashMap<Network, Int>() // Network -> transport type
    private val callbacks = ArrayList<ConnectivityManager.NetworkCallback>()

    init {
        registerLanCallback(NetworkCapabilities.TRANSPORT_ETHERNET)
        registerLanCallback(NetworkCapabilities.TRANSPORT_WIFI)
    }

    private fun registerLanCallback(transportType: Int) {
        try {
            // 关键：移除 NET_CAPABILITY_INTERNET，确保无外网的工控局域网 Wi-Fi / 以太网也能被捕获！
            val req = NetworkRequest.Builder()
                .addTransportType(transportType)
                .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
                .build()
            val cb = object : ConnectivityManager.NetworkCallback() {
                override fun onAvailable(network: Network) {
                    trackedNetworks[network] = transportType
                }

                override fun onLost(network: Network) {
                    trackedNetworks.remove(network)
                }
            }
            cm.registerNetworkCallback(req, cb)
            callbacks.add(cb)
        } catch (_: Exception) {
        }
    }

    fun unregister() {
        for (cb in callbacks) {
            try {
                cm.unregisterNetworkCallback(cb)
            } catch (_: Exception) {
            }
        }
        callbacks.clear()
        trackedNetworks.clear()
    }

    private data class LanCandidate(
        val network: Network,
        val transportName: String,
        val isEthernet: Boolean,
        val ipv4: String,
        val prefixLen: Int,
        val sameSubnet: Boolean
    )

    @Suppress("DEPRECATION")
    private fun collectCandidates(targetIp: String?): List<LanCandidate> {
        val targetBytes = parseIpv4Bytes(targetIp)
        val uniqueNets = LinkedHashSet<Network>()
        uniqueNets.addAll(trackedNetworks.keys)
        try {
            cm.allNetworks?.let { uniqueNets.addAll(it) }
        } catch (_: Exception) {
        }

        val list = ArrayList<LanCandidate>()
        for (net in uniqueNets) {
            val caps = try { cm.getNetworkCapabilities(net) } catch (_: Exception) { null } ?: continue
            val isEth = caps.hasTransport(NetworkCapabilities.TRANSPORT_ETHERNET)
            val isWifi = caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)
            if (!isEth && !isWifi) continue
            if (caps.hasTransport(NetworkCapabilities.TRANSPORT_CELLULAR)) continue

            val lp = try { cm.getLinkProperties(net) } catch (_: Exception) { null }
            val v4Link = lp?.linkAddresses?.firstOrNull { it.address is Inet4Address && !it.address.isLoopbackAddress }
            val ipStr = v4Link?.address?.hostAddress ?: "未分配IPv4"
            val prefix = v4Link?.prefixLength ?: 24
            val same = if (targetBytes != null && v4Link != null) {
                isSameSubnet(v4Link, targetBytes)
            } else {
                false
            }
            list.add(
                LanCandidate(
                    network = net,
                    transportName = if (isEth) "以太网" else "Wi-Fi",
                    isEthernet = isEth,
                    ipv4 = ipStr,
                    prefixLen = prefix,
                    sameSubnet = same
                )
            )
        }
        return list
    }

    fun findBestLanNetwork(targetIp: String? = null): Pair<Network?, String> {
        val candidates = collectCandidates(targetIp)
        if (candidates.isEmpty()) {
            return Pair(null, "未检测到活跃 Wi-Fi/以太网，使用系统默认路由")
        }

        // 优先级：同网段以太网 > 同网段 Wi-Fi > 任意以太网 > 任意 Wi-Fi
        val best = candidates.maxByOrNull { c ->
            var score = if (c.isEthernet) 50 else 40
            if (c.sameSubnet) score += 100
            if (c.ipv4 != "未分配IPv4") score += 10
            score
        }!!

        val subnetTag = when {
            targetIp.isNullOrBlank() -> "已绑定"
            best.sameSubnet -> "同网段已绑定"
            else -> "已绑定·注意跨网段"
        }
        return Pair(best.network, "${best.transportName} ${best.ipv4}/${best.prefixLen} ($subnetTag)")
    }

    fun createTcpSocket(targetIp: String, forceBindLan: Boolean): Pair<Socket, String> {
        if (!forceBindLan) {
            return Pair(Socket(), "系统默认路由 (未强制绑定局域网)")
        }
        val (net, info) = findBestLanNetwork(targetIp)
        if (net != null) {
            return try {
                Pair(net.socketFactory.createSocket(), info)
            } catch (e: Exception) {
                Pair(Socket(), "$info -> 绑定失败回退默认(${e.javaClass.simpleName})")
            }
        }
        return Pair(Socket(), info)
    }

    fun bindUdpSocket(udpSocket: DatagramSocket, targetIp: String, forceBindLan: Boolean): String {
        if (!forceBindLan) return "系统默认路由"
        val (net, info) = findBestLanNetwork(targetIp)
        if (net != null) {
            return try {
                net.bindSocket(udpSocket)
                info
            } catch (e: Exception) {
                "$info -> UDP绑定失败(${e.javaClass.simpleName})"
            }
        }
        return info
    }

    private fun collectSystemLanInterfaces(targetIp: String?): List<String> {
        val targetBytes = parseIpv4Bytes(targetIp)
        val out = ArrayList<String>()
        try {
            val ifaces = NetworkInterface.getNetworkInterfaces() ?: return out
            while (ifaces.hasMoreElements()) {
                val nif = ifaces.nextElement()
                if (!nif.isUp || nif.isLoopback) continue
                val n = nif.name.lowercase()
                val tag = when {
                    n.startsWith("eth") || n.startsWith("usb") -> "以太网($n)"
                    n.startsWith("ap") || n.startsWith("swlan") || n.startsWith("softap") -> "热点($n)"
                    n.startsWith("rndis") -> "USB共享($n)"
                    n.startsWith("wlan") -> "Wi-Fi($n)"
                    else -> continue
                }
                for (ia in nif.interfaceAddresses) {
                    val v4 = ia.address as? Inet4Address ?: continue
                    if (v4.isLoopbackAddress) continue
                    val prefix = ia.networkPrefixLength.toInt().coerceIn(0, 32)
                    val same = if (targetBytes != null) {
                        val mask = if (prefix == 0) 0 else (-1 shl (32 - prefix))
                        (bytesToInt(v4.address) and mask) == (bytesToInt(targetBytes) and mask)
                    } else false
                    val mark = if (same) "✓同网段" else ""
                    out.add("$tag: ${v4.hostAddress}/$prefix$mark")
                }
            }
        } catch (_: Exception) {
        }
        return out
    }

    fun describeLocalLanInterfaces(targetIp: String? = null): String {
        val candidates = collectCandidates(targetIp)
        if (candidates.isNotEmpty()) {
            return candidates.joinToString("  |  ") { c ->
                val match = if (!targetIp.isNullOrBlank() && c.sameSubnet) "✓同网段" else ""
                "${c.transportName}: ${c.ipv4}/${c.prefixLen}$match"
            }
        }
        val sysIfaces = collectSystemLanInterfaces(targetIp)
        if (sysIfaces.isNotEmpty()) {
            return sysIfaces.joinToString("  |  ")
        }
        return "未检测到 Wi-Fi / 热点 / 以太网连接（当前可能仅开启 5G/4G 移动数据）"
    }

    private fun parseIpv4Bytes(ipStr: String?): ByteArray? {
        if (ipStr.isNullOrBlank()) return null
        val parts = ipStr.trim().split(".")
        if (parts.size != 4) return null
        val out = ByteArray(4)
        for (i in 0..3) {
            val v = parts[i].toIntOrNull() ?: return null
            if (v !in 0..255) return null
            out[i] = v.toByte()
        }
        return out
    }

    private fun isSameSubnet(linkAddr: LinkAddress, targetBytes: ByteArray): Boolean {
        val localBytes = (linkAddr.address as? Inet4Address)?.address ?: return false
        val prefix = linkAddr.prefixLength.coerceIn(0, 32)
        val mask = if (prefix == 0) 0 else (-1 shl (32 - prefix))
        val localInt = bytesToInt(localBytes)
        val targetInt = bytesToInt(targetBytes)
        return (localInt and mask) == (targetInt and mask)
    }

    private fun bytesToInt(b: ByteArray): Int {
        return ((b[0].toInt() and 0xFF) shl 24) or
            ((b[1].toInt() and 0xFF) shl 16) or
            ((b[2].toInt() and 0xFF) shl 8) or
            (b[3].toInt() and 0xFF)
    }
}
