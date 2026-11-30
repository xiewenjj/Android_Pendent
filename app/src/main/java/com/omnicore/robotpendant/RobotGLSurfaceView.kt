package com.omnicore.robotpendant

import android.content.Context
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.view.GestureDetector
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import java.io.DataInputStream
import java.nio.ByteBuffer
import java.nio.ByteOrder
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10
import kotlin.math.*

class RobotGLSurfaceView(context: Context, private val kin: RobotKinematics) : GLSurfaceView(context) {

    private val renderer: RobotGLRenderer
    private val scaleDetector: ScaleGestureDetector
    private val gestureDetector: GestureDetector

    private var lastX = 0f
    private var lastY = 0f
    private var isDragging = false

    init {
        setEGLContextClientVersion(3)
        setEGLConfigChooser(8, 8, 8, 8, 24, 0)
        renderer = RobotGLRenderer(context, kin)
        setRenderer(renderer)
        renderMode = RENDERMODE_WHEN_DIRTY

        scaleDetector = ScaleGestureDetector(context, object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
            override fun onScale(detector: ScaleGestureDetector): Boolean {
                val factor = 1f / detector.scaleFactor.coerceIn(0.82f, 1.22f)
                renderer.dist = (renderer.dist * factor).coerceIn(190f, 1300f)
                requestRender()
                return true
            }
        })

        gestureDetector = GestureDetector(context, object : GestureDetector.SimpleOnGestureListener() {
            override fun onDoubleTap(e: MotionEvent): Boolean {
                setCameraPreset("iso")
                return true
            }
        })
    }

    fun setThemeIndex(idx: Int) {
        renderer.theme = idx
        requestRender()
    }

    fun setCameraPreset(preset: String) {
        when (preset) {
            "iso" -> { renderer.elev = 22f; renderer.azim = -52f; renderer.dist = 555f; renderer.target = floatArrayOf(14f, 0f, 126f) }
            "front" -> { renderer.elev = 9f; renderer.azim = 0f; renderer.dist = 535f; renderer.target = floatArrayOf(0f, 0f, 128f) }
            "side" -> { renderer.elev = 9f; renderer.azim = -90f; renderer.dist = 535f; renderer.target = floatArrayOf(14f, 0f, 128f) }
            "top" -> { renderer.elev = 86f; renderer.azim = -90f; renderer.dist = 580f; renderer.target = floatArrayOf(14f, 0f, 100f) }
        }
        requestRender()
    }

    fun updateScene(
        frames: Array<DoubleArray>,
        activeFrame: String,
        tUser: DoubleArray,
        waypointsXyz: List<DoubleArray>,
        gripperPct: Double,
        flangeFrame: DoubleArray?
    ) {
        renderer.updateState(frames, activeFrame, tUser, waypointsXyz, gripperPct, flangeFrame)
        requestRender()
    }

    override fun onTouchEvent(event: MotionEvent): Boolean {
        scaleDetector.onTouchEvent(event)
        gestureDetector.onTouchEvent(event)
        if (scaleDetector.isInProgress) {
            isDragging = false
            return true
        }
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                lastX = event.x
                lastY = event.y
                isDragging = true
            }
            MotionEvent.ACTION_MOVE -> {
                if (isDragging && event.pointerCount == 1) {
                    val dx = event.x - lastX
                    val dy = event.y - lastY
                    lastX = event.x
                    lastY = event.y
                    renderer.azim -= dx * 0.42f
                    renderer.elev = (renderer.elev + dy * 0.38f).coerceIn(3f, 88f)
                    requestRender()
                } else if (event.pointerCount >= 2) {
                    val dx = event.x - lastX
                    val dy = event.y - lastY
                    lastX = event.x
                    lastY = event.y
                    val scale = renderer.dist * 0.0012f
                    val az = Math.toRadians(renderer.azim.toDouble()).toFloat()
                    val rx = -sin(az)
                    val ry = cos(az)
                    renderer.target[0] -= rx * dx * scale
                    renderer.target[1] -= ry * dx * scale
                    renderer.target[2] = (renderer.target[2] + dy * scale).coerceIn(15f, 320f)
                    requestRender()
                }
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                isDragging = false
            }
        }
        return true
    }

    private class RobotGLRenderer(private val context: Context, private val kin: RobotKinematics) : Renderer {

        data class SubMeshVbo(val matName: String, val vboId: Int, val vertCount: Int)
        data class MatCfg(val r: Float, val g: Float, val b: Float, val metallic: Float, val roughness: Float)

        private val materials = mapOf(
            "white" to MatCfg(0.93f, 0.92f, 0.89f, 0.02f, 0.44f),
            "caramel" to MatCfg(0.73f, 0.50f, 0.31f, 0.03f, 0.48f),
            "steel" to MatCfg(0.82f, 0.85f, 0.89f, 0.92f, 0.22f),
            "dark_metal" to MatCfg(0.16f, 0.18f, 0.21f, 0.35f, 0.52f),
            "dark_cavity" to MatCfg(0.07f, 0.08f, 0.10f, 0.10f, 0.82f),
            "axis_x" to MatCfg(0.92f, 0.16f, 0.16f, 0.10f, 0.32f),
            "axis_y" to MatCfg(0.12f, 0.72f, 0.32f, 0.10f, 0.32f),
            "axis_z" to MatCfg(0.10f, 0.48f, 0.94f, 0.10f, 0.32f),
            "waypoint" to MatCfg(0.04f, 0.75f, 0.48f, 0.15f, 0.25f),
            "tcp_marker" to MatCfg(0.98f, 0.46f, 0.06f, 0.25f, 0.22f)
        )

        @Volatile var elev = 22f
        @Volatile var azim = -52f
        @Volatile var dist = 555f
        @Volatile var target = floatArrayOf(14f, 0f, 126f)
        @Volatile var theme = 0

        private val stateLock = Any()
        private var frames = Array(5) { RobotKinematics.eye4() }
        private var flangeFrame: DoubleArray? = null
        private var activeFrame = "Base"
        private var tUser = RobotKinematics.eye4()
        private var waypointsXyz: List<DoubleArray> = emptyList()
        private var gripperPct = 50.0

        private var vpW = 640
        private var vpH = 480

        private var progBg = 0
        private var progFloor = 0
        private var progPbr = 0
        private var progLine = 0

        private var floorVbo = 0
        private var lineVbo = 0
        private val partVbos = HashMap<String, List<SubMeshVbo>>()

        fun updateState(
            newFrames: Array<DoubleArray>,
            newActive: String,
            newTUser: DoubleArray,
            newWaypoints: List<DoubleArray>,
            newGrip: Double,
            newFlange: DoubleArray?
        ) {
            synchronized(stateLock) {
                frames = Array(newFrames.size) { i -> newFrames[i].copyOf() }
                activeFrame = newActive
                tUser = newTUser.copyOf()
                waypointsXyz = newWaypoints.map { it.copyOf() }
                gripperPct = newGrip
                flangeFrame = newFlange?.copyOf()
            }
        }

        override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
            GLES30.glEnable(GLES30.GL_DEPTH_TEST)
            GLES30.glDepthFunc(GLES30.GL_LEQUAL)

            progBg = linkProgram(BG_VS, BG_FS)
            progFloor = linkProgram(FLOOR_VS, FLOOR_FS)
            progPbr = linkProgram(PBR_VS, PBR_FS)
            progLine = linkProgram(LINE_VS, LINE_FS)

            val floorVerts = floatArrayOf(
                -600f, -600f, 0f,  600f, -600f, 0f,  600f,  600f, 0f,
                -600f, -600f, 0f,  600f,  600f, 0f, -600f,  600f, 0f
            )
            floorVbo = uploadFloatArray(floorVerts)
            val tmpIds = IntArray(1)
            GLES30.glGenBuffers(1, tmpIds, 0)
            lineVbo = tmpIds[0]

            loadCadAssets()
        }

        private fun uploadFloatArray(arr: FloatArray): Int {
            val ids = IntArray(1)
            GLES30.glGenBuffers(1, ids, 0)
            val fb = ByteBuffer.allocateDirect(arr.size * 4).order(ByteOrder.nativeOrder()).asFloatBuffer()
            fb.put(arr).position(0)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, ids[0])
            GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, arr.size * 4, fb, GLES30.GL_STATIC_DRAW)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
            return ids[0]
        }

        private fun loadCadAssets() {
            context.assets.open("robot_meshes.bin").use { rawIn ->
                val inp = DataInputStream(rawIn)
                val magic = ByteArray(4)
                inp.readFully(magic)
                if (String(magic, Charsets.US_ASCII) != "RBOT") return

                val numParts = Integer.reverseBytes(inp.readInt())
                for (p in 0 until numParts) {
                    val nameLen = java.lang.Short.reverseBytes(inp.readShort()).toInt() and 0xFFFF
                    val nameBytes = ByteArray(nameLen)
                    inp.readFully(nameBytes)
                    val partName = String(nameBytes, Charsets.UTF_8)

                    val numSub = java.lang.Short.reverseBytes(inp.readShort()).toInt() and 0xFFFF
                    val list = ArrayList<SubMeshVbo>(numSub)
                    for (s in 0 until numSub) {
                        val matLen = java.lang.Short.reverseBytes(inp.readShort()).toInt() and 0xFFFF
                        val matBytes = ByteArray(matLen)
                        inp.readFully(matBytes)
                        val matName = String(matBytes, Charsets.UTF_8)

                        val vertCount = Integer.reverseBytes(inp.readInt())
                        val byteLen = vertCount * 6 * 4
                        val rawBytes = ByteArray(byteLen)
                        inp.readFully(rawBytes)

                        val bb = ByteBuffer.allocateDirect(byteLen).order(ByteOrder.LITTLE_ENDIAN)
                        bb.put(rawBytes).position(0)

                        val ids = IntArray(1)
                        GLES30.glGenBuffers(1, ids, 0)
                        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, ids[0])
                        GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, byteLen, bb, GLES30.GL_STATIC_DRAW)
                        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
                        list.add(SubMeshVbo(matName, ids[0], vertCount))
                    }
                    partVbos[partName] = list
                }
            }
        }

        override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
            vpW = maxOf(1, width)
            vpH = maxOf(1, height)
            GLES30.glViewport(0, 0, vpW, vpH)
        }

        override fun onDrawFrame(gl: GL10?) {
            val snapFrames: Array<DoubleArray>
            val snapFlange: DoubleArray?
            val snapActive: String
            val snapTUser: DoubleArray
            val snapWps: List<DoubleArray>
            val snapGrip: Double
            synchronized(stateLock) {
                snapFrames = Array(frames.size) { i -> frames[i].copyOf() }
                snapFlange = flangeFrame?.copyOf()
                snapActive = activeFrame
                snapTUser = tUser.copyOf()
                snapWps = waypointsXyz.map { it.copyOf() }
                snapGrip = gripperPct
            }

            GLES30.glViewport(0, 0, vpW, vpH)
            GLES30.glClearColor(0.91f, 0.93f, 0.96f, 1f)
            GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

            // 1. Studio Cyclorama Background
            GLES30.glDisable(GLES30.GL_DEPTH_TEST)
            GLES30.glDepthMask(false)
            GLES30.glUseProgram(progBg)
            GLES30.glUniform1i(GLES30.glGetUniformLocation(progBg, "uTheme"), theme)
            GLES30.glDrawArrays(GLES30.GL_TRIANGLE_STRIP, 0, 4)
            GLES30.glDepthMask(true)
            GLES30.glEnable(GLES30.GL_DEPTH_TEST)

            // Camera View & Projection matrices
            val el = Math.toRadians(elev.toDouble()).toFloat()
            val az = Math.toRadians(azim.toDouble()).toFloat()
            val eyeX = target[0] + dist * cos(el) * cos(az)
            val eyeY = target[1] + dist * cos(el) * sin(az)
            val eyeZ = target[2] + dist * sin(el)

            val viewM = FloatArray(16)
            val projM = FloatArray(16)
            val vpM = FloatArray(16)
            Matrix.setLookAtM(viewM, 0, eyeX, eyeY, eyeZ, target[0], target[1], target[2], 0f, 0f, 1f)
            Matrix.perspectiveM(projM, 0, 38f, vpW.toFloat() / vpH.toFloat(), 5f, 3500f)
            Matrix.multiplyMM(vpM, 0, projM, 0, viewM, 0)

            // 2. Studio Workbench Floor with procedural 10mm/50mm grid & contact AO
            GLES30.glEnable(GLES30.GL_BLEND)
            GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
            GLES30.glUseProgram(progFloor)
            GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(progFloor, "uVP"), 1, false, vpM, 0)
            GLES30.glUniform1i(GLES30.glGetUniformLocation(progFloor, "uTheme"), theme)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, floorVbo)
            GLES30.glEnableVertexAttribArray(0)
            GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 12, 0)
            GLES30.glDrawArrays(GLES30.GL_TRIANGLES, 0, 6)
            GLES30.glDisableVertexAttribArray(0)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
            GLES30.glDisable(GLES30.GL_BLEND)

            // 3. 7 Articulated CAD Robot Parts (Cook-Torrance GGX PBR + ACES)
            GLES30.glUseProgram(progPbr)
            GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(progPbr, "uVP"), 1, false, vpM, 0)
            GLES30.glUniform3f(GLES30.glGetUniformLocation(progPbr, "uCamPos"), eyeX, eyeY, eyeZ)
            GLES30.glUniform1i(GLES30.glGetUniformLocation(progPbr, "uTheme"), theme)

            val transforms = kin.computeLinkTransformsGl(snapFrames, snapGrip, snapFlange)
            for ((partName, modelGl) in transforms) {
                drawSubmeshes(partVbos[partName], modelGl)
            }

            // 4. Base / Calibrated Tool TCP / User RGB Coordinate Triads + Orange TCP Sphere
            val triadSubs = partVbos["triad"]
            drawSubmeshes(triadSubs, RobotKinematics.toGlFloatMatrix(RobotKinematics.eye4()))
            val toolScale = if (snapActive == "Tool") 1.25f else 0.85f
            val tToolScaled = FloatArray(16)
            Matrix.scaleM(tToolScaled, 0, RobotKinematics.toGlFloatMatrix(snapFrames[4]), 0, toolScale, toolScale, toolScale)
            drawSubmeshes(triadSubs, tToolScaled)

            val tTcpSphere = FloatArray(16)
            Matrix.setIdentityM(tTcpSphere, 0)
            Matrix.translateM(tTcpSphere, 0, snapFrames[4][3].toFloat(), snapFrames[4][7].toFloat(), snapFrames[4][11].toFloat())
            drawSubmeshes(partVbos["sphere_tcp"], tTcpSphere)

            if (snapActive == "User") {
                val tUsrScaled = FloatArray(16)
                Matrix.scaleM(tUsrScaled, 0, RobotKinematics.toGlFloatMatrix(snapTUser), 0, 1.2f, 1.2f, 1.2f)
                drawSubmeshes(triadSubs, tUsrScaled)
            }

            // 5. Planned Waypoints & Flange-to-TCP Offset Indicator Line
            val wpSphereSubs = partVbos["sphere_wp"]
            for (wp in snapWps) {
                if (wp.size >= 3) {
                    val mWp = FloatArray(16)
                    Matrix.setIdentityM(mWp, 0)
                    Matrix.translateM(mWp, 0, wp[0].toFloat(), wp[1].toFloat(), wp[2].toFloat())
                    drawSubmeshes(wpSphereSubs, mWp)
                }
            }

            if (snapWps.size >= 2) {
                val lineVerts = FloatArray(snapWps.size * 3)
                for (i in snapWps.indices) {
                    lineVerts[i * 3] = snapWps[i][0].toFloat()
                    lineVerts[i * 3 + 1] = snapWps[i][1].toFloat()
                    lineVerts[i * 3 + 2] = snapWps[i][2].toFloat()
                }
                drawLineStrip(lineVerts, vpM, 0.04f, 0.78f, 0.48f)
            }

            if (snapFlange != null) {
                val offVerts = floatArrayOf(
                    snapFlange[3].toFloat(), snapFlange[7].toFloat(), snapFlange[11].toFloat(),
                    snapFrames[4][3].toFloat(), snapFrames[4][7].toFloat(), snapFrames[4][11].toFloat()
                )
                drawLineStrip(offVerts, vpM, 0.98f, 0.50f, 0.08f)
            }
        }

        private fun drawSubmeshes(subs: List<SubMeshVbo>?, modelGl: FloatArray) {
            if (subs == null) return
            val locModel = GLES30.glGetUniformLocation(progPbr, "uModel")
            val locAlb = GLES30.glGetUniformLocation(progPbr, "uAlbedo")
            val locMet = GLES30.glGetUniformLocation(progPbr, "uMetallic")
            val locRgh = GLES30.glGetUniformLocation(progPbr, "uRoughness")
            GLES30.glUniformMatrix4fv(locModel, 1, false, modelGl, 0)

            for (sm in subs) {
                val cfg = materials[sm.matName] ?: materials["white"]!!
                GLES30.glUniform3f(locAlb, cfg.r, cfg.g, cfg.b)
                GLES30.glUniform1f(locMet, cfg.metallic)
                GLES30.glUniform1f(locRgh, cfg.roughness)

                GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, sm.vboId)
                GLES30.glEnableVertexAttribArray(0)
                GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 24, 0)
                GLES30.glEnableVertexAttribArray(1)
                GLES30.glVertexAttribPointer(1, 3, GLES30.GL_FLOAT, false, 24, 12)
                GLES30.glDrawArrays(GLES30.GL_TRIANGLES, 0, sm.vertCount)
            }
            GLES30.glDisableVertexAttribArray(0)
            GLES30.glDisableVertexAttribArray(1)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
        }

        private fun drawLineStrip(verts: FloatArray, vpM: FloatArray, r: Float, g: Float, b: Float) {
            GLES30.glUseProgram(progLine)
            GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(progLine, "uVP"), 1, false, vpM, 0)
            GLES30.glUniform3f(GLES30.glGetUniformLocation(progLine, "uColor"), r, g, b)
            val fb = ByteBuffer.allocateDirect(verts.size * 4).order(ByteOrder.nativeOrder()).asFloatBuffer()
            fb.put(verts).position(0)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, lineVbo)
            GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, verts.size * 4, fb, GLES30.GL_DYNAMIC_DRAW)
            GLES30.glEnableVertexAttribArray(0)
            GLES30.glVertexAttribPointer(0, 3, GLES30.GL_FLOAT, false, 12, 0)
            GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, verts.size / 3)
            GLES30.glDisableVertexAttribArray(0)
            GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
        }

        private fun linkProgram(vsSrc: String, fsSrc: String): Int {
            val vs = compileShader(GLES30.GL_VERTEX_SHADER, vsSrc)
            val fs = compileShader(GLES30.GL_FRAGMENT_SHADER, fsSrc)
            val prog = GLES30.glCreateProgram()
            GLES30.glAttachShader(prog, vs)
            GLES30.glAttachShader(prog, fs)
            GLES30.glLinkProgram(prog)
            GLES30.glDeleteShader(vs)
            GLES30.glDeleteShader(fs)
            return prog
        }

        private fun compileShader(type: Int, src: String): Int {
            val sh = GLES30.glCreateShader(type)
            GLES30.glShaderSource(sh, src)
            GLES30.glCompileShader(sh)
            return sh
        }

        companion object {
            private const val BG_VS = """#version 300 es
out vec2 vUV;
void main() {
    vec2 pos[4] = vec2[](vec2(-1.0,-1.0), vec2(1.0,-1.0), vec2(-1.0,1.0), vec2(1.0,1.0));
    vUV = pos[gl_VertexID] * 0.5 + 0.5;
    gl_Position = vec4(pos[gl_VertexID], 0.999, 1.0);
}"""

            private const val BG_FS = """#version 300 es
precision mediump float;
in vec2 vUV;
uniform int uTheme;
out vec4 FragColor;
void main() {
    vec3 col;
    if (uTheme == 1) {
        vec3 cb = vec3(0.06, 0.08, 0.11);
        vec3 ct = vec3(0.12, 0.16, 0.22);
        col = mix(cb, ct, smoothstep(0.0, 1.0, vUV.y));
    } else {
        vec3 cb = vec3(0.84, 0.87, 0.92);
        vec3 ct = vec3(0.96, 0.98, 1.00);
        col = mix(cb, ct, smoothstep(0.0, 1.0, vUV.y));
    }
    FragColor = vec4(col, 1.0);
}"""

            private const val FLOOR_VS = """#version 300 es
layout (location = 0) in vec3 aPos;
uniform mat4 uVP;
out vec3 vWorldPos;
void main() {
    vWorldPos = aPos;
    gl_Position = uVP * vec4(aPos, 1.0);
}"""

            private const val FLOOR_FS = """#version 300 es
precision highp float;
in vec3 vWorldPos;
uniform int uTheme;
out vec4 FragColor;
void main() {
    float dist = length(vWorldPos.xy);
    float fade = 1.0 - smoothstep(235.0, 520.0, dist);
    if (fade <= 0.004) discard;

    vec3 baseCol  = (uTheme == 1) ? vec3(0.09, 0.11, 0.15) : vec3(0.89, 0.91, 0.95);
    vec3 minorCol = (uTheme == 1) ? vec3(0.15, 0.19, 0.25) : vec3(0.80, 0.84, 0.89);
    vec3 majorCol = (uTheme == 1) ? vec3(0.22, 0.30, 0.40) : vec3(0.67, 0.72, 0.80);
    vec3 ringCol  = (uTheme == 1) ? vec3(0.14, 0.72, 0.62) : vec3(0.86, 0.44, 0.16);
    vec3 shadCol  = (uTheme == 1) ? vec3(0.02, 0.03, 0.05) : vec3(0.58, 0.63, 0.70);

    vec2 gMajor = abs(fract(vWorldPos.xy / 50.0 - 0.5) - 0.5) / max(fwidth(vWorldPos.xy / 50.0), vec2(1e-4));
    float lMajor = 1.0 - min(min(gMajor.x, gMajor.y), 1.0);

    vec2 gMinor = abs(fract(vWorldPos.xy / 10.0 - 0.5) - 0.5) / max(fwidth(vWorldPos.xy / 10.0), vec2(1e-4));
    float lMinor = (1.0 - min(min(gMinor.x, gMinor.y), 1.0)) * (1.0 - smoothstep(140.0, 290.0, dist));

    float ringD = abs(dist - 235.0) / max(fwidth(dist), 0.5);
    float reachRing = (1.0 - clamp(ringD, 0.0, 1.0)) * 0.55;

    // Contact AO under caramel base
    float dFront = dist - 58.0;
    vec2 q = abs(vWorldPos.xy - vec2(-48.0, 0.0)) - vec2(52.0, 54.0);
    float dRear = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0);
    float ao = 1.0 - smoothstep(-8.0, 28.0, min(dFront, dRear));

    baseCol = mix(baseCol, minorCol, lMinor * 0.40);
    baseCol = mix(baseCol, majorCol, lMajor * 0.60);
    baseCol = mix(baseCol, ringCol, reachRing);
    baseCol = mix(baseCol, shadCol, ao * 0.42);

    FragColor = vec4(baseCol, fade * 0.94);
}"""

            private const val PBR_VS = """#version 300 es
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
uniform mat4 uModel;
uniform mat4 uVP;
out vec3 vWorldPos;
out vec3 vNormal;
void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(mat3(uModel) * aNormal);
    gl_Position = uVP * wp;
}"""

            private const val PBR_FS = """#version 300 es
precision highp float;
in vec3 vWorldPos;
in vec3 vNormal;
uniform vec3 uCamPos;
uniform vec3 uAlbedo;
uniform float uMetallic;
uniform float uRoughness;
uniform int uTheme;
out vec4 FragColor;

const float PI = 3.14159265359;

float distGGX(vec3 N, vec3 H, float r) {
    float a = r * r;
    float a2 = a * a;
    float nh = max(dot(N, H), 0.0);
    float d = nh * nh * (a2 - 1.0) + 1.0;
    return a2 / max(PI * d * d, 1e-5);
}

float geomSmith(vec3 N, vec3 V, vec3 L, float r) {
    float k = ((r + 1.0) * (r + 1.0)) * 0.125;
    float nv = max(dot(N, V), 0.0);
    float nl = max(dot(N, L), 0.0);
    return (nv / max(nv * (1.0 - k) + k, 1e-5)) * (nl / max(nl * (1.0 - k) + k, 1e-5));
}

vec3 fresnelSchlick(float ct, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - ct, 0.0, 1.0), 5.0);
}

vec3 evalLight(vec3 N, vec3 V, vec3 L, vec3 rad, vec3 alb, float met, float r, vec3 F0) {
    vec3 H = normalize(V + L);
    float NDF = distGGX(N, H, r);
    float G = geomSmith(N, V, L, r);
    vec3 F = fresnelSchlick(max(dot(H, V), 0.0), F0);
    vec3 spec = (NDF * G * F) / max(4.0 * max(dot(N, V), 0.0) * max(dot(N, L), 0.0), 0.001);
    vec3 kD = (vec3(1.0) - F) * (1.0 - met);
    return (kD * alb / PI + spec) * rad * max(dot(N, L), 0.0);
}

vec3 acesFilm(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

void main() {
    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 albLin = pow(uAlbedo, vec3(2.2));
    float rough = clamp(uRoughness, 0.08, 0.96);
    vec3 F0 = mix(vec3(0.04), albLin, uMetallic);

    vec3 L_key  = normalize(vec3(0.55, -0.45, 0.85));
    vec3 L_fill = normalize(vec3(-0.72, 0.55, 0.45));
    vec3 L_rim  = normalize(vec3(-0.35, -0.78, 0.52));

    vec3 keyCol  = (uTheme == 1) ? vec3(2.85, 2.70, 2.52) : vec3(2.60, 2.52, 2.42);
    vec3 fillCol = (uTheme == 1) ? vec3(0.58, 0.78, 1.05) : vec3(0.88, 0.95, 1.08);
    vec3 rimCol  = (uTheme == 1) ? vec3(0.95, 1.40, 1.85) : vec3(1.18, 1.22, 1.28);

    vec3 Lo = evalLight(N, V, L_key, keyCol, albLin, uMetallic, rough, F0)
            + evalLight(N, V, L_fill, fillCol, albLin, uMetallic, rough, F0)
            + evalLight(N, V, L_rim, rimCol, albLin, uMetallic, rough, F0);

    float hemi = N.z * 0.5 + 0.5;
    vec3 sky = (uTheme == 1) ? vec3(0.24, 0.30, 0.40) : vec3(0.70, 0.76, 0.84);
    vec3 gnd = (uTheme == 1) ? vec3(0.09, 0.10, 0.12) : vec3(0.34, 0.31, 0.28);
    vec3 envDiff = mix(gnd, sky, hemi) * albLin * (1.0 - uMetallic * 0.78) * 0.58;

    vec3 R = reflect(-V, N);
    float specMask = smoothstep(0.1, 0.95, R.z * 0.5 + 0.5);
    vec3 envSpec = fresnelSchlick(max(dot(N, V), 0.0), F0) * mix(vec3(0.25), vec3(1.25), specMask) * (1.0 - rough * 0.75) * 0.5;

    float floorAO = mix(0.74, 1.0, smoothstep(0.0, 24.0, vWorldPos.z));
    vec3 color = (envDiff + envSpec) * floorAO + Lo;
    color = pow(acesFilm(color * 1.08), vec3(1.0 / 2.2));
    FragColor = vec4(color, 1.0);
}"""

            private const val LINE_VS = """#version 300 es
layout (location = 0) in vec3 aPos;
uniform mat4 uVP;
void main() {
    gl_Position = uVP * vec4(aPos, 1.0);
}"""

            private const val LINE_FS = """#version 300 es
precision mediump float;
uniform vec3 uColor;
out vec4 FragColor;
void main() {
    FragColor = vec4(uColor, 1.0);
}"""
        }
    }
}
