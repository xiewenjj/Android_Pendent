package com.omnicore.robotpendant

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.widget.EditText
import android.widget.ScrollView
import kotlin.math.roundToInt

enum class ProgramRunState {
    IDLE,
    RUNNING,
    WAITING,
    PAUSED,
    ERROR
}

class PpHighlightEditText(context: Context) : EditText(context) {

    private var ppLine: Int = 1
    private var runState: ProgramRunState = ProgramRunState.IDLE
    private var pulseBright: Boolean = true

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val barPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.FILL }
    private val accentBarWidthPx: Float = 3.5f * context.resources.displayMetrics.density

    fun setPpVisual(lineNo: Int, state: ProgramRunState, pulseOn: Boolean) {
        ppLine = lineNo.coerceAtLeast(1)
        runState = state
        pulseBright = pulseOn
        invalidate()
    }

    fun scrollToCurrentPp(scrollView: ScrollView) {
        val l = layout ?: return
        if (l.lineCount <= 0) return
        val idx = (ppLine - 1).coerceIn(0, l.lineCount - 1)
        val lineTop = l.getLineTop(idx) + totalPaddingTop
        val lineBottom = l.getLineBottom(idx) + totalPaddingTop
        val viewHeight = scrollView.height
        if (viewHeight <= 0) return
        val curY = scrollView.scrollY
        val margin = (viewHeight * 0.22f).roundToInt()
        if (lineTop < curY + margin || lineBottom > curY + viewHeight - margin) {
            val targetY = (lineTop - viewHeight / 3).coerceAtLeast(0)
            scrollView.smoothScrollTo(0, targetY)
        }
    }

    override fun onDraw(canvas: Canvas) {
        val l = layout
        if (l != null && l.lineCount > 0) {
            val idx = (ppLine - 1).coerceIn(0, l.lineCount - 1)
            val top = (l.getLineTop(idx) + totalPaddingTop).toFloat()
            val bottom = (l.getLineBottom(idx) + totalPaddingTop).toFloat()

            val (bgHex, barHex) = when (runState) {
                ProgramRunState.IDLE -> Pair("#F1F5F9", "#94A3B8")
                ProgramRunState.RUNNING -> if (pulseBright) Pair("#BBF7D0", "#059669") else Pair("#DCFCE7", "#10B981")
                ProgramRunState.WAITING -> if (pulseBright) Pair("#FDE68A", "#D97706") else Pair("#FEF3C7", "#F59E0B")
                ProgramRunState.PAUSED -> Pair("#DBEAFE", "#2563EB")
                ProgramRunState.ERROR -> Pair("#FEE2E2", "#DC2626")
            }

            bgPaint.color = Color.parseColor(bgHex)
            barPaint.color = Color.parseColor(barHex)

            val left = scrollX.toFloat()
            val right = left + maxOf(width, l.width + totalPaddingLeft + totalPaddingRight).toFloat()
            canvas.drawRect(left, top, right, bottom, bgPaint)
            canvas.drawRect(left, top, left + accentBarWidthPx, bottom, barPaint)
        }
        super.onDraw(canvas)
    }
}
