package com.omnicore.robotpendant

import kotlinx.coroutines.*
import java.util.Random
import kotlin.math.*

class RobotProgramEngine(
    private val kin: RobotKinematics,
    private val board: RobotBoardClient,
    private val plc: PlcModbusClient,
    private val getCurrentQ: () -> DoubleArray,
    private val getCurrentGripper: () -> Int,
    private val getGlobalSpeedPct: () -> Int,
    private val onPoseUpdated: (DoubleArray, Int) -> Unit,
    private val onLineChanged: (Int) -> Unit,
    private val onStateChanged: (ProgramRunState, String) -> Unit,
    private val onLog: (String) -> Unit,
    private val onFinished: (String) -> Unit
) {
    private var job: Job? = null
    @Volatile var isPaused = false
    @Volatile var stepOnce = false
    @Volatile var stopRequested = false
    @Volatile var trackEditorPp = true

    private var startTimeNanos = 0L
    private var rng = Random()

    private class BreakSignal : Exception()
    private class ContinueSignal : Exception()

    companion object {
        val SPEED_PRESETS: Map<String, Double> = mapOf(
            "v5" to 5.0, "v10" to 10.0, "v20" to 20.0, "v30" to 30.0, "v40" to 40.0,
            "v50" to 50.0, "v60" to 60.0, "v70" to 70.0, "v80" to 80.0, "v90" to 90.0,
            "v100" to 100.0, "v200" to 100.0, "v500" to 100.0, "v1000" to 100.0, "vmax" to 100.0
        )

        val BUILTIN_CONSTANTS: Map<String, Any?> = buildMap {
            put("HIGH", 1.0)
            put("LOW", 0.0)
            put("INPUT", 0.0)
            put("OUTPUT", 1.0)
            put("INPUT_PULLUP", 2.0)
            put("A0", 14.0)
            put("A1", 15.0)
            put("A2", 16.0)
            put("A3", 17.0)
            put("A4", 18.0)
            put("A5", 19.0)
            put("LSBFIRST", 0.0)
            put("MSBFIRST", 1.0)
            put("PI", Math.PI)
            put("HALF_PI", Math.PI / 2.0)
            put("TWO_PI", Math.PI * 2.0)
            put("DEG_TO_RAD", Math.PI / 180.0)
            put("RAD_TO_DEG", 180.0 / Math.PI)
            put("True", true)
            put("False", false)
            put("None", null)
            put("true", true)
            put("false", false)
            for ((k, v) in SPEED_PRESETS) put(k, v)
        }
    }

    fun isRunning(): Boolean = job?.isActive == true

    fun start(
        scope: CoroutineScope,
        codeText: String,
        startLine: Int = 1,
        singleStep: Boolean = false,
        loop: Boolean = false,
        updateEditorPp: Boolean = true
    ) {
        if (isRunning()) {
            if (singleStep) {
                stepOnce = true
                isPaused = false
                if (trackEditorPp) onStateChanged(ProgramRunState.RUNNING, "单步执行中")
            }
            return
        }
        stopRequested = false
        isPaused = false
        stepOnce = singleStep
        trackEditorPp = updateEditorPp

        if (trackEditorPp) {
            onStateChanged(ProgramRunState.RUNNING, if (loop) "循环运行中" else if (singleStep) "单步执行中" else "运行中")
        }

        job = scope.launch(Dispatchers.Default) {
            startTimeNanos = System.nanoTime()
            val vars = HashMap<String, Any?>()
            vars.putAll(BUILTIN_CONSTANTS)

            val allLines = codeText.lines()
            val offset = (startLine - 1).coerceIn(0, maxOf(0, allLines.size))
            val sliceText = allLines.drop(offset).joinToString("\n")
            val ast = try {
                parseProgram(sliceText, startLineOffset = offset)
            } catch (e: Exception) {
                if (trackEditorPp) onStateChanged(ProgramRunState.ERROR, "语法错误")
                onLog("❌ 语法解析错误: ${e.message}")
                onFinished("⚠ 程序语法错误")
                return@launch
            }

            try {
                do {
                    executeBlock(ast, vars)
                    if (loop && !stopRequested && isActive) {
                        delay(40)
                    }
                } while (loop && !stopRequested && isActive)

                if (trackEditorPp) onStateChanged(ProgramRunState.IDLE, "")
                onFinished(if (stopRequested) "⏹ 程序已手动停止" else "✅ 程序执行完成")
            } catch (_: CancellationException) {
                if (trackEditorPp) onStateChanged(ProgramRunState.IDLE, "")
                onFinished("⏹ 程序已中断")
            } catch (e: Exception) {
                if (trackEditorPp) onStateChanged(ProgramRunState.ERROR, "运行异常")
                onLog("❌ 运行报错: ${e.message}")
                onFinished("⚠ 程序异常终止")
            }
        }
    }

    fun pause() {
        if (isRunning()) {
            isPaused = true
            if (trackEditorPp) onStateChanged(ProgramRunState.PAUSED, "手动暂停")
        }
    }

    fun resume() {
        if (isRunning() && isPaused) {
            isPaused = false
            if (trackEditorPp) onStateChanged(ProgramRunState.RUNNING, "运行中")
        }
    }

    fun stop() {
        stopRequested = true
        isPaused = false
        job?.cancel()
        if (trackEditorPp) onStateChanged(ProgramRunState.IDLE, "")
    }

    private suspend fun checkControl() {
        while (isPaused && !stepOnce && !stopRequested) {
            delay(25)
        }
        if (stopRequested) throw CancellationException("User stopped")
    }

    private suspend fun sleepInterruptible(ms: Long) {
        var rem = ms.coerceAtLeast(0L)
        while (rem > 0L) {
            checkControl()
            val step = minOf(30L, rem)
            delay(step)
            rem -= step
        }
    }

    // =========================================================================
    // 1. LEXER & RECURSIVE-DESCENT EXPRESSION / STATEMENT PARSER (Python-Compatible)
    // =========================================================================
    private enum class TokType {
        NUM, STR, ID, OP, LPAREN, RPAREN, LBRACK, RBRACK, COMMA, COLON, DOT, EOF
    }

    private data class Token(val type: TokType, val text: String)

    private sealed class Expr {
        data class Literal(val value: Any?) : Expr()
        data class Var(val name: String) : Expr()
        data class ListLit(val items: List<Expr>) : Expr()
        data class Unary(val op: String, val operand: Expr) : Expr()
        data class Binary(val op: String, val left: Expr, val right: Expr) : Expr()
        data class Index(val target: Expr, val index: Expr) : Expr()
        data class Attr(val target: Expr, val attr: String) : Expr()
        data class Call(val callee: Expr, val posArgs: List<Expr>, val kwArgs: Map<String, Expr>) : Expr()
    }

    private sealed class Stmt(val lineNo: Int) {
        class ExprStmt(val expr: Expr, lineNo: Int) : Stmt(lineNo)
        class AssignStmt(val name: String, val indexExpr: Expr?, val op: String, val value: Expr, lineNo: Int) : Stmt(lineNo)
        class IfStmt(val branches: List<Pair<Expr, List<Stmt>>>, val elseBody: List<Stmt>, lineNo: Int) : Stmt(lineNo)
        class ForStmt(val varName: String, val iterExpr: Expr, val body: List<Stmt>, lineNo: Int) : Stmt(lineNo)
        class WhileStmt(val cond: Expr, val body: List<Stmt>, lineNo: Int) : Stmt(lineNo)
        class BreakStmt(lineNo: Int) : Stmt(lineNo)
        class ContinueStmt(lineNo: Int) : Stmt(lineNo)
        class PassStmt(lineNo: Int) : Stmt(lineNo)
    }

    private data class CodeLine(val lineNo: Int, val indent: Int, val text: String)

    private fun stripInlineComment(line: String): String {
        var inQuote: Char? = null
        var i = 0
        while (i < line.length) {
            val ch = line[i]
            if (inQuote != null) {
                if (ch == '\\' && i + 1 < line.length) {
                    i += 2
                    continue
                }
                if (ch == inQuote) inQuote = null
            } else {
                if (ch == '"' || ch == '\'') inQuote = ch
                else if (ch == '#') return line.substring(0, i)
            }
            i++
        }
        return line
    }

    private fun parseProgram(codeText: String, startLineOffset: Int): List<Stmt> {
        val cleaned = ArrayList<CodeLine>()
        val rawLines = codeText.lines()
        for ((idx, raw) in rawLines.withIndex()) {
            val expanded = raw.replace("\t", "    ")
            val noComment = stripInlineComment(expanded)
            val trimmed = noComment.trim()
            if (trimmed.isEmpty()) continue
            val indent = noComment.indexOfFirst { !it.isWhitespace() }.coerceAtLeast(0)
            cleaned.add(CodeLine(startLineOffset + idx + 1, indent, trimmed))
        }
        val (stmts, _) = parseBlock(cleaned, 0, 0)
        return stmts
    }

    private fun parseBlock(lines: List<CodeLine>, startIdx: Int, minIndent: Int): Pair<List<Stmt>, Int> {
        val out = ArrayList<Stmt>()
        var i = startIdx
        val blockIndent = if (i < lines.size) lines[i].indent else minIndent
        while (i < lines.size) {
            val cl = lines[i]
            if (cl.indent < blockIndent || cl.indent < minIndent) break
            val t = cl.text

            when {
                t == "break" -> { out.add(Stmt.BreakStmt(cl.lineNo)); i++ }
                t == "continue" -> { out.add(Stmt.ContinueStmt(cl.lineNo)); i++ }
                t == "pass" -> { out.add(Stmt.PassStmt(cl.lineNo)); i++ }
                t.startsWith("if ") && t.endsWith(":") -> {
                    val branches = ArrayList<Pair<Expr, List<Stmt>>>()
                    var elseBody: List<Stmt> = emptyList()
                    val cond0 = parseExpr(t.substring(3, t.length - 1).trim(), cl.lineNo)
                    i++
                    val (b0, next0) = if (i < lines.size && lines[i].indent > cl.indent) {
                        parseBlock(lines, i, cl.indent + 1)
                    } else Pair(emptyList(), i)
                    branches.add(Pair(cond0, b0))
                    i = next0

                    while (i < lines.size && lines[i].indent == cl.indent) {
                        val lt = lines[i].text
                        if (lt.startsWith("elif ") && lt.endsWith(":")) {
                            val cElif = parseExpr(lt.substring(5, lt.length - 1).trim(), lines[i].lineNo)
                            val elifIndent = lines[i].indent
                            i++
                            val (bElif, nextE) = if (i < lines.size && lines[i].indent > elifIndent) {
                                parseBlock(lines, i, elifIndent + 1)
                            } else Pair(emptyList(), i)
                            branches.add(Pair(cElif, bElif))
                            i = nextE
                        } else if (lt == "else:" || (lt.startsWith("else") && lt.endsWith(":") && lt.substring(4, lt.length - 1).isBlank())) {
                            val elseIndent = lines[i].indent
                            i++
                            val (bElse, nextE) = if (i < lines.size && lines[i].indent > elseIndent) {
                                parseBlock(lines, i, elseIndent + 1)
                            } else Pair(emptyList(), i)
                            elseBody = bElse
                            i = nextE
                            break
                        } else {
                            break
                        }
                    }
                    out.add(Stmt.IfStmt(branches, elseBody, cl.lineNo))
                }
                t.startsWith("for ") && t.endsWith(":") -> {
                    val m = Regex("""^for\s+([A-Za-z_]\w*)\s+in\s+(.+):$""").find(t)
                        ?: throw IllegalArgumentException("第 ${cl.lineNo} 行 for 循环语法错误: $t")
                    val vName = m.groupValues[1]
                    val iterExpr = parseExpr(m.groupValues[2].trim(), cl.lineNo)
                    i++
                    val (body, nextI) = if (i < lines.size && lines[i].indent > cl.indent) {
                        parseBlock(lines, i, cl.indent + 1)
                    } else Pair(emptyList(), i)
                    i = nextI
                    out.add(Stmt.ForStmt(vName, iterExpr, body, cl.lineNo))
                }
                t.startsWith("while ") && t.endsWith(":") -> {
                    val cond = parseExpr(t.substring(6, t.length - 1).trim(), cl.lineNo)
                    i++
                    val (body, nextI) = if (i < lines.size && lines[i].indent > cl.indent) {
                        parseBlock(lines, i, cl.indent + 1)
                    } else Pair(emptyList(), i)
                    i = nextI
                    out.add(Stmt.WhileStmt(cond, body, cl.lineNo))
                }
                else -> {
                    // Support semicolon-separated statements on a single line (e.g. `pinMode(7, OUTPUT); digitalWrite(7, HIGH)`)
                    for (part in splitTopLevelSemicolons(t)) {
                        if (part.isNotEmpty()) {
                            out.add(parseSimpleStatement(part, cl.lineNo))
                        }
                    }
                    i++
                }
            }
        }
        return Pair(out, i)
    }

    private fun splitTopLevelSemicolons(s: String): List<String> {
        val out = ArrayList<String>()
        val sb = StringBuilder()
        var inQuote: Char? = null
        var depth = 0
        for (ch in s) {
            if (inQuote != null) {
                sb.append(ch)
                if (ch == inQuote) inQuote = null
            } else {
                when (ch) {
                    '"', '\'' -> { inQuote = ch; sb.append(ch) }
                    '(', '[' -> { depth++; sb.append(ch) }
                    ')', ']' -> { depth = maxOf(0, depth - 1); sb.append(ch) }
                    ';' -> if (depth == 0) {
                        out.add(sb.toString().trim())
                        sb.clear()
                    } else sb.append(ch)
                    else -> sb.append(ch)
                }
            }
        }
        if (sb.isNotEmpty()) out.add(sb.toString().trim())
        return out
    }

    private fun parseSimpleStatement(stmtText: String, lineNo: Int): Stmt {
        // Detect top-level assignment: `name = expr`, `name += expr`, `arr[i] = expr`
        val assignPos = findTopLevelAssignment(stmtText)
        if (assignPos != null) {
            val (idx, op) = assignPos
            val lhs = stmtText.substring(0, idx).trim()
            val rhs = stmtText.substring(idx + op.length).trim()
            val idxMatch = Regex("""^([A-Za-z_]\w*)\s*\[(.+)]$""").find(lhs)
            if (idxMatch != null) {
                return Stmt.AssignStmt(
                    name = idxMatch.groupValues[1],
                    indexExpr = parseExpr(idxMatch.groupValues[2], lineNo),
                    op = op,
                    value = parseExpr(rhs, lineNo),
                    lineNo = lineNo
                )
            }
            if (Regex("""^[A-Za-z_]\w*$""").matches(lhs)) {
                return Stmt.AssignStmt(lhs, null, op, parseExpr(rhs, lineNo), lineNo)
            }
        }
        return Stmt.ExprStmt(parseExpr(stmtText, lineNo), lineNo)
    }

    private fun findTopLevelAssignment(s: String): Pair<Int, String>? {
        var inQuote: Char? = null
        var depth = 0
        var i = 0
        while (i < s.length) {
            val ch = s[i]
            if (inQuote != null) {
                if (ch == '\\' && i + 1 < s.length) { i += 2; continue }
                if (ch == inQuote) inQuote = null
            } else {
                when (ch) {
                    '"', '\'' -> inQuote = ch
                    '(', '[' -> depth++
                    ')', ']' -> depth = maxOf(0, depth - 1)
                    else -> if (depth == 0) {
                        val two = if (i + 1 < s.length) s.substring(i, i + 2) else ""
                        if (two in listOf("+=", "-=", "*=", "/=")) {
                            return Pair(i, two)
                        }
                        if (ch == '=') {
                            val prev = if (i > 0) s[i - 1] else ' '
                            val next = if (i + 1 < s.length) s[i + 1] else ' '
                            if (prev !in listOf('=', '!', '<', '>') && next != '=') {
                                return Pair(i, "=")
                            }
                        }
                    }
                }
            }
            i++
        }
        return null
    }

    private fun tokenize(src: String, lineNo: Int): List<Token> {
        val tokens = ArrayList<Token>()
        var i = 0
        val n = src.length
        while (i < n) {
            val ch = src[i]
            if (ch.isWhitespace()) { i++; continue }
            if (ch == '"' || ch == '\'') {
                val quote = ch
                val sb = StringBuilder()
                i++
                while (i < n && src[i] != quote) {
                    if (src[i] == '\\' && i + 1 < n) {
                        i++
                        when (src[i]) {
                            'n' -> sb.append('\n')
                            't' -> sb.append('\t')
                            else -> sb.append(src[i])
                        }
                    } else {
                        sb.append(src[i])
                    }
                    i++
                }
                if (i >= n) throw IllegalArgumentException("第 $lineNo 行字符串缺少结束引号")
                i++
                tokens.add(Token(TokType.STR, sb.toString()))
                continue
            }
            if (ch.isDigit() || (ch == '.' && i + 1 < n && src[i + 1].isDigit())) {
                val start = i
                if (ch == '0' && i + 1 < n && (src[i + 1] == 'x' || src[i + 1] == 'X')) {
                    i += 2
                    while (i < n && (src[i].isDigit() || src[i] in 'a'..'f' || src[i] in 'A'..'F')) i++
                } else if (ch == '0' && i + 1 < n && (src[i + 1] == 'b' || src[i + 1] == 'B')) {
                    i += 2
                    while (i < n && (src[i] == '0' || src[i] == '1')) i++
                } else {
                    while (i < n && (src[i].isDigit() || src[i] == '.')) i++
                    if (i < n && (src[i] == 'e' || src[i] == 'E')) {
                        i++
                        if (i < n && (src[i] == '+' || src[i] == '-')) i++
                        while (i < n && src[i].isDigit()) i++
                    }
                }
                tokens.add(Token(TokType.NUM, src.substring(start, i)))
                continue
            }
            if (ch.isLetter() || ch == '_') {
                val start = i
                while (i < n && (src[i].isLetterOrDigit() || src[i] == '_')) i++
                tokens.add(Token(TokType.ID, src.substring(start, i)))
                continue
            }
            val two = if (i + 1 < n) src.substring(i, i + 2) else ""
            if (two in listOf("==", "!=", "<=", ">=", "//", "**", "<<", ">>")) {
                tokens.add(Token(TokType.OP, two))
                i += 2
                continue
            }
            when (ch) {
                '(' -> tokens.add(Token(TokType.LPAREN, "("))
                ')' -> tokens.add(Token(TokType.RPAREN, ")"))
                '[' -> tokens.add(Token(TokType.LBRACK, "["))
                ']' -> tokens.add(Token(TokType.RBRACK, "]"))
                ',' -> tokens.add(Token(TokType.COMMA, ","))
                ':' -> tokens.add(Token(TokType.COLON, ":"))
                '.' -> tokens.add(Token(TokType.DOT, "."))
                '+', '-', '*', '/', '%', '<', '>', '=', '&', '|', '^', '~' -> tokens.add(Token(TokType.OP, ch.toString()))
                else -> throw IllegalArgumentException("第 $lineNo 行无法识别字符: '$ch'")
            }
            i++
        }
        tokens.add(Token(TokType.EOF, ""))
        return tokens
    }

    private class ExprParser(private val toks: List<Token>, private val lineNo: Int) {
        private var pos = 0
        private fun peek(offset: Int = 0): Token = toks.getOrElse(pos + offset) { toks.last() }
        private fun next(): Token = toks[pos++]
        private fun matchOp(vararg ops: String): String? {
            val t = peek()
            if (t.type == TokType.OP && t.text in ops) { pos++; return t.text }
            return null
        }
        private fun matchKw(kw: String): Boolean {
            val t = peek()
            if (t.type == TokType.ID && t.text == kw) { pos++; return true }
            return false
        }

        fun parse(): Expr = parseOr()

        private fun parseOr(): Expr {
            var left = parseAnd()
            while (matchKw("or")) left = Expr.Binary("or", left, parseAnd())
            return left
        }

        private fun parseAnd(): Expr {
            var left = parseNot()
            while (matchKw("and")) left = Expr.Binary("and", left, parseNot())
            return left
        }

        private fun parseNot(): Expr {
            if (matchKw("not")) return Expr.Unary("not", parseNot())
            return parseCompare()
        }

        private fun parseCompare(): Expr {
            var left = parseBitOr()
            while (true) {
                val op = matchOp("==", "!=", "<=", ">=", "<", ">")
                if (op != null) {
                    left = Expr.Binary(op, left, parseBitOr())
                } else if (matchKw("in")) {
                    left = Expr.Binary("in", left, parseBitOr())
                } else if (peek().type == TokType.ID && peek().text == "not" &&
                    peek(1).type == TokType.ID && peek(1).text == "in") {
                    pos += 2
                    left = Expr.Binary("not in", left, parseBitOr())
                } else break
            }
            return left
        }

        private fun parseBitOr(): Expr {
            var left = parseBitXor()
            while (matchOp("|") != null) left = Expr.Binary("|", left, parseBitXor())
            return left
        }

        private fun parseBitXor(): Expr {
            var left = parseBitAnd()
            while (matchOp("^") != null) left = Expr.Binary("^", left, parseBitAnd())
            return left
        }

        private fun parseBitAnd(): Expr {
            var left = parseShift()
            while (matchOp("&") != null) left = Expr.Binary("&", left, parseShift())
            return left
        }

        private fun parseShift(): Expr {
            var left = parseAdd()
            while (true) {
                val op = matchOp("<<", ">>") ?: break
                left = Expr.Binary(op, left, parseAdd())
            }
            return left
        }

        private fun parseAdd(): Expr {
            var left = parseMul()
            while (true) {
                val op = matchOp("+", "-") ?: break
                left = Expr.Binary(op, left, parseMul())
            }
            return left
        }

        private fun parseMul(): Expr {
            var left = parseUnary()
            while (true) {
                val op = matchOp("*", "/", "//", "%") ?: break
                left = Expr.Binary(op, left, parseUnary())
            }
            return left
        }

        private fun parseUnary(): Expr {
            val op = matchOp("+", "-", "~")
            if (op != null) return Expr.Unary(op, parseUnary())
            return parsePower()
        }

        private fun parsePower(): Expr {
            val base = parsePostfix()
            if (matchOp("**") != null) {
                return Expr.Binary("**", base, parseUnary())
            }
            return base
        }

        private fun parsePostfix(): Expr {
            var expr = parsePrimary()
            while (true) {
                when (peek().type) {
                    TokType.LPAREN -> {
                        next()
                        val posArgs = ArrayList<Expr>()
                        val kwArgs = LinkedHashMap<String, Expr>()
                        if (peek().type != TokType.RPAREN) {
                            while (true) {
                                if (peek().type == TokType.ID && peek(1).type == TokType.OP && peek(1).text == "=") {
                                    val k = next().text
                                    next() // '='
                                    kwArgs[k] = parseOr()
                                } else {
                                    posArgs.add(parseOr())
                                }
                                if (peek().type == TokType.COMMA) {
                                    next()
                                    if (peek().type == TokType.RPAREN) break
                                } else break
                            }
                        }
                        if (peek().type != TokType.RPAREN) {
                            throw IllegalArgumentException("第 $lineNo 行函数调用缺少 ')'")
                        }
                        next()
                        expr = Expr.Call(expr, posArgs, kwArgs)
                    }
                    TokType.LBRACK -> {
                        next()
                        val idxExpr = parseOr()
                        if (peek().type != TokType.RBRACK) {
                            throw IllegalArgumentException("第 $lineNo 行索引缺少 ']'")
                        }
                        next()
                        expr = Expr.Index(expr, idxExpr)
                    }
                    TokType.DOT -> {
                        next()
                        val attr = next()
                        if (attr.type != TokType.ID) {
                            throw IllegalArgumentException("第 $lineNo 行 '.' 后缺少属性名")
                        }
                        expr = Expr.Attr(expr, attr.text)
                    }
                    else -> break
                }
            }
            return expr
        }

        private fun parsePrimary(): Expr {
            val t = peek()
            return when (t.type) {
                TokType.NUM -> {
                    next()
                    val numVal = when {
                        t.text.startsWith("0x", ignoreCase = true) -> t.text.substring(2).toLong(16).toDouble()
                        t.text.startsWith("0b", ignoreCase = true) -> t.text.substring(2).toLong(2).toDouble()
                        else -> t.text.toDouble()
                    }
                    Expr.Literal(numVal)
                }
                TokType.STR -> { next(); Expr.Literal(t.text) }
                TokType.ID -> { next(); Expr.Var(t.text) }
                TokType.LPAREN -> {
                    next()
                    if (peek().type == TokType.RPAREN) {
                        next()
                        Expr.ListLit(emptyList())
                    } else {
                        val first = parseOr()
                        if (peek().type == TokType.COMMA) {
                            val items = ArrayList<Expr>()
                            items.add(first)
                            while (peek().type == TokType.COMMA) {
                                next()
                                if (peek().type == TokType.RPAREN) break
                                items.add(parseOr())
                            }
                            if (peek().type != TokType.RPAREN) throw IllegalArgumentException("第 $lineNo 行元组缺少 ')'")
                            next()
                            Expr.ListLit(items)
                        } else {
                            if (peek().type != TokType.RPAREN) throw IllegalArgumentException("第 $lineNo 行表达式缺少 ')'")
                            next()
                            first
                        }
                    }
                }
                TokType.LBRACK -> {
                    next()
                    val items = ArrayList<Expr>()
                    if (peek().type != TokType.RBRACK) {
                        while (true) {
                            items.add(parseOr())
                            if (peek().type == TokType.COMMA) {
                                next()
                                if (peek().type == TokType.RBRACK) break
                            } else break
                        }
                    }
                    if (peek().type != TokType.RBRACK) throw IllegalArgumentException("第 $lineNo 行列表缺少 ']'")
                    next()
                    Expr.ListLit(items)
                }
                else -> throw IllegalArgumentException("第 $lineNo 行意外的符号: '${t.text}'")
            }
        }
    }

    private fun parseExpr(src: String, lineNo: Int): Expr {
        val toks = tokenize(src, lineNo)
        return ExprParser(toks, lineNo).parse()
    }

    // =========================================================================
    // 2. AST EXECUTOR & VALUE CONVERSION
    // =========================================================================
    private suspend fun executeBlock(stmts: List<Stmt>, vars: MutableMap<String, Any?>) {
        for (st in stmts) {
            if (trackEditorPp) onLineChanged(st.lineNo)
            checkControl()
            val pauseAfterStmt = stepOnce
            if (stepOnce) {
                stepOnce = false
                isPaused = false
                if (trackEditorPp) onStateChanged(ProgramRunState.RUNNING, "单步执行中")
            }
            executeStmt(st, vars)
            if (pauseAfterStmt && !stopRequested) {
                isPaused = true
                if (trackEditorPp) onStateChanged(ProgramRunState.PAUSED, "单步驻停")
            }
        }
    }

    private suspend fun executeStmt(st: Stmt, vars: MutableMap<String, Any?>) {
        when (st) {
            is Stmt.PassStmt -> Unit
            is Stmt.BreakStmt -> throw BreakSignal()
            is Stmt.ContinueStmt -> throw ContinueSignal()
            is Stmt.ExprStmt -> evalExpr(st.expr, vars, st.lineNo)
            is Stmt.AssignStmt -> {
                val rhsVal = evalExpr(st.value, vars, st.lineNo)
                if (st.indexExpr != null) {
                    val container = vars[st.name] as? MutableList<Any?>
                        ?: throw IllegalArgumentException("第 ${st.lineNo} 行变量 '${st.name}' 不是可修改列表")
                    val idx = toIntVal(evalExpr(st.indexExpr, vars, st.lineNo))
                    val realIdx = if (idx < 0) container.size + idx else idx
                    if (realIdx !in container.indices) {
                        throw IndexOutOfBoundsException("第 ${st.lineNo} 行索引越界: $idx")
                    }
                    container[realIdx] = applyCompoundOp(st.op, container[realIdx], rhsVal)
                } else {
                    vars[st.name] = applyCompoundOp(st.op, vars[st.name], rhsVal)
                }
            }
            is Stmt.IfStmt -> {
                var executed = false
                for ((condExpr, body) in st.branches) {
                    if (toBool(evalExpr(condExpr, vars, st.lineNo))) {
                        executeBlock(body, vars)
                        executed = true
                        break
                    }
                }
                if (!executed && st.elseBody.isNotEmpty()) {
                    executeBlock(st.elseBody, vars)
                }
            }
            is Stmt.ForStmt -> {
                val iterable = evalExpr(st.iterExpr, vars, st.lineNo)
                val items = when (iterable) {
                    is List<*> -> iterable
                    is String -> iterable.map { it.toString() }
                    else -> throw IllegalArgumentException("第 ${st.lineNo} 行 for 目标不可迭代: ${formatVal(iterable)}")
                }
                for (item in items) {
                    checkControl()
                    vars[st.varName] = item
                    try {
                        executeBlock(st.body, vars)
                    } catch (_: ContinueSignal) {
                        continue
                    } catch (_: BreakSignal) {
                        break
                    }
                }
            }
            is Stmt.WhileStmt -> {
                while (toBool(evalExpr(st.cond, vars, st.lineNo))) {
                    checkControl()
                    try {
                        executeBlock(st.body, vars)
                    } catch (_: ContinueSignal) {
                        continue
                    } catch (_: BreakSignal) {
                        break
                    }
                    delay(10)
                }
            }
        }
    }

    private fun applyCompoundOp(op: String, oldVal: Any?, rhsVal: Any?): Any? {
        return when (op) {
            "=" -> rhsVal
            "+=" -> if (oldVal is String || rhsVal is String) formatVal(oldVal) + formatVal(rhsVal) else toNum(oldVal) + toNum(rhsVal)
            "-=" -> toNum(oldVal) - toNum(rhsVal)
            "*=" -> toNum(oldVal) * toNum(rhsVal)
            "/=" -> toNum(oldVal) / toNum(rhsVal)
            else -> rhsVal
        }
    }

    private suspend fun evalExpr(e: Expr, vars: MutableMap<String, Any?>, lineNo: Int): Any? {
        return when (e) {
            is Expr.Literal -> e.value
            is Expr.Var -> {
                if (vars.containsKey(e.name)) vars[e.name]
                else if (e.name == "math") "__MATH_MODULE__"
                else throw IllegalArgumentException("第 $lineNo 行未定义变量或常量: '${e.name}'")
            }
            is Expr.ListLit -> {
                val list = ArrayList<Any?>(e.items.size)
                for (it in e.items) list.add(evalExpr(it, vars, lineNo))
                list
            }
            is Expr.Unary -> {
                val v = evalExpr(e.operand, vars, lineNo)
                when (e.op) {
                    "+" -> toNum(v)
                    "-" -> -toNum(v)
                    "~" -> toIntVal(v).inv().toDouble()
                    "not" -> !toBool(v)
                    else -> v
                }
            }
            is Expr.Binary -> {
                // Short-circuit logical operators
                if (e.op == "and") {
                    val l = evalExpr(e.left, vars, lineNo)
                    return if (!toBool(l)) l else evalExpr(e.right, vars, lineNo)
                }
                if (e.op == "or") {
                    val l = evalExpr(e.left, vars, lineNo)
                    return if (toBool(l)) l else evalExpr(e.right, vars, lineNo)
                }
                val l = evalExpr(e.left, vars, lineNo)
                val r = evalExpr(e.right, vars, lineNo)
                when (e.op) {
                    "+" -> when {
                        l is String || r is String -> formatVal(l) + formatVal(r)
                        l is List<*> && r is List<*> -> (l + r).toMutableList()
                        else -> toNum(l) + toNum(r)
                    }
                    "-" -> toNum(l) - toNum(r)
                    "*" -> toNum(l) * toNum(r)
                    "/" -> toNum(l) / toNum(r)
                    "//" -> floor(toNum(l) / toNum(r))
                    "%" -> toNum(l) % toNum(r)
                    "**" -> toNum(l).pow(toNum(r))
                    "&" -> (toIntVal(l) and toIntVal(r)).toDouble()
                    "|" -> (toIntVal(l) or toIntVal(r)).toDouble()
                    "^" -> (toIntVal(l) xor toIntVal(r)).toDouble()
                    "<<" -> (toIntVal(l) shl toIntVal(r)).toDouble()
                    ">>" -> (toIntVal(l) shr toIntVal(r)).toDouble()
                    "==" -> valuesEqual(l, r)
                    "!=" -> !valuesEqual(l, r)
                    "<" -> toNum(l) < toNum(r)
                    "<=" -> toNum(l) <= toNum(r)
                    ">" -> toNum(l) > toNum(r)
                    ">=" -> toNum(l) >= toNum(r)
                    "in" -> when (r) {
                        is List<*> -> r.any { valuesEqual(l, it) }
                        is String -> formatVal(l) in r
                        else -> false
                    }
                    "not in" -> when (r) {
                        is List<*> -> r.none { valuesEqual(l, it) }
                        is String -> formatVal(l) !in r
                        else -> true
                    }
                    else -> throw IllegalArgumentException("第 $lineNo 行不支持运算符: ${e.op}")
                }
            }
            is Expr.Index -> {
                val target = evalExpr(e.target, vars, lineNo)
                val idx = toIntVal(evalExpr(e.index, vars, lineNo))
                when (target) {
                    is List<*> -> {
                        val realIdx = if (idx < 0) target.size + idx else idx
                        if (realIdx !in target.indices) throw IndexOutOfBoundsException("第 $lineNo 行列表索引越界: $idx (长度=${target.size})")
                        target[realIdx]
                    }
                    is String -> {
                        val realIdx = if (idx < 0) target.length + idx else idx
                        if (realIdx !in target.indices) throw IndexOutOfBoundsException("第 $lineNo 行字符串索引越界: $idx")
                        target[realIdx].toString()
                    }
                    else -> throw IllegalArgumentException("第 $lineNo 行对象不支持下标访问: ${formatVal(target)}")
                }
            }
            is Expr.Attr -> {
                val obj = evalExpr(e.target, vars, lineNo)
                if (obj == "__MATH_MODULE__") {
                    when (e.attr) {
                        "pi" -> Math.PI
                        "e" -> Math.E
                        else -> "__MATH_FN__:${e.attr}"
                    }
                } else {
                    throw IllegalArgumentException("第 $lineNo 行不支持属性访问: .${e.attr}")
                }
            }
            is Expr.Call -> {
                val fnName = when (val c = e.callee) {
                    is Expr.Var -> c.name
                    is Expr.Attr -> {
                        val resolved = evalExpr(c, vars, lineNo) as? String ?: ""
                        if (resolved.startsWith("__MATH_FN__:")) "math." + resolved.removePrefix("__MATH_FN__:")
                        else c.attr
                    }
                    else -> throw IllegalArgumentException("第 $lineNo 行非法函数调用")
                }
                val posVals = ArrayList<Any?>(e.posArgs.size)
                for (a in e.posArgs) posVals.add(evalExpr(a, vars, lineNo))
                val kwVals = LinkedHashMap<String, Any?>()
                for ((k, vExpr) in e.kwArgs) kwVals[k] = evalExpr(vExpr, vars, lineNo)
                invokeBuiltin(fnName, posVals, kwVals, lineNo)
            }
        }
    }

    // =========================================================================
    // 3. COMPLETE DESKTOP-PARITY ROBOT / MODBUS / ARDUINO INSTRUCTION LIBRARY
    // =========================================================================
    private suspend fun invokeBuiltin(
        rawName: String,
        args: List<Any?>,
        kwargs: Map<String, Any?>,
        lineNo: Int
    ): Any? {
        val simTag = if (board.connected) "" else "[仿真]"
        val plcModeTag = if (plc.mode == PlcModbusClient.Mode.DIRECT_TCP) "TCP" else "R3-TCP"

        fun argAt(idx: Int, vararg names: String): Any? {
            for (n in names) if (kwargs.containsKey(n)) return kwargs[n]
            return args.getOrNull(idx)
        }

        fun optSlaveId(posIdx: Int): Int? {
            val raw = argAt(posIdx, "slave_id", "unit", "id") ?: return null
            return toIntVal(raw).coerceIn(0, 255)
        }

        val fnName = if (rawName == "WAIT_MODBUS_COLI") {
            onLog("ℹ 检测到拼写 WAIT_MODBUS_COLI，已自动兼容按 WAIT_MODBUS_COIL 执行")
            "WAIT_MODBUS_COIL"
        } else rawName

        return when (fnName) {
            // ---------- 1. 机器人运动与示教指令 ----------
            "MOVJ" -> {
                checkControl()
                val (qTarget, cmdSpd) = parseJointsAndSpeed(args, kwargs["speed"], lineNo)
                val override = getGlobalSpeedPct().coerceIn(5, 100).toDouble()
                val effSpd = max(4.0, cmdSpd * (override / 100.0))
                val steps = (48.0 / (effSpd / 100.0)).roundToInt().coerceIn(10, 350)
                val qStart = getCurrentQ()
                val grip = getCurrentGripper()
                onLog("▶ MOVJ -> [${qTarget.joinToString(", ") { "%.1f".format(it) }}] (速度:${cmdSpd.roundToInt()}%×${override.roundToInt()}%=${effSpd.roundToInt()}%)")
                for (s in 1..steps) {
                    checkControl()
                    val t = s.toDouble() / steps
                    val q = DoubleArray(4) { i -> (1.0 - t) * qStart[i] + t * qTarget[i] }
                    if (board.connected) board.sendJoints(q, grip)
                    onPoseUpdated(q, grip)
                    sleepInterruptible(20)
                }
                null
            }

            "MOVL" -> {
                checkControl()
                val (qTarget, cmdSpd) = parseJointsAndSpeed(args, kwargs["speed"], lineNo)
                val override = getGlobalSpeedPct().coerceIn(5, 100).toDouble()
                val effSpd = max(4.0, cmdSpd * (override / 100.0))
                val steps = (52.0 / (effSpd / 100.0)).roundToInt().coerceIn(12, 380)
                val qStart = getCurrentQ()
                val pv0 = kin.poseVector(qStart)
                val pv1 = kin.poseVector(qTarget)
                val grip = getCurrentGripper()
                onLog("▶ MOVL -> [${qTarget.joinToString(", ") { "%.1f".format(it) }}] (速度:${cmdSpd.roundToInt()}%×${override.roundToInt()}%=${effSpd.roundToInt()}%)")
                var qPrev = qStart.copyOf()
                for (s in 1..steps) {
                    checkControl()
                    val t = s.toDouble() / steps
                    val p = doubleArrayOf(
                        (1.0 - t) * pv0[0] + t * pv1[0],
                        (1.0 - t) * pv0[1] + t * pv1[1],
                        (1.0 - t) * pv0[2] + t * pv1[2]
                    )
                    val pitch = (1.0 - t) * pv0[3] + t * pv1[3]
                    val ik = kin.inverseKinematics(p, pitch, qPrev)
                    if (!ik.ok) throw IllegalStateException("第 $lineNo 行 MOVL 逆解失败: ${ik.message}")
                    qPrev = ik.qDeg
                    if (board.connected) board.sendJoints(qPrev, grip)
                    onPoseUpdated(qPrev, grip)
                    sleepInterruptible(20)
                }
                null
            }

            "MOVL_POSE" -> {
                checkControl()
                if (args.size < 3) throw IllegalArgumentException("第 $lineNo 行 MOVL_POSE 需要 X, Y, Z [, Pitch, Speed]")
                val x = toNum(args[0]); val y = toNum(args[1]); val z = toNum(args[2])
                val pitch = argAt(3, "pitch")?.let { toNum(it) } ?: -90.0
                val spdRaw = kwargs["speed"] ?: args.getOrNull(4)
                val ik = kin.inverseKinematics(doubleArrayOf(x, y, z), pitch, getCurrentQ())
                if (!ik.ok) throw IllegalStateException("第 $lineNo 行 MOVL_POSE 目标不可达: ${ik.message}")
                val qList = ik.qDeg.map { it as Any? }.toMutableList()
                invokeBuiltin("MOVL", listOf(qList), if (spdRaw != null) mapOf("speed" to spdRaw) else emptyMap(), lineNo)
            }

            "GRIPPER" -> {
                checkControl()
                val pct = toIntVal(argAt(0, "pct") ?: 50).coerceIn(0, 100)
                onLog("▶ GRIPPER($pct%) [CH4 夹爪开合]")
                val q = getCurrentQ()
                if (board.connected) board.sendJoints(q, pct)
                onPoseUpdated(q, pct)
                sleepInterruptible(140)
                null
            }

            "HOME" -> {
                checkControl()
                val cmdSpd = parseCustomSpeed(argAt(0, "speed"), 100.0)
                val override = getGlobalSpeedPct().coerceIn(5, 100).toDouble()
                val effSpd = max(4.0, cmdSpd * (override / 100.0))

                val orderArg = argAt(1, "order")
                val axisOrder = if (orderArg is List<*>) {
                    orderArg.map { toIntVal(it) - 1 }.filter { it in 0..3 }.ifEmpty { listOf(3, 2, 1, 0) }
                } else {
                    listOf(3, 2, 1, 0)
                }
                val orderStr = axisOrder.joinToString("→") { "J${it + 1}" }
                onLog("▶ HOME 逐轴回零 (顺序:$orderStr, 速度:${cmdSpd.roundToInt()}%×${override.roundToInt()}%=${effSpd.roundToInt()}%)")

                val degPerStep = max(0.08, 60.0 * (effSpd / 100.0) * 0.02)
                val qWork = getCurrentQ().copyOf()
                var grip = getCurrentGripper()

                for (ax in axisOrder) {
                    checkControl()
                    val startVal = qWork[ax]
                    val diff = -startVal
                    if (abs(diff) < 0.05) continue
                    val steps = ceil(abs(diff) / degPerStep).toInt().coerceIn(8, 350)
                    onLog("  ↳ 回零 J${ax + 1}: ${"%.1f".format(startVal)}° → 0.0°")
                    for (s in 1..steps) {
                        checkControl()
                        qWork[ax] = startVal + diff * (s.toDouble() / steps)
                        if (board.connected) board.sendJoints(qWork, grip)
                        onPoseUpdated(qWork.copyOf(), grip)
                        sleepInterruptible(20)
                    }
                    qWork[ax] = 0.0
                }

                val gripArg = argAt(2, "gripper")
                if (gripArg != null) {
                    val targetG = toIntVal(gripArg).coerceIn(0, 100)
                    val startG = grip
                    val gDiff = targetG - startG
                    if (abs(gDiff) >= 1) {
                        val gSteps = ceil(abs(gDiff) / max(0.5, 60.0 * (effSpd / 100.0) * 0.02)).toInt().coerceIn(6, 150)
                        onLog("  ↳ 回零 夹爪: $startG% → $targetG%")
                        for (s in 1..gSteps) {
                            checkControl()
                            grip = (startG + gDiff * (s.toDouble() / gSteps)).roundToInt()
                            if (board.connected) board.sendJoints(qWork, grip)
                            onPoseUpdated(qWork.copyOf(), grip)
                            sleepInterruptible(20)
                        }
                    }
                }
                null
            }

            "SET_TCP" -> {
                checkControl()
                val tx = toNum(argAt(0, "x") ?: 0.0)
                val ty = toNum(argAt(1, "y") ?: 0.0)
                val tz = toNum(argAt(2, "z") ?: 65.0)
                val rx = toNum(argAt(3, "rx") ?: 0.0)
                val ry = toNum(argAt(4, "ry") ?: 0.0)
                val rz = toNum(argAt(5, "rz") ?: 180.0)
                kin.setTcp(doubleArrayOf(tx, ty, tz), doubleArrayOf(rx, ry, rz))
                onLog("• $simTag SET_TCP(XYZ=(${"%.1f".format(tx)},${"%.1f".format(ty)},${"%.1f".format(tz)})mm, RPY=(${rx.roundToInt()},${ry.roundToInt()},${rz.roundToInt()})°)")
                onPoseUpdated(getCurrentQ(), getCurrentGripper())
                null
            }

            "WAIT_DI" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 2)
                val want = if (toBool(argAt(1, "state") ?: 1)) 1 else 0
                val timeoutMs = toIntVal(argAt(2, "timeout_ms", "timeout") ?: 0).toLong().coerceAtLeast(0L)
                onLog("⏳ WAIT_DI(D$pin == $want) $simTag")
                if (trackEditorPp) onStateChanged(ProgramRunState.WAITING, "等 D$pin==$want")
                try {
                    if (!board.connected) {
                        sleepInterruptible(250)
                        return true
                    }
                    val t0 = System.currentTimeMillis()
                    while (true) {
                        checkControl()
                        if (board.digitalRead(pin) == want) return true
                        if (timeoutMs > 0L && (System.currentTimeMillis() - t0) >= timeoutMs) {
                            onLog("⚠ WAIT_DI(D$pin) 超时")
                            return false
                        }
                        sleepInterruptible(30)
                    }
                } finally {
                    if (trackEditorPp && !stopRequested && !isPaused) {
                        onStateChanged(ProgramRunState.RUNNING, "运行中")
                    }
                }
            }

            // ---------- 2. PLC Modbus TCP 统一读写与等待指令 (100% 桌面一致) ----------
            "MODBUS_READ_HR" -> {
                checkControl()
                val first = argAt(0, "addr_or_ip", "addr") ?: 0
                val ipOv: String?; val addr: Int; val cnt: Int; val sid: Int?
                if (first is String) {
                    ipOv = first
                    addr = toIntVal(argAt(1, "count_or_addr", "addr") ?: 0)
                    cnt = toIntVal(argAt(2, "extra", "count") ?: 1)
                    sid = optSlaveId(3)
                } else {
                    ipOv = null
                    addr = toIntVal(first)
                    cnt = toIntVal(argAt(1, "count_or_addr", "count") ?: 1)
                    sid = optSlaveId(2)
                }
                val (vals, isSim) = plc.readHolding(addr, cnt, sid, ipOv)
                val tag = if (isSim) "[仿真]" else "[$plcModeTag]"
                onLog(if (vals.isEmpty()) "• $tag MODBUS_READ_HR(HR$addr, cnt=$cnt) 失败: ${plc.lastErrorDetail}" else "• $tag MODBUS_READ_HR(HR$addr, cnt=$cnt) -> $vals")
                vals.map { it.toDouble() as Any? }.toMutableList()
            }

            "MODBUS_WRITE_HR" -> {
                checkControl()
                val first = argAt(0, "addr_or_ip", "addr") ?: 0
                val ipOv: String?; val addr: Int; val v: Int; val sid: Int?
                if (first is String) {
                    ipOv = first
                    addr = toIntVal(argAt(1, "val_or_addr", "addr") ?: 0)
                    v = toIntVal(argAt(2, "extra", "val", "value") ?: 0)
                    sid = optSlaveId(3)
                } else {
                    ipOv = null
                    addr = toIntVal(first)
                    v = toIntVal(argAt(1, "val_or_addr", "val", "value") ?: 0)
                    sid = optSlaveId(2)
                }
                val (ok, isSim) = plc.writeHolding(addr, v, sid, ipOv)
                val tag = if (isSim) "[仿真]" else "[$plcModeTag]"
                onLog(if (ok) "• $tag MODBUS_WRITE_HR(HR$addr = $v) -> 成功" else "• $tag MODBUS_WRITE_HR(HR$addr = $v) -> 失败: ${plc.lastErrorDetail}")
                ok
            }

            "MODBUS_WRITE_MULTI_HR" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val valsArg = argAt(1, "values") as? List<*>
                    ?: throw IllegalArgumentException("第 $lineNo 行 MODBUS_WRITE_MULTI_HR 第 2 参数必须为列表，如 [10, 20, 30]")
                val sid = optSlaveId(2)
                var allOk = true
                val intList = valsArg.map { toIntVal(it) }
                for ((idx, v) in intList.withIndex()) {
                    val (ok, _) = plc.writeHolding(addr + idx, v, sid)
                    allOk = allOk && ok
                }
                onLog("• [$plcModeTag] MODBUS_WRITE_MULTI_HR(HR$addr, $intList) -> ${if (allOk) "成功" else "失败: ${plc.lastErrorDetail}"}")
                allOk
            }

            "MODBUS_READ_COIL" -> {
                checkControl()
                val first = argAt(0, "addr_or_ip", "addr") ?: 0
                val ipOv: String?; val addr: Int; val sid: Int?
                if (first is String) {
                    ipOv = first
                    addr = toIntVal(argAt(1, "addr_if_ip", "addr") ?: 0)
                    sid = optSlaveId(2)
                } else {
                    ipOv = null
                    addr = toIntVal(first)
                    sid = optSlaveId(1)
                }
                val (v, isSim) = plc.readCoil(addr, sid, ipOv)
                val tag = if (isSim) "[仿真]" else "[$plcModeTag]"
                onLog(if (v < 0) "• $tag MODBUS_READ_COIL(Coil$addr) 失败: ${plc.lastErrorDetail}" else "• $tag MODBUS_READ_COIL(Coil$addr) -> $v")
                (if (v < 0) 0 else v).toDouble()
            }

            "MODBUS_WRITE_COIL" -> {
                checkControl()
                val first = argAt(0, "addr_or_ip", "addr") ?: 0
                val ipOv: String?; val addr: Int; val st: Boolean; val sid: Int?
                if (first is String) {
                    ipOv = first
                    addr = toIntVal(argAt(1, "state_or_addr", "addr") ?: 0)
                    st = toBool(argAt(2, "extra", "state") ?: false)
                    sid = optSlaveId(3)
                } else {
                    ipOv = null
                    addr = toIntVal(first)
                    st = toBool(argAt(1, "state_or_addr", "state") ?: false)
                    sid = optSlaveId(2)
                }
                val (ok, isSim) = plc.writeCoil(addr, st, sid, ipOv)
                val tag = if (isSim) "[仿真]" else "[$plcModeTag]"
                onLog(if (ok) "• $tag MODBUS_WRITE_COIL(Coil$addr = ${if (st) 1 else 0}) -> 成功" else "• $tag MODBUS_WRITE_COIL(Coil$addr = ${if (st) 1 else 0}) -> 失败: ${plc.lastErrorDetail}")
                ok
            }

            "WAIT_MODBUS_HR" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr", "reg") ?: 0)
                val targetVal = toIntVal(argAt(1, "target_val", "val", "value", "target") ?: 1)
                val timeoutMs = toIntVal(argAt(2, "timeout_ms", "timeout") ?: 0).toLong().coerceAtLeast(0L)
                val sid = optSlaveId(3)
                val timeoutTag = if (timeoutMs > 0L) "超时 ${timeoutMs}ms" else "无限等待"
                onLog("⏳ WAIT_MODBUS_HR(HR$addr == $targetVal, $timeoutTag) [$plcModeTag]")
                if (trackEditorPp) onStateChanged(ProgramRunState.WAITING, "等 HR$addr==$targetVal")
                try {
                    val t0 = System.currentTimeMillis()
                    var lastErrLog = 0L
                    while (true) {
                        checkControl()
                        val (vals, isSim) = plc.readHolding(addr, 1, sid)
                        if (isSim) {
                            sleepInterruptible(250)
                            onLog("✅ [仿真] WAIT_MODBUS_HR(HR$addr == $targetVal) 已触发")
                            return true
                        }
                        if (vals.isNotEmpty() && vals[0] == targetVal) {
                            onLog("✅ WAIT_MODBUS_HR(HR$addr == $targetVal) 满足条件 (${System.currentTimeMillis() - t0}ms)")
                            return true
                        }
                        val now = System.currentTimeMillis()
                        if (vals.isEmpty() && now - lastErrLog >= 2000L) {
                            lastErrLog = now
                            onLog("⚠ WAIT_MODBUS_HR(HR$addr) 轮询异常: ${plc.lastErrorDetail}")
                        }
                        if (timeoutMs > 0L && (now - t0) >= timeoutMs) {
                            onLog("⚠ WAIT_MODBUS_HR(HR$addr) 超时 (${timeoutMs}ms)")
                            return false
                        }
                        sleepInterruptible(50)
                    }
                } finally {
                    if (trackEditorPp && !stopRequested && !isPaused) {
                        onStateChanged(ProgramRunState.RUNNING, "运行中")
                    }
                }
            }

            "WAIT_MODBUS_COIL" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr", "coil") ?: 0)
                val want = if (toBool(argAt(1, "target_state", "state", "target") ?: true)) 1 else 0
                val timeoutMs = toIntVal(argAt(2, "timeout_ms", "timeout") ?: 0).toLong().coerceAtLeast(0L)
                val sid = optSlaveId(3)
                val timeoutTag = if (timeoutMs > 0L) "超时 ${timeoutMs}ms" else "无限等待"
                onLog("⏳ WAIT_MODBUS_COIL(Coil$addr == $want, $timeoutTag) [$plcModeTag]")
                if (trackEditorPp) onStateChanged(ProgramRunState.WAITING, "等 Coil$addr==$want")
                try {
                    val t0 = System.currentTimeMillis()
                    var lastErrLog = 0L
                    while (true) {
                        checkControl()
                        val (v, isSim) = plc.readCoil(addr, sid)
                        if (isSim) {
                            sleepInterruptible(250)
                            onLog("✅ [仿真] WAIT_MODBUS_COIL(Coil$addr == $want) 已触发")
                            return true
                        }
                        if (v == want) {
                            onLog("✅ WAIT_MODBUS_COIL(Coil$addr == $want) 满足条件 (${System.currentTimeMillis() - t0}ms)")
                            return true
                        }
                        val now = System.currentTimeMillis()
                        if (v < 0 && now - lastErrLog >= 2000L) {
                            lastErrLog = now
                            onLog("⚠ WAIT_MODBUS_COIL(Coil$addr) 轮询异常: ${plc.lastErrorDetail}")
                        }
                        if (timeoutMs > 0L && (now - t0) >= timeoutMs) {
                            onLog("⚠ WAIT_MODBUS_COIL(Coil$addr) 超时 (${timeoutMs}ms)")
                            return false
                        }
                        sleepInterruptible(50)
                    }
                } finally {
                    if (trackEditorPp && !stopRequested && !isPaused) {
                        onStateChanged(ProgramRunState.RUNNING, "运行中")
                    }
                }
            }

            // ---------- 3. R3 / ESP32 控制板自身 Modbus 寄存器与线圈 ----------
            "R3_READ_HR" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val cnt = toIntVal(argAt(1, "count") ?: 1)
                val vals = if (!board.connected) List(cnt) { 0 } else board.mbReadHr(addr, cnt)
                onLog("• $simTag R3_READ_HR(HR$addr, cnt=$cnt) -> $vals")
                vals.map { it.toDouble() as Any? }.toMutableList()
            }

            "R3_WRITE_HR" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val v = toIntVal(argAt(1, "val", "value") ?: 0)
                val ok = if (!board.connected) true else board.mbWriteHr(addr, v)
                onLog("• $simTag R3_WRITE_HR(HR$addr = $v) -> ${if (ok) "成功" else "失败"}")
                ok
            }

            "R3_READ_COIL" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val v = if (!board.connected) 0 else board.mbReadCoil(addr)
                onLog("• $simTag R3_READ_COIL(Coil$addr) -> $v")
                v.toDouble()
            }

            "R3_WRITE_COIL" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val st = toBool(argAt(1, "state") ?: false)
                val ok = if (!board.connected) true else board.mbWriteCoil(addr, st)
                onLog("• $simTag R3_WRITE_COIL(Coil$addr = ${if (st) 1 else 0}) -> ${if (ok) "成功" else "失败"}")
                ok
            }

            // ---------- 4. Arduino 原生底层硬件库指令 (与桌面端 100% 一致) ----------
            "pinMode" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 13)
                val mode = toIntVal(argAt(1, "mode") ?: 1)
                if (board.connected) board.pinMode(pin, mode)
                onLog("• $simTag pinMode($pin, $mode)")
                null
            }

            "digitalWrite" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 13)
                val v = if (toBool(argAt(1, "val") ?: 0)) 1 else 0
                if (board.connected) board.digitalWrite(pin, v)
                onLog("• $simTag digitalWrite($pin, $v)")
                null
            }

            "digitalRead" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 2)
                val v = if (board.connected) board.digitalRead(pin) else 0
                onLog("• $simTag digitalRead($pin) -> $v")
                v.toDouble()
            }

            "analogWrite" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 9)
                val v = toIntVal(argAt(1, "val") ?: 0)
                if (board.connected) board.analogWrite(pin, v)
                onLog("• $simTag analogWrite($pin, $v)")
                null
            }

            "analogRead" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 14)
                val v = if (board.connected) board.analogRead(pin) else 0
                onLog("• $simTag analogRead($pin) -> $v")
                v.toDouble()
            }

            "pulseIn" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 7)
                val st = if (toBool(argAt(1, "state") ?: 1)) 1 else 0
                val timeoutUs = toIntVal(argAt(2, "timeout_us") ?: 30000)
                val v = if (board.connected) board.pulseIn(pin, st, timeoutUs) else 0L
                onLog("• $simTag pulseIn($pin, $st) -> ${v}us")
                v.toDouble()
            }

            "servoWriteUs" -> {
                checkControl()
                val ch = toIntVal(argAt(0, "ch") ?: 4)
                val us = toIntVal(argAt(1, "us") ?: 1500)
                if (board.connected) board.servoWriteUs(ch, us)
                onLog("• $simTag servoWriteUs(CH$ch, ${us}us)")
                null
            }

            "i2cWrite" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val reg = toIntVal(argAt(1, "reg") ?: 0)
                val bytes = toByteArrayArg(argAt(2, "data"))
                val st = if (board.connected) board.i2cWrite(addr, reg, bytes) else 0
                onLog("• $simTag i2cWrite(0x%02X, 0x%02X) -> $st".format(addr and 0xFF, reg and 0xFF))
                st.toDouble()
            }

            "i2cRead" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val reg = toIntVal(argAt(1, "reg") ?: 0)
                val length = toIntVal(argAt(2, "length") ?: 1)
                val res = if (board.connected) board.i2cRead(addr, reg, length) else List(length) { 0 }
                onLog("• $simTag i2cRead(0x%02X, 0x%02X) -> $res".format(addr and 0xFF, reg and 0xFF))
                res.map { it.toDouble() as Any? }.toMutableList()
            }

            "spiTransfer" -> {
                checkControl()
                val csPin = toIntVal(argAt(0, "cs_pin") ?: 9)
                val bytes = toByteArrayArg(argAt(1, "data"))
                val res = if (board.connected) board.spiTransfer(csPin, bytes) else List(bytes.size) { 0 }
                onLog("• $simTag spiTransfer(CS=$csPin) -> $res")
                res.map { it.toDouble() as Any? }.toMutableList()
            }

            "tone" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 8)
                val freq = toIntVal(argAt(1, "freq") ?: 1000)
                val dur = toIntVal(argAt(2, "dur") ?: 0)
                if (board.connected) board.tone(pin, freq, dur)
                onLog("• $simTag tone(D$pin, ${freq}Hz, ${dur}ms)")
                null
            }

            "noTone" -> {
                checkControl()
                val pin = toIntVal(argAt(0, "pin") ?: 8)
                if (board.connected) board.noTone(pin)
                onLog("• $simTag noTone(D$pin)")
                null
            }

            "eepromWrite" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val v = toIntVal(argAt(1, "val") ?: 0)
                if (board.connected) board.eepromWrite(addr, v)
                onLog("• $simTag eepromWrite($addr, $v)")
                null
            }

            "eepromRead" -> {
                checkControl()
                val addr = toIntVal(argAt(0, "addr") ?: 0)
                val v = if (board.connected) board.eepromRead(addr) else 0
                onLog("• $simTag eepromRead($addr) -> $v")
                v.toDouble()
            }

            // ---------- 5. 延时、计时、数学、位运算与工具函数 (100% 桌面一致) ----------
            "delay" -> {
                val ms = toNum(argAt(0, "ms") ?: 0.0).toLong().coerceAtLeast(0L)
                sleepInterruptible(ms)
                null
            }

            "delayMicroseconds" -> {
                val us = toNum(argAt(0, "us") ?: 0.0).toLong().coerceAtLeast(0L)
                if (us >= 1000L) sleepInterruptible(us / 1000L)
                else checkControl()
                null
            }

            "millis" -> ((System.nanoTime() - startTimeNanos) / 1_000_000L).toDouble()
            "micros" -> ((System.nanoTime() - startTimeNanos) / 1_000L).toDouble()

            "map" -> {
                val x = toNum(args[0]); val inMin = toNum(args[1]); val inMax = toNum(args[2])
                val outMin = toNum(args[3]); val outMax = toNum(args[4])
                (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin
            }
            "constrain" -> toNum(args[0]).coerceIn(toNum(args[1]), toNum(args[2]))
            "abs", "math.fabs" -> abs(toNum(args[0]))
            "min" -> {
                val flat = if (args.size == 1 && args[0] is List<*>) (args[0] as List<*>) else args
                flat.minOf { toNum(it) }
            }
            "max" -> {
                val flat = if (args.size == 1 && args[0] is List<*>) (args[0] as List<*>) else args
                flat.maxOf { toNum(it) }
            }
            "pow", "math.pow" -> toNum(args[0]).pow(toNum(args[1]))
            "sq" -> toNum(args[0]).let { it * it }
            "sqrt", "math.sqrt" -> sqrt(toNum(args[0]))
            "sin", "math.sin" -> sin(toNum(args[0]))
            "cos", "math.cos" -> cos(toNum(args[0]))
            "tan", "math.tan" -> tan(toNum(args[0]))
            "radians", "math.radians" -> Math.toRadians(toNum(args[0]))
            "degrees", "math.degrees" -> Math.toDegrees(toNum(args[0]))
            "math.floor" -> floor(toNum(args[0]))
            "math.ceil" -> ceil(toNum(args[0]))
            "math.atan2" -> atan2(toNum(args[0]), toNum(args[1]))
            "math.hypot" -> hypot(toNum(args[0]), toNum(args[1]))
            "bitRead" -> ((toIntVal(args[0]) shr toIntVal(args[1])) and 1).toDouble()
            "bitSet" -> (toIntVal(args[0]) or (1 shl toIntVal(args[1]))).toDouble()
            "bitClear" -> (toIntVal(args[0]) and (1 shl toIntVal(args[1])).inv()).toDouble()
            "bitWrite" -> {
                val x = toIntVal(args[0]); val n = toIntVal(args[1]); val v = toBool(args[2])
                (if (v) (x or (1 shl n)) else (x and (1 shl n).inv())).toDouble()
            }
            "lowByte" -> (toIntVal(args[0]) and 0xFF).toDouble()
            "highByte" -> ((toIntVal(args[0]) shr 8) and 0xFF).toDouble()
            "random" -> {
                if (args.size <= 1) {
                    val hi = maxOf(1, toIntVal(args.getOrElse(0) { 100 }))
                    rng.nextInt(hi).toDouble()
                } else {
                    val lo = toIntVal(args[0]); val hi = maxOf(lo + 1, toIntVal(args[1]))
                    (lo + rng.nextInt(hi - lo)).toDouble()
                }
            }
            "randomSeed" -> {
                rng = Random(toIntVal(args.getOrElse(0) { 0 }).toLong())
                null
            }
            "range" -> {
                val start: Int; val stop: Int; val step: Int
                when (args.size) {
                    1 -> { start = 0; stop = toIntVal(args[0]); step = 1 }
                    2 -> { start = toIntVal(args[0]); stop = toIntVal(args[1]); step = 1 }
                    else -> { start = toIntVal(args[0]); stop = toIntVal(args[1]); step = toIntVal(args[2]).let { if (it == 0) 1 else it } }
                }
                val out = ArrayList<Any?>()
                var cur = start
                var guard = 0
                while (((step > 0 && cur < stop) || (step < 0 && cur > stop)) && guard < 10000) {
                    out.add(cur.toDouble())
                    cur += step
                    guard++
                }
                out
            }
            "len" -> when (val x = args.firstOrNull()) {
                is List<*> -> x.size.toDouble()
                is String -> x.length.toDouble()
                else -> 0.0
            }
            "int" -> toIntVal(args.firstOrNull()).toDouble()
            "float" -> toNum(args.firstOrNull())
            "round" -> {
                val x = toNum(args.firstOrNull())
                val digits = args.getOrNull(1)?.let { toIntVal(it) } ?: 0
                if (digits <= 0) round(x)
                else {
                    val p = 10.0.pow(digits)
                    round(x * p) / p
                }
            }
            "str" -> formatVal(args.firstOrNull())
            "bool" -> toBool(args.firstOrNull())
            "list" -> when (val x = args.firstOrNull()) {
                is List<*> -> x.toMutableList()
                else -> mutableListOf<Any?>()
            }
            "PRINT", "print" -> {
                onLog("📝 " + args.joinToString(" ") { formatVal(it) })
                null
            }

            else -> throw IllegalArgumentException("第 $lineNo 行未知指令: '$fnName'")
        }
    }

    private fun parseJointsAndSpeed(args: List<Any?>, kwSpeed: Any?, lineNo: Int): Pair<DoubleArray, Double> {
        var speedRaw: Any? = kwSpeed
        val arr: List<Double>
        if (args.isNotEmpty() && args[0] is List<*>) {
            arr = (args[0] as List<*>).map { toNum(it) }
            if (speedRaw == null && args.size >= 2) speedRaw = args[1]
        } else if (args.size == 5) {
            arr = (0..3).map { toNum(args[it]) }
            if (speedRaw == null) speedRaw = args[4]
        } else if (args.size == 4) {
            arr = (0..3).map { toNum(args[it]) }
        } else {
            throw IllegalArgumentException("第 $lineNo 行 MOVJ / MOVL 需要 4 个关节角 (J1~J4)，可选第 5 个速度参数")
        }
        if (arr.size != 4) throw IllegalArgumentException("第 $lineNo 行关节角数量必须为 4 个 (J1~J4)")
        val qClamped = DoubleArray(4) { i -> arr[i].coerceIn(kin.jointLimits[i][0], kin.jointLimits[i][1]) }
        val cmdSpeed = parseCustomSpeed(speedRaw, 100.0)
        return Pair(qClamped, cmdSpeed)
    }

    private fun parseCustomSpeed(valObj: Any?, defaultVal: Double): Double {
        if (valObj == null) return defaultVal
        if (valObj is Number) return valObj.toDouble().coerceIn(1.0, 100.0)
        if (valObj is String) {
            val s = valObj.trim().lowercase().removeSuffix("%")
            SPEED_PRESETS[s]?.let { return it }
            if (s.startsWith("v")) {
                s.substring(1).toDoubleOrNull()?.let { return it.coerceIn(1.0, 100.0) }
            }
            s.toDoubleOrNull()?.let { return it.coerceIn(1.0, 100.0) }
        }
        return defaultVal
    }

    private fun toNum(v: Any?): Double = when (v) {
        null -> 0.0
        is Number -> v.toDouble()
        is Boolean -> if (v) 1.0 else 0.0
        is String -> v.trim().toDoubleOrNull() ?: 0.0
        else -> 0.0
    }

    private fun toIntVal(v: Any?): Int = toNum(v).roundToInt()

    private fun toBool(v: Any?): Boolean = when (v) {
        null -> false
        is Boolean -> v
        is Number -> v.toDouble() != 0.0
        is String -> {
            val s = v.trim()
            s.isNotEmpty() && !s.equals("false", true) && !s.equals("low", true) && s != "0"
        }
        is List<*> -> v.isNotEmpty()
        else -> true
    }

    private fun toByteArrayArg(v: Any?): ByteArray = when (v) {
        is List<*> -> ByteArray(v.size) { i -> (toIntVal(v[i]) and 0xFF).toByte() }
        is Number -> byteArrayOf((toIntVal(v) and 0xFF).toByte())
        is String -> v.toByteArray(Charsets.UTF_8)
        else -> ByteArray(0)
    }

    private fun valuesEqual(a: Any?, b: Any?): Boolean {
        if (a == null && b == null) return true
        if (a == null || b == null) return false
        if ((a is Number || a is Boolean) && (b is Number || b is Boolean)) {
            return abs(toNum(a) - toNum(b)) < 1e-6
        }
        if (a is List<*> && b is List<*>) {
            if (a.size != b.size) return false
            return a.indices.all { valuesEqual(a[it], b[it]) }
        }
        return a == b
    }

    private fun formatVal(v: Any?): String = when (v) {
        null -> "None"
        is Boolean -> if (v) "True" else "False"
        is Double -> if (abs(v - v.roundToLong().toDouble()) < 1e-9) v.roundToLong().toString() else "%.3f".format(v).trimEnd('0').trimEnd('.')
        is List<*> -> "[" + v.joinToString(", ") { formatVal(it) } + "]"
        else -> v.toString()
    }
}
