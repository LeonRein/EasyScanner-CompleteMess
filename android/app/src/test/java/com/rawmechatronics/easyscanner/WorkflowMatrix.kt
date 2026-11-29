package com.rawmechatronics.easyscanner

import java.io.File

/**
 * The step × component matrix of docs/workflow.md, for the tests of the
 * rows the app owns (the focus mode, the analysis size, what the panels
 * show). The engine's rows are checked by the core's tests
 * (`e2e_tests::workflow`), which read the same table with the same rules:
 * a table between `<!-- matrix:begin -->` and `<!-- matrix:end -->`, one
 * row per component id in backticks (followed by `*(app)*` for a row the
 * app implements), one column per step or sub-state
 * (`CALIBRATE.collecting`), each cell a keyword optionally followed by
 * " — " and an explanation.
 */
data class WorkflowMatrix(val columns: List<Column>, val rows: List<Row>) {

    /** A step, or one of its sub-states where they differ. */
    data class Column(val step: Step, val sub: String?) {
        override fun toString() = sub?.let { "${step.id}.$it" } ?: step.id

        companion object {
            fun parse(s: String): Column {
                val dot = s.indexOf('.')
                if (dot < 0) return Column(Step.parse(s), null)
                val sub = s.substring(dot + 1)
                if (!SNAKE_CASE.matches(sub)) throw MatrixException("bad column \"$s\": STEP or STEP.sub_state")
                return Column(Step.parse(s.substring(0, dot)), sub)
            }
        }
    }

    /** The matrix's step names. [SAVED] is the app's [com.rawmechatronics.easyscanner.Step.DONE]. */
    enum class Step(val id: String, val app: com.rawmechatronics.easyscanner.Step) {
        BOARD("BOARD", com.rawmechatronics.easyscanner.Step.BOARD),
        FOCUS("FOCUS", com.rawmechatronics.easyscanner.Step.FOCUS),
        CALIBRATE("CALIBRATE", com.rawmechatronics.easyscanner.Step.CALIBRATE),
        LASER("LASER", com.rawmechatronics.easyscanner.Step.LASER),
        SCAN("SCAN", com.rawmechatronics.easyscanner.Step.SCAN),
        SAVED("SAVED", com.rawmechatronics.easyscanner.Step.DONE),
        ;

        companion object {
            fun parse(s: String) = entries.firstOrNull { it.id == s } ?: throw MatrixException("unknown step \"$s\"")
        }
    }

    /** What a cell expects of its component in its step. */
    sealed interface Expect {
        data object On : Expect
        data object Off : Expect
        data object Drawn : Expect
        data object Hidden : Expect
        data object Locked : Expect
        data object Allowed : Expect

        /** A component-specific value, such as `CONTINUOUS`. */
        data class Value(val value: String) : Expect

        companion object {
            fun parse(keyword: String): Expect = when (keyword) {
                "ON" -> On
                "OFF" -> Off
                "DRAWN" -> Drawn
                "HIDDEN" -> Hidden
                "LOCKED" -> Locked
                "ALLOWED" -> Allowed
                else -> Value(keyword)
            }
        }
    }

    data class Cell(val expect: Expect, val note: String?)

    /** Who implements a row, and so whose tests check it. */
    enum class Owner { CORE, APP }

    data class Row(val component: String, val owner: Owner, val cells: List<Cell>)

    /** The cell of [component] in [column], or null when the matrix has neither. */
    fun cell(component: String, column: Column): Cell? {
        val i = columns.indexOf(column).takeIf { it >= 0 } ?: return null
        return rows.firstOrNull { it.component == component }?.cells?.get(i)
    }

    /** The columns of [component] whose cell expects [expect]. */
    fun columnsWhere(component: String, expect: Expect): List<Column> {
        val row = rows.firstOrNull { it.component == component } ?: return emptyList()
        return columns.filterIndexed { i, _ -> row.cells[i].expect == expect }
    }

    class MatrixException(message: String) : IllegalArgumentException(message)

    companion object {
        private const val BEGIN = "<!-- matrix:begin -->"
        private const val END = "<!-- matrix:end -->"
        private const val NOTE_SEPARATOR = " — "
        private const val APP_MARK = "*(app)*"
        private val SNAKE_CASE = Regex("[a-z][a-z0-9_]*")
        private val RULE = Regex(":?-+:?")

        /** The specification, from the app module's directory (where Gradle runs the unit tests). */
        fun specification(): String = File("../../docs/workflow.md").readText()

        /** The matrix in [doc], the text of docs/workflow.md. */
        fun parse(doc: String): WorkflowMatrix {
            val start = doc.indexOf(BEGIN).takeIf { it >= 0 } ?: throw MatrixException("no `$BEGIN` marker")
            val body = doc.substring(start + BEGIN.length)
            val end = body.indexOf(END).takeIf { it >= 0 } ?: throw MatrixException("no `$END` marker after `$BEGIN`")
            val lines = body.substring(0, end).lines().map { it.trim() }.filter { it.isNotEmpty() }
            if (lines.size < 2) throw MatrixException("the matrix has no header row and rule")

            val header = fields(lines[0])
            val columns = header.drop(1).map(Column::parse)
            if (columns.isEmpty()) throw MatrixException("the matrix has no header row and rule")
            columns.groupBy { it }.filterValues { it.size > 1 }.keys.firstOrNull()?.let {
                throw MatrixException("column $it appears twice")
            }
            val rule = fields(lines[1])
            if (rule.size != header.size || !rule.all(RULE::matches)) throw MatrixException("the matrix has no header row and rule")

            val rows = mutableListOf<Row>()
            for (line in lines.drop(2)) {
                val f = fields(line)
                val (component, owner) = componentId(f[0])
                if (f.size != header.size) throw MatrixException("`$component` has ${f.size - 1} cells, the header ${columns.size} columns")
                if (rows.any { it.component == component }) throw MatrixException("component `$component` appears twice")
                val cells = f.drop(1).mapIndexed { i, text -> cell(text) ?: throw MatrixException("`$component` has no value in ${columns[i]}") }
                rows += Row(component, owner, cells)
            }
            if (rows.isEmpty()) throw MatrixException("the matrix has no component rows")
            return WorkflowMatrix(columns, rows)
        }

        private fun fields(line: String): List<String> {
            if (!line.startsWith('|') || !line.endsWith('|') || line.length < 2) throw MatrixException("not a table row: \"$line\"")
            return line.substring(1, line.length - 1).split('|').map { it.trim() }
        }

        private fun componentId(field: String): Pair<String, Owner> {
            val app = field.endsWith(APP_MARK)
            val quoted = if (app) field.removeSuffix(APP_MARK).trimEnd() else field
            val id = quoted.removeSurrounding("`")
            if (id == quoted || !SNAKE_CASE.matches(id)) throw MatrixException("bad component \"$field\": a snake_case id in backticks")
            return id to if (app) Owner.APP else Owner.CORE
        }

        private fun cell(text: String): Cell? {
            val at = text.indexOf(NOTE_SEPARATOR)
            val keyword = (if (at < 0) text else text.substring(0, at)).trim()
            if (keyword.isEmpty()) return null
            val note = if (at < 0) null else text.substring(at + NOTE_SEPARATOR.length).trim().ifEmpty { null }
            return Cell(Expect.parse(keyword), note)
        }
    }
}
