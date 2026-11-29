package com.rawmechatronics.easyscanner

import com.rawmechatronics.easyscanner.WorkflowMatrix.Column
import com.rawmechatronics.easyscanner.WorkflowMatrix.Expect
import com.rawmechatronics.easyscanner.WorkflowMatrix.MatrixException
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertThrows
import org.junit.Assert.assertTrue
import org.junit.Test

/** The matrix reader the app's workflow tests rely on; the same cases as the core's reader. */
class WorkflowMatrixTest {
    private val doc = """
        # Spec

        <!-- matrix:begin -->
        | Component | BOARD | CALIBRATE.collecting | CALIBRATE.solving | SCAN |
        |---|---|:-:|---|---|
        | `laser_detector` | OFF | OFF — a stripe would go into K | OFF | ON |
        | `analysis_size` | ALLOWED | LOCKED | LOCKED — the views' pixels | ALLOWED |
        | `af_mode` *(app)* | CONTINUOUS | LOCKED | LOCKED | AUTO ≤ 4 ms — until Leon decides |
        <!-- matrix:end -->
    """.trimIndent()

    private fun table(t: String) = "<!-- matrix:begin -->\n$t\n<!-- matrix:end -->"

    @Test
    fun readsColumnsRowsAndCells() {
        val m = WorkflowMatrix.parse(doc)
        assertEquals(4, m.columns.size)
        assertEquals(Column(WorkflowMatrix.Step.CALIBRATE, "collecting"), m.columns[1])
        assertEquals(listOf("laser_detector", "analysis_size", "af_mode"), m.rows.map { it.component })
        val c = m.cell("laser_detector", Column.parse("CALIBRATE.collecting"))!!
        assertEquals(Expect.Off, c.expect)
        assertEquals("a stripe would go into K", c.note)
        assertEquals(Expect.Value("CONTINUOUS"), m.cell("af_mode", Column.parse("BOARD"))!!.expect)
        assertEquals(Expect.Value("AUTO ≤ 4 ms"), m.cell("af_mode", Column.parse("SCAN"))!!.expect)
        assertEquals(listOf(WorkflowMatrix.Owner.CORE, WorkflowMatrix.Owner.CORE, WorkflowMatrix.Owner.APP), m.rows.map { it.owner })
        assertEquals(listOf("CALIBRATE.collecting", "CALIBRATE.solving"), m.columnsWhere("analysis_size", Expect.Locked).map { it.toString() })
        assertNull(m.cell("laser_detector", Column.parse("FOCUS")))
        assertEquals(Step.DONE, WorkflowMatrix.Step.SAVED.app)
    }

    @Test
    fun everyMalformedPartIsNamed() {
        fun fails(text: String, message: String) {
            val e = assertThrows(MatrixException::class.java) { WorkflowMatrix.parse(text) }
            assertTrue("'${e.message}' should contain '$message'", e.message!!.contains(message))
        }
        fails("# Spec", "no `<!-- matrix:begin -->` marker")
        fails("<!-- matrix:begin -->", "no `<!-- matrix:end -->` marker")
        fails(table("| C | BORD |\n|---|---|\n| `a` | ON |"), "unknown step \"BORD\"")
        fails(table("| C | SCAN.Running |\n|---|---|\n| `a` | ON |"), "bad column")
        fails(table("| C | SCAN | SCAN |\n|---|---|---|\n| `a` | ON | ON |"), "column SCAN appears twice")
        fails(table("| C | SCAN |\n|---|---|\n| laser | ON |"), "bad component")
        fails(table("| C | SCAN |\n|---|---|\n| `a` (app) | ON |"), "bad component")
        fails(table("| C | SCAN |\n|---|---|\n| `a` | ON |\n| `a` | OFF |"), "component `a` appears twice")
        fails(table("| C | SCAN | BOARD |\n|---|---|---|\n| `a` | ON |"), "`a` has 1 cells, the header 2 columns")
        fails(table("| C | SCAN |\n|---|---|\n| `a` |  |"), "`a` has no value in SCAN")
        fails(table("| C | SCAN |\n| `a` | ON |"), "no header row and rule")
        fails(table("| C | SCAN |\n|---|---|"), "no component rows")
        fails(table("| C | SCAN |\n|---|---|\n`a` ON"), "not a table row")
    }

    @Test
    fun theSpecificationHasAReadableMatrix() {
        val m = WorkflowMatrix.parse(WorkflowMatrix.specification())
        assertTrue(m.rows.any { it.owner == WorkflowMatrix.Owner.APP })
    }
}
