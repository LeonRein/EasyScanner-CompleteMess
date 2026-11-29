package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class TapeExportTest {
    @get:Rule val tmp = TemporaryFolder()

    private fun tape(root: File, name: String) = File(root, name).apply { mkdirs(); File(this, "tape.jsonl").writeText("{}\n") }

    @Test
    fun finishedTapesAreListedOldestFirstWithoutTheRunningOne() {
        val root = tmp.root
        val a = tape(root, "tape-20261129-090000")
        val b = tape(root, "tape-20261129-100000")
        val running = tape(root, "tape-20261129-110000")
        File(root, "not-a-tape").mkdirs()
        assertEquals(listOf(a, b), TapeExport.finished(root, running))
    }

    @Test
    fun pruningKeepsTheNewestUnsavedTapes() {
        val root = tmp.root
        val all = (0 until TapeExport.KEEP_UNSAVED + 3).map { tape(root, "tape-20261129-0${it}0000") }
        TapeExport.prune(root, null)
        assertEquals(all.takeLast(TapeExport.KEEP_UNSAVED), TapeExport.finished(root, null))
    }
}
