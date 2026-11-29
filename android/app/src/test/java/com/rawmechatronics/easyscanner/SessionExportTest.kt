package com.rawmechatronics.easyscanner

import org.junit.Assert.assertEquals
import org.junit.Rule
import org.junit.Test
import org.junit.rules.TemporaryFolder
import java.io.File

class SessionExportTest {
    @get:Rule val tmp = TemporaryFolder()

    private fun session(name: String, vararg files: Pair<String, String>) = File(tmp.root, name).apply {
        mkdirs()
        for ((rel, text) in files) File(this, rel).apply { parentFile!!.mkdirs() }.writeText(text)
    }

    @Test
    fun onlyScansAreOfferedOldestFirst() {
        val cloud = session("20261129-080000", SessionExport.SCAN_PLY to "ply", "session.json" to "{}")
        val photos = session("20261129-090000", "photos/0001.jpg" to "jpg")
        session("20261129-100000", "session.json" to "{}", "recording.jsonl" to "{}\n")
        session("20261129-110000", "photos/.pending_1.jpg" to "jpg")
        session("calib-20261129-075823", "calibration.jsonl" to "{}\n", "frames/1.png" to "png")
        assertEquals(listOf(cloud, photos), SessionExport.pending(tmp.root, null))
    }

    @Test
    fun theOpenAndTheCopiedSessionsAreNotOffered() {
        val open = session("20261129-080000", SessionExport.SCAN_PLY to "ply")
        session("20261129-090000", SessionExport.SCAN_PLY to "ply", SessionExport.MARKER to "{}")
        assertEquals(emptyList<File>(), SessionExport.pending(tmp.root, open))
    }
}
