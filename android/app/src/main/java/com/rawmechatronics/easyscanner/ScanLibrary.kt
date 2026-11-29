package com.rawmechatronics.easyscanner

import java.io.File

/**
 * What the app has captured, for the on-phone viewer: the scan sessions
 * (`files/sessions/<id>/`: photos, scan.ply / laser.ply) and the loose
 * expert-mode exports (the PLY files in `files/scans/`), newest first.
 */
object ScanLibrary {
    class Item(val name: String, val modified: Long, val dir: File?, val cloud: File?, val points: Int?, val photos: List<File>) {
        /**
         * The session reached Download/EasyScanner (a loose export is shared
         * from there already). Read once when listed, off the main thread.
         */
        val inDownloads: Boolean = dir == null || File(dir, SessionExport.MARKER).exists()
    }

    /** The session the scanner screen has open: it is still being written and must not be deleted. */
    @Volatile var inUse: File? = null

    /**
     * Remove a scan from the app's own storage. Its copy in Download stays.
     * Refused (false) for the open session and for one being copied to Download.
     */
    fun delete(item: Item): Boolean {
        val target = item.dir ?: item.cloud ?: return false
        if (target == inUse || SessionExport.isCopying(target)) return false
        return target.deleteRecursively()
    }

    fun list(files: File): List<Item> {
        val sessions = (File(files, "sessions").listFiles() ?: emptyArray()).filter { it.isDirectory }.mapNotNull { d ->
            if (!isScan(d)) null
            else cloudOf(d).let { cloud -> Item(d.name, newest(d), d, cloud, cloud?.let(PlyCloud::vertexCount), photos(d)) }
        }
        val scans = (File(files, "scans").listFiles { f -> f.isFile && f.name.endsWith(".ply") } ?: emptyArray()).map {
            Item(it.name.removeSuffix(".ply"), it.lastModified(), null, it, PlyCloud.vertexCount(it), emptyList())
        }
        return (sessions + scans).sortedByDescending { it.modified }
    }

    /** Whether the session [dir] holds a scan: a cloud or at least one photo. */
    fun isScan(dir: File): Boolean = cloudOf(dir) != null || photos(dir).isNotEmpty()

    /**
     * The Z-up scan.ply when the session has one, else orbiter-recon's
     * laser.ply (board-centred, also Z up). A running scan's checkpoints
     * rewrite only laser.ply: after a crash it holds sweeps scan.ply lacks.
     */
    fun cloudOf(dir: File): File? {
        val (scan, laser) = listOf(SessionExport.SCAN_PLY, "laser.ply").map { File(dir, it).takeIf { f -> f.isFile && f.length() > 0 } }
        return if (scan != null && laser != null && laser.lastModified() > scan.lastModified()) laser else scan ?: laser
    }

    fun photos(dir: File): List<File> =
        (File(dir, "photos").listFiles { f -> f.name.endsWith(".jpg") && !f.name.startsWith(".") } ?: emptyArray())
            .sortedBy { it.name }

    /**
     * When the session was last scanned into: its newest file, leaving out
     * the copy-to-Download bookkeeping, which a later copy rewrites.
     */
    private fun newest(dir: File): Long = dir.walkTopDown()
        .filter { it.isFile && it.name != SessionExport.MARKER && it.name != SessionExport.PROGRESS }
        .maxOfOrNull { it.lastModified() } ?: dir.lastModified()
}
