package com.rawmechatronics.easyscanner

import android.content.ContentResolver
import android.content.ContentUris
import android.content.ContentValues
import android.content.Context
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.provider.MediaStore
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.TimeZone
import java.util.concurrent.ConcurrentHashMap

/**
 * Copies scan sessions out of the app's own storage (which only the app and
 * adb can read) into `Download/EasyScanner/<session>/`, where a computer sees
 * them over USB and orbiter-recon can take the folder as it is. The original
 * stays; a marker file records the copy so a session is offered only once.
 */
object SessionExport {
    const val DOWNLOADS_DIR = "EasyScanner"
    internal const val MARKER = "exported.json"
    /** Files of a copy that broke off, one relative path a line: a retry skips them instead of doubling them. */
    internal const val PROGRESS = ".export_progress"
    const val SCAN_PLY = "scan.ply"

    /** [names]: the top-level files copied (scan.ply, session.json, ...). */
    class Copied(val relativeDir: String, val files: Int, val photos: Int, val names: Set<String>, val scanUri: Uri?)

    /**
     * Scans under [root] that were never copied out, oldest first. Only what
     * the library lists counts: a session that never got a cloud or a photo,
     * or a debug build's calibration record (`calib-*`), is no scan to save.
     */
    fun pending(root: File, except: File?): List<File> =
        (root.listFiles() ?: emptyArray())
            .filter { it.isDirectory && it != except && !File(it, MARKER).exists() && ScanLibrary.isScan(it) }
            .sortedBy { it.name }

    fun photoCount(dir: File) = File(dir, "photos").listFiles { f -> f.name.endsWith(".jpg") && !f.name.startsWith(".") }?.size ?: 0

    private fun contents(dir: File) = dir.walkTopDown()
        .filter { it.isFile && !it.name.startsWith(".") && !it.name.endsWith(".tmp") && it.name != MARKER }
        .toList()

    /** Sessions a copy is running for: the library must not delete them under it. */
    /** Copies running or waiting their turn, per session: the library must not delete them under it. */
    private val copying = ConcurrentHashMap<File, Int>()
    private val copyLock = Any()

    fun isCopying(dir: File): Boolean = copying.containsKey(dir)

    /**
     * Copy [dir] into Download. Copies run one at a time: two of the same
     * session (its Finish and the start-up offer) would replace each other's
     * entries half-written. A session counts as being copied from the call
     * on, also while it waits for another copy to end.
     */
    fun copyToDownloads(ctx: Context, dir: File): Copied {
        copying.merge(dir, 1) { a, b -> a + b }
        try {
            return synchronized(copyLock) { copyLocked(ctx, dir) }
        } finally {
            copying.computeIfPresent(dir) { _, n -> (n - 1).takeIf { it > 0 } }
        }
    }

    /**
     * Copy every file of [dir]; throws on the first file that fails. The
     * files before it stay copied and are skipped when the copy is retried.
     */
    private fun copyLocked(ctx: Context, dir: File): Copied {
        val files = contents(dir)
        if (files.isEmpty()) throw IOException("nothing was captured")
        val base = "${Environment.DIRECTORY_DOWNLOADS}/$DOWNLOADS_DIR/${dir.name}"
        val progress = File(dir, PROGRESS)
        val done = if (progress.exists()) progress.readLines().toHashSet() else HashSet()
        var scanUri: Uri? = null
        for (f in files) {
            val rel = f.relativeTo(dir).path.replace(File.separatorChar, '/')
            val sub = rel.substringBeforeLast('/', "")
            val target = if (sub.isEmpty()) "$base/" else "$base/$sub/"
            if (rel in done) {
                // copied by an attempt that broke off later: share that copy
                if (rel == SCAN_PLY) scanUri = findOwn(ctx, target, f.name)
                continue
            }
            val uri = copyOne(ctx, f, target)
            if (rel == SCAN_PLY) scanUri = uri
            progress.appendText("$rel\n")
        }
        val utc = SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss'Z'", Locale.US).apply { timeZone = TimeZone.getTimeZone("UTC") }.format(Date())
        File(dir, MARKER).writeText(JSONObject().put("downloads", base).put("files", files.size).put("utc", utc).toString(1))
        progress.delete()
        val names = files.filter { it.parentFile == dir }.map { it.name }.toSet()
        return Copied(base, files.size, photoCount(dir), names, scanUri)
    }

    /**
     * One file into the Downloads collection (our own entries need no storage
     * permission). An entry of ours under the same name, left by a copy the
     * process was killed in (pending, or finished but not yet recorded), is
     * replaced: MediaStore would otherwise rename the new one "scan (1).ply".
     */
    private fun copyOne(ctx: Context, f: File, relativePath: String): Uri {
        val resolver = ctx.contentResolver
        findOwn(ctx, relativePath, f.name)?.let { runCatching { resolver.delete(it, null, null) } }
        val values = ContentValues().apply {
            put(MediaStore.Downloads.DISPLAY_NAME, f.name)
            put(MediaStore.Downloads.MIME_TYPE, mime(f.name))
            put(MediaStore.Downloads.RELATIVE_PATH, relativePath)
            put(MediaStore.Downloads.IS_PENDING, 1)
        }
        val uri = resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
            ?: throw IOException("Downloads refused ${f.name}")
        try {
            (resolver.openOutputStream(uri) ?: throw IOException("cannot write ${f.name}")).use { out ->
                f.inputStream().use { it.copyTo(out) }
            }
            resolver.update(uri, ContentValues().apply { put(MediaStore.Downloads.IS_PENDING, 0) }, null, null)
        } catch (e: Exception) {
            // no half-written entry may stay behind (MediaStore also throws unchecked exceptions)
            runCatching { resolver.delete(uri, null, null) }
            throw if (e is IOException) e else IOException("${f.name}: ${e.message}", e)
        }
        return uri
    }

    /** Our own Downloads entry named [name] in [relativePath], pending ones included. */
    private fun findOwn(ctx: Context, relativePath: String, name: String): Uri? {
        val collection = MediaStore.Downloads.EXTERNAL_CONTENT_URI
        val selection = "${MediaStore.MediaColumns.RELATIVE_PATH}=? AND ${MediaStore.MediaColumns.DISPLAY_NAME}=?"
        val args = arrayOf(relativePath, name)
        val projection = arrayOf(MediaStore.MediaColumns._ID)
        // a failed lookup only risks a renamed copy: never a reason to fail the copy
        return runCatching {
            val cursor = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                val query = Bundle().apply {
                    putString(ContentResolver.QUERY_ARG_SQL_SELECTION, selection)
                    putStringArray(ContentResolver.QUERY_ARG_SQL_SELECTION_ARGS, args)
                    putInt(MediaStore.QUERY_ARG_MATCH_PENDING, MediaStore.MATCH_INCLUDE)
                }
                ctx.contentResolver.query(collection, projection, query, null)
            } else {
                @Suppress("DEPRECATION")
                ctx.contentResolver.query(MediaStore.setIncludePending(collection), projection, selection, args, null)
            }
            cursor?.use { c -> if (c.moveToFirst()) ContentUris.withAppendedId(collection, c.getLong(0)) else null }
        }.getOrNull()
    }

    /** A generic type for anything without a registered one keeps MediaStore from renaming the file. */
    private fun mime(name: String) = when (name.substringAfterLast('.').lowercase(Locale.US)) {
        "jpg", "jpeg" -> "image/jpeg"
        "json" -> "application/json"
        else -> "application/octet-stream"
    }
}
