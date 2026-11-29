package com.rawmechatronics.easyscanner

import android.content.ContentValues
import android.content.Context
import android.os.Environment
import android.provider.MediaStore
import java.io.File
import java.io.IOException
import java.util.zip.CRC32
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream

/**
 * Field tapes out of the app's storage: each finished tape as one zip in
 * `Download/EasyScanner/tapes/`, ready to upload. A tape is deleted from the
 * app once its zip is written; unsaved ones are kept up to [KEEP_UNSAVED].
 */
internal object TapeExport {
    const val DOWNLOADS_DIR = "EasyScanner/tapes"
    /** Finished tapes kept in the app when they are never saved: the newest ones. */
    const val KEEP_UNSAVED = 5

    /** The tapes under [root] other than [running], oldest first. */
    fun finished(root: File, running: File?): List<File> =
        (root.listFiles() ?: emptyArray())
            .filter { it.isDirectory && it.name.startsWith("tape-") && it.absoluteFile != running?.absoluteFile }
            .sortedBy { it.name }

    /** Delete all but the newest [KEEP_UNSAVED] finished tapes. */
    fun prune(root: File, running: File?) {
        finished(root, running).dropLast(KEEP_UNSAVED).forEach { it.deleteRecursively() }
    }

    /**
     * Zip [tape] into Downloads and delete it here; returns the zip's
     * path for the user. Pixel files are stored as they are (already
     * compressed), the records deflated.
     */
    fun save(ctx: Context, tape: File): String {
        val name = "${tape.name}.zip"
        val relative = "${Environment.DIRECTORY_DOWNLOADS}/$DOWNLOADS_DIR/"
        val values = ContentValues().apply {
            put(MediaStore.Downloads.DISPLAY_NAME, name)
            put(MediaStore.Downloads.MIME_TYPE, "application/zip")
            put(MediaStore.Downloads.RELATIVE_PATH, relative)
            put(MediaStore.Downloads.IS_PENDING, 1)
        }
        val resolver = ctx.contentResolver
        val uri = resolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, values)
            ?: throw IOException("Downloads refused $name")
        try {
            (resolver.openOutputStream(uri) ?: throw IOException("cannot write $name")).use { out ->
                ZipOutputStream(out.buffered()).use { zip -> zipDir(zip, tape) }
            }
            resolver.update(uri, ContentValues().apply { put(MediaStore.Downloads.IS_PENDING, 0) }, null, null)
        } catch (e: Exception) {
            // no half-written zip may stay behind
            runCatching { resolver.delete(uri, null, null) }
            throw if (e is IOException) e else IOException("$name: ${e.message}", e)
        }
        tape.deleteRecursively()
        return "Download/$DOWNLOADS_DIR/$name"
    }

    private fun zipDir(zip: ZipOutputStream, dir: File) {
        dir.walkTopDown().filter { it.isFile }.sortedBy { it.path }.forEach { f ->
            val entry = ZipEntry("${dir.name}/${f.relativeTo(dir).path.replace(File.separatorChar, '/')}")
            if (f.extension == "png") {
                // STORED needs its size and checksum before the data
                val bytes = f.readBytes()
                entry.method = ZipEntry.STORED
                entry.size = bytes.size.toLong()
                entry.compressedSize = bytes.size.toLong()
                entry.crc = CRC32().apply { update(bytes) }.value
                zip.putNextEntry(entry)
                zip.write(bytes)
            } else {
                zip.putNextEntry(entry)
                f.inputStream().use { it.copyTo(zip) }
            }
            zip.closeEntry()
        }
    }
}
