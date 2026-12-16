package com.ktrqd.nav

import android.content.Context
import android.net.Uri
import java.io.File

object OfflineMapInstaller {
    private const val ASSET_DIR = "offline_map"

    fun ensureInstalled(context: Context): String {
        val targetDir = File(context.filesDir, ASSET_DIR)
        val versionFile = File(targetDir, "bundle_version.txt")
        val styleLocal = File(targetDir, "style_local.json")
        val mbTilesFile = File(targetDir, "lang_dai_hoc.mbtiles")

        val assetVersion = context.assets.open("$ASSET_DIR/bundle_version.txt")
            .bufferedReader().use { it.readText().trim() }

        val installedVersion = if (versionFile.exists()) {
            versionFile.readText().trim()
        } else {
            ""
        }

        if (installedVersion != assetVersion || !styleLocal.exists() || !mbTilesFile.exists()) {
            if (targetDir.exists()) {
                targetDir.deleteRecursively()
            }
            targetDir.mkdirs()
            copyAssetDir(context, ASSET_DIR, targetDir)

            val template = File(targetDir, "style_template.json").readText(Charsets.UTF_8)
            val resolved = template.replace("__OFFLINE_DIR__", targetDir.absolutePath)
            styleLocal.writeText(resolved, Charsets.UTF_8)
            versionFile.writeText(assetVersion, Charsets.UTF_8)
        }

        return Uri.fromFile(styleLocal).toString()
    }

    private fun copyAssetDir(context: Context, assetPath: String, destDir: File) {
        val children = context.assets.list(assetPath) ?: return
        if (children.isEmpty()) {
            context.assets.open(assetPath).use { input ->
                destDir.parentFile?.mkdirs()
                destDir.outputStream().use { output ->
                    input.copyTo(output)
                }
            }
            return
        }
        destDir.mkdirs()
        for (child in children) {
            copyAssetDir(context, "$assetPath/$child", File(destDir, child))
        }
    }
}
