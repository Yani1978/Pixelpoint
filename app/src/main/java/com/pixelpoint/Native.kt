package com.pixelpoint

object Native {
    init { System.loadLibrary("pixelpoint") }

    @JvmStatic external fun loadRom(data: ByteArray): String
    @JvmStatic external fun runFrame(out: IntArray)
    @JvmStatic external fun setKeys(mask: Int)
    @JvmStatic external fun status(): String
}
