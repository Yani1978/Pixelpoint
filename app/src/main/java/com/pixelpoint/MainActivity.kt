package com.pixelpoint

import android.app.Activity
import android.content.Intent
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.drawable.BitmapDrawable
import android.os.Bundle
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import java.util.concurrent.atomic.AtomicInteger

class MainActivity : Activity() {
    private companion object {
        const val W = 240
        const val H = 160
        const val REQ_ROM = 1
        const val MAX_ROM = 32 * 1024 * 1024
        // KEYINPUT bit positions
        const val A = 1; const val B = 2; const val SELECT = 4; const val START = 8
        const val RIGHT = 16; const val LEFT = 32; const val UP = 64; const val DOWN = 128
        const val R = 256; const val L = 512
    }

    private val bitmap = Bitmap.createBitmap(W, H, Bitmap.Config.ARGB_8888)
    private val pixels = IntArray(W * H)
    private val keys = AtomicInteger(0)
    private val lock = Any()
    @Volatile private var running = false
    private var thread: Thread? = null
    private lateinit var info: TextView
    private lateinit var status: TextView

    private fun dp(v: Int) = (v * resources.displayMetrics.density).toInt()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setBackgroundColor(Color.rgb(24, 24, 28))
            setPadding(dp(8), dp(24), dp(8), dp(8))
        }

        val screen = ImageView(this).apply {
            val d = BitmapDrawable(resources, bitmap)
            d.setFilterBitmap(false)  // crisp pixels
            setImageDrawable(d)
            adjustViewBounds = true
            scaleType = ImageView.ScaleType.FIT_CENTER
            setBackgroundColor(Color.BLACK)
        }
        root.addView(screen, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT))

        info = text("Tap Open ROM and pick a .gba file you own.\nGraphics (PPU) are not implemented yet, so the screen stays black.")
        status = text("")
        root.addView(info)
        root.addView(status)

        val open = Button(this).apply {
            text = "Open ROM"
            setOnClickListener {
                startActivityForResult(Intent(Intent.ACTION_OPEN_DOCUMENT).apply {
                    addCategory(Intent.CATEGORY_OPENABLE)
                    type = "*/*"
                }, REQ_ROM)
            }
        }
        root.addView(open)

        // L / R shoulder buttons
        root.addView(row(pad("L", L), pad("R", R)))
        // D-pad on the left, A/B on the right
        val dpad = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            addView(row(spacer(), pad("▲", UP), spacer()))
            addView(row(pad("◀", LEFT), spacer(), pad("▶", RIGHT)))
            addView(row(spacer(), pad("▼", DOWN), spacer()))
        }
        val ab = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER
            addView(row(pad("B", B), pad("A", A)))
        }
        val mid = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            addView(dpad, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            addView(ab, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 1f))
        }
        root.addView(mid)
        root.addView(row(pad("Select", SELECT), pad("Start", START)))
        setContentView(root)
    }

    private fun text(s: String) = TextView(this).apply {
        text = s
        setTextColor(Color.LTGRAY)
        textSize = 12f
        setPadding(0, dp(6), 0, dp(2))
    }

    private fun spacer() = View(this).apply {
        layoutParams = LinearLayout.LayoutParams(0, dp(52), 1f)
    }

    private fun row(vararg views: View) = LinearLayout(this).apply {
        orientation = LinearLayout.HORIZONTAL
        for (v in views) {
            if (v.layoutParams == null) v.layoutParams = LinearLayout.LayoutParams(0, dp(52), 1f)
            addView(v)
        }
    }

    private fun pad(label: String, bit: Int) = Button(this).apply {
        text = label
        layoutParams = LinearLayout.LayoutParams(0, dp(52), 1f)
        setOnTouchListener { _, e ->
            when (e.actionMasked) {
                MotionEvent.ACTION_DOWN -> keys.updateAndGet { it or bit }
                MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> keys.updateAndGet { it and bit.inv() }
            }
            true
        }
    }

    @Deprecated("Deprecated in Java")
    override fun onActivityResult(requestCode: Int, resultCode: Int, data: Intent?) {
        super.onActivityResult(requestCode, resultCode, data)
        val uri = data?.data ?: return
        if (requestCode != REQ_ROM || resultCode != RESULT_OK) return
        Thread {
            try {
                val bytes = contentResolver.openInputStream(uri)!!.use { it.readBytes() }
                if (bytes.size > MAX_ROM) throw IllegalStateException("File is bigger than 32 MB")
                stopLoop()
                val result = synchronized(lock) { Native.loadRom(bytes) }
                runOnUiThread { info.text = result }
                if (!result.startsWith("ERROR")) startLoop()
            } catch (e: Exception) {
                runOnUiThread { info.text = "ERROR: ${e.message}" }
            }
        }.start()
    }

    private fun startLoop() {
        running = true
        thread = Thread {
            var frame = 0
            while (running) {
                val t0 = System.nanoTime()
                synchronized(lock) {
                    Native.setKeys(keys.get())
                    Native.runFrame(pixels)
                }
                bitmap.setPixels(pixels, 0, W, 0, 0, W, H)
                if (frame++ % 20 == 0) {
                    val s = synchronized(lock) { Native.status() }
                    runOnUiThread { status.text = s }
                }
                runOnUiThread { window.decorView.invalidate() }
                val spent = (System.nanoTime() - t0) / 1_000_000
                if (spent < 16) try { Thread.sleep(16 - spent) } catch (_: InterruptedException) { return@Thread }
            }
        }.also { it.start() }
    }

    private fun stopLoop() {
        running = false
        thread?.join(500)
        thread = null
    }

    override fun onPause() { super.onPause(); stopLoop() }
    override fun onResume() {
        super.onResume()
        if (info.text.isNotEmpty() && !info.text.startsWith("ERROR") && !info.text.startsWith("Tap")) startLoop()
    }
}
