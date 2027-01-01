package nl.slot17.app

import android.annotation.SuppressLint
import android.content.Context
import android.content.Intent
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.PixelFormat
import android.graphics.RectF
import android.graphics.Typeface
import android.net.Uri
import android.os.SystemClock
import android.provider.Settings
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.view.ViewConfiguration
import android.view.WindowManager
import kotlin.math.abs
import kotlin.math.roundToInt
import nl.slot17.core.AlertSettings
import nl.slot17.core.Level
import nl.slot17.core.MeterColour
import nl.slot17.core.MeterRow
import nl.slot17.core.Meters

/**
 * Slim floating 10-segment vertical LED bar drawn on the left or right edge of the phone screen
 * (e.g. on top of Waze) via [WindowManager.LayoutParams.TYPE_APPLICATION_OVERLAY].
 *
 * Uses a pure hardware-accelerated [View] with pre-allocated [Paint]/[RectF] instances:
 * - Zero Compose-in-Service lifecycle issues, < 50 KB RAM, and zero redraws while state is unchanged.
 * - Non-focusable (`FLAG_NOT_FOCUSABLE | FLAG_NOT_TOUCH_MODAL`) so Waze keeps all touch & keyboard focus.
 * - Vertical drag repositions along the screen edge; dragging across screen center snaps Left <-> Right;
 *   double-tap opens [MainActivity].
 */
class EdgeOverlay(
    private val context: Context,
    private val store: Store,
    private val onSideDragged: (Boolean) -> Unit,
) {
    data class RenderState(
        val dotColor: Int,
        val litSegments: Int,
        val segmentColor: Int,
        val borderColor: Int,
        val borderWidthDp: Float,
        val barAlpha: Float,
        val compact: Boolean,
        val rightSide: Boolean,
        val footerText: String,
        val footerColor: Int,
    )

    private val wm: WindowManager? = runCatching {
        context.getSystemService(Context.WINDOW_SERVICE) as? WindowManager
    }.getOrNull()

    private var view: EdgeBarView? = null
    private var params: WindowManager.LayoutParams? = null
    private var attached = false
    private var lastState: RenderState? = null
    private var yFraction: Float = store.prefs.getFloat(PREF_Y_FRACTION, 0.36f).coerceIn(0.06f, 0.86f)

    val allowed: Boolean
        get() = runCatching { Settings.canDrawOverlays(context) }.getOrDefault(false)

    fun askPermission(fromContext: Context = context) {
        runCatching {
            val intent = Intent(
                Settings.ACTION_MANAGE_OVERLAY_PERMISSION,
                Uri.parse("package:${context.packageName}"),
            ).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK)
            fromContext.startActivity(intent)
        }
    }

    fun update(
        wanted: Boolean,
        carLive: Boolean,
        headlineLevel: Level,
        receiverQuiet: Boolean,
        muted: Boolean,
        topRow: MeterRow?,
        settings: AlertSettings,
        style: DisplayStyle,
    ) {
        val shouldShow = wanted && allowed && (!settings.edgeOnlyWhenLive || carLive)
        if (!shouldShow) {
            hide()
            return
        }

        val activeRow = if (carLive) topRow else null
        val lit = Meters.level(activeRow?.strength, settings.urgentLevel)
        val kind = Meters.colour(activeRow?.strength, settings)
        // An idle radio is violet, as on the live screen: it is on, not talking.
        val standby = activeRow?.standby == true
        val strong = activeRow != null && !standby && Meters.isStrong(activeRow.strength, settings)
        val air = activeRow?.air == true

        val segColor = if (standby) COLOR_VIOLET else when (kind) {
            MeterColour.WEAK -> parseColorOr(style.weak, COLOR_WEAK)
            MeterColour.YELLOW -> parseColorOr(style.silent, COLOR_YELLOW)
            MeterColour.RED -> parseColorOr(style.chime, COLOR_RED)
            MeterColour.GREY -> COLOR_GREY
        }

        val dotColor = when {
            !carLive -> COLOR_DIM
            receiverQuiet || headlineLevel == Level.WARN -> COLOR_YELLOW
            headlineLevel == Level.BAD -> COLOR_RED
            muted -> COLOR_YELLOW
            else -> COLOR_GREEN
        }

        val borderColor = when {
            strong -> parseColorOr(style.strongOutline, Color.WHITE)
            air -> COLOR_AIR_BLUE
            lit > 0 -> adjustAlpha(segColor, 0.65f)
            else -> COLOR_LINE
        }
        val borderWidthDp = when {
            strong -> 2.4f
            air -> 1.8f
            else -> 1.0f
        }

        val barAlpha = if (activeRow != null) {
            Meters.opacity(activeRow.age).toFloat().coerceIn(0.55f, 1.0f)
        } else if (carLive) {
            0.58f
        } else {
            0.45f
        }

        val footerText = when {
            settings.edgeCompact -> ""
            muted && activeRow == null -> "M"
            activeRow?.strength != null -> activeRow.strength!!.roundToInt().coerceIn(0, 99).toString()
            activeRow != null -> "L"
            else -> ""
        }
        val footerColor = if (muted && activeRow == null) COLOR_YELLOW else COLOR_TEXT

        val next = RenderState(
            dotColor = dotColor,
            litSegments = lit,
            segmentColor = segColor,
            borderColor = borderColor,
            borderWidthDp = borderWidthDp,
            barAlpha = barAlpha,
            compact = settings.edgeCompact,
            rightSide = settings.edgeRightSide,
            footerText = footerText,
            footerColor = footerColor,
        )

        ensureAttached(next)
        val v = view ?: return
        val lp = params ?: return

        val prev = lastState
        if (prev != next) {
            val layoutChanged = prev == null || prev.compact != next.compact || prev.rightSide != next.rightSide
            lastState = next
            v.applyState(next)
            if (layoutChanged) {
                applyGeometry(lp, next.compact, next.rightSide)
                runCatching { wm?.updateViewLayout(v, lp) }
            }
        }
    }

    fun hide() {
        val v = view
        if (attached && v != null) {
            runCatching { wm?.removeView(v) }
        }
        attached = false
        lastState = null
    }

    private fun ensureAttached(initial: RenderState) {
        if (attached && view != null && params != null) return
        val manager = wm ?: return
        val v = view ?: EdgeBarView(
            context = context,
            onDragMove = ::handleDragMove,
            onDragEnd = ::handleDragEnd,
            onDoubleTap = ::openMainApp,
        ).also { view = it }

        v.applyState(initial)
        val lp = WindowManager.LayoutParams(
            dpPx(if (initial.compact) WIDTH_COMPACT_DP else WIDTH_NORMAL_DP),
            dpPx(if (initial.compact) HEIGHT_COMPACT_DP else HEIGHT_NORMAL_DP),
            WindowManager.LayoutParams.TYPE_APPLICATION_OVERLAY,
            WindowManager.LayoutParams.FLAG_NOT_FOCUSABLE or
                WindowManager.LayoutParams.FLAG_NOT_TOUCH_MODAL or
                WindowManager.LayoutParams.FLAG_LAYOUT_IN_SCREEN,
            PixelFormat.TRANSLUCENT,
        )
        applyGeometry(lp, initial.compact, initial.rightSide)
        runCatching {
            manager.addView(v, lp)
            params = lp
            attached = true
            lastState = initial
        }
    }

    private fun applyGeometry(lp: WindowManager.LayoutParams, compact: Boolean, rightSide: Boolean) {
        val screenH = screenHeightPx()
        val barW = dpPx(if (compact) WIDTH_COMPACT_DP else WIDTH_NORMAL_DP)
        val barH = dpPx(if (compact) HEIGHT_COMPACT_DP else HEIGHT_NORMAL_DP)
        lp.width = barW
        lp.height = barH
        lp.gravity = Gravity.TOP or if (rightSide) Gravity.END else Gravity.START
        lp.x = dpPx(if (compact) 2f else 4f)
        lp.y = ((screenH - barH) * yFraction).roundToInt().coerceIn(dpPx(24f), (screenH - barH - dpPx(24f)).coerceAtLeast(dpPx(24f)))
    }

    private fun handleDragMove(rawX: Float, rawY: Float, grabOffsetY: Float) {
        val v = view ?: return
        val lp = params ?: return
        val st = lastState ?: return
        val screenW = screenWidthPx()
        val screenH = screenHeightPx()
        val barH = lp.height.coerceAtLeast(1)

        val newY = (rawY - grabOffsetY).roundToInt()
            .coerceIn(dpPx(24f), (screenH - barH - dpPx(24f)).coerceAtLeast(dpPx(24f)))
        yFraction = (newY.toFloat() / (screenH - barH).coerceAtLeast(1)).coerceIn(0.04f, 0.92f)

        val draggedRight = rawX >= screenW * 0.5f
        lp.gravity = Gravity.TOP or if (draggedRight) Gravity.END else Gravity.START
        lp.x = dpPx(if (st.compact) 2f else 4f)
        lp.y = newY
        runCatching { wm?.updateViewLayout(v, lp) }
    }

    private fun handleDragEnd(rawX: Float) {
        store.prefs.edit().putFloat(PREF_Y_FRACTION, yFraction).apply()
        val draggedRight = rawX >= screenWidthPx() * 0.5f
        val st = lastState
        if (st != null && draggedRight != st.rightSide) {
            onSideDragged(draggedRight)
        }
    }

    private fun openMainApp() {
        runCatching {
            val intent = Intent(context, MainActivity::class.java)
                .addFlags(Intent.FLAG_ACTIVITY_NEW_TASK or Intent.FLAG_ACTIVITY_SINGLE_TOP)
            context.startActivity(intent)
        }
    }

    private fun dpPx(dp: Float): Int = (dp * context.resources.displayMetrics.density).roundToInt()
    private fun screenWidthPx(): Int = context.resources.displayMetrics.widthPixels.coerceAtLeast(320)
    private fun screenHeightPx(): Int = context.resources.displayMetrics.heightPixels.coerceAtLeast(480)

    companion object {
        private const val PREF_Y_FRACTION = "edgeOverlayYFraction"
        private const val WIDTH_NORMAL_DP = 22f
        private const val HEIGHT_NORMAL_DP = 196f
        private const val WIDTH_COMPACT_DP = 12f
        private const val HEIGHT_COMPACT_DP = 160f

        private const val COLOR_BG = 0xE60B0E13.toInt()
        private const val COLOR_LINE = 0xFF232B38.toInt()
        private const val COLOR_SEG_OFF = 0xFF1B222D.toInt()
        private const val COLOR_TEXT = 0xFFE8EDF4.toInt()
        private const val COLOR_DIM = 0xFF6E7B8B.toInt()
        private const val COLOR_GREEN = 0xFF2FD26B.toInt()
        private const val COLOR_YELLOW = 0xFFF5C542.toInt()
        private const val COLOR_RED = 0xFFFF4D4F.toInt()
        private const val COLOR_WEAK = 0xFF6F8BA8.toInt()
        private const val COLOR_GREY = 0xFF3A4452.toInt()
        private const val COLOR_AIR_BLUE = 0xFF4EA3FF.toInt()
        private const val COLOR_VIOLET = 0xFFB693FF.toInt()

        private fun parseColorOr(hex: String, fallback: Int): Int =
            runCatching { Color.parseColor(hex) }.getOrDefault(fallback)

        private fun adjustAlpha(color: Int, factor: Float): Int {
            val a = ((Color.alpha(color) * factor).roundToInt()).coerceIn(0, 255)
            return Color.argb(a, Color.red(color), Color.green(color), Color.blue(color))
        }
    }
}

@SuppressLint("ViewConstructor")
private class EdgeBarView(
    context: Context,
    private val onDragMove: (rawX: Float, rawY: Float, grabOffsetY: Float) -> Unit,
    private val onDragEnd: (rawX: Float) -> Unit,
    private val onDoubleTap: () -> Unit,
) : View(context) {

    private val density = context.resources.displayMetrics.density
    private val touchSlop = ViewConfiguration.get(context).scaledTouchSlop

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = 0xE60B0E13.toInt()
    }
    private val borderPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
    }
    private val dotPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
    }
    private val segPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
    }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textAlign = Paint.Align.CENTER
        typeface = Typeface.create(Typeface.MONOSPACE, Typeface.BOLD)
        textSize = 9.5f * density
    }

    private val outerRect = RectF()
    private val segRect = RectF()

    private var state: EdgeOverlay.RenderState? = null
    private var downRawX = 0f
    private var downRawY = 0f
    private var grabOffsetY = 0f
    private var dragging = false
    private var lastTapUpMs = 0L

    fun applyState(newState: EdgeOverlay.RenderState) {
        state = newState
        alpha = newState.barAlpha
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val st = state ?: return
        val w = width.toFloat()
        val h = height.toFloat()
        if (w <= 0f || h <= 0f) return

        val strokePx = st.borderWidthDp * density
        val half = strokePx * 0.5f
        val cornerPx = (w * 0.48f)

        outerRect.set(half, half, w - half, h - half)
        canvas.drawRoundRect(outerRect, cornerPx, cornerPx, bgPaint)

        borderPaint.strokeWidth = strokePx
        borderPaint.color = st.borderColor
        canvas.drawRoundRect(outerRect, cornerPx, cornerPx, borderPaint)

        // 1. Connection / health status dot at the top
        val padX = if (st.compact) 2.3f * density else 4.0f * density
        val topPad = if (st.compact) 6.5f * density else 8.5f * density
        val dotRadius = if (st.compact) 2.6f * density else 3.4f * density
        val dotCy = topPad + dotRadius
        dotPaint.color = st.dotColor
        canvas.drawCircle(w * 0.5f, dotCy, dotRadius, dotPaint)

        // 2. Optional compact dB readout at bottom (normal width mode only)
        val hasFooter = !st.compact && st.footerText.isNotEmpty()
        val bottomReserved = if (!st.compact) 18f * density else 6.5f * density
        if (hasFooter) {
            textPaint.color = st.footerColor
            canvas.drawText(st.footerText, w * 0.5f, h - 5.5f * density, textPaint)
        }

        // 3. 10 vertical LED segments (bottom = segment 0 .. top = segment 9)
        val segTop = dotCy + dotRadius + (if (st.compact) 5f * density else 6.5f * density)
        val segBottom = h - bottomReserved
        val totalSegH = (segBottom - segTop).coerceAtLeast(20f)
        val gap = if (st.compact) 2.2f * density else 3.0f * density
        val segH = ((totalSegH - gap * (Meters.SEGMENTS - 1)) / Meters.SEGMENTS).coerceAtLeast(2f)
        val segCorner = if (st.compact) 1.8f * density else 2.5f * density

        for (i in 0 until Meters.SEGMENTS) {
            val bottom = segBottom - i * (segH + gap)
            val top = bottom - segH
            segRect.set(padX, top, w - padX, bottom)
            segPaint.color = if (i < st.litSegments) st.segmentColor else 0xFF1B222D.toInt()
            canvas.drawRoundRect(segRect, segCorner, segCorner, segPaint)
        }
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(event: MotionEvent): Boolean {
        when (event.actionMasked) {
            MotionEvent.ACTION_DOWN -> {
                downRawX = event.rawX
                downRawY = event.rawY
                grabOffsetY = event.y
                dragging = false
                return true
            }
            MotionEvent.ACTION_MOVE -> {
                if (!dragging && (abs(event.rawX - downRawX) > touchSlop || abs(event.rawY - downRawY) > touchSlop)) {
                    dragging = true
                }
                if (dragging) {
                    onDragMove(event.rawX, event.rawY, grabOffsetY)
                }
                return true
            }
            MotionEvent.ACTION_UP -> {
                if (dragging) {
                    onDragEnd(event.rawX)
                } else {
                    val now = SystemClock.elapsedRealtime()
                    if (now - lastTapUpMs <= 380L) {
                        lastTapUpMs = 0L
                        onDoubleTap()
                    } else {
                        lastTapUpMs = now
                    }
                }
                dragging = false
                return true
            }
            MotionEvent.ACTION_CANCEL -> {
                if (dragging) onDragEnd(event.rawX)
                dragging = false
                return true
            }
        }
        return super.onTouchEvent(event)
    }
}
