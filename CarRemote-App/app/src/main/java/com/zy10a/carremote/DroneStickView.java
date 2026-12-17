package com.zy10a.carremote;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.DashPathEffect;
import android.graphics.Paint;
import android.graphics.RadialGradient;
import android.graphics.Shader;
import android.util.AttributeSet;
import android.view.MotionEvent;
import android.view.View;

/**
 * 自回中方向摇杆：输出归一化 x/y（-1~1），松手自动回中。
 * 只负责坐标，不绑定业务命令。
 */
public class DroneStickView extends View {

    public interface OnStickListener {
        void onStick(float x, float y);

        void onRelease();
    }

    private OnStickListener listener;
    private final Paint paintBase = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintBorder = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintRing = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintCross = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintShadow = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintKnobOuter = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintKnob = new Paint(Paint.ANTI_ALIAS_FLAG);

    private float density;
    private float knobX, knobY;

    public DroneStickView(Context c) {
        this(c, null);
    }

    public DroneStickView(Context c, AttributeSet a) {
        super(c, a);
        density = getResources().getDisplayMetrics().density;

        paintBorder.setStyle(Paint.Style.STROKE);
        paintBorder.setStrokeWidth(1f * density);
        paintBorder.setColor(0xFFE1EAF6);

        paintRing.setStyle(Paint.Style.STROKE);
        paintRing.setStrokeWidth(1f * density);
        paintRing.setColor(0xFFD9E5F4);
        paintRing.setPathEffect(new DashPathEffect(new float[]{4f * density, 4f * density}, 0f));

        paintCross.setStyle(Paint.Style.STROKE);
        paintCross.setStrokeWidth(1f * density);
        paintCross.setColor(0xFFE4EDF8);

        paintShadow.setColor(0x262563EB);

        paintKnobOuter.setColor(0xFFFFFFFF);

        setLayerType(View.LAYER_TYPE_HARDWARE, null);
    }

    public void setOnStickListener(OnStickListener l) {
        listener = l;
    }

    public void reset() {
        knobX = 0;
        knobY = 0;
        invalidate();
    }

    @Override
    protected void onMeasure(int wSpec, int hSpec) {
        int size = Math.min(MeasureSpec.getSize(wSpec), MeasureSpec.getSize(hSpec));
        if (size <= 0) size = (int) (200 * density);
        size = Math.min(size, (int) (210 * density));
        setMeasuredDimension(size, size);
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        float cx = getWidth() / 2f;
        float cy = getHeight() / 2f;
        float r = Math.min(cx, cy) - 4f * density;

        if (paintBase.getShader() == null) {
            paintBase.setShader(new RadialGradient(cx, cy * 0.85f, r,
                    0xFFFFFFFF, 0xFFF1F6FD, Shader.TileMode.CLAMP));
        }

        canvas.drawCircle(cx, cy, r, paintBase);
        canvas.drawCircle(cx, cy, r, paintBorder);
        canvas.drawCircle(cx, cy, r * 0.66f, paintRing);

        canvas.drawLine(cx - r + 12f * density, cy, cx + r - 12f * density, cy, paintCross);
        canvas.drawLine(cx, cy - r + 12f * density, cx, cy + r - 12f * density, paintCross);

        float kx = cx + knobX;
        float ky = cy + knobY;

        float outer = 34f * density;
        float inner = 29f * density;

        canvas.drawCircle(kx, ky + 4f * density, outer, paintShadow);
        canvas.drawCircle(kx, ky, outer, paintKnobOuter);

        if (paintKnob.getShader() == null) {
            paintKnob.setShader(new RadialGradient(kx - inner * 0.35f, ky - inner * 0.4f, inner * 1.6f,
                    new int[]{0xFF5B97FF, 0xFF2563EB, 0xFF1D4ED8},
                    new float[]{0f, 0.55f, 1f}, Shader.TileMode.CLAMP));
        }
        canvas.drawCircle(kx, ky, inner, paintKnob);
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        float cx = getWidth() / 2f;
        float cy = getHeight() / 2f;
        float r = Math.min(cx, cy) - 4f * density;

        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                if (getParent() != null) getParent().requestDisallowInterceptTouchEvent(true);
                // fall through
            case MotionEvent.ACTION_MOVE: {
                float dx = e.getX() - cx;
                float dy = e.getY() - cy;
                float d = (float) Math.sqrt(dx * dx + dy * dy);
                if (d > r) {
                    dx = dx * r / d;
                    dy = dy * r / d;
                }
                knobX = dx;
                knobY = dy;
                invalidate();
                if (listener != null) listener.onStick(dx / r, dy / r);
                return true;
            }
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_CANCEL:
                reset();
                if (listener != null) listener.onRelease();
                return true;
            default:
                return true;
        }
    }
}
