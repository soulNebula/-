package com.zy10a.carremote;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.util.AttributeSet;
import android.view.MotionEvent;
import android.view.View;

/**
 * 方向摇杆：上=前进 F，下=后退 B，左=左转 L，右=右转 R，松手=停车 S。
 * 只在方向变化时回调，避免刷屏；按住期间由 Activity 的 P 心跳保持手动模式。
 */
public class JoystickView extends View {

    public interface OnDirectionListener {
        void onDirection(char command);
    }

    private OnDirectionListener listener;
    private final Paint paintBase = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintLine = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint paintKnob = new Paint(Paint.ANTI_ALIAS_FLAG);
    private float knobX;
    private float knobY;
    private char lastCommand = 'S';

    public JoystickView(Context c) { this(c, null); }

    public JoystickView(Context c, AttributeSet a) {
        super(c, a);
        paintBase.setStyle(Paint.Style.FILL);
        paintBase.setColor(Color.parseColor("#223244"));
        paintLine.setStyle(Paint.Style.STROKE);
        paintLine.setStrokeWidth(2f);
        paintLine.setColor(Color.parseColor("#2C3E52"));
        paintKnob.setStyle(Paint.Style.FILL);
        paintKnob.setColor(Color.parseColor("#2DD4BF"));
    }

    public void setOnDirectionListener(OnDirectionListener l) { listener = l; }

    public void reset() {
        knobX = 0;
        knobY = 0;
        lastCommand = 'S';
        invalidate();
    }

    @Override
    protected void onMeasure(int wSpec, int hSpec) {
        int size = Math.min(MeasureSpec.getSize(wSpec), MeasureSpec.getSize(hSpec));
        if (size <= 0) size = 300;
        setMeasuredDimension(size, size);
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        float cx = getWidth() / 2f;
        float cy = getHeight() / 2f;
        float r = Math.min(cx, cy) - 12f;

        canvas.drawCircle(cx, cy, r, paintBase);
        canvas.drawCircle(cx, cy, r, paintLine);
        canvas.drawLine(cx - r, cy, cx + r, cy, paintLine);
        canvas.drawLine(cx, cy - r, cx, cy + r, paintLine);
        canvas.drawCircle(cx + knobX, cy + knobY, Math.max(18f, r * 0.28f), paintKnob);
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        float cx = getWidth() / 2f;
        float cy = getHeight() / 2f;
        float r = Math.min(cx, cy) - 12f;

        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
            case MotionEvent.ACTION_MOVE: {
                float dx = e.getX() - cx;
                float dy = e.getY() - cy;
                float d = (float) Math.sqrt(dx * dx + dy * dy);
                if (d > r) { dx = dx * r / d; dy = dy * r / d; }
                knobX = dx;
                knobY = dy;
                invalidate();

                char cmd;
                float mag = (float) Math.sqrt(knobX * knobX + knobY * knobY);
                if (mag < r * 0.25f) {
                    cmd = 'S';
                } else if (Math.abs(knobY) > Math.abs(knobX) * 1.2f) {
                    cmd = knobY < 0 ? 'F' : 'B';
                } else {
                    cmd = knobX < 0 ? 'L' : 'R';
                }
                if (cmd != lastCommand) {
                    lastCommand = cmd;
                    if (listener != null) listener.onDirection(cmd);
                }
                return true;
            }
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_CANCEL:
                knobX = 0;
                knobY = 0;
                invalidate();
                if (lastCommand != 'S') {
                    lastCommand = 'S';
                    if (listener != null) listener.onDirection('S');
                }
                return true;
            default:
                return true;
        }
    }
}
