package com.zy10a.carremote;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.util.AttributeSet;
import android.view.View;

/**
 * 距离刻度条：0-15cm 红、15-30cm 琥珀、30-100cm 蓝，蓝色圆点表示当前距离。
 * 只负责绘制，不处理触摸。
 */
public class DistanceScaleView extends View {

    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint ring = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path clip = new Path();
    private final RectF track = new RectF();

    private float density;
    private float value = -1f;

    public DistanceScaleView(Context c) {
        this(c, null);
    }

    public DistanceScaleView(Context c, AttributeSet attrs) {
        super(c, attrs);
        density = getResources().getDisplayMetrics().density;
    }

    public void setValue(float cm) {
        value = cm;
        invalidate();
    }

    @Override
    protected void onDraw(Canvas canvas) {
        float w = getWidth();
        float h = getHeight();
        if (w <= 0 || h <= 0) return;

        float trackH = 7f * density;
        float cy = h / 2f;
        track.set(0, cy - trackH / 2f, w, cy + trackH / 2f);
        float r = trackH / 2f;

        clip.reset();
        clip.addRoundRect(track, r, r, Path.Direction.CW);
        canvas.save();
        canvas.clipPath(clip);

        paint.setColor(0xFFDBE8FF);
        canvas.drawRect(track, paint);

        paint.setColor(0xFFFBD5D5);
        canvas.drawRect(track.left, track.top, track.left + w * 0.15f, track.bottom, paint);

        paint.setColor(0xFFFCE7C0);
        canvas.drawRect(track.left + w * 0.15f, track.top, track.left + w * 0.30f, track.bottom, paint);

        canvas.restore();

        if (value >= 0f) {
            float p = Math.min(1f, Math.max(0f, value / 100f));
            float x = r + p * (w - 2f * r);
            ring.setColor(0xFFFFFFFF);
            canvas.drawCircle(x, cy, 7.5f * density, ring);
            ring.setColor(0xFF2563EB);
            canvas.drawCircle(x, cy, 4.5f * density, ring);
        }
    }
}
