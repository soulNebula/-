package com.zy10a.carremote;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.LinearGradient;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.Shader;
import android.util.AttributeSet;
import android.view.View;

import java.util.ArrayList;
import java.util.List;

/**
 * 距离趋势图：最近 300 帧（约 60 秒 @5Hz），0~100cm，带 15/30cm 阈值带。
 */
public class DistanceChartView extends View {

    private static final int MAX_POINTS = 300;

    private final List<Float> values = new ArrayList<>();
    private final Paint line = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint fill = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint grid = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint band = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint dot = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path linePath = new Path();
    private final Path areaPath = new Path();

    private float density;
    private float padTop;
    private float padBottom;
    private LinearGradient gradient;

    public DistanceChartView(Context c) {
        this(c, null);
    }

    public DistanceChartView(Context c, AttributeSet attrs) {
        super(c, attrs);
        density = getResources().getDisplayMetrics().density;
        padTop = 8f * density;
        padBottom = 4f * density;
        line.setStyle(Paint.Style.STROKE);
        line.setStrokeWidth(2.2f * density);
        line.setStrokeCap(Paint.Cap.ROUND);
        line.setStrokeJoin(Paint.Join.ROUND);
        line.setColor(0xFF2563EB);
        grid.setStrokeWidth(1f * density);
        grid.setColor(0xFFEEF3FA);
        dot.setColor(0xFF2563EB);
    }

    public void addPoint(float cm) {
        if (Float.isNaN(cm) || cm < 0f) return;
        values.add(cm);
        while (values.size() > MAX_POINTS) values.remove(0);
        invalidate();
    }

    public void clear() {
        values.clear();
        invalidate();
    }

    public int size() {
        return values.size();
    }

    public float peak() {
        float m = -1f;
        for (float v : values) m = Math.max(m, v);
        return m;
    }

    public float lowest() {
        float m = Float.MAX_VALUE;
        for (float v : values) m = Math.min(m, v);
        return values.isEmpty() ? -1f : m;
    }

    @Override
    protected void onSizeChanged(int w, int h, int oldw, int oldh) {
        super.onSizeChanged(w, h, oldw, oldh);
        gradient = new LinearGradient(0, padTop, 0, h - padBottom,
                0x332563EB, 0x002563EB, Shader.TileMode.CLAMP);
    }

    private float yFor(float cm) {
        float plotH = getHeight() - padTop - padBottom;
        float c = Math.min(100f, Math.max(0f, cm));
        return padTop + plotH * (1f - c / 100f);
    }

    @Override
    protected void onDraw(Canvas canvas) {
        float w = getWidth();
        float h = getHeight();
        if (w <= 0 || h <= 0) return;

        float bottom = h - padBottom;

        // 阈值带
        band.setColor(0x0FF59E0B);
        canvas.drawRect(0, yFor(30f), w, yFor(15f), band);
        band.setColor(0x12EF4444);
        canvas.drawRect(0, yFor(15f), w, yFor(0f), band);

        // 网格
        for (int p = 25; p < 100; p += 25) {
            canvas.drawLine(0, yFor(p), w, yFor(p), grid);
        }

        if (values.size() < 2) {
            return;
        }

        int n = values.size();
        linePath.reset();
        areaPath.reset();
        for (int i = 0; i < n; i++) {
            float x = n == 1 ? w / 2f : i * w / (n - 1f);
            float y = yFor(values.get(i));
            if (i == 0) {
                linePath.moveTo(x, y);
                areaPath.moveTo(x, y);
            } else {
                linePath.lineTo(x, y);
                areaPath.lineTo(x, y);
            }
        }
        areaPath.lineTo(w, bottom);
        areaPath.lineTo(0, bottom);
        areaPath.close();

        if (gradient != null) {
            fill.setShader(gradient);
        }
        fill.setColor(0x332563EB);
        canvas.drawPath(areaPath, fill);
        canvas.drawPath(linePath, line);

        float lx = Math.max(0f, w - 2f * density);
        float ly = yFor(values.get(n - 1));
        dot.setColor(0x332563EB);
        canvas.drawCircle(lx, ly, 7f * density, dot);
        dot.setColor(0xFF2563EB);
        canvas.drawCircle(lx, ly, 3.4f * density, dot);
    }
}
