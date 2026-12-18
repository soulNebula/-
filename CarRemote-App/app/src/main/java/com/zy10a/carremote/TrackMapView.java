package com.zy10a.carremote;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.Path;
import android.util.AttributeSet;
import android.view.GestureDetector;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;

import java.util.ArrayList;
import java.util.List;

/** 二维循迹轨迹图；支持单指拖动、双指缩放、双击复位；历史缩略图用 setInteractive(false)。 */
public class TrackMapView extends View {
    public static class Pt { public final float x, y; public Pt(float x, float y) { this.x = x; this.y = y; } }

    private final List<Pt> points = new ArrayList<>();
    private final Paint bgPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint gridPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint axisPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint pathPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint haloPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint markPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint carPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint textSmall = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path path = new Path();
    private final Path carArrow = new Path();
    private final GestureDetector gestures;
    private final ScaleGestureDetector scaler;

    private final float density;
    private boolean live;
    private boolean interactive = true;
    private boolean userViewport = false;
    private float headingDeg;
    private float gridCm = 10f;
    private float pxPerCm, viewCX, viewCY;

    public TrackMapView(Context c) { this(c, null); }
    public TrackMapView(Context c, AttributeSet attrs) {
        super(c, attrs);
        density = getResources().getDisplayMetrics().density;
        bgPaint.setColor(0xFFF8FBFF);
        gridPaint.setStyle(Paint.Style.STROKE); gridPaint.setStrokeWidth(1f * density); gridPaint.setColor(0xFFE8F0FA);
        axisPaint.setStyle(Paint.Style.STROKE); axisPaint.setStrokeWidth(1.4f * density); axisPaint.setColor(0xFFCAD9EE);
        pathPaint.setStyle(Paint.Style.STROKE); pathPaint.setStrokeWidth(3.2f * density);
        pathPaint.setStrokeCap(Paint.Cap.ROUND); pathPaint.setStrokeJoin(Paint.Join.ROUND); pathPaint.setColor(0xFF2563EB);
        haloPaint.setStyle(Paint.Style.STROKE); haloPaint.setStrokeWidth(6.5f * density);
        haloPaint.setStrokeCap(Paint.Cap.ROUND); haloPaint.setStrokeJoin(Paint.Join.ROUND); haloPaint.setColor(0x332563EB);
        markPaint.setStyle(Paint.Style.FILL); markPaint.setColor(0xFF10B981);
        carPaint.setStyle(Paint.Style.FILL); carPaint.setColor(0xFFF59E0B);
        textSmall.setColor(0xFF93A3B8); textSmall.setTextSize(10f * density); textSmall.setTextAlign(Paint.Align.CENTER);
        gestures = new GestureDetector(c, new GestureDetector.SimpleOnGestureListener() {
            @Override public boolean onDown(MotionEvent e) { return interactive && !points.isEmpty(); }
            @Override public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                if (!interactive || points.isEmpty()) return false;
                userViewport = true; viewCX += dx / pxPerCm; viewCY -= dy / pxPerCm; invalidate(); return true;
            }
            @Override public boolean onDoubleTap(MotionEvent e) {
                if (!interactive) return false; userViewport = false; invalidate(); return true;
            }
        });
        scaler = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector d) {
                if (!interactive || points.isEmpty()) return false;
                float ns = Math.max(0.4f * density, Math.min(32f * density, pxPerCm * d.getScaleFactor()));
                float fx = d.getFocusX() - getWidth() / 2f, fy = d.getFocusY() - getHeight() / 2f;
                float wx = viewCX + fx / pxPerCm, wy = viewCY - fy / pxPerCm;
                pxPerCm = ns; viewCX = wx - fx / pxPerCm; viewCY = wy + fy / pxPerCm;
                userViewport = true; invalidate(); return true;
            }
        });
    }

    public void setData(List<Pt> pts, boolean isLive, float heading) {
        points.clear(); if (pts != null) points.addAll(pts);
        live = isLive; headingDeg = heading; invalidate();
    }
    public void setInteractive(boolean on) { interactive = on; if (!on) userViewport = false; }
    public void resetViewport() { userViewport = false; invalidate(); }
    public void clearMap() { points.clear(); live = false; headingDeg = 0f; userViewport = false; invalidate(); }
    public int pointCount() { return points.size(); }

    private void chooseGrid(float pxPerCm) {
        float[] candidates = {5f, 10f, 20f, 50f, 100f, 200f};
        gridCm = candidates[candidates.length - 1];
        for (float c : candidates) if (c * pxPerCm >= 34f * density) { gridCm = c; break; }
    }

    private void autoFit(Canvas canvas) {
        float minX = Float.MAX_VALUE, maxX = -Float.MAX_VALUE, minY = Float.MAX_VALUE, maxY = -Float.MAX_VALUE;
        for (Pt p : points) {
            minX = Math.min(minX, p.x); maxX = Math.max(maxX, p.x);
            minY = Math.min(minY, p.y); maxY = Math.max(maxY, p.y);
        }
        viewCX = (minX + maxX) / 2f; viewCY = (minY + maxY) / 2f;
        float spanX = Math.max(20f, maxX - minX), spanY = Math.max(20f, maxY - minY);
        float pad = 30f * density;
        float availW = Math.max(1f, getWidth() - 2f * pad), availH = Math.max(1f, getHeight() - 2f * pad);
        pxPerCm = Math.max(0.6f * density, Math.min(8f * density, Math.min(availW / spanX, availH / spanY)));
    }

    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        float w = getWidth(), h = getHeight(); if (w <= 0 || h <= 0) return;
        if (points.isEmpty()) {
            float spacing = 28f * density;
            for (float x = (w % spacing) / 2f; x < w; x += spacing) canvas.drawLine(x, 0, x, h, gridPaint);
            for (float y = (h % spacing) / 2f; y < h; y += spacing) canvas.drawLine(0, y, w, y, gridPaint);
            canvas.drawLine(w / 2f, 0, w / 2f, h, axisPaint); canvas.drawLine(0, h / 2f, w, h / 2f, axisPaint);
            canvas.drawCircle(w / 2f, h / 2f, 5f * density, markPaint);
            textSmall.setTextSize(interactive ? 14f * density : 9f * density);
            canvas.drawText(interactive ? "空白二维图" : "暂无轨迹", w / 2f, h / 2f + 22f * density, textSmall);
            if (interactive) canvas.drawText("点上方「开始建图」，小车循迹时实时绘制路线", w / 2f, h / 2f + 46f * density, textSmall);
            return;
        }
        if (!userViewport || pxPerCm <= 0f) autoFit(canvas);
        float scale = pxPerCm;
        float originX = w / 2f - viewCX * scale;
        float originY = h / 2f + viewCY * scale;
        chooseGrid(scale);
        canvas.save(); canvas.clipRect(0, 0, w, h);
        float halfWcm = w / (2f * scale), halfHcm = h / (2f * scale);
        float gx0 = (float) Math.floor((viewCX - halfWcm) / gridCm) * gridCm;
        for (float gx = gx0; gx <= viewCX + halfWcm; gx += gridCm) { float sx = originX + gx * scale; canvas.drawLine(sx, 0, sx, h, gridPaint); }
        float gy0 = (float) Math.floor((viewCY - halfHcm) / gridCm) * gridCm;
        for (float gy = gy0; gy <= viewCY + halfHcm; gy += gridCm) { float sy = originY - gy * scale; canvas.drawLine(0, sy, w, sy, gridPaint); }
        canvas.drawLine(originX, 0, originX, h, axisPaint); canvas.drawLine(0, originY, w, originY, axisPaint);

        path.reset();
        pathPaint.setColor(live ? 0xFF2563EB : 0xFF0E9F6E);
        haloPaint.setColor(live ? 0x332563EB : 0x260E9F6E);
        float firstX = originX + points.get(0).x * scale, firstY = originY - points.get(0).y * scale;
        path.moveTo(firstX, firstY);
        for (int i = 1; i < points.size(); i++) path.lineTo(originX + points.get(i).x * scale, originY - points.get(i).y * scale);
        if (points.size() > 1) { canvas.drawPath(path, haloPaint); canvas.drawPath(path, pathPaint); }
        float marker = (interactive ? 5.5f : 3f) * density;
        canvas.drawCircle(firstX, firstY, marker, markPaint);
        canvas.drawCircle(firstX, firstY, marker * 0.4f, bgPaint);
        Pt last = points.get(points.size() - 1);
        float lx = originX + last.x * scale, ly = originY - last.y * scale;
        if (live) {
            float rad = (float) Math.toRadians(headingDeg);
            float ux = (float) Math.sin(rad), uy = (float) -Math.cos(rad), rx = -uy, ry = ux;
            float len = (interactive ? 13f : 7f) * density;
            carArrow.reset();
            carArrow.moveTo(lx + ux * len, ly + uy * len);
            carArrow.lineTo(lx - ux * len * 0.62f + rx * len * 0.62f, ly - uy * len * 0.62f + ry * len * 0.62f);
            carArrow.lineTo(lx - ux * len * 0.22f, ly - uy * len * 0.22f);
            carArrow.lineTo(lx - ux * len * 0.62f - rx * len * 0.62f, ly - uy * len * 0.62f - ry * len * 0.62f);
            carArrow.close();
            canvas.drawCircle(lx, ly, marker * 1.6f, markPaint); canvas.drawPath(carArrow, carPaint);
        } else {
            canvas.drawCircle(lx, ly, marker, markPaint); canvas.drawCircle(lx, ly, marker * 0.4f, bgPaint);
        }
        canvas.restore();
        if (interactive) {
            textSmall.setTextAlign(Paint.Align.LEFT);
            textSmall.setTextSize(9.5f * density);
            String unit = String.format(java.util.Locale.US, "每格 %.0f cm%s", gridCm, userViewport ? " · 双击复位" : " · 拖动/双指缩放");
            canvas.drawText(unit, 8f * density, h - 8f * density, textSmall);
            textSmall.setTextAlign(Paint.Align.CENTER);
        }
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        if (!interactive) return false;
        scaler.onTouchEvent(e); gestures.onTouchEvent(e); return true;
    }
}
