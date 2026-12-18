package com.zy10a.carremote;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.util.AttributeSet;
import android.view.GestureDetector;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

/**
 * 手机端 2.5D 占用网格（近似低配 OCC）。小车只提供原始观测，本类完成位姿、逆传感器模型、
 * 概率融合、2.5D 轮廓/伪3D 渲染、单指平移/双指缩放、手动对齐起始位姿以及地图序列化。
 * 无编码器/陀螺仪：位姿为时间积分估计，仅供近似局部地图演示（推荐约2m范围、5cm格）。
 */
public class OccMapView extends View {
    public static final float RES_CM = 5f;
    private static final float MAX_RANGE_VALID = 200f;
    private static final float MIN_RANGE_VALID = 3f;
    private static final float HALF_BEAM_DEG = 10f;
    private static final float FORWARD_OFFSET_CM = 7f;
    /** 原地旋转(X/Y)实测标定：名义 0.18°/ms@100% 在40%档实测约30°/s（约为名义值42%）。 */
    private static final float SPIN_EFFICIENCY = 0.42f;

    public interface AlignListener { void onAlignPose(float x, float y, float headingDeg); }

    public static class Cell {
        float logOdds;      // >0 占用, <0 空闲
        float rangeCm;      // 最近一次测得/推算的障碍距离
        long lastSeenMs;
    }
    public static class Pt { final float x, y; Pt(float x, float y) { this.x = x; this.y = y; } }

    private final Map<Long, Cell> cells = new HashMap<>();
    private final List<Pt> outline = new ArrayList<>();
    private final float[] rangeWindow = new float[5];
    private int rangeWindowCount = 0, rangeWindowIndex = 0, invalidStreak = 0;
    private long lastDecayWallMs = 0L;
    private final Paint fill = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint line = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint text = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Path robotPath = new Path();

    private float density;
    private float poseX, poseY, headingDeg;       // robot centre in map coords(cm), 0=+Y, right positive
    private long lastFrameMs = -1;
    private boolean mapping = false;
    private float totalRangeHits = 0;
    private int renderMode = 0;                  // 0=2.5D俯视热力轮廓, 1=伪3D占用柱体
    private float pxPerCm;
    private float viewCX, viewCY;
    private boolean userViewport = false;
    private boolean alignMode = false;
    private boolean contourHull = false;
    private float alignX, alignY, alignHeading;
    private AlignListener alignListener;
    private final GestureDetector gestures;
    private final ScaleGestureDetector scaler;

    public OccMapView(Context c) { this(c, null); }
    public OccMapView(Context c, AttributeSet a) {
        super(c, a);
        density = getResources().getDisplayMetrics().density;
        pxPerCm = 2.4f * density;
        fill.setStyle(Paint.Style.FILL);
        line.setStyle(Paint.Style.STROKE);
        line.setStrokeCap(Paint.Cap.ROUND);
        line.setStrokeJoin(Paint.Join.ROUND);
        text.setColor(0xFF8FA3B8);
        text.setTextAlign(Paint.Align.CENTER);
        gestures = new GestureDetector(c, new GestureDetector.SimpleOnGestureListener() {
            @Override public boolean onDown(MotionEvent e) { return true; }
            @Override public boolean onScroll(MotionEvent e1, MotionEvent e2, float dx, float dy) {
                if (alignMode) {
                    alignX -= dx / pxPerCm;
                    alignY += dy / (pxPerCm * (renderMode == 1 ? 0.62f : 1f));
                    notifyAlign();
                } else {
                    userViewport = true;
                    viewCX += dx / pxPerCm;
                    viewCY -= dy / (pxPerCm * (renderMode == 1 ? 0.62f : 1f));
                    invalidate();
                }
                return true;
            }
            @Override public boolean onDoubleTap(MotionEvent e) {
                if (!alignMode) { userViewport = false; invalidate(); }
                return true;
            }
        });
        scaler = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override public boolean onScale(ScaleGestureDetector d) {
                if (alignMode) return false;
                float ns = Math.max(0.4f * density, Math.min(30f * density, pxPerCm * d.getScaleFactor()));
                float fx = d.getFocusX() - getWidth() / 2f, fy = d.getFocusY() - getHeight() / 2f;
                float wx = viewCX + fx / pxPerCm;
                float wy = viewCY - fy / (pxPerCm * (renderMode == 1 ? 0.62f : 1f));
                pxPerCm = ns;
                userViewport = true;
                viewCX = wx - fx / pxPerCm;
                viewCY = wy + fy / (pxPerCm * (renderMode == 1 ? 0.62f : 1f));
                invalidate();
                return true;
            }
        });
    }

    public void setAlignListener(AlignListener l) { alignListener = l; }
    public void setAlignMode(boolean on) { alignMode = on; invalidate(); }
    public boolean isAlignMode() { return alignMode; }
    public void setAlignPose(float x, float y, float h) { alignX = x; alignY = y; alignHeading = h; invalidate(); }
    public float getAlignX() { return alignX; } public float getAlignY() { return alignY; } public float getAlignHeading() { return alignHeading; }
    public void rotateAlign(float delta) { alignHeading = norm(alignHeading + delta); notifyAlign(); }
    private void notifyAlign() { if (alignListener != null) alignListener.onAlignPose(alignX, alignY, alignHeading); invalidate(); }
    private static float norm(float a) { while (a > 180f) a -= 360f; while (a < -180f) a += 360f; return a; }
    public void setRenderMode(int m) { renderMode = m == 1 ? 1 : 0; invalidate(); }
    /** 360°旋转扫描时用最近命中点的凸包描出外轮廓，减轻超声宽波束把方形拐角抹圆的问题。 */
    public void setContourHull(boolean on) { contourHull = on; invalidate(); }
    public int getRenderMode() { return renderMode; }
    public float getPoseX() { return poseX; } public float getPoseY() { return poseY; } public float getHeadingDeg() { return headingDeg; }
    public float getTotalRange() { return totalRangeHits; }
    public int getCellCount() { return cells.size(); }
    public Map<Long, Cell> getCells() { return cells; }

    public void resetViewport() { userViewport = false; invalidate(); }
    public void clearMap() {
        cells.clear(); outline.clear(); poseX = poseY = headingDeg = 0; lastFrameMs = -1; mapping = false; contourHull = false;
        totalRangeHits = 0; userViewport = false; rangeWindowCount = 0; rangeWindowIndex = 0; invalidStreak = 0; lastDecayWallMs = 0; invalidate();
    }
    public void startMapping(float startX, float startY, float startHeading) {
        cells.clear(); outline.clear(); poseX = startX; poseY = startY; headingDeg = norm(startHeading); contourHull = false;
        lastFrameMs = -1; mapping = true; totalRangeHits = 0; userViewport = false; alignMode = false;
        rangeWindowCount = 0; rangeWindowIndex = 0; invalidStreak = 0; lastDecayWallMs = 0; invalidate();
    }
    public void stopMapping() { mapping = false; invalidate(); }
    public boolean isMapping() { return mapping; }
    /** 人工对齐续建：保留已保存网格，从用户拖动的起始位姿继续更新。 */
    public void startMappingContinue(float startX, float startY, float startHeading) {
        outline.clear(); poseX = startX; poseY = startY; headingDeg = norm(startHeading);
        lastFrameMs = -1; mapping = true; userViewport = false; alignMode = false;
        rangeWindowCount = 0; rangeWindowIndex = 0; invalidStreak = 0; lastDecayWallMs = 0; invalidate();
    }

    /** 5帧中值滤波：滤掉超声波偶发跳变/多径尖峰；至少积累3个有效样本才允许写占用证据。 */
    private float pushRangeFilter(float raw) {
        rangeWindow[rangeWindowIndex] = raw;
        rangeWindowIndex = (rangeWindowIndex + 1) % rangeWindow.length;
        if (rangeWindowCount < rangeWindow.length) rangeWindowCount++;
        float[] tmp = new float[rangeWindowCount];
        System.arraycopy(rangeWindow, 0, tmp, 0, rangeWindowCount);
        java.util.Arrays.sort(tmp);
        return tmp[tmp.length / 2];
    }

    private static long key(int ix, int iy) { return (((long) ix) << 32) ^ (iy & 0xffffffffL); }
    private Cell cell(int ix, int iy) {
        long k = key(ix, iy); Cell c = cells.get(k);
        if (c == null) { c = new Cell(); c.lastSeenMs = System.currentTimeMillis(); cells.put(k, c); }
        return c;
    }
    private void addEvidence(float wx, float wy, float deltaLogOdds, float rangeCm) {
        int ix = (int) Math.floor(wx / RES_CM), iy = (int) Math.floor(wy / RES_CM);
        Cell c = cell(ix, iy);
        c.logOdds = Math.max(-4.0f, Math.min(2.4f, c.logOdds + deltaLogOdds));
        if (rangeCm >= 0f) c.rangeCm = rangeCm;
        c.lastSeenMs = System.currentTimeMillis();
    }

    /** 输入一帧 N1 原始感知帧；固件毫秒时间戳用于 dt。算法只做近似航位推算+逆传感器模型。 */
    public void integrateFrame(long ms, float dist, boolean oL, boolean oR, char cmd, int speedPct) {
        if (!mapping) return;
        if (lastFrameMs < 0) { lastFrameMs = ms; return; }
        long dtL = ms - lastFrameMs; lastFrameMs = ms;
        float dt = Math.max(0f, Math.min(300f, (float) dtL));
        float sf = Math.max(0f, Math.min(100, speedPct)) / 100f;
        if (cmd == 'L' || cmd == 'X') headingDeg = norm(headingDeg - (cmd == 'L' ? 0.09f : 0.18f * SPIN_EFFICIENCY) * dt * sf);
        else if (cmd == 'R' || cmd == 'Y') headingDeg = norm(headingDeg + (cmd == 'R' ? 0.09f : 0.18f * SPIN_EFFICIENCY) * dt * sf);
        else if ((cmd == 'F' || cmd == 'B') && sf > 0f) {
            float d = 38f * sf * dt / 1000f;
            double rad = Math.toRadians(headingDeg);
            float sign = cmd == 'F' ? 1f : -1f;
            poseX += (float) Math.sin(rad) * d * sign;
            poseY += (float) Math.cos(rad) * d * sign;
        }
        double hr = Math.toRadians(headingDeg);
        float ox = poseX + (float) Math.sin(hr) * FORWARD_OFFSET_CM;
        float oy = poseY + (float) Math.cos(hr) * FORWARD_OFFSET_CM;
        long wallNow = System.currentTimeMillis();
        // 状态保持原则：不做任何按时间自动衰减/过期删除；只有新的传感器观测才能修改占用证据。
        boolean valid = dist >= MIN_RANGE_VALID && dist <= MAX_RANGE_VALID;
        if (valid) {
            invalidStreak = 0;
            float filtered = pushRangeFilter(dist);
            totalRangeHits++;
            int rays = 5;
            for (int k = 0; k < rays; k++) {
                float off = -HALF_BEAM_DEG + (2f * HALF_BEAM_DEG) * k / (rays - 1);
                double ar = Math.toRadians(headingDeg + off);
                float ux = (float) Math.sin(ar), uy = (float) Math.cos(ar);
                // 空闲证据更强、步长=格宽避免同格重复扣分；新测距更远时能迅速清掉旧幽灵障碍。
                for (float s = 2.5f; s < filtered - 3f; s += RES_CM) addEvidence(ox + ux * s, oy + uy * s, -0.48f, -1f);
                if (rangeWindowCount >= 3) {
                    // 占用只写到中心三束，单帧证据低于占用阈值；连续/多方向一致命中才变红，抑制孤立跳变。
                    if (k >= 1 && k <= 3) {
                        float weight = (k == 2) ? 0.48f : 0.24f;
                        addEvidence(ox + ux * filtered, oy + uy * filtered, weight, filtered);
                    }
                }
            }
            outline.add(new Pt(ox + (float) Math.sin(hr) * filtered, oy + (float) Math.cos(hr) * filtered));
            if (outline.size() > 1200) outline.remove(0); // 保留历史轮廓观测点，仅防止异常刷屏无限增长
        } else {
            invalidStreak++;
            // 连续3次无回波：保守地把正前方通道按负证据清除（不写任何占用），用于清掉运动后留下的旧点。
            if (invalidStreak >= 3) {
                for (int k = 0; k < 5; k++) {
                    float off = -HALF_BEAM_DEG + (2f * HALF_BEAM_DEG) * k / 4f;
                    double ar = Math.toRadians(headingDeg + off);
                    float ux = (float) Math.sin(ar), uy = (float) Math.cos(ar);
                    for (float s = 2.5f; s < 120f; s += RES_CM) addEvidence(ox + ux * s, oy + uy * s, -0.2f, -1f);
                }
            }
        }
        // 左右红外数字避障仅能给出近场占用证据，不给出精确距离。
        if (oL) markIr(ox, oy, headingDeg - 32f, 6f, dist);
        if (oR) markIr(ox, oy, headingDeg + 32f, 6f, dist);
        if (!userViewport) invalidate();
        else invalidate();
    }
    private void markIr(float ox, float oy, float angle, float range, float rawDist) {
        double ar = Math.toRadians(angle);
        float ux = (float) Math.sin(ar), uy = (float) Math.cos(ar);
        for (float r = 1f; r <= range; r += 2.5f) addEvidence(ox + ux * r, oy + uy * r, 0.9f, rawDist >= 0 ? rawDist : range);
        outline.add(new Pt(ox + ux * range, oy + uy * range));
        if (outline.size() > 1200) outline.remove(0);
    }

    private float sx(float wx, float cx, boolean iso) { return getWidth() / 2f + (wx - cx) * pxPerCm; }
    private float sy(float wy, float cy, boolean iso) { return getHeight() / 2f - (wy - cy) * pxPerCm * (iso ? 0.62f : 1f); }

    private void autoFit(Canvas canvas) {
        // 默认以建图起点为原点展示 4m × 4m（±200cm）范围；稀疏观测超出的部分继续向外扩展。
        float minX = -200f, maxX = 200f, minY = -200f, maxY = 200f;
        for (Map.Entry<Long, Cell> e : cells.entrySet()) {
            if (e.getValue().logOdds < -0.2f && Math.abs(e.getValue().logOdds) > 0.6f) continue;
            long key0 = e.getKey();
            int ix = (int) (key0 >> 32), iy = (int) key0;
            float x = ix * RES_CM, y = iy * RES_CM;
            if (e.getValue().logOdds > 0.15f || e.getValue().logOdds < -0.5f) {
                minX = Math.min(minX, x); maxX = Math.max(maxX, x); minY = Math.min(minY, y); maxY = Math.max(maxY, y);
            }
        }
        minX = Math.min(minX, poseX); maxX = Math.max(maxX, poseX); minY = Math.min(minY, poseY); maxY = Math.max(maxY, poseY);
        viewCX = (minX + maxX) / 2f; viewCY = (minY + maxY) / 2f;
        float w = Math.max(1f, getWidth() - 36f * density), h = Math.max(1f, getHeight() - 60f * density);
        float sc = Math.min(w / Math.max(30f, maxX - minX), h / Math.max(30f, (maxY - minY) * (renderMode == 1 ? 0.62f : 1f)));
        pxPerCm = Math.max(0.5f * density, Math.min(8f * density, sc));
    }

    @Override protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);
        float w = getWidth(), h = getHeight(); if (w <= 0 || h <= 0) return;
        boolean iso = renderMode == 1;
        if (!userViewport) autoFit(canvas);
        float cx = (alignMode && outline.isEmpty()) ? alignX : viewCX;
        float cy = (alignMode && outline.isEmpty()) ? alignY : viewCY;
        // 背景
        fill.setColor(iso ? 0xFF0C1424 : 0xFFF4F8FD);
        canvas.drawRect(0, 0, w, h, fill);
        // 自适应网格：每20cm或50cm
        float spacingCm = pxPerCm * 20f >= 22f * density ? 20f : 50f;
        line.setStrokeWidth(1f * density); line.setColor(iso ? 0xFF1A2A42 : 0xFFE4EDF8);
        float halfWcm = w / (2f * pxPerCm), halfHcm = h / (2f * pxPerCm * (iso ? 0.62f : 1f));
        float gx0 = (float) Math.floor((viewCX - halfWcm) / spacingCm) * spacingCm;
        for (float x = gx0; x <= viewCX + halfWcm; x += spacingCm) { float px = sx(x, viewCX, iso); canvas.drawLine(px, 0, px, h, line); }
        float gy0 = (float) Math.floor((viewCY - halfHcm) / spacingCm) * spacingCm;
        for (float y = gy0; y <= viewCY + halfHcm; y += spacingCm) { float py = sy(y, viewCY, iso); canvas.drawLine(0, py, w, py, line); }

        // 占用网格
        float cellPx = Math.max(1.5f, RES_CM * pxPerCm);
        for (Map.Entry<Long, Cell> e : cells.entrySet()) {
            Cell c = e.getValue();
            float p = 1f / (1f + (float) Math.exp(-c.logOdds));
            if (p < 0.34f && p > 0.12f) continue; // 很弱的空闲证据不画，保持背景
            long k = e.getKey(); int ix = (int) (k >> 32), iy = (int) k;
            float wx = (ix + 0.5f) * RES_CM, wy = (iy + 0.5f) * RES_CM;
            float px = sx(wx, viewCX, iso), py = sy(wy, viewCY, iso);
            if (px < -cellPx || px > w + cellPx || py < -cellPx || py > h + cellPx) continue;
            if (iso) {
                // 伪3D：空闲格画低矮浅色地砖，占用格按概率挤出高度形成柱体，像低配体素 OCC。
                if (p > 0.62f) {
                    float prob = Math.min(1f, (p - 0.62f) / 0.38f + 0.25f);
                    float halfW = cellPx * 0.52f, halfD = cellPx * 0.32f;
                    float height = (10f + 26f * prob) * density;
                    fill.setColor(0x33EF4444); canvas.drawRect(px - halfW, py - halfD, px + halfW, py + halfD, fill);
                    fill.setColor(Color.argb((int) (130 + 120 * prob), 239, (int) (90 + 80 * (1 - prob)), 68));
                    canvas.drawRect(px - halfW, py - height, px + halfW, py - height + 2f * halfD, fill);
                    canvas.drawLine(px - halfW, py - height, px - halfW, py, line);
                } else if (p < 0.34f) {
                    fill.setColor(0xFF13233A); canvas.drawRect(px - cellPx * 0.42f, py - cellPx * 0.25f, px + cellPx * 0.42f, py + cellPx * 0.25f, fill);
                }
            } else {
                if (p > 0.62f) {
                    int alpha = (int) (90 + 140 * Math.min(1f, (p - 0.62f) / 0.5f));
                    fill.setColor(Color.argb(alpha, 239, 68, 68)); canvas.drawRect(px - cellPx / 2f, py - cellPx / 2f, px + cellPx / 2f, py + cellPx / 2f, fill);
                    line.setColor(0xFFDC2626); line.setStrokeWidth(1f * density);
                    canvas.drawRect(px - cellPx / 2f, py - cellPx / 2f, px + cellPx / 2f, py + cellPx / 2f, line);
                } else if (p < 0.34f) {
                    fill.setColor(0xFFE8F4FF); canvas.drawRect(px - cellPx / 2f, py - cellPx / 2f, px + cellPx / 2f, py + cellPx / 2f, fill);
                }
            }
        }
        // 超声波命中轮廓折线（琥珀色）。旋转扫描模式绘制凸包，锐化方形等凸障碍的拐角。
        line.setColor(iso ? 0xFFFBBF24 : 0xFFF59E0B); line.setStrokeWidth(1.8f * density);
        float elev = iso ? 34f * density : 0f;
        List<Pt> hull = contourHull ? convexHull(outline) : null;
        if (hull != null && hull.size() >= 3) {
            for (int i = 0; i < hull.size(); i++) {
                Pt a = hull.get(i), b = hull.get((i + 1) % hull.size());
                canvas.drawLine(sx(a.x, viewCX, iso), sy(a.y, viewCY, iso) - elev, sx(b.x, viewCX, iso), sy(b.y, viewCY, iso) - elev, line);
            }
            fill.setColor(0xFFF59E0B);
            for (Pt a : hull) canvas.drawCircle(sx(a.x, viewCX, iso), sy(a.y, viewCY, iso) - elev, 2.2f * density, fill);
        } else {
            for (int i = 1; i < outline.size(); i++) {
                Pt a = outline.get(i - 1), b = outline.get(i);
                if (Math.hypot(a.x - b.x, a.y - b.y) > 80f) continue;
                canvas.drawLine(sx(a.x, viewCX, iso), sy(a.y, viewCY, iso) - elev, sx(b.x, viewCX, iso), sy(b.y, viewCY, iso) - elev, line);
            }
            fill.setColor(0xFFF59E0B);
            for (int i = Math.max(0, outline.size() - 180); i < outline.size(); i++) {
                Pt a = outline.get(i); canvas.drawCircle(sx(a.x, viewCX, iso), sy(a.y, viewCY, iso) - elev, 1.6f * density, fill);
            }
        }
        // 小车位姿（手动对齐模式显示可拖动起点）
        float rx = alignMode ? alignX : poseX, ry = alignMode ? alignY : poseY, rh = alignMode ? alignHeading : headingDeg;
        float rpx = sx(rx, viewCX, iso), rpy = sy(ry, viewCY, iso);
        double rr = Math.toRadians(rh); float ux = (float) Math.sin(rr), uy = (float) -Math.cos(rr); float vx = -uy, vy = ux;
        float len = (alignMode ? 20f : 15f) * density;
        robotPath.reset(); robotPath.moveTo(rpx + ux * len, rpy + uy * len);
        robotPath.lineTo(rpx - ux * len * 0.55f + vx * len * 0.6f, rpy - uy * len * 0.55f + vy * len * 0.6f);
        robotPath.lineTo(rpx - ux * len * 0.2f, rpy - uy * len * 0.2f);
        robotPath.lineTo(rpx - ux * len * 0.55f - vx * len * 0.6f, rpy - uy * len * 0.55f - vy * len * 0.6f);
        robotPath.close();
        fill.setColor(alignMode ? 0xFF10B981 : 0xFF2563EB); canvas.drawPath(robotPath, fill);
        line.setColor(0xFFFFFFFF); line.setStrokeWidth(1.5f * density); canvas.drawPath(robotPath, line);
        // 说明文字/比例尺
        text.setTextSize(10f * density);
        canvas.drawText(iso ? "2.5D 占用柱体（伪3D显示同一份2.5D网格）" : "2.5D 占用热力（蓝白=空闲 红=占用 琥珀=超声轮廓）",
                w / 2f, 16f * density, text);
        if (alignMode) canvas.drawText("对齐模式：单指拖动绿色小车起点 · 用下方 ±15° 按钮旋转朝向", w / 2f, h - 12f * density, text);
        else if (cells.isEmpty() && outline.isEmpty()) {
            text.setTextSize(13f * density); canvas.drawText("OCC 空白画布 · 选择右侧模式开始 T1 建图", w / 2f, h / 2f, text);
        }
    }

    /** 单调链凸包：输入为超声命中点，输出外边界顶点；近似缓解宽波束在方形拐角处向内圆弧化。 */
    private static List<Pt> convexHull(List<Pt> src) {
        if (src == null || src.size() < 3) return null;
        List<Pt> pts = new ArrayList<>(src);
        pts.sort((a, b) -> a.x != b.x ? Float.compare(a.x, b.x) : Float.compare(a.y, b.y));
        List<Pt> unique = new ArrayList<>();
        for (Pt p : pts) {
            if (unique.isEmpty()) unique.add(p);
            else {
                Pt q = unique.get(unique.size() - 1);
                if (Math.abs(p.x - q.x) > 0.01f || Math.abs(p.y - q.y) > 0.01f) unique.add(p);
            }
        }
        if (unique.size() < 3) return null;
        List<Pt> lower = new ArrayList<>();
        for (Pt p : unique) {
            while (lower.size() >= 2 && cross(lower.get(lower.size() - 2), lower.get(lower.size() - 1), p) <= 0f) lower.remove(lower.size() - 1);
            lower.add(p);
        }
        List<Pt> upper = new ArrayList<>();
        for (int i = unique.size() - 1; i >= 0; i--) {
            Pt p = unique.get(i);
            while (upper.size() >= 2 && cross(upper.get(upper.size() - 2), upper.get(upper.size() - 1), p) <= 0f) upper.remove(upper.size() - 1);
            upper.add(p);
        }
        lower.remove(lower.size() - 1); upper.remove(upper.size() - 1);
        lower.addAll(upper);
        return lower;
    }
    private static float cross(Pt o, Pt a, Pt b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    }

    @Override public boolean onTouchEvent(MotionEvent e) {
        scaler.onTouchEvent(e); gestures.onTouchEvent(e); return true;
    }

    public JSONObject exportJson(String name) throws JSONException {
        JSONObject o = new JSONObject();
        o.put("name", name); o.put("res", RES_CM); o.put("poseX", poseX); o.put("poseY", poseY); o.put("heading", headingDeg);
        JSONArray arr = new JSONArray();
        for (Map.Entry<Long, Cell> e : cells.entrySet()) {
            Cell c = e.getValue(); if (Math.abs(c.logOdds) < 0.05f) continue;
            long k = e.getKey();
            JSONArray a = new JSONArray(); a.put((int) (k >> 32)); a.put((int) k);
            a.put(Math.round(c.logOdds * 100f) / 100.0); a.put(Math.round(c.rangeCm * 10f) / 10.0);
            arr.put(a);
        }
        o.put("cells", arr);
        return o;
    }

    public void importJson(JSONObject o) throws JSONException {
        clearMap(); mapping = false;
        poseX = (float) o.optDouble("poseX", 0); poseY = (float) o.optDouble("poseY", 0); headingDeg = (float) o.optDouble("heading", 0);
        alignX = poseX; alignY = poseY; alignHeading = headingDeg;
        JSONArray arr = o.optJSONArray("cells");
        if (arr != null) for (int i = 0; i < arr.length(); i++) {
            JSONArray a = arr.getJSONArray(i);
            Cell c = cell(a.getInt(0), a.getInt(1));
            c.logOdds = (float) a.getDouble(2); c.rangeCm = (float) a.getDouble(3);
        }
        invalidate();
    }
}
