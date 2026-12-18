package com.zy10a.carremote;

import org.json.JSONException;
import org.json.JSONObject;

/** 解析 docs/蓝牙数据协议.md 定义的 JSON 遥测帧。 */
public class Telemetry {

    public String raw;
    public String time = "--:--:--.---";
    public String mode = "-";
    public String cmd = "-";
    public int speed;
    /** 固件当前手动速度设定值 V0~V100（掉电保存，独立于自动/循迹速度）；旧固件无此字段时为 -1。 */
    public int manualSpeed = -1;
    /** 固件自动模式速度设定 W20~W100；旧固件无此字段时为 -1。 */
    public int autoSpeed = -1;
    public float distance = -1f;
    public boolean obstacleLeft;
    public boolean obstacleRight;
    public int angle;
    public String dir = "-";
    public boolean light;
    public int adc;
    public int autoScope = -1;
    public boolean isPeriod;
    public boolean isEvent;
    public String event = "";
    public String side = "";
    public int deg;
    public float cm = -1f;
    public int batteryLevel = -1;
    public float batteryVolt = -1f;

    public static Telemetry parse(String line) {
        try {
            JSONObject j = new JSONObject(line);
            Telemetry t = new Telemetry();
            t.raw = line;
            if (j.has("t")) t.time = j.getString("t");
            if (j.has("mode")) t.mode = j.getString("mode");
            if (j.has("cmd")) t.cmd = j.getString("cmd");
            if (j.has("spd")) { t.speed = j.getInt("spd"); t.isPeriod = true; }
            if (j.has("vset")) t.manualSpeed = j.getInt("vset");
            if (j.has("aset")) t.autoSpeed = j.getInt("aset");
            if (j.has("dist")) t.distance = (float) j.getDouble("dist");
            if (j.has("oL")) t.obstacleLeft = j.getInt("oL") == 1;
            if (j.has("oR")) t.obstacleRight = j.getInt("oR") == 1;
            if (j.has("ang")) t.angle = j.getInt("ang");
            if (j.has("dir")) t.dir = j.getString("dir");
            if (j.has("light")) t.light = j.getInt("light") == 1;
            if (j.has("adc")) t.adc = j.getInt("adc");
            if (j.has("auto")) t.autoScope = j.getInt("auto");
            if (j.has("e")) {
                t.isEvent = true;
                t.event = j.getString("e");
                if (j.has("side")) t.side = j.getString("side");
                if (j.has("dir")) t.dir = j.getString("dir");
                if (j.has("deg")) t.deg = j.getInt("deg");
                if (j.has("cm")) t.cm = (float) j.getDouble("cm");
                if (j.has("level")) t.batteryLevel = j.getInt("level");
                if (j.has("volt")) t.batteryVolt = (float) j.getDouble("volt");
            }
            return t;
        } catch (JSONException e) {
            return null;
        }
    }

    public static String modeText(String mode) {
        if (mode == null || mode.isEmpty()) return "未知";
        switch (mode) {
            case "I": return "待机";
            case "A": return "自动避障";
            case "M": return "手动控制";
            case "S": return "已停车";
            default: return mode;
        }
    }

    public static String cmdText(String cmd) {
        if (cmd == null || cmd.isEmpty()) return "无";
        switch (cmd) {
            case "F": return "前进";
            case "B": return "后退";
            case "L": return "左转";
            case "R": return "右转";
            case "X": return "原地左旋";
            case "Y": return "原地右旋";
            case "S": return "刹车";
            default: return "无";
        }
    }

    public static String eventText(String event) {
        if (event == null) return "";
        switch (event) {
            case "HELLO": return "链路握手";
            case "OBST": return "发现障碍";
            case "CLEAR": return "障碍解除";
            case "TURN": return "转弯结束";
            case "BATT": return "电量应答";
            case "DIST": return "距离应答";
            case "LINK": return "链路就绪";
            default: return event;
        }
    }

    /** 电量档位：2 高 / 1 中 / 0 低 / 3 未接电池检测。 */
    public static String batteryLevelText(int level) {
        switch (level) {
            case 2: return "电量高";
            case 1: return "电量中";
            case 0: return "电量低";
            case 3: return "未接电池检测";
            default: return "电量未知";
        }
    }
}
