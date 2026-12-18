package com.zy10a.carremote;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.content.ActivityNotFoundException;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.Message;
import android.speech.RecognizerIntent;
import android.view.Gravity;
import android.view.HapticFeedbackConstants;
import android.view.View;
import android.view.MotionEvent;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.WindowManager;
import android.widget.EditText;
import android.widget.ImageView;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.SeekBar;
import android.widget.Switch;
import android.widget.TextView;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.nio.charset.StandardCharsets;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Pattern;

/**
 * 蓝白简洁版 UI（客户改版）：自动模式 / 手动遥控 / 运行数据 / 设置。
 *
 * <p>界面、配色、布局和功能形态沿用客户版本；底层蓝牙、遥测、状态安全全部使用本仓库的可靠实现，
 * 并适配当前固件的新语义：</p>
 * <ul>
 *   <li>待机可用底部「启动」/切换模式自动范围软件启动（G/G1，等同按 PA15）；mode=I/S 时动作命令仍拒收，APP 同步锁定摇杆/语音动作。</li>
 *   <li>Vnn 只调速不接管。APP 每次从静止起步先发 V档位 再发方向；换档时重发当前动作。</li>
 *   <li>按住摇杆 / 语音锁存期间，由 APP 每 100 ms 续发当前动作；松手立即发 S 并冗余一条 S。P 不续期固件失联计时。</li>
 *   <li>固件 2 秒无新动作自动刹停并保持 M；APP 切到数据/设置或退出前先发 S。</li>
 *   <li>1.5 秒没有周期遥测：停止续发、尝试发 S、锁定控制，恢复周期帧后自动解封。</li>
 * </ul>
 */
public class MainActivity extends Activity {

    private static final int REQ_BT = 101;
    private static final int REQ_VOICE = 102;

    private static final int PAGE_REMOTE = 0;
    private static final int PAGE_DATA = 1;
    private static final int PAGE_MAP = 2;
    private static final int PAGE_OCC = 3;
    private static final int MODE_AUTO = 0;
    private static final int MODE_MANUAL = 1;

    /** 手动速度百分比：0~100，默认 60%；语音加减速每次 10%。 */
    private static final int SPEED_DEFAULT = 40;
    private static final int SPEED_STEP = 10;
    private static final int VOICE_MOVE_SPEED = 40;
    private static final float VOICE_FULL_SPEED_CM_S = 40f;
    private static final float VOICE_MOVE_DISTANCE_CM = 50f;

    private static final int MAX_RAW_ASCII = 22;
    /** 低频看门狗+动作续发节拍：从 500ms 降到 100ms，即使首帧偶发丢失也能在 0.1s 内补发方向。 */
    private static final long HOUSEKEEPING_MS = 100;
    private static final long TELEMETRY_TIMEOUT_MS = 1500;
    private static final long PING_INTERVAL_MS = 2000;
    private static final long AUTO_MODE_GRACE_MS = 1000;
    private static final long START_CONFIRM_TIMEOUT_MS = 1800;
    private static final long STOP_CONFIRM_TIMEOUT_MS = 1200;
    private static final String MANUAL_HINT_DEFAULT = "推摇杆或点「语音」说话才动 · 松手停车";
    private static final Pattern TRACK_DEBUG_LINE = Pattern.compile("^L:[01],R:[01]$");
    private static final int DEBUG_LOG_MAX_CHARS = 4000;
    /** 建图航位推算：无编码器/陀螺仪，按固件估算速度/转角积分，只保证轨迹形状近似。 */
    private static final float MAP_CM_PER_SEC_AT_100 = 38.0f;
    private static final float MAP_PIVOT_DEG_PER_MS = 0.09f;
    private static final float MAP_SPIN_DEG_PER_MS = 0.18f;
    private static final int MAP_HISTORY_LIMIT = 10;

    private static final int COLOR_RED = 0xFFEF4444;
    private static final int COLOR_GREEN = 0xFF10B981;
    private static final int COLOR_GREEN_TEXT = 0xFF0E9F6E;
    private static final int COLOR_AMBER = 0xFFF59E0B;
    private static final int COLOR_AMBER_TEXT = 0xFFB45309;
    private static final int COLOR_BLUE = 0xFF2563EB;
    private static final int COLOR_MUTED = 0xFF6B7C93;
    private static final int COLOR_SUB = 0xFF93A3B8;

    // 遥控页
    private TextView tvDevName, tvDevState, tvAutoState, tvAutoPill, tvAutoSub, tvAutoDist,
            tvAutoAction, tvAutoObstacle, tvAutoAngle, tvAutoHint, tvSafePill, tvDist,
            tvObstacle, tvLight, tvAdc, tvJoyState, tvManualHint,
            tvAutoSafePill, tvAutoLight, tvAutoAdc;
    private SeekBar seekSpeed;
    private TextView tvSpeedPercent;
    private View connDot, btnConnect, btnSettings, segAuto, segManual, autoScroll, manualBody,
            optT2, optT1, optT0, radioT2, radioT1, radioT0, btnStart, btnStop, btnVoice, btnMeasure,
            btnLight, tabRemote, tabData;
    private ImageView imgTabRemote, imgTabData;
    private TextView tvTabRemote, tvTabData;
    private DistanceScaleView distanceScale, distanceScaleAuto;

    // 数据页
    private TextView tvChartDist, tvChartSafe, tvChartPeak, tvDataMode, tvDataCmd, tvDataSpd,
            tvDataAngle, tvDataAdc, tvDataLight, tvDataAuto, tvDataTime, tvFrame,
            tvEventEmpty, tvBannerText;
    private View pageRemote, pageData, pageSettings, btnPause, dataBanner, btnBackToRemote;
    private View pageMap, btnMapping, btnMapHistory;
    private TrackMapView mapView;
    private TextView tvMapMeta;
    private View tabMap;
    private ImageView imgTabMap;
    private TextView tvTabMap;
    private View pageOcc;
    private TextView tvOccMeta, btnOccStart, btnOccMode, btnOccSave, btnOccAlign, btnOccRotL, btnOccRotR, btnOccHistory;
    private OccMapView occView;
    private DistanceChartView chart;
    private LinearLayout eventList;

    // 设置页
    private View btnBack, btnDone, btnSetDisconnect, rowTerminal, rowAt, rowProtocol;
    private TextView tvSetDevName, tvSetDevState, tvSensValue;
    private SeekBar seekSens;
    private Switch swKeepOn, swHaptics;
    private Switch swDebug;
    private View setDot;

    // 支撑层
    private final BluetoothService bt = new BluetoothService();
    private BluetoothAdapter btAdapter;
    private final Map<String, BluetoothDevice> devices = new LinkedHashMap<>();
    private SharedPreferences prefs;

    private int page = PAGE_REMOTE;
    private int uiMode = MODE_AUTO;
    private int scope = 2;
    private int speed = SPEED_DEFAULT;
    private long lastSpeedTxMs = 0L;
    private boolean speedDragging = false;
    private long speedEditUntilMs = 0L;
    private boolean voicePulseActive = false;
    private char voicePulseCmd = 0;
    private final Runnable voicePulseStop = new Runnable() {
        @Override public void run() {
            if (!voicePulseActive) return;
            char cmd = voicePulseCmd;
            voicePulseActive = false;
            if (currentMotion == cmd) {
                resetLocalInput(true);
                sendCommand("S", true);
                sendCommand("V" + speed, false); // 恢复用户手动速度，语音临时40%不写回
                updateJoyState('S');
                showManualHint("语音限距完成：约 50 cm 后已自动停车", 2200);
                toast("语音前后退：已行驶约 50 cm，自动停车");
            } else {
                sendCommand("V" + speed, false);
            }
        }
    };
    private float deadzone = 0.28f;
    private boolean chartPaused = false;
    private boolean scanning = false;
    private boolean receiverRegistered = false;
    private String deviceName = "";

    // 仅主线程读写的链路/整车状态
    private boolean connecting = false;
    private boolean connected = false;
    private boolean telemetryStale = false;
    private boolean carRunning = false;
    private boolean manualMode = false;
    private String lastFwMode = "";
    private long lastTelemetryMs = 0L;
    private long lastPingMs = 0L;
    private long lastDriveSendMs = 0L;
    private boolean lightOn = false;
    /** 循迹调试模式：固件停发普通 JSON，每 50 ms 发 L:n,R:n；串口监视器只显示该数据流。 */
    private boolean debugMode = false;
    private boolean syncingDebug = false;
    private long debugEnableAt = 0L;
    private long debugAckIgnoreUntil = 0L;
    private long lastDebugRxMs = 0L;

    /** APP 认为固件正在执行、需要续发的动作；松手/停止/切页后必须回到 S。 */
    private char currentMotion = 'S';
    private long lastRejectToastMs = 0L;
    private long lastInactiveWarnMs = 0L;
    private long hintTempUntil = 0L;
    private String lastSentCommand = "";
    private long startPendingSince = 0L;
    private long stopPendingSince = 0L;
    /** G/G1 发出后长时间仍收到待机或直接收到 ERR：提示检查固件版本/烧录。 */
    private boolean startUnconfirmed = false;
    private Runnable hintResetRunnable;

    private final List<EventItem> events = new ArrayList<>();
    private final StringBuilder terminal = new StringBuilder();
    private final StringBuilder debugTerminal = new StringBuilder();
    // ---------------- 二维轨迹建图 ----------------
    private final List<TrackMapView.Pt> activeMapPoints = new ArrayList<>();
    private final List<SavedMap> savedMaps = new ArrayList<>();
    private boolean mappingActive = false;
    private boolean mappingStarted = false;
    private long mappingLastMs = 0L;
    private float mapPoseX = 0f, mapPoseY = 0f, mapHeadingDeg = 0f, mapDistanceCm = 0f;
    // ---------------- 手机端 OCC 2.5D ----------------
    private boolean occActive = false;
    private boolean occResumeArmed = false;
    private long occEnableAt = 0L, occAckIgnoreUntil = 0L;
    private static final int OCC_ROTATE_SPEED = 40;
    /** 实测：V40+Y 约30°/s（旧模型估算72°/s导致只转约150°就误判360°）。100%档标定0.075°/ms，40%档0.03°/ms，360°约12秒。 */
    private static final float OCC_SPIN_DEG_PER_MS = 0.075f;
    /** 0空闲 1等待G1进入运行 2原地旋转扫描轮廓 3轮廓完成等待继续T1 4T1行驶建图 */
    private int occPhase = 0;
    private long occPrevFrameMs = -1L;
    private float occSweepDeg = 0f;
    private final Runnable occBeginSpin = new Runnable() {
        @Override public void run() {
            if (occPhase != 1 || !occActive) return;
            sendCommand("V" + OCC_ROTATE_SPEED, true);
            if (!sendCommand("Y", true)) { finishOccMapping(true); return; }
            occView.setContourHull(true);
            occPhase = 2; occSweepDeg = 0f; occPrevFrameMs = -1L;
            tvOccMeta.setText("0° / 360° · 原地旋转扫描轮廓中（实测标定约30°/s，一圈约12秒）…");
            btnOccStart.setText("停止扫描并保存");
        }
    };
    private final List<JSONObject> occSaved = new ArrayList<>();
    private TextView dlgTerminalView;
    private ScrollView dlgTerminalScroll;
    private final SimpleDateFormat clock = new SimpleDateFormat("HH:mm:ss", Locale.US);

    private final Handler mainHandler = new Handler(Looper.getMainLooper()) {
        @Override
        public void handleMessage(Message msg) {
            switch (msg.what) {
                case BluetoothService.MSG_CONNECTED:
                    connecting = false;
                    connected = true;
                    telemetryStale = false;
                    lastTelemetryMs = System.currentTimeMillis();
                    lastPingMs = 0L;
                    manualMode = false;
                    carRunning = false;
                    lastFwMode = "";
                    startPendingSince = 0L;
                    startUnconfirmed = false;
                    stopPendingSince = 0L;
                    resetLocalInput(true);
                    refreshConnUi();
                    updateManualHint();
                    appendTerminal("[LINK] 蓝牙串口已连接");
                    addEvent(nowClock(), "链路已连接", COLOR_GREEN);
                    startHousekeeping();
                    // 每次重连先退出可能残留的 OCC 原始流/循迹调试流，确保恢复普通 JSON（含 dist 距离）遥测。
                    // 之前若 APP 在 OCC/调试中异常退出，固件可能仍停在 N1/K1，只发 O,.. 或 L:n,R:n，导致距离一直不显示。
                    sendCommand("N0", false);
                    sendCommand("K0", false);
                    prefs.edit().putBoolean("track_debug_dirty", false).apply();
                    // 若上次调试模式/进程异常退出时没来得及发 K0，新连接先恢复固件普通遥测。
                    if (prefs.getBoolean("track_debug_dirty", false)) {
                        if (sendCommand("K0", false)) {
                            prefs.edit().putBoolean("track_debug_dirty", false).apply();
                        }
                    }
                    // 握手只同步自动范围；T 不进入手动，待机也允许。
                    sendCommand("T" + scope, true);
                    // 同步手动按键默认低速：升级后旧固件保存的60%会被降为40%。
                    sendCommand("V" + speed, true);
                    speedEditUntilMs = System.currentTimeMillis() + 800L;
                    break;
                case BluetoothService.MSG_DISCONNECTED: {
                    boolean hadLink = connected || connecting;
                    if (mappingActive) finishMapping(false);
                    if (occActive) finishOccMapping(false);
                    if (debugMode) {
                        debugMode = false;
                        setDebugSwitchSilently(false);
                        debugTerminal.setLength(0);
                    }
                    connecting = false;
                    connected = false;
                    telemetryStale = false;
                    carRunning = false;
                    manualMode = false;
                    lastFwMode = "";
                    startPendingSince = 0L;
                    startUnconfirmed = false;
                    stopPendingSince = 0L;
                    stopHousekeeping();
                    resetLocalInput(true);
                    if (hadLink) {
                        appendTerminal("[LINK] 蓝牙串口已断开");
                        addEvent(nowClock(), "链路已断开", COLOR_RED);
                    }
                    resetLiveData();
                    refreshConnUi();
                    updateManualHint();
                    break;
                }
                case BluetoothService.MSG_LINE:
                    onSerialLine(msg.getData().getString(BluetoothService.KEY_LINE));
                    break;
                case BluetoothService.MSG_ERROR: {
                    String err = msg.getData().getString(BluetoothService.KEY_ERROR);
                    appendTerminal("[ERR] " + err);
                    toast("蓝牙错误：" + err);
                    refreshConnUi();
                    break;
                }
                default:
                    break;
            }
        }
    };

    /**
     * 100 ms 节拍：续发按住中的动作、低频 P 探测、遥测看门狗。
     * 只有遥控页可见（且设置覆盖层未打开）才允许续发动作。
     */
    private final Runnable housekeeping = new Runnable() {
        @Override
        public void run() {
            long now = System.currentTimeMillis();
            if (connected && bt.isConnected()) {
                boolean remoteActive = isRemoteActive();
                if (!telemetryStale) {
                    if (currentMotion != 'S' && remoteActive) {
                        try {
                            bt.write(String.valueOf(currentMotion));
                        } catch (Exception e) {
                            bt.disconnect();
                        }
                    } else if (currentMotion != 'S') {
                        // 防御：离开遥控页后绝不再续发；主动补一帧 S。
                        try { bt.write("S"); } catch (Exception ignored) { }
                        resetLocalInput(true);
                    } else if (manualMode && remoteActive && now - lastPingMs >= PING_INTERVAL_MS) {
                        lastPingMs = now;
                        try {
                            bt.write("P"); // 仅探测链路；固件不把它当运动命令续期
                        } catch (Exception e) {
                            bt.disconnect();
                        }
                    }
                }

                if (!debugMode && !occActive && !telemetryStale && lastTelemetryMs > 0L
                        && now - lastTelemetryMs > TELEMETRY_TIMEOUT_MS) {
                    handleTelemetryTimeout();
                }
                if (startPendingSince > 0L && !carRunning
                        && now - startPendingSince > START_CONFIRM_TIMEOUT_MS) {
                    handleStartNotConfirmed("小车仍在上报待机（未进入 A/M），G/G1 未被旧固件执行");
                }
                if (stopPendingSince > 0L
                        && now - stopPendingSince > STOP_CONFIRM_TIMEOUT_MS) {
                    stopPendingSince = 0L;
                    String msg = "停止未生效：小车仍在运行。请确认已烧录支持 H 的最新固件；可先点红色「停车」S 或按 PA15。";
                    appendTerminal("[WARN] " + msg);
                    addEvent(nowClock(), "停止未生效 · 请检查固件版本", COLOR_RED);
                    toast(msg);
                    updateStartButton();
                    updateManualHint();
                }
            }
            mainHandler.postDelayed(this, HOUSEKEEPING_MS);
        }
    };

    private final BroadcastReceiver foundReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context context, Intent intent) {
            if (BluetoothDevice.ACTION_FOUND.equals(intent.getAction())) {
                BluetoothDevice d;
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                    d = intent.getParcelableExtra(BluetoothDevice.EXTRA_DEVICE, BluetoothDevice.class);
                } else {
                    d = intent.getParcelableExtra(BluetoothDevice.EXTRA_DEVICE);
                }
                if (d != null) devices.put(d.getAddress(), d);
            }
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);
        setupWindowInsets();

        prefs = getSharedPreferences("car_remote", MODE_PRIVATE);
        btAdapter = BluetoothAdapter.getDefaultAdapter();

        bindViews();
        restorePrefs();
        setupListeners();
        registerFoundReceiver();

        applyModeUiVisual(MODE_AUTO);
        setScope(scope, false);
        resetLiveData();
        loadSavedMaps();
        loadOccMaps();
        updateMapIdleUi();
        refreshConnUi();
        appendTerminal("[INFO] 固件串口 9600 8N1；先在系统蓝牙配对 JDY-31 / HC-05，再点连接。" +
                " 连接后可点底部「启动」，切换模式/自动范围也会自动启动，也可按车上 PA15。");

        if (!hasPermissions()) requestPermissions();
    }

    private void setupWindowInsets() {
        if (Build.VERSION.SDK_INT >= 30) {
            getWindow().setDecorFitsSystemWindows(false);
        } else {
            getWindow().getDecorView().setSystemUiVisibility(
                    View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                            | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                            | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION);
        }
        final View root = findViewById(R.id.root);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            int top;
            int bottom;
            if (Build.VERSION.SDK_INT >= 30) {
                android.graphics.Insets i = insets30(insets);
                top = i.top;
                bottom = i.bottom;
            } else {
                top = insets.getSystemWindowInsetTop();
                bottom = insets.getSystemWindowInsetBottom();
            }
            v.setPadding(0, top, 0, bottom);
            return insets;
        });
        if (Build.VERSION.SDK_INT >= 30) {
            WindowInsetsController c = getWindow().getInsetsController();
            if (c != null) {
                int mask = WindowInsetsController.APPEARANCE_LIGHT_STATUS_BARS
                        | WindowInsetsController.APPEARANCE_LIGHT_NAVIGATION_BARS;
                c.setSystemBarsAppearance(mask, mask);
            }
        }
        root.requestApplyInsets();
    }

    @android.annotation.TargetApi(30)
    private static android.graphics.Insets insets30(WindowInsets insets) {
        return insets.getInsets(WindowInsets.Type.systemBars() | WindowInsets.Type.displayCutout());
    }

    private void bindViews() {
        tvDevName = findViewById(R.id.tvDevName);
        tvDevState = findViewById(R.id.tvDevState);
        tvAutoState = findViewById(R.id.tvAutoState);
        tvAutoPill = findViewById(R.id.tvAutoPill);
        tvAutoSub = findViewById(R.id.tvAutoSub);
        tvAutoDist = findViewById(R.id.tvAutoDist);
        tvAutoSafePill = findViewById(R.id.tvAutoSafePill);
        distanceScaleAuto = findViewById(R.id.distanceScaleAuto);
        tvAutoLight = findViewById(R.id.tvAutoLight);
        tvAutoAdc = findViewById(R.id.tvAutoAdc);
        tvAutoAction = findViewById(R.id.tvAutoAction);
        tvAutoObstacle = findViewById(R.id.tvAutoObstacle);
        tvAutoAngle = findViewById(R.id.tvAutoAngle);
        tvAutoHint = findViewById(R.id.tvAutoHint);
        tvSafePill = findViewById(R.id.tvSafePill);
        tvDist = findViewById(R.id.tvDist);
        tvObstacle = findViewById(R.id.tvObstacle);
        tvLight = findViewById(R.id.tvLight);
        tvAdc = findViewById(R.id.tvAdc);
        tvJoyState = findViewById(R.id.tvJoyState);
        tvManualHint = findViewById(R.id.tvManualHint);
        seekSpeed = findViewById(R.id.seekSpeed);
        tvSpeedPercent = findViewById(R.id.tvSpeedPercent);

        connDot = findViewById(R.id.connDot);
        btnConnect = findViewById(R.id.btnConnect);
        btnSettings = findViewById(R.id.btnSettings);
        segAuto = findViewById(R.id.segAuto);
        segManual = findViewById(R.id.segManual);
        autoScroll = findViewById(R.id.autoScroll);
        manualBody = findViewById(R.id.manualBody);
        optT2 = findViewById(R.id.optT2);
        optT1 = findViewById(R.id.optT1);
        optT0 = findViewById(R.id.optT0);
        radioT2 = findViewById(R.id.radioT2);
        radioT1 = findViewById(R.id.radioT1);
        radioT0 = findViewById(R.id.radioT0);
        btnStart = findViewById(R.id.btnStart);
        btnStop = findViewById(R.id.btnStop);
        btnVoice = findViewById(R.id.btnVoice);
        btnMeasure = findViewById(R.id.btnMeasure);
        btnLight = findViewById(R.id.btnLight);
        pageRemote = findViewById(R.id.pageRemote);
        pageData = findViewById(R.id.pageData);
        pageMap = findViewById(R.id.pageMap);
        pageSettings = findViewById(R.id.pageSettings);
        btnMapping = findViewById(R.id.btnMapping);
        btnMapHistory = findViewById(R.id.btnMapHistory);
        mapView = findViewById(R.id.mapView);
        tvMapMeta = findViewById(R.id.tvMapMeta);
        tabMap = findViewById(R.id.tabMap);
        imgTabMap = findViewById(R.id.imgTabMap);
        tvTabMap = findViewById(R.id.tvTabMap);
        pageOcc = findViewById(R.id.pageOcc);
        tvOccMeta = findViewById(R.id.tvOccMeta);
        btnOccStart = findViewById(R.id.btnOccStart);
        btnOccMode = findViewById(R.id.btnOccMode);
        btnOccSave = findViewById(R.id.btnOccSave);
        btnOccAlign = findViewById(R.id.btnOccAlign);
        btnOccRotL = findViewById(R.id.btnOccRotL);
        btnOccRotR = findViewById(R.id.btnOccRotR);
        btnOccHistory = findViewById(R.id.btnOccHistory);
        occView = findViewById(R.id.occView);

        tabRemote = findViewById(R.id.tabRemote);
        tabData = findViewById(R.id.tabData);
        imgTabRemote = findViewById(R.id.imgTabRemote);
        imgTabData = findViewById(R.id.imgTabData);
        tvTabRemote = findViewById(R.id.tvTabRemote);
        tvTabData = findViewById(R.id.tvTabData);

        distanceScale = findViewById(R.id.distanceScale);
        setupDriveButtons();

        tvChartDist = findViewById(R.id.tvChartDist);
        tvChartSafe = findViewById(R.id.tvChartSafe);
        tvChartPeak = findViewById(R.id.tvChartPeak);
        tvDataMode = findViewById(R.id.tvDataMode);
        tvDataCmd = findViewById(R.id.tvDataCmd);
        tvDataSpd = findViewById(R.id.tvDataSpd);
        tvDataAngle = findViewById(R.id.tvDataAngle);
        tvDataAdc = findViewById(R.id.tvDataAdc);
        tvDataLight = findViewById(R.id.tvDataLight);
        tvDataAuto = findViewById(R.id.tvDataAuto);
        tvDataTime = findViewById(R.id.tvDataTime);
        tvFrame = findViewById(R.id.tvFrame);
        tvEventEmpty = findViewById(R.id.tvEventEmpty);
        tvBannerText = findViewById(R.id.tvBannerText);
        btnPause = findViewById(R.id.btnPause);
        dataBanner = findViewById(R.id.dataBanner);
        btnBackToRemote = findViewById(R.id.btnBackToRemote);
        chart = findViewById(R.id.chart);
        eventList = findViewById(R.id.eventList);

        btnBack = findViewById(R.id.btnBack);
        btnDone = findViewById(R.id.btnDone);
        btnSetDisconnect = findViewById(R.id.btnSetDisconnect);
        rowTerminal = findViewById(R.id.rowTerminal);
        rowAt = findViewById(R.id.rowAt);
        rowProtocol = findViewById(R.id.rowProtocol);
        tvSetDevName = findViewById(R.id.tvSetDevName);
        tvSetDevState = findViewById(R.id.tvSetDevState);
        tvSensValue = findViewById(R.id.tvSensValue);
        seekSens = findViewById(R.id.seekSens);
        swKeepOn = findViewById(R.id.swKeepOn);
        swHaptics = findViewById(R.id.swHaptics);
        swDebug = findViewById(R.id.swDebug);
        setDot = findViewById(R.id.setDot);
    }

    private void restorePrefs() {
        scope = prefs.contains("auto_scope") ? prefs.getInt("auto_scope", 2)
                : prefs.getInt("auto_scope_index", 2);
        if (scope < 1 || scope > 2) scope = 2;
        speed = clampSpeed(prefs.getInt("speed", SPEED_DEFAULT));
        // v3.9：手动控制改为低速方向按键；首次升级把旧的60%+手动速度降为不滑的40%。
        if (!prefs.getBoolean("manual_button_speed40", false)) {
            if (speed > 40) speed = 40;
            prefs.edit().putInt("speed", speed).putBoolean("manual_button_speed40", true).apply();
        }
        seekSpeed.setProgress(speed);
        int sens = Math.max(0, Math.min(100, prefs.getInt("sens", 55)));
        seekSens.setProgress(sens);
        applySensitivity(sens);
        boolean keepOn = prefs.getBoolean("keep_on", true);
        swKeepOn.setChecked(keepOn);
        applyKeepScreenOn(keepOn);
        boolean haptics = prefs.getBoolean("haptics", true);
        swHaptics.setChecked(haptics);
        applySpeedUi();
    }

    private void setupListeners() {
        btnSettings.setOnClickListener(v -> openSettings());
        btnBack.setOnClickListener(v -> closeSettings());
        btnDone.setOnClickListener(v -> closeSettings());

        btnConnect.setOnClickListener(v -> {
            if (connecting || connected) {
                safeDisconnect(true);
                return;
            }
            if (!hasPermissions()) {
                requestPermissions();
                return;
            }
            if (btAdapter == null) {
                toast("本机没有蓝牙模块");
                return;
            }
            if (!btAdapter.isEnabled()) {
                toast("请先打开手机蓝牙");
                return;
            }
            showDeviceDialog();
        });
        btnSetDisconnect.setOnClickListener(v -> {
            if (connecting || connected) safeDisconnect(true);
            else toast("当前未连接");
        });

        segAuto.setOnClickListener(v -> selectModeTab(MODE_AUTO));
        segManual.setOnClickListener(v -> selectModeTab(MODE_MANUAL));
        optT0.setOnClickListener(v -> onRangeClick(0));
        optT1.setOnClickListener(v -> onRangeClick(1));
        optT2.setOnClickListener(v -> onRangeClick(2));

        btnStart.setOnClickListener(v -> startCarFromUi());
        btnStop.setOnClickListener(v -> stopToManualPage());
        btnVoice.setOnClickListener(v -> startVoiceInput());
        btnMeasure.setOnClickListener(v -> {
            if (!connected) {
                toast("请先连接蓝牙串口");
                return;
            }
            if (sendCommand("D", true)) toast("测距中…");
        });

        tabRemote.setOnClickListener(v -> setPage(PAGE_REMOTE));
        // 底部只有一个“地图功能”入口；重复点当前地图页不打断正在进行的建图/手动驾驶。
        tabMap.setOnClickListener(v -> {
            if (page != PAGE_MAP && page != PAGE_OCC) setPage(PAGE_MAP);
        });
        findViewById(R.id.btnMapTrackSel).setOnClickListener(v -> { if (page != PAGE_MAP) setPage(PAGE_MAP); });
        findViewById(R.id.btnMapOccSel).setOnClickListener(v -> { if (page != PAGE_OCC) setPage(PAGE_OCC); });
        findViewById(R.id.btnOccTrackSel).setOnClickListener(v -> { if (page != PAGE_MAP) setPage(PAGE_MAP); });
        findViewById(R.id.btnOccOccSel).setOnClickListener(v -> { if (page != PAGE_OCC) setPage(PAGE_OCC); });
        tabData.setOnClickListener(v -> setPage(PAGE_DATA));
        btnBackToRemote.setOnClickListener(v -> setPage(PAGE_REMOTE));
        btnMapping.setOnClickListener(v -> onMappingButton());
        btnMapHistory.setOnClickListener(v -> showMapHistory());
        occView.setAlignListener((x, y, h) -> tvOccMeta.setText(String.format(Locale.US,
                "对齐起点：X=%.1f cm  Y=%.1f cm  朝向=%.0f° · 拖动小车+旋转后点开始", x, y, h)));
        btnOccStart.setOnClickListener(v -> onOccStartButton());
        btnOccMode.setOnClickListener(v -> {
            occView.setRenderMode(1 - occView.getRenderMode());
            btnOccMode.setText(occView.getRenderMode() == 1 ? "显示：2.5D" : "显示：热力");
        });
        btnOccSave.setOnClickListener(v -> {
            if (occActive) finishOccMapping(true);
            else saveCurrentOcc();
        });
        btnOccAlign.setOnClickListener(v -> toggleOccAlign());
        btnOccRotL.setOnClickListener(v -> { if (occView.isAlignMode()) occView.rotateAlign(-15f); else toast("先点「对齐起点」"); });
        btnOccRotR.setOnClickListener(v -> { if (occView.isAlignMode()) occView.rotateAlign(15f); else toast("先点「对齐起点」"); });
        btnOccHistory.setOnClickListener(v -> showOccHistory());
        btnPause.setOnClickListener(v -> {
            chartPaused = !chartPaused;
            btnPause.setAlpha(chartPaused ? 0.45f : 1f);
            toast(chartPaused ? "已暂停刷新曲线" : "已恢复刷新曲线");
        });

        seekSens.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                applySensitivity(progress);
                if (fromUser) prefs.edit().putInt("sens", progress).apply();
            }
            @Override public void onStartTrackingTouch(SeekBar seekBar) { }
            @Override public void onStopTrackingTouch(SeekBar seekBar) { }
        });

        swKeepOn.setOnCheckedChangeListener((buttonView, isChecked) -> {
            prefs.edit().putBoolean("keep_on", isChecked).apply();
            applyKeepScreenOn(isChecked);
        });
        swHaptics.setOnCheckedChangeListener((buttonView, isChecked) ->
                prefs.edit().putBoolean("haptics", isChecked).apply());
        swDebug.setOnCheckedChangeListener((buttonView, isChecked) -> {
            if (syncingDebug) return;
            setDebugModeFromUser(isChecked);
        });

        rowTerminal.setOnClickListener(v -> showTerminalDialog());
        rowAt.setOnClickListener(v -> showModuleInfoDialog());
        rowProtocol.setOnClickListener(v -> showProtocolDialog());

        btnLight.setOnClickListener(v -> toggleLight());

        seekSpeed.setMax(100);
        seekSpeed.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar seekBar, int progress, boolean fromUser) {
                if (!fromUser) return;
                speedDragging = true;
                speedEditUntilMs = System.currentTimeMillis() + 400L;
                onUserSpeedChanged(progress, false);
            }
            @Override public void onStartTrackingTouch(SeekBar seekBar) {
                speedDragging = true;
                speedEditUntilMs = System.currentTimeMillis() + 400L;
            }
            @Override public void onStopTrackingTouch(SeekBar seekBar) {
                speedDragging = false;
                speedEditUntilMs = System.currentTimeMillis() + 500L;
                onUserSpeedChanged(seekBar.getProgress(), true);
            }
        });

        // 手动控制已改为方向按键（按下移动、松手停车），初始化见 setupDriveButtons。
    }

    // ========================= 页面 / 模式 =========================

    private boolean isRemoteActive() {
        return page == PAGE_REMOTE && pageSettings.getVisibility() != View.VISIBLE;
    }

    private void setPage(int p) {
        if ((p == PAGE_DATA || p == PAGE_MAP || p == PAGE_OCC) && currentMotion != 'S') {
            // 去数据/建图页前先刹停手动动作，且不再续发；回到遥控页也不会自动恢复旧动作。
            if (connected && bt.isConnected() && !telemetryStale) sendCommand("S", true);
            resetLocalInput(true);
        }
        page = p;
        pageRemote.setVisibility(p == PAGE_REMOTE ? View.VISIBLE : View.GONE);
        pageData.setVisibility(p == PAGE_DATA ? View.VISIBLE : View.GONE);
        pageMap.setVisibility(p == PAGE_MAP ? View.VISIBLE : View.GONE);
        pageOcc.setVisibility(p == PAGE_OCC ? View.VISIBLE : View.GONE);

        boolean data = p == PAGE_DATA;
        boolean map = p == PAGE_MAP;
        boolean occ = p == PAGE_OCC;
        boolean mapDestination = map || occ;
        imgTabRemote.setColorFilter(getColor(p == PAGE_REMOTE ? R.color.blue : R.color.sub));
        imgTabMap.setColorFilter(getColor(mapDestination ? R.color.blue : R.color.sub));
        imgTabData.setColorFilter(getColor(data ? R.color.blue : R.color.sub));
        tvTabRemote.setTextColor(getColor(p == PAGE_REMOTE ? R.color.blue : R.color.sub));
        tvTabMap.setTextColor(getColor(mapDestination ? R.color.blue : R.color.sub));
        tvTabData.setTextColor(getColor(data ? R.color.blue : R.color.sub));

        if (data) {
            tvBannerText.setText("手动遥控已暂停并刹停 · 返回遥控后继续");
            dataBanner.setVisibility(uiMode == MODE_MANUAL ? View.VISIBLE : View.GONE);
        } else {
            dataBanner.setVisibility(View.GONE);
            if (p == PAGE_REMOTE) updateManualHint();
        }
        if (map) mapView.invalidate();
        if (occ) occView.invalidate();
    }

    /** 用户点顶部页签：待机时按目标模式自动启动；运行中自动=交回自动，手动=先 S 刹停接管。 */
    private void selectModeTab(int target) {
        if (target == uiMode) return;
        boolean linkedFresh = connected && bt.isConnected() && !telemetryStale;
        if (target == MODE_AUTO) {
            boolean runningNow = linkedFresh && carRunning;
            if (currentMotion != 'S' && linkedFresh) sendCommand("S", true);
            resetLocalInput(true);
            applyModeUiVisual(MODE_AUTO);
            if (runningNow) {
                // 固件在手动（含刹停锁存）时用 A 明确交回自动；自动运行中重复 A 也无害。
                if (sendCommand("A", true)) manualMode = false;
            } else if (linkedFresh) {
                // 待机（I/S）：先确保范围，再发 G，固件走与 PA15 相同的启动路径，默认自动运行。
                if (sendCommand("T" + scope, true) && sendCommand("G", true)) {
                    markStartPending();
                    toast("已自动启动：自动运行 · " + scopeName(scope));
                }
            } else if (connected && telemetryStale) {
                toast("遥测超时，暂不自动启动；请检查小车供电和蓝牙链路");
            }
            updateManualHint();
        } else {
            boolean runningNow = linkedFresh && carRunning;
            boolean hadLocalMotion = currentMotion != 'S';
            resetLocalInput(true);
            applyModeUiVisual(MODE_MANUAL);
            if (!linkedFresh) {
                if (connected && telemetryStale) toast("遥测超时，暂不自动启动；请检查小车供电和蓝牙链路");
                updateManualHint();
                return;
            }
            if (!runningNow) {
                // G1 = 软件启动后直接进入“手动待命且已刹停”，不会先按自动范围行驶。
                if (sendCommand("G1", true)) {
                    markStartPending();
                    toast("已自动启动：手动待命（M）");
                    showManualHint("已自动启动：手动待命（M）· 推摇杆开始控制", 2200);
                }
            } else if ((!"M".equals(lastFwMode) || hadLocalMotion) && sendCommand("S", true)) {
                showManualHint("已发送 S 刹停并接管，推摇杆开始控制", 1800);
            } else {
                updateManualHint();
            }
        }
    }

    /**
     * 底部「启动」= 软件 PA15 切换：
     * 待机时按下 → 启动（自动页 G 自动运行；手动页 G1 手动待命并刹停）；
     * 已启动时再按一次 → 发 H，固件刹停并退出运行循环回到待机 I。
     */
    private void startCarFromUi() {
        if (!connected || !bt.isConnected()) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (stopPendingSince > 0L) {
            toast("正在停止程序，请稍候…");
            return;
        }
        if (occActive && carRunning && (occPhase == 4 || occPhase == 5)) {
            finishOccMapping(true);
            setPage(PAGE_OCC);
            return;
        }
        if (startPendingSince > 0L) {
            toast("正在启动，请稍候…");
            return;
        }
        if (carRunning) {
            resetLocalInput(true);
            if (sendCommand("H", true)) {
                stopPendingSince = System.currentTimeMillis();
                manualMode = false;
                updateJoyState('S');
                updateStartButton();
                updateManualHint();
                toast("已发送停止：刹车并退出运行，回到待机");
                showManualHint("已发送停止 H：正在刹停并退出运行回待机…", 1800);
            }
            return;
        }
        if (telemetryStale) {
            toast("遥测超时，暂不允许启动；请检查小车供电和蓝牙模块");
            return;
        }
        resetLocalInput(true);
        if (uiMode == MODE_MANUAL) {
            if (sendCommand("G1", true)) {
                markStartPending();
                toast("启动请求已发送：手动待命，推摇杆开始控制");
                showManualHint("启动请求已发送：手动待命（M）· 推摇杆开始控制", 2200);
            }
        } else if (sendCommand("G", true)) {
            markStartPending();
            toast("启动请求已发送：自动运行 · " + scopeName(scope));
        }
    }

    private void markStartPending() {
        startPendingSince = System.currentTimeMillis();
        startUnconfirmed = false;
        stopPendingSince = 0L;
        updateStartButton();
    }

    private void handleStartNotConfirmed(String why) {
        startPendingSince = 0L;
        startUnconfirmed = true;
        cancelPendingMapping();
        if (occActive) finishOccMapping(false);
        String msg = "启动未生效：" + why + "。请确认已烧录支持 G/G1 的最新固件（不能只更新 APP），" +
                "或先按一次车上 PA15 启动。";
        appendTerminal("[WARN] " + msg);
        addEvent(nowClock(), "启动未生效 · 请检查固件版本", COLOR_RED);
        toast(msg);
        updateStartButton();
        updateManualHint();
    }

    /** 纯视觉切换，不发任何蓝牙命令；不改变 uiMode 以外的安全状态。 */
    private void applyModeUiVisual(int m) {
        uiMode = m;
        boolean manual = m == MODE_MANUAL;
        segAuto.setBackgroundResource(manual ? 0 : R.drawable.bg_seg_selected);
        segManual.setBackgroundResource(manual ? R.drawable.bg_seg_selected : 0);
        ((TextView) segAuto).setTextColor(getColor(manual ? R.color.muted : R.color.blue));
        ((TextView) segManual).setTextColor(getColor(manual ? R.color.blue : R.color.muted));
        autoScroll.setVisibility(manual ? View.GONE : View.VISIBLE);
        manualBody.setVisibility(manual ? View.VISIBLE : View.GONE);
        updateJoyState('S');
    }

    private void stopToManualPage() {
        if (!connected) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (uiMode == MODE_AUTO) {
            // 自动模式下的红色「停车」：停止小车程序，但保持自动模式页面与自动范围，不跳手动。
            resetLocalInput(true);
            if (carRunning && sendCommand("H", true)) {
                stopPendingSince = System.currentTimeMillis();
                manualMode = false;
                carRunning = false;
                updateStartButton();
                updateManualHint();
                showManualHint("已发送自动停车 H：小车退出运行回待机，保持在自动模式页面", 2200);
                toast("自动模式已停车，保持在自动模式；点「启动」可重新自动运行");
            } else {
                // 已在待机则无需切手动，仅复位启动按钮显示。
                carRunning = false;
                updateStartButton();
                updateManualHint();
                showManualHint("小车已处于待机，保持在自动模式页面", 1800);
            }
            return;
        }
        boolean sent = sendCommand("S", true);
        resetLocalInput(true);
        if (page != PAGE_REMOTE) setPage(PAGE_REMOTE);
        updateJoyState('S');
        if (sent) showManualHint("已发送停车 S，松手/停止后不会自动恢复动作", 1800);
    }

    private void onRangeClick(int s) {
        if (!connected) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (telemetryStale) {
            toast("遥测超时，暂不允许切换自动模式；请检查小车供电和蓝牙链路");
            return;
        }
        if (s < 1) s = 2; // T0 仅避障已移除
        if (!sendCommand("T" + s, true)) return;
        setScope(s, false);
        boolean running = carRunning;
        resetLocalInput(true);
        if (uiMode != MODE_AUTO) applyModeUiVisual(MODE_AUTO);
        else updateJoyState('S');
        if (running) {
            // T 只改范围；正在手动时用 A 明确交回自动。先清本地续发状态，避免心跳把手动动作发回去。
            if (!"A".equals(lastFwMode) && sendCommand("A", true)) manualMode = false;
        } else {
            // 待机选范围：T 已先发出，再发 G 自动启动；固件启动后直接按新范围自动运行。
            if (!sendCommand("G", true)) return;
            markStartPending();
        }
        updateManualHint();
        if (running) {
            toast("自动范围：" + scopeName(s) + "，已切回自动");
        } else {
            toast("正在自动启动：" + scopeName(s) + " · 自动运行");
        }
    }

    private void setScope(int s, boolean send) {
        scope = Math.max(1, Math.min(2, s));
        prefs.edit().putInt("auto_scope", scope).apply();
        optT0.setBackgroundResource(R.drawable.bg_range_normal);
        optT1.setBackgroundResource(scope == 1 ? R.drawable.bg_range_selected : R.drawable.bg_range_normal);
        optT2.setBackgroundResource(scope == 2 ? R.drawable.bg_range_selected : R.drawable.bg_range_normal);
        radioT0.setBackgroundResource(R.drawable.bg_radio_off);
        radioT1.setBackgroundResource(scope == 1 ? R.drawable.bg_radio_on : R.drawable.bg_radio_off);
        radioT2.setBackgroundResource(scope == 2 ? R.drawable.bg_radio_on : R.drawable.bg_radio_off);
        tvAutoSub.setText(scopeName(scope) + " · 200 ms 回传");
        if (send) sendCommand("T" + scope, true);
    }

    private String scopeName(int s) {
        switch (s) {
            case 1: return "仅循迹";
            default: return "循迹 + 避障";
        }
    }

    // ========================= 设置页 =========================

    private void openSettings() {
        if (currentMotion != 'S') {
            if (connected && bt.isConnected() && !telemetryStale) sendCommand("S", true);
            resetLocalInput(true);
            updateJoyState('S');
        }
        syncSettingsUi();
        pageSettings.setVisibility(View.VISIBLE);
    }

    private void closeSettings() {
        pageSettings.setVisibility(View.GONE);
        updateManualHint();
    }

    private void syncSettingsUi() {
        boolean on = connected;
        tvSetDevName.setText(on && !deviceName.isEmpty() ? deviceName : "未连接");
        tvSetDevState.setText(connecting ? "正在连接…"
                : on ? (telemetryStale ? "遥测超时 · 请检查小车供电/模块" : "已连接 · 9600 8N1")
                : "先在系统蓝牙里配对");
        tvSetDevState.setTextColor(telemetryStale && on ? COLOR_RED : getColor(R.color.sub));
        setDot.setBackgroundResource(on && !telemetryStale ? R.drawable.bg_dot_green : R.drawable.bg_dot_gray);
        btnSetDisconnect.setAlpha((on || connecting) ? 1f : 0.4f);
        swKeepOn.setChecked(prefs.getBoolean("keep_on", true));
        swHaptics.setChecked(prefs.getBoolean("haptics", true));
        int sens = Math.max(0, Math.min(100, prefs.getInt("sens", 55)));
        seekSens.setProgress(sens);
        applySensitivity(sens);
    }

    private void applySpeedUi() {
        speed = clampSpeed(speed);
        if (tvSpeedPercent != null) tvSpeedPercent.setText(speed + "%");
        if (seekSpeed != null && seekSpeed.getProgress() != speed) seekSpeed.setProgress(speed);
    }

    /** 拖动百分比滑杆：界面上立即显示百分比；蓝牙发送按 80 ms 节流，松手强制发最终值。 */
    private void onUserSpeedChanged(int progress, boolean finished) {
        speed = clampSpeed(progress);
        if (tvSpeedPercent != null) tvSpeedPercent.setText(speed + "%");
        prefs.edit().putInt("speed", speed).apply();
        if (!connected || !bt.isConnected() || telemetryStale) return;
        long now = System.currentTimeMillis();
        if (!finished && now - lastSpeedTxMs < 80) return;
        lastSpeedTxMs = now;
        transmitSpeed(finished);
    }

    /** 固件 Vnn 只改速度系数；若正在手动行驶，立即重发当前动作让新占空比生效。 */
    private void transmitSpeed(boolean log) {
        if (!connected || !bt.isConnected() || telemetryStale) return;
        if (sendCommand("V" + speed, log)) {
            if (currentMotion != 'S' && isRemoteActive()) {
                sendCommand(String.valueOf(currentMotion), log);
            }
        }
    }

    /** 语音加减速/恢复设置使用：直接设定 0~100 的百分比并同步滑杆显示。 */
    private void setSpeed(int v, boolean send) {
        speed = clampSpeed(v);
        speedDragging = false;
        speedEditUntilMs = System.currentTimeMillis() + 500L;
        prefs.edit().putInt("speed", speed).apply();
        applySpeedUi();
        if (send) transmitSpeed(true);
    }

    /** 手机开关车灯：O1 开 / O0 关。固件会关闭光敏自动灯光并手动覆盖；待机/运行均可用。 */
    private void toggleLight() {
        if (!connected || !bt.isConnected()) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (telemetryStale) {
            toast("遥测超时，暂不允许控制车灯；请检查小车供电和蓝牙链路");
            return;
        }
        boolean targetOn = !lightOn;
        if (sendCommand(targetOn ? "O1" : "O0", true)) {
            lightOn = targetOn;
            updateLightUi();
            toast(targetOn ? "已发送：开灯" : "已发送：关灯");
        }
    }

    private void updateLightUi() {
        if (btnLight == null) return;
        TextView b = (TextView) btnLight;
        if (lightOn) {
            b.setText("关灯");
            b.setTextColor(COLOR_AMBER_TEXT);
            b.setBackgroundResource(R.drawable.bg_btn_light_on);
        } else {
            b.setText("开灯");
            b.setTextColor(COLOR_BLUE);
            b.setBackgroundResource(R.drawable.bg_btn_ghost);
        }
    }

    private void setDebugSwitchSilently(boolean on) {
        syncingDebug = true;
        if (swDebug != null && swDebug.isChecked() != on) swDebug.setChecked(on);
        syncingDebug = false;
    }

    /** 设置页“调试模式”开关：开启发 K1，关闭发 K0；期间串口监视器只显示固件 50 ms 的 L/R 原始探头电平。 */
    private void setDebugModeFromUser(boolean enable) {
        if (enable) {
            if (debugMode) return;
            if (!connected || !bt.isConnected()) {
                setDebugSwitchSilently(false);
                toast("请先连接蓝牙串口再开启调试模式");
                return;
            }
            if (!sendCommand("K1", false)) {
                setDebugSwitchSilently(false);
                return;
            }
            debugMode = true;
            debugEnableAt = System.currentTimeMillis();
            lastDebugRxMs = debugEnableAt;
            debugTerminal.setLength(0);
            prefs.edit().putBoolean("track_debug_dirty", true).apply();
            refreshTerminalView();
            toast("调试模式已开启：串口监视器每 50 ms 显示循迹探头 L/R 电平");
        } else {
            if (!debugMode) return;
            boolean sent = false;
            if (connected && bt.isConnected()) {
                sent = sendCommand("K0", false);
                if (sent) prefs.edit().putBoolean("track_debug_dirty", false).apply();
            }
            debugMode = false;
            debugAckIgnoreUntil = System.currentTimeMillis() + 500L;
            lastTelemetryMs = System.currentTimeMillis(); // 恢复普通遥测的看门狗宽限
            refreshTerminalView();
            toast(sent ? "调试模式已关闭，串口监视器已恢复普通数据"
                    : "调试模式已关闭；重连小车后会自动发送 K0 恢复普通遥测");
        }
    }

    /** 断开/退后台/销毁时的本地退出：尝试发 K0；失败则保留 dirty 标记，下次连接自动补发。 */
    private void leaveDebugMode(boolean report) {
        if (!debugMode && !prefs.getBoolean("track_debug_dirty", false)) return;
        boolean sent = false;
        if (connected && bt.isConnected()) {
            try {
                bt.write("K0");
                sent = true;
                prefs.edit().putBoolean("track_debug_dirty", false).apply();
            } catch (Exception ignored) { }
        }
        debugMode = false;
        debugAckIgnoreUntil = System.currentTimeMillis() + 500L;
        setDebugSwitchSilently(false);
        debugTerminal.setLength(0);
        refreshTerminalView();
        if (report && sent) toast("调试模式已关闭，串口监视器已恢复");
    }

    private void onDebugSample(String sample) {
        lastDebugRxMs = System.currentTimeMillis();
        debugTerminal.append(sample).append('\n');
        if (debugTerminal.length() > DEBUG_LOG_MAX_CHARS) {
            int cut = debugTerminal.indexOf("\n", debugTerminal.length() - DEBUG_LOG_MAX_CHARS);
            if (cut >= 0) debugTerminal.delete(0, cut + 1);
        }
        refreshTerminalView();
    }

    private void applySensitivity(int progress) {
        deadzone = 0.35f - (progress / 100f) * 0.15f;
        String label = progress < 34 ? "低" : (progress < 67 ? "中" : "高");
        if (tvSensValue != null) tvSensValue.setText(label);
    }

    private void applyKeepScreenOn(boolean on) {
        if (on) getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        else getWindow().clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
    }

    // ========================= 二维轨迹建图 / 历史图 =========================

    private void updateMapIdleUi() {
        ((TextView) btnMapping).setText("开始建图");
        btnMapping.setBackgroundResource(R.drawable.bg_btn_primary);
        btnMapping.setAlpha(1f);
        if (!mappingActive && activeMapPoints.isEmpty()) {
            tvMapMeta.setText("空白二维图 · 等待开始建图");
            mapView.clearMap();
        }
    }

    private void onMappingButton() {
        if (mappingActive) {
            finishMapping(true);
            return;
        }
        if (debugMode) {
            toast("请先关闭设置里的调试模式，再开始建图");
            return;
        }
        if (!connected || !bt.isConnected()) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (telemetryStale) {
            toast("遥测超时，暂不能开始建图；请检查小车供电和蓝牙链路");
            return;
        }
        if (carRunning || startPendingSince > 0L) {
            toast("小车正在运行或启动中，请先停止并回到待机后再开始建图");
            return;
        }
        new AlertDialog.Builder(this)
                .setTitle("开始建图")
                .setMessage("请将小车放在寻迹图的起点，车头朝向出发方向。\n\n" +
                        "放好后点击「确定」：APP 会切到「仅循迹 T1」并自动启动小车，小车沿黑线循迹，" +
                        "同时按遥测实时记录并绘制二维轨迹。走完路线后点击「结束并保存」或停止小车，轨迹会存入历史图。")
                .setNegativeButton("取消", null)
                .setPositiveButton("确定", (d, w) -> startMappingRun())
                .show();
    }

    private void startMappingRun() {
        if (!connected || !bt.isConnected() || telemetryStale || carRunning) {
            toast("状态已变化，请确认小车已连接且处于待机后再试");
            return;
        }
        if (!sendCommand("T1", true)) return;
        setScope(1, false);
        resetLocalInput(true);
        activeMapPoints.clear();
        mappingActive = true;
        mappingStarted = false;
        mappingLastMs = 0L;
        mapPoseX = 0f; mapPoseY = 0f; mapHeadingDeg = 0f; mapDistanceCm = 0f;
        mapView.clearMap();
        ((TextView) btnMapping).setText("结束并保存");
        btnMapping.setBackgroundResource(R.drawable.bg_btn_stop);
        tvMapMeta.setText("等待小车启动 · 仅循迹 T1 · 起点 (0, 0)");
        if (!sendCommand("G", true)) {
            mappingActive = false;
            updateMapIdleUi();
            return;
        }
        markStartPending();
        showManualHint("建图已启动请求：小车将按 T1 循迹，实时记录二维轨迹", 2200);
        toast("已发送启动：仅循迹 T1，开始记录轨迹");
    }

    private void cancelPendingMapping() {
        if (mappingActive && !mappingStarted) {
            mappingActive = false;
            activeMapPoints.clear();
            updateMapIdleUi();
        }
    }

    /** 每帧遥测积分：F/B 按速度估算位移，L/R/X/Y 按固件同样的时间×角速度估算转角。 */
    private void updateMapping(Telemetry t) {
        if (!mappingActive) return;
        long now = System.currentTimeMillis();
        boolean trackingRun = "A".equals(t.mode) && carRunning;
        if (!trackingRun) {
            if (mappingStarted && ("I".equals(t.mode) || "S".equals(t.mode) || "M".equals(t.mode))) {
                finishMapping(false);   // 硬件 PA15 或红色停车按钮停止后自动保存
            }
            return;
        }
        if (!mappingStarted) {
            mappingStarted = true;
            mappingLastMs = now;
            mapPoseX = 0f; mapPoseY = 0f; mapHeadingDeg = 0f; mapDistanceCm = 0f;
            activeMapPoints.clear();
            activeMapPoints.add(new TrackMapView.Pt(0f, 0f));
            mapView.setData(activeMapPoints, true, mapHeadingDeg);
            tvMapMeta.setText("建图中 · 仅循迹 T1 · 轨迹点 1 · 估算 0.0 cm");
            return;
        }
        long dtMs = now - mappingLastMs;
        mappingLastMs = now;
        if (dtMs <= 0) return;
        if (dtMs > 600) dtMs = 600; // 卡顿/丢帧保护，避免轨迹瞬间拉出大直线
        float speedFactor = Math.max(0f, Math.min(100f, t.speed)) / 100f;
        char cmd = (t.cmd == null || t.cmd.isEmpty()) ? '-' : t.cmd.charAt(0);
        float prevX = mapPoseX, prevY = mapPoseY;
        if (cmd == 'L' || cmd == 'X') {
            float rate = (cmd == 'L') ? MAP_PIVOT_DEG_PER_MS : MAP_SPIN_DEG_PER_MS;
            mapHeadingDeg -= rate * dtMs * speedFactor;
        } else if (cmd == 'R' || cmd == 'Y') {
            float rate = (cmd == 'R') ? MAP_PIVOT_DEG_PER_MS : MAP_SPIN_DEG_PER_MS;
            mapHeadingDeg += rate * dtMs * speedFactor;
        } else if ((cmd == 'F' || cmd == 'B') && speedFactor > 0f) {
            float dist = MAP_CM_PER_SEC_AT_100 * speedFactor * dtMs / 1000f;
            double rad = Math.toRadians(mapHeadingDeg);
            float sign = (cmd == 'F') ? 1f : -1f;
            mapPoseX += (float) Math.sin(rad) * dist * sign;
            mapPoseY += (float) Math.cos(rad) * dist * sign;
            mapDistanceCm += dist;
        }
        while (mapHeadingDeg > 180f) mapHeadingDeg -= 360f;
        while (mapHeadingDeg < -180f) mapHeadingDeg += 360f;
        float moved = (float) Math.hypot(mapPoseX - prevX, mapPoseY - prevY);
        if (activeMapPoints.isEmpty() || moved >= 0.03f) {
            activeMapPoints.add(new TrackMapView.Pt(mapPoseX, mapPoseY));
        }
        mapView.setData(activeMapPoints, true, mapHeadingDeg);
        tvMapMeta.setText(String.format(Locale.US, "建图中 · 仅循迹 T1 · 轨迹点 %d · 估算 %.1f cm",
                activeMapPoints.size(), mapDistanceCm));
    }

    private void finishMapping(boolean stopCar) {
        if (!mappingActive) return;
        boolean started = mappingStarted;
        mappingActive = false;
        mappingStarted = false;
        mappingLastMs = 0L;
        if (stopCar && connected && bt.isConnected() && !telemetryStale) {
            resetLocalInput(true);
            if (sendCommand("H", true)) {
                stopPendingSince = System.currentTimeMillis();
                manualMode = false;
                updateJoyState('S');
                updateStartButton();
            }
        }
        if (!started || activeMapPoints.size() < 2) {
            activeMapPoints.clear();
            updateMapIdleUi();
            toast("轨迹太短，未保存");
            return;
        }
        String time = new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(new Date());
        SavedMap sm = new SavedMap("轨迹 · " + time, time,
                new ArrayList<>(activeMapPoints), mapDistanceCm);
        savedMaps.add(0, sm);
        while (savedMaps.size() > MAP_HISTORY_LIMIT) savedMaps.remove(savedMaps.size() - 1);
        saveSavedMaps();
        mapView.setData(new ArrayList<>(sm.points), false, mapHeadingDeg);
        ((TextView) btnMapping).setText("开始建图");
        btnMapping.setBackgroundResource(R.drawable.bg_btn_primary);
        btnMapping.setAlpha(1f);
        tvMapMeta.setText("已保存 · " + sm.name + " · " + sm.time + " · 可拖动 / 双指缩放查看");
        toast("轨迹已保存到历史图");
    }

    private void showMapHistory() {
        if (mappingActive) {
            toast("正在建图，请先点击「结束并保存」");
            return;
        }
        if (savedMaps.isEmpty()) {
            toast("暂无历史图，先完成一次建图吧");
            return;
        }
        LinearLayout list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        list.setPadding(dp(14), dp(6), dp(14), dp(6));
        AlertDialog dialog = new AlertDialog.Builder(this)
                .setTitle("历史图")
                .setNegativeButton("关闭", null)
                .create();
        for (int i = 0; i < savedMaps.size(); i++) {
            final int index = i;
            SavedMap m = savedMaps.get(i);
            LinearLayout row = new LinearLayout(this);
            row.setOrientation(LinearLayout.HORIZONTAL);
            row.setGravity(Gravity.CENTER_VERTICAL);
            row.setPadding(0, dp(7), 0, dp(7));
            row.setClickable(true);

            // 历史缩略图：复用 TrackMapView 自动适配整条轨迹，不响应触摸，避免和列表滚动冲突。
            TrackMapView thumb = new TrackMapView(this);
            LinearLayout.LayoutParams tlp = new LinearLayout.LayoutParams(dp(112), dp(82));
            thumb.setLayoutParams(tlp);
            thumb.setBackgroundResource(R.drawable.bg_card_soft);
            thumb.setInteractive(false);
            thumb.setData(m.points, false, 0f);

            LinearLayout info = new LinearLayout(this);
            info.setOrientation(LinearLayout.VERTICAL);
            LinearLayout.LayoutParams ilp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
            ilp.leftMargin = dp(12);
            info.setLayoutParams(ilp);
            TextView name = new TextView(this);
            name.setText(m.name);
            name.setTextColor(0xFF0F1E33);
            name.setTextSize(14);
            name.setTypeface(Typeface.DEFAULT_BOLD);
            TextView time = new TextView(this);
            time.setText(m.time);
            time.setTextColor(COLOR_MUTED);
            time.setTextSize(12);
            time.setPadding(0, dp(4), 0, dp(4));
            TextView viewHint = new TextView(this);
            viewHint.setText("点击查看轨迹图");
            viewHint.setTextColor(COLOR_BLUE);
            viewHint.setTextSize(11);
            info.addView(name); info.addView(time); info.addView(viewHint);

            TextView delete = new TextView(this);
            LinearLayout.LayoutParams dlp = new LinearLayout.LayoutParams(dp(58), dp(34));
            delete.setLayoutParams(dlp);
            delete.setGravity(Gravity.CENTER);
            delete.setText("删除");
            delete.setTextSize(12);
            delete.setTextColor(COLOR_RED);
            delete.setBackgroundResource(R.drawable.bg_btn_small_red);
            delete.setClickable(true);

            row.addView(thumb); row.addView(info); row.addView(delete);
            row.setOnClickListener(v -> {
                mapView.setData(new ArrayList<>(m.points), false, 0f);
                mapView.resetViewport();
                tvMapMeta.setText("历史图 · " + m.name + " · " + m.time);
                dialog.dismiss();
                toast("已加载 " + m.name + "，可拖动/双指缩放查看");
            });
            delete.setOnClickListener(v -> {
                // 删除指定历史轨迹并立即持久化；列表重建以刷新缩略图。
                savedMaps.remove(index);
                saveSavedMaps();
                mapView.clearMap();
                tvMapMeta.setText(savedMaps.isEmpty() ? "空白二维图 · 等待开始建图" : "已删除 " + m.name);
                dialog.dismiss();
                toast("已删除 " + m.name);
                if (!savedMaps.isEmpty()) showMapHistory();
            });
            list.addView(row);
            if (i < savedMaps.size() - 1) {
                View divider = new View(this);
                divider.setLayoutParams(new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(1)));
                divider.setBackgroundColor(getColor(R.color.line_soft));
                list.addView(divider);
            }
        }
        ScrollView scroll = new ScrollView(this);
        scroll.addView(list);
        dialog.setView(scroll);
        dialog.show();
    }

    private void saveSavedMaps() {
        try {
            JSONArray arr = new JSONArray();
            for (SavedMap m : savedMaps) {
                JSONObject o = new JSONObject();
                o.put("name", m.name);
                o.put("time", m.time);
                o.put("dist", m.distanceCm);
                JSONArray pts = new JSONArray();
                for (TrackMapView.Pt p : m.points) {
                    pts.put(Math.round(p.x * 10f) / 10.0);
                    pts.put(Math.round(p.y * 10f) / 10.0);
                }
                o.put("pts", pts);
                arr.put(o);
            }
            prefs.edit().putString("track_maps_v1", arr.toString()).apply();
        } catch (JSONException ignored) { }
    }

    private void loadSavedMaps() {
        savedMaps.clear();
        String raw = prefs.getString("track_maps_v1", "");
        if (raw == null || raw.isEmpty()) return;
        try {
            JSONArray arr = new JSONArray(raw);
            for (int i = 0; i < arr.length() && savedMaps.size() < MAP_HISTORY_LIMIT; i++) {
                JSONObject o = arr.getJSONObject(i);
                JSONArray pts = o.optJSONArray("pts");
                if (pts == null || pts.length() < 4) continue;
                List<TrackMapView.Pt> list = new ArrayList<>();
                for (int j = 0; j + 1 < pts.length(); j += 2) {
                    list.add(new TrackMapView.Pt((float) pts.getDouble(j), (float) pts.getDouble(j + 1)));
                }
                savedMaps.add(new SavedMap(o.optString("name", "历史轨迹"), o.optString("time", ""),
                        list, (float) o.optDouble("dist", 0.0)));
            }
        } catch (JSONException ignored) { savedMaps.clear(); }
    }

    // ========================= 手机端 OCC 2.5D =========================

    private void onOccStartButton() {
        if (occPhase == 3) { startOccDrivePhase(); return; }
        if (occActive) { finishOccMapping(true); return; }
        if (debugMode) { toast("请先关闭循迹调试模式"); return; }
        if (!connected || !bt.isConnected()) { toast("请先连接蓝牙串口"); return; }
        if (telemetryStale) { toast("遥测超时，请检查小车链路"); return; }
        if (carRunning || startPendingSince > 0L || mappingActive) { toast("请先停止小车/轨迹建图，回到待机后再开始 OCC"); return; }
        new AlertDialog.Builder(this)
                .setTitle("选择 OCC 建图方式")
                .setItems(new String[]{"原地旋转扫描（自动转一圈）", "手动控制小车建图"}, (d, which) -> {
                    if (which == 0) {
                        new AlertDialog.Builder(this)
                                .setTitle("原地旋转扫描")
                                .setMessage("请将小车放在空旷处、留出原地旋转空间。\n\n" +
                                        "APP 会发 N1 + G1，小车进入手动待命并已刹停；随后自动原地转一圈（360°）扫描轮廓，" +
                                        "完成后自动停车，绝不自动开始循迹/避障。小车的起始朝向定义为 0°。")
                                .setNegativeButton("取消", null)
                                .setPositiveButton("确定", (dd, ww) -> startOccMapping(true)).show();
                    } else {
                        startOccMapping(false);
                    }
                }).setNegativeButton("取消", null).show();
    }

    private void startOccMapping(boolean autoRotate) {
        if (occResumeArmed || occView.isAlignMode()) {
            occView.startMappingContinue(occView.getAlignX(), occView.getAlignY(), occView.getAlignHeading());
        } else {
            occView.startMapping(0f, 0f, 0f);
        }
        if (!sendCommand("N1", false)) { occView.stopMapping(); return; }
        occActive = true; occEnableAt = System.currentTimeMillis(); occAckIgnoreUntil = occEnableAt + 800L;
        occPhase = autoRotate ? 1 : 5; occPrevFrameMs = -1L; occSweepDeg = 0f;
        startPendingSince = 0L; // 感知流模式不返回普通JSON，由原始帧确认运行
        occResumeArmed = false;
        occView.setAlignMode(false);
        occView.setContourHull(autoRotate);
        btnOccAlign.setText("对齐起点");
        btnOccStart.setText(autoRotate ? "等待启动旋转…" : "停止手动建图并保存");
        btnOccStart.setBackgroundResource(R.drawable.bg_btn_stop);
        btnOccStart.setTextColor(0xFFFFFFFF);
        tvOccMeta.setText(autoRotate ? "OCC 启动中 · 等待进入手动待命，随后原地旋转 360° 扫描轮廓…"
                : "手动 OCC 建图中 · 小车起始朝向=0°（右转为正、左转为负），请在遥控页推动摇杆建图");
        resetLocalInput(true);
        // G1：进入运行循环但保持手动待命并已刹停，绝不在未准备时自动循迹/避障。
        if (!sendCommand("G1", true)) { finishOccMapping(false); return; }
        mainHandler.removeCallbacks(occBeginSpin);
        if (autoRotate) {
            mainHandler.postDelayed(occBeginSpin, 450L);
            toast("OCC 已启动：先原地旋转一圈扫描轮廓");
        } else {
            // 手动模式：G1 已进入手动待命，切到遥控页直接用现有双摇杆驾驶；OCC 在后台持续记录。
            setPage(PAGE_REMOTE);
            toast("OCC 手动建图已开启：用摇杆驾驶，起始朝向为 0°；回 OCC 页查看/停止保存");
        }
    }

    private void startOccDrivePhase() {
        if (occPhase != 3 || !occActive) return;
        if (!connected || !bt.isConnected()) { toast("蓝牙未连接"); return; }
        if (!sendCommand("T1", true)) return;
        setScope(1, false);
        if (!sendCommand("A", true)) return;
        occPhase = 4; occPrevFrameMs = -1L;
        occView.setContourHull(false);
        btnOccStart.setText("停止并保存");
        btnOccStart.setBackgroundResource(R.drawable.bg_btn_stop);
        btnOccStart.setTextColor(0xFFFFFFFF);
        tvOccMeta.setText("360° 轮廓完成 · 已切回自动 A 并限定 T1 仅循迹，继续行驶建图中…");
        toast("轮廓扫描完成，已开始 T1 循迹并继续补充 OCC 地图");
    }

    private void handleOccFrame(String line) {
        if (!occActive || !occView.isMapping()) return;
        String[] p = line.split(",");
        if (p.length < 7) return;
        try {
            long ms = Long.parseLong(p[1].trim());
            float dist = Float.parseFloat(p[2].trim());
            boolean oL = "1".equals(p[3].trim()), oR = "1".equals(p[4].trim());
            String cmd = p[5].trim();
            int spd = Integer.parseInt(p[6].trim());
            char c = cmd.isEmpty() ? '-' : cmd.charAt(0);
            occView.integrateFrame(ms, dist, oL, oR, c, spd);
            if (occPrevFrameMs >= 0L && occPhase == 2 && c == 'Y') {
                long dt = ms - occPrevFrameMs;
                if (dt > 0 && dt <= 300) occSweepDeg += OCC_SPIN_DEG_PER_MS * dt * spd / 100f;
            }
            occPrevFrameMs = ms;
            String rangeText = dist >= 0 ? String.format(Locale.US, "%.1fcm", dist) : "无回波";
            if (occPhase == 5) {
                // 手动 OCC：G1 已在运行循环；用 OCC 原始帧确认运行，解锁遥控摇杆。
                if (!carRunning) { carRunning = true; manualMode = true; lastFwMode = "M"; updateStartButton(); }
                float hd = occView.getHeadingDeg();
                String turnText;
                if (Math.abs(hd) < 0.5f) turnText = "0°（起点方向）";
                else if (hd > 0f) turnText = String.format(Locale.US, "+%.0f°（相对起点右转）", hd);
                else turnText = String.format(Locale.US, "%.0f°（相对起点左转）", hd);
                tvOccMeta.setText(String.format(Locale.US, "手动OCC · 朝向 %s · 距离 %s · 网格 %d 格",
                        turnText, rangeText, occView.getCellCount()));
            } else if (occPhase == 1) {
                tvOccMeta.setText("OCC 感知流已连接 · 准备原地旋转扫描…");
            } else if (occPhase == 2) {
                tvOccMeta.setText(String.format(Locale.US, "原地旋转扫描 %.0f° / 360° · 距离 %s · 网格 %d 格",
                        Math.min(360f, occSweepDeg), rangeText, occView.getCellCount()));
                if (occSweepDeg >= 360f) {
                    // 一圈扫描完成：先刹停仍在运行的手动待命(M/S)，恢复原手动速度设置，绝不自动进入循迹。
                    sendCommand("S", true);
                    sendCommand("V" + speed, true);
                    occPhase = 3;
                    occPrevFrameMs = -1L;
                    btnOccStart.setText("继续 T1 循迹建图");
                    btnOccStart.setBackgroundResource(R.drawable.bg_btn_primary);
                    btnOccStart.setTextColor(0xFFFFFFFF);
                    tvOccMeta.setText(String.format(Locale.US,
                            "360° 轮廓扫描完成 · 已停车保持手动待命 · 网格 %d 格 · 可继续 T1 或保存", occView.getCellCount()));
                    toast("360° 轮廓扫描完成并已停车，可点「继续 T1 循迹建图」或「保存」");
                }
            } else if (occPhase == 4) {
                tvOccMeta.setText(String.format(Locale.US, "OCC 行驶建图中 · T1 · 距离 %s · 网格 %d 格 · %s",
                        rangeText, occView.getCellCount(),
                        occView.getRenderMode() == 1 ? "2.5D柱体" : "热力轮廓"));
            }
        } catch (Exception ignored) { }
    }

    private void finishOccMapping(boolean stopCar) {
        if (!occActive) return;
        boolean wasRotating = occPhase == 2;
        occActive = false;
        occPhase = 0;
        mainHandler.removeCallbacks(occBeginSpin);
        occPrevFrameMs = -1L; occSweepDeg = 0f;
        occView.stopMapping();
        if (connected && bt.isConnected() && !telemetryStale) {
            if (wasRotating) sendCommand("V" + speed, false); // 恢复用户原手动速度，避免扫描速度40%被保存
            sendCommand("N0", false);
            occAckIgnoreUntil = System.currentTimeMillis() + 800L;
            lastTelemetryMs = System.currentTimeMillis();
        }
        if (stopCar && connected && bt.isConnected() && !telemetryStale) {
            resetLocalInput(true);
            if (sendCommand("H", true)) {
                stopPendingSince = System.currentTimeMillis(); manualMode = false;
                updateJoyState('S'); updateStartButton();
            }
        }
        btnOccStart.setText("开始 OCC 建图");
        btnOccStart.setBackgroundResource(R.drawable.bg_btn_primary);
        btnOccStart.setTextColor(0xFFFFFFFF);
        saveCurrentOcc();
    }

    private void saveCurrentOcc() {
        if (occView.getCells().isEmpty()) { toast("当前 OCC 地图为空，无需保存"); return; }
        try {
            JSONObject o = occView.exportJson("OCC " + new SimpleDateFormat("MM-dd HH:mm", Locale.US).format(new Date()));
            occSaved.add(0, o);
            while (occSaved.size() > 8) occSaved.remove(occSaved.size() - 1);
            saveOccMaps();
            toast("OCC 地图已保存到手机（" + occView.getCellCount() + " 格）");
        } catch (JSONException e) { toast("保存 OCC 失败"); }
    }

    private void toggleOccAlign() {
        if (occActive) { toast("请先停止当前 OCC 建图"); return; }
        if (occView.getCellCount() == 0 && occSaved.isEmpty()) { toast("暂无地图可对齐，先开始一次 OCC 建图"); return; }
        if (occView.isAlignMode()) {
            occView.setAlignMode(false); btnOccAlign.setText("对齐起点");
            tvOccMeta.setText("起点已对齐 · 点「开始 T1 建图」将在旧地图上继续更新");
        } else {
            occView.setAlignPose(occView.getAlignX(), occView.getAlignY(), occView.getAlignHeading());
            occView.setAlignMode(true); occResumeArmed = true; btnOccAlign.setText("完成对齐");
            tvOccMeta.setText(String.format(Locale.US, "对齐起点：X=%.1f Y=%.1f 朝向=%.0f° · 单指拖动绿色小车，±15°旋转", occView.getAlignX(), occView.getAlignY(), occView.getAlignHeading()));
        }
    }

    private void showOccHistory() {
        if (occActive) { toast("正在 OCC 建图，请先停止并保存"); return; }
        if (occSaved.isEmpty()) { toast("暂无历史 OCC 地图"); return; }
        CharSequence[] names = new CharSequence[occSaved.size()];
        for (int i = 0; i < occSaved.size(); i++) names[i] = occSaved.get(i).optString("name", "OCC 地图");
        new AlertDialog.Builder(this).setTitle("历史 OCC 地图").setItems(names, (d, w) -> {
            try {
                occView.importJson(occSaved.get(w));
                occView.setAlignPose(occView.getPoseX(), occView.getPoseY(), occView.getHeadingDeg());
                occResumeArmed = true;
                tvOccMeta.setText("已加载 " + names[w] + " · 可点「对齐起点」人工拖动/旋转后续建");
            } catch (JSONException ignored) { toast("地图数据损坏"); }
        }).setNegativeButton("关闭", null).show();
    }

    private File occFile() { return new File(getFilesDir(), "occ_maps.json"); }
    private void saveOccMaps() {
        try (FileOutputStream out = new FileOutputStream(occFile())) {
            JSONArray arr = new JSONArray(); for (JSONObject o : occSaved) arr.put(o);
            out.write(arr.toString().getBytes(StandardCharsets.UTF_8));
        } catch (Exception ignored) { }
    }
    private void loadOccMaps() {
        occSaved.clear();
        File f = occFile(); if (!f.exists()) return;
        try (FileInputStream in = new FileInputStream(f)) {
            ByteArrayOutputStream bos = new ByteArrayOutputStream(); byte[] buf = new byte[4096]; int n;
            while ((n = in.read(buf)) > 0) bos.write(buf, 0, n);
            JSONArray arr = new JSONArray(new String(bos.toByteArray(), StandardCharsets.UTF_8));
            for (int i = 0; i < arr.length() && occSaved.size() < 8; i++) occSaved.add(arr.getJSONObject(i));
        } catch (Exception ignored) { occSaved.clear(); }
    }

    // ========================= 连接 =========================

    private void refreshConnUi() {
        String name = deviceName.isEmpty() ? "蓝牙串口" : deviceName;
        if (connecting) {
            tvDevName.setText("正在连接…");
            tvDevState.setText("正在连接 " + name + " · 可点「取消」");
            tvDevState.setTextColor(getColor(R.color.sub));
            connDot.setBackgroundResource(R.drawable.bg_dot_gray);
        } else if (connected) {
            tvDevName.setText(telemetryStale ? name + " · 遥测超时" : name);
            tvDevState.setText(telemetryStale ? "1.5 秒无周期遥测 · 已停止续发并尝试发 S"
                    : "已连接 · 9600 8N1");
            tvDevState.setTextColor(telemetryStale ? COLOR_RED : getColor(R.color.sub));
            connDot.setBackgroundResource(telemetryStale ? R.drawable.bg_dot_gray : R.drawable.bg_dot_green);
        } else {
            tvDevName.setText("未连接");
            tvDevState.setText("先在系统蓝牙里配对 JDY-31");
            tvDevState.setTextColor(getColor(R.color.sub));
            connDot.setBackgroundResource(R.drawable.bg_dot_gray);
        }

        TextView c = (TextView) btnConnect;
        c.setText(connecting ? "取消" : (connected ? "断开" : "连接"));
        boolean danger = connected && !connecting;
        c.setTextColor(getColor(danger ? R.color.red : R.color.white));
        c.setBackgroundResource(danger ? R.drawable.bg_btn_small_red : R.drawable.bg_btn_primary);
        updateStartButton();
        syncSettingsUi();
    }

    private void updateStartButton() {
        if (btnStart == null) return;
        boolean running = connected && bt.isConnected() && !telemetryStale && carRunning;
        TextView b = (TextView) btnStart;
        if (stopPendingSince > 0L) {
            b.setText("停止中…");
            btnStart.setAlpha(0.72f);
        } else if (startPendingSince > 0L) {
            b.setText("启动中…");
            btnStart.setAlpha(0.72f);
        } else if (running) {
            b.setText("已启动");
            btnStart.setAlpha(1f);
        } else {
            b.setText("启动");
            btnStart.setAlpha(1f);
        }
    }

    private void safeDisconnect(boolean log) {
        if (connected && bt.isConnected()) {
            if (occActive) {
                try { bt.write("N0"); } catch (Exception ignored) { }
            }
            if (debugMode || prefs.getBoolean("track_debug_dirty", false)) {
                try {
                    bt.write("K0");
                    prefs.edit().putBoolean("track_debug_dirty", false).apply();
                } catch (Exception ignored) { }
            }
            try {
                bt.write("S");
                if (log) {
                    appendTerminal("[SAFE] 断开前已发送 S 刹停");
                    addEvent(nowClock(), "断开前已发送 S 刹停", COLOR_AMBER);
                }
            } catch (Exception ignored) { }
        }
        stopHousekeeping();
        bt.disconnect();
    }

    private void showDeviceDialog() {
        devices.clear();
        if (btAdapter == null) {
            toast("本机没有蓝牙模块");
            return;
        }
        try {
            for (BluetoothDevice d : btAdapter.getBondedDevices()) devices.put(d.getAddress(), d);
        } catch (SecurityException e) {
            toast("缺少蓝牙权限");
            return;
        }

        List<BluetoothDevice> list = new ArrayList<>(devices.values());
        CharSequence[] names = new CharSequence[list.size() + 1];
        names[0] = "扫描附近设备…";
        for (int i = 0; i < list.size(); i++) {
            String n;
            try { n = list.get(i).getName(); } catch (SecurityException e) { n = null; }
            String address = list.get(i).getAddress();
            names[i + 1] = (n == null || n.isEmpty() ? "未知设备" : n) + "\n" + address;
        }
        new AlertDialog.Builder(this)
                .setTitle("选择蓝牙串口设备")
                .setItems(names, (d, which) -> {
                    if (which == 0) startScan();
                    else if (which - 1 < list.size()) connectDevice(list.get(which - 1));
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void startScan() {
        if (scanning || btAdapter == null || connecting || connected) return;
        scanning = true;
        try {
            if (btAdapter.isDiscovering()) btAdapter.cancelDiscovery();
            btAdapter.startDiscovery();
            toast("扫描中，12 秒后重新打开设备列表");
            mainHandler.postDelayed(() -> {
                scanning = false;
                if (!connecting && !connected && !isFinishing()) showDeviceDialog();
            }, 12000);
        } catch (SecurityException e) {
            scanning = false;
            toast("缺少蓝牙扫描权限");
        }
    }

    private void connectDevice(BluetoothDevice device) {
        if (connecting || connected) return;
        if (btAdapter != null) {
            try { if (btAdapter.isDiscovering()) btAdapter.cancelDiscovery(); } catch (Exception ignored) { }
        }
        String n;
        try { n = device.getName(); } catch (SecurityException e) { n = null; }
        deviceName = n == null ? "" : n;
        prefs.edit().putString("last_device", device.getAddress()).apply();
        connecting = true;
        telemetryStale = false;
        carRunning = false;
        manualMode = false;
        lastFwMode = "";
        startPendingSince = 0L;
        startUnconfirmed = false;
        stopPendingSince = 0L;
        resetLocalInput(true);
        resetLiveData();
        refreshConnUi();
        updateManualHint();
        appendTerminal("[LINK] 正在连接 " + device.getAddress());
        bt.connectAsync(device, mainHandler);
    }

    private void registerFoundReceiver() {
        if (receiverRegistered) return;
        try {
            registerReceiver(foundReceiver, new IntentFilter(BluetoothDevice.ACTION_FOUND));
            receiverRegistered = true;
        } catch (Exception ignored) { }
    }

    private boolean hasPermissions() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            return checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED
                    && checkSelfPermission(Manifest.permission.BLUETOOTH_SCAN) == PackageManager.PERMISSION_GRANTED;
        }
        return checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED;
    }

    private void requestPermissions() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            requestPermissions(new String[]{
                    Manifest.permission.BLUETOOTH_CONNECT,
                    Manifest.permission.BLUETOOTH_SCAN
            }, REQ_BT);
        } else {
            requestPermissions(new String[]{
                    Manifest.permission.BLUETOOTH,
                    Manifest.permission.BLUETOOTH_ADMIN,
                    Manifest.permission.ACCESS_FINE_LOCATION
            }, REQ_BT);
        }
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, String[] permissions, int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == REQ_BT) {
            if (hasPermissions()) registerFoundReceiver();
            else toast("需要蓝牙权限才能连接小车");
        }
    }

    // ========================= 命令 / 动作安全 =========================

    private static int clampSpeed(int v) {
        return Math.max(0, Math.min(100, v));
    }

    private boolean canDriveNow() {
        return connected && bt.isConnected() && !telemetryStale && carRunning;
    }

    private boolean sendCommand(String cmd, boolean log) {
        if (!connected || !bt.isConnected()) {
            toast("请先连接蓝牙串口");
            return false;
        }
        try {
            bt.write(cmd);
            lastSentCommand = cmd;
            if (log) appendTerminal("[TX] " + cmd);
            return true;
        } catch (Exception e) {
            appendTerminal("[ERR] 发送失败: " + e.getMessage());
            return false;
        }
    }

    /** 松手/回中时紧跟一条冗余 S（不重复记日志）：两条 S 保持 FIFO 在最后，进一步缩短停车延迟。 */
    private void sendStopRedundant() {
        if (connected && bt.isConnected()) {
            try { bt.write("S"); } catch (Exception ignored) { }
        }
    }

    /** 从静止起步先发当前速度档；方向改变只发新方向。只在 canDriveNow 时调用。 */
    private boolean startMotion(char cmd, boolean log) {
        return startMotion(cmd, log, -1);
    }

    /** overrideSpeed>=0 时仅本次运动使用临时速度（例如手机语音前后退限距），不改用户手动速度设置。 */
    private boolean startMotion(char cmd, boolean log, int overrideSpeed) {
        if (cmd == 'S' || !canDriveNow()) return false;
        boolean fromRest = currentMotion == 'S';
        if (fromRest) {
            int useSpeed = overrideSpeed >= 0 ? clampSpeed(overrideSpeed) : speed;
            if (!sendCommand("V" + useSpeed, true)) return false;
        }
        if (!sendCommand(String.valueOf(cmd), log)) return false;
        currentMotion = cmd;
        lastDriveSendMs = System.currentTimeMillis();
        updateJoyState(cmd);
        return true;
    }

    /** 手动方向按键：按住持续发送当前方向，松手立即 S 刹停；取代原有模拟摇杆。 */
    private void setupDriveButtons() {
        bindDriveButton(findViewById(R.id.btnDriveForward), 'F');
        bindDriveButton(findViewById(R.id.btnDriveBack), 'B');
        bindDriveButton(findViewById(R.id.btnDriveLeft), 'L');
        bindDriveButton(findViewById(R.id.btnDriveRight), 'R');
        findViewById(R.id.btnDriveStop).setOnClickListener(v -> {
            if (currentMotion != 'S') {
                if (connected && bt.isConnected() && !telemetryStale) {
                    sendCommand("S", true);
                    sendStopRedundant();
                }
                resetLocalInput(true);
                updateJoyState('S');
                haptic();
            }
        });
    }

    private void bindDriveButton(View button, char cmd) {
        button.setOnTouchListener((v, event) -> {
            switch (event.getActionMasked()) {
                case MotionEvent.ACTION_DOWN:
                    v.setPressed(true);
                    v.setAlpha(0.9f);
                    pressDriveButton(cmd);
                    return true;
                case MotionEvent.ACTION_UP:
                case MotionEvent.ACTION_CANCEL:
                    v.setPressed(false);
                    v.setAlpha(1f);
                    releaseDriveButton(cmd);
                    return true;
                default:
                    return true;
            }
        });
    }

    private void pressDriveButton(char cmd) {
        if (!canDriveNow()) {
            warnDriveNotReady();
            return;
        }
        if (currentMotion == cmd) return;
        if (voicePulseActive) {
            voicePulseActive = false;
            mainHandler.removeCallbacks(voicePulseStop);
        }
        if (startMotion(cmd, true)) haptic();
    }

    private void releaseDriveButton(char cmd) {
        if (currentMotion != cmd) return;
        if (connected && bt.isConnected() && !telemetryStale) {
            sendCommand("S", true);
            sendStopRedundant();
        }
        resetLocalInput(true);
        updateJoyState('S');
        haptic();
    }

    private void resetLocalInput(boolean resetView) {
        if (voicePulseActive) {
            voicePulseActive = false;
            mainHandler.removeCallbacks(voicePulseStop);
        }
        currentMotion = 'S';
        lastDriveSendMs = System.currentTimeMillis();
    }

    private void warnDriveNotReady() {
        long now = System.currentTimeMillis();
        if (now - lastInactiveWarnMs <= 1800) return;
        lastInactiveWarnMs = now;
        String msg;
        if (!connected) msg = "请先连接蓝牙串口";
        else if (telemetryStale) msg = "遥测超时，控制已锁定；请检查小车供电和蓝牙模块";
        else if (startUnconfirmed) {
            msg = "小车实际仍在待机：启动命令 G/G1 未被确认。请确认已烧录最新固件（支持软件启动），" +
                    "或先按一次车上 PA15；仅升级 APP 不够";
        } else msg = "小车待机：点底部「启动」或切换模式/自动范围即可启动，也可按车上 PA15";
        toast(msg);
        updateManualHint();
    }

    private void startHousekeeping() {
        mainHandler.removeCallbacks(housekeeping);
        lastPingMs = 0L;
        mainHandler.postDelayed(housekeeping, HOUSEKEEPING_MS);
    }

    private void stopHousekeeping() {
        mainHandler.removeCallbacks(housekeeping);
    }

    private void handleTelemetryTimeout() {
        telemetryStale = true;
        if (currentMotion != 'S') {
            try { bt.write("S"); } catch (Exception ignored) { }
        }
        resetLocalInput(true);
        carRunning = false;
        manualMode = false;
        lastFwMode = "";
        startPendingSince = 0L;
        startUnconfirmed = false;
        stopPendingSince = 0L;
        updateJoyState('S');
        refreshConnUi();
        updateManualHint();
        appendTerminal("[WARN] 1.5 秒未收到周期遥测：已停止续发动作并发送 S。检查小车供电、蓝牙接线或模块 AT 状态。");
        addEvent(nowClock(), "遥测超时 · 已停止续发并尝试 S", COLOR_RED);
        toast("遥测超时：控制已锁定，已尝试发送 S 停车");
    }

    // ========================= 遥测 / 数据页 =========================

    private void onSerialLine(String line) {
        if (line == null || line.isEmpty()) return;
        String rawTrim = line.trim();
        long nowTop = System.currentTimeMillis();

        // 循迹调试数据流：只有调试模式显示；关闭开关后过滤在途残余行，不污染原来的普通串口日志。
        if (TRACK_DEBUG_LINE.matcher(rawTrim).matches()) {
            if (debugMode) onDebugSample(rawTrim);
            return;
        }
        if (rawTrim.startsWith("O,")) {
            if (occActive) handleOccFrame(rawTrim);
            return;
        }
        if (occActive) {
            if ("ERR".equals(rawTrim) && nowTop - occEnableAt < 1500L) {
                occActive = false; occPhase = 0; mainHandler.removeCallbacks(occBeginSpin); occView.stopMapping();
                btnOccStart.setText("开始 OCC 建图");
                btnOccStart.setBackgroundResource(R.drawable.bg_btn_primary);
                toast("OCC 感知流开启失败：固件不支持 N1，请烧录最新固件");
            }
            return;
        }
        if (nowTop < occAckIgnoreUntil && ("OK".equals(rawTrim) || "PONG".equals(rawTrim))) return;
        if (debugMode) {
            if ("OK".equals(rawTrim) || "PONG".equals(rawTrim)) return;
            if ("ERR".equals(rawTrim)) {
                if (nowTop - debugEnableAt < 1500L) {
                    // 旧固件不识别 K1：回滚开关与显示状态，避免误以为已在调试。
                    debugMode = false;
                    setDebugSwitchSilently(false);
                    debugTerminal.setLength(0);
                    prefs.edit().putBoolean("track_debug_dirty", false).apply();
                    refreshTerminalView();
                    toast("调试模式开启失败：固件返回 ERR，请烧录支持 K1/K0 的最新固件");
                }
                return;
            }
        } else if (nowTop < debugAckIgnoreUntil
                && ("OK".equals(rawTrim) || "PONG".equals(rawTrim))) {
            return; // 忽略 K0 关闭应答，原串口监视器内容保持不变
        }
        Telemetry t = Telemetry.parse(line);

        if (t == null) {
            String reply = line.trim();
            if ("PONG".equals(reply)) return; // 心跳应答不刷屏
            appendTerminal("[RX] " + line);
            if ("ERR".equals(reply)) {
                if (startPendingSince > 0L) {
                    // 新固件 G/G1 回 OK；旧固件不认识 G 会回 ERR。明确告诉用户是固件未更新/未烧录。
                    handleStartNotConfirmed("固件返回 ERR，拒绝或不支持 G/G1 启动命令");
                    return;
                }
                if (stopPendingSince > 0L) {
                    stopPendingSince = 0L;
                    String msg = "停止未生效：固件返回 ERR，可能未烧录支持 H 的最新固件；可先点红色「停车」S 或按 PA15。";
                    appendTerminal("[WARN] " + msg);
                    addEvent(nowClock(), "停止未生效 · 请检查固件版本", COLOR_RED);
                    toast(msg);
                    updateStartButton();
                    updateManualHint();
                    return;
                }
                long now = System.currentTimeMillis();
                if (now - lastRejectToastMs > 1200) {
                    lastRejectToastMs = now;
                    toast("小车返回 ERR：命令 " + lastSentCommand +
                            " 被拒绝。请确认板上固件为最新 v2.4（支持 G/G1/H），并检查小车是否处于待机可启动状态");
                    updateManualHint();
                }
            }
            return;
        }

        if (t.isPeriod) {
            boolean wasStale = telemetryStale;
            lastTelemetryMs = System.currentTimeMillis();
            telemetryStale = false;
            if (wasStale) {
                appendTerminal("[LINK] 遥测恢复，控制按当前模式重新可用");
                addEvent(nowClock(), "遥测恢复", COLOR_GREEN);
            }
            updateTelemetry(t);
            if (wasStale) {
                refreshConnUi();
                updateManualHint();
            }
            if (!debugMode) appendTerminal("[RX] " + line);
            return;
        }

        // 事件帧
        String text = formatEvent(t);
        int color = COLOR_AMBER;
        if ("OBST".equals(t.event)) color = COLOR_RED;
        else if ("CLEAR".equals(t.event)) color = COLOR_GREEN;
        else if ("TURN".equals(t.event)) color = 0xFF38BDF8;
        else if ("BATT".equals(t.event)) color = COLOR_GREEN_TEXT;
        else if ("HELLO".equals(t.event) || "LINK".equals(t.event)) color = COLOR_BLUE;
        if (!debugMode) {
            addEvent(shortTime(t.time), text, color);
            appendTerminal("[EVENT] " + text);
        }

        if ("DIST".equals(t.event)) {
            if (t.cm >= 0f) {
                setDistance(t.cm);
                toast("测距 " + String.format(Locale.US, "%.1f cm", t.cm));
            } else {
                toast("测距超时 / 无回波");
            }
        }
    }

    private String formatEvent(Telemetry t) {
        String text = Telemetry.eventText(t.event);
        if (!t.side.isEmpty()) text += " " + ("L".equals(t.side) ? "左" : ("R".equals(t.side) ? "右" : t.side));
        if ("TURN".equals(t.event)) {
            String d = "L".equals(t.dir) ? "左" : ("R".equals(t.dir) ? "右" : "");
            text += " " + d + " " + t.deg + "°";
        } else if (t.deg > 0) {
            text += " " + t.deg + "°";
        }
        if (t.cm >= 0f) text += " " + String.format(Locale.US, "%.1f cm", t.cm);
        if ("BATT".equals(t.event)) {
            text += " " + Telemetry.batteryLevelText(t.batteryLevel);
            if (t.batteryVolt >= 0f) text += String.format(Locale.US, " %.2f V", t.batteryVolt);
        }
        return text;
    }

    private void updateTelemetry(Telemetry t) {
        long now = System.currentTimeMillis();
        lastFwMode = t.mode == null ? "" : t.mode;
        if (stopPendingSince > 0L) {
            // H 已发出：在途的旧 A/M 帧仍可能先到，期间保持本地锁定；收到 S/I 才确认退出运行。
            if ("I".equals(lastFwMode) || "S".equals(lastFwMode)) stopPendingSince = 0L;
            manualMode = false;
            carRunning = false;
            if (currentMotion != 'S') resetLocalInput(true);
        } else if ("M".equals(lastFwMode)) {
            manualMode = true;
            carRunning = true;
        } else if ("A".equals(lastFwMode)) {
            manualMode = false;
            carRunning = true;
            // 固件明确在自动模式：清掉本地残留的手动续发；允许刚下发动作后的在途旧 A 帧。
            if (currentMotion != 'S' && now - lastDriveSendMs > AUTO_MODE_GRACE_MS) {
                resetLocalInput(true);
            }
        } else {
            manualMode = false;
            carRunning = false;
            if (currentMotion != 'S') resetLocalInput(true);
        }
        if (carRunning) {
            // 真实遥测已进入运行循环：软件启动确认成功。
            startPendingSince = 0L;
            startUnconfirmed = false;
        }
        if (manualMode && currentMotion != 'S' && now - lastDriveSendMs > AUTO_MODE_GRACE_MS
                && t.cmd != null && !t.cmd.isEmpty() && t.cmd.charAt(0) != currentMotion) {
            // 固件回报的动作已不是 APP 正在续发的动作（例如失联刹停/语音接管），停止续发避免对抗保护。
            resetLocalInput(true);
        }

        setDistance(t.distance);

        tvAutoAction.setText(Telemetry.cmdText(t.cmd));
        String obs = obstacleText(t);
        tvAutoObstacle.setText(obs);
        tvAutoObstacle.setTextColor(t.obstacleLeft || t.obstacleRight ? COLOR_RED : COLOR_GREEN_TEXT);
        tvAutoAngle.setText(t.angle + (t.dir == null || "-".equals(t.dir) ? "°" : "° " + t.dir));

        tvObstacle.setText(obs);
        tvObstacle.setTextColor(t.obstacleLeft || t.obstacleRight ? COLOR_RED : COLOR_GREEN_TEXT);
        tvLight.setText(t.light ? "亮" : "灭");
        tvLight.setTextColor(t.light ? COLOR_AMBER : COLOR_MUTED);
        tvAutoLight.setText(t.light ? "亮" : "灭");
        tvAutoLight.setTextColor(t.light ? COLOR_AMBER : COLOR_MUTED);
        lightOn = t.light;                 // 以真实遥测为准（含光敏自动灯光引起的变化）
        updateLightUi();
        tvAdc.setText(String.valueOf(t.adc));
        tvAutoAdc.setText(String.valueOf(t.adc));

        String modeName = modeName(t.mode);
        tvAutoState.setText(modeName);
        tvAutoPill.setText(t.mode == null ? "-" : t.mode);
        if ("A".equals(t.mode)) {
            tvAutoPill.setBackgroundResource(R.drawable.bg_pill_green);
            tvAutoPill.setTextColor(COLOR_GREEN_TEXT);
        } else if ("M".equals(t.mode)) {
            tvAutoPill.setBackgroundResource(R.drawable.bg_pill_blue);
            tvAutoPill.setTextColor(COLOR_BLUE);
        } else {
            tvAutoPill.setBackgroundResource(R.drawable.bg_pill_gray);
            tvAutoPill.setTextColor(COLOR_MUTED);
        }

        if (page == PAGE_DATA && dataBanner.getVisibility() == View.VISIBLE && "A".equals(t.mode)) {
            dataBanner.setVisibility(View.GONE);
        }

        tvDataMode.setText(modeName);
        tvDataCmd.setText(Telemetry.cmdText(t.cmd));
        tvDataSpd.setText(t.speed + "%");
        tvDataAngle.setText(t.angle + "°");
        tvDataAdc.setText(String.valueOf(t.adc));
        tvDataLight.setText(t.light ? "亮" : "灭");
        tvDataAuto.setText(t.autoScope >= 0 ? "T" + t.autoScope : "--");
        tvDataTime.setText(shortRunTime(t.time));
        tvFrame.setText(t.raw);

        if (t.autoScope >= 1 && t.autoScope <= 2 && t.autoScope != scope) {
            setScope(t.autoScope, false);
        }

        if (!chartPaused && t.distance >= 0f) {
            chart.addPoint(t.distance);
            updateChartSummary();
        }

        if (page == PAGE_REMOTE && uiMode == MODE_MANUAL) {
            // 以 APP 真实续发状态为准显示；没有本地动作时跟随固件制动结果。
            if (currentMotion != 'S') updateJoyState(currentMotion);
            else if (manualMode) updateJoyState(t.cmd == null || t.cmd.isEmpty() ? 'S' : t.cmd.charAt(0));
            else updateJoyState('S');
        }

        // 固件 v1.7+ 周期帧带 vset：上电/重连/清 APP 数据后以小车 Flash 保存的全局手动百分比为准。
        // 正在拖动或刚下发速度时给在途旧帧留 500ms 宽限，避免把滑杆回弹到旧值。
        if (t.manualSpeed >= 0 && t.manualSpeed <= 100
                && !speedDragging && now >= speedEditUntilMs && t.manualSpeed != speed) {
            speed = clampSpeed(t.manualSpeed);
            prefs.edit().putInt("speed", speed).apply();
            applySpeedUi();
        }
        // 自动速度以手机滑杆为唯一权威：不再用固件遥测 aset 回写滑杆，避免旧固件默认值覆盖用户设定。
        updateMapping(t);
        updateStartButton();
    }

    private void resetLiveData() {
        tvAutoState.setText("待机");
        tvAutoPill.setText("I");
        tvAutoPill.setBackgroundResource(R.drawable.bg_pill_gray);
        tvAutoPill.setTextColor(COLOR_MUTED);
        tvAutoAction.setText("--");
        tvAutoObstacle.setText("--");
        tvAutoObstacle.setTextColor(COLOR_MUTED);
        tvAutoAngle.setText("--");
        tvAutoLight.setText("--");
        tvAutoAdc.setText("--");
        setDistance(-1f);
        tvObstacle.setText("--");
        tvObstacle.setTextColor(COLOR_MUTED);
        tvLight.setText("--");
        tvLight.setTextColor(COLOR_MUTED);
        lightOn = false;
        updateLightUi();
        tvAdc.setText("--");
        updateJoyState('S');
        tvDataMode.setText("--");
        tvDataCmd.setText("--");
        tvDataSpd.setText("--");
        tvDataAngle.setText("--");
        tvDataAdc.setText("--");
        tvDataLight.setText("--");
        tvDataAuto.setText("--");
        tvDataTime.setText("--");
        tvFrame.setText("--");
    }

    private String modeName(String mode) {
        if (mode == null) return "待机";
        switch (mode) {
            case "A": return "运行中";
            case "M": return "手动中";
            case "S": return "已停车";
            case "I": return "待机";
            default: return mode;
        }
    }

    private String obstacleText(Telemetry t) {
        if (t.obstacleLeft && t.obstacleRight) return "左 右";
        if (t.obstacleLeft) return "左";
        if (t.obstacleRight) return "右";
        return "通畅";
    }

    private void setDistance(float d) {
        if (d < 0f) {
            tvDist.setText("--");
            tvAutoDist.setText("--");
            tvChartDist.setText("--");
            setSafePill("无信号", R.drawable.bg_pill_gray, COLOR_MUTED);
            distanceScale.setValue(-1f);
            tvAutoSafePill.setText("无信号");
            tvAutoSafePill.setBackgroundResource(R.drawable.bg_pill_gray);
            tvAutoSafePill.setTextColor(COLOR_MUTED);
            distanceScaleAuto.setValue(-1f);
            return;
        }
        String s = String.format(Locale.US, "%.1f", d);
        tvDist.setText(s);
        tvAutoDist.setText(s);
        tvChartDist.setText(s);
        distanceScale.setValue(d);
        distanceScaleAuto.setValue(d);
        int safeBg, safeColor; String safeText;
        if (d < 15f) { safeText = "危险"; safeBg = R.drawable.bg_pill_red; safeColor = 0xFFB91C1C; }
        else if (d < 30f) { safeText = "注意"; safeBg = R.drawable.bg_pill_amber; safeColor = COLOR_AMBER_TEXT; }
        else { safeText = "安全"; safeBg = R.drawable.bg_pill_green; safeColor = COLOR_GREEN_TEXT; }
        setSafePill(safeText, safeBg, safeColor);
        tvAutoSafePill.setText(safeText);
        tvAutoSafePill.setBackgroundResource(safeBg);
        tvAutoSafePill.setTextColor(safeColor);
    }

    private void setSafePill(String text, int bg, int color) {
        tvSafePill.setText(text);
        tvSafePill.setBackgroundResource(bg);
        tvSafePill.setTextColor(color);
        tvChartSafe.setText(text);
        tvChartSafe.setBackgroundResource(bg);
        tvChartSafe.setTextColor(color);
    }

    private void updateChartSummary() {
        float peak = chart.peak();
        float low = chart.lowest();
        if (peak < 0) tvChartPeak.setText("峰值 -- · 最小 --");
        else tvChartPeak.setText(String.format(Locale.US, "峰值 %.1f · 最小 %.1f", peak, low));
    }

    private void updateJoyState(char cmd) {
        String text;
        boolean moving = true;
        switch (cmd) {
            case 'F': text = "前进中"; break;
            case 'B': text = "后退中"; break;
            case 'L': text = "左转中"; break;
            case 'R': text = "右转中"; break;
            case 'X': text = "原地左旋"; break;
            case 'Y': text = "原地右旋"; break;
            default: text = "已停止"; moving = false; break;
        }
        tvJoyState.setText(text);
        tvJoyState.setBackgroundResource(moving ? R.drawable.bg_pill_blue : R.drawable.bg_pill_gray);
        tvJoyState.setTextColor(moving ? COLOR_BLUE : COLOR_MUTED);
    }

    private void updateManualHint() {
        if (tvManualHint == null) return;
        long now = System.currentTimeMillis();
        if (now < hintTempUntil) return;
        if (connected && telemetryStale) {
            tvManualHint.setText("遥测超时：控制已锁定并尝试发 S，收到周期帧后恢复");
        } else if (connected && !carRunning) {
            if (startUnconfirmed) {
                tvManualHint.setText("小车实际仍在待机：启动命令未被固件执行，请烧录支持 G/G1 的最新固件或先按 PA15");
            } else {
                tvManualHint.setText("小车待机：点底部「启动」或切换模式即可启动，也可按 PA15");
            }
        } else {
            tvManualHint.setText(MANUAL_HINT_DEFAULT);
        }
    }

    private void showManualHint(String msg, long durationMs) {
        if (tvManualHint == null) return;
        tvManualHint.setText(msg);
        hintTempUntil = System.currentTimeMillis() + durationMs;
        if (hintResetRunnable != null) mainHandler.removeCallbacks(hintResetRunnable);
        hintResetRunnable = () -> {
            hintTempUntil = 0L;
            updateManualHint();
        };
        mainHandler.postDelayed(hintResetRunnable, durationMs);
    }

    private void addEvent(String time, String text, int color) {
        events.add(0, new EventItem(time, text, color));
        while (events.size() > 3) events.remove(events.size() - 1);
        renderEvents();
    }

    private void renderEvents() {
        eventList.removeAllViews();
        tvEventEmpty.setVisibility(events.isEmpty() ? View.VISIBLE : View.GONE);
        for (EventItem e : events) {
            LinearLayout row = new LinearLayout(this);
            row.setOrientation(LinearLayout.HORIZONTAL);
            row.setGravity(Gravity.CENTER_VERTICAL);
            row.setPadding(0, dp(8), 0, dp(8));

            View dot = new View(this);
            dot.setLayoutParams(new LinearLayout.LayoutParams(dp(6), dp(6)));
            GradientDrawable oval = new GradientDrawable();
            oval.setShape(GradientDrawable.OVAL);
            oval.setColor(e.color);
            dot.setBackground(oval);

            TextView time = new TextView(this);
            LinearLayout.LayoutParams timeLp = new LinearLayout.LayoutParams(dp(52), LinearLayout.LayoutParams.WRAP_CONTENT);
            timeLp.leftMargin = dp(10);
            time.setLayoutParams(timeLp);
            time.setText(e.time);
            time.setTextSize(10);
            time.setTextColor(COLOR_SUB);
            time.setTypeface(Typeface.MONOSPACE);

            TextView text = new TextView(this);
            text.setLayoutParams(new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
            text.setText(e.text);
            text.setTextSize(12);
            text.setTextColor(0xFF33475F);
            text.setPadding(dp(10), 0, 0, 0);

            row.addView(dot);
            row.addView(time);
            row.addView(text);
            eventList.addView(row);
        }
    }

    private int dp(int v) {
        return (int) (v * getResources().getDisplayMetrics().density + 0.5f);
    }

    private String shortRunTime(String t) {
        if (t == null) return "--";
        if (t.startsWith("00:") && t.length() >= 12) return t.substring(3, 12);
        return t;
    }

    private String shortTime(String t) {
        if (t == null || t.startsWith("--")) return "--:--:--";
        if (t.length() >= 12) return t.substring(3, 12);
        return t;
    }

    private String nowClock() {
        return clock.format(new Date());
    }

    private void appendTerminal(String text) {
        String line = "[" + nowClock() + "] " + text;
        terminal.append(line).append('\n');
        if (terminal.length() > 20000) terminal.delete(0, terminal.length() - 16000);
        refreshTerminalView();
    }

    /** 串口监视器打开时：调试模式显示 L/R 原始流，普通模式显示原有带时间戳日志；关闭调试立即切回。 */
    private void refreshTerminalView() {
        if (dlgTerminalView == null) return;
        dlgTerminalView.setText(debugMode ? debugTerminal.toString() : terminal.toString());
        if (dlgTerminalScroll != null) {
            dlgTerminalScroll.post(() -> dlgTerminalScroll.fullScroll(View.FOCUS_DOWN));
        }
    }

    // ========================= 语音 =========================

    private void startVoiceInput() {
        if (!connected) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (!canDriveNow()) {
            warnDriveNotReady();
            return;
        }
        try {
            Intent i = new Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH);
            i.putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM);
            i.putExtra(RecognizerIntent.EXTRA_LANGUAGE, "zh-CN");
            i.putExtra(RecognizerIntent.EXTRA_PROMPT, "说：前进 / 后退 / 左转 / 右转 / 停车 / 加速 / 减速 / 自动");
            startActivityForResult(i, REQ_VOICE);
        } catch (ActivityNotFoundException e) {
            toast("手机没有可用的语音识别服务");
        }
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, Intent data) {
        super.onActivityResult(requestCode, resultCode, data);
        if (requestCode != REQ_VOICE || resultCode != RESULT_OK || data == null) return;
        ArrayList<String> list = data.getStringArrayListExtra(RecognizerIntent.EXTRA_RESULTS);
        if (list == null || list.isEmpty()) return;
        handleVoiceText(list.get(0));
    }

    private void handleVoiceText(String text) {
        String s = text.replace(" ", "");
        String action = "";

        if (s.contains("自动")) {
            if (!connected) { toast("请先连接蓝牙串口"); return; }
            if (telemetryStale) { toast("遥测超时，暂不允许切回自动"); return; }
            resetLocalInput(true);
            if (sendCommand("A", true)) {
                manualMode = false;
                if (uiMode != MODE_AUTO) applyModeUiVisual(MODE_AUTO);
                action = "自动模式";
                toast("语音：切换到自动模式");
            }
        } else {
            if (!canDriveNow()) {
                warnDriveNotReady();
                return;
            }
            if (s.contains("停止") || s.contains("停车") || s.contains("停下")) {
                if (sendCommand("S", true)) {
                    resetLocalInput(true);
                    if (uiMode != MODE_MANUAL) applyModeUiVisual(MODE_MANUAL);
                    else { updateJoyState('S'); }
                    action = "停车";
                }
            } else if (s.contains("加速") || s.contains("快一点")) {
                // 非手动状态先 S 刹停接管，再按百分比增加速度；不会保留自动模式的电机输出。
                if (!manualMode) {
                    resetLocalInput(true);
                    if (sendCommand("S", true)) manualMode = true;
                }
                if (uiMode != MODE_MANUAL) applyModeUiVisual(MODE_MANUAL);
                if (currentMotion != 'S') updateJoyState(currentMotion);
                int nextSpeed = clampSpeed(speed + SPEED_STEP);
                setSpeed(nextSpeed, true);
                action = "加速到 " + nextSpeed + "%";
            } else if (s.contains("减速") || s.contains("慢一点")) {
                if (!manualMode) {
                    resetLocalInput(true);
                    if (sendCommand("S", true)) manualMode = true;
                }
                if (uiMode != MODE_MANUAL) applyModeUiVisual(MODE_MANUAL);
                if (currentMotion != 'S') updateJoyState(currentMotion);
                int nextSpeed = clampSpeed(speed - SPEED_STEP);
                setSpeed(nextSpeed, true);
                action = "减速到 " + nextSpeed + "%";
            } else {
                char cmd = 0;
                String name = "";
                if (s.contains("前进") || s.contains("向前") || s.contains("直行")) {
                    cmd = 'F'; name = "前进";
                } else if (s.contains("后退") || s.contains("向后") || s.contains("倒退")) {
                    cmd = 'B'; name = "后退";
                } else if (s.contains("左转") || s.contains("向左")) {
                    cmd = 'L'; name = "左转";
                } else if (s.contains("右转") || s.contains("向右")) {
                    cmd = 'R'; name = "右转";
                }
                if (cmd != 0) {
                    if (uiMode != MODE_MANUAL) applyModeUiVisual(MODE_MANUAL);
                    if (voicePulseActive) {
                        voicePulseActive = false;
                        mainHandler.removeCallbacks(voicePulseStop);
                        sendCommand("S", true);
                        resetLocalInput(true);
                    }
                    if (cmd == 'F' || cmd == 'B') {
                        // 手机语音前后退：临时限速40%，只走约50cm后自动停，随后恢复手动速度。
                        int useSpeed = Math.min(clampSpeed(speed), VOICE_MOVE_SPEED);
                        if (useSpeed < 20) useSpeed = 20;
                        sendCommand("V" + useSpeed, true);
                        if (startMotion(cmd, true, useSpeed)) {
                            voicePulseActive = true;
                            voicePulseCmd = cmd;
                            int durationMs = Math.round(VOICE_MOVE_DISTANCE_CM * 1000f /
                                    (VOICE_FULL_SPEED_CM_S * useSpeed / 100f));
                            mainHandler.removeCallbacks(voicePulseStop);
                            mainHandler.postDelayed(voicePulseStop, Math.max(500, durationMs));
                            action = name + "约50cm（" + useSpeed + "%）";
                        }
                    } else if (startMotion(cmd, true)) {
                        // 转向等其它语音动作仍由 housekeeping 续发，直到说“停车/自动”或切页/断连。
                        action = name;
                    }
                }
            }
        }

        if (action.isEmpty()) {
            toast("没听出控制词或未执行：" + text);
        } else if (!"自动模式".equals(action)) {
            showManualHint("识别：" + text + " → " + action, 2600);
        }
    }

    private void haptic() {
        if (swHaptics != null && swHaptics.isChecked() && btnStop != null) {
            btnStop.performHapticFeedback(HapticFeedbackConstants.VIRTUAL_KEY);
        }
    }

    // ========================= 对话框 =========================

    private void showTerminalDialog() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        int p = dp(16);
        root.setPadding(p, dp(8), p, p);

        ScrollView scroll = new ScrollView(this);
        scroll.setLayoutParams(new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(300)));
        scroll.setFillViewport(true);

        TextView tv = new TextView(this);
        tv.setTextSize(11);
        tv.setTextColor(0xFF33475F);
        tv.setTypeface(Typeface.MONOSPACE);
        tv.setPadding(dp(10), dp(10), dp(10), dp(10));
        tv.setBackgroundResource(R.drawable.bg_card_soft);
        tv.setMinHeight(dp(300));
        tv.setText(debugMode ? debugTerminal.toString() : terminal.toString());
        scroll.addView(tv);

        EditText input = new EditText(this);
        input.setHint("原始命令（≤22 ASCII），如 F / V60 / A / P / D / T1");
        input.setTextSize(13);
        input.setSingleLine(true);
        LinearLayout.LayoutParams ilp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, dp(44));
        ilp.topMargin = dp(10);
        input.setLayoutParams(ilp);

        LinearLayout buttons = new LinearLayout(this);
        buttons.setOrientation(LinearLayout.HORIZONTAL);
        buttons.setGravity(Gravity.END);
        LinearLayout.LayoutParams blp = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT,
                LinearLayout.LayoutParams.WRAP_CONTENT);
        blp.topMargin = dp(8);
        buttons.setLayoutParams(blp);

        TextView clear = new TextView(this);
        clear.setText("清空");
        clear.setTextSize(13);
        clear.setTextColor(COLOR_MUTED);
        clear.setPadding(dp(16), dp(10), dp(16), dp(10));
        clear.setOnClickListener(v -> {
            if (debugMode) debugTerminal.setLength(0);
            else terminal.setLength(0);
            tv.setText("");
        });

        TextView send = new TextView(this);
        send.setText("发送");
        send.setTextSize(13);
        send.setTextColor(0xFFFFFFFF);
        send.setBackgroundResource(R.drawable.bg_btn_primary);
        send.setPadding(dp(20), dp(10), dp(20), dp(10));
        send.setOnClickListener(v -> {
            String s = input.getText().toString().trim();
            if (s.isEmpty()) return;
            if (sendRawLineFromTerminal(s)) input.setText("");
        });

        buttons.addView(clear);
        buttons.addView(send);
        root.addView(scroll);
        root.addView(input);
        root.addView(buttons);
        if (debugMode) {
            // 调试模式只读观测 L/R 原始流；退出调试后恢复原来的输入框、发送/清空按钮与普通日志。
            input.setVisibility(View.GONE);
            buttons.setVisibility(View.GONE);
        }

        AlertDialog dlg = new AlertDialog.Builder(this)
                .setTitle(debugMode ? "串口监视器 · 循迹调试（50 ms）" : "串口监视器")
                .setView(root)
                .setNegativeButton("关闭", null)
                .create();
        dlg.setOnShowListener(d -> {
            dlgTerminalView = tv;
            dlgTerminalScroll = scroll;
            scroll.post(() -> scroll.fullScroll(View.FOCUS_DOWN));
        });
        dlg.setOnDismissListener(d -> {
            dlgTerminalView = null;
            dlgTerminalScroll = null;
        });
        dlg.show();
    }

    /** 串口监视器原始发送也走同一套安全校验；运动仅在小车运行且遥测新鲜时放行。 */
    private boolean sendRawLineFromTerminal(String text) {
        String trimmed = text.trim();
        if (trimmed.isEmpty()) return false;
        String upper = trimmed.toUpperCase(Locale.US);
        if (upper.startsWith("AT")) {
            toast("这是模块 AT 指令：透传链路不会到达模块，固件会回 ERR。请让模块单独进入 AT 模式用 USB-TTL 配置");
            return false;
        }
        boolean ascii = true;
        for (int i = 0; i < trimmed.length(); i++) {
            char c = trimmed.charAt(i);
            if (c < 0x20 || c > 0x7E) { ascii = false; break; }
        }
        if (!ascii || trimmed.getBytes(StandardCharsets.UTF_8).length > MAX_RAW_ASCII) {
            toast("原始命令最多 " + MAX_RAW_ASCII + " 个可打印 ASCII 字符（固件行缓冲 24 字节）");
            return false;
        }
        if (!connected) {
            toast("请先连接蓝牙串口");
            return false;
        }
        char first = upper.charAt(0);
        if ("FBLRXY".indexOf(first) >= 0) {
            if (!canDriveNow()) { warnDriveNotReady(); return false; }
        } else if (first == 'A') {
            if (telemetryStale) { toast("遥测超时，暂不允许切回自动"); return false; }
        }
        if (!sendCommand(trimmed, true)) return false;

        if ("S".equals(upper) || "A".equals(upper)) {
            resetLocalInput(true);
            if ("A".equals(upper)) manualMode = false;
        } else if (upper.length() == 1 && "FBLRXY".indexOf(first) >= 0 && canDriveNow() && isRemoteActive()) {
            currentMotion = first;
            lastDriveSendMs = System.currentTimeMillis();
            if (uiMode == MODE_MANUAL) updateJoyState(first);
        }
        return true;
    }

    /** 客户版“波特率 / AT 设置”入口：保留位置与说明功能，但不再发送假成功命令。 */
    private void showModuleInfoDialog() {
        String msg = "当前链路：经典蓝牙 SPP（RFCOMM）\n"
                + "固件串口：USART3 · 9600 8N1（由模块与 STM32 约定）\n\n"
                + "手机端 SPP 链路没有可调波特率，APP 不能改模块的 UART 时钟；"
                + "已连接的透传链路上发 AT 指令也到不了模块（当前固件会明确回 ERR）。\n\n"
                + "需要修改模块名称、PIN 或波特率时：把模块单独接 USB-TTL（按模块要求进入 AT 模式），"
                + "用电脑串口工具配置；JDY-31 出厂默认 9600，改完断电重启再装回车上。\n\n"
                + "HC-05：AT+UART=9600,0,0（进入 AT 模式的方式以模块手册为准）\n"
                + "JDY-31：AT+BAUD4 对应 9600（其余参数以模块手册为准）";
        new AlertDialog.Builder(this)
                .setTitle("波特率 / AT 设置说明")
                .setMessage(msg)
                .setPositiveButton("我知道了", null)
                .show();
    }

    private void showProtocolDialog() {
        String msg = "下行命令（每行一条）：\n"
                + "F / B  前进 / 后退\n"
                + "L / R  单轮左转 / 右转\n"
                + "X / Y  原地左旋 / 右旋\n"
                + "S  停车并进入/保持手动接管\n"
                + "V0~V100  百分比调速（APP 手动页滑杆 0~100%）；只改手动速度系数，不进入手动、不单独驱动电机。\n"
                + "         固件在数值稳定 150 ms 后掉电保存到内部 Flash，重启恢复；周期帧 vset 回传当前保存值，APP 自动同步滑杆。\n"
                + "A  明确交回自动模式\n"
                + "T1 / T2  自动范围：仅循迹 / 循迹+避障（T0 仅避障已移除）\n"
                + "自动模式速度固定为修改滑块前的原循迹速度；手动速度仍用 V0~V100 独立控制\n"
                + "G / G0  待机时软件启动 → 按当前范围自动运行（等同按 PA15）\n"
                + "G1  待机时软件启动 → 手动待命且已刹停，推杆前不自动行驶\n"
                + "H  软件停止程序 → 刹车并退出运行循环回到待机 I（等同运行中再按一次 PA15）\n"
                + "O1 / O0  开灯 / 关灯；关闭光敏自动灯光并手动覆盖，待机/运行均可用，不进入手动\n"
                + "K1 / K0  循迹调试：K1 暂停普通 JSON 遥测，每 50 ms 输出一行 L:n,R:n（PB13左/PB12右原始电平）；K0 退出并恢复普通遥测\n"
                + "N1 / N0  OCC 原始感知流：N1 暂停普通 JSON，每100 ms输出 O,ms,dist,oL,oR,cmd,spd；N0 退出恢复普通遥测\n"
                + "D  单次测距；P  心跳（只回 PONG，不续期失联计时）\n\n"
                + "安全语义：\n"
                + "1. 底部「启动」是 PA15 的软件切换：待机按下启动（启动中…→已启动），运行中再按一次发 H 停止程序回到待机；也可点自动范围/切模式自动启动。待机接受 G/G1/H/P/D/T/V/A/O0/O1/K1/K0，其他动作回 ERR。\n"
                + "2. 手动模式 2 秒没有新的 F/B/L/R/X/Y/S 命令 → 固件自动刹停并保持 M，不会自行恢复到自动。\n"
                + "3. 本 APP 按住摇杆或语音锁存时每 100 ms 续发当前动作，松手立即发 S（并补一条冗余 S）；切页/断开前也先发 S。\n"
                + "   固件 v2.0 自动模式增加速度滑块控制，语音前后退改为默认40%且约50cm后自动停；自动模式红色停车保持自动页面。\n"
                + "   手动速度（V 设置）独立于自动/循迹固定速度：把 APP 调到 70% 不会改变循迹的 50% 速度。\n"
                + "4. 1.5 秒无周期帧视为遥测超时：停止续发、尝试发 S 并锁定控制，恢复后自动解封。\n\n"
                + "上行：每 200 ms 一行 JSON（mode / cmd / spd / dist / oL / oR / ang / dir / light / adc / auto）；"
                + "事件 e = OBST / CLEAR / TURN / DIST / BATT / HELLO / LINK。\n"
                + "避障/解除事件带 side；转角为时间估算值。\n\n"
                + "模块 AT 配置需在模块单独进入 AT 模式后用电脑 USB-TTL 完成。";
        new AlertDialog.Builder(this)
                .setTitle("协议与使用说明")
                .setMessage(msg)
                .setPositiveButton("我知道了", null)
                .show();
    }

    private void toast(String s) {
        Toast.makeText(this, s, Toast.LENGTH_SHORT).show();
    }

    @Override
    protected void onPause() {
        super.onPause();
        if (debugMode) leaveDebugMode(false);
        if (occActive) finishOccMapping(true);
        // 退到后台/切到系统语音界面时立即刹停，不在后台继续续发摇杆或语音动作。
        if (currentMotion != 'S') {
            if (connected && bt.isConnected() && !telemetryStale) {
                try {
                    bt.write("S");
                    appendTerminal("[SAFE] 离开前台已发送 S 刹停");
                } catch (Exception ignored) { }
            }
            resetLocalInput(true);
            updateJoyState('S');
            updateManualHint();
        }
    }

    @Override
    public void onBackPressed() {
        if (pageSettings.getVisibility() == View.VISIBLE) {
            closeSettings();
        } else if (page != PAGE_REMOTE) {
            setPage(PAGE_REMOTE);
        } else {
            super.onBackPressed();
        }
    }

    @Override
    protected void onDestroy() {
        stopHousekeeping();
        if (hintResetRunnable != null) mainHandler.removeCallbacks(hintResetRunnable);
        if (mappingActive) finishMapping(false);
        if (occActive) finishOccMapping(false);
        leaveDebugMode(false);
        if (bt.isConnected()) {
            // 主动退出前先刹停；进程被直接杀时由固件 2 秒失联保护兜底。
            try { bt.write("S"); } catch (Exception ignored) { }
        }
        bt.disconnect();
        mainHandler.removeCallbacksAndMessages(null);
        if (receiverRegistered) {
            try { unregisterReceiver(foundReceiver); } catch (Exception ignored) { }
            receiverRegistered = false;
        }
        super.onDestroy();
    }

    private static class EventItem {
        final String time;
        final String text;
        final int color;

        EventItem(String time, String text, int color) {
            this.time = time;
            this.text = text;
            this.color = color;
        }
    }

    private static class SavedMap {
        final String name;
        final String time;
        final List<TrackMapView.Pt> points;
        final float distanceCm;

        SavedMap(String name, String time, List<TrackMapView.Pt> points, float distanceCm) {
            this.name = name;
            this.time = time;
            this.points = points;
            this.distanceCm = distanceCm;
        }
    }
}
