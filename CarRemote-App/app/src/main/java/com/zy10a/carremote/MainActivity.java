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

import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * 蓝白简洁版 UI（客户改版）：自动模式 / 手动遥控 / 运行数据 / 设置。
 *
 * <p>界面、配色、布局和功能形态沿用客户版本；底层蓝牙、遥测、状态安全全部使用本仓库的可靠实现，
 * 并适配当前固件的新语义：</p>
 * <ul>
 *   <li>待机可用底部「启动」/切换模式自动范围软件启动（G/G1，等同按 PA15）；mode=I/S 时动作命令仍拒收，APP 同步锁定摇杆/语音动作。</li>
 *   <li>Vnn 只调速不接管。APP 每次从静止起步先发 V档位 再发方向；换档时重发当前动作。</li>
 *   <li>按住摇杆 / 语音锁存期间，由 APP 每 500 ms 续发当前动作；松手立即 S。P 不续期固件失联计时。</li>
 *   <li>固件 2 秒无新动作自动刹停并保持 M；APP 切到数据/设置或退出前先发 S。</li>
 *   <li>1.5 秒没有周期遥测：停止续发、尝试发 S、锁定控制，恢复周期帧后自动解封。</li>
 * </ul>
 */
public class MainActivity extends Activity {

    private static final int REQ_BT = 101;
    private static final int REQ_VOICE = 102;

    private static final int PAGE_REMOTE = 0;
    private static final int PAGE_DATA = 1;
    private static final int MODE_AUTO = 0;
    private static final int MODE_MANUAL = 1;

    /** 客户改版速度档位：慢 / 快。 */
    private static final int SPEED_SLOW = 60;
    private static final int SPEED_FAST = 100;

    private static final int MAX_RAW_ASCII = 22;
    private static final long HOUSEKEEPING_MS = 500;
    private static final long TELEMETRY_TIMEOUT_MS = 1500;
    private static final long PING_INTERVAL_MS = 2000;
    private static final long AUTO_MODE_GRACE_MS = 1000;
    private static final long START_CONFIRM_TIMEOUT_MS = 1800;
    private static final String MANUAL_HINT_DEFAULT = "推摇杆或点「语音」说话才动 · 松手停车";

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
            tvObstacle, tvLight, tvAdc, tvJoyState, tvManualHint;
    private TextView speedSlow, speedFast;
    private View connDot, btnConnect, btnSettings, segAuto, segManual, autoScroll, manualBody,
            optT2, optT1, optT0, radioT2, radioT1, radioT0, btnStart, btnStop, btnVoice, btnMeasure,
            tabRemote, tabData;
    private ImageView imgTabRemote, imgTabData;
    private TextView tvTabRemote, tvTabData;
    private DistanceScaleView distanceScale;
    private DroneStickView stick;

    // 数据页
    private TextView tvChartDist, tvChartSafe, tvChartPeak, tvDataMode, tvDataCmd, tvDataSpd,
            tvDataAngle, tvDataAdc, tvDataLight, tvDataAuto, tvDataTime, tvFrame,
            tvEventEmpty, tvBannerText;
    private View pageRemote, pageData, pageSettings, btnPause, dataBanner, btnBackToRemote;
    private DistanceChartView chart;
    private LinearLayout eventList;

    // 设置页
    private View btnBack, btnDone, btnSetDisconnect, rowTerminal, rowAt, rowProtocol;
    private TextView tvSetDevName, tvSetDevState, tvSensValue;
    private SeekBar seekSens;
    private Switch swKeepOn, swHaptics;
    private View setDot;

    // 支撑层
    private final BluetoothService bt = new BluetoothService();
    private BluetoothAdapter btAdapter;
    private final Map<String, BluetoothDevice> devices = new LinkedHashMap<>();
    private SharedPreferences prefs;

    private int page = PAGE_REMOTE;
    private int uiMode = MODE_AUTO;
    private int scope = 2;
    private int speed = SPEED_SLOW;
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

    /** APP 认为固件正在执行、需要续发的动作；松手/停止/切页后必须回到 S。 */
    private char currentMotion = 'S';
    private long lastRejectToastMs = 0L;
    private long lastInactiveWarnMs = 0L;
    private long hintTempUntil = 0L;
    private long startPendingSince = 0L;
    /** G/G1 发出后长时间仍收到待机或直接收到 ERR：提示检查固件版本/烧录。 */
    private boolean startUnconfirmed = false;
    private Runnable hintResetRunnable;

    private final List<EventItem> events = new ArrayList<>();
    private final StringBuilder terminal = new StringBuilder();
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
                    resetLocalInput(true);
                    refreshConnUi();
                    updateManualHint();
                    appendTerminal("[LINK] 蓝牙串口已连接");
                    addEvent(nowClock(), "链路已连接", COLOR_GREEN);
                    startHousekeeping();
                    // 握手只同步自动范围；T 不进入手动，待机也允许。
                    sendCommand("T" + scope, true);
                    break;
                case BluetoothService.MSG_DISCONNECTED: {
                    boolean hadLink = connected || connecting;
                    connecting = false;
                    connected = false;
                    telemetryStale = false;
                    carRunning = false;
                    manualMode = false;
                    lastFwMode = "";
                    startPendingSince = 0L;
                    startUnconfirmed = false;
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
     * 500 ms 节拍：续发按住中的动作、低频 P 探测、遥测看门狗。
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

                if (!telemetryStale && lastTelemetryMs > 0L
                        && now - lastTelemetryMs > TELEMETRY_TIMEOUT_MS) {
                    handleTelemetryTimeout();
                }
                if (startPendingSince > 0L && !carRunning
                        && now - startPendingSince > START_CONFIRM_TIMEOUT_MS) {
                    handleStartNotConfirmed("小车仍在上报待机（未进入 A/M），G/G1 未被旧固件执行");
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
        speedSlow = findViewById(R.id.speedSlow);
        speedFast = findViewById(R.id.speedFast);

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
        pageRemote = findViewById(R.id.pageRemote);
        pageData = findViewById(R.id.pageData);
        pageSettings = findViewById(R.id.pageSettings);

        tabRemote = findViewById(R.id.tabRemote);
        tabData = findViewById(R.id.tabData);
        imgTabRemote = findViewById(R.id.imgTabRemote);
        imgTabData = findViewById(R.id.imgTabData);
        tvTabRemote = findViewById(R.id.tvTabRemote);
        tvTabData = findViewById(R.id.tvTabData);

        distanceScale = findViewById(R.id.distanceScale);
        stick = findViewById(R.id.stick);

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
        setDot = findViewById(R.id.setDot);
    }

    private void restorePrefs() {
        scope = prefs.contains("auto_scope") ? prefs.getInt("auto_scope", 2)
                : prefs.getInt("auto_scope_index", 2);
        if (scope < 0 || scope > 2) scope = 2;
        int savedSpeed = prefs.getInt("speed", SPEED_SLOW);
        speed = savedSpeed >= 80 ? SPEED_FAST : SPEED_SLOW;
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
        tabData.setOnClickListener(v -> setPage(PAGE_DATA));
        btnBackToRemote.setOnClickListener(v -> setPage(PAGE_REMOTE));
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

        rowTerminal.setOnClickListener(v -> showTerminalDialog());
        rowAt.setOnClickListener(v -> showModuleInfoDialog());
        rowProtocol.setOnClickListener(v -> showProtocolDialog());

        speedSlow.setOnClickListener(v -> setSpeed(SPEED_SLOW, true));
        speedFast.setOnClickListener(v -> setSpeed(SPEED_FAST, true));

        stick.setOnStickListener(new DroneStickView.OnStickListener() {
            @Override
            public void onStick(float x, float y) {
                if (!connected || telemetryStale || !carRunning) {
                    warnDriveNotReady();
                    return;
                }
                float mag = (float) Math.sqrt(x * x + y * y);
                char cmd;
                if (mag < deadzone) {
                    cmd = 'S';
                } else if (Math.abs(y) > Math.abs(x) * 1.15f) {
                    cmd = y < 0 ? 'F' : 'B';
                } else {
                    cmd = x < 0 ? 'L' : 'R';
                }
                if (cmd == currentMotion) return;

                if (cmd == 'S') {
                    // 回到死区必须刹停；即使这一帧写失败也立即停止后续续发，不再续发旧动作。
                    sendCommand("S", true);
                    currentMotion = 'S';
                    lastDriveSendMs = System.currentTimeMillis();
                    updateJoyState('S');
                } else if (startMotion(cmd, true)) {
                    haptic();
                }
            }

            @Override
            public void onRelease() {
                stick.reset();
                if (currentMotion != 'S') {
                    if (connected && bt.isConnected() && !telemetryStale) {
                        sendCommand("S", true);
                        haptic();
                    }
                    currentMotion = 'S';
                    lastDriveSendMs = System.currentTimeMillis();
                }
                updateJoyState('S');
            }
        });
    }

    // ========================= 页面 / 模式 =========================

    private boolean isRemoteActive() {
        return page == PAGE_REMOTE && pageSettings.getVisibility() != View.VISIBLE;
    }

    private void setPage(int p) {
        if (p == PAGE_DATA && currentMotion != 'S') {
            // 去数据页前先刹停，且不再续发；回到遥控页也不会自动恢复旧动作。
            if (connected && bt.isConnected() && !telemetryStale) sendCommand("S", true);
            resetLocalInput(true);
        }
        page = p;
        pageRemote.setVisibility(p == PAGE_REMOTE ? View.VISIBLE : View.GONE);
        pageData.setVisibility(p == PAGE_DATA ? View.VISIBLE : View.GONE);

        boolean data = p == PAGE_DATA;
        imgTabRemote.setColorFilter(getColor(data ? R.color.sub : R.color.blue));
        imgTabData.setColorFilter(getColor(data ? R.color.blue : R.color.sub));
        tvTabRemote.setTextColor(getColor(data ? R.color.sub : R.color.blue));
        tvTabData.setTextColor(getColor(data ? R.color.blue : R.color.sub));

        if (data) {
            tvBannerText.setText("手动遥控已暂停并刹停 · 返回遥控后继续");
            dataBanner.setVisibility(uiMode == MODE_MANUAL ? View.VISIBLE : View.GONE);
        } else {
            dataBanner.setVisibility(View.GONE);
            updateManualHint();
        }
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

    /** 底部「启动」：待机时等同按一次 PA15；自动页走 G 自动运行，手动页走 G1 手动待命。 */
    private void startCarFromUi() {
        if (!connected || !bt.isConnected()) {
            toast("请先连接蓝牙串口");
            return;
        }
        if (telemetryStale) {
            toast("遥测超时，暂不允许启动；请检查小车供电和蓝牙模块");
            return;
        }
        if (carRunning) {
            toast("小车已经启动（" + modeName(lastFwMode) + "）");
            return;
        }
        resetLocalInput(true);
        if (uiMode == MODE_MANUAL) {
            if (sendCommand("G1", true)) {
                markStartPending();
                toast("启动请求已发送：手动待命，推摇杆开始控制");
                showManualHint("启动请求已发送：手动待命（M）· 推摇杆开始控制", 2200);
            }
        } else if (sendCommand("T" + scope, true) && sendCommand("G", true)) {
            markStartPending();
            toast("启动请求已发送：自动运行 · " + scopeName(scope));
        }
    }

    private void markStartPending() {
        startPendingSince = System.currentTimeMillis();
        startUnconfirmed = false;
    }

    private void handleStartNotConfirmed(String why) {
        startPendingSince = 0L;
        startUnconfirmed = true;
        String msg = "启动未生效：" + why + "。请确认已烧录支持 G/G1 的最新固件（不能只更新 APP），" +
                "或先按一次车上 PA15 启动。";
        appendTerminal("[WARN] " + msg);
        addEvent(nowClock(), "启动未生效 · 请检查固件版本", COLOR_RED);
        toast(msg);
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
        stick.reset();
        updateJoyState('S');
    }

    private void stopToManualPage() {
        if (!connected) {
            toast("请先连接蓝牙串口");
            return;
        }
        boolean sent = sendCommand("S", true);
        resetLocalInput(true);
        if (page != PAGE_REMOTE) setPage(PAGE_REMOTE);
        if (uiMode != MODE_MANUAL) {
            applyModeUiVisual(MODE_MANUAL);
        } else {
            stick.reset();
            updateJoyState('S');
        }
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
        scope = Math.max(0, Math.min(2, s));
        prefs.edit().putInt("auto_scope", scope).apply();
        optT0.setBackgroundResource(scope == 0 ? R.drawable.bg_range_selected : R.drawable.bg_range_normal);
        optT1.setBackgroundResource(scope == 1 ? R.drawable.bg_range_selected : R.drawable.bg_range_normal);
        optT2.setBackgroundResource(scope == 2 ? R.drawable.bg_range_selected : R.drawable.bg_range_normal);
        radioT0.setBackgroundResource(scope == 0 ? R.drawable.bg_radio_on : R.drawable.bg_radio_off);
        radioT1.setBackgroundResource(scope == 1 ? R.drawable.bg_radio_on : R.drawable.bg_radio_off);
        radioT2.setBackgroundResource(scope == 2 ? R.drawable.bg_radio_on : R.drawable.bg_radio_off);
        tvAutoSub.setText(scopeName(scope) + " · 200 ms 回传");
        if (send) sendCommand("T" + scope, true);
    }

    private String scopeName(int s) {
        switch (s) {
            case 0: return "仅避障";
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
        int sel = speed >= 80 ? 1 : 0;
        TextView[] opts = {speedSlow, speedFast};
        for (int i = 0; i < opts.length; i++) {
            boolean on = i == sel;
            opts[i].setBackgroundResource(on ? R.drawable.bg_seg_selected : 0);
            opts[i].setTextColor(getColor(on ? R.color.blue : R.color.muted));
        }
    }

    /** 慢=60% / 快=100%。固件只认速度系数；正在执行动作时重发当前动作使新速度立即生效。 */
    private void setSpeed(int v, boolean send) {
        speed = v >= 80 ? SPEED_FAST : SPEED_SLOW;
        prefs.edit().putInt("speed", speed).apply();
        applySpeedUi();
        if (send && connected && bt.isConnected() && !telemetryStale) {
            if (sendCommand("V" + speed, true)) {
                if (currentMotion != 'S' && isRemoteActive()) {
                    sendCommand(String.valueOf(currentMotion), true);
                }
            }
        }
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
        ((TextView) btnStart).setText(running ? "已启动" : "启动");
        btnStart.setAlpha(running ? 0.55f : 1f);
    }

    private void safeDisconnect(boolean log) {
        if (connected && bt.isConnected()) {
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
            if (log) appendTerminal("[TX] " + cmd);
            return true;
        } catch (Exception e) {
            appendTerminal("[ERR] 发送失败: " + e.getMessage());
            return false;
        }
    }

    /** 从静止起步先发当前速度档；方向改变只发新方向。只在 canDriveNow 时调用。 */
    private boolean startMotion(char cmd, boolean log) {
        if (cmd == 'S' || !canDriveNow()) return false;
        boolean fromRest = currentMotion == 'S';
        if (fromRest) {
            if (!sendCommand("V" + speed, true)) return false;
        }
        if (!sendCommand(String.valueOf(cmd), log)) return false;
        currentMotion = cmd;
        lastDriveSendMs = System.currentTimeMillis();
        updateJoyState(cmd);
        return true;
    }

    private void resetLocalInput(boolean resetView) {
        currentMotion = 'S';
        lastDriveSendMs = System.currentTimeMillis();
        if (resetView && stick != null) stick.reset();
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
                long now = System.currentTimeMillis();
                if (now - lastRejectToastMs > 1200) {
                    lastRejectToastMs = now;
                    toast("小车返回 ERR：命令被拒绝。待机可点「启动」/切换模式自动启动，或检查命令格式");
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
            appendTerminal("[RX] " + line);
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
        addEvent(shortTime(t.time), text, color);
        appendTerminal("[EVENT] " + text);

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
        if ("M".equals(lastFwMode)) {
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
        tvAdc.setText(String.valueOf(t.adc));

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

        if (t.autoScope >= 0 && t.autoScope <= 2 && t.autoScope != scope) {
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
        setDistance(-1f);
        tvObstacle.setText("--");
        tvObstacle.setTextColor(COLOR_MUTED);
        tvLight.setText("--");
        tvLight.setTextColor(COLOR_MUTED);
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
            return;
        }
        String s = String.format(Locale.US, "%.1f", d);
        tvDist.setText(s);
        tvAutoDist.setText(s);
        tvChartDist.setText(s);
        distanceScale.setValue(d);
        if (d < 15f) setSafePill("危险", R.drawable.bg_pill_red, 0xFFB91C1C);
        else if (d < 30f) setSafePill("注意", R.drawable.bg_pill_amber, COLOR_AMBER_TEXT);
        else setSafePill("安全", R.drawable.bg_pill_green, COLOR_GREEN_TEXT);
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
        if (dlgTerminalView != null) {
            dlgTerminalView.setText(terminal.toString());
            if (dlgTerminalScroll != null) {
                dlgTerminalScroll.post(() -> dlgTerminalScroll.fullScroll(View.FOCUS_DOWN));
            }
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
                    else { stick.reset(); updateJoyState('S'); }
                    action = "停车";
                }
            } else if (s.contains("加速") || s.contains("快一点")) {
                // 客户交互：非手动状态先 S 刹停接管，再切手动快档；不会保留自动模式的电机输出。
                if (!manualMode) {
                    resetLocalInput(true);
                    if (sendCommand("S", true)) manualMode = true;
                }
                if (uiMode != MODE_MANUAL) applyModeUiVisual(MODE_MANUAL);
                if (currentMotion != 'S') updateJoyState(currentMotion);
                setSpeed(SPEED_FAST, true);
                action = "加速到 " + SPEED_FAST + "%（手动快档）";
            } else if (s.contains("减速") || s.contains("慢一点")) {
                if (!manualMode) {
                    resetLocalInput(true);
                    if (sendCommand("S", true)) manualMode = true;
                }
                if (uiMode != MODE_MANUAL) applyModeUiVisual(MODE_MANUAL);
                if (currentMotion != 'S') updateJoyState(currentMotion);
                setSpeed(SPEED_SLOW, true);
                action = "减速到 " + SPEED_SLOW + "%（手动慢档）";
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
                    // 语音动作由 housekeeping 续发，直到说“停车/自动”或切页/断连。
                    if (startMotion(cmd, true)) action = name;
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
        tv.setText(terminal.toString());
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
            terminal.setLength(0);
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

        AlertDialog dlg = new AlertDialog.Builder(this)
                .setTitle("串口监视器")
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
                + "V0~V100  只调速，不进入手动、不单独驱动电机\n"
                + "A  明确交回自动模式\n"
                + "T0 / T1 / T2  自动范围：仅避障 / 仅循迹 / 循迹+避障\n"
                + "G / G0  待机时软件启动 → 按当前范围自动运行（等同按 PA15）\n"
                + "G1  待机时软件启动 → 手动待命且已刹停，推杆前不自动行驶\n"
                + "D  单次测距；P  心跳（只回 PONG，不续期失联计时）\n\n"
                + "安全语义：\n"
                + "1. 待机（I）或已停车（S）可点底部「启动」、切换模式/自动范围自动启动，也可按车上 PA15；待机接受 G/G1/P/D/T/V/A，其他动作回 ERR。\n"
                + "2. 手动模式 2 秒没有新的 F/B/L/R/X/Y/S 命令 → 固件自动刹停并保持 M，不会自行恢复到自动。\n"
                + "3. 本 APP 按住摇杆或语音锁存时每 500 ms 续发当前动作，松手立即发 S；切页/断开前也先发 S。\n"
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
        } else if (page == PAGE_DATA) {
            setPage(PAGE_REMOTE);
        } else {
            super.onBackPressed();
        }
    }

    @Override
    protected void onDestroy() {
        stopHousekeeping();
        if (hintResetRunnable != null) mainHandler.removeCallbacks(hintResetRunnable);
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
}
