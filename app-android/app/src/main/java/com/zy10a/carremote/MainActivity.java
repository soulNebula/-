package com.zy10a.carremote;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.Message;
import android.text.SpannableString;
import android.text.Spanned;
import android.text.SpannableStringBuilder;
import android.text.method.ScrollingMovementMethod;
import android.text.style.ForegroundColorSpan;
import android.view.MotionEvent;
import android.view.View;
import android.widget.AdapterView;
import android.widget.Button;
import android.widget.EditText;
import android.widget.SeekBar;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * 智能小车蓝牙遥控终端。
 * 协议见 docs/蓝牙数据协议.md；功能范围见 docs/智能小车功能.docx。
 */
public class MainActivity extends Activity {

    private static final int REQ_BT = 101;

    private TextView tvStatus, tvConnHint, tvMode, tvCmd, tvSpeedVal, tvDist, tvObs,
            tvLight, tvAdc, tvAngle, tvTime, tvDistHint, tvSpeedLabel, tvTerminal;
    private Button btnConnect, btnDevices, btnAtSet, btnAtQuery, btnSend;
    private Spinner spinnerBaud, spinnerModule, spinnerBaudAt, spinnerFilter;
    private EditText etSend;
    private SeekBar seekSpeed;
    private JoystickView joystick;

    private BluetoothAdapter btAdapter;
    private final BluetoothService bt = new BluetoothService();
    private final Map<String, BluetoothDevice> devices = new LinkedHashMap<>();
    private SharedPreferences prefs;

    private final SpannableStringBuilder terminal = new SpannableStringBuilder();
    private int speed = 70;
    private boolean manual = false;
    private boolean scanning = false;
    private final SimpleDateFormat clock = new SimpleDateFormat("HH:mm:ss", Locale.US);

    private final Handler mainHandler = new Handler(Looper.getMainLooper()) {
        @Override
        public void handleMessage(Message msg) {
            switch (msg.what) {
                case BluetoothService.MSG_CONNECTED:
                    setConnectedUI(true, "已连接");
                    appendTerminal("[LINK] 蓝牙串口已连接", Color.parseColor("#2DD4BF"));
                    startHeartbeat();
                    break;
                case BluetoothService.MSG_DISCONNECTED:
                    setConnectedUI(false, "未连接");
                    appendTerminal("[LINK] 蓝牙串口已断开", Color.parseColor("#8FA3B8"));
                    stopHeartbeat();
                    break;
                case BluetoothService.MSG_LINE:
                    onSerialLine(msg.getData().getString(BluetoothService.KEY_LINE));
                    break;
                case BluetoothService.MSG_ERROR:
                    appendTerminal("[ERR] " + msg.getData().getString(BluetoothService.KEY_ERROR),
                            Color.parseColor("#F87171"));
                    break;
                default:
                    break;
            }
        }
    };

    private final Runnable heartbeat = new Runnable() {
        @Override
        public void run() {
            if (bt.isConnected() && manual) {
                try {
                    bt.write("P");
                } catch (Exception ignored) { }
            }
            mainHandler.postDelayed(this, 800);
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

        bindViews();
        prefs = getSharedPreferences("car_remote", MODE_PRIVATE);
        btAdapter = BluetoothAdapter.getDefaultAdapter();

        spinnerBaud.setSelection(prefs.getInt("baud_index", 0));
        spinnerModule.setSelection(prefs.getInt("module_index", 0));
        spinnerBaudAt.setSelection(spinnerBaud.getSelectedItemPosition());

        tvTerminal.setMovementMethod(ScrollingMovementMethod.getInstance());
        appendTerminal("[INFO] 固件默认 9600 8N1；先配对蓝牙模块再连接。", Color.parseColor("#8FA3B8"));

        setupListeners();
        registerReceiver(foundReceiver, new IntentFilter(BluetoothDevice.ACTION_FOUND));
        if (!hasPermissions()) requestPermissions();
    }

    @Override
    protected void onDestroy() {
        stopHeartbeat();
        bt.disconnect();
        try { unregisterReceiver(foundReceiver); } catch (Exception ignored) { }
        super.onDestroy();
    }

    private void bindViews() {
        tvStatus = findViewById(R.id.tvStatus);
        tvConnHint = findViewById(R.id.tvConnHint);
        tvMode = findViewById(R.id.tvMode);
        tvCmd = findViewById(R.id.tvCmd);
        tvSpeedVal = findViewById(R.id.tvSpeedVal);
        tvDist = findViewById(R.id.tvDist);
        tvObs = findViewById(R.id.tvObs);
        tvLight = findViewById(R.id.tvLight);
        tvAdc = findViewById(R.id.tvAdc);
        tvAngle = findViewById(R.id.tvAngle);
        tvTime = findViewById(R.id.tvTime);
        tvDistHint = findViewById(R.id.tvDistHint);
        tvSpeedLabel = findViewById(R.id.tvSpeedLabel);
        tvTerminal = findViewById(R.id.tvTerminal);
        btnConnect = findViewById(R.id.btnConnect);
        btnDevices = findViewById(R.id.btnDevices);
        btnAtSet = findViewById(R.id.btnAtSet);
        btnAtQuery = findViewById(R.id.btnAtQuery);
        btnSend = findViewById(R.id.btnSend);
        spinnerBaud = findViewById(R.id.spinnerBaud);
        spinnerModule = findViewById(R.id.spinnerModule);
        spinnerBaudAt = findViewById(R.id.spinnerBaudAt);
        spinnerFilter = findViewById(R.id.spinnerFilter);
        etSend = findViewById(R.id.etSend);
        seekSpeed = findViewById(R.id.seekSpeed);
        joystick = findViewById(R.id.joystick);
    }

    private void setupListeners() {
        btnConnect.setOnClickListener(v -> {
            if (bt.isConnected()) {
                bt.disconnect();
            } else {
                if (!hasPermissions()) { requestPermissions(); return; }
                if (btAdapter == null || !btAdapter.isEnabled()) {
                    Toast.makeText(this, "请先打开手机蓝牙", Toast.LENGTH_SHORT).show();
                    return;
                }
                showDeviceDialog();
            }
        });

        btnDevices.setOnClickListener(v -> {
            if (!hasPermissions()) { requestPermissions(); return; }
            showDeviceDialog();
        });

        spinnerBaud.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override
            public void onItemSelected(AdapterView<?> parent, View view, int pos, long id) {
                prefs.edit().putInt("baud_index", pos).apply();
                spinnerBaudAt.setSelection(pos);
                tvConnHint.setText("当前选择 " + selectedBaud() +
                        " 8N1。固件默认 9600，波特率不匹配会收到乱码。");
            }
            @Override public void onNothingSelected(AdapterView<?> parent) { }
        });

        spinnerModule.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override
            public void onItemSelected(AdapterView<?> parent, View view, int pos, long id) {
                prefs.edit().putInt("module_index", pos).apply();
            }
            @Override public void onNothingSelected(AdapterView<?> parent) { }
        });

        findViewById(R.id.btnAuto).setOnClickListener(v -> {
            sendCommand("A");
            manual = false;
            Toast.makeText(this, "已交回自动避障", Toast.LENGTH_SHORT).show();
        });

        findViewById(R.id.btnManual).setOnClickListener(v -> {
            sendCommand("V" + speed);
            manual = true;
            Toast.makeText(this, "手动模式：摇杆或方向键控制", Toast.LENGTH_SHORT).show();
        });

        findViewById(R.id.btnStopAll).setOnClickListener(v -> sendCommand("S"));

        joystick.setOnDirectionListener(cmd -> {
            sendCommand(String.valueOf(cmd));
            if (cmd != 'S') manual = true;
        });

        holdButton(R.id.btnF, "F");
        holdButton(R.id.btnB, "B");
        holdButton(R.id.btnL, "L");
        holdButton(R.id.btnR, "R");
        holdButton(R.id.btnSpinL, "X");
        holdButton(R.id.btnSpinR, "Y");

        seekSpeed.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar s, int p, boolean fromUser) {
                speed = p;
                tvSpeedLabel.setText("速度 " + speed + "%");
            }
            @Override public void onStartTrackingTouch(SeekBar s) { }
            @Override public void onStopTrackingTouch(SeekBar s) {
                sendCommand("V" + speed);
                manual = true;
            }
        });

        btnAtSet.setOnClickListener(v -> {
            sendCommand(atSetCommand());
            Toast.makeText(this, "已透传 AT 设置命令，请看终端回复", Toast.LENGTH_SHORT).show();
        });
        btnAtQuery.setOnClickListener(v -> sendCommand(atQueryCommand()));

        btnSend.setOnClickListener(v -> {
            String text = etSend.getText().toString().trim();
            if (text.isEmpty()) {
                Toast.makeText(this, "请输入命令", Toast.LENGTH_SHORT).show();
                return;
            }
            sendCommand(text);
            etSend.setText("");
        });

        findViewById(R.id.btnClear).setOnClickListener(v -> {
            terminal.clear();
            tvTerminal.setText("");
        });

        holdClick(R.id.btnQF, "F");
        holdClick(R.id.btnQB, "B");
        holdClick(R.id.btnQS, "S");
        holdClick(R.id.btnQA, "A");
        holdClick(R.id.btnQP, "P");
    }

    /** 方向键：按下发命令，松手停车。 */
    private void holdButton(int id, String cmd) {
        findViewById(id).setOnTouchListener((v, e) -> {
            if (e.getAction() == MotionEvent.ACTION_DOWN) {
                sendCommand(cmd);
                manual = true;
            } else if (e.getAction() == MotionEvent.ACTION_UP ||
                    e.getAction() == MotionEvent.ACTION_CANCEL) {
                sendCommand("S");
            }
            return true;
        });
    }

    private void holdClick(int id, String cmd) {
        findViewById(id).setOnClickListener(v -> sendCommand(cmd));
    }

    private String selectedBaud() {
        return spinnerBaud.getSelectedItem() == null ? "9600" : spinnerBaud.getSelectedItem().toString();
    }

    private String atSetCommand() {
        String module = spinnerModule.getSelectedItem().toString();
        String baud = spinnerBaudAt.getSelectedItem().toString();
        if (module.startsWith("JDY")) {
            int code;
            switch (baud) {
                case "19200": code = 5; break;
                case "38400": code = 6; break;
                case "57600": code = 7; break;
                case "115200": code = 8; break;
                default: code = 4; break;
            }
            return "AT+BAUD" + code;
        }
        return "AT+UART=" + baud + ",0,0";
    }

    private String atQueryCommand() {
        String module = spinnerModule.getSelectedItem().toString();
        return module.startsWith("JDY") ? "AT+BAUD" : "AT+UART?";
    }

    private void sendCommand(String cmd) {
        if (!bt.isConnected()) {
            Toast.makeText(this, "请先连接蓝牙串口", Toast.LENGTH_SHORT).show();
            return;
        }
        try {
            bt.write(cmd);
            if (!cmd.equals("P")) {
                appendTerminal("[TX] " + cmd, Color.parseColor("#2DD4BF"));
            }
        } catch (Exception e) {
            appendTerminal("[ERR] 发送失败: " + e.getMessage(), Color.parseColor("#F87171"));
        }
    }

    private void startHeartbeat() {
        mainHandler.removeCallbacks(heartbeat);
        mainHandler.postDelayed(heartbeat, 800);
    }

    private void stopHeartbeat() {
        mainHandler.removeCallbacks(heartbeat);
    }

    private void onSerialLine(String line) {
        if (line == null || line.isEmpty()) return;
        Telemetry t = Telemetry.parse(line);
        int filter = spinnerFilter.getSelectedItemPosition();
        int color = Color.parseColor("#8FA3B8");

        if (t != null) {
            if (t.isPeriod) {
                color = Color.parseColor("#38BDF8");
                updateDashboard(t);
            } else {
                color = Color.parseColor("#FBBF24");
                appendTerminal("[EVENT] " + Telemetry.eventText(t.event) +
                        (t.side.isEmpty() ? "" : " " + t.side) +
                        (t.deg > 0 ? " " + t.deg + "°" : ""), color);
            }
        } else {
            color = Color.parseColor("#A8B6C6");
        }

        boolean show = filter == 0 ||
                (filter == 1 && t != null && t.isPeriod) ||
                (filter == 2 && t != null && t.isEvent) ||
                (filter == 3 && t == null);
        if (show) {
            if (t == null || t.isPeriod) appendTerminal("[RX] " + line, color);
        }
    }

    private void updateDashboard(Telemetry t) {
        tvMode.setText(Telemetry.modeText(t.mode));
        tvCmd.setText(Telemetry.cmdText(t.cmd));
        tvSpeedVal.setText(String.valueOf(t.speed));

        if (t.distance < 0) {
            tvDist.setText("无信号");
            tvDist.setTextColor(Color.parseColor("#8FA3B8"));
            tvDistHint.setText("超声波无信号：检查 PA0(TRIG)/PA1(ECHO) 与 5V 供电");
        } else {
            tvDist.setText(String.format(Locale.US, "%.1f", t.distance));
            if (t.distance < 15f) {
                tvDist.setTextColor(Color.parseColor("#F87171"));
                tvDistHint.setText("距离 < 15cm：急停");
            } else if (t.distance < 30f) {
                tvDist.setTextColor(Color.parseColor("#FBBF24"));
                tvDistHint.setText("距离 15~30cm：降速 50%");
            } else {
                tvDist.setTextColor(Color.parseColor("#2DD4BF"));
                tvDistHint.setText("距离 > 30cm：继续前进");
            }
        }

        String obs = "";
        if (t.obstacleLeft) obs += "左 ";
        if (t.obstacleRight) obs += "右 ";
        tvObs.setText(obs.isEmpty() ? "通畅" : obs.trim());
        tvObs.setTextColor(obs.isEmpty() ? Color.parseColor("#2DD4BF") : Color.parseColor("#F87171"));

        tvLight.setText(t.light ? "亮" : "灭");
        tvLight.setTextColor(t.light ? Color.parseColor("#FBBF24") : Color.parseColor("#8FA3B8"));
        tvAdc.setText(String.valueOf(t.adc));
        tvAngle.setText(t.angle + (t.dir.equals("-") ? "" : " " + t.dir));
        tvTime.setText(t.time);

        if ("M".equals(t.mode)) manual = true;
        else if ("A".equals(t.mode) || "S".equals(t.mode) || "I".equals(t.mode)) manual = false;
    }

    private void appendTerminal(String text, int color) {
        String line = "[" + clock.format(new Date()) + "] " + text + "\n";
        SpannableString s = new SpannableString(line);
        s.setSpan(new ForegroundColorSpan(color), 0, line.length() - 1, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE);
        terminal.append(s);
        if (terminal.length() > 16000) terminal.delete(0, terminal.length() - 12000);
        tvTerminal.setText(terminal);
        tvTerminal.post(() -> tvTerminal.scrollTo(0, tvTerminal.getHeight() + 4000));
    }

    private void setConnectedUI(boolean connected, String text) {
        tvStatus.setText(text);
        tvStatus.setBackgroundResource(connected ? R.drawable.bg_pill_on : R.drawable.bg_pill_off);
        tvStatus.setTextColor(connected ? Color.parseColor("#2DD4BF") : Color.parseColor("#8FA3B8"));
        btnConnect.setText(connected ? "断开" : "连接");
        if (!connected) {
            tvMode.setText("--");
            tvCmd.setText("--");
            tvSpeedVal.setText("--");
        }
    }

    private void showDeviceDialog() {
        devices.clear();
        if (btAdapter == null) {
            Toast.makeText(this, "本机没有蓝牙模块", Toast.LENGTH_SHORT).show();
            return;
        }
        for (BluetoothDevice d : btAdapter.getBondedDevices()) devices.put(d.getAddress(), d);

        List<BluetoothDevice> list = new ArrayList<>(devices.values());
        CharSequence[] names = new CharSequence[list.size() + 1];
        names[0] = "扫描附近设备…";
        for (int i = 0; i < list.size(); i++) {
            String n = list.get(i).getName();
            names[i + 1] = (n == null || n.isEmpty() ? "未知设备" : n) + "\n" + list.get(i).getAddress();
        }

        new AlertDialog.Builder(this)
                .setTitle("选择蓝牙串口设备")
                .setItems(names, (d, which) -> {
                    if (which == 0) {
                        startScan();
                    } else if (which - 1 < list.size()) {
                        connectDevice(list.get(which - 1));
                    }
                })
                .setNegativeButton("取消", null)
                .show();
    }

    private void startScan() {
        if (scanning) return;
        scanning = true;
        if (btAdapter.isDiscovering()) btAdapter.cancelDiscovery();
        btAdapter.startDiscovery();
        Toast.makeText(this, "扫描中，12 秒后重新打开设备列表", Toast.LENGTH_LONG).show();
        mainHandler.postDelayed(() -> {
            scanning = false;
            showDeviceDialog();
        }, 12000);
    }

    private void connectDevice(BluetoothDevice device) {
        if (bt.isConnected()) bt.disconnect();
        setConnectedUI(false, "连接中…");
        prefs.edit().putString("last_device", device.getAddress()).apply();
        new Thread(() -> bt.connect(device, mainHandler)).start();
    }

    private boolean hasPermissions() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            return checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED &&
                    checkSelfPermission(Manifest.permission.BLUETOOTH_SCAN) == PackageManager.PERMISSION_GRANTED;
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
    public void onRequestPermissionsResult(int requestCode, String[] permissions,
                                           int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == REQ_BT && !hasPermissions()) {
            Toast.makeText(this, "需要蓝牙权限才能连接小车", Toast.LENGTH_LONG).show();
        }
    }
}
