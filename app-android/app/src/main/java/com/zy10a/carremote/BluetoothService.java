package com.zy10a.carremote;

import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothSocket;
import android.os.Handler;
import android.os.Message;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import java.util.UUID;

/**
 * 经典蓝牙 SPP（串口仿真）链路。
 * 上行：小车 -> 手机，按 \n 拆行后交给 Handler；
 * 下行：手机 -> 小车，每行自动补 \n，符合 btlink.c 的整行解析。
 */
public class BluetoothService {

    public static final int MSG_CONNECTED = 1;
    public static final int MSG_DISCONNECTED = 2;
    public static final int MSG_LINE = 3;
    public static final int MSG_ERROR = 4;

    public static final String KEY_LINE = "line";
    public static final String KEY_ERROR = "error";

    private static final UUID SPP_UUID =
            UUID.fromString("00001101-0000-1000-8000-00805F9B34FB");

    private BluetoothSocket socket;
    private InputStream in;
    private OutputStream out;
    private volatile boolean running;
    private Handler handler;

    public boolean isConnected() {
        return running && socket != null && socket.isConnected();
    }

    /** 必须在子线程调用；连接结果通过 handler 回传。 */
    public void connect(BluetoothDevice device, Handler h) {
        this.handler = h;
        BluetoothSocket tmp = null;
        try {
            tmp = device.createRfcommSocketToServiceRecord(SPP_UUID);
            tmp.connect();
            socket = tmp;
            in = socket.getInputStream();
            out = socket.getOutputStream();
            running = true;
            notify(MSG_CONNECTED, null);
            readLoop();
        } catch (IOException e) {
            notify(MSG_ERROR, e.getMessage() == null ? e.toString() : e.getMessage());
        } finally {
            closeQuietly();
            notify(MSG_DISCONNECTED, null);
        }
    }

    private void readLoop() {
        byte[] buf = new byte[4096];
        StringBuilder sb = new StringBuilder();
        try {
            while (running) {
                int n = in.read(buf);
                if (n < 0) break;
                if (n == 0) continue;
                for (int i = 0; i < n; i++) {
                    char c = (char) (buf[i] & 0xFF);
                    if (c == '\n') {
                        String line = sb.toString().replace("\r", "").trim();
                        sb.setLength(0);
                        if (!line.isEmpty()) notify(MSG_LINE, line);
                    } else {
                        sb.append(c);
                        if (sb.length() > 8000) sb.setLength(0); // 防止异常刷屏撑爆内存
                    }
                }
            }
        } catch (IOException e) {
            if (running) notify(MSG_ERROR, e.getMessage() == null ? e.toString() : e.getMessage());
        }
    }

    /** 线程安全地发送一行命令。 */
    public synchronized void write(String line) throws IOException {
        if (!isConnected() || out == null) throw new IOException("蓝牙未连接");
        String s = line.trim();
        if (!s.endsWith("\n")) s = s + "\n";
        out.write(s.getBytes(StandardCharsets.UTF_8));
        out.flush();
    }

    public void disconnect() {
        running = false;
        closeQuietly();
    }

    private void closeQuietly() {
        running = false;
        try { if (in != null) in.close(); } catch (IOException ignored) { }
        try { if (out != null) out.close(); } catch (IOException ignored) { }
        try { if (socket != null) socket.close(); } catch (IOException ignored) { }
        in = null;
        out = null;
        socket = null;
    }

    private void notify(int what, String text) {
        if (handler == null) return;
        Message msg = handler.obtainMessage(what);
        if (text != null) {
            msg.getData().putString(what == MSG_LINE ? KEY_LINE : KEY_ERROR, text);
        }
        handler.sendMessage(msg);
    }
}
