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
 *
 * <p>每次连接/断开用 generation 区分，连接中的 socket 也会立即发布为 pending，
 * 因此 disconnect() 可以取消一次阻塞中的 connect()，旧连接的 finally 也只会关闭
 * 自己的 Session，不会误关后来新建的连接。</p>
 *
 * <p>注意：这是普通 Java 类，不是 Android Service；进程被系统杀掉时不能保证收到回调，
 * 所以小车的安全兜底必须由固件完成，APP 只做“断开前先发 S”和按住期间续发动作。</p>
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

    private static final class Session {
        final int generation;
        final BluetoothSocket socket;
        volatile InputStream in;
        volatile OutputStream out;
        volatile boolean open = true;

        Session(int generation, BluetoothSocket socket) {
            this.generation = generation;
            this.socket = socket;
        }

        void attach(InputStream input, OutputStream output) {
            in = input;
            out = output;
        }

        synchronized void closeQuietly() {
            open = false;
            try { if (in != null) in.close(); } catch (IOException ignored) { }
            try { if (out != null) out.close(); } catch (IOException ignored) { }
            try { if (socket != null) socket.close(); } catch (IOException ignored) { }
        }
    }

    private final Object lock = new Object();
    private int generation = 0;
    private boolean connecting = false;
    private Handler handler;
    private Session pending;
    private volatile Session session;

    public boolean isConnected() {
        Session s = session;
        return s != null && s.open && s.socket.isConnected();
    }

    public boolean isConnecting() {
        synchronized (lock) {
            return connecting;
        }
    }

    /**
     * 异步发起一次连接。generation / connecting 在调用线程同步登记，
     * 因此刚点「连接」立刻点「取消」也能取消还未真正开始的连接。
     * 成功 → MSG_CONNECTED；失败 → MSG_ERROR；每次连接尝试最终都会收到一次 MSG_DISCONNECTED
     * （显式 disconnect() 取消时由调用线程直接发送，重复的旧线程回调会被 generation 丢弃）。
     */
    public void connectAsync(BluetoothDevice device, Handler h) {
        if (device == null) {
            if (h != null) h.obtainMessage(MSG_ERROR, "蓝牙设备为空").sendToTarget();
            return;
        }

        final int myGeneration;
        synchronized (lock) {
            myGeneration = ++generation;
            handler = h;
            connecting = true;
        }
        Thread worker = new Thread(() -> connectInternal(device, myGeneration), "bt-connect");
        worker.start();
    }

    private void connectInternal(BluetoothDevice device, int myGeneration) {
        Session previousPending;
        Session previousSession;
        synchronized (lock) {
            if (myGeneration != generation) return; // 启动前已被取消
            previousPending = pending;
            previousSession = session;
            pending = null;
            session = null;
        }
        // 同一时刻只保留一条链路：新连接开始前关闭旧会话。
        if (previousPending != null) previousPending.closeQuietly();
        if (previousSession != null) previousSession.closeQuietly();

        Session current = null;
        try {
            BluetoothSocket socket = device.createRfcommSocketToServiceRecord(SPP_UUID);
            current = new Session(myGeneration, socket);
            synchronized (lock) {
                if (myGeneration != generation) return; // 已取消，finally 负责关闭
                pending = current;
            }

            // 连接前应先停止搜索，避免 discovery 拖慢 RFCOMM connect（由 Activity 负责 cancelDiscovery）。
            socket.connect();

            InputStream input = socket.getInputStream();
            OutputStream output = socket.getOutputStream();
            synchronized (lock) {
                if (myGeneration != generation || !current.open) return;
                current.attach(input, output);
                pending = null;
                session = current;
                connecting = false;
            }

            notifyCurrent(myGeneration, MSG_CONNECTED, null);
            readLoop(current);
        } catch (Exception e) {
            String text = e.getMessage() == null ? e.toString() : e.getMessage();
            notifyCurrent(myGeneration, MSG_ERROR, text);
        } finally {
            if (current != null) current.closeQuietly();
            boolean isCurrent;
            synchronized (lock) {
                if (pending == current) pending = null;
                if (session == current) session = null;
                isCurrent = (myGeneration == generation);
                if (isCurrent) connecting = false;
            }
            if (isCurrent) notifyCurrent(myGeneration, MSG_DISCONNECTED, null);
        }
    }

    private void readLoop(Session s) {
        byte[] buf = new byte[4096];
        StringBuilder sb = new StringBuilder();
        try {
            while (s.open && isCurrent(s.generation)) {
                InputStream input = s.in;
                if (input == null) break;
                int n = input.read(buf);
                if (n < 0) break;
                if (n == 0) continue;
                for (int i = 0; i < n; i++) {
                    // 协议全部是 ASCII（JSON 的字段值也是 ASCII）；按字节拆行，不依赖区域设置。
                    char c = (char) (buf[i] & 0xFF);
                    if (c == '\n') {
                        String line = sb.toString().replace("\r", "").trim();
                        sb.setLength(0);
                        if (!line.isEmpty()) notifyCurrent(s.generation, MSG_LINE, line);
                    } else {
                        sb.append(c);
                        if (sb.length() > 8000) sb.setLength(0); // 防止异常刷屏撑爆内存
                    }
                }
            }
        } catch (IOException e) {
            if (s.open && isCurrent(s.generation)) {
                String text = e.getMessage() == null ? e.toString() : e.getMessage();
                notifyCurrent(s.generation, MSG_ERROR, text);
            }
        }
    }

    /** 线程安全地发送一行命令；未连接或写失败抛 IOException。 */
    public void write(String line) throws IOException {
        Session s = session;
        if (s == null || !s.open || !s.socket.isConnected() || s.out == null) {
            throw new IOException("蓝牙未连接");
        }
        String text = line == null ? "" : line.trim();
        if (!text.endsWith("\n")) text = text + "\n";
        byte[] data = text.getBytes(StandardCharsets.UTF_8);
        synchronized (s) {
            if (!s.open || s.out == null || !s.socket.isConnected()) {
                throw new IOException("蓝牙未连接");
            }
            s.out.write(data);
            s.out.flush();
        }
    }

    /** 可重复调用。会取消正在进行的 connect，并立即通知调用方 UI 回到未连接状态。 */
    public void disconnect() {
        Session pendingToClose;
        Session sessionToClose;
        boolean wasBusy;
        Handler h;
        synchronized (lock) {
            wasBusy = connecting || pending != null || session != null;
            generation++;
            connecting = false;
            pendingToClose = pending;
            pending = null;
            sessionToClose = session;
            session = null;
            h = handler;
        }
        if (pendingToClose != null) pendingToClose.closeQuietly();
        if (sessionToClose != null) sessionToClose.closeQuietly();
        if (wasBusy && h != null) h.obtainMessage(MSG_DISCONNECTED).sendToTarget();
    }

    private boolean isCurrent(int gen) {
        synchronized (lock) {
            return gen == generation;
        }
    }

    private void notifyCurrent(int gen, int what, String text) {
        Handler h;
        synchronized (lock) {
            if (gen != generation) return;
            h = handler;
        }
        if (h == null) return;
        Message msg = h.obtainMessage(what);
        if (text != null) {
            msg.getData().putString(what == MSG_LINE ? KEY_LINE : KEY_ERROR, text);
        }
        h.sendMessage(msg);
    }
}
