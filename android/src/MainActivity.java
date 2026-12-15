package com.dusk666.maze;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothSocket;
import android.content.pm.PackageManager;
import android.os.Build;
import android.os.Bundle;
import android.util.Base64;
import android.webkit.JavascriptInterface;
import android.webkit.WebResourceRequest;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import org.json.JSONObject;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.UUID;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public final class MainActivity extends Activity {
    private static final String PAGE = "file:///android_asset/index.html";
    private static final UUID SPP = UUID.fromString("00001101-0000-1000-8000-00805f9b34fb");
    private final ExecutorService writer = Executors.newSingleThreadExecutor();
    private final Object link = new Object();
    private WebView panel;
    private BluetoothAdapter adapter;
    private BluetoothSocket socket;
    private long generation;
    private long session;
    private String connectedAddress = "";
    private long writeEpoch;
    private boolean foreground;
    private String status = "disconnected";

    @Override public void onCreate(Bundle saved) {
        super.onCreate(saved);
        BluetoothManager manager = getSystemService(BluetoothManager.class);
        adapter = manager == null ? null : manager.getAdapter();
        panel = new WebView(this);
        panel.getSettings().setJavaScriptEnabled(true);
        panel.getSettings().setDomStorageEnabled(true);
        panel.getSettings().setAllowFileAccess(false);
        panel.getSettings().setAllowContentAccess(false);
        panel.addJavascriptInterface(new Bridge(), "RobotBluetooth");
        panel.setWebViewClient(new LocalPageClient());
        setContentView(panel);
        panel.loadUrl(PAGE);
    }

    private static final class LocalPageClient extends WebViewClient {
        @Override public boolean shouldOverrideUrlLoading(WebView view, String url) {
            return true;
        }

        @Override public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
            return true;
        }
    }

    @Override public void onStart() {
        super.onStart();
        synchronized (link) { foreground = true; }
        open(false);
    }

    @Override public void onStop() {
        synchronized (link) {
            foreground = false;
            resetLocked();
        }
        super.onStop();
    }

    @Override public void onDestroy() {
        synchronized (link) { writer.shutdownNow(); }
        panel.removeJavascriptInterface("RobotBluetooth");
        panel.destroy();
        super.onDestroy();
    }

    private boolean permitted() {
        return Build.VERSION.SDK_INT < 31 ||
            checkSelfPermission(Manifest.permission.BLUETOOTH_CONNECT) == PackageManager.PERMISSION_GRANTED;
    }

    private void open(boolean choose) {
        if (!permitted()) {
            requestPermissions(new String[]{Manifest.permission.BLUETOOTH_CONNECT}, choose ? 2 : 1);
            return;
        }
        if (adapter == null || !adapter.isEnabled()) {
            if (choose) new AlertDialog.Builder(this).setMessage("请先在系统设置中打开蓝牙。")
                .setPositiveButton("确定", null).show();
            return;
        }
        ArrayList<BluetoothDevice> devices = new ArrayList<BluetoothDevice>(adapter.getBondedDevices());
        String saved = getPreferences(MODE_PRIVATE).getString("device", "");
        if (!choose) {
            for (BluetoothDevice device : devices) {
                if (device.getAddress().equals(saved)) { connect(device); return; }
            }
            ArrayList<BluetoothDevice> candidates = new ArrayList<BluetoothDevice>();
            for (BluetoothDevice device : devices) {
                if (device.getName() != null && device.getName().matches("(?i)HC[-_ ]?04")) candidates.add(device);
            }
            if (candidates.size() == 1) remember(candidates.get(0));
            return;
        }
        if (devices.isEmpty()) {
            new AlertDialog.Builder(this).setMessage("请先在系统蓝牙设置里配对 HC-04。")
                .setPositiveButton("确定", null).show();
            return;
        }
        String[] names = new String[devices.size()];
        for (int i = 0; i < names.length; i++) {
            BluetoothDevice device = devices.get(i);
            names[i] = device.getName() + "  " + device.getAddress();
        }
        new AlertDialog.Builder(this).setTitle("选择已配对的串口设备")
            .setItems(names, (dialog, item) -> remember(devices.get(item))).show();
    }

    @Override public void onRequestPermissionsResult(int request, String[] permissions, int[] results) {
        super.onRequestPermissionsResult(request, permissions, results);
        if (results.length != 0 && results[0] == PackageManager.PERMISSION_GRANTED) open(request == 2);
    }

    private void remember(BluetoothDevice device) {
        getPreferences(MODE_PRIVATE).edit().putString("device", device.getAddress()).apply();
        connect(device);
    }

    private void resetLocked() {
        generation++;
        close(socket);
        socket = null;
        status = "disconnected";
    }

    private static void close(BluetoothSocket socket) {
        if (socket != null) try { socket.close(); } catch (IOException ignored) { }
    }

    private void connect(BluetoothDevice device) {
        final long token;
        synchronized (link) {
            if (!foreground) return;
            resetLocked();
            token = generation;
            status = "connecting";
        }
        new Thread(() -> readLoop(device, token), "HC-04 SPP").start();
    }

    private void readLoop(BluetoothDevice device, long token) {
        byte[] buffer = new byte[4096];
        while (true) {
            synchronized (link) {
                if (token != generation) return;
                status = "connecting";
            }
            BluetoothSocket current = null;
            try {
                current = device.createRfcommSocketToServiceRecord(SPP);
                synchronized (link) {
                    if (token != generation) return;
                    socket = current;
                }
                final BluetoothSocket attempt = current;
                panel.postDelayed(() -> {
                    synchronized (link) {
                        if (socket == attempt && "connecting".equals(status)) close(attempt);
                    }
                }, 12000);
                current.connect();
                final long connectedSession;
                synchronized (link) {
                    if (token != generation) return;
                    connectedAddress = device.getAddress();
                    connectedSession = ++session;
                    status = "connected";
                }
                java.io.InputStream input = current.getInputStream();
                for (int n; (n = input.read(buffer)) != -1;) {
                    String data = Base64.encodeToString(buffer, 0, n, Base64.NO_WRAP);
                    panel.post(() -> {
                        synchronized (link) {
                            if (token != generation || socket != attempt) return;
                        }
                        panel.evaluateJavascript("window.receiveRobotBytes?.(" + JSONObject.quote(data) + "," + connectedSession + ")", null);
                    });
                }
            } catch (IOException | SecurityException ignored) {
                // Closing a socket also releases a blocked read or connect.
            } finally {
                close(current);
                synchronized (link) {
                    if (token == generation) {
                        socket = null;
                        status = "retrying";
                    }
                }
            }
            try { Thread.sleep(2000); }
            catch (InterruptedException error) { Thread.currentThread().interrupt(); return; }
        }
    }

    public final class Bridge {
        @JavascriptInterface public void chooseDevice() { runOnUiThread(() -> open(true)); }
        @JavascriptInterface public String status() {
            synchronized (link) { return status; }
        }
        @JavascriptInterface public String address() {
            synchronized (link) { return connectedAddress; }
        }
        @JavascriptInterface public long session() {
            synchronized (link) { return "connected".equals(status) ? session : 0; }
        }
        @JavascriptInterface public boolean write(String text, long expectedSession) {
            if (text == null || !text.matches("[A-Z0-9? ]{1,31}")) return false;
            final BluetoothSocket target;
            synchronized (link) {
                if (writer.isShutdown() || !"connected".equals(status) || socket == null ||
                        session != expectedSession) return false;
                target = socket;
                if ("S".equals(text)) writeEpoch++;
                final long epoch = writeEpoch;
                writer.execute(() -> writeCommand(target, epoch, text));
            }
            return true;
        }

        private void writeCommand(BluetoothSocket target, long epoch, String text) {
            synchronized (link) {
                if (socket != target || (!"S".equals(text) && epoch != writeEpoch)) return;
            }
            try { target.getOutputStream().write((text + "\r\n").getBytes(StandardCharsets.US_ASCII)); }
            catch (IOException error) { close(target); }
        }
    }
}
