# MaixCAM -> 手机浏览器图传 + 手机端录像/回放
#
# 功能：
# 1. MaixCAM 开机后自动连接已保存的 Wi-Fi，或连接下面填写的手机热点；
# 2. 手机浏览器打开 http://设备IP:8000 查看实时画面；
# 3. 在网页点击“开始录像/结束录像”，录像由手机浏览器录制并保存到本机浏览器的 IndexedDB；
# 4. 录像结束后网页下方会出现视频播放器、下载按钮和录像列表。
#
# 注意：录像是在手机端完成的，不占用 MaixCAM 的存储空间，也不会自动写入 MaixCAM SD 卡。

from maix import camera, time, app, http

# ---------------- 可修改配置 ----------------
# 如果设备已经在“设置 -> WiFi”里保存过热点，可以保持为空。
# 如果希望完全脱离电脑/显示器，开机自动连手机热点，建议填入手机热点名称和密码。
# WIFI_SSID = "<your-wifi-ssid>"
# WIFI_PASSWORD = "<your-wifi-password>"
# WIFI_WAIT_SECONDS = 60

# 先用 800x600 验证；如果手机端卡顿，可降到 640x480 或 320x240。
WIDTH = 800
HEIGHT = 600


html = r"""<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1">
    <title>MaixCAM 图传与录像</title>
    <style>
        :root { color-scheme: dark; }
        body { margin:0; padding:0 0 28px; background:#101114; color:#eee; font-family:Arial,"Microsoft YaHei",sans-serif; text-align:center; }
        header { padding:12px 8px 4px; }
        h2 { margin:0 0 6px; font-size:21px; }
        .tip { color:#aaa; font-size:13px; margin:4px 8px 10px; }
        #live { display:block; max-width:100vw; width:100%; height:auto; background:#000; }
        .panel { max-width:720px; margin:12px auto; padding:12px; box-sizing:border-box; }
        button { border:0; border-radius:8px; padding:11px 14px; margin:4px; font-size:16px; color:#fff; background:#2878d8; }
        button:disabled { opacity:.45; }
        button.danger { background:#d94b4b; }
        button.gray { background:#555; }
        #status { min-height:22px; margin:6px; color:#8ee28e; font-size:14px; }
        #canvas { display:none; }
        .record-card { text-align:left; margin:12px 0; padding:10px; border:1px solid #3a3d44; border-radius:8px; background:#1a1c21; }
        .record-card video { width:100%; max-height:60vh; background:#000; }
        .record-card a { color:#7db6ff; display:inline-block; margin:8px 8px 0 0; }
        .record-title { font-size:14px; color:#ddd; margin-bottom:6px; }
        .empty { color:#888; font-size:14px; }
    </style>
</head>
<body>
    <header>
        <h2>MaixCAM 实时画面</h2>
        <div class="tip">录像由手机浏览器完成；结束后可在本页回放或下载。</div>
    </header>

    <img id="live" src="/stream" alt="实时画面">

    <div class="panel">
        <button id="startBtn">开始录像</button>
        <button id="stopBtn" class="danger" disabled>结束录像</button>
        <button id="refreshBtn" class="gray" onclick="location.reload()">刷新页面</button>
        <div id="status">准备就绪</div>
    </div>

    <canvas id="canvas"></canvas>
    <section class="panel">
        <h3>已保存录像</h3>
        <div id="recordings"><div class="empty">暂无录像</div></div>
    </section>

<script>
(function () {
    "use strict";

    const live = document.getElementById("live");
    const canvas = document.getElementById("canvas");
    const ctx = canvas.getContext("2d");
    const startBtn = document.getElementById("startBtn");
    const stopBtn = document.getElementById("stopBtn");
    const statusEl = document.getElementById("status");
    const recordingsEl = document.getElementById("recordings");
    const DB_NAME = "maixcam_recordings";
    const DB_VERSION = 1;
    const STORE_NAME = "videos";

    let recorder = null;
    let recorderStream = null;
    let chunks = [];
    let drawTimer = null;
    let db = null;

    function status(text, error) {
        statusEl.textContent = text;
        statusEl.style.color = error ? "#ff9c9c" : "#8ee28e";
    }

    function openDB() {
        return new Promise(function (resolve, reject) {
            if (!window.indexedDB) {
                resolve(null);
                return;
            }
            const req = indexedDB.open(DB_NAME, DB_VERSION);
            req.onupgradeneeded = function () {
                const store = req.result.createObjectStore(STORE_NAME, { keyPath: "id" });
                store.createIndex("created", "created");
            };
            req.onsuccess = function () { resolve(req.result); };
            req.onerror = function () { reject(req.error); };
        });
    }

    function putRecord(record) {
        if (!db) return Promise.resolve(false);
        return new Promise(function (resolve, reject) {
            const tx = db.transaction(STORE_NAME, "readwrite");
            tx.objectStore(STORE_NAME).put(record);
            tx.oncomplete = function () { resolve(true); };
            tx.onerror = function () { reject(tx.error); };
        });
    }

    function getRecords() {
        if (!db) return Promise.resolve([]);
        return new Promise(function (resolve, reject) {
            const tx = db.transaction(STORE_NAME, "readonly");
            const req = tx.objectStore(STORE_NAME).getAll();
            req.onsuccess = function () {
                const rows = req.result || [];
                rows.sort(function (a, b) { return b.created - a.created; });
                resolve(rows);
            };
            req.onerror = function () { reject(req.error); };
        });
    }

    function deleteRecord(id) {
        if (!db) return Promise.resolve();
        return new Promise(function (resolve, reject) {
            const tx = db.transaction(STORE_NAME, "readwrite");
            tx.objectStore(STORE_NAME).delete(id);
            tx.oncomplete = function () { resolve(); };
            tx.onerror = function () { reject(tx.error); };
        });
    }

    function formatTime(ms) {
        return new Date(ms).toLocaleString();
    }

    async function renderRecords() {
        recordingsEl.innerHTML = "";
        let rows = [];
        try { rows = await getRecords(); } catch (e) { rows = []; }
        if (!rows.length) {
            recordingsEl.innerHTML = '<div class="empty">暂无录像</div>';
            return;
        }
        rows.forEach(function (row) {
            const card = document.createElement("div");
            card.className = "record-card";
            const title = document.createElement("div");
            title.className = "record-title";
            title.textContent = row.name + " · " + formatTime(row.created);
            const video = document.createElement("video");
            video.controls = true;
            video.playsInline = true;
            video.src = URL.createObjectURL(row.blob);
            const download = document.createElement("a");
            download.href = video.src;
            download.download = row.name;
            download.textContent = "下载到手机";
            const del = document.createElement("button");
            del.className = "gray";
            del.textContent = "删除";
            del.onclick = async function () {
                await deleteRecord(row.id);
                renderRecords();
            };
            card.appendChild(title);
            card.appendChild(video);
            card.appendChild(document.createElement("br"));
            card.appendChild(download);
            card.appendChild(del);
            recordingsEl.appendChild(card);
        });
    }

    function chooseMimeType() {
        if (!window.MediaRecorder) return "";
        const types = [
            "video/webm;codecs=vp9",
            "video/webm;codecs=vp8",
            "video/webm",
            "video/mp4"
        ];
        for (const type of types) {
            if (MediaRecorder.isTypeSupported(type)) return type;
        }
        return "";
    }

    function setupCanvas() {
        const width = live.naturalWidth || 800;
        const height = live.naturalHeight || 600;
        const maxWidth = 1280;
        const scale = Math.min(1, maxWidth / width);
        canvas.width = Math.max(1, Math.round(width * scale));
        canvas.height = Math.max(1, Math.round(height * scale));
        if (drawTimer) clearInterval(drawTimer);
        drawTimer = setInterval(function () {
            if (live.complete && live.naturalWidth > 0) {
                ctx.drawImage(live, 0, 0, canvas.width, canvas.height);
            }
        }, 66); // 约 15 fps，减小手机录制负担
    }

    async function startRecording() {
        if (!window.MediaRecorder || !canvas.captureStream) {
            status("当前手机浏览器不支持网页录像，请换最新版 Chrome。", true);
            return;
        }
        try {
            setupCanvas();
            const mimeType = chooseMimeType();
            recorderStream = canvas.captureStream(15);
            recorder = mimeType ? new MediaRecorder(recorderStream, { mimeType: mimeType }) : new MediaRecorder(recorderStream);
            chunks = [];
            recorder.ondataavailable = function (event) {
                if (event.data && event.data.size > 0) chunks.push(event.data);
            };
            recorder.onstop = finishRecording;
            recorder.start(1000);
            startBtn.disabled = true;
            stopBtn.disabled = false;
            status("正在录像，点击“结束录像”保存。", false);
        } catch (e) {
            status("开始录像失败：" + e, true);
        }
    }

    async function finishRecording() {
        const type = (recorder && recorder.mimeType) || "video/webm";
        const blob = new Blob(chunks, { type: type });
        const ext = type.indexOf("mp4") >= 0 ? "mp4" : "webm";
        const id = Date.now();
        const name = "maixcam_" + id + "." + ext;
        const row = { id: id, name: name, created: id, type: type, blob: blob };
        try {
            await putRecord(row);
            status("录像已保存到本页面，下方可以回放或下载。", false);
        } catch (e) {
            // IndexedDB 失败时，至少保留当前页面内的回放提示。
            status("录像已生成，但浏览器存储失败；请立即点击下方下载。", true);
        }
        startBtn.disabled = false;
        stopBtn.disabled = true;
        recorder = null;
        if (recorderStream) recorderStream.getTracks().forEach(function (track) { track.stop(); });
        recorderStream = null;
        chunks = [];
        renderRecords();
    }

    function stopRecording() {
        if (recorder && recorder.state !== "inactive") {
            recorder.stop();
            status("正在生成录像文件…", false);
        }
        if (drawTimer) {
            clearInterval(drawTimer);
            drawTimer = null;
        }
    }

    startBtn.onclick = startRecording;
    stopBtn.onclick = stopRecording;

    openDB().then(function (value) {
        db = value;
        renderRecords();
        if (!db) status("浏览器不支持本地录像列表，但仍可尝试录像并下载。", true);
    }).catch(function () {
        db = null;
        renderRecords();
    });
})();
</script>
</body>
</html>"""


def wait_for_wifi():
    """返回当前 Wi-Fi IP；如果未联网则等待/按配置连接。"""
    try:
        from maix import network, err
        wifi = network.wifi.Wifi()
        ip = wifi.get_ip()
        if ip and ip != "0.0.0.0":
            return ip

        if WIFI_SSID:
            print("Connecting Wi-Fi:", WIFI_SSID)
            e = wifi.connect(WIFI_SSID, WIFI_PASSWORD, wait=True, timeout=WIFI_WAIT_SECONDS)
            err.check_raise(e, "connect wifi failed")
            ip = wifi.get_ip()
            if ip and ip != "0.0.0.0":
                return ip

        # 等待设备通过设置中保存的 Wi-Fi 获取 DHCP 地址。
        for _ in range(WIFI_WAIT_SECONDS):
            ip = wifi.get_ip()
            if ip and ip != "0.0.0.0":
                return ip
            time.sleep(1)
    except Exception as e:
        print("Wi-Fi setup/wait failed:", e)
    return None


# 先连接网络，再启动 HTTP 服务。
ip = wait_for_wifi()
cam = camera.Camera(WIDTH, HEIGHT)
stream = http.JpegStreamer()
stream.set_html(html)
stream.start()

if not ip:
    try:
        ip = stream.host()
    except Exception:
        ip = "maixcam.local"

url = "http://{}:{}".format(ip, stream.port())
print("\n==============================")
print("Open this URL on your phone:")
print(url)
print("Recording is done in the phone browser.")
print("==============================\n")

# 尽量在 MaixCAM 屏幕上显示访问地址；无屏幕时不影响服务。
disp = None
try:
    from maix import display, image
    disp = display.Display()
except Exception:
    disp = None

last_log = time.ticks_ms()
while not app.need_exit():
    t = time.ticks_ms()
    img = cam.read()

    # 新版 MaixPy 示例支持直接写 Image；旧版失败时退回写 JPEG。
    try:
        stream.write(img)
    except Exception:
        stream.write(img.to_jpeg())

    if disp:
        try:
            img.draw_string(4, 4, "Phone browser:", color=image.Color.from_rgb(0, 255, 0), scale=1)
            img.draw_string(4, 24, url, color=image.Color.from_rgb(0, 255, 0), scale=1)
            disp.show(img)
        except Exception:
            pass

    if time.ticks_ms() - last_log > 5000:
        print("Open on phone:", url)
        last_log = time.ticks_ms()

    cost = time.ticks_ms() - t
    if cost < 1:
        time.sleep_ms(1)


