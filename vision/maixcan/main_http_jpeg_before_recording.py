# MaixCAM -> 手机浏览器 HTTP/JPEG 图传
# 用法：运行后，在手机浏览器打开屏幕/终端打印的 http://设备IP:8000
# 适合快速验证：简单、兼容性好；画质/FPS 不如 WebRTC/RTSP。

from maix import camera, time, app, http

# 可按需要调整。先用 320x240 最稳；网络好再改成 640x480。
WIDTH = 800
HEIGHT = 600

html = """<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>MaixCAM Live</title>
    <style>
        body { margin:0; background:#111; color:#eee; font-family:Arial, sans-serif; text-align:center; }
        h2 { font-size:20px; margin:14px 0; }
        img { max-width:100vw; width:100%; height:auto; }
        .tip { color:#aaa; font-size:13px; margin:8px; }
    </style>
</head>
<body>
    <h2>MaixCAM Live</h2>
    <img src="/stream" alt="Stream">
    <div class="tip">If the image stops, refresh this page.</div>
</body>
</html>"""

def get_wifi_ip():
    try:
        from maix import network
        w = network.wifi.Wifi()
        ip = w.get_ip()
        if ip and ip != "0.0.0.0":
            return ip
    except Exception:
        pass
    return None

cam = camera.Camera(WIDTH, HEIGHT)
stream = http.JpegStreamer()
stream.set_html(html)
stream.start()

ip = get_wifi_ip() or stream.host()
url = "http://{}:{}".format(ip, stream.port())
print("\n==============================")
print("Open this URL on your phone:")
print(url)
print("==============================\n")

# 尽量在 MaixCAM 屏幕上显示访问地址，方便不用电脑时查看。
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

    # JpegStreamer 在新版示例中可直接写入 Image；若固件较旧，则退回写入 JPEG。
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

    # 每 5 秒在终端重复打印一次地址，避免刚启动时没看到。
    if time.ticks_ms() - last_log > 5000:
        print("Open on phone:", url)
        last_log = time.ticks_ms()

    cost = time.ticks_ms() - t
    if cost < 1:
        time.sleep_ms(1)
