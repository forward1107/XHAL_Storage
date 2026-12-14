# MaixCAM 图传与录像示例

- `main.py`：MaixCAM 连接 Wi-Fi 后启动 HTTP 服务，手机浏览器查看实时画面，并可在浏览器端录像（保存到手机浏览器 IndexedDB）；
- `main_http_jpeg_before_recording.py`：简化版 HTTP JPEG 图传；
- `app.yaml`：MaixCAM 应用配置。

使用前在 `main.py` 中填入自己的 Wi-Fi 名称/密码（已经用占位符代替），或先在设备设置中保存 Wi-Fi。`dist/` 打包产物与 `__pycache__/` 不提交。
