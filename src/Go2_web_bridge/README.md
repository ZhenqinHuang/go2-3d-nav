# Go2 Web Bridge

这是可选的非安全主链功能：向显式配置的 WebSocket 服务器上报 `/odom` 和 `/localization`，并接收 `/tts_text` 供本地语音节点播放。

默认 `server_url` 为空，因此不会建立外部连接。URL 和凭据必须通过部署环境提供，不写入仓库。

该包不能发布目标、初始位姿、速度或调用机器人服务。生产导航只能经过认证 Web 控制台的固定 HTTP 操作和 PCT/SCAN 安全链。

```bash
ros2 launch Go2_web_bridge web_bridge.launch.py \
  server_url:="wss://<authenticated-endpoint>"
```
