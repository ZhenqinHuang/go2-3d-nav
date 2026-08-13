# 部署、切换与回滚

## 网络约定

| 接口/设备 | 地址 | 职责 |
|---|---:|---|
| Jetson `wlan0` | `192.168.0.101/24` | SSH、Web、默认路由 |
| Jetson `eth0` | `192.168.123.5/24` | Go2 控制专网 |
| Jetson `eth1` | `192.168.1.5/24` | MID360S 专网 |
| 内载 gateway | `192.168.123.18/24` | UDP 安全网关 |
| Go2 下位机 | `192.168.123.161/24` | Sport API |
| MID360S | `192.168.1.158/24` | 雷达 |

## 构建与安装

候选版本必须在独立 staging 目录和独立 install prefix 构建。安装脚本只复制 unit/config 并执行 daemon reload；不会 enable、start、stop 或 restart 服务。

```bash
cd /home/nvidia/Go2_Nav_ws_staging/<commit>-<timestamp>
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
python3 -m pytest -q test/interface src/Go2_control_gateway/test src/Go2_web_console/test
bash scripts/install.sh --services
```

Web production bundle 在开发机完成测试和构建后随源码提交；Jetson 不需要临时运行开发服务器。

## 切换门禁

Task 15 需要新的明确授权和现场操作员。切换前只读备份：

- 当前 workspace commit/diff、service unit 内容与状态；
- PCT/SCAN 固定提交、本地兼容补丁和 runtime audit；
- active bundle pointer、manifest 和 hash；
- 网络路由、sender/gateway 状态和回滚 release 路径。
- 检查旧机是否遗留 `/etc/systemd/system/go2-mapping.service`；若存在，必须在 Task 15 受控切换中先停用并归档，不能与 Web 建图所有者并存。

然后在 staging 中执行零运动门禁：active bundle、TF、PCT runtime、SCAN 节点、冻结状态、唯一 `/cmd_vel` 发布者、ACK、急停和授权撤销全部通过。失败时不切换。

## 受控切换

1. 用 `scripts/stop_all.sh` 正常冻结并停止旧导航。
2. 保存旧 release 链接和 unit 文件到时间戳回滚目录。
3. 原子替换 active release 链接，安装候选 unit，执行 daemon reload。
4. 仅按现场检查表逐个启动必要服务；不自动启动导航。
5. 运行 `scripts/check_system.sh --stage base`，再启动冻结导航并运行 runtime 检查。
6. 完成安全停止演练后，才允许单独的低速短距离用例。

## 回滚

1. 急停并执行 `scripts/stop_all.sh`。
2. 停止候选 Web/sender/navigation 服务。
3. 将候选 release 链接和 unit 移入回滚目录，不直接删除。
4. 恢复旧 workspace/release 链接、旧 unit 和旧 active map pointer。
5. daemon reload 后只恢复诊断所需服务。
6. 重新执行 base/runtime 检查；未经新确认不得恢复导航运动。

## 当前状态

Jetson service cutover 和 physical motion 尚未执行。本地代码完成和 fixture 验证不能替代现场 staging、零运动检查、低速闭环与回滚演练。
