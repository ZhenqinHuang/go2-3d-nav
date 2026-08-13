# 启动与操作

## 启动

```bash
cd /home/nvidia/Go2_Nav_ws
bash scripts/check_system.sh --stage base
bash scripts/start_navigation.sh
bash scripts/check_system.sh --stage runtime
```

启动脚本校验 active bundle hash 和 PCT 路线工具，按 Livox、FAST-LIO2、odom bridge、三维定位、SCAN 顺序启动。SCAN 默认冻结；控制网络不可用时感知可以运行，但运动保持阻断。

## 目标确认

1. 页面健康条必须显示 active bundle、TF、定位、点云、SCAN、唯一 `/cmd_vel` 发布者、sender/gateway ACK 和急停均正常。
2. 持有控制租约的操作员在 Global View 选择目标。
3. PCT 返回 hash 绑定的三维路线预览；检查路线、目标高度和有效期。
4. 点击确认后，后端再次校验 bundle、路线、零速和全部健康门禁，然后发布同一条路径并解除冻结。

`NAV_READY`、目标点击和预览成功都不会单独触发运动。

## 取消、手动接管与急停

- 取消导航：冻结 SCAN、撤销 sender 授权、发送零速并保留当前地图。
- 手动接管：先执行同一取消序列，再允许现有固定手动控制 API；页面失焦、断连或租约过期归零。
- 急停：任何已登录操作员可触发；外载和内载均锁存。排除故障并重新通过健康检查后，持有租约的操作员才能复位。
- 定位、点云、SCAN telemetry、ACK 或授权 heartbeat 变旧：自动进入安全停止，禁止新目标。

## 安全停止

```bash
bash scripts/stop_all.sh
```

脚本先发布冻结、撤销导航授权和零速，再停止本项目 navigation/mapping process group。Web、sender、gateway 和时间服务保留供诊断；不要用无范围的全局 `pkill`。

## 现场首次运动

只有 Task 15 获得明确授权且现场操作员持有急停时才执行。先做零运动门禁，再分别测试短距离启动、取消、手动接管、障碍停止、定位丢失和 ACK 丢失；任一失败立即回滚并停止。
