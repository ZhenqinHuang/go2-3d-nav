# 三维地图与 Tomogram 工作流

## Bundle 格式

```text
maps/
  bundles/<bundle_id>/
    MID360.pcd
    tomogram.pickle
    tomogram_metadata.json
    pct_native_manifest.json
    global_preview.json
    generation.log
    bundle_manifest.json
  active.json
```

bundle 不可变。`active.json` 绑定 bundle ID 和 manifest SHA-256；每次启动和规划前都重新验证路径、文件集合、大小和 hash。

## 现场建图

1. 仅在 Web 控制台点击“开始建图”。Web 后端必须从启动 FAST-LIO 到停止、生成 Tomogram 和原子激活全程持有同一个会话；`bash scripts/start_mapping.sh` 会拒绝旧的分离流程。
2. 缓慢覆盖场地并形成闭环；确认 `/Odometry` 和 `/cloud_registered` 持续更新。
3. 在 Web 点击“结束建图并生成 Tomogram”。页面依次显示：保存 PCD、生成 Tomogram、校验 bundle、原子激活、启动冻结导航。
4. 只有全部步骤成功才替换 `active.json`。失败产物进入诊断目录，旧 active 指针保持不变。
5. 成功后自动进入 `NAV_READY`，但 SCAN 仍冻结且速度为零。

## 离线校验

```bash
python3 scripts/map_bundle.py create-3d-manifest maps/staging/<session> --bundle-id <site-id>
python3 scripts/map_bundle.py validate-3d maps/staging/<session>
python3 scripts/map_bundle.py promote-3d maps/staging/<session> maps
python3 scripts/map_bundle.py validate-active-3d maps
```

不要提交现场 PCD、Tomogram、bag、凭据或 build/install/log 目录。

## 失败处理

- PCD 太小、PCT 超时、原生库 hash 改变或 metadata 不一致：停止激活，保留旧 active bundle。
- 激活后定位或 SCAN 未就绪：保持冻结并进入 `SAFE_STOP/FAULT`，不回退猜测其他地图。
- 需要回滚：停止导航，恢复上一版本 release 与其 active map pointer，再完整运行 `scripts/check_system.sh`。
