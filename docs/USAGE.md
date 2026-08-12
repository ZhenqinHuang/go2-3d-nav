# 使用方法

## 1. 获取源码

```bash
git clone https://github.com/ZhenqinHuang/go2-3d-nav.git
cd go2-3d-nav
```

公开仓库不包含第三方 checkout、现场地图和 bag。获取固定依赖：

```bash
sudo apt install python3-vcstool
vcs import . < manifests/go2_3d_nav_foxy.repos
```

执行后必须核对 `manifests/go2_3d_nav_versions.lock` 中的 commit；不得改用 branch tip。

## 2. 离线测试

```bash
python3 -m pytest test -q
bash -n scripts/3d_nav/*.sh
```

这些命令不启动传感器或控制链。当前基线是 369 passed、1 skipped；后续新增测试时数量会增加，应以退出码 0 为准。

## 3. 地图和数据

把私有地图放入部署机的数据目录，不要提交 Git：

```text
/home/nvidia/Go2_Nav_ws_data/maps/<map-id>/map.pcd
/home/nvidia/Go2_Nav_ws_data/maps/<map-id>/map.yaml
/home/nvidia/Go2_Nav_ws_data/bags/<session-id>/
```

每份数据都应配套 manifest、相对路径和 SHA-256。参见 [maps/README.md](../maps/README.md)。

## 4. 生成可传输 source bundle

在干净、固定依赖的 Linux/Git Bash worktree 中运行：

```bash
mkdir -p /absolute/export/root
scripts/3d_nav/export_feasibility_source.sh \
  --source-root "$PWD" \
  --output-dir /absolute/export/root \
  --name "3d-nav-feasibility-$(git rev-parse --short=12 HEAD)"
```

脚本会生成私有 bundle、source archive 和 provenance sidecar。不要改写原 sidecar。上传、完成安全解包后，在 Jetson 用归档内 helper 生成一份新的 transfer sidecar；下面的路径必须替换为本次全新 staging 的物理绝对路径：

```bash
BUNDLE=/home/nvidia/Go2_Nav_ws_staging/<bundle-name>.bundle
ARCHIVE="$BUNDLE/<bundle-name>.tar"
ORIGINAL="$BUNDLE/source-provenance.json"
SOURCE_ROOT=/home/nvidia/Go2_Nav_ws_staging/<extracted-source-root>
TRANSFER="$BUNDLE/source-provenance.transfer.json"

WORKSPACE_COMMIT="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["workspace_commit"])' "$ORIGINAL")"
ARCHIVE_PREFIX="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["archive_prefix"])' "$ORIGINAL")"

python3 "$SOURCE_ROOT/scripts/3d_nav/feasibility_provenance.py" source \
  --source-root "$SOURCE_ROOT" \
  --archive "$ARCHIVE" \
  --archive-prefix "$ARCHIVE_PREFIX" \
  --recorded-archive "$ARCHIVE" \
  --workspace-commit "$WORKSPACE_COMMIT" \
  --dependency kiss_matcher=669fe866b1c612daa3702292571c25dc1bc61c86 \
  --dependency small_gicp=8a2d3734f699c042db74ae61d295b0b928163526 \
  --dependency scan_planner=103bce48bd9de783511d20e286c5e6299b79e47a \
  --output "$TRANSFER"

python3 "$SOURCE_ROOT/scripts/3d_nav/feasibility_provenance.py" validate-source \
  --source-root "$SOURCE_ROOT" \
  --source-provenance "$TRANSFER"
```

`$TRANSFER` 必须是新文件；命令退出码非 0 时不得进入 builder。该流程不是名为 `transfer` 的子命令，而是以新的 `--recorded-archive` 再执行一次 `source`。

## 5. Jetson staging 构建

所有构建必须在全新 `/home/nvidia/Go2_Nav_ws_staging/3d-nav-feasibility-*` 下进行，不覆盖 active workspace：

```bash
scripts/3d_nav/build_foxy_feasibility.sh --source-provenance /absolute/source-provenance.transfer.json
scripts/3d_nav/build_fastlio_capture_staging.sh --source-provenance /absolute/source-provenance.transfer.json
scripts/3d_nav/build_rosbag2_capture_staging.sh --source-provenance /absolute/source-provenance.transfer.json
```

每个 builder 都会发布 success/failure artifact。只使用 `status=success`、hash/ldd/pre-post 闭包全部通过的 install。

## 6. 静止全传感器采集

先查看完整参数合同：

```bash
scripts/3d_nav/capture_stationary_full_sensors.sh --help
```

正式运行必须显式传入 Foxy、Livox、FAST、私有 rosbag2、RealSense 和 Unitree setup，以及设备身份、424×240@15 profile、速度/漂移/频率阈值、validator 和输出目录。先运行一次 `--preflight-init-only`；它通过后再使用全新的 output root 执行正式 20 s capture。

该工具是静止采集器，检测到控制消息或运动会 fail-closed，不能用于受控运动 bag。

## 7. MID360–D435i 无靶标外参标定

采用 [`koide3/direct_visual_lidar_calibration`](https://github.com/koide3/direct_visual_lidar_calibration)。标定输入是D435i彩色图像，不是深度图：

```text
sensor_msgs/msg/PointCloud2   # MID360，必须包含有效 intensity
sensor_msgs/msg/Image         # D435i RGB
sensor_msgs/msg/CameraInfo    # 与RGB profile匹配的内参和畸变
```

采集要求：

1. MID360和D435i刚性固定，采集期间整机静止。
2. 每段先静止，再录10–15 s；选择有墙角、门框、桌椅边缘和丰富纹理的场景。
3. 采集5–10段；至少2段标记为held-out，只用于验证。
4. 原始bag只读保存，不在预处理工具中原地修改。
5. 当前Livox采集以`CustomMsg`服务FAST-LIO2；标定前必须生成含时间和intensity语义的`PointCloud2`，不得直接把FAST注册点云冒充原始雷达帧。

官方Humble镜像是AMD64，因此在x86开发机Docker/WSL中执行：

```bash
docker pull koide3/direct_visual_lidar_calibration:humble

# 含 SuperGlue 的固定版本由标定代码分支构建；构建后先做身份和入口验证
powershell -ExecutionPolicy Bypass -File scripts/3d_nav/lidar_camera_calibration_container.ps1 -Action Verify

# 预处理；INPUT_BAGS和OUTPUT必须是不同目录
docker run --rm \
  -v "$INPUT_BAGS:/tmp/input_bags:ro" \
  -v "$OUTPUT:/tmp/preprocessed" \
  koide3/direct_visual_lidar_calibration:humble \
  ros2 run direct_visual_lidar_calibration preprocess -a \
  /tmp/input_bags /tmp/preprocessed
```

初值采用两条独立路径：

- SuperGlue自动匹配 + `initial_guess_auto`；仅用于本项目非商业研究。
- `initial_guess_manual`人工选择至少6组分散的3D–2D对应点。

两条初值分别执行`calibrate`。只有结果方向、平移和旋转相互一致，并且在held-out bag上投影对齐，才写入正式TF。输出`T_lidar_camera`的定义为`p_lidar = T_lidar_camera * p_camera`；生成ROS父子TF前必须显式检查是否需要求逆。

完整部署与验收步骤见[LiDAR–camera 标定实施计划](plans/2026-08-12-lidar-camera-calibration-implementation.md)。

## 8. PCT 离线验证

```bash
scripts/3d_nav/run_pct_offline.sh \
  --pct-root /absolute/PCT_planner \
  --pcd /absolute/map.pcd \
  --scene Building \
  --output-dir /absolute/new-output \
  --start X Y --goal X Y \
  --start-layer N --goal-layer N \
  --expected-status reachable
```

MID360 临时场景可以显式增加 `--ground-height`，但它不是上游 Building 官方参数，结果必须标记为 provisional。

## 9. SCAN 影子回放

```bash
scripts/3d_nav/run_shadow_benchmark.sh \
  --bag /absolute/validated-bag \
  --run-id 1 \
  --scan-install-prefix /absolute/scan-install \
  --build-manifest /absolute/build_manifest.json \
  --source-provenance /absolute/source-provenance.transfer.json
```

对同一冻结 bag 依次运行 `--run-id 1`、`2`、`3`。影子 namespace 为 `/go2_3d_shadow`，不启动 controller，不应连接任何运动执行 subscriber。

## 10. Web bridge 凭据

公开仓库没有默认服务器地址或 token。部署时从权限受控的环境文件注入：

```bash
export SERVER_URL='wss://<server-host>/ws/source?token=<token>&source_id=<robot-id>'
bash src/Go2_bringup/run_web_bridge.sh
```

不要把真实值写进 shell history、launch、YAML、systemd unit 正文或日志；使用权限 `0600` 的 `EnvironmentFile` 更合适。

## 11. 数据保存

- 先对 recorder 发 SIGINT 并等待 SQLite 正常关闭。
- 执行 `sqlite3 <bag>.db3 'PRAGMA quick_check;'`。
- 对 DB、metadata、manifest、配置和日志生成 SHA-256。
- 至少保存 Jetson 和开发机两份，目标端重新计算并核对 hash。
- bag、地图、现场日志和标定照片永远不要推到本仓库。
