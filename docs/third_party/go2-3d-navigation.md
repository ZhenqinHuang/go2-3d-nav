# Go2 三维导航第三方依赖

日期：2026-08-10

本项目通过 `manifests/go2_3d_nav_foxy.repos` 固定源码 commit，通过 `manifests/go2_3d_nav_versions.lock` 记录 Jetson/Foxy 兼容状态。不得把 branch 名或现有 `build/install/log` 当作可复现版本。

| 依赖 | 固定版本 | 许可证 | 当前用途 |
|---|---|---|---|
| [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) | `669fe866b1c612daa3702292571c25dc1bc61c86` | MIT | 全局/粗点云配准探针 |
| [small_gicp](https://github.com/koide3/small_gicp) | `8a2d3734f699c042db74ae61d295b0b928163526` | MIT | 精配准与持续校正探针 |
| [SCAN-Planner ROS 2 fork](https://github.com/xiaoqi371317/SCAN-Planner-Ros2) | `103bce48bd9de783511d20e286c5e6299b79e47a` | Apache-2.0 | Foxy 影子局部规划；保留该 fork 的 Mode 3 提交 |
| [PCT Planner](https://github.com/byangw/PCT_planner) | `35cd73fd82bcd51bc538429294af7646b2a09815` | GPLv2 | 离线 Tomogram 与全局路线可行性验证 |

## Jetson 现有副本

`/home/nvidia/PCT_planner` 和 `/home/nvidia/scan_planner_ros2_ws/src/SCAN-Planner-Ros2` 都包含未提交的本地适配，不能直接清除或覆盖：

- PCT 已有 ARM64 库、MID360 点云、Tomogram 和六个 ROS 2/MID360 适配文件；先保存 diff、参数和产物 SHA，再决定是否重建。
- SCAN fork 比官方 `ros2-community` 多出 Mode 3 相关提交；现有两个 dirty 文件主要是换行噪声，真正语义变化是五个 Foxy subscription callback 按值接收 `SharedPtr`。Task 3 从干净固定 commit 重放最小补丁，不复用旧 `build/install/log`。

PCT 上游声明 CUDA 最低版本为 11.7，而当前 Jetson 是 CUDA 11.4.19。现有二进制和 Python 模块能够加载只能作为兼容性证据，不能声称该组合受到上游支持。

## 分发边界

KISS-Matcher 和 small_gicp 使用 MIT，SCAN-Planner fork 使用 Apache-2.0。PCT Planner 使用 GPLv2，仓库 NOTICE 还要求 commercial use 联系作者。因此：

- 当前仅用于隔离的研究/可行性验证；
- 不把 PCT 源码或二进制并入闭源 production bundle；
- commercial 产品化、交付或镜像分发前必须完成单独许可审查并联系作者；
- 若许可不适合产品目标，应保持标准消息边界并替换全局规划实现。

第三方 checkout、地图、Tomogram、编译产物和现场日志都不提交到本仓库；仓库只保存固定版本、最小补丁、接口适配和可复现验证脚本。

## PCT 离线验证边界

当前 Jetson 的 CUDA 11.4 低于 PCT 上游要求的 CUDA >= 11.7，因此即使现有二进制能运行，也只能记为不受上游支持的兼容性证据。离线包装器只调用 `Tomogram`、`TomogramPlanner` 和文件接口，不启动任何 ROS 可视化或控制链路。

当前 MID360 Tomogram 的近似范围为 x `[-9.506, 12.894]`、y `[-6.581, 10.319]`，但最大可达连通分量只有约 1.393 m。下列 layer 1 坐标只用于验证文件、CUDA 和规划器链路的 smoke 测试：

- R1：`[-5.106, 5.169] -> [-3.806, 5.669]`
- R2：R1 反向
- R3：`[-4.506, 5.969] -> [-3.906, 5.669]`
- R4：`[-5.106, 5.169] -> [-4.506, 5.969]`
- U1：`[-5.106, 5.169] -> [0.0, 0.0]`，预期不可达

这些坐标不能证明平层绕障、坡道、净空限制和楼梯禁行等 4 类代表性可达场景。当前地图因此不能满足 PCT 正式闸门，也不得用上述 smoke 结果宣称路线覆盖性或安全性。

PCT 的原生构建产物即使处于 Git clean 状态，也可能因为 `.gitignore`/gitignored 规则而未被源码状态覆盖。离线包装器因此按当前 Python `EXT_SUFFIX` 逐个绑定三个扩展、`libcommon_smoothing.so`、GTSAM 和 metis，并从三个扩展的 `ldd` 结果合并 PCT 根目录内的原生依赖闭包（包括 A*、GPMP、map manager 和 elevation planner 内部库）。每个闭包文件保存逻辑路径、解析后的真实路径、大小和 SHA-256，运行后重新计算完整闭包并要求身份集合完全一致。PCT 根目录外的系统库仍由原始 `ldd` 输出和运行时镜像标识，但不哈希复制。该哈希链只能证明本次实际加载的二进制身份，不能证明编译器来源、编译参数或构建过程的可重复性。

路线 validator 把 `tomogram.pickle` 视为不透明的 SHA-256 绑定产物，只校验结果 JSON 中的 shape、分辨率、中心和切片参数，不调用 pickle 反序列化。上游兼容格式由生成端负责，避免验证未可信结果时执行序列化载荷。

MID360 的临时现场验证使用 `--scene Building --ground-height -0.9`。这是一个
provisional MID360 override，基准场景仍明确记录为 `Building`；它只覆盖
`ground_h`，并不是 PCT 上游的 Building 参数（not the official Building configuration），
也不得冒充官方配置。未提供 `--ground-height` 时，离线驱动严格使用
上游 scene config，不覆盖任何场景参数。产物另外记录从 pinned scene config
读取的 `official_ground_h`；validator 按 pinned scene 语义核对该值，并要求
`slice_h0 = effective_ground_h + slice_dh`，不能用一组彼此自洽的改写字段绕过。
