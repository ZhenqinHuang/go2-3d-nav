# PCT + SCAN Web 控制台本地验证报告

日期：2026-08-13

基线提交：`517a80ed92f801de32215793fd1f0e36ca71072b`

分支：`Web-console`

## 范围与安全边界

本报告只覆盖 Windows 开发机上的源码、契约、前端 production build 和离线 fixture。验证期间没有连接或修改 Jetson，没有启动 ROS 节点、导航、systemd 或任何机器人运动接口。

**Jetson service cutover and physical motion not yet performed.**

## 环境

| 工具 | 版本 |
|---|---|
| Python | 3.12.4 |
| pytest | 7.4.4 |
| Node.js | v22.16.0 |
| pnpm | 11.19.0 |
| Git | 2.52.0.windows.1 |

本机没有可用 npm/npx；前端使用工作区自带的 pnpm 执行等价 Vitest、ESLint 和 Vite 命令，没有安装新依赖。Bash 语法检查通过 WSL 对 Git index 对应的 LF 内容执行，避免 Windows checkout 的 CRLF 干扰续行符。

## 自动化结果

| 检查 | 结果 |
|---|---|
| `python -m pytest -q` | `413 passed in 11.91s`（复核修复后最终复跑） |
| Task 14 指定 Python 子集 | `303 passed in 3.68s` |
| `pnpm test -- --run` | 6 files，`41 passed` |
| `pnpm run lint` | exit 0，无 warning/error |
| `pnpm run build` | exit 0，88 modules；JS 830.38 kB，CSS 35.86 kB |
| Bash `-n`：本轮修改的 install/bringup scripts | exit 0 |
| `git diff --check` | exit 0（Vite 生成文件换行归一化后无差异） |

Vite 在 Windows 重写了两个已提交 production 文件的换行和 shader 尾随空白；归一化后这两个文件与 `HEAD` 完全一致，因此没有提交无语义的生成文件噪声。

## 独立复核后的阻断修复

- `stop_all.sh` 的冻结、撤销授权、零速和 topic 检查均使用 TERM 后强制 KILL 的硬超时；冻结发布显式使用 reliable + transient-local，与 SCAN 冻结订阅匹配。navigation unit 的 `ExecStop` 使用 `--service-stop`，不会递归停止自身。任何一项超时都不会阻止后续安全动作和进程停止。
- `check_system.sh` 使用同样的 QoS 读取冻结 latch，不再以默认 volatile reader 判断安全状态。
- 新增 `pct_plan_route.py --check-runtime`：验证活动 bundle hash，加载固定 PCT checkout、原生 closure 和当前 Tomogram，并在加载后再次验证 checkout、closure 和 bundle。`start_navigation.sh` 和 base check 不再把 `--help` 当作运行时证明。
- 生产建图改为 Web 后端单一进程所有者。旧 shell 入口 fail-closed，竞争的 `go2-mapping.service` 不再安装，避免 CLI 启动 FAST-LIO 后 Web 无法接管停止与 Tomogram 激活。

## Fixture UI

production bundle 仅绑定 `127.0.0.1:4173`，访问 `/?fixture=1`。fixture 显示 Global View、Local View、8 项健康条、Tomogram ready、hash 绑定的 PCT route preview 和确认按钮；页面明确标记 `FIXTURE · OFFLINE`。

| 截图 | Viewport | Bytes | SHA-256 |
|---|---:|---:|---|
| `pct-scan-fixture-desktop.png` | 1440 × 1000 | 97,774 | `4729f9eaea6ebc7afec62531b9e5e9e0f27dd66df4acef0b1f19a0e313fca2ab` |
| `pct-scan-fixture-narrow.png` | 760 × 1000 | 56,620 | `7135394b789f4cff1a39329560ec689f128078293b8e4a8f000985242bc30f1c` |

浏览器检查：

- desktop `clientWidth == scrollWidth == 1440`，页面高度 1000；
- narrow `clientWidth == scrollWidth == 760`，所有 button 均在 viewport 内；
- browser console 无 warning/error；
- 两种 viewport 均显示有效 Global/Local geometry、清晰状态和完整确认区；
- 未出现旧二维导航标签。

## 聚焦安全搜索

前端原始搜索只命中 `RosbridgeConnection.ts` 中用于固定 allowlist 订阅的 `ROSLIB.Topic`，以及测试文件中的禁止词。排除测试后搜索 `.publish(`、`/lowcmd`、`/api/sport/request`、`NavigateToPose` 返回 `NO_FRONTEND_RUNTIME_WRITE_MATCHES`。

对 production launch、bringup、package manifests 和 Web 入口搜索旧二维运行时词表，没有活动 Nav2/二维启动路径。`scripts/map_bundle.py` 和 `MappingManager` 中仍保留不被 PCT/SCAN 流程调用的旧 schema 读取兼容代码，本轮没有扩大修改范围。其他未过滤结果属于：

- 阻止回归的负向契约测试；
- 2026-07 历史控制链文档和实施计划；
- `package-lock.json` integrity 字符串中的偶然大小写子串。

活动 package manifests、launch、bringup、Web backend/frontend 和 gateway runtime 没有旧二维运行时依赖。

## 未执行项

- 未在 ROS 2 Foxy/aarch64 上执行 colcon build 或运行 PCT/SCAN 节点；
- 未生成现场 PCT runtime audit，未验证 Jetson CUDA/原生 closure；
- 未切换 Jetson release 或 service；
- 未进行零运动门禁、低速闭环、故障注入或回滚演练；
- 未宣称生产闭环或实机导航通过。

这些项目属于实施计划 Task 15，需要新的明确授权和现场操作员。
