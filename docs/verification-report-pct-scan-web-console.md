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

本机没有可用 npm/npx；前端使用仓库已配置的 pnpm 执行等价 Vitest、ESLint 和 Vite 命令，没有安装新依赖。Bash 语法检查显式使用 `C:\Program Files\Git\bin\bash.exe`，避免默认 WSL 入口。

## 自动化结果

| 检查 | 结果 |
|---|---|
| `python -m pytest -q` | `410 passed in 11.06s`（最终复跑） |
| Task 14 指定 Python 子集 | `303 passed in 3.68s` |
| `pnpm test -- --run` | 6 files，`41 passed` |
| `pnpm run lint` | exit 0，无 warning/error |
| `pnpm run build` | exit 0，88 modules；JS 830.38 kB，CSS 35.86 kB |
| Git Bash `-n`：root/bringup/Web/gateway scripts | exit 0 |
| `git diff --check` | exit 0（Vite 生成文件换行归一化后无差异） |

Vite 在 Windows 重写了两个已提交 production 文件的换行和 shader 尾随空白；归一化后这两个文件与 `HEAD` 完全一致，因此没有提交无语义的生成文件噪声。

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

对 `src scripts` 排除 tests、docs、lockfile 和测试源码后搜索旧二维运行时词表，返回 `NO_ACTIVE_RUNTIME_MATCHES`。未过滤搜索的剩余结果仅属于：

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
