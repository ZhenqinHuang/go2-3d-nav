# MID360–D435i 无靶标标定实施计划

## 1. 环境

- 安装并验证WSL2与Docker Desktop。
- 拉取`koide3/direct_visual_lidar_calibration:humble`，记录镜像digest和架构。
- 建立`input/`只读、`work/`可写、`results/`原子发布的目录合同。

## 2. 官方样例门禁

- 下载官方ROS2 Livox示例数据并记录SHA-256。
- 执行`preprocess`，验证输出PLY、PNG和`calib.json`完整。
- 执行SuperGlue自动初值、人工初值和NID fine registration。
- 保存viewer投影截图和结果变换；该步骤只证明工具链可运行，不证明本机外参。

## 3. 自采数据适配

- 审计bag topic、type、count、frame、CameraInfo profile和时间范围。
- 将MID360 `CustomMsg`离线转换为保留intensity/time语义的`PointCloud2`，或使用独立标定采集模式直接录制PointCloud2。
- 转换前后消息计数、时间范围和字段合同必须可审计，原bag保持不变。

## 4. 正式采集

- 采集5–10段静止10–15 s bag，覆盖不同距离、朝向、纹理和几何。
- 预先划分训练集与至少2段held-out集，不允许看结果后重新划分。
- 每段完成SQLite检查、metadata检查、SHA-256和双份备份。

## 5. 求解

- 训练集执行统一preprocess。
- 路径A：SuperGlue + automatic initial guess + NID。
- 路径B：至少6组分散人工对应点 + NID。
- 比较两条路径的外参差异并记录优化日志。

## 6. 验收

- 在训练集与held-out集生成投影叠加图。
- 检查近、中、远距离及图像四角的边缘对齐。
- 输出`T_lidar_camera`原始定义、逆变换、4×4矩阵和ROS TF建议值。
- 未通过双初值一致性和held-out检查时，不修改运行配置。

## 7. 仓库边界

公开仓库只提交脚本、配置模板、运行说明和脱敏结果摘要。bag、图像、点云、地图、设备序列号、网络地址和访问凭据均留在受控数据存储中。
