# 私有地图放置说明

公开仓库不包含真实 PCD/PGM/YAML 地图。现场地图会暴露环境几何，也会显著增大 Git 历史。

部署时在仓库外保存：

```text
/home/nvidia/Go2_Nav_ws_data/maps/<map-id>/
  map.pcd
  map.yaml
  map_manifest.json
  sha256.txt
```

代码中的地图参数应使用绝对路径指向该目录。`map_manifest.json` 至少记录地图 ID、创建时间、坐标系、分辨率、原点、生成工具 commit 和 PCD/PGM 的 SHA-256。
