# defect_new_localizer

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-6A5ACD)](https://gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)

> **单目两视图立体 + 任意不规则缺陷的三维轮廓定位与可视化**  
> Two-view monocular stereo localization and 3D contour visualization of arbitrary surface defects on a cylinder.

用一台单目相机（Gazebo 仿真）从两个视角拍摄缺陷；**不做椭圆拟合**，直接检测缺陷掩码/轮廓，
用已知两视图位姿做立体校正与块匹配得到视差，三角测量还原缺陷表面点，最终在 RViz 中用闭合三维轮廓可视化。

---

## 流程

1. **全景预拍**：相机移到全景位（`r = overview_r = 0.50`，`z = 0.12`，方位 0°）拍一张 → 残差检测 → 像素射线 ∩ 圆柱 → 粗略方位/高度  
   （**仅这一步用到圆柱半径**）
2. **两视图近拍**：相机移到缺陷方位 `±sep_deg/2`（默认 ±10°），`view_r = 0.28`，高度瞄准缺陷，各拍 A/B 一张（已知相机位姿）
3. **缺陷检测**：两图分别做残差检测（前景腐蚀 → 3 次多项式照明拟合 → 残差阈值 → 形态学 → 最大连通域），得到掩码与轮廓；叠加图发布到 `/defect/contour_image`
4. **立体匹配**：用 A/B 已知位姿做 `cv2.stereoRectify` → 只在 A 的缺陷掩码内做 7×7 块匹配（SAD + 唯一性 + 代价阈值）→ 视差
5. **三角测量**：掩码内所有缺陷像素 → 三维点；同时记录光轴深度 Z 与到相机欧氏距离
6. **三维轮廓**：二维轮廓先平滑闭合（等弧长重采样 240 点 + 周期高斯 σ=3）；再用内部缺陷三维点**稳健拟合二次曲面** `z = f(x, y)`，轮廓射线与曲面求交 → 240 点闭合三维轮廓  
   （二次曲面由数据拟合，不依赖圆柱几何）
7. **可视化**：`/defect_marker` 发布红色闭合 LINE_STRIP 轮廓 + 圆柱网格；Marker 与图像均使用 `TRANSIENT_LOCAL`（深度 16），后启动的 RViz 也能收到

## 目录结构

```
defect_new_ws/
└── src/defect_new_localizer/        # ROS 2 包 defect_new_localizer
    ├── defect_new_localizer/
    │   ├── defect_capture.py        # 缺陷检测（椭圆拟合已注释保留）
    │   └── two_view_locator.py      # 全景预拍 + 两视图 + 双目 + 三维轮廓 + RViz
    ├── launch/simulation.launch.py  # 唯一启动入口
    ├── models/defect_cylinder/      # irregular_visual.stl / irregular_collision.stl + ground_truth.json
    ├── models/camera_rig/           # 单目相机 orbit_camera（640×480, FOV 60°）
    ├── rviz/defect.rviz             # Fixed Frame: world；Marker + Contour 图像 + Grid
    └── worlds/empty.world
```

## 环境要求

- Ubuntu 22.04（WSL2 可用）
- ROS 2 Humble：`gazebo_ros`、`rviz2`、`rclpy`、`sensor_msgs`、`visualization_msgs`
- Python 3.10：`numpy`、`opencv-python`

```bash
pip install -r requirements.txt
```

## 模型

| 项目 | 值 |
|---|---|
| 圆柱 | R = 50 mm，H = 200 mm，spawn 于世界 z = 0.02 |
| 缺陷 | **任意不规则星形浅坑**：9 个随机边界半径（12~28 mm）、方位 0°（+X）、中心 z ≈ 120 mm、最大深度 3.62 mm |
| 生成 | Blender 5.3 无界面脚本，seed=42；28812 个三角面 |
| 真值 | `models/defect_cylinder/ground_truth.json` |
| 网格 | `irregular_visual.stl`、`irregular_collision.stl` |

替换成自己的模型时，需要同步修改：

- `models/defect_cylinder/model.sdf` 里的 `<mesh><uri>`（Gazebo 显示）
- `two_view_locator.py` 的 `--mesh` 默认值（RViz 显示）或 launch 传参
- `--cyl-r`、`--z-min`、`--z-max`（全景粗定位参数）

## 编译与运行

```bash
cd defect_new_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch defect_new_localizer simulation.launch.py gui:=false rviz:=true
```

launch 参数：`gui`、`rviz`、`out`（默认 `~/captures/two_view`）、`overview_r=0.50`、`view_r=0.28`、`sep_deg=20`、`spawn_delay=6`、`node_delay=16`、`hold=90`。

`two_view_locator` 节点参数：`--cyl-r 0.05`、`--z-min 0.02`、`--z-max 0.22`、`--cyl-z0 0.02`、`--mesh`、`--threshold 6`、`--degree 3`、`--win 7`、`--smooth-k 25`、`--settle`、`--timeout`、`--hold`。

## 输出（`~/captures/two_view/`）

| 文件 | 内容 |
|---|---|
| `overview.png` / `overview_contour.png` | 全景预拍与检测结果 |
| `view_a.png`、`view_b.png` | 两视图原始图像 |
| `view_a_contour.png`、`view_b_contour.png` | 轮廓叠加（绿=原始，黄=平滑闭合） |
| `rect_a.png`、`rect_b.png` | 校正后的立体图 |
| `result.json` | 位姿、内参、缺陷方位/高度、`contour_points`（240 个：`u/v/x/y/z/depth_z/distance`）、`all_points` |

RViz 订阅：`/defect_marker`（Marker）、`/defect/contour_image`（Image）。

## 实测（不规则模型）

```
全景检出：方位 7.1°，高度 0.139 m；A/B 基线 0.097 m
掩码：A 2254 px / B 2341 px；匹配置信掩码 7143 px，通过 3984
轮廓：240 点（闭合）；内部点半径均值 49.6 mm（真值 50），轮廓点 49.2 mm
轮廓点距离：0.230 ~ 0.236 m（均值 0.232），光轴深度 0.230 ~ 0.235 m
z 范围：0.126 ~ 0.157 m
```

## 已知限制

- 依赖表面光照/纹理：浅坑（~3.6 mm）可稳定匹配；**深槽内壁无纹理时视差匹配失败**（有效点为 0）
- 三维轮廓用局部二次曲面拟合，缺陷跨越高曲率/棱边时可能不准
- 圆柱半径 R 仅用于第 1 步粗定位；换模型需同步 `--cyl-r`、`--z-min/--z-max` 与两处网格引用
- 安装时入口脚本会装到 `install/<pkg>/lib/<pkg>`（已提供 `setup.cfg`）；若 launch 报找不到可执行文件，请检查该目录

## 相关仓库

- 旧版（椭圆缺陷 + 射线-圆柱映射 + 3DGS + F1）：**`defect_localizer`**

## License

[Apache-2.0](LICENSE) © 2026 everything-ggg
