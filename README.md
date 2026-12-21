# ORB-SLAM3 D435i

本项目使用 Intel RealSense D435i 的左右红外相机运行双目 ORB-SLAM3。当前入口是独立 C++ 程序，不需要启动 ROS。

## 启动

启动容器

在笔记本终端执行：

```bash
docker start orb_slam3
docker exec -it orb_slam3 bash
```

## 建图

进入容器后，在任意目录执行以下命令。

```bash
/root/ORB_SLAM3/ORB_SLAM3/mapping
```

默认使用 `Vocabulary/ORBvoc.txt` 和 `Examples/Stereo/RealSense_D435i.yaml`。也可在命令后依次指定词汇表和配置模板路径。

程序会读取 D435i 的左右红外图像，并在启动时读取相机内参和双目基线，生成本次运行的配置文件。会话目录名使用中国标准时间。运行期间按 `Ctrl+C` 正常退出，程序会保存地图和轨迹。

## 纯定位

在容器内任意目录任选一条命令。

```bash
# 自动加载最新地图
/root/ORB_SLAM3/ORB_SLAM3/localize

# 指定地图，请替换为实际目录名
/root/ORB_SLAM3/ORB_SLAM3/localize /root/ORB_SLAM3/ORB_SLAM3/maps/D435i_20261212_171846_tlnmrz
```

默认按目录名中的北京时间选择最新的建图记录，跳过缺少或为空的 `map.osa`、`D435i.yaml`。手动指定时可传目录或 `map.osa` 路径。

将相机对准建图时见过的场景。`Searching saved map...` 表示正在搜索，`Tracking fixed map` 表示已定位。橙线显示本次轨迹，按 Ctrl+C 退出，原地图和轨迹保持不变。

## 建图输出

每次建图的文件保存在 `/root/ORB_SLAM3/ORB_SLAM3/maps/D435i_日期_时间_随机码/`，包括：

- `D435i.yaml`：本次运行的相机参数
- `map.osa`：保存的 ORB-SLAM3 地图
- `CameraTrajectory.txt`：相机轨迹
- `KeyFrameTrajectory.txt`：关键帧轨迹

这些文件位于笔记本项目目录的 `ORB_SLAM3/maps/` 下。启动前需连接 D435i，并使用已配置好相机 USB、显示窗口和依赖库的 `orb_slam3` 容器。

## 重新编译

在容器内进入 `/root/ORB_SLAM3/ORB_SLAM3` 后执行：

```bash
cmake --build build -j4 --target stereo_realsense_D435i
```

# 准备尝试的方案
1.ORB-SLAM3 + Fast-FoundationStereo + 占据地图。
2.ORB-SLAM3 + RGB 地面语义分割 + IPM
3.ORBSLAM3-grid-mapper 和 orb_slam2_ros_oc
4.occ 如ParkOcc