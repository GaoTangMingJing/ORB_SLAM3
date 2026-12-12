# 项目协作说明

## 仓库和运行环境

- 当前 Git 仓库根目录是 `/home/jia/Robotic/ORB_SLAM3`。
- ORB-SLAM3 源码位于仓库内的 `ORB_SLAM3/`。同级的 `Pangolin/`、`librealsense/`、`opencv-4.4.0/` 是项目依赖。
- 笔记本上通过名为 `orb_slam3` 的 Docker 容器开发。源码在容器中的 `/root/ORB_SLAM3/ORB_SLAM3`，对应宿主机仓库里的 `ORB_SLAM3/`。
- 容器为 Ubuntu 20.04 x86_64、ROS Noetic 环境，使用 OpenCV 4.4.0（`/opt/opencv-4.4.0`）。D435i 已配置 USB 热插拔和显示窗口。
- 用户的目标部署平台是 Ubuntu 20.04 板子。当前笔记本程序验证不代表板端已部署或验证。

## 当前程序

在容器内源码目录用 `./mapping` 启动建图。脚本切换到自身目录后直接执行双目程序。仍支持同时传入词汇表和模板路径。

- 当前入口为 `ORB_SLAM3/Examples/Stereo/stereo_realsense_D435i.cc`，使用 D435i 左右红外相机做双目 SLAM，640×480、30 FPS。
- 这是独立 C++ 程序，不是 ROS 节点。当前尚未接入 ROS 导航。
- 相机启动后读取实际左右相机内参与基线，并从 `ORB_SLAM3/Examples/Stereo/RealSense_D435i.yaml` 模板生成本次运行配置，放在 `ORB_SLAM3/maps/D435i_.../D435i.yaml`。会话目录名使用 `Asia/Shanghai` 时间，与容器默认 UTC 时区无关。
- 正常按 Ctrl+C 退出后保存 `map.osa`、`CameraTrajectory.txt` 和 `KeyFrameTrajectory.txt` 到本次运行目录。地图目前是正常退出时保存，不是运行中的定时保存。
- 运行命令和用户操作说明维护在仓库根目录 `README.md`。官方算法文档在内层 `ORB_SLAM3/README.md`，除非任务需要，不要覆盖它。

- x86_64 Docker 内 D435i 入口默认使用 Mesa 软件渲染、关闭多重采样和 GTK 辅助功能桥，已有环境变量优先。重建容器时安装 libcanberra-gtk-module 和 libcanberra-gtk3-module。

## 构建和维护

- 容器内源码目录：`/root/ORB_SLAM3/ORB_SLAM3`。
- 更新双目程序后可构建目标：`cmake --build build -j4 --target stereo_realsense_D435i`。
- CMake 使用 OpenCV 4.4.0、Pangolin 和 librealsense。若重新配置构建目录，检查 `OpenCV_DIR=/opt/opencv-4.4.0/lib/cmake/opencv4`、`Pangolin_DIR=/usr/local/lib/cmake/Pangolin` 和 `realsense2_DIR=/usr/local/lib/cmake/realsense2`。
- `ORB_SLAM3/src/Settings.cc` 对 Rectified 双目校准对象有本项目修复。调整设置对象生命周期时需避免重新引入未初始化指针问题。
- 关闭流程会等待后台建图和回环线程，再写入地图。修改 `System::Shutdown`、查看器退出或信号处理时，保留正常关闭和地图完整保存能力。
- 地图运行目录由 `ORB_SLAM3/.gitignore` 忽略。不要把运行产生的大地图和轨迹加入 Git。

## 协作方式

- 用户希望先和助手确认方案，再由助手执行；已经明确的任务直接执行，操作前简要说明范围。
- 用户通常通过本会话查看结果。修改完成后说明改了什么和验证情况，不要要求用户代做本地文件操作。
- 未经用户要求，不要从 ORB-SLAM3 上游拉取更新或改动依赖版本。项目以当前仓库为准。

## 固定地图定位

- 在内层源码目录运行 Python 3 启动器 `./localize [会话目录或 map.osa]`，默认按目录名中的北京时间排序。定位入口复用双目二进制的 `--localize` 分支。
- 加载会话标定，选取 Atlas 内关键帧最多的有效子图。固定模式通过官方 Relocalization 和 TrackLocalMap 定位，丢失时继续搜索，禁止新建、重置或保存地图。加载成功和定位成功需分开判断。
