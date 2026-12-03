# G1 人形机器人自主导航与智能巡检系统

基于 ROS 2 Humble、Gazebo Classic 11、MuJoCo 与 Navigation2 的人形机器人联合仿真项目，面向大型展厅、室内导览及自主巡检场景。

## 技术栈

C++ · Python · Linux · CMake · ROS 2 · DDS · UDP · Gazebo · MuJoCo · Nav2 · AMCL · RViz2 · TF2 · URDF · SDF

## 项目功能

- G1 23 自由度模型、双足动力学、神经网络步态及 PD 关节控制。
- 双腿交替迈步与自然摆臂。
- 40 m × 30 m 展厅场景及双层虚拟激光雷达。
- Gazebo 与 MuJoCo 联合仿真，UDP 姿态同步及仿真时钟检查。
- 二维栅格地图加载、AMCL 定位、Nav2 全局规划与局部控制。
- 十点巡检任务、导航超时及失败检测。
- RViz 地图、雷达、机器人及导航路径可视化。
- 导航生命周期、重复节点及 TF 检测。

## 系统架构

```mermaid
flowchart TD
    A[巡检任务] --> B[Nav2 导航]
    B --> C[ROS2 cmd_vel]
    C --> D[运动桥接]
    D --> E[MuJoCo 动力学与步态]
    E --> F[UDP 姿态同步]
    F --> G[Gazebo 环境与模型]
    G --> H[虚拟激光雷达]
    E --> I[里程计与 TF]
    H --> J[AMCL 定位]
    I --> J
    J --> B
    H --> K[RViz]
    I --> K
    B --> K
```

## 开发环境与依赖

- Ubuntu 22.04（支持 WSL2）、ROS 2 Humble、Gazebo Classic 11、VS Code。
- Navigation2、SLAM Toolbox、RViz2、Python、C++ 编译工具及 MuJoCo。
- 联合仿真依赖配套 G1_Guide 工程中的机器人模型与步态权重；具体路径及 Python 环境以 `walk_patch` 中的配置为准。
- 第三方模型和资源须按其原始许可证获取。若仓库未包含 vendor 资源，需要根据模型引用和准备脚本另行获取。

## 工程结构

| 路径 | 说明 |
| --- | --- |
| `walk_patch/` | 联合仿真、运动桥接、巡检及检测脚本 |
| `tools/` | 模型准备与 ROS 2 数据桥接 |
| `large_hall.world` | 展厅仿真场景 |
| `maps/` | 仿真地图 |
| `g1_walk.sdf` / `g1_walk.urdf` | 机器人模型描述 |
| `nav2_walk.yaml` | 导航参数 |
| `hall_walk.rviz` | RViz 可视化配置 |
| `env.sh` | ROS 2 环境配置 |

## 启动方法

在依赖安装、模型资源准备及联合仿真插件编译完成后，依次打开四个终端。

### 终端 1：联合仿真

```bash
cd ~/A3/G1_Gazebo_Hall_Lab
bash walk_patch/run_sim.sh
```

### 终端 2：导航

```bash
cd ~/A3/G1_Gazebo_Hall_Lab
bash walk_patch/run_nav.sh
```

### 终端 3：RViz

```bash
cd ~/A3/G1_Gazebo_Hall_Lab
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=2
bash walk_patch/run_rviz.sh
```

### 终端 4：巡检

```bash
cd ~/A3/G1_Gazebo_Hall_Lab
bash walk_patch/start_patrol_checked.sh
```

## 仿真与真机迁移

本项目采用 ROS 2 标准速度、雷达、里程计及 TF 接口，为后续 Unitree SDK2 真机适配提供导航业务基础。真机需要独立的硬件适配、实际地图、传感器标定和安全联调，不能直接使用虚拟传感器或仿真地图。

## 当前状态

联合仿真架构、导航接口及巡检程序已开发。完整十点巡检稳定性、提速后的同步性能和真实硬件适配仍需验证。本项目不宣称已完成实机验收。

## 第三方资源

第三方模型、算法、权重和依赖遵循各自的原始许可证。本项目与宇树官方 SDK 的授权相互独立。
