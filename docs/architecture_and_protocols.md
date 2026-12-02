# 异构域控系统架构与五层通信协议设计

## 1. 为什么采用 ARM64 SoC + 实时 MCU 异构架构？

低空自主避障无人机同时存在两类截然不同的计算约束：

- **ARM64 Linux SoC（高算力感知与规划）**：承载单目相机 NPU 目标检测、固态激光雷达 3D 点云聚类跟踪、局部避障轨迹规划、无线数传网关与二进制飞行日志记录。通用 Linux 内核存在毫秒级调度抖动，不适合直接承担高频电调控制。
- **实时多核 MCU（硬实时飞控闭环）**：具备微秒级确定性中断响应与核间隔离能力，负责传感器/遥控器 CAN 采集、串级 PID 控制律解算与 DroneCAN 电调驱动。即使 Linux 侧发生偶发超时或重启，MCU 仍可独立保持飞行姿态并立即响应飞手手动接管。

```mermaid
flowchart TB
    subgraph SENSORS["机载传感器与地面站"]
        CAM["单目相机 1080p@30fps\nUYVY 图像流"]
        LIDAR["固态激光雷达\n千兆以太网 UDP 组播"]
        CAN["双路 500kbps CAN\ncan0: 组合惯导 / can2: 激光高度计"]
        GCS["地面站 PC\n无线数传电台"]
    end

    subgraph SOC["ARM64 Embedded Linux SoC 侧"]
        CAM_NODE["视觉检测进程\nUYVY→YUV422SP + DVPP + NPU YOLOv5"]
        LIDAR_NODE["雷达感知进程\nDrop-Oldest 队列 + 3D 聚类跟踪 + ENU 变换"]
        PLAN_NODE["避障规划进程\n全局搜索 + 局部轨迹优化 + 安全仲裁"]
        SRV_NODE["上行通信网关\n双异步源缓存聚合 + 50 Hz 跨核下发"]
        CLI_NODE["下行通信网关\n300 MB 二进制日志轮转 + 10 Hz 地面转发"]
    end

    subgraph MCU["硬实时 MCU 飞控侧"]
        FCS["多核实时飞控\n惯导/遥控采集 · 串级 PID · DroneCAN 电调"]
    end

    CAM -- "1. DDS + MBUF 零拷贝" --> CAM_NODE
    LIDAR -- "UDP 组播" --> LIDAR_NODE
    CAN -- "4. SocketCAN (内核过滤 + 多进程扇出)" --> LIDAR_NODE
    CAN -- "4. SocketCAN" --> PLAN_NODE

    CAM_NODE -- "2. DDS (2D 检测框)" --> PLAN_NODE
    LIDAR_NODE -- "2. DDS (3D 跟踪障碍物)" --> PLAN_NODE
    PLAN_NODE -- "2. DDS (50 Hz 规划速度)" --> SRV_NODE

    GCS -- "5. UDP 自定义二进制协议" --> SRV_NODE
    CLI_NODE -- "5. UDP 自定义二进制协议 (10 Hz)" --> GCS

    SRV_NODE -- "3. SOME/IP over UDP" --> FCS
    FCS -- "3. SOME/IP over UDP (<=1396B)" --> CLI_NODE
```

---

## 2. 五层通信机制选型与权衡

| 链路层级 | 协议机制 | 带宽 / 频次特征 | 核心选型理由 |
| :--- | :--- | :--- | :--- |
| **1. 相机图像接入** | **DDS + MBUF 共享内存零拷贝** | `1920×1080×2 @ 30fps`（约 `124 MB/s`） | 常规 Socket 用户态/内核态拷贝开销过高；通过共享内存池仅传递句柄，实现跨进程零拷贝。 |
| **2. SoC 内部算法模块** | **DDS Pub/Sub** | 10~50 Hz 结构化目标/控制消息 | 发布订阅彻底解耦感知、规划与通信进程，支持域隔离与单进程独立重启。 |
| **3. SoC ↔ MCU 跨核链路** | **SOME/IP over UDP（非可靠事件）** | 50 Hz 上行控制 / 高频下行遥测，单包 `≤ 1396 B` | 实时控制最怕 TCP 丢包重传造成的**队头阻塞（HOL Blocking）**导致过时指令延迟到达；单包限长 `< 1500 B` MTU 避免 IP 层分片。 |
| **4. 组合惯导与高度计** | **Linux SocketCAN** | 500 kbps，100~200 Hz 惯导 + 低频高度计 | 网络协议栈原生支持多进程广播扇出（规划与雷达进程互不抢占）与 `CAN_RAW_FILTER` 内核态过滤。 |
| **5. 机地无线数传** | **UDP + 紧凑二进制协议** | 窄带无线电台，10 Hz 遥测 + 事件指令 | 紧凑帧结构（帧头 `0xFF 0xFC` + CMD + 大端长度 + 载荷 + XOR + 帧尾 `0xA1 0xA2`），配合逐字节状态机抵御粘包、断包与误码。 |

---

## 3. 工程关键控制机制

1. **双异步源互补缓存聚合**：地面站参数/任务指令为低频事件触发，规划速度指令为 50 Hz 周期流；通信网关通过两把互斥锁分别维护最新有效快照，任一侧到达即拼装下发并完成定点到浮点单位转换（`mm/s → m/s`、`mrad/s → deg/s`）。
2. **读写速率解耦与黑匣子轮转**：MCU 上报的全量飞控状态在回调中附加 8 字节毫秒时间戳高速落盘（满 **300 MB** 自动切分轮转），同时仅更新互斥锁保护的最新内存快照，由独立低频线程按 **100 ms（10 Hz）** 拆包转发地面站，避免窄带无线链路被撑爆。
3. **手动接管总线静默**：检测到飞手通过遥控器切入手动模式（`MANUAL_CTRL`）时，Linux 规划节点主动停止发送规划控制包，确保人工救机拥有绝对控制优先级。
