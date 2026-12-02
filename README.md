# 六旋翼无人机异构域控机载软件 · 嵌入式 Linux 核心模块参考实现

[![C++14 CI](https://github.com/xianggan412-design/uav-embedded-linux-pipeline/actions/workflows/ci.yml/badge.svg)](https://github.com/xianggan412-design/uav-embedded-linux-pipeline/actions/workflows/ci.yml)
![C++14](https://img.shields.io/badge/C%2B%2B-14-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Embedded Linux](https://img.shields.io/badge/Embedded%20Linux-ARM64-FCC624?style=flat-square&logo=linux&logoColor=black)
![SocketCAN](https://img.shields.io/badge/Bus-SocketCAN%20%7C%20UDP-4B8BBE?style=flat-square)
![License: MIT](https://img.shields.io/badge/License-MIT-green?style=flat-square)

> **开源脱敏说明**：本仓库为个人在“六旋翼无人机自主避障与飞控系统”项目中负责 ARM64 Embedded Linux 侧研发后的**脱敏技术复盘与独立可运行 C++14 参考实现**。原项目中的专有域控 SDK（AUTOSAR AP / HAF / AscendCL 头文件与生成代码）、第三方算法库、离线模型权重及内网配置均已剥离，所有核心通信、并发、日志、像素处理与运维模式均重构为无外部依赖、可在标准 Linux / macOS 上直接编译验证的工程模块。

---

## 项目背景与实机验证概览

基于异构域控制器（ARM64 Linux SoC + 硬实时多核 MCU）搭建六旋翼无人机机载软件链路，接入激光雷达、单目相机、双天线组合惯导、激光高度计与 DroneCAN 电调，打通 **多源感知 → 局部避障规划 → 跨核实时飞控** 闭环，支撑完成 **15 组 HIL 硬件在环测试** 与 **16 架次**户外稳定飞行及自主避障试飞验证。

```mermaid
flowchart LR
    subgraph SENSORS["传感器与地面站"]
        CAN["双路 SocketCAN\n惯导 + 激光高度计"]
        LIDAR["固态雷达 UDP"]
        CAM["1080p 相机流"]
        GCS["地面站 UDP"]
    end

    subgraph SOC["ARM64 Linux SoC 机载软件"]
        RX_CAN["FairCanMultiplexer\npoll() + O_NONBLOCK 排空"]
        PERC["DropOldestQueue 雷达管线\n+ 零拷贝视觉推理 (48 ms)"]
        GW["双源聚合网关 & 协议状态机\n+ 300 MB 日志轮转 + 优雅退出"]
    end

    subgraph MCU["实时 MCU 飞控"]
        FCS["串级 PID + DroneCAN 电调"]
    end

    CAN --> RX_CAN --> PERC
    LIDAR --> PERC
    CAM --> PERC
    PERC -- "DDS 50 Hz 规划指令" --> GW
    GCS <-- "UDP 二进制协议" --> GW
    GW <-- "SOME/IP over UDP (<=1396B)" --> FCS
```

---

## 核心工程模块与测试覆盖

| 工程问题 / 能力 | 关键指标与设计 | 参考实现 | 自动化测试 |
| :--- | :--- | :--- | :--- |
| **双路 SocketCAN `poll()` 饥饿修复** | 公平遍历全就绪 fd + `O_NONBLOCK` 排空至 `EAGAIN` + 帧数配额封顶（CPU `< 5%`）；`uint16_t` 偏航防溢出 + 相位解缠绕 50 帧防死锁 + 高度计动态限幅 | [`can_multiplexer.cpp`](src/can_multiplexer.cpp) | [`test_can_multiplexer.cpp`](tests/test_can_multiplexer.cpp) |
| **二进制协议状态机与双源聚合网关** | 可重入 9 状态逐字节 FSM（抗粘包/断包/乱码 + 长度越界防护 + XOR 校验）；双锁互补快照聚合与 `MANUAL_CTRL` 总线静默；`≤ 1396 B` 防 IP 分片 | [`binary_protocol.cpp`](src/binary_protocol.cpp) | [`test_protocol_and_udp.cpp`](tests/test_protocol_and_udp.cpp) |
| **多线程 UDP 优雅退出** | `SO_RCVTIMEO` + `shutdown(SHUT_RDWR)` 先于 `join()` 与 `close(fd)`（杜绝 FD 复用竞态）；`condition_variable::wait_for` 毫秒级唤醒 30 s 心跳线程 | [`graceful_udp_gateway.cpp`](src/graceful_udp_gateway.cpp) | [`test_protocol_and_udp.cpp`](tests/test_protocol_and_udp.cpp) |
| **点云防背压与 300 MB 黑匣子轮转** | `DropOldestQueue<T>`（`mutex + cv + deque`）保时效防滞后（雷达单帧均值 `60.9 ms`）；8 B 时间戳二进制日志自动按阈值轮转 | [`drop_oldest_queue.hpp`](include/uav_ref/drop_oldest_queue.hpp)、[`rotating_logger.cpp`](src/rotating_logger.cpp) | [`test_queue_and_logger.cpp`](tests/test_queue_and_logger.cpp) |
| **零拷贝缓冲池防断流与视觉工具** | 按帧字节数 `<1%` 容差识别 `UYVY` 并转 `YUV422SP`；RAII 立即归还 5 槽位缓冲池防断流；规避二次 Sigmoid 饱和与跨类 NMS（端侧约 `48 ms`，mAP@0.5 `0.927`） | [`vision_buffer_utils.cpp`](src/vision_buffer_utils.cpp) | [`test_vision_utils.cpp`](tests/test_vision_utils.cpp) |
| **交叉编译与事务型多进程守护脚本** | `CMAKE_HOME_DIRECTORY` 缓存漂移自检；`iproute2` VLAN 幂等配置、`setsid` 进程组隔离与 `trap EXIT` 失败原子回滚 | [`scripts/`](scripts/) | `bash -n` 语法校验 |

---

## 目录结构

```text
uav-embedded-linux-pipeline/
├── CMakeLists.txt                       # CMake + CTest 构建与测试配置
├── Makefile                             # 零依赖快速构建、脚本校验与测试入口
├── include/uav_ref/                     # 核心 C++14 头文件
│   ├── can_multiplexer.hpp              # 公平 poll() CAN 多路复用 + 航向/高度滤波
│   ├── binary_protocol.hpp              # 可重入 9 状态二进制协议 FSM + 双源聚合器
│   ├── graceful_udp_gateway.hpp         # 阻塞 recvfrom 与长周期心跳优雅退出网关
│   ├── drop_oldest_queue.hpp            # 有界丢旧队列 + 滑动窗口耗时统计
│   ├── rotating_logger.hpp              # 300 MB 自动轮转二进制黑匣子日志器
│   └── vision_buffer_utils.hpp          # UYVY→YUV422SP、5 槽位 RAII 缓冲池与 NMS
├── src/                                 # 核心模块实现
├── tests/                               # 4 套端到端协议、并发与排障回归测试
├── scripts/                             # 脱敏 ARM64 交叉编译与 setsid/trap 守护脚本模板
└── docs/
    ├── architecture_and_protocols.md    # 异构双核架构与五层通信协议选型设计
    └── troubleshooting_case_studies.md  # 五大嵌入式 Linux 实战难点与排障复盘
```

---

## 快速构建与运行测试

无第三方外部依赖（仅需 C++14 编译器与标准 POSIX 环境）：

### 方式一：CMake + CTest（Linux / macOS）
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

### 方式二：Makefile 快速验证（含 Shell 脚本语法检查）
```bash
make test
```

预期输出：
```text
[PASS] test_can_multiplexer (poll starvation fix, yaw unwrap & altimeter verified)
[PASS] test_protocol_and_udp (FSM, aggregator, loopback & graceful shutdown verified)
[PASS] test_queue_and_logger (Drop-Oldest queue & rotating binary log verified)
[PASS] test_vision_utils (UYVY->YUV422SP, 5-slot MBUF pool & NMS verified)
```

---

## 相关链接

- 返回个人主页：[@xianggan412-design](https://github.com/xianggan412-design)
- 另一个嵌入式 Linux 项目：[低速两轮车抗扰自平衡控制系统 (`two-wheeler-balance-control`)](https://github.com/xianggan412-design/two-wheeler-balance-control)
