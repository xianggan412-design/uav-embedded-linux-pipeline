# 五大嵌入式 Linux 实战难点与排障复盘

本文总结了无人机机载 Linux 软件研发与实飞验证过程中定位解决的 5 个典型底层系统问题，均在 `src/` 与 `tests/` 中提供了脱敏可运行的 C++14 复现与验证代码。

---

## 难点 1：双路 SocketCAN `poll()` 饥饿与旧帧积压

- **现象**：规划进程与激光雷达进程复用同一套惯导/高度计 CAN 解析代码。规划进程秒级初始化成功，但雷达进程每次都在等待 `can2` 激光高度计（`0x003`）数据时超时。
- **定位链路**：
  1. `candump can2` 证实物理总线与驱动正常；
  2. 核对 SocketCAN 内核广播机制，排除多进程抢占假说；
  3. 埋点统计 CAN ID 接收计数，发现雷达进程 10 秒内收到 104 帧全为 `can0`（高频 100~200 Hz 惯导），`can2` 为 **0 帧**。
  4. **根因**：雷达主循环受点云耗时影响调用较慢，`can0` 内核 `sk_buff` 队列长期非空；原代码在 `poll()` 返回后遍历 `fds[0..1]`，从 `fds[0]` 读完 **1 帧**便直接 `return true`，导致永远执行不到 `fds[1]`（`can2` 被饿死），且 `can0` 自身不断积压过期姿态。
- **方案与权衡**：改为**公平遍历所有 `POLLIN` 就绪描述符 + `O_NONBLOCK` 循环 `read()` 排空至 `EAGAIN` + 单次最大帧数配额封顶（20→64 帧）**防止总线异常风暴卡死主线程，并配合 `CAN_RAW_FILTER` 内核态过滤无关报文。修复后 `can2` 100% 正常，CPU 占用低于 **5%**。
- **参考实现与测试**：[`can_multiplexer.cpp`](../src/can_multiplexer.cpp) · [`test_can_multiplexer.cpp`](../tests/test_can_multiplexer.cpp)

---

## 难点 2：相机零拷贝 MBUF 缓冲池耗尽断流与 NPU 二次 Sigmoid 饱和

- **现象**：1080p@30fps 相机通过零拷贝共享内存接入后依次出现三个问题：① 硬件缩放接口因私有 `imageType (1004)` 拒收；② 运行数帧后 `GetMbufImage` 持续超时断流；③ YOLOv5 输出检测置信度普遍饱和接近 `1.0`。
- **根因与解法**：
  1. **私有格式自适应**：通过单帧字节数（`1920 × 1080 × 2 = 4,147,200 B`，容差 `<1%`）识别真实格式为 `YUV422` 打包布局 `UYVY`，校验宽度 2 字节对齐后重排为半平面 `YUV422SP`，再由硬件 DVPP 分两步缩放转码为 `640×640 RGB`；
  2. **最小化零拷贝持有窗口**：上游共享内存环形池深度仅 **5 槽位**。将原始句柄拖到推理结束才释放或异常分支漏释放会迅速耗尽缓冲池。改为转换提取完成后**立即释放原始 MBUF 句柄**（并封装 RAII 兜底），同时将 DVPP 设备内存改为线程启动时对齐预分配；
  3. **分段落盘二分排查 NPU**：首帧自动落盘预处理前后的 `.yuv`/`.ppm` 与输出 `.json`，排除前处理色彩错误，定位到离线 `.om` 模型计算图已内置 `Sigmoid` 而 C++ 后处理重复激活。增加 `raw_max` 解码分支与跨类别 NMS 后，5 类低空目标实测 mAP@0.5 达 **0.927**，端侧单帧耗时约 **48 ms**。
- **参考实现与测试**：[`vision_buffer_utils.cpp`](../src/vision_buffer_utils.cpp) · [`test_vision_utils.cpp`](../tests/test_vision_utils.cpp)

---

## 难点 3：跨核通信异步聚合、MTU 防分片与 300 MB 日志轮转解耦

- **问题**：地面站控制指令（低频事件）与规划速度指令（50 Hz 周期流）节奏不同；全量飞控状态落盘需求与窄带无线数传转发速率冲突。
- **方案**：
  - 上行网关通过双互斥锁维护互补快照缓存，采用非可靠 UDP 事件避免 TCP 队头阻塞，并将单包限制在 `≤ 1396 B` 规避 IP 分片；
  - 机地协议手写 9 状态逐字节有限状态机 + 2 字节大端长度边界校验 + XOR 校验，自动跳过乱码与粘包/断包；
  - 下行网关将高频二进制黑匣子追加写盘（满 **300 MB** 自动切分轮转）与独立 **100 ms（10 Hz）** 地面站分包转发线程解耦。
- **参考实现与测试**：[`binary_protocol.cpp`](../src/binary_protocol.cpp) · [`rotating_logger.cpp`](../src/rotating_logger.cpp)

---

## 难点 4：点云算法背压延迟与多线程优雅退出

- **点云防背压**：10 Hz 雷达点云经地面分割、聚类与卡尔曼跟踪平均耗时 **60.9 ms**（复杂场景峰值 **97 ms**）。传统无界队列会在调度抖动时累积过期障碍物导致避障滞后。采用 `mutex + condition_variable + deque` 构建**有界丢旧队列（Drop-Oldest）**，满载时主动淘汰队头最旧帧，保证避障始终消费最新环境帧；导航同步线程改用 `steady_clock::sleep_until` 消除周期漂移。
- **阻塞线程毫秒级安全退出**：
  - 30 秒周期心跳线程由 `sleep` 重构为 `condition_variable::wait_for(30s, predicate)`，停止时 `notify_all()` 毫秒级唤醒并防御虚假唤醒；
  - 阻塞在 `recvfrom()` 的 UDP 接收线程通过 `SO_RCVTIMEO` + `shutdown(fd, SHUT_RDWR)` 先唤醒内核阻塞、再 `thread.join()`、最后 `close(fd)`，彻底规避跨线程直接 `close()` 引发的文件描述符复用竞态（FD Reuse Race）。
- **参考实现与测试**：[`drop_oldest_queue.hpp`](../include/uav_ref/drop_oldest_queue.hpp) · [`graceful_udp_gateway.cpp`](../src/graceful_udp_gateway.cpp)

---

## 难点 5：16 位航向角溢出、抗死锁容忍状态机与事务型启停脚本

- **航向角溢出与防死锁**：针对 `0 ~ 360.00°`（放大 100 倍为 `0 ~ 36000`）按有符号 `int16_t` 强转导致超过 `327.67°` 溢出为负数的缺陷，修正为 `uint16_t` 解码并统一 `NED → ENU` 坐标转换；在抗磁干扰过滤中，先将角度差归一化到 `[-180°, 180°]`（相位解缠绕），拦截单帧 `> 30°` 毛刺，并在连续异常达 **50 帧** 时强制采纳新基准打破滤波死锁；激光高度计同步加入区间校验（`[-2, 300] m`）与动态斜率限幅（`1.5 m + 8.0 m/s · dt`）。
- **原子回滚运维脚本**：使用 `setsid` 让每个服务运行于独立进程组，结合 `trap cleanup_partial_start EXIT`——任一依赖服务探活失败即向已启动的整个进程组（`kill -TERM -- -$pid`）回收清理，杜绝外场调试残留孤儿进程占用端口。
- **参考实现与脚本**：[`can_multiplexer.cpp`](../src/can_multiplexer.cpp) · [`service_launcher.sh`](../scripts/service_launcher.sh)
