# Team016 · STM32 自主迷宫小车

基于 NUCLEO-F446RE、FreeRTOS 和 CMSIS-RTOS2 的差速小车。车载固件负责感知、定位、建图、路线选择和轮速闭环。PC 提供任务设置、遥测展示和数据导出。

**当前快照 [v7.0](https://github.com/FranzFJoseph/ESD-AMR-Team016/tags) · 2026-12-14**。本次导入保留团队发布的固件逻辑。现有保护开关及旧测试的差异见下文。归档标签只标识源码，不能据此确认板载版本或实车表现。

## 快速定位

| 入口 | 用途 |
|---|---|
| [firmware](firmware) · [build.ps1](firmware/build.ps1) | CubeIDE 工程、HAL、CMSIS、FreeRTOS 及命令行构建 |
| [main.c](firmware/Core/Src/main.c) · [配置](firmware/Core/Inc/amr_config.h) | 外设、任务、消息队列、状态机与遥测 |
| [amr_map.c](firmware/Core/Src/amr_map.c) · [amr_maze.c](firmware/Core/Src/amr_maze.c) · [amr_plan.c](firmware/Core/Src/amr_plan.c) | 扫描匹配、占据栅格、迷宫搜索和路径检查 |
| [nav.c](firmware/Core/Src/nav.c) · [amr_oled.c](firmware/Core/Src/amr_oled.c) | 位姿更新、运动控制、限速及屏幕分块写入 |
| [网页](pc/map.html) · [协议](pc/part2_protocol.js) · [测试](pc/part2_protocol.test.js) | Web Bluetooth、点云、时序、状态与 CSV |
| [固件主机测试](firmware/tests) | 模块测试及离线示例。部分断言针对早期设计 |

## 从扫描到轮速

1. USART1 以 460800 8N1 接收 LiDAR 数据。循环 DMA 的半满与全满事件向 `Q_Lidar` 投递描述符。任务验证数据仍有效后复制和解析。
2. TIM2 每 10 ms 通知 IMU 任务。控制线程每 10 ms 根据编码器和航向更新位姿、跟踪路径并计算左右轮 PWM。UI 渲染页面，IMU 任务在采样后按预算写 OLED。
3. 规划任务每 25 ms 检查就绪条件、命令与地图。ICP 校正结合里程计预测，OGM 为 112×112，每格 70 mm。迷宫为 5×5，当前中心间距参数 677 mm，原点在左下格中心，向右为 +X，向上为 +Y。
4. 迷宫模式按访问记录及 DFS 栈选择下一格。分支内优先检查直达路径，必要时调用栅格规划；存在直线快速路径。`Q_Cmd` 和 `Q_Path` 用命令号关联规划与控制。
5. BLE 模块通过 UART4（921600 8N1）连接。TX 和 UI 各以 50 ms 为目标周期。`T` 行包含段名、次数、最近间隔和观测最大耗时，两个时间单位均为 µs。`D` 汇总丢弃及错误，旧 I²C 等锁字段固定填 0。`Q` 提供电位器读数和速度上限。

## 构建与查看

需要 PowerShell、Arm GNU Toolchain（团队包标注 12.3 系列）及随仓库提供的驱动。下面从仓库根目录构建默认 Bench，电机 PWM 输出被禁用。脚本先找 PATH，再查默认 CubeIDE 安装目录，可通过 `-ToolchainBin` 指定现有工具链的 bin 目录。

```powershell
./firmware/build.ps1
node --test pc/part2_protocol.test.js
py -3 -m http.server 8765 --bind 127.0.0.1 --directory pc
```

Bench 产物在 `firmware/Build/Bench`。`-EnableMotors` 生成 Drive 产物到 `firmware/Build/Drive`，会启用电机输出。构建不会自动烧录。请按所用硬件核对物理参数与固件身份。工程导入 CubeIDE 时选择 `firmware`，目录映射对应最终交接包的 `STM32_Project` 与 `PC_Applications`。

用支持 Web Bluetooth 的 Chrome 或 Edge 打开 [本地仪表盘](http://127.0.0.1:8765/map.html)，核对目标设备再连接。不要同时让网页和命令行占用同一 BLE 连接。静态网页无需第三方 Python 包。可选 BLE 脚本依赖 bleak，串口工具依赖 pyserial，旧绘图工具另需 numpy 和 matplotlib。早期脚本及 Part2 说明保留历史协议，当前字段以固件和网页解析代码为准。

## 已知差异与复测范围

- v7.0 移除了近障判断及部分车体净空约束。`AMR_ENABLE_LIDAR_ESTOP` 与 `AMR_ENABLE_ENCODER_STALL_STOP` 均为 0。控制循环内的雷达失联停车受前者控制，不能依赖它自动停车。规划层仍检查传感器和地图。K2 由 UI 轮询 PB0 后提交软件停止命令，不能替代独立硬件急停。
- v7.0 的 Node.js 24 协议测试 30/30 通过。主机 GCC 10.2，C11、`-O1 -msse2 -mfpmath=sse` 下，地图与 OLED 测试通过。迷宫、规划、倒车、保护输入及转向恢复测试在旋转空间、路径净空或近障预期上失败。原断言保留。地图测试对浮点选项敏感。
- `test_exit_return.py` 提取的测试程序缺少 `explore_active` 和 `key2_log`，编译中止。两种 `sim_maze5` 示例的几何假设和结果存在差异，不能作为实车往返证据。归档环境未找到可运行的 Arm GNU 编译器，未独立重建镜像。

## 可回查的版本

| 标签 | 快照日期 | 变化 |
|---|---|---|
| v1.0 | 2026-11-18 | CD4 Part 2，坐标导航及闭环控制 |
| v2.0 | 2026-12-02 | 车载 ICP、占据栅格与路径搜索 |
| v3.0 | 2026-12-05 | 雷达距离补偿、规划和遥测调整 |
| v4.0 | 2026-12-07 | 路径有效前缀、分段跟踪与转向 |
| v5.0 | 2026-12-09 | 按中心角选点、迷宫格距及遥测调整 |
| v6.0 | 2026-12-11 | 迷宫搜索、转向恢复、OLED 与 K2 |
| v7.0 | 2026-12-14 | 近障处理及规划净空修改 |

标签按可取得的整机快照排序，提交时间取实际归档时间。使用 `git diff v6.0 v7.0 -- firmware/Core` 查看最终源码变化。归档保留第三方许可，排除个人启动配置、预编译镜像、原始采集记录及构建目录。
