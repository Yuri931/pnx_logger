# F407 整车日志｜上手与排查

本目录是独立诊断副本，基于 2026-12-23 的 control 分支 671ef73 和复制时工作区（含本地夹爪参数及子模块内容）。不跟随主工程自动更新。原工程 D:\Intra_\pnx_stm32_template 未接入日志，既有车上程序也不会自动产生这份记录。

**验证范围**　恢复版使用 f407_vision_log 配置完成 ARM 编译和链接。主机测试使用模拟硬件，覆盖日志、视觉状态机、按键和 CAN 恢复流程。尚未验证实车时序、物理层、实际停转或夹持效果。没有连接或烧录实车。

## RFID 与 SELECT 联调

| F407 固件 | 无卡 SELECT | 入口卡禁控后按 SELECT | 出口卡 |
|---|---|---|---|
| `f407_log`、`f407_vision_log`（CAR_LOG） | 手动与视觉自动互切 | 允许强制回手动 | 解除 RFID 禁控 |
| `f407_cboard`（无日志） | 手动与视觉自动互切 | 禁止接管 | 解除 RFID 禁控 |

日志版仅供调试。规则书 3.3.1 限制兑换区内的手动接管，比赛前应选择普通版并实测禁控。
F407 用四针 UART2（USART1，9600 baud）读取 RFID 块 4，视觉用三针 UART1（USART6，115200 baud）。三针口不供电，相机需单独供电并与 C 板共地。

1. 先隔离动力并固定机构。上电后松键、摇杆回中，观察绿灯。无卡时按 SELECT 验证蓝灯与绿灯切换。台阶模式下 SELECT 先退出台阶。
2. 刷 16 字节全 `01` 的入口卡，手柄禁控，台阶模式退出，进入视觉自动。看 `vision::state.automatic` 和蓝灯。确认模式 ACK、轮速反馈与新速度后才允许跟随，单凭蓝灯不能判断底盘是否获准运动。
3. 日志版入区后先松开 SELECT，再按一次强退。保持贴卡、长按按键、读卡器短暂断线都不应重新启动自动。强退后先刷全 `00` 出口卡，再刷入口卡才会重新触发 RFID 自动。无卡调试仍可按 SELECT 切换。
4. 不强退时，刷全 `00` 出口卡应由蓝灯转绿灯。退出自动时清空速度、回松力档，松键并回中，切换超过 120 ms 后再按 L1 重新选档。普通版另测入口卡禁控期间 SELECT、START 和摇杆均不接管。

## 自动恢复与夹爪

- 按住三角逐渐合爪，松开保持，按叉开爪。进入视觉自动时直接准备 Ready，模式 ACK 后上报，不再需要方块确认。Ready 不证明实际夹到物料。
- 每次进入视觉自动最多投放一次。瞬时拒绝 Deliver 保留投放资格，同一请求重发不执行，视觉需重新判断窗口并使用新序号。开爪 PWM 写入失败时禁止重试投放，报告 CannotDeliver，仍可跟随。
- 自动模式中，任一轮反馈无效或超过 30 ms、串口接收溢出或接收故障会撤销运动指令。反馈连续正常 100 ms 后自动重发模式 0x11，视觉需按新序号 ACK，随后发新速度。电控重新同步 0x13 事件。明确的 Stop 仍须切换模式解除。仅速度帧中断超过 100 ms 时，收到新的有效速度即可继续。正常限速和控制周期不变。
- bxCAN 发生 Bus-Off 或 FIFO 读取失败时，中断先屏蔽相关通知并请求取消旧发送。控制线程清除旧反馈和待发帧，尝试重启，失败时每 100 ms 重试。手动需回中并重新选档，台阶自动流程中止。可观察 `chassis::restart_attempts`、`chassis::restart_failures`、`vision::state.pauses` 和日志中的 `paused`。日志触发冻结不影响控制线程尝试恢复。
- CAN 失效期间无法保证电调收到零电流指令。先隔离动力并固定机构，确认通信恢复前没有非零命令、故障后不会重放旧指令、明确 Stop 仍有效。用独立的断动力措施和电调失联保护保障停车。低总线阻值、异常发热或 CPU 整体停摆不能靠该恢复逻辑修复。

## 1　先看一份模拟数据

先打开 [五分钟掉线与三次恢复模拟报告](examples/SIMULATED_reconnect.report/report.html)，看“手柄重连与回中保护”一栏。第一次有效帧恢复时 RY 偏移，第二次 START 未松开，第三次恢复发布。控制侧还记录了模式切换等待、LY 偏移和手动控制最终获准。原始记录见 [reconnect.csv](examples/SIMULATED_reconnect.report/reconnect.csv)。这些都是模拟输入。

打开 examples/SIMULATED.report/report.html。原始数据在 examples/SIMULATED.bin。下面命令都在本工程根目录运行，Python 需要 3.10 或更高版本，无需安装第三方包。

```powershell
python tools/log_analysis.py examples/SIMULATED.bin --out captures/demo01
```

输出目录须为新目录。先看 report.html，再看 faults.csv。模拟中 HAL 毫秒停在 5849，BOFF 后 RX0 进出各增加 512，实际取帧一直为 6000。reason=3 表示驱动状态错误导致提前返回。轮 203 另有一次恢复的间隔，仅演示两类记录，不代表现场原因。电脑端模拟回归可执行 python tools/tests/test.py，需要本机 g++。

## 2　选择构建

| 预设 | 用途 | capture 大小 | 历史 |
|---|---|---:|---|
| f407_cboard | 对照，日志关闭 | 0 | 无 |
| f407_log | 手柄、整车、CAN、视觉状态 | 32,704 B | 手柄 240 次查询，控制 240 条，约 4.8 秒 |
| f407_vision_log | 加视觉速度帧 | 32,320 B | 手柄 240 次，控制 176 条，视觉最近 80 帧 |

两版均另存手柄、控制各 32 条重连状态。高频历史即使冻结，重连记录仍随两个线程更新，直到 CPU 暂停或对应线程停止。安全隔离后暂停并导出才能固定全部记录。断电或复位后不保证留存。新版解析器支持旧版 1、2 和新版 3、4，旧固件无法补出重连表。

上表是记录对象大小，另有少量工作变量和执行栈。没有创建日志线程，没有引入串口或 Flash 写入。诊断会增加 CPU 和 RAM 用量。日志冻结不会让车停车。

```powershell
cmake --fresh --preset f407_log
cmake --build --preset f407_log
```

视觉专项把两处 f407_log 改为 f407_vision_log。使用本机 Arm GNU 工具链、Ninja 与 CMake。编译成功后检查 build/对应预设/embedded_framework.map 是否包含 logger::capture 与 __wrap_HAL_CAN_IRQHandler，确认 RAM 余量。核对 CAN1_RX0_IRQHandler、CAN1_SCE_IRQHandler 的实际调用指向包装入口。现场只用同一次构建的 ELF。若编译工具自身无法启动，先在普通终端检查 arm-none-eabi-gcc --version。

**首次必须在无动力台架验证。** 先断电并隔离底盘动力及异常发热舵机，支撑机械臂。保持手柄与主控可以安全运行。不要带电插拔信号线、故意短路、堵转或依赖手柄掉线停车。VS Code 中名称含“烧录”的配置仅用于有意下载，启动时会复位。不要用普通 Flash 任务烧录其他预设。

在 WATCH 查看 logger::capture.state。boot=10 表示两线程创建完成，ps2_started / control_started 表示真正首次进入。polls、published、loops、completed 应能增长。需要手动冻结时，可在无动力调试会话把 logger::freeze_request 改为 1 并继续运行，等 frozen 变 1。验证同模式空载下控制循环、最大间隔和 CAN 计数，比较日志开关前后差异，再决定是否带动力测试。真实中断时间尚待实测，不能用模拟数字作为周期保证。

## 3　故障后如何读取

1. 优先让车和人员安全。能独立隔离驱动时保持主控供电。如果不能安全保电，先断电。不要点 Restart、Reset、普通 F5 或下载。普通 RAM 断电或重新初始化后没有留存保证。
2. 若已在调试会话，安全隔离后暂停，查看 PC、调用栈、IPSR、PRIMASK。可以直接在 GDB 执行下列命令，文件名每次换新。不要再起第二个 OpenOCD。
3. 若是离线跑车，建议台架预先装好不会回灌电源的 DAP，并提前验证其连接和无复位读取流程。使用已经匹配的 ELF。若实车供电、布线不允许安全保电连接，不要冒险接线。

**已有 GDB 会话**

```text
dump binary value D:/Intra_/capture01.bin logger::capture
```

```powershell
python tools/log_analysis.py D:/Intra_/capture01.bin
```

**无其他调试会话时，使用 CMSIS-DAP 和 OpenOCD**

```powershell
python tools/read_log.py build/f407_log/embedded_framework.elf --isolated
```

--isolated 表示你已实际隔离动力和危险机构。此操作会暂停 CPU。脚本从 ELF 符号找 RAM 地址，不发送 reset、load 或 program 命令。它不能验证板内运行版本是否相同，也不能保证特定探针连接不会复位。先在断动力台架验证计数和启动状态连续。读完后保持动力隔离，确认 CPU 状态。每次产生 captures/时间戳/，含固件副本、openocd.txt、原始 BIN 与 report 目录。USB 报错、长度错误、文件头不符不当作有效数据。不要把缺测填零。

## 4　如何看数据

### 先看重连表

导出后先打开 report.html。表格从第一条保留的事件起算，CSV 的 ms 是原始 HAL 时间。PS2 和 control 各用独立序号，不能用序号跨线程排序。相同毫秒内的跨线程先后关系需另查。波形图只显示高频片段，起点与重连表独立。

| 事件或字段 | 如何判断 |
|---|---|
| PS2_LOST / PS2_RECOVERED | 查询时发现上一有效帧距今超过 100 ms，随后重新收到有效帧。若查询本身中断，可能同一行出现两项。时间是观测时刻。无线配对次数未知。 |
| PS2_NO_SIGNAL / PS2_FIRST | 上电后一直未收到有效帧 / 首次收到。首次收到不计作恢复。 |
| PERMISSION_OFF / PERMISSION_ON | 采样时遥控权限关闭 / 恢复。权限关闭时不将中立输出当成真实摇杆读数。 |
| WAIT_NEUTRAL / NEUTRAL_OK / PUBLISH_RESUME | 第一层等待 / 解除 / 开始发布。看 waiting、permitted、published。四轴、按键都参与第一层判断。 |
| CONTROL_WAIT / AUTO_DELAY / CONTROL_READY / CONTROL_ONLINE | 第二层等待 / 计时未到 / 第二层解除 / 手动控制获准。控制线程使用快照的按钮和映射回来的 LX、LY、RX，不检查 RY。 |
| good_gap_ms / auto_age_ms / remaining_ms | 手柄距上一有效帧的时间（首次收到前从轮询准备时起算）、控制距上次模式切换的时间（初值从启动起算）、计时条件还差的毫秒数。原判断是严格大于 120 ms，已过 120 ms 时还差 1 ms。 |
| HISTORY_TRUNCATED | 对应环最早的一条已非序号 1。表内恢复次数仅包括可见事件。 |

多个条件可同时成立。第一层正在等待且收到有效帧时，reason 列列出未松开的按钮和超出死区的轴。第二层的阻塞原因只按控制线程实际读取的快照计算。控制判定在本轮 RFID 和 SELECT 处理后、START 处理前记录。禁控期间的调试强退可查看原始手柄帧和权限恢复记录。手动获准后仍不动时再查看模式、目标和 CAN 反馈。短暂坏帧、持续正常驾驶和数值小幅变化不会逐帧占用重连表。重连表不能代替故障快照。

### 文件索引

| 文件 | 先看哪里 |
|---|---|
| state.json | boot、error、stage、polls、good、published、loops、completed、rx_in/out、sce_in/out、popped、skipped、stalled、trigger、frozen |
| faults.csv | 首错、首次 BOFF、积压零出队第 1、8、64、512 次。esr / rf0r / ier / tsr / msr 为 HAL 之前，hal_after 为处理后累积错误，finished=0 表示没有完整出口数据。 |
| motors.csv | ID、是否从未上线、最后有效反馈时间、最大的已恢复间隔、超时次数。在线位由主循环和接收更新，线程停住后不能当作实时状态。 |
| ps2.csv | 9 字节原始值、传输/解码/发布结果、四轴、按钮、权限、回中。原始 0x79 在转换前保存。 |
| control.csv | 实际输入时间、fresh/online、自动与台阶状态、底盘模式、台架选轮、目标、四路指令、四轮速度和反馈年龄。无效速度留空。 |
| events.csv | 按来源分配手柄 16、控制 32、CAN 16 个槽。详细含义见下文。 |
| reconnect.csv | 独立保存最近 32 条手柄变化和 32 条控制变化。event 为同一时刻的事件，reason 为观察到的阻塞条件。 |
| vision.csv | 视觉专项记录帧号、DMA 到达时间、排队时间、原始指令、处理后目标、反解速度和有效性。未被接受时 target 是当前保留值。没有视觉端图像、目标误差和推理耗时，需另按帧号匹配相机日志。 |

无对应数据时省略空 CSV。报告按 HAL 毫秒作图，若 HAL 停滞按同一来源序号及 cycles 判断。DWT 为 32 位，168 MHz 下约 25.6 秒回绕，短间隔用 (后减前) 对 2^32 取模，再除以 hz。CPU 暂停、跨复位或跨多次回绕不推算时长。rx_in 多 1 有可能只是暂停时正处于中断，不能单独证明卡死。入邮箱 queued 不代表发送已完成，no_attempt 表示采样周期的该次控制没有提交，电流不代表实际测得的电流。轮速仅为编码器反馈。

- boot 1 到 10 依次为应用入口、底盘初始化、CAN 启动、CAN 成功、舵机、台阶、视觉、创建手柄、创建控制、创建完成。入口前故障看调用栈。stage 1 到 5 依次为读手柄、判断、底盘更新、发送、休眠。
- trigger 0 未触发、1 BOFF、2 FIFO 持续积压且零出队 64 次、3 已在线的非空挡手动控制超时、4 手动。1/2 立即冻结历史，3 尽量保留约 500 ms 后续。计数和首次故障快照独立保留，冻结后计数可能继续变化。重复中断不打印。reason 1 控制器未知、2 未启动、3 驱动错误状态、4 取帧失败。
- mode 0 空挡、1 电流、2 单轮速度、3 整车。stair 0 退出、1 调试、2 自动。claw_us 是 PWM 比较值，不能证明舵机实际角度或供电情况。
- events 的 detail 依事件为阶段号、轮下标、键位或状态。wheel_lost 的 a/b 为最后时间和发现时的间隔，wheel_back 为恢复间隔和累计失联次数。current_start 的 currents 是 201 到 204 顺序的电流指令。pad_state 的低五位依次为传输成功、有效、发布、等回中、允许。remote_state 低四位为有快照、新鲜、等回中、在线。vision_state 低六位为自动、有效、待确认、故障、停止、超时。button_edge 记录新按键。mode_change 的 a 低四位为底盘模式，位 4 起选轮，位 8 起选臂，位 16 整臂，位 17 起台阶，位 20 视觉自动。

## 5　定位线路

真实接法是 CAN1 经分电板分支。每次实验把同目录 wiring.csv 复制到结果目录，核对软件轮位、实车 ID、端口、线束和供电。只有某 ID 反复先掉且其他三路仍在更新，才优先查该支路。断电后一次只换一个部件。四路一起停止时先分清软件停止取帧与总线异常。没有证据时不具体归因。30 ms 是诊断参考，未改变原电机保护。没有新增自动恢复和持久化写入。

## 6　实现范围

主文件为 app/include/logger.hpp 和 app/src/logger.cpp。控制、PS2、底盘和视觉在原位置采集；bsp/can 的驱动计数不依赖应用。只有日志预设链接包装 HAL_CAN_IRQHandler，包装正常调用原处理一次。未改 HAL、启动汇编、PID 或接线定义。诊断关闭预设不分配 capture。若要回到原工程，直接打开原目录。不要以本副本整目录覆盖你的主工程。
