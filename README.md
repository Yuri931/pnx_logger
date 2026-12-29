> **独立诊断副本**　先读 [整车日志使用说明](LOGGER.md)。日志预设为 f407_log 和 f407_vision_log。普通 f407_cboard 关闭日志。
> [手柄重连模拟报告](examples/SIMULATED_reconnect.report/report.html) 展示两层回中保护及冻结后保留的重连记录。

# Embedded Framework

基于 CMake 和 ARM GNU Toolchain 的嵌入式工程，支持 `h723_mc02` 和 `f407_cboard`。

## 目录与职责

| 目录 | 职责 |
| --- | --- |
| `boards` | CubeMX 工程、板级资源映射和启动入口；手写接入代码放在 wrapper 中 |
| `bsp` | GPIO、SPI、CAN、UART、PWM 等外设操作 |
| `libs` | 数学、控制、消息、CRC 等基础设施 |
| `devices` | 由应用驱动的 LED、电机、遥控器和裁判 UI，不创建后台线程 |
| `modules/imu` | BMI088/DMIMU 采集服务、姿态输出、ESKF 和 BMI088 温控 |
| `modules/rfid` | 默认启动的 RFID data 读取、蜂鸣提示和遥控输入限制 |
| `modules/referee` | 裁判接收线程、协议解析、类型缓存和可选类型回调 |
| `configs` | 用户 JSON 配置及生成脚本、生成头文件 |

根工程链接 `modules`，通过它引入设备、BSP 和基础库。固件在链接时接入 ThreadX 初始化入口，默认创建 RFID 读取线程；BSP 保持原有实现；
其他服务仍由应用显式启动。RFID 的遥控限制在设备解码层执行，控制循环根据权限变化切换视觉自动和手动。仅日志调试版允许在 RFID 禁控期间按 SELECT 强制接管，详见 [RFID 与 SELECT 联调](LOGGER.md#rfid-与-select-联调)。

## 配置与接入

板载 BMI088、LED 和固定 GPIO 接线随选板切换；AHRS 设备和应用串口选择集中在
[`configs/user_config.json`](configs/user_config.json)，生成结果为 `configs/include/user_config.hpp`。UI 当前以 USART1 为示例，
请按实际接线修改。配置头不初始化设备，调用方式见 [devices 文档](devices/README.md#应用资源选择)。

配置入口为 `configs/scripts/generate_config.cmake`，输入保持一个 JSON，输出保持一个头文件。
入口组织公共校验、通信参数、IMU 参数和板级资源选择，C++ 输出布局由独立模板描述：

| `configs/scripts/` 文件 | 职责 |
| --- | --- |
| `values.cmake` | 数值、布尔值和三维向量校验 |
| `communication.cmake` | UI、PS2、遥控与裁判接收参数 |
| `imu.cmake` | DMIMU、AHRS、ESKF 和温控参数 |
| `boards.cmake` | 板级资源、启用选择和资源冲突检查 |
| `user_config.hpp.in` | 生成头文件模板 |

添加配置项时，在对应参数文件中读取并校验，在模板中声明 C++ 字段。
CMake 配置阶段自动生成头文件，构建时会检测 JSON 修改并重新生成。只更新编辑器配置头、
不编译固件时运行 `cmake -P configs/scripts/generate_config.cmake`。
生成头文件随仓库提交，初次打开无需构建；不要直接编辑它。
资源名称引用各板 `config.hpp` 已有定义，`none` 表示未连接。串口协议格式由生成脚本固定，
不属于接线选择。

| JSON 字段 | 用途 |
| --- | --- |
| `boards.<板型>` | AHRS 后端、串口/CAN/PS2 资源、遥控器启用选择和板级温控参数 |
| `ahrs` | 采样周期、线程栈、恢复策略、传感器零偏及 ESKF 参数 |
| `dmimu` | 设备 ID、主动/请求模式、组帧及离线超时 |
| `bmi088_heater` | 温控周期、温度超时、稳定判定、线程优先级和栈大小 |
| `referee` | 接收线程优先级、周期、离线超时和 `stack_size`（默认 2048 字节） |
| `ui`、`ps2` | 发送超时、PS2 时序及死区 |
| `remoter` | 供应用组织遥控处理的调度参数，不会创建遥控线程 |
| `application.imu_offset` | 应用参考点到 IMU 的位移，设备服务不自动执行位置补偿 |

`boards.<板型>.ahrs_device` 选择 `bmi088`、`dmimu` 或 `none`，`ahrs` 保存调度参数。
各后端的启动方式见 [模块接入文档](modules/README.md)。

裁判系统通过 `referee::init(user_config::referee)` 启动。接收线程完成组帧、校验和解析，
应用用 `referee::read(sample<T>&)` 读取已解析的数据；需要逐包处理时，在 `referee::callbacks`
中注册对应类型，回调直接接收 `sample<T>`，无需再次解包。缓存读取和回调示例见
[模块接入文档](modules/README.md#裁判接收)。

遥控输入选择、控制映射和失联策略由应用决定，使用方式见 [设备文档](devices/README.md)。
共享总线须按各接口约定协调所有权和互斥；裁判回调运行在接收线程中，不能阻塞。

### F407 C 板航向锁定

当前应用在 `app_start()` 中启动板载 BMI088，控制线程订阅 `imu::attitude::output`。
板级启动代码将 SPI1 设为高位先发、5.25 MHz，手柄独占 SPI2。AHRS 线程优先级为 6，
低于底盘线程的 5，避免传感器重新初始化时的忙等阻塞底盘。

- 手动模式下，转向摇杆回中时锁住当前航向，平移和静止时均保持。视觉自动仅在平移且
  `omega` 为零时锁角，全零帧和 Stop 保持零速。两种模式的非零 `omega` 均按原指令执行。
- [`tuning::heading_kp`](app/include/tuning.hpp) 默认 1.0 s⁻¹，可在调试器中修改，设为 0 关闭。
  最短航向误差（rad）乘以 Kp 得到纠偏角速度，限幅为 ±1.5 rad/s，平移给定不变。
- 上电和 IMU 故障重启后保持整车静止，等待 4000 个校准样本。检测到轮动会重新计数。
  运行中，ESKF 仅在 IMU 与四轮有效反馈均连续静止 1 s 后更新零速偏置，避免把慢速回正当成零偏。
- IMU 未就绪、离线或姿态超过 20 ms 未更新时停用纠偏，重新接管时等新姿态再锁角。
  BMI088 提供相对航向，长时间运行可能漂移。首次上车需核对车体逆时针转动时 yaw 是否增大。

## 开发环境

安装以下工具，并将其可执行文件所在目录加入本机 `PATH`：

- CMake 3.22 或更新版本。
- Ninja。
- ARM GNU Toolchain（`arm-none-eabi-gcc`、`arm-none-eabi-g++`）。

仓库不保存个人工具链的绝对路径。更改 `PATH` 后，重新启动编辑器使其生效。
不要复制其他电脑上的 `build/`；CMake 缓存包含本机路径，应在本机重新配置。
需要个人配置时使用已被 Git 忽略的 `CMakeUserPresets.json`。

## VS Code

1. 打开仓库根目录，安装工作区推荐的 **CMake Tools** 和 **C/C++** 扩展。
2. 执行 `C/C++: Select a Configuration`，选择 `h723_mc02` 或 `f407_cboard`。
3. 直接编辑源码，使用补全、跳转和诊断；不需要 Configure 或 Build，也不需要 `build/` 目录。

IntelliSense 使用仓库内 `.vscode/c_cpp_properties.json` 的独立配置，从 `PATH` 查找
`arm-none-eabi-g++`，查询系统头文件与内置宏。所有工程路径都相对于工作区，
不依赖本机绝对路径、CMake 配置提供者或编译数据库。
两块板卡的 wrapper、HAL、CMSIS 和 ThreadX 端口分别配置，避免同名头文件混用。
`libs/`、`bsp/`、`devices/`、`modules/` 下新增头文件可直接参与解析，无需先加入构建。
共享代码一次按所选板卡的 Debug 配置分析。修改板卡宏或第三方包含目录时，
需要同步更新此文件；编辑器可见不代表该文件已接入实际构建。

需要构建固件时，再通过 `CMake: Select Configure Preset` 选择同名板卡并执行构建。
CMake preset 与 IntelliSense 配置独立选择，切板时需保持两者一致。
工作区已关闭打开工程时自动运行 CMake Configure。

本仓库默认使用微软 C/C++ 扩展提供语言服务和基于 `.clang-format` 的格式化。
如果本机安装了 clangd，请在此工作区禁用 clangd 扩展，避免两套语言服务同时运行。

如果已有窗口仍沿用旧配置，重新选择上述 C/C++ 配置并执行 `Developer: Reload Window`。
若仍有异常红线，执行 `C/C++: Log Diagnostics`，检查实际采用的 ARM 编译器、宏和包含目录。
真正的语法错误仍会正常显示；不要通过关闭诊断隐藏错误。

## 命令行构建

在仓库根目录运行：

```sh
cmake --preset h723_mc02
cmake --build --preset h723_mc02
```

构建 F407 时将上述两个命令中的 preset 名称改为 `f407_cboard`。
构建产物位于 `build/<preset名称>/`，编译数据库由 CMake 自动生成，供其他工具按需使用。

RFID 默认读取线程及底层遥控限制见 [RFID 服务](modules/README.md#rfid)。
