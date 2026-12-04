# ESP32-C3 四线风扇控制器

基于 ESP32-C3 的四线（PWM + TACH）风扇控制固件，支持手动占空比、基于校准点表的闭环转速调节、自动校准、停转保护与串口命令行配置。

## 功能

- **25 kHz PWM 输出**：GPIO1，10 位分辨率，符合 Intel 4 线风扇规范（21~28 kHz）
- **TACH 转速采集**：GPIO2，下降沿中断 + 脉冲周期法测速，精度高、响应快（极低速自动回退为 1 秒滑动窗口计数）
- **三种控制模式**
  - `off`：输出 0%，风扇按自身最低转速运行或停转
  - `manual`：固定占空比输出
  - `auto`：以目标 RPM 做闭环 PID 调节，前馈来自校准点表插值，PID 增益可在线调整并持久化
- **自动校准**：自动扫描若干个占空比工作点，采样稳定转速，生成「占空比 ↔ 转速」点表；采样点数可设置
- **点表管理**：可手动添加、删除、查看、恢复默认校准点
- **起转保护**：上电时若当前模式不是 `off`，先全速吹 2 秒；USB/JTAG/软件复位（例如断开串口）默认跳过起转（`FAN_SOFT_SPINUP_MS = 0`），由控制周期按当前模式恢复输出，避免任何转速冲高
- **停转检测**：输出足够但长时间无 TACH 脉冲时自动全速重试，重启后需连续稳定 2 秒才确认恢复，连续失败后进入保护停机
- **配置持久化**：模式、占空比、目标转速、校准点表、PID 增益保存在 NVS，掉电不丢
- **串口命令行**：默认通过 USB Serial/JTAG（ESP32-C3 原生 USB），实时查看状态和调整参数

## 硬件连接

| 风扇线 | 颜色（常见） | 接到 |
| --- | --- | --- |
| GND | 黑 | ESP32-C3 GND |
| +12V | 红 | 独立 12V 电源正极（5V 风扇则接 5V） |
| TACH | 黄 | GPIO2（**需要上拉**） |
| PWM | 蓝 | GPIO1 |

注意事项：

1. **必须共地**：风扇电源负极与 ESP32-C3 的 GND 连接在一起。
2. **TACH 上拉**：TACH 是开集电极输出，固件已启用 GPIO2 内部上拉（约 45 kΩ），建议外部再并一个 **10 kΩ 上拉到 3.3V** 提高抗干扰能力。
3. **GPIO2 是 strapping 引脚**：若风扇未供电时 TACH 拉低 GPIO2，理论上会影响启动模式判定。板子设计时建议让风扇与 ESP32 同时上电，或给 TACH 加外部上拉。只要 GPIO9 保持高电平即可正常 SPI 启动。
4. **PWM 电平**：确认风扇 PWM 输入为 3.3V 逻辑兼容。少数风扇内部上拉到 5V，此时应在 GPIO1 与风扇之间串 100 Ω 电阻，或加电平转换。
5. 风扇 12V 电源不要接到 ESP32-C3 的 5V/3V3 引脚上，避免电流不足或反灌。

## 编译与烧录

```powershell
# 激活 ESP-IDF 环境
. D:\esp\v6.1\esp-idf\export.ps1

# 进入工程目录
cd esp32c3_PWM_TACH_FAN

# 首次编译：设置目标芯片
idf.py set-target esp32c3

# 编译
idf.py build

# 烧录并打开串口监视器（把 COMx 换成实际端口）
idf.py -p COMx flash monitor
```

退出监视器：`Ctrl + ]`。

### 控制台通道

固件默认把日志和命令行都放在 **USB Serial/JTAG**（ESP32-C3 原生 USB 口），一根 USB 线即可完成烧录、看日志和敲命令。

如果开发板只有 UART0 排针（GPIO21 TX / GPIO20 RX），请在 `sdkconfig.defaults` 中改为：

```ini
CONFIG_ESP_CONSOLE_UART_DEFAULT=y
CONFIG_ESP_CONSOLE_UART_BAUDRATE=115200
```

然后删除 `sdkconfig` 并重新 `idf.py set-target esp32c3` 生成配置，再从 UART0 以 115200 波特率连接。

> 注意：ESP32-C3 原生 USB Serial/JTAG 在关闭串口监视器或断开 USB 时，主机的 DTR/RTS 变化可能触发芯片复位。固件会读取 `esp_reset_reason()`：USB/JTAG/软件复位默认跳过起转（`FAN_SOFT_SPINUP_MS = 0`），由控制周期按当前模式恢复输出，冷启动才执行完整 2 秒起转，因此断开串口不会出现转速冲高。若风扇容易停转，可把 `FAN_SOFT_SPINUP_MS` 设为几百毫秒的短全速脉冲保证起转可靠。

## 串口命令

启动后串口提示符为 `fan>`。

| 命令 | 说明 |
| --- | --- |
| `fan status` | 查看完整状态（模式、状态、实测转速、占空比、点表范围、TACH 脉冲数等） |
| `fan mode` | 查看当前控制模式 |
| `fan mode off\|manual\|auto` | 切换控制模式 |
| `fan duty <0-100>` | 设置手动占空比，并自动切到 `manual` 模式 |
| `fan rpm <target>` | 设置闭环目标转速，并自动切到 `auto` 模式 |
| `fan pid [kp ki kd]` | 查看/设置闭环 PID 增益（`fan save` 持久化） |
| `fan cal [n]` | 自动校准，`n` 为采样点数（默认 5，范围 2~10） |
| `fan point list` | 查看校准点表 |
| `fan point add <duty> <rpm>` | 手动添加/更新一个校准点 |
| `fan point del <id>` | 删除指定索引的校准点 |
| `fan point reset` | 恢复默认点表（`rest` 亦可） |
| `fan save` | 把模式/占空比/目标转速/PID 增益写入 NVS |
| `fan reset` | 恢复出厂默认参数和默认点表 |
| `help` | 查看所有命令 |

> 校准点表在每次增删改和校准完成后会**立即写入 NVS**，不需要再执行 `fan save`。

示例：

```text
fan> fan cal 5
自动校准已启动, 5 个采样点, 请等待完成...
...
fan> fan point list
-----------------------------------------
 id   duty(%)    rpm
  0     20.0     847
  1     40.0    1755
  2     60.0    2497
  3     80.0    3142
  4    100.0    3660
-----------------------------------------
fan> fan rpm 2000
闭环目标转速已设为 2000 RPM
fan> fan status
-----------------------------------------
 mode        : auto
 state       : running
 rpm         : 1950
 target rpm  : 2000
 duty        : 49.9 %
 manual duty : 100.0 %
 points      : 5 (847 ~ 3660 RPM)
 min duty    : 20.0 %
 calibrating : no
 restarts    : 0
 uptime      : 29 s
 pid         : kp=0.0300 ki=0.0200 kd=0.0050
 tach pulses : 17 / period
-----------------------------------------
fan> fan save
配置已保存
```

## 网页控制（Web Serial / WebUSB）

`web/index.html` 是一个无需安装的网页控制台，支持两种连接方式：

| 平台 | 连接方式 | 说明 |
| --- | --- | --- |
| 桌面 Chrome / Edge | Web Serial | 在串口选择框里选 ESP32-C3 对应的 COM 口 |
| 安卓 Chrome | WebUSB | 用 USB-C OTG 直连原生 USB 口；安卓 Chrome 不支持 Web Serial |

两种方式使用完全相同的命令协议，界面功能也一致。

### 桌面（Web Serial）

Web Serial 要求安全上下文（HTTPS 或 localhost），不能直接双击 `file://` 打开。在工程根目录启动一个本地静态服务器：

```powershell
python -m http.server 8000
```

然后用 **Chrome 或 Edge 桌面版** 访问：

```text
http://localhost:8000/web/
```

点击「WebSerial」，在浏览器弹出的串口选择框中选择 ESP32-C3 对应的 COM 口即可。

### 安卓（WebUSB）

1. 用 **USB-C OTG 转接头**把开发板接到手机，必须使用 ESP32-C3 的**原生 USB 口**（板上有两个 Type-C 时，通常是丝印 `USB` / `USB-Serial-JTAG` 的那个，对应 GPIO18/19）。
2. 页面必须通过 **HTTPS 或 localhost** 打开，安卓 Chrome 才会开放 WebUSB。页面是纯静态文件，推荐直接部署到任意 HTTPS 静态托管（GitHub Pages、Cloudflare Pages 等）。局域网临时调试可以二选一：
   - 在手机 Chrome 打开 `chrome://flags/#unsafely-treat-insecure-origin-as-secure`，把 `http://<电脑局域网IP>:8000` 加入白名单后重启浏览器；
   - 用 mkcert 之类的工具签发局域网证书，并把根证书装到手机上，通过 HTTPS 访问。
3. 点击「WebUSB」，在弹窗中选择 `USB JTAG/serial debug unit`（Espressif，VID `0x303A`）并允许访问。首次授权后，插拔设备可能需要重新选择一次。
4. 连接成功后状态显示「已连接 · USB」，之后的使用与桌面端一致。

注意事项：

- 同一时刻只能有一个程序占用设备。烧录新固件前，请先在网页上点击「断开连接」，并关闭 `idf.py monitor` 或其他串口工具。
- 桌面端请优先使用「WebSerial」：Windows / macOS / Linux 通常已由系统 CDC 驱动占用 USB 接口，WebUSB 会报接口占用错误。
- 手机必须支持 USB OTG；部分机型需要在系统设置里手动打开 OTG。
- 开发板重启（例如烧录后）会触发 USB 重新枚举，网页会提示断开，重新点按连接即可。

### 功能

- 实时显示转速、目标转速、占空比、模式、状态和点表范围
- 一键切换 `off` / `manual` / `auto`
- 手动占空比滑块、闭环目标转速输入、闭环 PID 增益在线调参
- 自动校准（采样点数可设）与实时进度条
- 校准点表的查看、添加、删除、恢复默认
- 保存配置 / 恢复出厂设置

页面通过固件的 `fan json` 命令每秒轮询一次状态，解析单行 JSON 后更新界面。

## 代码结构

```text
main/
├── main.c         # 入口：NVS、外设初始化、启动任务
├── fan_cfg.h      # 全部可调参数（引脚、频率、PID 系数、保护阈值）
├── fan_pwm.c/h    # LEDC PWM 输出
├── fan_tach.c/h   # TACH 中断采集与脉冲周期法转速换算
├── fan_ctrl.c/h   # 控制状态机、校准点表、自动校准、PID 闭环、停转保护、NVS
├── fan_console.c/h# 串口命令行
└── pid.c/h        # 通用 PID 控制器（微分作用于测量值 + 微分低通 + 抗饱和）
```

## 工作原理

### 转速测量

TACH 每转输出 `FAN_TACH_PULSES_PER_REV`（默认 2）个脉冲。测速采用**脉冲周期法**：GPIO 中断记录相邻脉冲的时间差，每个控制周期（250 ms）对区间内的所有脉冲间隔求平均后换算转速：

```
RPM = 60e6 / (平均脉冲间隔 µs × 每转脉冲数)
```

相比计数法 ±1 脉冲的量化误差（1 秒窗口下约 ±30 RPM），周期法精度只受时间戳抖动（µs 级）和脉冲间隔不均匀影响，误差通常 < 0.5%（3000 RPM 时约 ±10 RPM 以内），且没有 1 秒滑动窗口的响应滞后。一个控制周期内没有捕获到完整脉冲间隔时（极低速、刚起转、停转衰减），自动回退为 1 秒滑动窗口计数法，停转检测行为不受影响。

### 校准点表

风扇的「占空比 → 转速」关系是非线性的，不同风扇差异也很大。固件用一张按转速升序排列的点表来描述这条曲线：

```
{ duty, rpm } × N
```

两种来源：

1. **自动校准**：`fan cal [n]` 先全速起转（`FAN_CAL_SPINUP_MS`），随后每个点分三步：
   - **开环建立工作点**：设定占空比并等待转速稳定（首点 20% 稳定 20 秒，其余点 10 秒）；
   - **闭环稳定**：以该点实测转速为目标启用闭环 PID，稳定 2 秒；
   - **闭环采样**：在闭环状态下连续采样 4 次，记录平均占空比和平均转速。

   完成后自动覆盖点表并保存。这样采样的是闭环稳住后的真实工作点，不会因转速漂移而记录到错误数据。

   校准过程带有**堵转保护**：全速起转后仍无转速、或占空比高于 `FAN_CAL_STALL_DUTY` 且连续 8 秒无转速时，会立即中止校准并进入保护停机，避免给堵转风扇持续通电。
2. **手动维护**：`fan point add / del / reset`。

闭环目标转速会被限制在点表的最小/最大转速之间。点表为空或只有一个点时使用内置兜底值。

### 闭环控制

`auto` 模式下使用「点表插值前馈 + PID」：

```
前馈 = 在点表中对 target_rpm 做线性插值
输出 = 前馈 + PID(目标转速, 实测转速)
```

- 前馈让输出一步接近工作点，避免纯积分收敛慢；PID 只修正残余误差；
- PID 算法：微分作用于测量值（设定值突变不产生微分冲击）并做一阶低通滤波，积分限幅 + 输出饱和时条件积分回退（抗积分饱和），比例项带误差限幅；
- `kp`、`ki`、`kd` 可用 `fan pid [kp ki kd]` 在线调整（`fan save` 持久化），默认值在 `fan_cfg.h` 中；
- 输出被限制在 `[min_duty, 100%]`，保证风扇不会因为占空比过低而停转。

### 停转保护

当输出占空比 > 15% 且连续 2 秒检测不到转速（< 100 RPM）时：

1. 输出 100% 持续 1 秒尝试重启；
2. 重启后必须连续 2 秒转速正常，才认为恢复并清零失败计数；
3. 最多重试 3 次；
4. 仍失败则切到 `off` 模式并打印错误日志，避免反复冲击。

> 之所以要“连续稳定 2 秒”才确认恢复，是因为重启阶段的全速脉冲会影响紧接着的转速测量，单次读数容易误判为已恢复。

## 参数调整

所有可调项集中在 `main/fan_cfg.h`：

| 宏 | 默认值 | 说明 |
| --- | --- | --- |
| `FAN_PWM_FREQ_HZ` | 25000 | PWM 频率 |
| `FAN_TACH_PULSES_PER_REV` | 2 | 每转脉冲数，个别风扇为 1 或 4 |
| `FAN_CTRL_PERIOD_MS` | 250 | 控制周期 |
| `FAN_SPINUP_MS` | 2000 | 冷启动全速起转时间 |
| `FAN_SOFT_SPINUP_MS` | 0 | 软复位（USB/JTAG/软件）后的短起转时间，0 表示跳过起转 |
| `FAN_RPM_MAX_INPUT` | 60000 | 允许输入的最大转速（命令/点表参数校验） |
| `FAN_TACH_GLITCH_NS` | 1000 | TACH 中断软件毛刺滤波宽度（纳秒） |
| `FAN_PID_KP` / `FAN_PID_KI` / `FAN_PID_KD` | 0.03 / 0.02 / 0.005 | 闭环 PID 系数（可用 `fan pid` 在线调整） |
| `FAN_PID_INTEG_MAX` | 40 | 闭环积分限幅（%） |
| `FAN_PID_ERR_MAX` | 400 | 闭环比例项误差限幅（RPM） |
| `FAN_PID_D_ALPHA` | 0.5 | 微分低通系数（0~1，1 表示不滤波） |
| `FAN_DEFAULT_MIN_DUTY` | 20 | 维持运转的最低占空比 |
| `FAN_MAX_POINTS` | 16 | 点表容量 |
| `FAN_CAL_DEFAULT_SAMPLES` | 5 | 自动校准默认采样点数 |
| `FAN_CAL_SPINUP_MS` | 1000 | 校准前的全速起转时间 |
| `FAN_CAL_FIRST_SETTLE_MS` | 20000 | 首个校准点（20%）的开环稳定时间 |
| `FAN_CAL_SETTLE_MS` | 10000 | 其余校准点的开环稳定时间 |
| `FAN_CAL_CLOSED_SETTLE_MS` | 2000 | 每个校准点的闭环稳定时间 |
| `FAN_CAL_SAMPLES_PER_POINT` | 4 | 每个校准点的采样次数 |
| `FAN_CAL_STALL_DUTY` | 50 | 校准堵转保护：高于该占空比仍持续无转速则中止 |
| `FAN_CAL_STALL_TICKS` | 32 | 校准堵转判定周期数（32 × 250 ms = 8 s） |
| `FAN_STALL_TICKS` | 8 | 停转判定周期数（8 × 250 ms = 2 s） |

修改 `FAN_TACH_PULSES_PER_REV` 后重新编译即可。校准点表通过命令维护，不需要改代码。

## 已知限制

- `off` 模式只是把 PWM 占空比拉到 0%，四线风扇在 0% 时通常仍会以最低转速运行，无法真正断电停机。若需要完全停止，应额外用 MOS 管控制风扇 12V 供电。
- 闭环控制依赖校准点表。更换风扇或风道后建议重新 `fan cal`，否则前馈会有偏差（PID 仍能纠正，但收敛会慢一些）。
- 自动校准要求风扇的 TACH 信号正常；若有效校准点少于 2 个，校准会失败并保留原有点表。
- 校准期间若检测到堵转（全速起转后仍无转速，或占空比 ≥ 50% 且持续 8 秒无转速），会中止校准并进入保护停机。
- ESP-IDF v6.1 已移除 ESP32-C3 的 PCNT 外设支持，因此测速采用 GPIO 中断 + 脉冲周期法；对 200 Hz 以内的 TACH 信号完全足够。
