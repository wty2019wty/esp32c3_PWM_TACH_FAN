# ESP32-C3 四线风扇控制器

基于 ESP32-C3 的四线（PWM + TACH）风扇控制固件，支持手动占空比、闭环转速调节、停转保护与串口命令行配置。

## 功能

- **25 kHz PWM 输出**：GPIO1，10 位分辨率，符合 Intel 4 线风扇规范（21~28 kHz）
- **TACH 转速采集**：GPIO2，下降沿中断计数 + 1 秒滑动窗口，换算为 RPM
- **三种控制模式**
  - `off`：输出 0%，风扇按自身最低转速运行或停转
  - `manual`：固定占空比输出
  - `auto`：以目标 RPM 做闭环 PI 调节（带前馈，收敛快）
- **起转保护**：上电先全速吹 2 秒，确保风扇从静止可靠启动
- **停转检测**：输出足够但长时间无 TACH 脉冲时自动全速重试，连续失败后进入保护停机
- **配置持久化**：模式、占空比、目标转速等保存在 NVS，掉电不丢
- **串口命令行**：默认通过 USB Serial/JTAG（ESP32-C3 原生 USB），实时查看状态和调整参数

## 硬件连接

| 风扇线 | 颜色（常见） | 接到 |
| --- | --- | --- |
| GND | 黑 | ESP32-C3 GND |
| +12V | 黄 | 独立 12V 电源正极 |
| TACH | 绿 | GPIO2（**需要上拉**） |
| PWM | 蓝 | GPIO1 |

注意事项：

1. **必须共地**：风扇电源负极与 ESP32-C3 的 GND 连接在一起。
2. **TACH 上拉**：TACH 是开集电极输出，固件已启用 GPIO2 内部上拉（约 45 kΩ），建议外部再并一个 **10 kΩ 上拉到 3.3V** 提高抗干扰能力。
3. **GPIO2 是 strapping 引脚**：若风扇未供电时 TACH 拉低 GPIO2，理论上会影响启动模式判定。板子设计时建议让风扇与 ESP32 同时上电，或给 TACH 加外部上拉。只要 GPIO9 保持高电平即可正常 SPI 启动。
4. **PWM 电平**：确认风扇 PWM 输入为 3.3V 逻辑兼容。少数风扇内部上拉到 5V，此时应在 GPIO1 与风扇之间串 100 Ω 电阻，或加电平转换。
5. 风扇 12V 电源不要接到 ESP32-C3 的 5V/3V3 引脚上，避免电流不足或反灌。

## 编译与烧录

开发环境为 ESP-IDF v6.1，路径 `D:\esp\v6.1\esp-idf`。

```powershell
# 激活 ESP-IDF 环境
. D:\esp\v6.1\esp-idf\export.ps1

# 进入工程目录
cd G:\esp32s3\esp32c3_PWM_TACH_FAN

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

## 串口命令

启动后串口提示符为 `fan>`。

| 命令 | 说明 |
| --- | --- |
| `fan status` | 查看完整状态（模式、状态、实测转速、占空比、TACH 脉冲数等） |
| `fan mode` | 查看当前控制模式 |
| `fan mode off\|manual\|auto` | 切换控制模式 |
| `fan duty <0-100>` | 设置手动占空比，并自动切到 `manual` 模式 |
| `fan rpm <target>` | 设置闭环目标转速，并自动切到 `auto` 模式 |
| `fan min <rpm>` | 设置转速下限（闭环前馈映射用） |
| `fan max <rpm>` | 设置转速上限 |
| `fan save` | 把当前配置写入 NVS |
| `fan reset` | 恢复出厂默认参数（需 `fan save` 才会持久化） |
| `help` | 查看所有命令 |

示例：

```text
fan> fan rpm 2000
闭环目标转速已设为 2000 RPM
fan> fan status
-----------------------------------------
 mode        : auto
 state       : running
 rpm         : 1998
 target rpm  : 2000
 duty        : 62.3 %
 manual duty : 60.0 %
 rpm range   : 500 ~ 3000
 min duty    : 20.0 %
 restarts    : 0
 uptime      : 42 s
 tach pulses : 16 / period
-----------------------------------------
fan> fan save
配置已保存
```

## 代码结构

```text
main/
├── main.c         # 入口：NVS、外设初始化、启动任务
├── fan_cfg.h      # 全部可调参数（引脚、频率、PI 系数、保护阈值）
├── fan_pwm.c/h    # LEDC PWM 输出
├── fan_tach.c/h   # TACH 中断计数与转速换算
├── fan_ctrl.c/h   # 控制状态机、PI 闭环、停转保护、NVS 读写
└── fan_console.c/h# 串口命令行
```

## 工作原理

### 转速测量

TACH 每转输出 `FAN_TACH_PULSES_PER_REV`（默认 2）个脉冲。控制周期 250 ms 统计一次脉冲数，维护 4 个采样槽（1 秒滑动窗口）：

```
RPM = 窗口内脉冲总数 × 60 / (窗口秒数 × 每转脉冲数)
```

1 秒窗口下 3000 RPM 对应约 100 个脉冲，分辨率约 30 RPM。

### 闭环控制

`auto` 模式下使用「前馈 + PI」：

```
前馈 = min_duty + (target - min_rpm) / (max_rpm - min_rpm) × (95% - min_duty)
输出 = 前馈 + Kp × 误差 + 积分项
```

- 前馈让输出一步接近工作点，避免纯积分收敛慢；
- `Kp`、`Ki` 在 `fan_cfg.h` 中调整；
- 输出被限制在 `[min_duty, 100%]`，保证风扇不会因为占空比过低而停转；
- 积分项带限幅并做抗饱和处理。

### 停转保护

当输出占空比 > 15% 且连续 2 秒检测不到转速（< 100 RPM）时：

1. 输出 100% 持续 1 秒尝试重启；
2. 最多重试 3 次；
3. 仍失败则切到 `off` 模式并打印错误日志，避免反复冲击。

## 参数调整

所有可调项集中在 `main/fan_cfg.h`：

| 宏 | 默认值 | 说明 |
| --- | --- | --- |
| `FAN_PWM_FREQ_HZ` | 25000 | PWM 频率 |
| `FAN_TACH_PULSES_PER_REV` | 2 | 每转脉冲数，个别风扇为 1 或 4 |
| `FAN_CTRL_PERIOD_MS` | 250 | 控制周期 |
| `FAN_PI_KP` / `FAN_PI_KI` | 0.03 / 0.02 | 闭环 PI 系数 |
| `FAN_DEFAULT_MIN_RPM` / `MAX_RPM` | 500 / 3000 | 闭环映射的转速范围 |
| `FAN_DEFAULT_MIN_DUTY` | 20 | 维持运转的最低占空比 |
| `FAN_STALL_TICKS` | 8 | 停转判定周期数（8 × 250 ms = 2 s） |

修改 `FAN_TACH_PULSES_PER_REV` 后重新编译即可。

## 已知限制

- `off` 模式只是把 PWM 占空比拉到 0%，四线风扇在 0% 时通常仍会以最低转速运行，无法真正断电停机。若需要完全停止，应额外用 MOS 管控制风扇 12V 供电。
- 闭环控制依赖风扇「占空比-转速」近似线性；不同风扇差异较大时，可先用手动模式记录几个工作点，再微调 `min_rpm` / `max_rpm` / `min_duty`。
- ESP-IDF v6.1 已移除 ESP32-C3 的 PCNT 外设支持，因此测速采用 GPIO 中断计数；对 200 Hz 以内的 TACH 信号完全足够。
