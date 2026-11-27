# 电控组第三次培训作业

- **姓名**：李豪博
- **学号**：20263001726
- **开发板**：STM32F103C8T6 最小系统板
- **工具链**：CubeMX + CLion（arm-none-eabi-gcc）+ ST-Link

---

## 一、作业内容与实现情况

**必做：三灯流水灯**

- 3 个 LED 接 PA0 / PA3 / PA7，同一时刻只亮 1 个，按顺序循环点亮
- 流转间隔可调，范围 **100 ~ 2000 ms**，默认 500 ms
- 支持正转 / 反转两个方向

**必做：两个按键**

| 按键 | 引脚 | 功能 |
|---|---|---|
| KEY1 | **PB1**（上拉输入，按下为低） | 切换流转方向（正转 ⇄ 反转） |
| KEY2 | **PB3**（上拉输入，按下为低） | 启动 / 暂停 |

按键采用 40 ms 延时二次确认消抖：检测到下降沿后等 40 ms，再次读引脚仍为低才执行。

**必做：串口数据包接收**

- USART1，115200 8N1，中断逐字节接收
- 上位机下发 6 字节定长数据包，可设置运行状态、方向、流转间隔

**必做：OLED 显示**

4 行实时状态：运行状态 / 方向 / 间隔 / 当前点亮的 LED 编号，每 500 ms 刷新一次。

**全部逻辑非阻塞**：主循环用 `HAL_GetTick()` 差值判断时间，没有 `HAL_Delay`，所以串口接收、按键响应、OLED 刷新、流水灯计时互不干扰。

## 二、硬件接线

| 器件 | 接到 | 说明 |
|---|---|---|
| LED1 / LED2 / LED3 | **PA0 / PA3 / PA7** | 推挽输出，**高电平点亮**，同一时刻只亮一个 |
| KEY1 | **PB1**，另一端接 GND | 上拉输入，按下读到低电平 |
| KEY2 | **PB3**，另一端接 GND | 上拉输入，按下读到低电平 |
| OLED SCL | **PB6** | 软件 IIC |
| OLED SDA | **PB9** | 软件 IIC |
| CH340 TX | **PA10**（USART1_RX） | 交叉接 |
| CH340 RX | **PA9**（USART1_TX） | 交叉接 |
| 电源 | 3.3 V / GND | 板载供电 |

PA13/PA14 保留给 SWD 下载。

## 三、串口通信协议

### 3.1 上位机 → 单片机：6 字节定长数据包（接收）

| 字节 | 名称 | 说明 |
|---|---|---|
| 0 | `header` | 固定 `0xAA` 帧头 |
| 1 | `run` | 1 = 运行，0 = 停止 |
| 2 | `dir` | 0 = 正转（PA0→PA3→PA7），1 = 反转 |
| 3 | `step_l` | 间隔时间低字节 |
| 4 | `step_h` | 间隔时间高字节（与低字节拼成 16 位，单位 ms） |
| 5 | `check` | 校验和：`(0xAA + run + dir + step_l + step_h) % 256` |

- 间隔时间超出 100 ~ 2000 ms 会被限幅到边界值
- 帧头不是 `0xAA`、或校验和不符的包整包丢弃，不改变当前状态
- 中断里只做“收字节 + 置标志”，拼包容错与解析都放在主循环，避免在中断里做长逻辑
- 注意 `0xAA` 也可能出现在 `step_l` 等数据位，所以**收满 6 字节前不做重同步**，只在包外异常时才重新对齐帧头

### 3.2 单片机 → 上位机：状态反馈格式（自定义）

**每一次状态变化打印一行**，字段用 `键=值` 形式，逗号分隔，行尾 `\r\n`：

```
STATE=RUN,DIR=FWD,STEP=500,LED=1
```

| 字段 | 取值 | 含义 |
|---|---|---|
| `STATE` | `RUN` / `STOP` | 当前运行状态 |
| `DIR` | `FWD` / `REV` | 流转方向（FWD 正转、REV 反转） |
| `STEP` | 100 ~ 2000 | 流转间隔，单位 ms，十进制无单位后缀 |
| `LED` | 1 / 2 / 3 | 当前点亮的 LED 编号（从 1 开始，与屏上显示一致） |

**为什么这样定义**

- **一行一帧、逗号分隔**：没有包头包尾和长度字段，串口助手直接看到就是一行完整状态，不需要自己拼帧；也与 OLED 的四行显示一一对应，现场可肉眼比对“屏上 = 串口”
- **`键=值` 而非纯数字**：字段含义写在帧里，回看记录、贴进报告时不会搞混“这四个数字分别是什么”
- **枚举用英文缩写 `RUN/FWD/REV`**：定长、无中文编码问题，UTF-8/GBK 终端都不会乱码
- **`LED` 用 1~3 而不是 0~2**：与 OLED 上 `LED:1` 的显示保持一致，避免“屏上是 1、串口是 0”的歧义
- **只在状态变化时发送**：按键切换、收到有效数据包时各发一次，不周期刷屏，关键行一眼可见

**发送机制**：`sprintf` 组包后压入 **4 条深度的发送队列**，由 `HAL_UART_Transmit_IT` 中断发送，`HAL_UART_TxCpltCallback` 里自动取队首续发。这样连续按键或连续下发数据包时，每条反馈都能发出去，不会被后一条覆盖，也不会在中断里死等。

**示例：一次完整交互**

```
（上电）
STATE=RUN,DIR=FWD,STEP=500,LED=1
（KEY1 按下，切换方向）
STATE=RUN,DIR=REV,STEP=500,LED=1
（下发 01 00 0A 00 ??，把间隔改成 1000ms）
STATE=RUN,DIR=REV,STEP=1000,LED=1
（KEY2 按下，暂停）
STATE=STOP,DIR=REV,STEP=1000,LED=1
```

## 四、OLED 显示

```
STATE:RUN
DIR:FWD
STEP:500ms
LED:1
```

- 第 3 行按位数自适应（100~999 显示 3 位，1000~2000 显示 4 位），不加前导零
- 整屏 500 ms 刷新一次；状态变化（按键 / 收到有效包）时立即刷新

## 五、程序结构

| 函数 | 作用 |
|---|---|
| `HAL_UART_RxCpltCallback()` | 中断里收单字节、拼 6 字节包、置 `rx_flag` |
| `UART_ParsePacket()` | 主循环里校验帧头与校验和，更新状态并限幅 |
| `UART_SendStatus()` | 组包入队，触发中断发送 |
| `UART_TxKick()` / `HAL_UART_TxCpltCallback()` | 发送队列的取队首与续发 |
| `KEY_Scan()` | 两键 40 ms 二次确认消抖 |
| `LED_SetOne()` / `LED_Next()` | 单灯点亮、按方向推进 |
| `OLED_ShowStatus()` | 四行状态刷新 |
| `main` 主循环 | 按键扫描 → 串口解析 → 流水灯计时 → OLED 定时刷新，全部用 `HAL_GetTick()` 判时 |

## 六、目录结构与编译烧录

```
Core/
  Inc/    main.h  gpio.h  usart.h  OLED.h  OLED_Font.h  stm32f1xx_hal_conf.h
  Src/    main.c  gpio.c  usart.c  OLED.c  stm32f1xx_it.c  ...
  Startup/ startup_stm32f103c8tx.s
Drivers/  STM32F1xx_HAL_Driver + CMSIS
CMakeLists.txt
STM32F103C8TX_FLASH.ld
disancizuoyie.ioc     # CubeMX 工程
```

- **CLion**：打开目录，选 `CMakeLists.txt`，工具链 arm-none-eabi-gcc，直接 Build
- **烧录**：ST-Link + OpenOCD，或 CLion 的 `OpenOCD Download & Run` 配置
- CLion 的“运行/调试”按钮会把 `.elf` 当本机程序执行，必然报错，请用编译 + 烧录方式

## 七、参考资料与驱动来源

| 内容 | 来源 |
|---|---|
| OLED 驱动 `OLED.c` / `OLED_Font.h` | 江协科技（江科大自化协）OLED 开源驱动，引脚适配为 PB6（SCL）/ PB9（SDA），其余逻辑未改 |
| HAL 库、启动文件、CMSIS | STMicroelectronics **STM32Cube FW_F1 V1.8.7** |
| 引脚分配、数据包字段与评分要求 | 《南海鲨电控第三次培训_自学引导文档》 |
| 工程骨架 | STM32CubeMX 生成（`disancizuoyie.ioc`）+ CLion CMake 构建 |
| 烧录工具 | OpenOCD 0.12.0 + ST-Link V2 |

除上述开源 OLED 驱动与 ST HAL 库外，`main.c` 中的流水灯状态机、按键消抖、6 字节数据包收发协议、发送队列、OLED 状态页均为本人编写。
