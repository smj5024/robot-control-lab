# POWSOS 双轮平衡车上板指南

先在电脑验证，再单独检查主控，最后才在固定支架上做单轮测试。
现有代码可以读六轴数据、估计俯仰、计算 PD 建议值和受限点动。
**没有实现脱离支架后的自平衡。** 仿真的车位、车速、实加力在这份板卡资料里
没有相应的直接反馈，不能把小车倒立摆的力指令直接当成步进电机频率。

## 识别硬件

资料依据为 POWSOS 安装手册 V1.1、下载说明第 1 页、2014-11-21 两份原理图和
LV8731 驱动测试例程。原工程只测电机。原理图写 STM32F103R，
Keil 工程选择 STM32F103RB。请先核对芯片实物完整丝印和封装。
本工程目标为 STM32F103RB，128 KiB Flash、20 KiB SRAM。
资料、厂商库、工具和编译产物不随源码上传。

| 功能 | 主控引脚 | 连接 |
| --- | --- | --- |
| 状态灯 | PA7 | USER_LED，半秒翻转 |
| USB 串口 | PA9 / PA10 | USART1 TX / RX，板载 CH340G |
| 蓝牙串口 | PA2 / PA3 | USART2，本版未启用 |
| MPU6050 | PB10 / PB11 / PB12 | SCL / SDA / INT，当前轮询数据就绪位 |
| 右步进电机 | PA1 / PB1 / PA5 / PA4 | STEP / FR / ATT1 / ATT2 |
| 左步进电机 | PB9 / PB15 / PC6 / PB0 | STEP / FR / ATT1 / ATT2 |

**断开电池和 USB，再分离控制板与驱动板。禁止带电插拔任何电机线。**
驱动板的两片 LV8731V 的 ST 接 3.3 V，OE 接地，软件不能切断线圈电流。
ATT1 和 ATT2 置高将电流参考设成标称的 20%，无法保证实物电流安全。
复位和上电时 GPIO 还未配置，必须另设能实际切断底板动力的开关。
参见 [LV8731V 资料](https://www.mouser.com/datasheet/2/308/LV8731V_D-1810951.pdf)。

## ST-Link 接线与备份

断电取下 **J1**，让 BOOT0 保持低。厂家下载说明写 J3，原理图右下角写 J2。
两者信号顺序一致。找标有 SWD 的四针，用方焊盘、1 脚标志及断电通断核对。
下面是针号，不能按照片左到右猜测。普通 ST-LINK/V2 的 20 针 CN3 以
[ST UM1075 表 4](https://www.st.com/resource/en/user_manual/um1075-stlinkv2-incircuit-debuggerprogrammer-for-stm8-and-stm32-stmicroelectronics.pdf#page=12)
为准。不同型号与小型探头按对应说明的信号名接。

| 控制板 SWD | 信号 | 普通 ST-LINK/V2 CN3 |
| --- | --- | --- |
| 1 | VCC，板上 3.3 V | 1，VAPP 目标电压参考输入 |
| 2 | SWCLK，PA14，U1 第 49 脚 | 9，TCK/SWCLK |
| 3 | GND | 4 或 20 等 GND |
| 4 | SWDIO，PA13，U1 第 46 脚 | 7，TMS/SWDIO |

针脚依据 [STM32F103RB 数据手册](https://www.st.com/resource/en/datasheet/stm32f103rb.pdf#page=24)。
四针没有 NRST，先选普通连接。若探头仅有 3.3V **输出**，目标板自行供电时
不要把它当作 VTref 输入。核实探头支持目标板独立供电后，只接 SWCLK、GND、SWDIO。
默认不接 CN3 的 19 脚、探头 5 V、电池或底板 12 V。接口身份有疑问时停在断电检查。

1. 单独给主控板用自身 USB 供电，检查 1 脚对 3 脚约 3.3 V 后，断电按表接线再上电。
   先打开 STM32CubeProgrammer，选择 ST-LINK、SWD、Normal，先试 100 至 400 kHz 可选低档。
2. Connect 只读识别芯片和容量。若确认是 RB 且允许读取，从 0x08000000 读取
   0x20000 字节，保存并回读核对原厂固件，另记选项字节，备份留在本机。
   **读保护、读不到完整内容、无恢复途径或型号不符时暂停写入。**
   取消读保护可能整片擦除，详见 [ST PM0075](https://www.st.com/resource/en/programming_manual/pm0075-stm32f10xxx-flash-memory-microcontrollers-stmicroelectronics.pdf#page=18)。
3. 完成备份并决定覆盖后，在 Erasing & Programming 只选 `powsos-diag.hex`，
   核对文件地址从 0x08000000 开始，打开写后校验，再编程。无需整片擦除、改保护或启动脚。
   成功后复位，确认 PA7 心跳。操作见 [ST UM2237](https://www.st.com/resource/en/user_manual/dm00403500-stm32cubeprogrammer-stmicroelectronics.pdf)。
4. 串口终端选择 CH340 对应的 COM 口，115200、8N1、无流控、不加 CR/LF。
   上电输出 POWSOS DIAG，若打开较晚发送单字节 `?` 查询状态。单板未接 IMU 时不要发送 i。

## 在电脑上复算与构建

从仓库根目录执行。GCC 只测算法与命令时序。GitHub Actions 还检查未定义行为。
编译固件用本机已安装的 Keil MDK、Arm Compiler 6、对应器件包和 CMSIS，
启动文件由本机器件包提供。脚本不下载依赖，不自动烧写。

```powershell
$src = 'example/powsos_balance'
New-Item -ItemType Directory -Force -Path build/powsos
foreach ($part in 'tilt','jog') {
    gcc -std=c99 -O2 -Wall -Wextra -Werror "$src/$part.c" "$src/test_$part.c" -o "build/powsos/$part.exe"
    if ($LASTEXITCODE) { throw 'compile' }
    & "./build/powsos/$part.exe"
    if ($LASTEXITCODE) { throw 'test' }
}
& ./example/powsos_balance/build.ps1 -ArmRoot D:/keil/ARM
```

默认输出 `build/powsos/diag/powsos-diag.hex`。器件包默认 Keil STM32F1xx_DFP 2.3.0、
ARM CMSIS 5.3.0。用 `-DevicePack` 和 `-CmsisPack` 指定相同目录结构下的其他版本。
编译检查向量地址，仍须在实板确认时钟、串口波特率和信号波形。

## 姿态与单轮分步验收

1. 所有电源断开后按原厂装配图接底板和 MPU6050，先让电机断开，核对电源极性、
   3.3 V 逻辑、两线外部上拉和地。底板由原设计电源供电，不能指望控制板 USB
   给底板或电机供电。确认 USB 与底板共地、供电隔离后再使用串口。
2. 固定车架直立。发送 `i` 开始检测 0x68/0x69、核对芯片标识与量程，
   每 10 ms 读取一帧，连续静止 200 帧后校零。输出依次为采样开关、就绪、
   故障、校零计数、俯仰毫度和 ±1000 的无量纲 PD 建议值。
   发送 `r` 查看最后一帧 ax、ay、az、gx、gy、gz，停机后仅为历史值。
   假设 +X 向前、+Z 向上、前倾时角度为正。直立时 az 约 16384，前倾时 ax 应减小。
   不符先改轴向映射。量程与数据格式见 [MPU6050 寄存器表](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf)。
3. 发送 `s` 停采并锁止。缺失新数据、采样间隔超出 8 至 12 ms 或倾倒等情况
   也会锁止。排除原因后重新发送 `i`。默认固件**没有发步进脉冲的代码**。
4. 确认电流、极性、传感器方向和断电保护后，才单独用 `build.ps1 -Bench`
   构建 `bench/powsos-bench.hex`。仍在主控板独立时烧录。先用逻辑分析仪查 STEP 和 FR，
   再完全断电接单轮，把车固定在支架上，轮胎悬空并远离手指。不要带动力打断点。
5. 台架版启动显示 POWSOS BENCH。发送 i 校零，ready 为 1、fault 为 0、姿态稳定后，
   先发单字节 `L` 或 `R` 选一只轮，再于 1.5 秒内单独发 `+` 或 `-` 选 FR 高或低。
   含义是驱动引脚电平，左右实际前进极性要分别测。每个有效新样本最多一个脉冲，
   每次至多 12 个，约 0.12 秒。接收错误、倾斜或快速转动会取消动作，不能自动续转。
   `s` 取消点动。串口拔线不保证立即停止，已有点动可能完成，急停必须切断底板动力。

尚未接实板。下一步记录 IMU 安装偏角、脉冲对应轮向与位移、步频上限、轮径、
质心和失步情况。取得这些实测值后再设计俯仰内环与速度外环，验证限速、急停和失联。
仅按步数积分无法观测打滑与失步，速度或位置闭环需要可靠反馈。
