# Fabric_imu

<p align="center">
  <strong>中文</strong> | <a href="README.en.md">English</a>
</p>

针对布料柔顺度量化难题，设计了一套基于九轴 IMU 的便携式测量系统。项目覆盖从电路设计、外壳建模、嵌入式编程到上位机数据处理软件的全流程。

测量时把设备放在布料上，缓慢抬升倾斜平台，通过加速度突变判断布料开始滑动，记录临界坡角作为布料柔顺度的量化指标；再由加速度与重力分量反解出匀速滑动状态下的坡角，形成一组可对比的数据。

<div align="center">
    <img src="assets/3d_model.jpg" width="500" alt="整机实物图"/>
</div>

## [演示（B 站链接）](https://www.bilibili.com/video/BV1wqMF64Ent/)

<div align="center">
    <img src="assets/demo.webp" width="500" alt="测量过程演示"/>
</div>

## 系统组成

```
┌──────────────────┐   I2C 400kHz   ┌──────────────┐
│ MPU6050 (6轴)    │───────────────▶│              │
│ QMC5883L (磁力计)│                │  ESP32-C2    │  BLE   ┌─────────────┐
└──────────────────┘                │  DCM 姿态解算 │───────▶│  PyQt5 上位机 │
┌──────────────────┐   I2C          │  FreeRTOS    │  GATT  │ 波形/记录/导出│
│ SSD1306 OLED     │◀──────────────▶│              │        └─────────────┘
└──────────────────┘                └──────────────┘
              ▲ 电池 ADC / 蜂鸣器 / 深度睡眠低电保护
```

## 硬件设计

### 控制电路

主控采用 **ESP32-C2**，板卡分为控制板与扩展板两部分，便于模块化设计与替换。

- **控制板** — 集成 MCU 与九轴传感器（MPU6050 + QMC5883L），负责姿态解算，并引出额外 GPIO 以支持扩展。

<div align="center">
  <table>
    <tr>
      <td><img src="assets/imu_board_top.png" width="300" alt="控制板正面"/></td>
      <td><img src="assets/imu_board_3d.png" width="300" alt="控制板 3D 视图"/></td>
    </tr>
    <tr>
      <td align="center">正面</td>
      <td align="center">3D 视图</td>
    </tr>
  </table>
</div>

- **扩展板** — 集成 USB 转串口、0.96 英寸 OLED、锂电池充放电管理与蜂鸣器等，为控制板供电并提供人机交互。

<div align="center">
  <table>
    <tr>
      <td><img src="assets/mother_board_top.png" width="300" alt="扩展板正面"/></td>
      <td><img src="assets/mother_board_3d.png" width="300" alt="扩展板 3D 视图"/></td>
    </tr>
    <tr>
      <td align="center">正面</td>
      <td align="center">3D 视图</td>
    </tr>
  </table>
</div>

### 引脚与资源分配

| 功能 | 接口 | 引脚 / 参数 |
| --- | --- | --- |
| MPU6050（加速度 + 陀螺仪） | I2C 400 kHz | SDA 18 / SCL 10，地址 `0x69` |
| QMC5883L（三轴磁力计） | I2C 400 kHz | SDA 18 / SCL 10，地址 `0x0D` |
| SSD1306 OLED 128×64 | 软件 I2C | SDA 5 / SCL 4，地址 `0x3C` |
| 蜂鸣器 | LEDC (PWM) | GPIO 1，4 kHz |
| 电池检测 | ADC1 | GPIO 0，1:3 分压，低压阈值 3300 mV |

### 硬件资料

原理图、PCB 工程与布局图均在 [`hardware/`](hardware) 目录：

| 文件 | 说明 |
| --- | --- |
| `hardware/SCH_imu_board.pdf` / `SCH_mother_board.pdf` | 控制板 / 扩展板原理图 |
| `hardware/ProPrj_imu_board_pcb.epro2` / `ProPrj_mother_board_pcb.epro2` | 立创 EDA 专业版 PCB 工程 |
| `hardware/imgs/` | 板卡 3D 与 PCB 布局图 |

## 嵌入式程序设计

固件基于 Arduino 框架 + **FreeRTOS**，各功能拆分为独立任务并通过事件组、任务通知协作，避免阻塞式等待。

| 任务 | 优先级 | 周期 | 职责 |
| --- | --- | --- | --- |
| `DCM` | 4 | 5 ms | 读取九轴原始数据，运行 DCM 融合，发布姿态与加速度快照 |
| `BLE` | 3 | 事件驱动 | 维护 GATT 服务、连接状态与广播，更新特征值 |
| `OLED` | 2 | 事件驱动 | 渲染 BLE 状态、电量与姿态角（≤4 Hz） |
| `Battery` | 1 | 30 s | ADC 采样电量、上报，并触发低压保护 |
| `Monitor` | 1 | 1 s | 串口输出各任务 CPU 占用与剩余栈（默认关闭） |

- **姿态解算** — 采用 [AHRS](firmware/AHRS.c) 的 DCM（方向余弦矩阵）算法融合加速度、角速度与磁力计数据；积分步长由 `esp_timer` 实测的时间差给出，避免定时抖动累积误差。
- **数据通道** — 传感器数据经双缓冲 + 临界区保护共享，DCM 任务通过任务通知唤醒 BLE / OLED 任务，保证实时性。
- **BLE 协议** — IMU 特征值固定为 24 字节小端 `float32 × 6`（Roll、Pitch、Yaw 单位 °，加速度单位 m/s²）；控制特征值写入 `0x01` 启动融合、`0x00` 停止，未连接时融合任务自动挂起以省电。
- **屏幕界面** — 使用 LVGL（1 bpp 单色配置）在 128×64 OLED 上绘制断开、待测量、姿态三种视图。
- **低电量保护** — 启动自检与运行期均监测电池电压，低于 3300 mV 时蜂鸣提示并进入深度睡眠，防止锂电池过放。

### 编译与烧录

1. 安装 ESP32 Arduino Core（含 `BLEDevice`、FreeRTOS、`esp_sleep` 等组件）；
2. 在 Arduino IDE / `arduino-cli` 中安装依赖库：`MPU6050`、`QMC5883LCompass`、`lvgl`；
3. 打开 [`firmware/ESP32C2-IMU.ino`](firmware/ESP32C2-IMU.ino)，选择 ESP32-C2 目标板后编译烧录；串口波特率 115200。

## 上位机软件

基于 **PyQt5 + matplotlib** 的桌面上位机，通过 BLE 与设备通信，代码位于 [`gui/`](gui)。

<div align="center">
    <img src="assets/gui.png" width="500" alt="GUI 界面"/>
</div>

功能：

- **设备搜索与连接** — 基于 `bleak` 扫描并连接设备，后台线程轮询 IMU 特征值（约 50 Hz），UI 线程只负责刷新。
- **自校准** — 静置采样 20 次求均值，得到 Roll / Pitch 与三轴加速度零偏，后续数据实时扣除。
- **实时波形** — 显示加速度与坡度角曲线，10 s 滑动窗口，带 Savitzky-Golay 平滑。
- **滑动检测与记录** — 以加速度变化量超过设定阈值判定开始滑动，自动计算临界坡角（角度 1）与匀速滑动坡角（角度 2），并追加到表格、蜂鸣提示。
- **数据导出** — 一键保存为 Excel（`openpyxl`），支持新建覆盖或追加写入。

### 运行

```bash
cd gui
pip install -r requirements.txt
python main.py
```

打包为单文件可执行程序：

```bash
pyinstaller main.spec
```

> 说明：上位机当前以 Windows 为目标环境（界面提示音使用 `winsound`），在其他平台运行需替换该部分实现。

## 目录结构

```
fabric_imu/
├── assets/        # README 配图与演示素材
├── firmware/      # ESP32-C2 固件（Arduino + FreeRTOS）
│   ├── ESP32C2-IMU.ino   # 主程序：任务调度、BLE、传感器
│   ├── AHRS.c/.h         # 九轴 DCM 姿态解算
│   ├── oled.cpp/.h       # SSD1306 驱动（软件 I2C）
│   └── ui.cpp/.h         # LVGL 界面
├── gui/           # PyQt5 上位机
├── hardware/      # 原理图、PCB 工程、布局图
├── README.md
└── README.en.md
```
