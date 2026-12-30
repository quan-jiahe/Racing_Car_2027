# 曲径通幽 · CYT4BB7 单片机工程

打开 [project/iar/cyt4bb7.eww](project/iar/cyt4bb7.eww) 查看两个核的 IAR 工程。请保持 `board/` 和 `algorithm/` 同级，主核直接编译共享算法。逐飞库取自 [CYT4BB7_Library](https://gitee.com/seekfree/CYT4BB7_Library)，版本 V3.11.0，提交 `ed8c7aacc6f5ba1cdad2d8df8ca4736c7e1be491`。保留库、启动文件、链接脚本、许可文件及原始头注。未打包示例固件。

```text
algorithm/                 视觉、元素识别、路径控制、qj_setup.h
board/
  libraries/               芯片 SDK、启动代码、逐飞驱动和组件
  project/
    user/                  CM7_0 主循环、CM7_1 入口、中断和外设接口
    code/                  控制任务和左右轮速度 PI
    iar/                   双核工作区、工程文件和 icf 链接脚本
  tests/                   电脑端 C 测试
  check_project.py         IAR 路径和用户代码编译检查
```

## 在 VS Code 调车

1. 用 VS Code 打开整个仿真目录。关闭旧版桥接后，双击 `01_双击启动.cmd`，选择 **C99 算法闭环**。静态网页只支持离线导出。
2. 保存代码后点 **一键更新算法**。网页重新编译 `algorithm/` 和 `board/project/code/` 顶层的 C 文件，勾选“更新时同步本地 JSON”会从 `simulator/calibration.json` 恢复桌面参数。更新成功会清空本轮记录。新增 .c 文件也要加入 IAR 主核工程。
3. **读取板端参数** 会重新编译，通过 `car_defaults()` 读取 `algorithm/qj_setup.h` 的实际值并复位网页。可在头文件内使用 C 宏和表达式。读取不会改写文件。
4. **写入板端工程** 使用当前面板输入，重新生成 `algorithm/qj_setup.h`，同时更新 `simulator/calibration.json` 中对应的参数。原头文件的手写内容会被替换，请把自定义代码放在其他文件。桥接编译并逐项回读，失败恢复原文件。写入只操作电脑上的源码。板上生效需要重新编译和下载固件。
5. 同步项包括相机尺寸、帧率、标定参数、灰度标志、轮距、路宽、速度、前视距离、八字顺序、断口、电磁补偿和视觉 PID。相机格式与实际帧率由采集驱动决定。网页中的摩擦、干扰、延时等工况只供仿真。网页电机模型接收轮速目标，板端速度 PI 和引脚在 `user/board_config.h` 单独标定。
6. 桌面端需要 Python 3.10+ 与 C 编译器。修改 `qj.h` 的输入输出结构体时同步更新 `simulator/native.py`。运行 `python board/check_project.py` 检查 IAR 文件引用，并使用 ARM GCC 编译两个核的用户代码和可选外设路径。

## 板端接线与运行

- 主核初始化后进入 `car_board_poll()`。彩钻风需要外部采集链路将完整、已解码的图像交给 `car_board_submit()`，传入实际行跨度、格式和同步的电磁信号。格式支持 RGB888、BGR888、RGB565、YUYV 和 GRAY8。没有电磁采样时最后一个参数传空指针。提交期间保持图像稳定。驱动层要保证实际尺寸和 `qj_camera` 一致。
- 默认不启用具体相机和驱动输出。未实现彩钻风 USB 主机、UVC、MJPEG 解码和电磁采样。MT9V03X 仅是逐飞库已有的可选灰度输入。使用彩色红砖算法时需要彩色输入。
- `user/board_config.h` 的电机和传感器引脚、方向、每脉冲里程及速度 PI 为待确认示例。确认板卡后再配置 `CAR_USE_IMU660RA` 和 `CAR_DRIVE_ENABLED`。八字需要实际里程和有符号的偏航增量。运行开关为低电平有效，松开或图像命令超时会清零输出。当前 150 ms 超时要求实际更新间隔小于 150 ms。
- PIT0 每 5 ms 读编码器和可选 IMU，左右轮独立计算占空比。图像任务读取累计里程和两帧间平均偏航速率。副核保留逐飞初始化和中断入口，暂未分配控制任务。

| 文件 | 主要调试内容 |
|---|---|
| qj.h、qj.c | 图像和传感器接口，安装几何，初始化逆透视查表，逐帧入口 |
| qj_image.c | 像素解码，原图亮度直方图，大津法，蓝地面与红砖，暗区补偿 |
| qj_trace.c | Moore 八邻域追边，单边补线，中线连续性，近场偏差与航向拟合 |
| qj_elements.c | 直线、曲线、十字、断口和环岛几何模板，斑马线和红砖判定 |
| qj_brick.c | 红砖两侧占用判断、单边补线、通行目标选择与出视野后的距离保持 |
| qj_eight.c | 双圆弧拟合、切点跟踪、环线转向、换环和出环 |
| qj_control.c | 前视点、横向 PID、入环和单环控制、电磁门、差速轮速目标 |
| project/code/car_app.c | 参数读取、发车复位和每帧调用 |
| project/code/wheel_control.c | 速度前馈、PI 与限幅 |
| project/user/car_board.c | 相机提交、PIT 调度、编码器、IMU、PWM |

## 八字调试

- `qj_control.c` 负责进入八字状态。连续两帧同类，近处要求置信度大于 0.48。距离在 0.68 m 到 1.16 m 之间时，仅八字允许提前进入，要求置信度大于 0.60。这样可以在出弯后两侧圆弧都可见时开始跟踪。
- `qj_eight.c` 假定两环等半径、共切点。接近时用鸟瞰图的左右内沿估计圆心，取连线中点为切点。近处弧段不完整时，编码器里程和有符号的陀螺角增量继续更新车体系下的切点。绕环时跟踪当前圆心，利用外沿修正半径，回程时用对侧内沿校正切线方向。
- 换环要求本环累计转角超过 5.2 rad，并且车已沿正确方向接近切点。换环时保留切点，当前帧就改变目标转向。第二环满足同一条件后退出。执行器提前量按 0.14 s 估计，默认环速 0.35 m/s 对应 4.9 cm。实车应按实测采集、计算和电机响应时间调整。
- 记录 `QjOutput.eight_side`、`eight_radius`、`eight_remaining` 和 `eight_turn`。方向 +1 为右、−1 为左、0 表示八字控制未激活。半径和沿切线的剩余距离单位为 m，转角单位为 rad。原有 `element`、`radius` 仍保留当前帧模板分类。v1.1 修改了 `QjCar` 和 `QjOutput` 的布局，移植时将源码和头文件一起更新并重新编译。
- 在根目录启动本地桥接，执行以下命令。默认跑独立八字、标准全程和复杂全程的两个顺序。独立场景跑至终点，组合赛道从车库起跑，驶出首个八字 0.75 m 后检查顺序、两环计数、漏环、越界、超时和恢复循迹。赛道坐标只用于评估。查看 `reports/adapter-*/eight_checks.json`，完整赛道的未完赛状态另保存在 `summary.json`。

```sh
node simulator/adapter_batch.js --check-eight --port=8778
node simulator/adapter_batch.js --check-eight --profile=stress --port=8778
node simulator/adapter_batch.js --check-eight --scenes=eight,eight:left --radius=0.50 --port=8778
node simulator/adapter_batch.js --check-eight --scenes=eight,eight:left --radius=0.70 --port=8778
```

## 红砖调试

- 使用彩色输入。qj_elements.c 负责报告近处红砖类别，qj_brick.c 单独判断前方白路两侧的红色遮挡。网页的“红砖通行”表示控制器在避砖，可能早于“红砖”分类，也可能在砖离开视野后继续保持。鸟瞰图的目标点显示实际用于转向的横向坐标。
- 近场按 0.29 m 前视距离取多行。利用原图像素细化未被遮挡的边缘。单边可见时根据实测路宽补线，两侧都可见时取中点。单侧有砖时向空侧偏移 18 mm，两侧交替占用时不叠加偏移。最后看见某侧的砖后按编码器再保持 0.36 m，车尾通过后解除。
- 通过时最高目标车速 0.34 m/s。接近直行时，控制器使用陀螺仪补偿持续的左右轮偏差。车速上限和角速度补偿在 qj_control.c，预瞄距离、偏移和保持距离在 qj_brick.c。默认车宽 190 mm，车身相对驱动轴前伸 185 mm、后伸 50 mm，路宽 450 mm。调整车体、轮距和相机后应复核这些参数。当前未实时估算车宽或窄通道能否通过。
- 启动本地桥接后，在仿真根目录运行 `node simulator/brick_tests.js 8778`。测试使用真实碰撞判定，报告保存在 reports/brick_tests.json。默认工况和紧间距工况均为仿真，实车须测量车宽、制动响应、相机盲区、陀螺零偏与轮速增益。

## 摄像头和主控

[组别细则第四节](https://blog.csdn.net/zhuoqingjoking97298/article/details/171079634)限定英飞凌 TRAVEO 系列，轮距至少 12 cm，轴距至少 15 cm，车高没有单独上限。安装镜头和支架时要复核整车对地投影的 25 cm × 25 cm 尺寸要求。[答疑](https://blog.csdn.net/zhuoqingjoking97298/article/details/171081120)允许彩色摄像头。未见该组指定摄像头像素、帧率或俯角。

[第二十二届硬件清单](https://blog.csdn.net/zhuoqingjoking97298/article/details/171411637)列出了逐飞彩钻风、彩钻风 Pro 的 USB UVC 无可编程 MCU 版本。[英飞凌说明](https://community.infineon.com/t5/TRAVEO-T2G/Traveo-T2G-USB-connectivity-eMMC-interface-and-8-CANs/td-p/996897)指出 TRAVEO T2G 无原生 USB。因此先核实模组型号和板上是否有支持 UVC 的 USB 主机采集链路。USB 转串口无法承担视频采集。额外采集模块仍需核查竞赛合规性。若尚未定板，清单中的无 MCU 凌瞳 SCC8660 是可评估的彩色方案，须确认目标板原理图、驱动和输出顺序。

## 编译和接入

在仿真根目录按 Ctrl+Shift+B 生成 reports/board-m7/libqj27.a 和 reports/board-m7/libcar_app.a。IAR 工作区用于最终链接和下载。独立使用时，在本目录执行以下命令。

```sh
cmake -S . -B build-m7 -G Ninja "-DCMAKE_TOOLCHAIN_FILE=arm-m7.cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build build-m7
```

默认目标为 CYT4BB7 的 Cortex-M7，使用硬浮点 fpv5-d16。若 SDK 的编译器或浮点 ABI 不同，建议在板卡工程中直接加入 algorithm/ 的七个 .c，把 algorithm/ 加入头文件搜索路径，使用板卡原有编译选项和数学库。使用上述板端调度时还需加入 project/code 和匹配的外设层，tests 不进固件。桌面有完整 GCC 或 Clang 工具链时可运行原生单元测试。

```sh
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
```

- 上电或更改相机参数后调用 qj_init。每次发车调用 qj_reset。处理一帧调用一次 qj_step。采集和处理共用 DMA 时应处理已完成且不会被覆盖的缓冲区。
- 图像左上为原点，自上而下，左到右。stride_bytes 为相邻行首的字节差，包含填充。支持 GRAY8、RGB888、BGR888、RGB565 小端/大端、YUYV。最后一种按 Y0 U Y1 V、偶数宽、BT.601 限幅范围解释。灰度输入无法按颜色判红砖。
- 示例为 188×120、30 Hz，高度 0.23 m，前伸 0.085 m，俯角 35°，水平视场 100°。这些是仿真初值。相机按实际输出尺寸标定，在 simulator/calibration.json 的 camera 对象填写 fx、fy、cx、cy（像素）、distortion（k1）、k2、p1、p2。fx 和 fy 为正时使用实测值。网页换分辨率后须配套新内参。仿真误差注入项不作为标定值导出。算法当前假设镜头居中且无横滚、偏航，逆透视按平地计算。
- 原点在驱动轴中点。前方 x 正，右方 y 正，俯视右转为正。dt 为两帧间隔，单位 s。left_m 和 right_m 是累计里程，单位 m。gyro_rad_s 是该间隔的平均偏航角速度，单位 rad/s。track 为实测轮距，单位 m。电磁输入取前、右两路解调结果，幅值标度和相位需要实测。未连接时 field_valid 置 0。
- 输出 left_mps、right_mps 是速度目标。电机控制器负责根据实测轮速计算驱动量。起步前在轮子悬空时确认方向、失帧停机、急停和速度闭环，再做低速测试。单环只累计同向偏航，八字使用有符号偏航增量。dt 上限 0.2 s，需用真实数据核对漂移和丢帧影响。
- 先回放实拍原始帧，核对阈值、mask 和 rows。再在板上测 qj_step 最坏耗时、采集延迟、栈水位和丢帧率。仿真默认 30 Hz 对应整帧约 33.3 ms，电脑往返耗时不能代替板端测量。
