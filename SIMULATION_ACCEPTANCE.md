# 仿真验收记录 · 2026-12-29

仿真验收通过。原控制算法尚未完成全赛道。合成工况均为单次运行，未使用实车。运行命令和参数解释见 [实车环境](SIMULATION.md)。

## 可重复性检查

- Node 自检 25 项通过，0 项失败。包括原有 14 项与 11 项新增测试。
- 原有 Python 单测 8 项通过。算法包、入口、JavaScript 参考控制器和实车适配器均未修改。
- Edge 实际操作验证了工况切换、相机断帧、标定与成像俯角分离、更新与报错回退，以及采集 ZIP 和回放。每 5 帧保存一次，30 Hz 时记录间隔为 166.7 ms。
- 两张完整赛道的几何参考路线均完成 3 次入门、2 次出断口、3 次有效跨线，未触发实体碰撞。停车单独验证。

## Python 闭环

默认种子 27，188×120，30 Hz，目标 0.55 m/s，环内 0.35 m/s。每组独立复位。磁门在 magnetic 和 distant 启用。RMS 按赛道内最近中线计算，未进入赛道时留空。

|工况|输入|场景|结果|结束原因|时间 s|RMS cm|两轮离路 s|工程诊断|
|---|---|---|---|---|---:|---:|---:|---|
|bench|RGB888|straight|通过|end|5.77|1.09|0.00|—|
|bench|RGB888|right|通过|end|17.07|2.32|0.00|—|
|bench|RGB888|magnetic|通过|end|9.17|0.55|0.00|—|
|bench|RGB888|obstacle|未通过|contact|1.53|6.92|0.00|contact, brickContacts|
|bench|RGB888|eight|通过|end|27.87|4.02|0.00|—|
|bench|RGB888|distant|未通过|stopped|7.07|—|0.00|stopped, missing, gateIncomplete|
|bench|RGB888|full|未通过|contact|60.98|8.87|3.53|contact, missing, brickContacts, offRoadSec|
|bench|GRAY8|obstacle|通过|end|5.97|1.76|0.00|—|
|bench|GRAY8|straight|通过|end|5.77|0.96|0.00|—|
|stress|RGB888|right|未通过|end|18.83|9.48|0.83|offRoadSec|

RGB 独立红砖场景和基础全赛道都在 B2 首次接触后停止。未完成时 missing 包含尚未跑到的圈次。压力测试右环虽到达终点，两轮离开 PVC 约 0.83 s，标为工程未通过。灰度红砖场景无碰撞到达不代表识别出了红砖。

## Python 单帧识别

|样本组|编码|左右环、八字、十字、其他|红砖、斑马线、断口、坡道|
|---|---|---:|---:|
|nominal-188x120-RGB|RGB888|69/71|27/36|
|94x60-gray-black-edge|GRAY8|70/71|18/36|
|shadow-noise-blur-distortion|RGB888|70/71|27/36|

新增四元素测试每类 9 帧。在 94×60 灰度黑边工况下，9 张红砖帧中 6 张报普通路、3 张报斑马线。各组坡道均报普通路。该结果保留原算法表现，无法外推现场准确率。

## 新增仿真回归项目

- camera calibration independent of pose, lens errors and seeded shutter
- fractional delay, held output, command expiry and frame loss
- integrated yaw and quantized encoders across missing camera frames
- sensor fault injection affects measurements, not policy code
- swept body cannot clear 360 mm gate at 95 mm offset or with tall body
- front overhang, rotated brick contact and physical stop
- jitter at zebra cannot finish two laps
- a 182 mm excursion on a 450 mm lane does not erase winding
- both gated courses require three entries, two exits and stop separately
- arrival after departure from PVC is flagged independently of race penalties
- field amplitude decays beyond 3 m, saturated phase is unavailable
