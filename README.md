# Racing_Car_2027

## 曲径通幽 · 共享视觉算法（main）

本分支是独立算法参考工程：图像预处理、标定逆透视、左右边界/中线、单环/八字/十字识别，状态机、相对传感器融合、差速控制与参数配置，以及算法单元测试、实车适配契约。仿真赛道、动力学、渲染和完整测试台在 [raw 分支](https://github.com/quan-jiahe/Racing_Car_2027/tree/raw)。

### 安装与运行（Python 3.10–3.12）

    python -m venv .venv

Windows：

    .venv\Scripts\python -m pip install -r requirements.txt
    .venv\Scripts\python -m unittest discover -s tests -v

Linux/macOS：

    .venv/bin/python -m pip install -r requirements.txt
    .venv/bin/python -m unittest discover -s tests -v

真实相机 dry-run（仅建议轮速、绝不控制电机）：

    python real_adapter.py --camera 0 --frames 100

### 算法入口

`algorithm.policy.Policy.step(frame, sensors, camera, options)` 输入 RGB888/GRAY8 原始像素、相对编码器/陀螺仪、可选实测150 kHz电磁幅相及安装标定，输出 `left/right`（m/s）、预测类别/置信度、状态及可选图像诊断。不读取世界坐标、赛道拓扑或评估标签。

- `algorithm/vision.py`：OpenCV 图像与几何分类。
- `algorithm/controller.py`：控制与元素生命周期。
- `algorithm/pid.py`：PID。
- `algorithm/policy.py`：统一入口；`calibration.json`：示例标定参数。
- `real_adapter.py`：实车传感器/执行器抽象；默认未连接。
- `PORTING.md`：实车迁移交接。

本工程是尚待优化的算法基线，并非完赛结果或可直接烧录的 TRAVEO 固件。完整连续赛道、红砖、断口仍须改进。比赛指定 MCU 上需按最新公开规则移植 C/C++，完成真实传感器/电机协议、标定和台架验证。合成测试不等同真实准确率。
