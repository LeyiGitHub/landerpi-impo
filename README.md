# LanderPi IMPO integration

LanderPi 麦克纳姆轮小车的 IMPO 接入代码，包含机械臂、彩色/深度相机、雷达、语音与桌面房间模型。

## 功能与边界

- `camera.capture`：拍摄新图。
- `motion.status`、`motion.stop`、`motion.observe`、`motion.move`：状态、停止与六向移动。
- `block.select`、`block.find`、`block.pick`：选择、寻找和夹取套件红/绿/蓝方块。直接订阅本机 ROS 彩色、深度图；按距离调整接近步长，并保留停止与截止时间检查。
- `arm.place`、`arm.reset`：放物；使用设备原厂 `init` 动作收回机械臂，复位保持夹爪开合/夹持。
- `motion.dance`：舞蹈结束收回原厂姿态，保留夹持；轮子受当前雷达检查约束。
- `voice.status`、`speaker.say`：语音状态与播报，含本地唤醒、识别与追问逻辑。
- `tabletop.map`、`transport.plan`：房间地图与路线预演。定位仍为手动初始化，房间导航执行器尚未接通，不能作为跨房间搬运已完成的依据。

后方无回波不能证明空间安全。当前配置允许在新鲜扫描下短距离后退；水平雷达不提供可靠的桌沿防跌落检测。底盘位移和转角按速度/时间估算。抓取自动抬起确认仍有不确定情况，须区分已闭爪与已验证持物。

## 代码结构

- `impo_devices/landerpi*.py`：车端 IMPO、路由及语音适配。
- `deploy/landerpi/`：ROS 运动、抓取几何、雷达检查、地图计算及服务配置。
- `config/manifests/landerpi-camera.json`：产品指令与 Agent 使用规则；其中产品 ID 是现有部署的标识，新产品需自行替换。
- `config/landerpi/tabletop-home.json`：3.6 × 1.2 米桌面的示例语义地图，须按现场校准。
- `tests/`：离线回归，不执行实物运动。
- `vendor/impo_gadget_sdk/`：当前运行依赖的 SDK 源码，保留上游来源及许可。通用共享模块沿用原文件名，部分名称带有 Reachy/Motutu。

## 运行环境

IMPO 适配器在树莓派主机运行；运动程序在已有 MentorPi ROS 2 Humble 容器中运行。Python 3.11/3.12 适合现有语音实现；其中 `audioop` 在 Python 3.13 已移除。

主机基础依赖见 `requirements-landerpi.txt`；还需要 NumPy、ALSA 工具和语音所用依赖。ROS 侧依赖设备镜像的 rclpy、消息包、kinematics，以及 OpenCV、NumPy、SciPy、PyYAML、websocket-client。可选的本地识别需要 sherpa-onnx/Vosk 及对应模型；模型权重未包含。

服务模板见 `deploy/landerpi-impo.service` 和 `deploy/landerpi/landerpi-motion.service`。部署前核对用户名、容器、SDK 路径、挂载路径及原厂动作组位置；运动服务通过 `IMPO_CLIENT_UID` 限制本地调用者。`init.d6a` 等原厂动作文件来自机器人镜像，未复制进本仓库。

配对凭据由设备本地配置提供。不要把 pairing、API Key、Wi-Fi 密码或运行状态提交到仓库。部署代码不应重新配对或覆盖现有凭据。

## 离线验证

在仓库根目录执行：

```sh
PYTHONPATH=vendor/impo_gadget_sdk/linux/src python3 -m unittest discover -s tests -p 'test_landerpi_*.py' -v
```

部分协议测试还需要 `requirements-impo.txt` 的依赖。实机动作应单独验收；离线测试、云端配置保存和 HTTP ACK 不等同实际设备动作成功。

本次源码导出的来源文件列在 `SOURCE_FILES.json`。设备凭据、现场照片、日志、模型和私有调试目录均未打包。当前未给自有代码新增开源许可证；第三方 SDK 按其目录内许可使用。
