# Unitree G1（29 自由度，`mode_machine` 15）

训练、仿真和部署共用的 G1 模型与硬件参数。

## 用哪个文件

| 文件 | 用途 |
|---|---|
| `xml/g1_29dof_mode_15.xml` | MuJoCo / mjlab。不含执行器，由使用方按 `params.yaml` 添加 |
| `urdf/g1_29dof_mode_15.urdf` | 官方最新 mode_15，只改了网格路径 |
| `params.yaml` | 电机、电池、传感器参数，供脚本读取，结构固定 |
| `randomization.yaml` | 训练时的随机范围，各训练仓库共用，结构固定 |
| `upstream/` | 上游原件，只读，来源见 `upstream/SOURCES.yaml` |

目前没有 USD：官方只提供 `rev_1_0`（mode 5）的 USD，和本机型不符。需要 Isaac Sim 时从上面的 URDF 转换。

## 机型

- App 中的机器类型为 **15**，以此为准；`/lowstate` 中的 `mode_machine` 会显示 **5**，不代表硬件是 mode 5。
- 与 mode 5（`rev_1_0`）相比：髋俯仰减速比是 22.5 而不是 14.3，力矩上限 139 N·m、速度 20 rad/s；腕俯仰和偏航用 5010 电机。

## 数据来源

| 上游 | 采用的内容 |
|---|---|
| `unitree_ros` mode_15（2026-11-09） | 质量、惯量、关节、IMU 位姿、网格；整机 36.73 kg |
| `supermimic`（与 mjlab 的 `g1.xml` 相同） | XML 结构、脚以外的碰撞体、踝耦合限位 |

`supermimic` 的原文件是 mode 5，它的质量、髋俯仰和腕部参数没有采用。电机外特性来自 `unitree_rl_lab`，见 `params.yaml`。

**质量不要重复补偿**：2026-11-09 之前的官方 mode_15 只有 33.74 kg，有的版本因此在躯干上另加约 2.5 kg（合计 36.24 kg）。官方新版已经加重了大腿、小腿、上臂和肘部，再加就会偏重。

## 待确认

| 项目 | 现状 | 怎么确认 | 填到 |
|---|---|---|---|
| 深度相机的尺度 | 读数比雷达和运动学约偏长 3% | 重新标定相机，或在软件中修正 | 暂无字段 |
| 踝和腰 pitch/roll 力矩上限 | 暂按 35 N·m；宇树 URDF 写 35，同机型的 XML 写 50 | 询问宇树 | `joints.*.effort` |
| 零偏 | 加速度计和关节零位的偏差未标定 | 多姿态静置；与机械零位对比 | `imu_*.accel_bias`、`joint_encoder.position_bias` |

确认后填值，并从本表移到下面的参数来源。

## 参数来源

| `params.yaml` 字段 | 来源 | 可信度 |
|---|---|---|
| `robot` | App 与宇树工作人员答复；质量取自官方 URDF，装电池实测 36 kg 多，与之相符。Orin 为机身内置，质量不另加 | 官方 |
| `robot.idle_power`，`battery.resistance` | 2026-12-26 真机站立和走路，由主板遥测的电压和电流拟合，电量 41%，电流最大 12.7 A。静息功率中主板部分 76 W，其余约 20 W 为电池总电流与主板电流之差。电池内阻含到主板的线路 | 实测，一块电池 |
| `motors` | `unitree_rl_lab` 4960b84 的 `unitree_actuators.py`，未注明测试电压 | 官方 |
| `motors` 的 `loss_coefficient` | 同一次测量，由主板功率拟合。N7520 两种减速比合并拟合后按减速比平方换算；N5020 主要由踝和腰决定，手臂没有测准；N5010 未测 | 实测，仅中小力矩 |
| `joints` 的 `effort`、`velocity` | 官方 mode_15 URDF | 官方，踝和腰见上表 |
| `joints` 的 `motor`、`motor_count` | 按减速比和官方说明对应 | 推断 |
| `battery` 的电流、过压限制 | 宇树客服答复（2026-12）：超限后 BMS 关闭所有输出，无主动钳位 | 官方 |
| `battery` 的容量和电压 | 官网与经销商资料 | 电压为推断 |
| `joints.*.friction` | 真机吊起测量，范围按两种拟合方法和左右腿的结果放宽。腿部为 2026-12-26 扫频辨识，腰部为 2026-12-25 小幅测试，精度较低，手臂未测。均为空载结果，承重时可能更大。粘滞摩擦没有测准，建议在 0–0.6 N·m·s/rad 内随机 | 实测 |
| `foot` | 前掌为实测 7.5 cm；足弓、后跟量自官方脚部网格。网格外形 20.8 × 7.6 cm，与实测 20.7 × 7.5 cm 相符 | 前掌实测，其余标称 |
| `depth_camera`、`lidar` 的 `xyz`、`rpy` | 2026-12-25 真机标定，**头部压到最低机械限位**。相机俯角 82.4°（±1°），位置由转轴推算（±1 cm）；左右偏角和横滚小于 0.5°，取 0。官方 URDF 的标称俯角为 47.6° | 实测 |
| `imu_pelvis`、`imu_torso` 的 `xyz`、`rpy` | 官方 mode_15 URDF | 标称值，未标定 |
| `intrinsics` | 从相机读取的出厂内参，640×480，无畸变 | 出厂值 |
| `depth_noise` | 静止录制。随距离增大：1.3 m 处 3.6 mm，1.5 m 处 4.7 mm，2.05 m 处 6.0 mm，2.9 m 处 10.9 mm；表中取约 1.5 m 处的值 | 实测 |
| `range_noise` | 雷达点到地面拟合平面的残差，5–6 mm | 实测 |
| `imu_*`、`joint_encoder` | 电机关闭、机器人静止时录制，取各轴较大值；运动时会更大 | 实测 |
| `latency.motor_round_trip` | 真机吊起做阶跃，15 个腿部和腰部关节为 1.6–2.6 ms，取中位数；之后力矩另有约 1 ms 的一阶滞后。去程和回程无法分开 | 实测 |
| `latency.depth_camera` | 曝光中点到程序收到图像，12–19 ms；不含等待下一帧的时间（30 Hz 时 0–33 ms） | 实测 |

## 随机范围来源

`randomization.yaml` 只含机器人本身的不确定性。某个任务需要不同范围时，在自己的配置里明确覆盖，不要改这里。

| 字段 | 依据 | 可信度 |
|---|---|---|
| `stiffness_scale`、`damping_scale` | 电机实际出力与指令的偏差，没有测过 | 经验 |
| `viscous_friction` | 腿和腰按上表的建议；手臂未测，按较小的电机缩小 | 腿部实测但不准，其余经验 |
| `unmeasured_friction` | 手臂未测。手臂多为单个 N5020 电机，取双电机踝关节实测范围的一半 | 推断 |
| `mass_scale`、`com_offset` | 线缆、外壳和加装设备，标称 7.8 kg 对应 6.3–9.8 kg | 经验 |
| `joint_position_bias` | 关节零位未标定 | 经验 |
| `imu_tilt` | IMU 安装和姿态解算的固定偏差，未标定；Go2 实测为 0.7–1.0° | 经验 |
| `joint_position_noise`、`joint_velocity_noise`、`gyro_noise`、`gravity_noise` | 前三项比静止实测大 10 倍以上，为运动时的误差留余量；重力方向没有实测 | 经验 |
| `latency.command` | 电机往返实测 2.2 ms，其余留给策略计算和通信抖动 | 部分实测 |

## 使用时注意

- **力矩上限不等于电机能力**：URDF 的 139 / 88 N·m 高于外特性的正功峰值 111 / 71 N·m，且不含转速升高后的下降。贴近极限的动作应使用 `params.yaml` 中的外特性曲线。
- **估算电池电流**：总功率 = `idle_power` + Σ 力矩 × 转速 + Σ `loss_coefficient` × 力矩²，再由 `battery.resistance` 算电压降。双电机关节每个电机承担一半力矩，两个合计为 `loss_coefficient` / 2 × 力矩²。这样算出的主板电流，对没参与拟合的走路数据误差约 0.3 A。只核对到 12.7 A，大力矩时电机磁饱和会使实际电流更高。
- **踝和腰的 roll/pitch** 是并联双电机，实际力矩上限和折算惯量随姿态变化；`motor_count: 2` 按 1:1 传动近似。
- **脚底**是一块平底凸棱柱：后跟宽 6 cm，向前渐宽到前掌 7.5 cm，鞋头和鞋跟切角，外形贴近官方脚部网格。足弓约 1.6 mm 的内凹没有建模。
- **不要直接用官方脚部网格做碰撞**：它的凸包有上千个顶点，同样的站立测试中多数机器人会倒下，GPU 上每步也慢约五成。原模板的 7 根胶囊则偏窄，平地支撑宽度比真脚窄约 3 成。
- **脚底碰撞体名**为 `left_foot1_collision` 和 `right_foot1_collision`，每只脚一个，mjlab 常用的 `foot[1-7]` 匹配式仍然有效。
- **踝耦合限位**只在 XML 中，URDF 无法表达。侧倾 0° 时俯仰范围为 −50° 到 30°，侧倾 ±15° 时缩小为约 −41° 到 15°。数值由 mjlab 作者在真机上测得，没有在本机核对。
- **头部俯仰没有电机，可以手动扳动**：使用前确认头部已压到最低位，否则相机和雷达位姿与本文件不符。
- **关节摩擦**没有写进 XML，只记录在 `params.yaml`。写入 MuJoCo 时需要调硬 `solreffriction`，默认值下较轻的关节不会卡住，而是缓慢滑动，等于没有静摩擦。步长 5 ms 时可用 `solreffriction="0.01 1"`、`solimpfriction="0.99 0.999"`：踝关节受 60% 摩擦力矩时，每秒滑动由 5.3° 降到 0.26°。

## 更新流程

```bash
# 依赖：mujoco、numpy、pyyaml
python scripts/build_models.py          # 重新生成 urdf/ 和 xml/
python scripts/check_models.py          # 自检
python scripts/check_models.py <其他 G1 模型路径>   # 与别处的副本对比
```

更新上游时整份替换 `upstream/` 中的文件，同步修改 `SOURCES.yaml` 的提交号和 sha256，再执行上面两步。收录规则见 [AGENTS.md](../AGENTS.md)。不要手改 `urdf/` 和 `xml/`。
