# Unitree G1（29 自由度，`mode_machine` 15）

训练、仿真和部署共用的 G1 模型与硬件参数。

## 用哪个文件

| 文件 | 用途 |
|---|---|
| `xml/g1_29dof_mode_15.xml` | MuJoCo / mjlab。不含执行器，由使用方按 `params.yaml` 添加 |
| `urdf/g1_29dof_mode_15.urdf` | 官方最新 mode_15，只改了网格路径 |
| `params.yaml` | 电机、电池、传感器参数，供脚本读取，结构固定 |
| `upstream/` | 上游原件，只读，来源见 `upstream/SOURCES.yaml` |

目前没有 USD：官方只提供 `rev_1_0`（mode 5）的 USD，和本机型不符。需要 Isaac Sim 时从上面的 URDF 转换。

## 机型

- App 中的机器类型为 **15**，以此为准；`/lowstate` 中的 `mode_machine` 会显示 **5**，不代表硬件是 mode 5。
- 与 mode 5（`rev_1_0`）相比：髋俯仰减速比是 22.5 而不是 14.3，力矩上限 139 N·m、速度 20 rad/s；腕俯仰和偏航用 5010 电机。

## 数据来源

| 上游 | 采用的内容 |
|---|---|
| `unitree_ros` mode_15（2026-11-09） | 质量、惯量、关节、传感器位姿、网格；整机 36.73 kg |
| `supermimic`（与 mjlab 的 `g1.xml` 相同） | XML 结构、脚以外的碰撞体、踝耦合限位 |

`supermimic` 的原文件是 mode 5，它的质量、髋俯仰和腕部参数没有采用。电机外特性来自 `unitree_rl_lab`，见 `params.yaml`。

**质量不要重复补偿**：2026-11-09 之前的官方 mode_15 只有 33.74 kg，有的版本因此在躯干上另加约 2.5 kg（合计 36.24 kg）。官方新版已经加重了大腿、小腿、上臂和肘部，再加就会偏重。

## 待确认

| 项目 | 现状 | 怎么确认 | 填到 |
|---|---|---|---|
| 深度相机 | 安装位姿为标称值，内参、噪声、延迟未知 | 读取内参，标定外参，录静止深度图 | `sensors.depth_camera`、`latency.depth_camera` |
| 踝和腰 pitch/roll 力矩上限 | 暂按 35 N·m；宇树 URDF 写 35，同机型的 XML 写 50 | 询问宇树 | `joints.*.effort` |
| 控制与反馈延迟 | 未知 | 真机吊起，做小幅阶跃测试 | `latency.command`、`latency.joint_state` |

确认后填值，并从本表移到下面的参数来源。

## 参数来源

| `params.yaml` 字段 | 来源 | 可信度 |
|---|---|---|
| `robot` | App 与宇树工作人员答复；质量取自官方 URDF，装电池实测 36 kg 多，与之相符。Orin 为机身内置，质量不另加 | 官方 |
| `motors` | `unitree_rl_lab` 4960b84 的 `unitree_actuators.py`，未注明测试电压 | 官方 |
| `joints` 的 `effort`、`velocity` | 官方 mode_15 URDF | 官方，踝和腰见上表 |
| `joints` 的 `motor`、`motor_count` | 按减速比和官方说明对应 | 推断 |
| `battery` 的电流、过压限制 | 宇树客服答复（2026-12）：超限后 BMS 关闭所有输出，无主动钳位 | 官方 |
| `battery` 的容量和电压 | 官网与经销商资料 | 电压为推断 |
| `foot` | 前掌为实测 7.5 cm；足弓、后跟量自官方脚部网格。网格外形 20.8 × 7.6 cm，与实测 20.7 × 7.5 cm 相符 | 前掌实测，其余标称 |
| `sensors` 的 `xyz`、`rpy` | 官方 mode_15 URDF | 标称值，未标定 |

## 使用时注意

- **力矩上限不等于电机能力**：URDF 的 139 / 88 N·m 高于外特性的正功峰值 111 / 71 N·m，且不含转速升高后的下降。贴近极限的动作应使用 `params.yaml` 中的外特性曲线。
- **踝和腰的 roll/pitch** 是并联双电机，实际力矩上限和折算惯量随姿态变化；`motor_count: 2` 按 1:1 传动近似。
- **脚底**是一块平底凸棱柱：后跟宽 6 cm，向前渐宽到前掌 7.5 cm，鞋头和鞋跟切角，外形贴近官方脚部网格。足弓约 1.6 mm 的内凹没有建模。
- **不要直接用官方脚部网格做碰撞**：它的凸包有上千个顶点，同样的站立测试中多数机器人会倒下，GPU 上每步也慢约五成。原模板的 7 根胶囊则偏窄，平地支撑宽度比真脚窄约 3 成。
- **脚底碰撞体名**为 `left_foot1_collision` 和 `right_foot1_collision`，每只脚一个，mjlab 常用的 `foot[1-7]` 匹配式仍然有效。
- **踝耦合限位**只在 XML 中，URDF 无法表达。侧倾 0° 时俯仰范围为 −50° 到 30°，侧倾 ±15° 时缩小为约 −41° 到 15°。数值由 mjlab 作者在真机上测得，没有在本机核对。
- **关节摩擦**没有写进 XML，只记录在 `params.yaml`。

## 更新流程

```bash
# 依赖：mujoco、numpy、pyyaml
python scripts/build_models.py          # 重新生成 urdf/ 和 xml/
python scripts/check_models.py          # 自检
python scripts/check_models.py <其他 G1 模型路径>   # 与别处的副本对比
```

更新上游时整份替换 `upstream/` 中的文件，同步修改 `SOURCES.yaml` 的提交号和 sha256，再执行上面两步。收录规则见 [AGENTS.md](../AGENTS.md)。不要手改 `urdf/` 和 `xml/`。
