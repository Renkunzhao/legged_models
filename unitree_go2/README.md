# Unitree Go2 EDU

训练、仿真和部署共用的 Go2 模型与硬件参数。

## 用哪个文件

| 文件 | 用途 |
|---|---|
| `xml/go2.xml` | MuJoCo / mjlab。不含执行器和关节摩擦，由使用方按 `params.yaml` 添加 |
| `urdf/go2.urdf` | Pinocchio、Isaac Gym 等。由官方 URDF 生成 |
| `usd/go2.usd` | Isaac Sim。质量与上面两份一致，但髋限位仍是官方 URDF 的 ±60° |
| `params.yaml` | 电机、电池、传感器参数，供脚本读取，结构固定 |
| `upstream/` | 上游原件，只读，来源见 `upstream/SOURCES.yaml` |

外观网格：URDF 用 `dae/`，XML 用 `meshes/`。

## 数据来源

| 上游 | 采用的内容 |
|---|---|
| `unitree_ros`（2025-06-19） | 质量、惯量、关节、传感器位姿；整机 16.087 kg |
| `unitree_mujoco`（2024-04-29） | XML 结构、外观、碰撞体；**质量不采用** |

## 腿部质量：不要用其他 Go2 MJCF 的数值

小腿加脚应为 **0.194 kg**（小腿 0.154，脚 0.04）。常见的错误有两种：

1. **0.241 kg**：官方 `unitree_mujoco` 和 MuJoCo Menagerie 都是这个值。官方 URDF 有两个只有碰撞体、没写质量的连杆（`calflower`、`calflower1`），MuJoCo 导入时按水的密度给它们补了质量，每条腿多 0.047 kg。
2. **0.301 kg**：在上面的基础上，又另加了一个 0.06 kg 的脚。

`urdf/go2.urdf` 给这两个连杆写明了零质量，所以用 MuJoCo 直接加载也不会再出错。

真机数据支持 0.194 kg。取 2026-12-19 的 15 局三周侧翻，用腾空段的关节运动推算电机力矩和机身角加速度，再和实测比较。斜率为 1 表示模型准确：

| 实测 ÷ 模型预测 | 0.301 kg | 0.194 kg |
|---|---:|---:|
| 髋力矩 | 0.92 | 1.04 |
| 大腿力矩 | 0.82 | 1.00 |
| 小腿力矩 | 0.69 | 0.90 |
| 机身横滚角加速度（陀螺仪） | 0.88 | 0.97 |
| 机身俯仰角加速度（陀螺仪） | 0.90 | 0.99 |

两份模型的躯干相同，都没有计入扩展坞。

## 待确认

| 项目 | 现状 | 怎么确认 | 填到 |
|---|---|---|---|
| 关节摩擦和阻尼 | 估计值，没有真机辨识记录 | 真机吊起，做小幅扫频 | `motors.*.friction_*` |
| 转子折算惯量 | 由官方转子惯量和减速比算出 | 同上 | `motors.*.armature` |
| 关节损耗 | 两套：`drive_efficiency` 是 0.77，所有关节共用，由蹬床段受力反推；`measured.joint_loss` 分关节，来源见下表，和真机更接近 | 电机台架 | `drive_efficiency`、`measured.joint_loss` |
| 传感器噪声、反馈延迟 | 未整理 | 静止和小幅阶跃录包 | `sensors.*`、`latency.joint_state` |

## 参数来源

| `params.yaml` 字段 | 来源 | 可信度 |
|---|---|---|
| `robot.mass`，`joints` 的 `effort`、`velocity` | 官方 URDF | 官方 |
| `robot.mass_measured` | 2026-12-25 电子秤，读数 16.1543–16.1580 kg，含少量加装件（见 `params.yaml`）；比官方模型多 0.07 kg | 实测 |
| `robot.com_measured` | 真机前后空翻和侧翻的腾空段加速度计反推。与官方模型相比，前后差 0 ± 3 mm，左右差 ±1.5 mm，高 4 mm | 实测，假定 IMU 在标称位置 |
| `joints.hip.position_limit` | 官方规格 ±48°；URDF 写的是 ±60° | 官方，真机最大到过约 ±51° |
| `motors` 的力矩和转速 | GO-M8010-6 手册的 24 V 实测曲线换算到 28.8 V | 换算 |
| `motors` 的 `armature` | 官方 URDF 的转子惯量 × 减速比² | 计算 |
| `motors` 的 `torque_constant` | 手册换算，与真机电功率相差 3–8% | 换算 |
| `motors` 的 `resistance` | 真机堵转和静止录包拟合 | 实测 |
| `measured.joint_loss` | 2026-12-16 至 12-26 的真机蹬网录包。机身和关节共 18 个方程，四只脚的力只有 12 个未知数，所以能直接解出关节真正得到的力矩，不需要床的模型 | 拟合，没有台架核对。换用整机仿真一起拟合时，小腿的 `fade` 是 0.20–0.43、`brake` 是 0.15–0.34，髋的 `fade` 是 0.05–0.13，其余相差不超过 0.06，小腿的 `drive` 除外（0.85–1.01） |
| `battery` 的 `voltage_full`、`resistance`，`robot.idle_power` | 真机录包 | 实测 |
| `battery` 的电流、过压限制 | 宇树答复与真机录包，单体未做破坏性测试 | 部分核对 |
| `latency.command` | 真机录包，12 个电机为 3.3–4.5 ms | 实测 |
| `sensors` 的位姿 | 官方 URDF | 标称值，未标定 |
| `sensors.imu` 的量程 | 真机录包中的削顶值 | 实测 |

## 使用时注意

- **转速随供电电压变化**：空载转速与电压成正比；堵转力矩 `torque_drive / (1 − speed_full_torque / speed_no_load)` 也与电压成正比，峰值力矩不变，由此可得任意电压下的 `speed_full_torque`。
- **宇树 `unitree_rl_lab` 的 Go2 曲线更保守**（20.2 N·m，13.5 rad/s 起下降，30 rad/s 到零），未注明测试电压。真机小腿在 18.9 rad/s 仍有约 10 N·m，超过该曲线折算到小腿的空载转速，所以没有采用。
- **转子**：质量已并入所在连杆；绕自身轴的折算惯量单独写在 `armature`，两者不重复。
- **脚是独立刚体** `*_foot`。随机化腿部质量时要包含它。
- **碰撞体**都以 `_collision` 结尾。官方左前小腿的碰撞体比其余三条腿细 1 mm，这里改成一致，保证左右对称。
- **接触参数**（摩擦、`solref`、摩擦锥）沿用官方 XML，属于场景设置，由使用方决定。
- **根连杆**在 XML 中叫 `base_link`，在 URDF 中叫 `base`，沿用各自上游的命名。

## 更新流程

```bash
# 依赖：mujoco、numpy、pyyaml
python scripts/build_models.py          # 重新生成 urdf/ 和 xml/
python scripts/check_models.py          # 自检
python scripts/check_models.py <其他 Go2 模型路径>   # 与别处的副本对比
```

更新上游时整份替换 `upstream/` 中的文件，同步修改 `SOURCES.yaml` 的提交号和 sha256，再执行上面两步。收录规则见 [AGENTS.md](../AGENTS.md)。不要手改 `urdf/` 和 `xml/`。
