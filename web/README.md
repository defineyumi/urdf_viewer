# urdf_viewer 网页版（工程计算平台）

纯前端的机器人 URDF 查看 + 工程计算工具，fork 自开源项目
[fan-ziqi/robot_viewer](https://github.com/fan-ziqi/robot_viewer) v1.5.0（Apache-2.0，
详见 `UPSTREAM.md` 与 `LICENSE`），由 [defineyumi](https://github.com/defineyumi) 维护。

在保留原查看器全部功能（URDF / Xacro / MJCF / USD 查看、关节拖拽、测量、动画编辑、
MuJoCo 仿真、代码编辑器）的基础上，新增「工程计算」面板，全部计算在浏览器内完成，
不需要任何后端服务。

## 快速开始

需要 Node.js ≥ 18（本地验证版本 v22）。

```bash
cd /home/cjl/urdf_viewer/web
./run.sh              # 首次自动 npm install，然后启动 http://127.0.0.1:3000
./run.sh --open       # 同时打开浏览器
./run.sh test         # 单元测试（node --test）
./run.sh build        # 生产构建到 web/dist
./run.sh preview      # 预览生产构建
```

部署到公网时把 `web/dist/` 作为静态站点托管即可。机器人模型不随仓库分发，
使用时把含 `.urdf` 与网格文件的文件夹（或 URDF 文件）直接拖进页面即可加载。

## 工作流

1. 把含 `.urdf` 与网格文件的文件夹（或 URDF 文件）拖入窗口。
2. 点击顶部工具栏「工程计算」打开面板。
3. 模型加载后会自动套用该机型的预设站姿，并自动从 URDF
   填充整机质量、L1/L2/L3、足端半径、当前站高，以及各关节组的关节侧峰值扭矩 `<limit effort>` 与
   最高角速度 `<limit velocity>`。手动改过参数后可点「从 URDF 自动填充」重新对齐。
   若 URDF 不含轮（joint/link 名中没有 wheel/tire），参数区、RL 页、反推页与校核报告会自动隐藏轮模组相关内容。
4. 在「电机 / 整机 / 整定 / 协议参数」里填厂家参数或整机要求；未知项留空即表示
   未提供，相关核验会跳过而不是用默认值顶替。状态自动存入 localStorage。

### 工程计算面板的四个子页

#### 1) 姿态与高度

- **实时读数**：当前 3D 姿态下 root 离地高度、每足端接触点坐标与离地间隙、
  可达站立高度范围（按 URDF 关节限位扫描，足端位于髋正下方 ±5cm 内）。
- **反算姿态**：输入目标机身高度 H、足端水平偏移 xf、台阶高度 h_step、越台余量 c，
  以及每个足端的地面高度（如前腿踩 20cm 台阶时只填 FL/FR 的地面高度 0.2），
  填入后自动求解并应用到 3D；右上角「套用预设站姿」恢复各机型默认站立姿态。
  - 矢状面 2R 解析逆解（HipY + Knee，接触点 = 踝点竖直向下减足端半径）；
    非标准结构或无解析解时自动回退到阻尼最小二乘数值逆解。
  - 同时显示 `base_height_target_normal` 与 `clearance_height_target = -(H - h_step - c)`，
    以及实时机身高度与可达站立高度。
- 关节面板支持「单个关节 / 分组控制」切换（分组 = 同一类关节同时联动，如 4 个膝关节一起动），
  标题栏「限位」旁的「复制」按钮可复制 `default_joint_angles`、`init_state.pos[2]`、
  `base_height_target_normal`、`clearance_height_target` 片段。

#### 2) PD 与训练配置

- 按关节组（髋滚转 / 髋俯仰 / 膝 / 轮）的 PD 表填写任一项，三项互相联动：
  - 填 `f_n`：`Kp = J_total·(2πf_n)²`、`Kd = 2ζ·J_total·(2πf_n)`；
  - 填 `kp`：`f_n = √(kp/J_total)/(2π)`、`Kd = 2ζ·√(kp·J_total)`；
  - 再填 `kd`：保留该 `kp`，并显示由 `kd/(2√(kp·J_total))` 得到的实际 ζ。
  其中 `J_total = J_rotor·N² + J_load(URDF 当前姿态)`，默认 ζ 取「整定」里的阻尼比。
- `action_scale` 可手填（默认 0.25 / 髋滚转 0.125，可配 `hip_reduction`、`clip_actions`），
  结果表展示「每单位 action 力矩 = kp·action_scale」「饱和误差 = tau_limit/kp」，
  并给出 **1σ 动作噪声力矩 = kp·action_scale·探索噪声 std** 与**建议 action_scale = 参考每 action 力矩 / kp**
  （参考值默认 7.5 N·m，对应官方 kp=30×0.25）。勾选「按参考力矩自动定 action_scale」时，
  各组 `action_scale` 直接取建议值（如 kp=40/45/55 → 0.1875/0.1667/0.1364），使 PD 提高后
  动作→力矩增益与噪声放大与原配置可比；1σ 噪声力矩超过该组峰值扭矩时会给出警告。
  饱和误差与速度上限优先采用 URDF 中各关节组的 `effort` / `velocity`（无则回退到参数区模组值）。
- 若参数区未填「减速比」或「转子惯量」，`J_total` 仅按 URDF 连杆惯量 `J_load` 计算（相当于
  `armature = 0`，与 Lite3 官方训练配置一致）；填入后自动加上 `J_rotor·N²`。
- 软限位与奖励基准：`soft_dof_pos_limit`、`soft_torque_limit`、`base_height_target_normal`、
  `clearance_height_target`、`decimation`。
- 生成可复制的训练配置片段，以及部署侧参考（CANMIT 协议量化后的 kp/kd 整型、
  LSB、超量程提示，以及 `neutral_` 必须与训练 `default_joint_angles` 一致的提醒）。
- 超出协议量程、未指定带宽、姿态不可达等问题会列在结果下方。

#### 3) 电机反推

输入整机质量/几何/性能要求（在参数区）与安全系数、反射惯量比上限 α、关节峰值
角速度需求、推荐 PD 带宽与阻尼比，反推：

- 关节侧需求：巡航保持扭矩 `Mg/4·arm(H)`、髋滚转 `Mg/4·L1`、台阶包络
  `Mg/3·arm(L_start)·dyn`、连续/峰值扭矩、峰值功率、电机侧转速需求；
- 轮侧需求：斜坡牵引 `(Mg·sinθ)/4·r`、峰值扭矩、轮角速度 `v/r`；
- 减速比可行区间：`N_min = τ_pk_req/(τ_pk_m·η)`，`N_max = n_m_max_eff / n_req`
  （`n_m_max_eff` 含母线电压/Ke 限速，η 取减速器类型合理区间中值）；
- 转子惯量上限：反射惯量比约束 `J_rotor ≤ α·J_load/N²`，以及带宽 + 协议量程约束
  `J_total ≤ min(Kp_range/ω², Kd_range/(2ζω))` 反推；
- 候选模组下按所选带宽给出推荐 Kp/Kd 与协议整型值。

每项给「需求 / 候选可提供 / 占比 / 余量 / 结论」，结论规则与校核一致
（占比 ≤80% 通过，≤100% 警告，>100% 不通过）。

#### 4) 校核报告

- 参数完整性、关节/轮隐含传动效率区间（按减速器类型判定）、电压限速、
  折算惯量、巡航保持扭矩、台阶越障、斜坡牵引、最高车速、髋滚转扭矩。
- 参数区只保留计算真正需要的字段：
  - 关节模组：减速比、转子惯量、连续/峰值扭矩、峰值扭矩(电机)、最高转速、母线电压、Ke、峰值功率、减速器类型
  - 轮模组：减速比、转子惯量、连续/峰值扭矩、峰值扭矩(电机)、最高转速、母线电压、Ke、减速器类型
  - 整机与性能：整机质量、负载质量、最高车速、台阶高度、斜坡角度、接触点数、动态系数（几何/站高由 URDF 自动填充）
  - 整定：阻尼比 ζ；协议：kp/kd 位宽与量程、速度量程
- 输出结论、通过/警告/不通过/跳过计数、核验覆盖率、待补参数清单、整定检查
  与训练配置片段；可复制或导出完整 Markdown 报告（含整定、电机反推与 RL 片段）。

## 测试

```bash
cd /home/cjl/urdf_viewer/web
npm test
```

- `tests/animation/`、`tests/mjcf/`：上游原有 76 项测试。
- `tests/engineering/`：新增工程计算测试，覆盖：
  - Lite3 黄金数值：默认站高 0.307733 m、H=0.35 → `(-0.662648, 1.28824)`、
    `I_knee = 0.004057`、平地抬脚/台阶姿态、软限位；
  - `checker` 默认预设的结论计数（10 pass / 7 warn / 0 fail / 25 info / 2 skip）；
  - `tuner` 公式、量化、扫参表与整定跳过语义；
  - `rlConfig` 片段与 `action_scale` 推导；`sizing` 需求/减速比区间/转子惯量上限。

## 代码结构

```
web/
├── src/engineering/
│   ├── math3.js           # 最小 3D 数学工具
│   ├── urdfModel.js       # 纯 JS URDF 解析（link/惯量/碰撞几何/joint/限位）
│   ├── kinematics.js      # FK、足端接触点、机身高度、2R 逆解 + 数值回退、软限位
│   ├── inertia.js         # 随姿态计算各关节 J_load
│   ├── motorSpec.js       # 数据模型、未知=null、JSON 读写
│   ├── geometry.js        # 平面腿部几何公式
│   ├── checker.js         # 自洽性与性能校核、Markdown 报告
│   ├── tuner.js           # 整定、扫参、CANMIT 量化、整定检查
│   ├── rlConfig.js        # 训练/部署配置（姿态、kp/kd、action_scale、软限位）
│   ├── sizing.js          # 新增：性能要求 → 电机需求规格、减速比区间、转子惯量上限
│   ├── standingPoses.js   # 各机型默认站姿
│   └── ui/
│       ├── EngineeringPanel.js  # 工程计算面板（四个子页 + 参数编辑）
│       └── engineering.css
├── tests/engineering/     # 工程计算单测（fixtures/engineering 下含测试用 URDF）
├── run.sh                 # 本地启动脚本
└── UPSTREAM.md            # 上游来源与提交记录
```

与上游 Robot Viewer 的关系：上游查看器代码基本保持原样，主要新增位于
`src/engineering/`（工程计算核心与面板 UI）、`run.sh` 以及
`src/main.js` / `index.html` 等处的少量挂接点，详见 `UPSTREAM.md`。
