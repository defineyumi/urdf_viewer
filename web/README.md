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

开发服务器通过 `vite.config.js` 的中间件直接对外提供 `../robots/`（不复制 250MB 资源）。
需要生成可独立部署的 `dist/` 时：

```bash
VITE_COPY_ROBOTS=1 npm run build   # 把 builtin-robots.json 列出的机器人复制进 dist/robots/
```

部署到公网时把 `web/dist/` 作为静态站点托管即可；内置机器人数据来自
`builtin-robots.json`，也可直接拖拽本地的 URDF 文件夹使用。

## 工作流

1. 点击顶部工具栏「工程计算」打开面板。
2. 在面板顶部选择内置机器人（默认 Lite3）点「加载内置机器人」，或直接把含
   `.urdf` 与网格文件的文件夹拖入窗口。
3. 模型加载后会自动套用该机型的预设站姿，并自动从 URDF
   填充整机质量、L1/L2/L3、足端半径与当前站高。
4. 在「电机 / 整机 / 整定 / 协议参数」里填厂家参数或整机要求；未知项留空即表示
   未提供，相关核验会跳过而不是用默认值顶替。支持预设载入、清空模组参数、
   JSON 导入/导出（兼容 `../configs/module_default.json`），状态自动存入 localStorage。

### 工程计算面板的四个子页

#### 1) 姿态与高度

- **实时读数**：当前 3D 姿态下 root 离地高度、每足端接触点坐标与离地间隙、
  可达站立高度范围（按 URDF 关节限位扫描，足端位于髋正下方 ±5cm 内）。
- **反算姿态**：输入目标机身高度 H、足端水平偏移 xf、台阶高度 h_step、越台余量 c，
  以及每个足端的地面高度（如前腿踩 20cm 台阶时只填 FL/FR 的地面高度 0.2），
  点「求解并应用到 3D」。
  - 矢状面 2R 解析逆解（HipY + Knee，接触点 = 踝点竖直向下减足端半径）；
    非标准结构或无解析解时自动回退到阻尼最小二乘数值逆解。
  - 显示残差、求解方式、是否在硬限位内、相对软限位（`soft_dof_pos_limit`）的余量。
  - 输出 `default_joint_angles`、`init_state.pos[2]`、`base_height_target_normal`、
    `clearance_height_target = -(H - h_step - c)` 片段，可一键复制。
- 「套用预设站姿」恢复各机型默认站立姿态。

#### 2) PD 与训练配置

- 按关节组（髋滚转 / 髋俯仰 / 膝 / 轮）输入目标带宽 `f_n`（留空则使用「整定目标」
  里的实测带宽）；按当前 3D 姿态从 URDF 计算 `J_load`，配合模组 `J_rotor·N²` 得到
  `J_total`，按
  `Kp = J_total·(2πf_n)²`、`Kd = 2ζ·J_total·(2πf_n)` 计算增益。
- `action_scale` 支持三种模式：
  - 手动（沿用经验值，默认 0.25 / 髋滚转 0.125）
  - 按关节行程：`(q_upper - q_lower)/2 / 动作范围`
  - 按力矩饱和：`tau_limit / (kp·动作范围)`
  并展示「每单位 action 力矩 = kp·action_scale」与「饱和误差 = tau_limit/kp」。
- 域随机化：`kp_range`/`kd_range`（按容差 ±10%）、`motor_strength_range` 等。
- 软限位与奖励基准：`soft_dof_pos_limit`、`soft_torque_limit`、`base_height_target_normal`、
  `clearance_height_target`、`clip_actions`、`decimation`。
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

- 参数完整性、关节/轮参数自洽性（Ke/Kt 理论值与标称/
  额定/峰值对比、按减速器类型的隐含传动效率区间、P=T·ω、T-n 拐点、额定效率）、
  电压限速、折算惯量、巡航保持扭矩、台阶越障、斜坡牵引、最高车速、髋滚转扭矩。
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
│   ├── rlConfig.js        # 新增：训练/部署配置（姿态、kp/kd、action_scale、DR、软限位）
│   ├── sizing.js          # 新增：性能要求 → 电机需求规格、减速比区间、转子惯量上限
│   ├── builtinRobots.js   # 内置机器人从 ../robots 拉取 URDF + 网格
│   ├── standingPoses.js   # 各机型默认站姿
│   └── ui/
│       ├── EngineeringPanel.js  # 工程计算面板（四个子页 + 参数编辑）
│       └── engineering.css
├── tests/engineering/     # 工程计算单测
├── builtin-robots.json    # 内置机型清单（路径相对 ../robots）
├── run.sh                 # 本地启动脚本
└── UPSTREAM.md            # 上游来源与提交记录
```

与上游 Robot Viewer 的关系：上游查看器代码基本保持原样，主要新增位于
`src/engineering/`（工程计算核心与面板 UI）、`builtin-robots.json`、`run.sh` 以及
`src/main.js` / `index.html` 等处的少量挂接点，详见 `UPSTREAM.md`。
