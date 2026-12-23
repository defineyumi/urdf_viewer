# urdf_viewer

机器人 URDF 网页端查看器 + 工程计算平台。纯前端静态站点（Three.js + Vite），
基于 [fan-ziqi/robot_viewer](https://github.com/fan-ziqi/robot_viewer) v1.5.0（Apache-2.0）改造而来，
在浏览器内完成 URDF/Xacro/MJCF/USD 查看、关节拖拽、测量、动画编辑、MuJoCo 仿真与工程计算，
不依赖 PyBullet / PyQt5，也不需要后端服务。

> 本仓库由 [defineyumi](https://github.com/defineyumi) 维护；
> 上游项目与署名见 [`web/UPSTREAM.md`](web/UPSTREAM.md) 和 [`web/LICENSE`](web/LICENSE)。

## 快速开始

需要 Node.js ≥ 18。

```bash
cd web
./run.sh              # 首次自动 npm install，启动 http://127.0.0.1:3000
./run.sh --open       # 同时打开浏览器
./run.sh test         # 单元测试（node --test）
./run.sh build        # 构建到 web/dist
./run.sh preview      # 预览生产构建
```

部署到公网时把 `web/dist/` 作为静态站点托管即可。机器人模型不随仓库分发，
使用时把含 `.urdf` 与网格文件的文件夹（或 URDF 文件）直接拖进页面即可加载。

## 功能

- 保留上游 Robot Viewer 的全部查看功能：URDF / Xacro / MJCF / USD 查看、关节拖拽、
  测量、动画编辑、MuJoCo 仿真、代码编辑器。
- 顶部工具栏「工程计算」面板（新增，全部在浏览器内计算）：
  1. **姿态与高度**：实时机身高度与可达站立高度；输入目标机身高度 H（可逐足设置台阶地面高度）
     自动反算 `HipY/Knee` 关节角并应用到 3D，输出 `base_height_target_normal` /
     `clearance_height_target`；关节面板支持单个 / 分组控制，并可在「复制」按钮复制
     `default_joint_angles` 等默认姿态片段
  2. **PD 与训练配置**：按 `J_total = J_rotor·N² + J_load(URDF 当前姿态)` 在 f_n / kp / kd 之间互相换算整定；
     `action_scale`（含动作噪声力矩与按参考力矩自动定 scale）、软限位、
     奖励基准、CANMIT 量化后的部署 kp/kd 整型与 `neutral_` 同步提示，一键生成配置片段
  3. **电机反推**：由整机质量/几何/台阶/斜坡/车速等性能要求反推关节侧与电机侧扭矩/转速/功率需求、
     减速比可行区间、转子惯量上限（反射惯量比 + 带宽/协议量程约束）与候选模组下的推荐 PD
  4. **校核报告**：参数完整性、关节/轮参数自洽性、折算惯量、巡航/台阶/斜坡/车速/髋滚转校核与
     整定检查；支持复制 / 导出 Markdown 报告
- 未知参数留空即跳过相关核验（不会被默认值顶替）；模型加载后自动从 URDF 填充整机质量、
  L1/L2/L3、足端半径与当前站高；URDF 无轮时自动隐藏轮模组相关设置与校核。

详细说明见 [`web/README.md`](web/README.md)。

## 目录结构

```
urdf_viewer/
├── web/                       # 网页应用（Three.js + Vite）
│   ├── src/
│   │   ├── engineering/       # 工程计算核心（URDF/运动学/惯量/校核/整定/电机反推）+ 面板 UI
│   │   ├── adapters/ ...      # 上游 Robot Viewer 代码
│   │   └── ...
│   ├── tests/                 # 上游测试 + tests/engineering 工程计算单测
│   ├── UPSTREAM.md            # 上游来源与提交
│   ├── LICENSE                # Apache-2.0
│   └── run.sh                 # 本地启动 / 构建 / 测试脚本
└── web/tests/fixtures/        # 工程计算单测用的 URDF 样例
```

## 测试

```bash
cd web
npm test
```

包含上游 76 项测试与 `tests/engineering/` 下新增的工程计算测试（Lite3 黄金数值、
校核结论计数、整定公式/量化、RL 片段与电机反推等）。
