# Print & Grab 共享 3D 打印间的无人值守取件与分拣站

> **HackFlows S1 · 团队「你说得队」**  
> 打印完成后自动取件、识别归属、分拣进对应用户的取件盒，让打印机 24 小时连续运转，用户随时整盒取走。

---

## 为什么做 Print & Grab？（用户痛点）

在高校创客空间、硬件实验室和公司的共享打印间，3D 打印机本身已经足够成熟，但**打印完成之后**的环节依然高度依赖人工：

- **打完没人取，机器白白空等**：晚上或周末一件小模型打完后，热床一直被占着，下一单无法启动。
- **多人零件混放，容易拿错丢失**：热床清空后零件堆在桌边，小件外观看不出是谁的，经常错拿或遗失。
- **现有自动清板器只管“推下去”**：市面上的自动清板/换板方案（如推板机构、自动换板器）会把所有零件统统推入同一个料箱，无法区分归属，且每台打印机都需要单独改装。

---

## 核心产品亮点

1. **一臂多机，零改装接入**  
   机械臂部署在打印工位旁，无需对现有打印机做任何机械改装，不影响原厂保修，扩展工位只需重新标定工作区。
2. **多人拼板，自动按归属分拣到盒**  
   不同用户的零件可以拼在同一块板上打印；完成后系统自动识别每个工件并按规则投放到对应用户的专属取件盒，用户直接把自己的盒子拿走即可。
3. **免贴标签，单次俯拍全局定位**  
   顶部俯拍相机在机械臂复位后单次拍照，同时识别工作区（深色热床区域）内的所有工件与外部所有取件盒，无需给打印件贴二维码或人工标注。
4. **自适应尺寸抓取 + 柔性限力保护**  
   机械臂移动前根据视觉测得的工件宽度自动计算夹爪收缩行程，并严格对齐抓取轴与设置夹持力矩上限，既稳稳夹起零件，又避免压碎薄壁或脆弱结构。
5. **先演练、后真机的安全机制**  
   每次真机执行前均经过逆运动学可达性、桌面防撞净空与关节重力力矩校验，并支持 `--dry-run` 零动作演练与可视化叠加图核对。

---

## 产品工作流程

```text
打印完成 / 启动分拣
   │
   ▼
机械臂复位（移出俯拍视野）
   │
   ▼
松果 CAM 顶部俯拍一张图
   ├─ 深色工作区内：检测所有工件中心与长宽，从左到右、从上到下编号
   └─ 工作区外：检测所有用户取件盒，从左到右、从上到下编号
   │
   ▼
按归属规则配对目标盒子（演示模式：奇偶编号配对；完整模式：3MF 拼板归属映射）
   │
   ▼
移动前预计算夹爪收缩距离（8 cm − 工件 X 轴宽度）并校核全段安全轨迹
   │
   ▼
张爪 → 到位对齐 X 轴 → 下探 → 限力夹紧 → 抬起 → 移至目标盒上方 → 松爪投放 → 复位
```

---

## 硬件配置

| 设备 | 角色 | 说明 |
|---|---|---|
| **Panthera-HT 机械臂** | 执行端 | 6 轴高擎电机机械臂 + 平行夹爪（最大张口 `8.0 cm`，支持力矩上限控制） |
| **松果 CAM (PineaCAM / MaixCAM2)** | 俯拍视觉 | 固定于桌面正上方，单帧拍摄工作区与取件盒 |
| **Mac 主机** | 控制与调度 | 运行 OpenCV 视觉检测、正投影线性标定、URDF 逆运动学与分拣循环 |

完整硬件清点与实测记录见 [docs/hardware/inventory.md](docs/hardware/inventory.md)。

## Further Roadmap 

打算在桌子边上架一个摄像头，用摇杆操纵机器人往前跑，机器人头上粘个盒子，摄像机通过分析帧之间的图像变化（缩放率、视差与夹角）来判断机器人的移动速度和距离，选择在合适的时机松开，让一个物品正好掉进盒子里接住。这个东西不必要一定成功，可以以一个游戏的形式，提高整个项目的娱乐性和观赏性。

---

## 快速开始

详细参数与标定说明请见 [edge/pipeline/README.md](edge/pipeline/README.md)。

### 1. 环境准备（macOS Apple Silicon, Python 3.10）

```bash
uv venv -p 3.10 .venv
uv pip install -p .venv/bin/python \
  docs/source/hightorque_robot-1.0.0-cp310-cp310-macosx_12_0_arm64.whl \
  "numpy<2" opencv-python-headless
```

### 2. 桌面标定（两点线性标定，约 10 秒）

```bash
.venv/bin/python -m edge.pipeline.calibrate --mode two-point --out edge/pipeline/calib.json
```

### 3. 安全演练（不动真机，输出视觉识别与配对叠加图）

```bash
.venv/bin/python -u -m edge.pipeline.run_cycle \
  --dry-run --all \
  --calib edge/pipeline/calib.json \
  --debug-out /tmp/scene_debug.jpg
```

### 4. 启动真机自动分拣循环

```bash
.venv/bin/python -u -m edge.pipeline.run_cycle \
  --all \
  --calib edge/pipeline/calib.json \
  --debug-out /tmp/live_run_debug.jpg
```

---

## 仓库结构

```text
edge/
  pipeline/      核心产品流水线：标定、俯拍视觉、夹爪计算、机械臂控制与分拣循环
  panthera/      Panthera-HT 底层驱动、URDF 运动学与标定工具
  pineacam/      松果 CAM 抓图与采集脚本
docs/
  ideas/         选题提案（PrintPost 产品方案与竞品对比）
  printpost/     系统架构与标定设计文档
  hardware/      硬件清单与单设备调试笔记
  competition/   HackFlows S1 赛题与评分规则
team/            团队分工与每日记录
```

---

## 相关文档

- 产品方案与竞品对比：[docs/ideas/proposals/print-farm-sorter.md](docs/ideas/proposals/print-farm-sorter.md)
- 系统架构设计：[docs/printpost/design.md](docs/printpost/design.md)
- 流水线运行手册：[edge/pipeline/README.md](edge/pipeline/README.md)
- 协作规范（人 & AI Agent）：[AGENTS.md](AGENTS.md)
