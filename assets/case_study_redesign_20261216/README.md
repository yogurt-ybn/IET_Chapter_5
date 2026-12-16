# 第五章 AirSim 实验审阅包

[定量报告](REPORT.md) · [符号与数据字典](signal_mapping.md) · [逐航次协议](protocol.json) · [指标](summary.json) · [校验清单](provenance.json)

下载后直接打开 review.html 可离线阅读图表。主表与图采用 protocol.json 中 primary_replacements 指定的三条密度匹配航次，原记录仍可查阅。I-1 至 I-4 使用图 5.15–5.19，II-1 至 II-3 使用图 5.24–5.26。5.24_S 是完整预测器中止与饱和的补图。主图为 4.657 英寸宽的矢量 PDF 和 600 dpi PNG，嵌入时勿裁剪或缩放。

![安全滤波与备份混合](figures/Figure_5_26.png)

## 独立检查与重绘

在本包内执行以下命令。需要 NumPy 2、Matplotlib 与 Times New Roman。校验优先于重绘，跨系统重绘可能改变文件哈希。第三行只重算指标。第四行可选，需要 markdown2，适用于这批固定数据的中文报告。

```bash
python scripts/verify.py
python scripts/plot_all_case_figures.py
python scripts/summarize.py
python scripts/review.py
```

raw_data 存储 70 个全采样航次和两组开环验证数组，models 存储 GP、阻力系数以及六个 Actor 的权重、训练历史、归一化和动作缩放。验证与图表不依赖模拟器。历史完整预测器的辨识数组和模型位于仓库 results/examples/learning_retrained 与 results/examples/learning_comparison。各航次原日志哈希、启动版本、拟合训练集合、物理参数、控制器参数、任务、中止阈值与运行器原判定保存在 protocol.json。provenance.json 对包内文件逐个计算 SHA-256，排除自身和缓存。采集时的工作区修改标记按原样保留。

## 从仓库根目录重新飞行

先按根目录 README 装好本项目、固定版本 acados 和带遥测补丁的独占 AirSim Blocks，使用默认本地环境配置并完成只读接口检查。训练使用另一个装有 PyTorch、NumPy 和 SciPy 的 CPU Python，部署无需 PyTorch。以下脚本只写入新的输出目录，不覆盖本包。导出的是新数据与新图，正文中的历史数值不会自动替换。实际计时、步进抖动和优化器状态会随主机变化。

```bash
export TRAIN_PY="$(command -v python3)"
export OUT="results/runs/paired-$(date +%Y%m%d-%H%M%S)"
bash assets/case_study_redesign_20261216/scripts/reproduce.sh
```

run_experiments.py 可分别运行 collect、wind、rl、classic、matched、repeat_archive 和 full。classic 同时运行备份预瞄拓展，matched 补采初始化密度配对。repeat_archive 与 full 使用现存代码及已冻结的完整预测器重飞历史条件。历史日志和训练过程按所属提交溯源，不承诺跨版本逐位重现。公开包保留未平滑的决策与物理序列，后台 RPC 调试日志未公开。

## 可复核的设计选择

- **II-1**　原有 RBF GP 与新增非负对角阻力均从四条完整航次拟合。控制模型 state 为位置、速度、四元数、机体系角速度与已施加的四维推力力矩。持续风验证按 3.000064 ms 实测物理时钟回放，8 步对应设计单步，320 步对应完整预测域。风速没有输入控制器。
- **II-2**　两层 64 单元 tanh Actor 和 Critic 从头训练，使用高斯策略、GAE、PPO 截断比 0.8–1.2、折扣 0.99、GAE 系数 0.97。每次更新采集 96 个长度为 128 的回合，进行 4 轮小批量更新，连续训练 96 次。机体系位置误差、速度误差、旋转矩阵前两列、体角速度、机体系积分项按 0.08、0.2、2、4、0.12 分组归一化，惯性积分项逐轴截断至 ±0.25 m s。训练扰动逐轴均匀抽取，水平 ±1.1、竖向 ±0.22 m/s²，每个回合保持恒定。奖励为位置误差平方、速度误差平方及归一化动作平方的负加权和，权重为 28、0.7、0.012。固定前馈与反馈叠加网络修正，修正范围为 ±0.8 N、±0.038、±0.038、±0.012 N m。没有额外角速度 PID。所有动作仍经共享受限分配器。
- **II-3**　取 h = R₃₃ − cos(26°)，按瞬时刚体近似要求 h 的二阶导数加 26 倍一阶导数加 169h 非负。该式对力矩为仿射半空间，采用欧氏最短投影。按 R₃₃ 与其导数外推的倾角从 28° 到 30° 时，逐步混入水平 SO(3) 姿态 PD 的力矩，再投影。正常预瞄为 80 ms，额外测试为 220 ms。备份仅接管力矩，不提供完整位置恢复保证。
- **I-1 至 I-4**　所有具体的 Q、W、增益、状态箱和风场参数见每个航次的 controller 与 task。图按固定顺序使用第一条匹配重复，汇总表保留两次。无求解器计时的历史控制器用 controller_ms 表示完整更新耗时。

实现复用本仓库案例接口、已验证预测器与原 GP 拟合，新增阻力基线、PPO 训练和安全投影代码。上游授权说明见仓库 THIRD_PARTY_NOTICES.md。全部结论限定于暂停步进仿真。任务书引用的新版正文草稿未随本包提供，章节号按重设计任务书编排。
