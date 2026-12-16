# 书稿、代码与数据

统一使用 SI，惯性系 NWU，机体系 FLU。公式号按 2026-12-16 任务书，未对未提供的新版正文逐式校核。

| 章节或公式 | 实现 | 数组与约定 |
|---|---|---|
| (5.8) | iet_ch5.frames、allocation、runner | t 为相对秒，timestamp_ns 为绝对时钟。p、v、p_d、v_d、a_d 为惯性系量。R 从机体系转到惯性系，omega 为机体系 rad/s。ep = p_d − p，error 为其二范数 |
| (5.8) | WrenchCommand、Allocator | 内部历史成员 f 在数据中统一为标量 T_c (N)。tau_c 为三轴请求力矩 (N m)。pwm 为分配后四路，saturation 为逐电机标记。allocated 为稳态映射，applied 是遥测重构的施加推力和力矩 |
| 5.3.2 | controllers/pid | v_c 是外环限幅后保持值。pitch_d 与 pitch 是 xyz 欧拉俯仰，单位度。制动虚线标出期望俯仰首次为负的时刻 |
| 5.3.3 | controllers/lqr、run_experiments.SetpointLQR | A、B、Q、W、P、K 随航次存储。内部偏差取实际减期望，乘 −K 等于期望减实际乘 K。I-1 无独立俯仰环，R_d 为水平参考。I-2 和线性 MPC 以近悬停倾斜参考重建 R_d |
| 5.3.4 | controllers/geometric | tilt_deg = acos(R₃₃) 换算为度。e_R = vee(R_dᵀR − RᵀR_d)/2，反馈带负号。R_d 是各自方法的目标，不能当作完全相同的姿态命令 |
| 5.3.5 | controllers/dob | wind_nwu 是注入风速 (m/s)，d_f_hat 是估计扰动力 (N)，force_c 是期望惯性系推力向量。关闭时观察器继续计算，补偿置零。未估计扰动力矩 |
| 5.3.6 | controllers/mpc、nmpc | solved 指本拍调用求解器，失败也为真。solve_time_ms 仅在这些拍有效，其他为 NaN。solver_status 为状态，backup_active 含保持拍。controller_ms 为完整 update 耗时。vx_limit 是开关试验共同的名义边界 |
| (5.23)–(5.24) | learning/dataset、learning/gp、nmpc/drag、wind.py | 用 24 ms 窗的速度增量减去遥测推力对应的名义加速度积分，乘质量并投影到中点机体系，舍去最初 0.12 s。features 为窗平均机体系速度和施加推力。lab_B 为机体系标签，d_f_lab、gp_hat、drag_hat、d_f_hat 为 NWU 量，时间轴 label_t。名义预测增量为零。图 5.24a 取 lab_B 的 x 分量 |
| 5.4.2 | ii1_validation、ii1_full_validation | 每个模型保存窗口 × 时刻 × 6 的预测减实测偏差，前三维为位置，后三维为速度。horizon_t 从零开始。完整模型的单步表另由全部单步样本得到 |
| 5.4.3 | policy.py、train.py、deploy.py | Actor 输出 action 是 tanh 后的四维修正。固定基线为解析推力与力矩前馈加固定状态反馈，内部采用实际减参考并配套带符号增益 K。actor_ms 只含三次仿射和 tanh。模型 history 三列为累计样本数、平均回合回报、位置 RMS (m) |
| (5.29) | deploy.Actor.protect | T_cand、tau_cand 与 T_c、tau_c 均在公共分配器之前。constraint_margin 为 30° 减实测倾角。filter_mode 取 0 放行、1 投影、2 备份混合，blend 为混合比例，risk_deg 是局部预测。图 5.26c 的修正为力矩差范数，推力差为零 |

physics_t 与 physics_ns 保存每次物理记录，physics_p、physics_v、physics_R、physics_omega、collision、rotor 与其对齐。rotor 最后一维依次为输入、滤波后信号、转速、推力和反扭矩系数。物理采样保留末次命令后的记录。控制字段按实际决策时间保存，无插值或降采样。原始 JSONL 另在独立本地目录，公开 NPZ 保留教学信号与物理序列，未复制所有 RPC 调试信息。
