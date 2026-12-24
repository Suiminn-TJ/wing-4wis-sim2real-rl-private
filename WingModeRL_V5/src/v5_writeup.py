"""Compact engineering note. All quantitative sections are regenerated from archived runs."""
import markdown
import pandas as pd
from common import load,sha
from v5_stats import V,O,E,R,P,ORDER,CORE

NAME={V:V,O:O,E:E,R:"V5 + 冻结 PPO","Omni":"V4 固定 OMNI","Expert":"V4 规则",P:"V4 PPO"}
FIG=[
    ("01_success","各类任务与各方案的通过率"),
    ("02_pairs","共同通过任务的配对差与横向误差"),
    ("03_look_right","P1 车身姿态及中段朝向"),
    ("04_modes","转弯方式、实际轨迹与换模时间线"),
    ("05_wheels","四轮转向、驱动与运动品质"),
    ("06_pivot","有向旋转及车心偏移"),
    ("07_clearance","窄路净空与保护"),
    ("08_unseen","未见折线与区间标注"),
    ("09_stress","控制、定位与动力学扰动"),
    ("10_boundary","离散工况与失效边界"),
    ("11_stop","运动中中断与停稳响应")
]


def tab(keys,rows):
    return "\n".join("| "+" | ".join(str(x) for x in line)+" |" for line in
        [keys,["---"]+["---:"]*(len(keys)-1),*rows])


def shared(q,scope,a,b,metric,subset):
    r=q[(q.a==a)&(q.b==b)&(q.metric==metric)&(q.subset==subset)&(q.scope==scope)]
    if len(r)!=1:raise ValueError((scope,a,b,metric,subset,len(r)))
    return r.iloc[0]


def ci(r,scale=1.,n=2):
    return f"{r.delta*scale:+.{n}f} [{r.lower*scale:+.{n}f}, {r.upper*scale:+.{n}f}]"


def rate(g):
    return f"{int(g.ok.sum())}/{len(g)}"


def section_profiles(df,pairs):
    d=df[(df.stage.isin(["stress","sensing"]))&(df.model==V)]
    cols=["工况","通过","与同层基准差 [95% CI] / 百分点","未交权","最大数据年龄 / ms"]
    rows=[]
    families=[
        ("D2p","估计位姿基准"),("position_mm_15","位置偏置 15 mm"),("position_mm_30","位置偏置 30 mm"),
        ("position_mm_50","位置偏置 50 mm"),("yaw_deg_1p5","航向偏置 1.5°"),("yaw_deg_3","航向偏置 3°"),
        ("yaw_deg_5","航向偏置 5°"),("pose_ms_80","额外位姿延迟 80 ms"),("pose_ms_140","额外位姿延迟 140 ms"),
        ("tag_ticks_10","5 Hz 定位更新"),("tag_ticks_20","2.5 Hz 定位更新"),("steering_ms_120","转向延迟 120 ms"),
        ("drive_ms_120","驱动延迟 120 ms"),("link_ms_80","通信延迟 80 ms"),("mode_ms_200","模态反馈延迟 200 ms"),
        ("asym","四轮响应不一致"),("mu_0p3","摩擦系数 0.30"),("combo_mild","轻组合"),("combo_edge","极端组合"),
        ("D3","局部扫描基准"),("scan_short","扫描 0.85 m"),("scan_blind","盲区 110°"),("scan_absent","扫描全缺失")]
    for profile,label in families:
        h=d[d.profile==profile]
        stage=h.stage.iloc[0]
        ref={"stress":"D2p","sensing":"D3"}[stage]
        delta="基准" if profile==ref else ci(shared(pairs,stage+"_"+V,profile,ref,"ok","all"),n=1)
        rows.append([label,rate(h),delta,len(h)-int(h.released.sum()),round(h.age_max_ms.max())])
    return tab(cols,rows)


def report(base,df,proto):
    root=base/"tables"
    read=lambda f:pd.read_csv(root/(f+".csv"))
    summary=load(root/"summary.json")
    assert len(df)==summary["attempts"]==summary["verified"]==5710
    info=load(proto/"matrix.lock.json")
    env=load(proto/"environment.json")
    n=df[df.stage=="nominal"]
    d=n[n.model==V]
    def stat(g,attr):return g.loc[g.ok==1,attr].mean()
    def nominal_row(model):
        g=n[n.model==model]
        return [NAME[model],rate(g),f"{100*g.ok.mean():.1f}%",int(g.native_success.sum()),
                f"{g.strict_capped_s.mean():.2f}",f"{stat(g,'elapsed_s'):.2f}",f"{stat(g,'no_motion_s'):.2f}",
                f"{stat(g,'dense_rms_m')*1000:.2f}",int(g.rapid_return_pairs.sum())]
    perf=tab(["控制方案","通过","通过率","原生成功","受罚时间 s","通过时间 s","通过停顿 s","通过横差 mm","快速往返"],[nominal_row(m) for m in ORDER])
    scenes=read("by_task")
    scenes=scenes[scenes.stage=="nominal"]
    compact=[]
    for k,label in enumerate(["直线中段朝右","多朝向区","L 线固定 30°","连续折线","保持朝向折返","换朝向折返",
                "窄口前调姿","绕柱顺时针半圈","复合巡检","随机折线"],1):
        g=scenes[scenes.group==f"P{k}"].set_index("model")
        values=[f"{int(g.loc[m,'passed'])}/{int(g.loc[m,'attempts'])}" for m in (V,O,"Omni","Expert",P)]
        compact.append([f"P{k} {label}",*values,f"{g.loc[V,'success_peak_angle_deg']:.5f}",f"{g.loc[V,'success_mean_elapsed_s']:.2f}"])
    block=tab(["任务","V5 全向","V5 选模","V4 全向","V4 规则","V4 PPO","V5 全向最大角差 °","平均时间 s"],compact)
    # Registered hypotheses and diagnostic contrasts.
    pair=read("paired")
    pdiff=lambda a,b,m:shared(pair,"all",a,b,m,"all" if m=="ok" else "both")
    rows=[]
    for title,a,b in (("新全向 − 旧全向",V,"Omni"),("旧 PPO − 旧规则",P,"Expert"),("选模 − 新全向",O,V),
                      ("等速选模 − 新全向",E,V),("迁移 PPO − 新全向",R,V)):
        p=pdiff(a,b,"ok")
        rows.append([title,ci(p),f"{p.both}/{p.pairs}",ci(pdiff(a,b,"elapsed_s")),ci(pdiff(a,b,"no_motion_s")),ci(pdiff(a,b,"jerk_rms_m_s3"))])
    paired=tab(["配对方向","通过率 / 百分点","同过 / 配对","时间 s","停顿 s","jerk RMS m/s³"],rows)
    rr=read("switch_value").set_index("scope").loc["nominal"]
    reg=df[(df.stage=="regression")&(df.model==V)]
    C=read("legacy_bootstrap")
    his=shared(C,"T_matched",V,"Omni","ok","all")
    p8=pd.read_csv(base/"audit/nominal_spin_audit.csv")
    p8=p8[(p8.method==V)&(p8.scene=="P8")]
    act=read("action_space")
    act=act[(act.stage=="nominal")&(act.model==R)].iloc[0]
    switch=pdiff(O,V,"elapsed_s")
    j=pdiff(O,V,"jerk_rms_m_s3")
    still=pdiff(O,V,"no_motion_s")
    old_rms=pdiff(V,"Omni","dense_rms_m")
    test=read("acceptance")
    test=test[test.model==V]
    assert test.passed.min()==1 and not summary["decision"]["promote"]
    angle=d.observed_max_deg.max()
    performance=read("performance")
    h=performance[(performance.scope=="all")&(performance.model==V)].iloc[0]
    p1=d[d.scene=="P1"]
    scenarios=df[df.model==V]
    rob=scenarios[scenarios.stage.isin(["stress","sensing"])]
    robust=section_profiles(df,read("paired_stress"))
    previous=read("reference_clearance")
    blocked=previous[(previous.scene.str.startswith("T"))&(previous.passed<previous.attempts)]
    assert len(blocked)==2
    bad="，".join(f"{r.scene} 为 {r.any_yaw_upper_m*1000:.2f} mm" for r in blocked.itertuples())
    lost=pd.read_csv(base/"diagnostic/moving_loss.csv")
    assert len(lost)==60 and lost.prefix_matched.all()
    warn=""
    if (base/"watchdog/all.json").exists():
        z=load(base/"watchdog/all.json")
        assert z["protocol"]==summary["protocol"]
        warn=f"""探索性停滞保护按已发布的引导段、沿段进度和剩余转角检查。候选规则是 15 s 无 12 mm 等效进展或达到 125 s 即请求原交权流程。离线筛查全部 {z['screened']} 条 V5 轨迹，触发的 {z['fired']} 条全部重跑。确认交权 {z['released']} 条，原本通过却被截断 {z['lost']} 条。原未交权的轨迹中，仍有 {z['original_idle_missed']} 条未触发。额外误停出现在 T7A 和 P10 的慢速恢复中，漏检包括位置偏差导致的漏点及更早的保护预停。不能只靠一个进度时限确认安全。这是看到超时后提出的补测，未并入正式控制器。"""
    wtd=df[df.model.eq(V)&df.tag.eq("P4__position_mm_50__810003__V5-OMNI")].iloc[0]
    assert wtd.timeout and not wtd.released
    incident=f"""P4 位置偏置 50 mm、初态 810003 时，必经点误差达到 {wtd.waypoint_max_m*1000:.1f} mm。控制器已推进，真值未通过前面的门点。仿真计时到 {wtd.elapsed_s:.2f} s 因无验收进展结束，末速 {wtd.final_speed_mps:.3f} m/s，未确认交权。工作台可[跳到首个拐点](index.html?tag={wtd.tag}&at=6.44)，勾选紫色定位估计轨迹检查。"""
    sense=rob[rob.stage=="sensing"]
    stress=rob[rob.stage=="stress"]
    alert=rob[rob.abort_reason.fillna("").ne("")]
    p5=shared(pair,"P5",O,V,"elapsed_s","both")
    p5eq=shared(pair,"P5",E,V,"elapsed_s","both")
    p4=shared(pair,"P4",O,V,"no_motion_s","both")
    narrow=rob[rob.scene=="T7A"]
    n15=narrow[narrow.profile=="position_mm_15"]
    n30=narrow[narrow.profile=="position_mm_30"]
    pose30=rob[rob.profile=="position_mm_30"]
    extra=""
    if (base/"audit/device/calibration.csv").exists():
        sensor=pd.read_csv(base/"audit/device/calibration.csv")
        ok=sensor[sensor.condition=="device_calibrated"].set_index("seed")
        wrong=sensor[sensor.condition=="device_wrong_zero"].set_index("seed")
        hand=sensor[sensor.condition=="body_manual"].set_index("seed")
        assert len(sensor)==15 and sensor.groupby("seed").initial_sha.nunique().max()==1
        extra=f"""**设备轴补测**　在 X1 的 D2p 环境假设刚性安装偏角为 +25°。输入设备朝右与手动指定车头 −115°，在 {int(ok.pose_sha.eq(hand.pose_sha).sum())}/5 组初态得到相同的逐毫秒车体轨迹。正确输入安装角时，按物理设备轴独立复核通过 {int(ok.physical_axis_ok.sum())}/5，最大偏差 {ok.device_peak_deg.max():.3f}°。把安装角填成 0° 后，程序按错误标注通过 {int(wrong.program_ok.sum())}/5，按假定的实际安装角还原后仅通过 {int(wrong.physical_axis_ok.sum())}/5，最大偏差 {wrong.device_peak_deg.max():.2f}°。这是纯刚体坐标换算验证，不包含雷达光学、遮挡、质量或外参实测。[15 次配对明细](audit/device/calibration.csv)"""
    scan=read("scan_triplets")
    short=scan[scan.tag.str.startswith("P4__scan_short__")]
    assert len(short)==30 and (short.closest_ray_m>.85).all()
    sample=short[short.tag=="P4__scan_short__810001__V5-OMNI"].sort_values("t_s")
    assert len(sample)==3
    times="、".join(f"{t:.1f}" for t in sample.t_s)
    distances="、".join(f"{v:.3f}" for v in sample.closest_ray_m)
    sim=summary["truth_samples"]
    all_figs="\n\n".join(f"![{label}](figures/{file}.png)" for file,label in FIG)
    content=f"""# WingModeRL V5 走廊路径与局部姿态仿真

**当前采用 V5-OMNI。** 约束清楚且定位理想时，在 {len(d)} 组新任务初态中通过 {d.ok.sum()} 组。已能只给原线和局部朝向，允许提前转、自由段自行保持。预测选模和迁移 PPO 都保留作对照。定位可靠性、异常停车及底盘一致性仍未通过实车验证。

[开始画线](index.html)　[查单次结果](analysis.html)　[播放中段朝右](videos/01_P1_look_right.mp4)　[复现命令](README.md)

## 你画的线如何执行

十米向东，在 3～7 m 要求朝右。控制器从第一段提前向南转，进入标注区后保持车头，继续向东行驶。未要求末段回正。P1 的 {len(p1)} 个初态全部通过，区间最坏角差 {p1.observed_max_deg.max():.5f}°，平均停顿 {p1.no_motion_s.mean():.3f} s。此精度来自仿真真值反馈，无法据此推断实物精度。设备朝向减去刚性安装偏角得到车头目标，补图效果由使用者判断。

{extra}

1. 原始点击点、路段顺序和有向停转直接入任务。自由段按候选航向做动态规划，在几种连续转向时序和可停转位置间择优。约束冲突时给出位置和建议，修改需用户采纳。所有顶点都必须按顺序经过。
2. 采用现有模型的 0.50 × 0.40 m 车体投影和四轮保守包络做扫掠检查，同时考虑高度相交、轮速、转角、转向速率和反转。再做局部速度优化和制动限速。有限搜索未找到解时，只有得到独立几何或语义证据才称为不可行。
3. 跟踪器每 20 ms 读取公开反馈，使用平移与角速度前馈、横差和姿态闭环。转角连续性在规划中计价，实际四轮指令由原有分配器、互锁及执行链产生。保留 50 mm 净空底线、53 mm 预停、69 mm 预测裕量和 200 ms 观测时效。没有采用 MPC。
4. 沿用原生终止和 V4 工程验收，另按 1 ms 真值序列检查有序门点、转心、旋转方向及指定区间。插值检查区间边界，折返不会跳到全局最近的另一段。停稳交权必须确认，提前交权计失败。原生成功数可能高于任务通过数。

## 新任务的同条件对照

{perf}

每个策略一组 240 个初态。两种 PPO 汇总 41001、41002、41003 三个训练种子，共 720 次。受罚时间将每次失败计 135 s，其余均值只对本行通过样本计算。快速往返为 1.8 s 内的往返换模对数，保留所有试次。时间包含停靠及交权。停顿指原有口径的非驻留近静止时长。

{block}

P1～P9 各 10 个封存初态，构型在开发中可见。P10 用 30 条新路线各 5 个初态。生成 3～6 段、每段 0.55～2.10 m、两处随机局部朝向。生成种子 881900～881930 中的 881926 整圆充分性检查只有 40.35 mm，仿真前就已排除，不能据此认定它必然无解。见 [候选流水](protocol/draws.csv)。P11 五个独立反例全部拒绝，涵盖冲突、强制旋转、窄口、低悬与指定姿态宽度不足。样本数有限，不能外推到所有鼠标路径。

**标称验收**　核心 P1、P3、P5 通过 {rate(d[d.scene.isin(CORE)])}。最小净空 {1000*d.min_clearance_m.min():.2f} mm，碰撞 {int(d.collision.sum())}，低于底线 {int(d.floor_violation.sum())}。最大必经点误差 {1000*d.waypoint_max_m.max():.2f} mm，含引导段的最大门点误差 {1000*d.gate_peak_m.max():.2f} mm。各次横差 RMS 的均值 {1000*d.dense_rms_m.mean():.3f} mm，转心最大漂移 {1000*d.pivot_drift_m.max():.2f} mm。最坏标注角差 {angle:.6f}°，接近 3° 上限。

旋转验收窗口在真值首次满足角度带时结束，紧接的标注可能从容差边缘开始。另用公开控制段窗口复核 P8 的 −180° 停转，平均实际转过 {p8.turn_deg.mean():.2f}°，峰值中心移动 {p8.peak_shift_mm.max():.2f} mm，重新平移时残差最大 {p8.move_err_deg.max():.2f}°。两种窗口均保留。

## 多模态与学习的独立价值

{paired}

括号内为 10,000 次配对重采样的 95% 百分位区间，种子 52210。固定构型内重采初态，P10 先重采路线再重采初态。训练种子在全体任务上共用同次重采结果。通过率按全部配对，时间与品质只比较双方同过者。全通过得到零差区间反映样本无变异，不能证明总体等效。多指标未做多重检验校正。

- 冻结 V4 的专家、固定 OMNI 和 PPO 都收到同一组规划引导点，用旧掩码和旧控制器执行。它们不读取 V5 的连续姿态函数。对照衡量整条控制链，改变跟踪器、进度与规划的贡献不能从成功差中单独分解。在双方同过的 {old_rms.both} 次中，新旧全向的横差 RMS 均值分别为 {1000*old_rms.mean_a:.2f}、{1000*old_rms.mean_b:.2f} mm。
- 预测选模最多向前比较三个引导段。相对 V5 全向，时间变化 {switch.change_pct:+.2f}%，停顿 {still.change_pct:+.2f}%，jerk RMS {j.change_pct:+.2f}%。等限速组把平移上限统一到 0.33 m/s。未满足至少改善 10% 且其他主要品质不明确退化的升级条件。
- P5 保持朝向折返时，选模平均 {p5.mean_a:.2f} s，全向 {p5.mean_b:.2f} s，时间差 {ci(p5)} s。统一限速后选模为 {p5eq.mean_a:.2f} s，优势基本消失。P4 连续直角时，选模相对全向多停 {ci(p4)} s。这支持保留选模用于局部研究。
- 标称组共有 {int(rr.total)} 次选模切换请求，其中 {int(rr.voluntary)} 次允许保留原模态。逐次从相同初态复演，干预前的物理与决策历史按哈希核对。保持原模态直到该引导段结束或失去资格，之后恢复选模。切换预测平均节省 {rr.predicted_s:.3f} s，实际净节省 {rr.realized_s:.3f} s，快 {int(rr.faster)} 次、慢 {int(rr.slower)} 次。单次干预结果不可相加。
- V5 + 冻结 PPO 直接复用原 270 维策略和独立掩码，结合可执行候选集与新跟踪器。原掩码允许至少两个运动动作的占比 {act.legal_multi_pct:.2f}%，进一步筛选后为 {int(act.filtered_multi)}/{int(act.decisions)} 即 {act.filtered_multi_pct:.2f}%。HOLD 表示不请求换模。该组仍出现 {int(n[n.model==R].rapid_return_pairs.sum())} 对快速往返。没有训练新权重，也没有足够证据支持重训。

## 旧路线的边界

T1～T10 共 {reg.scene.nunique()} 条、{len(reg)} 个初态，V5 全向通过 {rate(reg)}。历史对照只取相同引导点和初态并剔除复用别名，按原 V4 工程口径共 {his.starts} 对。V5 全向 {his.mean_a:.2f}%，历史固定 OMNI {his.mean_b:.2f}%，差值 {ci(his)} 个百分点，区间跨零。原生历史数据不计入本次试次。

T7A 旧窄角通过 {rate(reg[reg.scene=='T7A'])}，平均 {reg[reg.scene=='T7A'].elapsed_s.mean():.2f} s。{bad}。这两个数是车心精确经过瓶颈时的任意朝向净空上界，足以解释为什么满足静态底线仍可能被预测保护拦下。两条路线各 5 次都失败。界面加了风险标记，保留原始几何和分母。[查看保护停滞](videos/10_T10_guard.mp4)

## 定位、执行和中断

{robust}

D2p 在轮速、转角和角速度推算上叠加模拟 10 Hz 校正。每个工况有 6 条路线，每条 5 个配对初态。D3 规划只使用墙体先验，局部回波来自高 0.16 m、10 Hz 的 720 条二维射线，每个工况 4 条路线。偏置、摩擦、载荷和时延均为假设性扰动。采样点间不存在已经证明的连续容限，改变摩擦也不等于独立控制轮胎滑移。详见[逐条件数据](tables/by_profile.csv)和[配对差](tables/paired_stress.csv)。

V5 全向的 {len(stress)} 次定位与执行试验、{len(sense)} 次局部扫描试验共出现 {int(rob.collision.sum())} 次碰撞、{int(rob.floor_violation.sum())} 次底线侵犯、{int(rob.timeout.sum())} 次超时、{int((~rob.released).sum())} 次末帧未交权。因时效或扫描连续缺失主动发起退出 {len(alert)} 次，其中 {int(alert.released.sum())} 次确认交权。安全终止仍然计入失败。

T7A 在 15 mm 偏置时通过 {rate(n15)}，30 mm 时通过 {rate(n30)}，其中保护预停 {int(n30.protect_stop.sum())} 次。相同 30 mm 在六个场景共通过 {rate(pose30)}。该窄口的参考净空下界 83.75 mm 减去 69 mm，仅剩 14.75 mm。这个几何保守量尚未计入朝向与动态制动，不能把它当成实测临界值。工作台允许用不同误差上界检查同一条路径。

{incident}

**空回波与断流**　P4 在 0.85 m 量程下，两种控制各 5 次都触发了连续三帧无有效回波的退出判据。按仿真真值重投这 30 帧，最近的几何交点均在量程之外。以全向初态 810001 为例，{times} s 处分别为 {distances} m。此处扫描仍在更新。未来要分别记录消息时戳、设备健康、有效点数与量程，避免单凭空点集诊断断流。[回波统计](tables/scan_availability.csv) · [触发帧测距](tables/scan_triplets.csv)

{warn}

另做 60 次运动中的输入中断，覆盖 P1、P4、P8，两种控制器，位姿冻结与扫描断流各 5 个初态。中断前所有轨迹均与对应未中断试次一致。触发后非零保护命令共 {lost.nonzero_after_abort.sum()} 帧，最终确认交权 {int(lost.confirmed_end.sum())}/60。故障后车心最大位移 {lost.drift_mm.max():.1f} mm，最长 {lost.stable_ms.max():.0f} ms 后持续低于 0.018 m/s 和 0.035 rad/s。触发至确认交权最长 {lost.release_s.max():.2f} s。车体停下与控制权释放需要分别判断。

## 使用边界与下一步

工程默认保留 V5 全向。优先验证定位完整性和异常交权，向控制器提供可验证的误差上界和更新年龄。在进入标注区或确认过点之前，需要把定位误差预算计入 3° 和 50 mm 的总容差。估计可信度不足应提出停稳请求。接着用实测设备外参、底盘外廓、转向与驱动响应、滑移及历史定位数据离线复核。目前仅建议在仿真中使用。RK3588 时延、动态定位、实车轮组响应和遥控接管均未验证。

本轮使用 WSL 的 {env['cpu']}、Python {env['python'].split()[0]}、MuJoCo {env['package']['mujoco']}。V5 全向标称试次平均实时倍率 {h.mean_rtf:.2f}，每个试次的控制环墙钟 P95 再取均值为 {h.mean_control_wall_p95_ms:.3f} ms。并发、系统负载和磁盘均会影响计时。没有据此估算板端性能。

## 可核验证据

正式矩阵共 {len(df):,} 次，保留 {summary['failures']:,} 次未通过。原始轨迹逐条核对哈希、配对初态和 {sim:,} 个 1 ms 真值样本，独立重算验收。补测、开发和历史结果另存。V4 提交 `{info['engine']['v4_head']}`，正式矩阵 SHA-256 为 `{summary['protocol']}`。

[总表](tables/episodes.csv) · [未通过清单](tables/failures.csv) · [验收](tables/acceptance.csv) · [配对区间](tables/paired.csv) · [换模分支](tables/mode_requests.csv) · [回归配对](tables/legacy_pairs.csv) · [扰动设定](protocol/profiles.json) · [负例证据](audit/negative_witnesses.csv) · [断流](diagnostic/moving_loss.csv) · [停滞保护](watchdog/all.csv)

## 图集

{all_figs}
"""
    (base/"V5_实验报告.md").write_text(content,encoding="utf8")
    body=markdown.markdown(content,extensions=["tables","toc","sane_lists"])
    body=body.replace("<table>","<div class='wideTable'><table>").replace("</table>","</table></div>")
    body=body.replace("<img ","<img loading='lazy' ")
    page="""<!doctype html><html lang='zh-CN'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<link rel='stylesheet' href='web/studio.css'><link rel='stylesheet' href='web/report.css'><link rel='icon' href='web/mark.svg'>
<title>WingModeRL V5 · 走廊路径与局部姿态</title></head><body>
<header><a class='brand' href='index.html'><img src='web/mark.svg' width='34' height='34' alt=''>WingMode<span>RL</span><b>V5</b></a>
<nav><a href='index.html'>运动工作台</a><a href='analysis.html'>评估与回放</a><a class='active' href='report.html'>研究报告</a></nav>
<div class='end'><a class='quiet' href='V5_实验报告.md' download>保存 Markdown ↓</a></div></header>
<article><div class='eyebrow'>EXPERIMENT NOTES　/　4WID–4WIS</div>"""+body+"</article></body></html>"
    (base/"report.html").write_text(page,encoding="utf8")
