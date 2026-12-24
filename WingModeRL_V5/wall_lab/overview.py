"""Build an offline library from verified results, without replaying dynamics or recomputing scores."""
import argparse
from collections import Counter,defaultdict
import json
from common import load,write,table,sha
from v5_view import jsfile
from compare import read,clean
from plan_wall import W,E,STRESS
from surface_plan import E as JE
from replay_wall import packed,registered

LABELS={"X17A":"进点姿态 1.7 m","X34A":"进点姿态 3.4 m","X17M":"同机合转 1.7 m","Z17M":"独立合转 1.7 m","X34M":"同机合转 3.4 m","Z34M":"独立合转 3.4 m","X17C":"同机拐点转向","Z17C":"独立拐点转向","X17P":"同机邻束取样","Z17P":"独立邻束取样","X34":"共用标定 3.4 m","Z34":"独立标定 3.4 m","X17":"同机双用标定","I17":"方向核对 4 s","D17":"方向核对 · 位移","Z17":"独立标定 1.7 m","V17":"联合规划 1.7 m","V34":"联合规划 3.4 m","L34":"指令平滑 3.4 m","K17":"提前规划 1.7 m","K34":"提前规划 3.4 m","R24":"测距 2.4 m","R34":"测距 3.4 m","G":"同时采集参考","U":"逐束未校正","R":"逐束运动校正","S":"轮速对齐","F":"早期轮速","N":"原版全向","Y":"只校航向","W":"仅已知墙面","H":"三点墙面融合","J":"连续墙面融合","JC":"独立安装标定","K":"提前规划"}
CONDITIONS={
 "fresh_tour":"整段巡检 · 折返、交叉与多区间",
 "fresh_entry":"有进点转动的折线 · 定向检查",
 "fresh_join":"双朝向 · 短间隔新折线","fixed_body":"P1～P9 及窄直角 · 独立测距","fixed_shared":"中段向右 · 同机测距",
 "fresh_phase":"未知折线 · 固定与邻束抽样","fresh_corner":"短间距 · 拐点转向",
 "fresh_common":"新手绘 · 同一台雷达","same_p3":"同一台雷达 · 安装偏差 +3°","same_m3":"同一台雷达 · 安装偏差 −3°","same_zero":"同一台雷达 · 标称安装",
 "fresh_service":"新手绘 · 安装误差与组合扰动",
 "blank_00":"圈首断流 · 0 ms","blank_40":"圈中断流 · 40 ms","blank_80":"圈末断流 · 80 ms",
 "rolling_mount":"逐束测距 · 安装角漏标 3°","fresh_axis":"新手绘 · 车身与设备朝向","joint_drive":"组合扰动 · 逐束与同转","look_right":"设备朝右 · 中段 4 米","late_sweep":"首束 140 ms · 保护复测",
 "rolling":"逐束 · 首束年龄 100 ms","sweep_reverse":"逐束 · 扫描反向","sweep_map":"逐束 · 坐标系同转","sweep_unknown":"逐束 · 陌生手绘与同转","sweep_120":"逐束 · 首束年龄 120 ms","sweep_140":"逐束 · 首束年龄 140 ms",
 "p9":"P9 · 暂离可见墙面","check_yaw":"独立手绘 · 航向 ±3°","check_map":"独立手绘 · 坐标系同转","check_nominal":"独立手绘 · 无额外偏差",
 "fresh_yaw":"首批手绘 · 航向 ±3°","fresh_map":"首批手绘 · 坐标系同转","fresh_nominal":"首批手绘 · 无额外偏差",
 "typical":"常用路径 · 航向 ±3°","d3":"D3 · 未知障碍物","blocked":"窄路起步复查","jump":"9 秒时航向突变",
 "rotated_map":"位置与航向同转","decay":"偏差逐渐消退","late_fix":"定位延迟 80 ms","over_age":"定位年龄超限",
 "low_mu":"低摩擦 μ=0.30","steer_noise":"转向反馈噪声 2°","asymmetry":"四轮响应不同","steer_lag":"转向延迟 60 ms",
 "drive_lag":"驱动延迟 120 ms","perfect_scan":"无额外测距噪声","range_5mm":"测距噪声 5 mm","drop_25":"随机缺测 25%",
 "blind_140":"前部 140° 遮挡","scan_80":"扫描延迟 80 ms","blackout":"4 秒后回波全失","no_echo":"持续无回波",
 "known_mount":"安装外参已知","unknown_mount":"漏标 3° 安装偏角","two_lags":"双重延迟","position_30":"位置偏差 30 mm",
 "wheel_2":"轮速噪声 2 rpm","joint":"多因素扰动","ahead":"新手绘 · 提前规划","critical":"短段转向复查"
}
for key,kind in (("check_","组合扰动"),("crawl_","慢速巡检")):
    for suffix,deg in (("zero","0"),("m1","−1"),("p1","+1"),("m3","−3"),("p3","+3")):
        CONDITIONS[key+suffix]=f"{kind} · 安装偏差 {deg}°"
FAILURES={"station_stall":"有序路程停滞","device_axis":"实际设备方向超差","direction_conflict":"方向不一致","success":"通过","wall_lost":"观测失效","blocked_start":"起点受阻","timeout":"超时","stale_pose":"定位过期",
 "protection":"保护中止","dock_miss":"终点超差","interval_yaw":"区间超差","sequence":"顺序错误","fixed_yaw":"固定朝向超差",
 "turn":"旋转未达标","ordered_gates":"漏过门点","signed_spin":"旋转方向或幅度","pose_conflict":"定位矛盾",
 "no_progress":"进展停滞","time_reserve":"时间保护","wall_disagree":"墙面冲突","collision":"碰撞","scan_unavailable":"连续缺测","release":"交权未完成"}
EXAMPLES=[
 ("map","P1　坐标偏转与侧向偏移","P1__rotated_map__986101","Y","H",13.,"xy","向东行驶 10 米，3～7 米车头向南。定位坐标系整体偏转 −3°。两侧都校准车头，右侧还校正位置。"),
 ("jump","P1　航向偏差突然换向","P1__jump__986101","S","H",9.25,"yaw","第 9 秒，定位航向偏差从 −3° 变为 +3°。比较突变后两侧的估计误差与车身运动。"),
 ("start","P5　起步即固定朝向","P5__typical__994105","S","H",1.45,"body","原路折返，去程和回程车头方向相同。依赖行驶位移的估计在起点缺少数据。"),
 ("bridge","P9　已知墙面暂时不可见","P9__typical__994101","W","H",14.1,"xy","复合巡检。右侧允许用连续两帧回波核对短时运动，未知物体不提供绝对位置。"),
 ("blocked","窄路　起点被保护拦截","P10_957409__blocked__991401","S","H",1.82,"gap","两侧都没有完成任务。比较持续被拦截后的停车与交权情况。"),
 ("surface","陌生折线　墙角处的测距判断","P10_998000__check_yaw__1000801","H","J",6.82,"xy","同一条折线。左侧只核对首、中、末三个回波，右侧还检查两半区间内的中间点。注意观察第 6.82 秒前后的运动。"),
 ("ahead","短段转向　提前分配车头变化","P10_978119__critical__994101","J","K",29.5,"speed","要在约 11.4 cm 内完成约 82° 的车头变化。右侧只调整前方自由区朝向，沿原线提前转动。左侧超时，末帧未确认交权。"),
 ("newstart","新折线　起步位置偏差","P10_1009128__ahead__1010704","J","K",1.78,"gap","原线起点的静态预测净空约 72.5 mm。相同初态扰动后，两个方案都被原保护拦截，保留为失败。"),
 ("corner","折线　方向不一致引发退出","P10_957409__blocked__991402","S","H",43.76,"xy","第 43.7 秒附近出现跨表面的连线。查看回波数量、真实净空与保护退出。")
]
EXTRA=[
 ("inspection","组合巡检　自由区转向与停滞","P10_1213206__fresh_tour__1219701","X17P","X17A",44.50,"speed","这条巡检任务包含五个标注区。左侧计划在移动中完成约 156.5° 转向，44.50 秒触发进展不足，48.18 秒停稳交权。右侧在原有第一个拐点转向，73.62 秒完成。两侧测距、定位和原始点击点相同。右侧还开启有序进度保护。"),
 ("tour","多段巡检　掉头后沿原路返回","P10_1213001__fresh_tour__1219701","X17P","X17A",54.,"speed","同一条折返路线，两种规划均通过，用时相同。去程与回程分别设置车身和设备朝向。中间指定逆时针转 180°，第 47.81 秒进点，约 60.28 秒进入角度容差，期间车心偏移 7.81 mm。转动中的角差表示距离目标还差多少角度。视频单独展示右侧方案。"),
 ("entry","进点前稳住车头　转向起算时的误差","P10_1148306__fresh_join__1149701","X17M","X17A",14.68,"body","两侧强制区均满足要求。左侧第一次到达拐点 50 毫米内时，车头相对旋转起始姿态偏了 3.54°。右侧把未完成的同向转动放到该点，进点偏差 0.05°。曲线显示当前控制参考误差，进点误差由独立的顺序判据计算。这是针对已知失败的回归。"),
 ("coverage","丢失匹配　只有有效测距不同","P10_1148304__fresh_join__1149701","X17A","X34A",17.02,"age","两侧共享原始路径、姿态规划、初态和安装角标定。左侧在 17.02 秒失去有效观测、20.12 秒停稳交权，仍算任务失败。右侧把仿真有效测距从 1.7 米扩大到 3.4 米，44.10 秒完成。没有延长 200 毫秒的有效期。"),
 ("fresh","新折线　第一段车头、第二段设备","P10_1148300__fresh_join__1149701","X17P","X17M",19.52,"speed","两侧得到相同的初态和第一帧观测。左侧边走边转，49.76 秒超时且未确认交权。右侧在原有拐点调整车头，用时 33.70 秒。请比较近停时间、车轮和出弯轨迹。"),
 ("joined","同向连续转动　在原拐点一次完成","P10_1129319__fresh_corner__1129701","X17C","X17M",22.36,"speed","两段转动方向相同。左侧在拐点转了约 110°，剩余约 49° 留给下一小段，52.04 秒超时。右侧先检查原拐点转动空间，再一次完成约 159°，39.78 秒完成并交权。两侧都是 1.7 米有效测距。这条路径参与过开发。"),
 ("bend","短段转向　从超时到交权","P10_1114229__fresh_phase__1116104","X17P","X17C",24.0,"speed","左侧试图在约 11 厘米内边走边转，51.88 秒超时且末帧未交权。右侧利用原第 3 个路径点停转约 112°，33.22 秒完成并交权。车体原线和两个强制区间均保留。"),
 ("neighbor","相同回波　同一帧使用邻束","P10_1103400__fresh_common__1105104","X17","X17P",6.90,"xy","两侧有效测距均为 1.7 米。左侧只找到 15 条弦。右侧从同一帧的邻近光束补出 28 条，共 43 条。左侧在 6.92 秒退出，右侧完成任务。图顶绿点为邻束参与更新的时刻。"),
 ("nearmiss","邻束也无法补足的方向覆盖","P10_1091213__fresh_service__1092401","Z17","Z17P",27.20,"xy","右侧在 26.70 秒恢复了一次更新，下一处虽然检出了 38 条弦，但只覆盖两个扇区，低于原门槛。27.22 秒仍请求退出。褐点表示尝试后未采用。"),
 ("newbeam","新折线　同一帧定位恢复","P10_1114203__fresh_phase__1116104","X17","X17P",3.20,"xy","第 3.20 秒收到同一帧测距。左侧有 15 条弦可用，右侧在同帧补到 28 条、覆盖 4 个扇区。有效范围、时效、速度和安全门槛相同。右侧 47.78 秒完成。"),
 ("device","10 米走廊　设备朝向右墙","DeviceRight__look_right__1046801","V17","V34",20.34,"device","第 3～7 米设备必须朝南。设备在车头左侧偏 25°，车头应为 −115°，紫色设备轴为 −90°。两次仿真仅改变有效测距，视频展示左侧 V17。"),
 ("shared","同一台雷达　向右看时的 3° 偏差","DeviceRight__same_m3__1105201","Z17","X17",20.34,"device","标称安装角 +25°，仿真实际 +22°。两侧使用同一份独立标定。左侧只校定位，车头目标仍是 −115°，实际设备误差达到 3.157°。右侧还把标定值用于车头目标，设备误差降到 0.150°。紫色为设备真实方向。"),
 ("service","新折线　多种误差下的标定对照","P10_1091200__fresh_service__1092402","V17","Z17",14.2,"body","未见折线与配对初态。坐标系偏转、测距安装角漏标 +3°、执行延迟、低摩擦和随机缺测同时存在。左侧行程结束并交权，但区间最大误差约 3.16°，右侧使用独立直线的安装角估计，最大误差约 0.13°。"),
 ("lostpair","同机折线　唯一一组从通过变成失锁","P10_1103407__fresh_common__1105103","Z17","X17",5.32,"xy","左侧设备误差峰值 2.992°，勉强通过。右侧改用同一份标定换算车头目标，运动状态随之改变，5.32 秒丢失墙面匹配，6.52 秒结束交权。两侧均为 1.7 m。下一例对同一任务单独扩大仿真有效测距。"),
 ("losscheck","同机折线　仅增加可用回波距离","P10_1103407__fresh_common__1105103","X17","X34",5.32,"xy","两侧都将独立测得的同一份安装角用于定位和目标朝向。原始路线与车头规划一致，左侧在 5.32 秒退出。右侧只增加可用回波的距离上限，未延长 200 ms 的有效期。"),
 ("miss","预检漏报　静态采样与运动观测","P10_1103400__fresh_common__1105104","X17","X34",6.92,"xy","左侧静态预检没有警告。第 6.80 秒开扫的一圈收到 209 束回波，仅剩 15 条满足连续性检查的弦，低于原下限 16 条。6.92 秒退出。右侧在相同初态和规划下单独扩大有效测距。这是 21 次失锁中预检漏掉的一次。"),
 ("rangejoint","组合扰动　静态可见与行驶失锁","P10_1091215__fresh_service__1092401","Z17","Z34",13.62,"xy","相同标定、轨迹要求与初态，仅改变有效测距上限。左侧原静态几何采样全部可匹配，带缺测的预检在第 3 段提示风险。第 13.62 秒触发保护。右侧使用 3.4 m 有效回波重新跑完全程。"),
 ("weak","陌生折线　一次缺少 18 束回波","P10_1045603__fresh_axis__1046705","V17","V34",25.22,"xy","左侧第 25.10 秒开始的扫描只能提供 2 个有效角扇区，25.22 秒已距上次有效首束 220 ms，触发退出。固定这帧运动再恢复 18 束缺失的回波，支持增至 3 个扇区。右侧全程使用 3.4 米测距。左侧仍计失败。"),
 ("veto","P9　方向不一致与提前停机","P9__rolling_mount__1053901","V17","I17",2.4,"speed","同一初态，测距安装角多出 3°。2.40 秒时右侧核对轮速与墙面位移，发现方向不一致，0.24 秒后停稳。左侧在掉头点漏过航向门槛，69.54 秒超时且未交权。两侧均失败。"),
 ("tradeoff","窄直角　方向检查带来的代价","T7A__crawl_p3__1078201","V17","D17",5.8,"speed","测距安装角真实多出 3°。本条路径没有额外的局部朝向要求。左侧通过原验收，右侧在 5.8 秒检测到真实偏差，按保守规则选择退出。同一工况下有 4 条这样的记录。"),
 ("slow","窄直角　低速下积累位移证据","T7A__crawl_m3__1078201","V17","D17",5.6,"speed","两侧平移请求都限制在 0.10 m/s。右侧累计约 0.48 m 的观测跨度后发现移动方向不一致，申请退出。左侧继续执行，终点未达标。提前退出仍计失败。"),
 ("rotary","设备朝右　独立校准测距雷达","DeviceRight__rolling_mount__1053901","V17","Z17",20.34,"device","测距雷达实际安装在 +28°，记录为 +25°。右侧只使用另一段独立直线仿真估计安装角。两侧用于执行任务的设备轴均为 +25°，与测距雷达分开。"),
 ("mount","P3　安装角漏标 3°","P3__unknown_mount__994101","J","JC",1.3,"body","扫描器实际安装角多出 3°。右侧使用独立的 2.4 米直线标定结果，只校正安装外参，未改动任务要求。"),
 ("loss","P1　测距突然中断","P1__blackout__994101","H","J",4.26,"speed","仿真 4 秒后中断全部回波。核对何时开始制动和完成交权。保护停机不视为任务完成。"),
 ("stall","短段停滞　56 毫米里的转向","P10_1024120__sweep_unknown__1026503","R","K17",15.5,"speed","左边在 56 毫米内安排 60° 的车头变化，24.66 秒时超时，未确认交权。右边把车头变化移到后续更长的自由段。测距上限都为 1.7 米，原始路径、强制姿态和安全阈值相同。"),
 ("range","新折线　墙面超出有效测距","P10_1024102__sweep_unknown__1026501","R","R34",34.92,"xy","只改变模拟测距范围，从 1.7 m 增加到 3.4 m。原始折线、墙壁和保护要求保持不变。额外回波是否可得，需在现场独立核查。"),
 ("moving","P9　扫描畸变与停稳交权","P9__rolling__1026301","U","R",17.82,"xy","第 17.82 秒，左侧距最后一次有效观测已过 220 ms，触发停车。约 0.24 秒后车体稳定，4.66 秒后确认交权。右侧执行相同任务。"),
 ("sweep","P1　一圈扫描内的车身运动","P1__rolling__1026301","U","R",5.15,"xy","每束回波的采集时间不同。左侧把所有回波当成同时取得，右侧根据轮速和角速度，将它们变换到第一束采集时的设备坐标系。"),
 ("map_new","新折线　位置与车头同转","P10_998000__check_map__1000801","S","J",7.0,"xy","轨迹与姿态在定位输入中同时旋转，单用轮速与位置增量可能互相吻合。右侧另有独立地图和墙面观测。")
]
KEYS=("tag","scene","seed","profile","method","ok","failure","elapsed_s","observed_max_deg","clearance_mm","released","abort_reason")

def rows(directory):
    q=load(directory/"verification.json")
    f=directory/"trials.csv"
    assert q["sha"]==sha(f)
    r=read(f)
    assert q["n"]==len(r)
    return r

def groups(directory,source):
    stats=read(directory/"groups.csv")
    paired=read(directory/"paired.csv")
    lookup={(x["group"],x["method"]):x for x in stats}
    out=[]
    for x in paired:
        if x["metric"]!="success_pp":continue
        g,a,b=x["group"],x["source"],x["variant"]
        if (g,a) not in lookup:continue
        order=[lookup[g,m] for m in (a,b)]
        if any(r["n"]!=x["matched"] for r in order):continue
        out.append(dict(source=source,label=CONDITIONS.get(g,g)+"　"+a+" → "+b,
                   data=[{k:r.get(k) for k in ("method","n","passed","no_handover","collision","aborts","failures")} for r in order],
                   quality=[v for v in paired if (v["group"],v["source"],v["variant"])==(g,a,b) and v["metric"] in ("elapsed_s","dense_rms_m","no_motion_s","jerk_rms_m_s3","steering_total_deg","slip_mean_m_s","clearance_mm")],
                   pair=x))
    return out

def bundle(tag,force=False):
    assert tag in registered()
    target=W/"bundle"/(tag+".js")
    if force or not target.is_file():
        target.parent.mkdir(exist_ok=True)
        target.write_text('window.cacheWall["'+tag+'"]="'+packed(tag)+'";\n')

def d2_groups():
    """D2 results remain disjoint from scans. V5 statistics take new minus reference."""
    from drawing_check import E as prior, verify as verify_first
    from tour_study import DE as tour, verify as verify_tour
    from arrival_direct import E as latest, verify as verify_entry
    labels={"nominal":"P 系列标称","regression":"T 系列回归","short_gap":"短间隔双朝向","fresh_entry":"进点转动专项","fresh_tour":"长程复合巡检"}
    result=[]
    for folder,verify in ((prior,verify_first),(latest,verify_entry),(tour,verify_tour)):
        proof=load(folder/"summary.json")
        assert proof["lock"]==verify() and proof.get("bootstrap",10000)==10000
        assert all(sha(folder/k)==h for k,h in proof["files"].items())
        pooled=read(folder/"paired.csv")
        paths=read(folder/"trials.csv")
        for p in (z for z in pooled if z["metric"]=="ok"):
            stage=p["scope"]
            group={x["method"]:x for x in proof["groups"] if x["stage"]==stage}
            quality=[x for x in pooled if x["scope"]==stage and x["subset"]=="both"
                 and x["metric"] in ("no_motion_s","elapsed_s","jerk_rms_m_s3","slip_mean_m_s","dense_rms_m","steering_total_deg")]
            starts={}
            first={(r["scene"],r["seed"]):r for r in paths if r["method"]==p["b"] and r["stage"]==stage}
            for v in paths:
                if v["stage"]!=stage or v["method"]!=p["a"]:continue
                left=first[v["scene"],v["seed"]]
                assert left["profile"]==v["profile"]=="D2"
                starts.setdefault(v["scene"],[]).append([v["seed"],left["failure"],v["failure"]])
            assert sum(map(len,starts.values()))==p["pairs"]
            label=labels[stage]+"　"+p["b"]+" → "+p["a"]
            result.append(dict(label=label,source=group[p["b"]],variant=group[p["a"]],pair=p,quality=quality,starts=starts))
    return result

def selector_results():
    from mode_study import E as folder, verify as verify_modes,OMNI
    proof=load(folder/"summary.json")
    arms=load(folder/"forks.json")
    assert proof["lock"]==verify_modes()==arms["lock"]
    assert arms["source"]==sha(folder/"summary.json")
    for block in (proof,arms):
        for k,h in block["files"].items():assert sha(folder/k)==h
    choices={}
    for r in read(folder/"trials.csv"):
        selection=choices.setdefault(r["scene"],{}).setdefault(str(r["seed"]),{})
        selection[r["method"]]=[r[k] for k in ("failure","switches","no_motion_s","elapsed_s","dense_rms_m","menu_multi_n","total_decisions")]
    assert len(choices)==30 and all(len(v)==5 and all(len(t)==6 for t in v.values()) for v in choices.values())
    compared=[q for q in read(folder/"paired.csv") if q["b"]==OMNI]
    return dict(groups=proof["groups"],fits=proof["fits"],gate=proof["gate"],forks=arms["groups"],
                paired=compared,starts=choices)

def wheel_results():
    """The dashboard never counts repeated identical inputs as additional physical launches."""
    import wheel_spec as q
    report=load(q.E/"summary.json")
    verify=load(W/"evidence"/"steering"/"verification.json")
    assert report["lock"]==q.verify() and report["paired"]==2030 and verify["n"]==300
    for file,h in report["files"].items():assert sha(q.E/file)==h
    diffs=read(q.E/"paired.csv")
    data=read(q.E/"trials.csv")
    by_tag={x["tag"]:x for x in data}
    titles={q.NEW:"新复合巡检",q.t.FRESH:"上一组复合巡检","nominal":"P 系列标称","regression":"T 系列回归",
            "short_gap":"短间隔双朝向","fresh_join":"短间隔双朝向","fresh_entry":"进点转动专项"}
    rows=[]
    for stage in titles:
        for profile in (q.SCAN,q.D2):
            group=[v for v in report["groups"] if v["stage"]==stage and v["profile"]==profile]
            if not group:continue
            a,b=q.AFTER[profile],q.BEFORE[profile]
            assert [r["method"] for r in group]==[b,a]
            measured=[v for v in diffs if v["scope"]==stage and v["a"]==a]
            primary=next(v for v in measured if v["metric"]=="ok")
            keys=("elapsed_s","no_motion_s","rotating_s","xy_still_s","jerk_rms_m_s3","slip_mean_m_s","steering_total_deg",
                  "dense_rms_m","swing_120_n")
            quality=[v for v in measured if v["subset"]=="both" and v["metric"] in keys]
            assert len(quality)==len(keys)
            matched={}
            for v in data:
                if v["stage"]!=stage or v["method"]!=a:continue
                left=by_tag[v["match_tag"]]
                assert left["method"]==b and left["initial_sha"]==v["initial_sha"]
                matched.setdefault(v["scene"],{})[str(v["seed"])]=[v["extra_turns"],*[
                   [r["tag"],r["failure"],r["elapsed_s"],r["no_motion_s"],r["xy_still_s"],r["released"]] for r in (left,v)]]
            assert sum(len(s) for s in matched.values())==primary["pairs"]==group[0]["n"]
            label=titles[stage]+" · "+("精确定位" if profile==q.D2 else "同机 1.7 m")
            rows.append(dict(label=label,stage=stage,profile=profile,groups=group,pair=primary,quality=quality,starts=matched))
    assert len(rows)==10
    return dict(arms=rows,gate=report["decision"],diagnosis=[x for x in verify["groups"] if x["kind"]=="all"],
                launches=report["new_runs"],references=report["references"],unchanged=report["identical"])

def main(a):
    from replay_wall import cp,dp
    dp.verify()
    cp.verify()
    if a.preview:
        tmp=W/"scratch"/"recheck"
        trials=rows(tmp)
        choices=groups(tmp,"H")
    else:
        from insights import collect,DEST
        trials=collect()
        choices=groups(DEST,"full")
        assert {x["tag"] for x in trials}==set(registered())
    index={q["tag"]:q for q in trials}
    assert len(index)==len(trials)
    order=["fresh_join","fresh_entry","fresh_tour","fixed_body","fixed_shared","fresh_corner","fresh_phase","fresh_common","same_m3","same_p3","same_zero","fresh_service","fresh_axis","joint_drive","look_right","rolling_mount","check_p3","check_m3","crawl_p3","crawl_m3","check_yaw","check_map","check_nominal","ahead","critical","unknown_mount","sweep_unknown","rolling","typical","jump","rotated_map","d3","blocked","fresh_yaw","fresh_map","fresh_nominal"]
    def order_key(entry):
        p=entry["pair"]
        group=p["group"]
        first={"fresh_tour":("X17P","X17A"),"fresh_entry":("X17M","X17A"),"fresh_join":("X17P","X17M"),"fixed_body":("Z17M","Z34M"),"fixed_shared":("X17M","X34M"),"fresh_corner":("X17P","X17M"),"fresh_phase":("X17","X17P"),"fresh_common":("Z17","X17"),"fresh_service":("V17","Z17"),"check_yaw":("H","J")}
        fav=("Z17","X17") if group.startswith("same_") else first.get(group,("J","JC"))
        return (order.index(group) if group in order else 100,(p["source"],p["variant"])!=fav)
    choices.sort(key=order_key)
    cases=[]
    include=set()
    for name,title,base,left,right,time,metric,lead in EXAMPLES+([] if a.preview else EXTRA):
        tags=[base+"__"+m for m in (left,right)]
        include.update(tags)
        cases.append(dict(id=name,title=title,tags=tags,at=time,metric=metric,lead=lead,
                          movie=name if (W/"movies"/(name+".mp4")).is_file() else None))
    if not a.preview:
        for name,title,scene,at,metric,note in (
            ("midscan","横移中断流　制动与交权","DeviceRight",22.22,"speed","两侧都用 V17，右侧在 22.08 秒完全失去回波。保留这一圈前 80 ms 的实测回波。22.22 秒请求退出，3.68 秒后确认交权。"),
            ("spinloss","掉头中断流　原地制动","P8",24.22,"body","右侧在顺时针掉头过程中失去全部回波。24.22 秒请求退出，3.10 秒后确认交权。两次仿真在故障前使用相同的输入。")):
            tags=[f"{scene}__{condition}__1065101__V17" for condition in ("check_zero","blank_80")]
            include.update(tags)
            cases.append(dict(id=name,title=title,tags=tags,at=at,metric=metric,lead=note,movie=None))
        for scene,profile in (("P1","blackout"),("P1","unknown_mount"),("P1","known_mount"),("P1","no_echo")):
            include.add(f"{scene}__{profile}__994101__J")
    if not a.preview:assert include<=set(index)
    for tag in sorted(include):bundle(tag,a.force)
    summarised=[[q.get(k) for k in KEYS] for q in trials]
    info=dict(names=LABELS,conditions=CONDITIONS,reasons=FAILURES,cases=cases,runs=summarised,
              keys=KEYS,comparisons=choices,direct=[] if a.preview else d2_groups(),selectors=None if a.preview else selector_results(),
              wheels=None if a.preview else wheel_results(),offline=sorted(include),preview=a.preview)
    jsfile(W/"catalog.js","WALL",info)
    print("Dashboard",len(index),len(choices),len(include),len(cases))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preview",action="store_true")
    p.add_argument("--force",action="store_true")
    main(p.parse_args())
