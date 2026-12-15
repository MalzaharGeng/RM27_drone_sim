# f04 组合航线 SITL 基线（2026-12-15）

`allroutes01` 使用原 a07 节点、ORB-SLAM3 b04、Gazebo Ogre、PX4 SITL 和 `full_nested_tag`，以 `RM27_ALL_ROUTES=1` 启用组合航线。匹配无动力预检及有动力整轮独立审计均为 **PASS**。原地图复飞、前视与下视 Tag 交接、ToF 双阶段和两次停桨通过，H 台落点水平误差 **1.21 mm**。仿真网络只使用环回接口；本轮没有连接真机。 独立冷启动的 `allroutes03` 用仓库中的实现再次通过匹配无动力预检和有动力整轮审计；ToF 两阶段通过，H 台落点水平误差 **3.07 mm**。

| 区间 | allroutes01 | 仓库代码复验 allroutes03 |
| --- | ---: | ---: |
| H 台真实离台 → VIBA2 完成、PX4 融合稳定并进入位置控制 | 19.67 s | 20.73 s |
| `OUTBOUND` → 板前悬停 | 36.56 s | 36.62 s |
| 真值开始朝板前持续平移 → 板前悬停 | 31.55 s | 31.58 s |
| `OUTBOUND` → 完成原有 5 s 板前悬停确认 | 41.60 s | 41.66 s |
| `RETURN_ROUTE` → 首个有效前视 Tag 曝光 | 22.00 s | 21.84 s |
| 真值开始持续往回平移 → 首个有效前视 Tag 曝光 / 引导接管 | 20.84 s / 21.23 s | 20.83 s / 21.17 s |
| `RETURN_ROUTE` → 下视 Tag 确认并开始下降 | 38.64 s | 38.38 s |
| 开始掉头 → 前视 Tag 接管 | 40.63 s | 40.67 s |
| Start → H 台最终停桨确认 | 177.54 s | 181.29 s |

离台用 Gazebo 真值相对于解锁前静止高度首个持续 0.25 s 的 5 mm 上升；位置接管核对 PX4 ULog、Offboard 位置标志及 EV 位置、速度、高度融合。方向性平移用相对阶段锚点累计 20 mm 位移且对应轴速度至少 0.03 m/s，并持续 0.20 s。去程平移从完成南移后朝板前飞算起；返程从掉头完成后朝 H 台移动算起。首次识别取姿态解算通过且型号、地标匹配的前视 Tag 曝光时间，引导接管取控制器实际使用事件。首轮 VIBA2 实际求解 211 ms（本机单调时钟）。

去程合并爬升和南移、低速连续通过南侧出口，长直段水平速度设定为 0.75 m/s。返航复飞中段垂向设定 0.28 m/s，首尾保留 0.22 m/s；原定位、下视运动和刹停余量条件均满足时掉头基准上限为 0.18 rad/s，其余仍为 0.14 rad/s；爬升和平飞使用有静态扫掠记录的连接段。保留板前驻留、H 台接地和精降判据。改变的 8 段都通过冻结网格的静态扫掠；这不代替动态避障或真机验证。

`RM27_ALL_ROUTES` 默认关闭；[12 月 8 日双轮 ToF 基线](../f04_20261208/README.md)与默认 r03 单程仍保留。详见[复飞命令和匹配要求](../../../experiments/hpad_joint_20261123/relaunch_sitl_20261130/stage2/REPRODUCE.md#组合航线与去返程计时)。

## 证据和复算

[匹配无动力审计](flight_audit.json) · [有动力整轮审计](continuous_audit.json) · [计时 JSON](timing.json) · [首轮原始记录](record.tar.gz)

[复验无动力审计](repeat/flight_audit.json) · [复验整轮审计](repeat/continuous_audit.json) · [复验计时](repeat/timing.json) · [复验原始记录](repeat/record.tar.gz)

原始记录保留本轮实际命令、PX4 ULog、Gazebo 真值、控制器和 Tag 日志、外部视觉抓取、几何证书、构建清单及该轮冻结源码。代码合入仓库时只把组合设置限于显式开关，保留启用后的动作数值。通过的旧日志不覆盖；复审在临时目录写新审计。需要 Python、NumPy、pyulog。

~~~bash
set -e
cand=experiments/hpad_joint_20261123/relaunch_sitl_20261130
records=docs/verification/f04_20261215_combined
(cd "$records" && sha256sum -c SHA256SUMS)
work=$(mktemp -d)
for suffix in 01 03; do
  evidence="$records"
  if [ "$suffix" = 03 ]; then evidence="$records/repeat"; fi
  tar -xzf "$evidence/record.tar.gz" -C "$work"
  dry="$work/direct_f04_continuous_dry_20261215_allroutes$suffix"
  live="$work/direct_f04_continuous_live_20261215_allroutes$suffix"
  python3 -B "$cand/audit_f04_run.py" "$dry"
  python3 -B "$cand/stage2/continuous_audit.py" "$live"
  python3 -B "$cand/analysis/audit_all_routes_timing.py" "$live" > "$work/timing.json"
  cmp "$evidence/timing.json" "$work/timing.json"
done
~~~
