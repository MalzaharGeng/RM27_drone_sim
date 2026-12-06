# f04 复飞、Tag 精降与 ToF 验收

| 验证对象 | 结论 | 证据 |
| --- | --- | --- |
| 独立嵌套 Tag 精降 | 通过。水平误差约 2.17 mm，正常接地解武 | [独立审计](runs/direct_f04_continuous_live_20261205_nested_tag_01/continuous_audit.json) · [原始数据](runs/direct_f04_continuous_live_20261205_nested_tag_01/record.tar.gz) |
| 连续任务，无动力 | 通过。一次 Start，进入并释放 Offboard；3,193 组四路电机样本全部归零 | [无动力审计](runs/direct_f04_continuous_dry_20261207_ready01/flight_audit.json) · [原始数据](runs/direct_f04_continuous_dry_20261207_ready01/record.tar.gz) |
| 连续任务，有动力 | 本批未确认通过。12 月 6 日第 04 轮在板前降落日志序列化处退出，修复后只完成无动力预检 | [第 04 轮审计](runs/direct_f04_continuous_live_20261206_full_nested_tag_04/continuous_audit.json) · [原始数据](runs/direct_f04_continuous_live_20261206_full_nested_tag_04/record.tar.gz) |
| ToF 仿真测距 | 30 cm 与 50 cm 定距合格。回放拒绝了 22 条盲区内误读的地面回波 | [测距台架](runs/tof_bench_20261206_03/bench_audit.json) |
| ToF 整机 | 两轮收到测距，均在定位预检超时。第 01、02 轮分别有 2,816 和 2,092 组四路全零电机样本 | [第 01 轮](runs/direct_f04_continuous_dry_20261207_tof_aid01/flight_audit.json) · [第 02 轮](runs/direct_f04_continuous_dry_20261207_tof_aid02/flight_audit.json) |

[运行索引](index.csv)覆盖本机候选的 189 个目录。[原始文件清单](raw_inventory.json)列出可供调取的主要信号、字节数和 SHA-256。小型审计、版本信息和清单保留在各运行目录；六轮代表性证据另附压缩包，包括该轮实际存在的 ULog、真值、过程日志及冻结源码归档。未打包的原始记录保留在采集工作区。

复审通过的精降轮（在仓库根执行）：

~~~bash
cand=experiments/hpad_joint_20261123/relaunch_sitl_20261130
records=docs/verification/f04_20261207
(cd "$records" && sha256sum -c SHA256SUMS)
work=$(mktemp -d)
id=direct_f04_continuous_live_20261205_nested_tag_01
tar -xzf "$records/runs/$id/record.tar.gz" -C "$work"
mv "$work/$id/continuous_audit.json" "$work/original-audit.json"
python3 -B "$cand/stage2/continuous_audit.py" "$work/$id"
~~~

审计脚本输出新报告，原压缩包不变。历史 PASS 绑定压缩包内当时的源码，不能证明当前候选完成了同样的飞行。
