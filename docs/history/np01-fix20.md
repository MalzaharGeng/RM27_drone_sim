# NP-01 FIX20 高度参考修复

PX4 高度参考复位时同号平移 `ref_z += delta_z`；复位计数只消费一次。真实爬升仍检查高度边界。生产路径用旧日志回放，正常冷启动 3/3 通过；中断专项缺 C9 证据。

[回放样本](../../tests/fixtures/fix20) · [验收记录](../verification/20261116/SYNC_VALIDATION.md)

[整理前的完整记录](https://github.com/MalzaharGeng/RM27_drone_sim/blob/f540061aa20f58c3221206762e25d13da22a9fa5/wb_handoff_20261114/workpkg_20261115/newpkg_fix20/NP01_FIX20_REPORT.md)保留原始命令、参数和判断过程。
