# v8.2 比赛就绪版：修复避障重复计数（严格 1 障 1 计）

基于 `v8.1`（保留 `v8.0` 与 `v8.1` 原档不动）：

- 将 `g_avoid_count++` 移至 `AVOID_START` 唯一入口，每次新避障严格只计 `1` 次，彻底修复 `AVOID_OVERSHOOT -> AVOID_ALIGN` 重试导致的重复累加 Bug；
- 第 4 次避障回到赛道满 `1000 ms` 后再关闭避障、降速 `400‰` 并开启终点 T 锁刹。

烧录命令：`python3 tools/flash_version.py 8.2`
