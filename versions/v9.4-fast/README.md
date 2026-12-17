# v9.4-fast 高速冲分版：1000‰ 直道抑摆 PD 调优

基于 `v9.0-fast`（保留 `v9.0-fast` 原档不动）：

- `LINE_CONTROL_KP`：`340 -> 260`（降低直道小偏差转向敏感度，消除过纠）；
- `LINE_CONTROL_KD`：`340 -> 420`（增强微分阻尼，压制 `1000‰` 高速直道摆头）；
- 其余速度、避障与终点参数与 `v9.0-fast` 完全一致。
- **一键烧录**：`python3 tools/flash_version.py 9.4-fast`
