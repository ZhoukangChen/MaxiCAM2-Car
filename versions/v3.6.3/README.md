# v3.6.3 可调绕行测试版

以 v3.6.2 为基准，沿用相机 v3.5。车轮架空，关闭 AT8236，退出旧串口监控，在项目根目录分步运行。

```sh
python3 tools/flash_arc.py
python3 tools/monitor_line_follow.py --nominal-base 850 --verbose --scenario obstacles
```

输入 60–100 的整数，默认 80，步长建议 5。可用 `python3 tools/flash_arc.py 80 --build-only` 仅编译。幅度同时缩放编码器目标轮差 775 和搜索偏置 145，保留前进段 870 ticks。100 仍含新回线逻辑。每次独立构建，版本形如 3.6.3-a80，备份前两个 Flash 扇区到 firmware/local-backups。烧录脚本绑定本车 ST-LINK。确认待机、零输出和视觉通信后再准备起跑。

20:06 第二次右绕回切时横扫全黑后丢线，地面弱候选触发 urgent，最终 lost_id。横扫至少七黑且恢复循迹后向绕出侧纠偏最多 250 ms，居中提前退出。近障保护保持不变，地面误检仍可能发生。参数为初值，未烧录。
