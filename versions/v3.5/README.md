# v3.5 主动避障测试版

主控从 v3.4.2 派生，相机沿用 v3.4.1 的分类器和 v3.4 模型，监控从 v3.4 派生。2026-12-13 已部署，尚未验证实车全程。

- 外绕轮差峰值 775、原弧 5600 脉冲保持不变，在相位 50% 插入 870 脉冲零目标轮差段，按历史 87 tick/cm 约 10 cm。弧形进度不触发完成。先见全白，再在相位至少 50% 后连续两次有效下视压线才恢复循迹。到 75% 转入找线，3 秒后追加 1.6 秒反向扫线，仍未找到则停车。探头提前压线可能提前结束延长段。
- 复核最多 1.6 秒。允许重新关联距离相近的同侧已确认目标。原锁定距离大于 14 cm，双轮安静、连续六个新帧无候选且视觉和下视线路可靠时可低速恢复。极侧窄小不确定目标首帧先限速，不确定近险持续则保留制动。普通丢线先保持方向，视觉可信时允许更长领回，超出基本窗口追加最多约 0.8 秒低速扫线。全程不倒车，通信超时或传感器故障锁停。
- B1 启动，再按请求锁停。测试前先关闭动力复核，再架空检查。监控在根目录运行 python3 tools/monitor_line_follow.py --verbose --scenario obstacles。Ctrl+C 只结束录像。录制期间仅保存标注帧及 CSV，旧记录不动。绿线为估计车宽，黄线为标定距离，粉点和青线为识别到的路线，橙框为候选，红框为已确认目标。
- 设备服务 maix-vision-v2.service 使用 /etc/systemd/system/maix-vision-v2.service.d/35-lcd.conf，原桌面 launcher.service 已停止并禁用自启。要恢复桌面，先关动力，然后在相机 shell 运行下列命令。此操作会停止视觉服务。

```sh
systemctl disable --now maix-vision-v2.service
systemctl enable --now launcher.service
```

重新使用车载显示时，关动力后在相机 shell 执行

```sh
systemctl disable --now launcher.service
systemctl enable --now maix-vision-v2.service
```
