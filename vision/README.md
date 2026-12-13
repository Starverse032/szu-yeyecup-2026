# MaixCAM 视觉端 · v3.2.6

视觉端输出车道、前方边界和终点观测，不直接控制电机。应用版本以 `app.info` 为准；`main.py` 首行的 v3.2.5 是沿用的说明，`v310`、`v250` 是保留的接口名。公开版仅将 `app.yaml` 的作者字段匿名化，未修改应用逻辑。

## 从源码构建

电脑端需要 Python 3.9+ 和 Zig **0.14.1** 完整发行包（可执行文件旁有 `lib/include`）。将 Zig 加到 PATH 后，从仓库根目录运行：

```sh
python -B vision/build.py
```

也可用 `--zig` 指定可执行文件，`--out` 指定输出父目录。脚本不联网，不连接设备。默认输出 **`vision/build/yeyecup_v326/`**，已有同名目录时不会覆盖。重复构建可用 `python -B vision/build.py --out vision/build/recheck`。

脚本把 `v310_vision.c` 编译为 Linux RV64 IMAFDC、LP64D、musl 目标的共享库，再与 Python 文件和应用元数据一起打包为目录。参考构建的 `libv310_vision.so` 无 `DT_NEEDED`，SHA-256 为：

```text
0d4247704192d5f9348b7d7a11becf5873ca499b50196611245f2763eff97f44
```

这是库的校验值，不是整个目录的校验值。修改标定或编译选项后需重新验证，不能沿用此值。

## 部署与核对

1. 目标是带 MaixPy（`maix`、CPython `ctypes`、POSIX 串口）的 RV64 MaixCAM，不是桌面 Python。首次联调先断开电机电源，断电接线，确认串口电平兼容并共地。使用 A19 / UART1_TX → STM32 PA3 / USART2_RX，115200 8N1，单向发送。
2. 退出旧应用并备份已有同名目录。复制**构建结果**到设备的 `/maixapp/apps/yeyecup_v326/`，目录内应直接包含 `main.py` 和 `libv310_vision.so`。仅复制源码目录会缺少共享库。保证应用文件可读、目录可进入，日志目录 `/maixapp/share/yeyecup_v326/` 可写。核对设备上的共享库哈希。
3. 首次可在设备终端运行 `python3 -B /maixapp/apps/yeyecup_v326/main.py`。不要同时从启动器运行第二个实例。如需启动器入口，使用设备的应用管理流程注册 `app.info` 中的 ID、入口和图标；不要用本应用的元数据覆盖系统应用列表。
4. 观察新生成的 `frames_*.csv`，检查 `seq`、`quality`、`age_ms` 和 `dropped`。日志仅记录本地发送过程，不能证明 MCU 收到了帧，更不能证明停车成功。

## 阅读代码

- [main.py](yeyecup_v326/main.py) 请求 320×240、30 FPS 的 NV21 帧，预热 15 个有效帧后再处理。[v310_native.py](yeyecup_v326/v310_native.py) 检查每帧 115200 字节、ABI `0x31001` 和 12 字节输出结构。
- [v310_vision.c](v310_vision.c) 中 `v250_vision_reset` 预计算像素映射，`v310_process` 输出观测。投影系数已编入 C，非运行时读取的 JSON。相机高度、俯仰或支架改变后，应重新标定并复核车道宽度。
- [protocol_v31.py](yeyecup_v326/protocol_v31.py) 将观测编码成 `0x31` 帧：20 字节原始数据（含 CRC16），经 COBS 编码后加零分隔符，共 22 字节。对应解码见 [v31_wire.h](v31_wire.h)。不能和 `0x24` 接收端混用。
- [config.json](yeyecup_v326/config.json) 默认允许自动停车提示。若要关闭，用同目录的 `config_finish_false.json` 替换**部署副本**的 `config.json`，再重启应用。是否执行停车由 MCU 决定。`exposure_bound_ms` 的 85 ms 是配置的传感器交付时间上界，不是相机实测曝光时间。
