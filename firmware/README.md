# STM32F103C8T6 底盘固件 · v3.3.3 P1300/1000

脚本只编译和比对，不连接设备，也不烧录。

## 准备依赖

- Python 3.9 或更新版本，仅用标准库。
- Arm Compiler 6.7（参考环境为 Windows 下的 Keil MDK 5.24，使用 MicroLIB）。需要同一套工具中的 `armclang`、`armasm`、`armlink` 和 `fromelf`。
- 自行准备 STM32F103xB 的 STM32CubeF1 工程，选择 MDK-ARM 启动文件。参考工程使用 CMSIS Core(M) 5.1、STM32F1 设备头文件 4.3.5。仓库不分发厂商 SDK、启动代码或编译器。

将外部工程放在仓库外。以下列出关键路径；两个 Include 目录还需要保留它们引用的其他头文件：

~~~text
cube-f1/
├── Drivers/CMSIS/Include/core_cm3.h
├── Drivers/CMSIS/Device/ST/STM32F1xx/Include/stm32f1xx.h
├── Core/Src/system_stm32f1xx.c
└── MDK-ARM/startup_stm32f103xb.s
~~~

确认外部启动文件的栈为 4096 字节（`Stack_Size EQU 0x1000`），堆为 512 字节（`Heap_Size EQU 0x200`）。默认生成的栈可能不同，会改变初始栈指针及 HEX。无需 HAL、Cube 生成的 main.c 或其链接脚本。

## 离线构建

从仓库根目录运行。将示例中的外部工程和编译器目录替换为实际路径：

~~~powershell
python -B firmware/build.py --project ../cube-f1 --bin ../ARMCLANG/bin --out ../build-v333 --verify
~~~

如果工具已在 PATH 上，可省略 `--bin`。每次指定一个不存在的输出目录。脚本生成 `Motor_Test_v333_sprint.hex`、`.axf` 和 `.map`；后两者含调试信息或本地路径，不要上传。

`--verify` 要求整个 Intel HEX 文件与参考版本一致，不一致时返回非零状态。排查时优先核对工具版本、启动文件的栈和堆、CMSIS 版本及编译宏。仅想查看其他环境的编译结果可以去掉该参数，脚本仍会显示差异。

| 参考项 | 值 |
| --- | --- |
| control/v31_control.c SHA-256 | `2db968e13eb89a4f3f2b00f4219b05298405f683ce34bf1ac045015744020089` |
| HEX 文件 SHA-256 | `4af5de70367fdba4a82d816b8856a093bba42b2533725e6549e37a860bd2b4bf` |
| 按地址升序提取的连续载荷 SHA-256 | `6a0f0b9885be6f1512def6e3975c525fa0a2a9973d871a465e056c96bbc2a17b` |
| 参考载荷 | 15,136 字节，`0x08000000` 至 `0x08003B1F`，页 0–14 |
| 外部 system_stm32f1xx.c SHA-256 | `6f13b57054f33b4dcb8f3f23fa05b2942d9dca8abd9a2a08ecde6f99693505a5` |
| 外部 startup_stm32f103xb.s SHA-256 | `e0dc3b091db121a44bf35d89d83e92ba2b82a763803b755b26dd7521f2fe8a39` |

`guard_18k.sct` 只为程序预留前 18 KiB Flash 和 20 KiB SRAM。链接边界不等于烧录器的擦除边界。禁止全片擦除，保留第 63 页（`0x0800FC00`）的标定数据。

## 阅读顺序

1. [board/v31_wire.h](board/v31_wire.h) 解析视觉数据，检查 COBS、长度、协议号 `0x31`、CRC 和字段范围。[board/voice.h](board/voice.h) 单独解析语音模块的启动、停止帧。
2. [board/board_main.c](board/board_main.c) 负责外设和中断。TIM1 周期性调用控制器并更新驱动输出；停止请求可以直接切断输出。
3. [control/v31_control.c](control/v31_control.c) 与 [控制器头文件](control/v31_control.h) 包含定点控制、弯道状态与停车逻辑。文件名保留早期接口名，实际版本由源码和 [build.py](build.py) 的编译参数共同决定。本版沿用 A1550 的横向修正，使用 `V332_MODE=1` 和 `V332_MM=72`，横向参考修正到 1550 mm 时退至零。72 是调节参数，不代表车身实际右移 72 mm。省略这两个宏会关闭该修正。构建固定为 `V31_BOARD_CHAR=0`，不需要另一个标定模式的头文件。

## 首弯限速 P1300/1000

`V333_B1=2` 启用首弯前限速。仅在首段里程有效、尚未完成转弯且未进入终点处理时，首段行程达到 1300 mm 后，将目标速度限制在 1000 mm/s 以内。若估算速度比此时的目标速度高出超过 65 mm/s，则请求双轮制动。这里的 1300 mm 是从首段起点算起的行程，不是距弯道的剩余距离。

`V333_B3=0` 不启用第三弯的额外间距修正。源码默认的 `V333_B1=0` 不会启用首弯限速；复编时应保留脚本中的完整宏配置。
