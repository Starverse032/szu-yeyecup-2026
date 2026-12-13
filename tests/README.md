# 离线测试

在仓库根目录运行。无需连接小车，不打开串口。

## Python

使用常规 CPython 3.10 或更新版本，只依赖标准库。无需安装 MaixPy，也不用编译视觉动态库。

```sh
python -B -m unittest discover -s tests -v
```

四项测试覆盖固定消息向量及序号回绕、年龄与会话号边界、自动停车标记，以及模拟相机预热、串口忙和应用退出。成功时显示 `Ran 4 tests` 和 `OK`。

## 可选：主机 C99

使用本机 C 编译器，不要定义 `NDEBUG`，否则断言会被移除。可将 `cc` 换成 `zig cc`。以下为 POSIX shell 示例：

```sh
mkdir -p build
cc -std=c99 tests/offline.c firmware/control/v31_control.c -o build/offline
./build/offline
```

C 测试把与 Python 相同的固定帧送入主控解析器，再翻转一位验证 CRC 拒收；另检查语音帧间隔和控制器等待启动、停止时的输出。成功时无输出，退出码为 0。

这些检查只覆盖协议与部分状态转换，不执行图像识别、中断或电机驱动，无法证明实车循迹效果和停车距离。
