# `jia_motor` 主机测试

这些文件在电脑上模拟最小 HAL，不占 STM32 资源、不烧录。`mocks/stm32f1xx_hal.h` 只供本目录主机测试使用，**不要加入固件 include 路径**。

在仓库根目录用普通 GCC/Clang 执行（Linux/macOS 把输出扩展名 `.exe` 去掉即可；命令名按本机可能是 `gcc`/`cc`）：

```sh
mkdir -p build_host_test
gcc -std=c11 -O2 -Wall -Wextra -Werror \
    -I Core/Tests/mocks -I Core/Src \
    Core/Src/jia_motor.c Core/Tests/mock_hal.c Core/Tests/test_jia_motor.c \
    -lm -o build_host_test/jia_motor_tests.exe
./build_host_test/jia_motor_tests.exe
```

期望输出：`jia_motor host tests: 253 checks, 0 failures`。

测试通过只证明状态机、GPIO/CCR 写入值、回绕/RPM 计算和 PID 数学符合设计；不证明真实电机极性、编码器电气兼容、PID 稳定性或已烧录。`build_host_test/` 不需要提交（各人本地生成即可）。
