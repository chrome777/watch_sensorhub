CM33库编译条件：

1.编译环境为asr-linux-cm33(3606 arm evb)
2.Malloc和Free需要no default function。供asr替换自己的实现。
5.asr-linux-cm33 need use #if defined (__GNUC__)

1.asr-linux-cm33库文件：libsensor_cm33.a
用于evb板子的，交叉编译器，在linux上编译cm33的版本。cm33跑的是32位指令。

GNU Arm交叉编译工具下载地址：
https://developer.arm.com/tools-and-software/open-source-software/developer-tools/gnu-toolchain/gnu-rm/downloads

GNU Arm Version:10.3-2021.10

编译的参数为：
Os -mthumb -fdata-sections -ffunction-sections -mcpu=cortex-m33 -mfloat-abi=hard -fno-common -fno-builtin -fno-strict-aliasing -Wall -fsigned-char -fstack-protector-all -std=c99


CR5库编译条件：
提供方：原相
AE：杨春绵

arm-ds5.0, armcc(3607 cr5)

1.编译环境为:
  Arm Development Studio

2.编译器版本为
  Arm Compiler 5.06u7

3.编译参数为
  armcc.exe --cpu=Cortex-R5 --fpu=softvfp --thumb --littleend --apcs=interwork -O2 --md --depend_format=unix_escaped --no_depend_system_headers -c
