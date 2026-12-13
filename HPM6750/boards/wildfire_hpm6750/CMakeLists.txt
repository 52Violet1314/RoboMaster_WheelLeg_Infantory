# 野火 HPM6750 开发板板级支持
#
# 只有最基础的板级代码（时钟树 / 引脚 / 延时 / PMP），
# 外设驱动全部放在工程根目录的 bsp/ 下（面向对象封装）。

sdk_inc(.)

sdk_src(pinmux.c)
sdk_src(clock.c)
sdk_src(board.c)
