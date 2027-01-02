从站演示
===========================

以下示例按从站类型组织。先按 :doc:`quickstart` 启动主站，再用 ``ethercat slaves -v``
核对从站索引、厂商 ID（VID）和产品 ID（PID）。示例使用索引 0，连接多个从站时请按实际位置调整。
``ethercat start`` 会为总线上的所有从站查找配置，启动前请确认所有设备均可安全进入 OP。

.. _hpmicro-io-slave:

HPMicro IO 从站示例
-----------------------

MCU 和 Windows 主站共用 ``src/ec_slave_table.c`` 中的 HPMicro IO 从站 PDO 映射
（VID ``0x0048504D``，PID ``0x00000001`` / ``0x00000002`` / ``0x00000005``）。
以下命令适用于两种主站。假设 IO 从站的索引为 0，启动后先确认从站进入 OP，再读取过程数据。

.. code-block:: text

    ethercat start 1000
    ethercat slaves
    ethercat wc
    ethercat pdo_read -p 0
    ethercat stop

``ethercat pdo_read`` 显示主站的输入和输出缓冲区。输出内容取决于主站应用的 ``ec_pdo_callback`` 实现。

HPMicro 和 Windows 主站共用 ``demo/slave_demo/hpm_slave_demo.c`` 中的 IO 回调和 CiA402 电机控制逻辑。
从站进入 OP 后，PID 为 ``0x00000001`` 和 ``0x00000005`` 的 IO 从站会将 32 位输入回写到输出。
PID 为 ``0x00000002`` 的从站共用 PDO 映射，但不执行自动回写。回写代码如下。

.. code-block:: c

    uint32_t value = EC_READ_U32(input);
    EC_WRITE_U32(output, value);

如果需要测试固定输出，可将 IO 分支的上述处理替换为：

.. code-block:: c

    EC_WRITE_U32(output, 0x00000001U);

重新编译运行后，通过 ``ethercat pdo_read -p 0`` 查看输出区，固定值 1 的字节序列为
``01 00 00 00``。``output`` 为主站发送给从站的数据，``input`` 为从站返回给主站的数据。

HPMicro CIA402 电机从站示例
--------------------------------

示例支持 HPM CIA402 从站（VID ``0x0048504D``，PID ``0x00000003`` / ``0x00000004``），支持 CSV / CSP。

- ``motor_control -p <idx> <0|1>``：关闭或使能电机。命令仅更新 enable 变量。回调在 disable 时直接发送 Disable voltage；enable 时才按状态字依次发送 Shutdown、Switch on、Enable operation，遇到 Fault 时发送一次 Fault reset。关闭时保留速度和位置指令。
- ``speed_control -p <idx> <value>``：设置 CSV 目标速度（0x60FF），支持有符号 32 位整数。
- ``position_control -p <idx> <value>``：设置 CSP 绝对目标位置（0x607A），支持有符号 32 位整数。

在 HPMicro 串口 Shell 或 Windows 的 ``CherryECAT>`` 提示符下直接输入以上命令，无需添加 ``ethercat`` 前缀。
Windows 下输入 ``help`` 可查看命令格式。每次在 Windows 上重新启动 PDO 时，示例会清除上一次通信的使能状态和目标值。
请先核对从站状态及 ``0x6061`` 的模式反馈，再使能电机。

在使用 CSV / CSP 时，需要在 preop 模式下设置 ``0x6060`` 工作模式，8 表示 CSP，9 表示 CSV。使用 ``coe_write`` 写入。完成命令如下：

CSV 示例（``0x6060 = 9``，``ethercat start`` 的模式参数为 2）：

.. code-block:: text

    ethercat coe_write -p 0 6060 00 09
    ethercat start 1000 2
    ethercat coe_read -p 0 6061 00
    motor_control -p 0 1
    speed_control -p 0 100
    ethercat pdo_read -p 0
    speed_control -p 0 0
    motor_control -p 0 0
    ethercat stop

读取的 ``0x6061`` 应为 ``09``。``speed_control`` 设置目标速度，不能代替 ``0x6060`` 的模式设置。

CSP 示例（``0x6060 = 8``，``ethercat start`` 的模式参数为 1）：

.. code-block:: text

    ethercat coe_write -p 0 6060 00 08
    ethercat start 1000 1
    ethercat coe_read -p 0 6061 00
    motor_control -p 0 1
    position_control -p 0 1000
    ethercat pdo_read -p 0
    motor_control -p 0 0
    ethercat stop

读取的 ``0x6061`` 应为 ``08``。切换模式前先关闭电机并执行 ``ethercat stop``，
回到 PREOP 后重新写入 ``0x6060``，再使用对应的模式参数启动通信。
