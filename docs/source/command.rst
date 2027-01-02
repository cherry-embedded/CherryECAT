命令行使用
===========================

按 :doc:`quickstart` 启动主站。在开发板的串口 Shell 或 Windows 的 ``CherryECAT>``
提示符下输入命令。下文的 ``<idx>`` 表示从 0 开始的从站索引，方括号表示可选参数。
可用命令取决于编译配置。输入 ``ethercat help`` 查看主站命令。在 Windows 中输入 ``help`` 查看 Shell 命令，包括 :doc:`slave_demo` 中的电机控制命令。

检查总线
---------------------------

.. code-block:: text

   ethercat master
   ethercat slaves -v
   ethercat pdos -p 0

先确认主站网卡的 ``Link`` 为 ``UP``，再检查从站数量、位置和设备标识，最后查看第一个从站的 PDO 映射。

.. list-table::
   :header-rows: 1
   :widths: 46 54

   * - 命令
     - 用途
   * - ``ethercat master``
     - 查看主站状态、收发帧数、超时及错误统计。
   * - ``ethercat rescan``
     - 请求重新扫描总线。重扫会停止正在运行的 PDO 通信。
   * - ``ethercat slaves [-p <idx>] [-v]``
     - 查看从站列表。使用 ``-v`` 显示详细信息。
   * - ``ethercat pdos [-p <idx>]``
     - 查看全部或指定从站的 PDO 映射。
   * - ``ethercat states [-p <idx>] <state>``
     - 请求切换从站状态。状态值按十六进制输入，例如 ``02`` 表示 PREOP。省略 ``-p`` 时作用于全部从站。

启动和停止 PDO
---------------------------

``ethercat start <cycle_us> [mode]`` 启动周期通信并请求所有从站进入 OP。
周期单位为微秒，最小可设置为 125。实际可用周期取决于主站平台、从站能力和总线负载。
启动前请确认 ``src/ec_slave_table.c`` 中的配置与所有从站匹配，并检查输出是否安全。

以下示例使用 4 ms 周期。确认从站进入 OP 后再检查工作计数器和过程数据。

.. code-block:: text

   ethercat start 4000 0
   ethercat slaves
   ethercat wc
   ethercat pdo_read -p 0
   ethercat stop

- ``ethercat wc`` 显示实际和期望的工作计数器（WKC）。稳定运行时两者应一致。
- ``ethercat pdo_read -p <idx>`` 以十六进制显示主站输出（从站 RxPDO）和主站输入（从站 TxPDO）。打印期间缓冲区仍可能更新。
- ``ethercat stop`` 请求从站返回 PREOP 并停止 PDO 定时器。

``mode`` 是 CherryECAT 选择 CiA402 PDO 映射的参数，默认值为 0。
``include/ec_def.h`` 定义了 0（无模式）、1（CSP）、2（CSV）、3（CSP/CSV）、4（CST）和 5（回零）。
具体支持的模式由从站配置表决定。该参数与驱动器对象 ``0x6060`` 的值不同，详见 :doc:`slave_demo`。

邮箱和 SII
---------------------------

CoE 命令的对象索引、子索引和数据按十六进制输入。例如，读取第一个从站的设备类型：

.. code-block:: text

   ethercat coe_read -p 0 1000 00

- ``ethercat coe_read -p <idx> <index> [subindex]`` 读取 SDO。省略子索引时使用 Complete Access。
- ``ethercat coe_write -p <idx> <index> <subindex> <data>`` 写入单个子索引。
- ``ethercat sii_read -p <idx>`` 显示扫描时读取的从站 SII 镜像。
- ``ethercat sii_write`` 使用编译进程序的 ``cherryecat_eepromdata`` 写入从站 EEPROM。写入前需确认镜像内容和目标设备匹配。

启用 ``CONFIG_EC_FOE`` 后，可使用以下文件传输命令。

- ``ethercat foe_read -p <idx> <filename> <password>`` 从从站读取文件。
- ``ethercat foe_write -p <idx> <filename> <password> <hexdata>`` 将十六进制字节串写入从站文件。

启用 ``CONFIG_EC_EOE`` 后，使用 ``ethercat eoe_start -p <idx>`` 启动 EoE，
使用 ``ethercat eoe_stats -p <idx>`` 查看统计信息。

.. _command-perf:

性能统计
---------------------------

在 PDO 运行期间执行 ``ethercat perf -s`` 清零并开始统计。等待几个周期后执行
``ethercat perf -v`` 查看结果，最后执行 ``ethercat perf -d`` 停止统计。

.. code-block:: text

   ethercat perf -s
   ethercat perf -v
   ethercat perf -d

``Period`` 表示相邻周期回调的时间间隔，``Send exec`` 和 ``Recv exec`` 分别表示发送和接收处理耗时，
``Offset`` 表示 DC 周期校正量，单位均为纳秒。以 1 ms 周期为例，比较 ``Period`` 的最小值、
最大值与目标值 1 000 000 ns，可以判断实测周期的波动范围。
