快速入门
===========================

先选择运行 CherryECAT 主站的平台，编译并启动对应的示例。进入主站 Shell 后，
参照 :doc:`command` 检查总线，再按所连接的从站选择 :doc:`slave_demo`。

支持的平台
---------------------------

.. list-table::
   :header-rows: 1
   :widths: 25 28 47

   * - 主站平台
     - 示例目录
     - 使用方式
   * - :ref:`platform-hpmicro`
     - ``demo/hpmicro``
     - HPM SDK、FreeRTOS 和串口 Shell
   * - :ref:`platform-renesas`
     - ``demo/renesas``
     - RA8T2 和 RZ/N2L 板级工程
   * - :ref:`platform-stm32h7`
     - ``demo/stm32h7``
     - STM32H7 独立工程
   * - :ref:`platform-rtthread`
     - ``demo/rtthread``
     - 集成到已有的 RT-Thread BSP
   * - :ref:`platform-windows`
     - ``demo/windows``
     - Windows 原生编译或 WSL 交叉编译

.. _platform-hpmicro:

HPMicro
---------------------------

以 HPM6800EVK 为例，在 Linux 命令行使用 CMake 和 Ninja 构建。
仓库 CI 使用 `HPM SDK v1.13.0 <https://github.com/hpmicro/hpm_sdk/tree/v1.13.0>`_
和 `RISC-V GNU 工具链 <https://github.com/hpmicro/riscv-gnu-toolchain/releases/tag/2023.10.18>`_。
准备好 SDK、工具链和 Python 3 后，从 CherryECAT 仓库根目录执行以下命令。
将两个路径替换为本机的 SDK 根目录和工具链根目录。

.. code-block:: bash

   sudo apt install cmake ninja-build python3-pip
   export HPM_SDK_BASE="$HOME/hpm_sdk"
   export GNURISCV_TOOLCHAIN_PATH="$HOME/rv32imac_zicsr_zifencei_multilib_b_ext-linux"
   export HPM_SDK_TOOLCHAIN_VARIANT=
   python3 -m pip install -r "$HPM_SDK_BASE/scripts/requirements.txt"

   cmake -S demo/hpmicro -B demo/hpmicro/build -G Ninja \
       -DBOARD=hpm6800evk -DCMAKE_BUILD_TYPE=flash_xip
   cmake --build demo/hpmicro/build -j

输出文件位于 ``demo/hpmicro/build/output/``，包括 ``demo.elf`` 和 ``demo.bin``。
将固件烧录到开发板，连接从站和调试串口。复位后，在串口 Shell 中输入
``ethercat help`` 查看命令。

.. _platform-renesas:

Renesas
---------------------------

按开发板选择工程，参照对应仓库的说明配置、编译和下载固件。

- `RA8T2 CPK <https://github.com/sakumisu/cherryecat_cpk_ra8t2>`_
- `RZ/N2L EtherKit <https://github.com/RT-Thread-Studio/sdk-bsp-rzn2l-etherkit/tree/master/projects/etherkit_ethercat_cherryecat>`_

.. _platform-stm32h7:

STM32H7
---------------------------

使用 `CherryECAT STM32H7 工程 <https://github.com/sakumisu/cherryecat_stm32h7>`_，
克隆时一并拉取子模块。

.. code-block:: bash

   git clone --recursive https://github.com/sakumisu/cherryecat_stm32h7.git

按工程说明编译和下载固件。移植到其他板卡时，参照 ``demo/stm32h7/README.md``
检查 ETH HAL 接口、DMA 缓冲区布局和 MPU 配置。

.. _platform-rtthread:

RT-Thread
---------------------------

``demo/rtthread/cherryecat_main.c`` 提供应用入口，需配合目标板的 BSP 和网卡驱动使用。
在 BSP 中集成 CherryECAT 并添加该文件，启用 FinSH 的 MSH 功能后，按 BSP 的流程编译和下载。
应用初始化时会创建主站并注册 ``ethercat`` 命令。

.. _platform-windows:

Windows x64
---------------------------

``demo/windows`` 提供 Windows x64 主站示例，使用 Win32 和 Npcap，支持一个主站和一块物理以太网卡。
可以在 Windows 上直接编译，也可以在 WSL 中交叉编译。两种方式生成的程序都运行在 Windows 上。

准备环境
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

在 Windows 上安装 `Npcap <https://npcap.com/#download>`_，安装时勾选
``Install Npcap in WinPcap API-compatible Mode``，使程序可以找到 ``wpcap.dll``。
如果启用了仅管理员访问，请在管理员终端中运行主站。

首次配置时，CMake 自动下载 Npcap SDK 1.15，校验 SHA256 后解压到构建目录的
``_deps/npcap-src``，后续构建复用该目录。运行主站所需的 Npcap 驱动仍需在 Windows 上安装。

离线编译时，可通过 ``-DNPCAP_SDK=<本地路径>`` 或环境变量 ``NPCAP_SDK`` 指定包含
``Include/pcap.h`` 和 ``Lib/x64/wpcap.lib`` 的 SDK 根目录。
若之前指定过路径，取消该环境变量并在配置命令中添加 ``-UNPCAP_SDK`` 即可恢复自动下载。

已有可执行文件的用户可以直接跳到 :ref:`windows-adapter`。

以下两种方式任选其一，均从 CherryECAT 仓库根目录开始执行。

方式一：Windows 原生编译
^^^^^^^^^^^^^^^^^^^^^^^^^

安装 CMake 和 64 位 MinGW-w64，确保在 PowerShell 中可以执行 ``gcc`` 和 ``mingw32-make``。
输出目录为 ``demo/windows/build``。

.. code-block:: powershell

   cmake -S demo/windows -B demo/windows/build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
   cmake --build demo/windows/build -j
   cd demo/windows/build
   .\cherryecat.exe --list

方式二：WSL 交叉编译
^^^^^^^^^^^^^^^^^^^^^^^^^

以 Ubuntu 为例，在 WSL 中执行以下命令。输出目录为 ``demo/windows/build/wsl``，避免与 Windows 原生编译的 CMake 缓存冲突。

.. code-block:: bash

   sudo apt install cmake make gcc-mingw-w64-x86-64-posix
   cmake -S demo/windows -B demo/windows/build/wsl \
       -DCMAKE_SYSTEM_NAME=Windows \
       -DCMAKE_C_COMPILER=x86_64-w64-mingw32-gcc-posix \
       -DCMAKE_BUILD_TYPE=Release
   cmake --build demo/windows/build/wsl -j
   cd demo/windows/build/wsl
   ./cherryecat.exe --list

构建目录中会生成主站程序 ``cherryecat.exe`` 和周期测试程序 ``timer_bench.exe``。
启用 Windows 互操作的 WSL 可以直接运行这两个程序。下文使用 PowerShell 命令，
在 WSL 中运行时将程序名前的 ``.\`` 换成 ``./`` 即可。

.. _windows-adapter:

选择网卡
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

建议使用独立的有线网卡直连第一个 EtherCAT 从站，使用 Wi-Fi 或另一块网卡上网。
主站无需配置 IP 地址，也不会修改现有 IP、路由或网卡绑定。

在可执行文件所在目录列出物理以太网卡。无参数运行也只会列出网卡。

.. code-block:: powershell

   .\cherryecat.exe --list

.. warning::

   指定网卡后，链路就绪即自动发送 EtherCAT 报文扫描从站，无需执行 ``ethercat start``。
   请核对网卡名称和 MAC 地址，避免选中办公网络或已有主站的总线。
   Npcap 的接收过滤器只让本程序捕获 EtherType 为 ``0x88A4`` 的报文，无法隔离同一链路上的其他流量。

将以下示例中的 ``22`` 替换为目标网卡的 ``Index`` 值。

.. code-block:: powershell

   .\cherryecat.exe --adapter 22

出现 ``CherryECAT>`` 提示符后，按照 :doc:`command` 检查主站和从站状态。
输入 ``exit`` 可停止主站并关闭网卡捕获句柄。

周期抖动测试
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

在 PowerShell 中运行以下命令，无需连接从站或打开网卡。

.. code-block:: powershell

   .\timer_bench.exe 1000

参数为目标周期，单位为微秒，范围为 125 到 10000。程序使用与 PDO 相同的周期线程，
测量 3000 个相邻回调间隔，输出周期绝对误差的中位数、P99、最大值，以及间隔达到目标周期
1.5 倍的次数。以 1000 微秒为例，最后一项统计间隔大于等于 1500 微秒的次数。

周期测试不涉及网卡收发和 DC 校时。实际通信时的周期及收发耗时见 :ref:`command-perf`。

.. note::

   Windows 无法保证硬实时。多核环境下，周期线程默认绑定到进程允许的最高编号逻辑处理器，
   并在每个周期的最后 5000 微秒使用高精度计数器（QPC）忙等。
   **周期不超过 5 ms 时，运行 PDO 或周期测试会持续占用约一个逻辑处理器。**

可在启动程序前设置以下环境变量。示例将线程绑定到逻辑处理器 6，并将忙等窗口缩短到
500 微秒。缩短窗口可以降低 CPU 占用，但可能增加唤醒抖动。

.. code-block:: powershell

   $env:CHERRYECAT_CPU = "6"
   $env:CHERRYECAT_SPIN_US = "500"
   .\timer_bench.exe 1000

``CHERRYECAT_CPU`` 为当前处理器组中可用的逻辑处理器编号（0 到 63），
``CHERRYECAT_SPIN_US`` 范围为 0 到 10000。仅有一个可用逻辑处理器时，
程序使用普通线程优先级和 50 微秒忙等窗口。要恢复默认设置，在同一 PowerShell 中执行以下命令后重新启动程序。

.. code-block:: powershell

   Remove-Item Env:CHERRYECAT_CPU, Env:CHERRYECAT_SPIN_US
