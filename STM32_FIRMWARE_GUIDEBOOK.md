# Building STM32 firmware from CubeMX-generated code

STM32CubeMX translates a hardware configuration into the code that initializes an STM32 and, where selected and supported, sets up middleware and project files. Its output can configure an SPI bus for 8-bit transfers, route SPI requests to DMA channels, and wire their interrupt vectors. Firmware still has to decide which device to select, what bytes to transfer, when a sample expires, and what the system does when a transfer fails.

The guide uses **STM32CubeMX 6.19 and the STM32G474 gimbal in this workspace** for concrete examples. The workflow applies across STM32 families. Peripheral features, register semantics, and generated code depend on the exact MCU and firmware package. ST uses STM32CubeMX for HAL1 devices and STM32CubeMX2 for HAL2 devices. For MX2, follow the corresponding generation and HAL2 API documentation when translating the examples. [ST device support by generator][mx-product] · [STM32CubeMX 6.19 user interface][mx-ui] · [STM32CubeMX2 code generation][mx2].

## Contents

1. [What CubeMX actually generates](#1-what-cubemx-actually-generates)
2. [What the settings do](#2-what-the-settings-do)
3. [How to build on generated code](#3-how-to-build-on-generated-code)
4. [Development milestones and exit criteria](#4-development-milestones-and-exit-criteria)
5. [Worked example on the STM32G474 gimbal](#5-worked-example-on-the-stm32g474-gimbal)
6. [Debugging by following the signal path](#6-debugging-by-following-the-signal-path)
7. [Documentation and example code](#7-documentation-and-example-code)

## 1. What CubeMX actually generates

### The abstraction boundary

CubeMX is a **configuration and initialization generator**. HAL and LL are libraries it can use to express initialization. Those same libraries have runtime APIs that you call yourself. A generated init function can enable a peripheral, start a time base, or start some middleware, so inspect the function body to learn the state it leaves behind. [STM32CubeMX C code generation overview][mx-gen] · [STM32G4 HAL and LL manual, UM2570][g4-drivers].

| Layer | What you inherit | What you implement or verify |
| --- | --- | --- |
| Reset and build | Startup and vector-table files, device definitions, linker and toolchain settings, depending on the target. Much of this comes from templates or the MCU package. | Boot path, image placement, reserved flash, RAM placement, compiler options, build reproducibility, programming and recovery procedures. |
| MCU and board initialization | Clock, power and flash configuration, pin routing, pin defaults, peripheral parameters, requested DMA and interrupt setup. | Schematic agreement, reset-time pin behavior, board-specific power and reset sequence, resource dependencies and measured timing. |
| MCU runtime | HAL APIs, LL primitives or both. Selected middleware can add a stack, interface code, and templates. ST examples show representative runtime operations. | Start or arm operations, supply buffers and lengths, service events, sequence transactions, and recover from busy, timeout and errors. |
| External devices and services | A configured MCU interface for communicating with a device or subsystem. Optional packs may supply more complete drivers or application skeletons. | Device initialization, addressing or register protocol, units, timestamps, calibration, sample validity, command and telemetry framing, retries and diagnostics. |
| Product behavior | An initialized execution environment in which to run the design. | State machines, algorithms, user commands, deadline and fault policies, outputs, acceptance tests and release evidence. |

### Read the boot path in order

1. **Reset and startup.** Once the device selects the application image, the Cortex-M loads the initial stack pointer and reset vector. Toolchain startup code invokes `SystemInit()`, initializes C runtime memory, runs startup initializers as supported by the toolchain, and calls `main()`. The exact order lives in the startup file. Keep C++ global constructors independent of clocks, pins and hardware initialized later in `main()`. [Arm CMSIS-Core][cmsis] · [Gimbal startup assembly](startup_stm32g474xx.s#L58).
2. **System setup.** A typical HAL1 project calls `HAL_Init()` and then `SystemClock_Config()`. The gimbal LL project enables system clocks and configures core settings directly before calling `SystemClock_Config()`. The clock function sets the operating clock tree and updates the software core-clock value. [CubeMX initialization flow][mx-gen] · [Gimbal main](Core/Src/main.c#L68).
3. **Peripheral setup.** `MX_GPIO_Init()`, `MX_SPI1_Init()` and similar routines apply chosen parameters. HAL1 projects may put clock enables, alternate functions, DMA linking and NVIC configuration in `HAL_*_MspInit()` or related support code. In an LL project, look for these operations inside or near the `MX_*_Init()` functions. [CubeMX HAL and LL output][mx-gen].
4. **Runtime.** Generated `stm32…_it.c` handler bodies vary. Some call `HAL_*_IRQHandler()`, some acknowledge hardware flags, and some provide an empty hook. Trace the vector through the handler to the application event. Treat completion and error paths as part of the driver. [CubeMX generated interrupt code][mx-ui] · [Gimbal interrupt handlers](Core/Src/stm32g4xx_it.c#L202).

| Runtime interface | What it provides | How to use it |
| --- | --- | --- |
| **ST HAL** | Peripheral operations with driver state, handles, return status and, where supported, blocking, interrupt or DMA variants. | Use the runtime API for the handle configured by CubeMX. Check status and register or implement the matching completion and error callbacks. Names, signatures and ownership rules depend on the HAL generation and driver. |
| **ST LL** | Register-oriented types and functions for configuration, flags, interrupts, DMA requests and data movement. | Implement the sequencing and state yourself. Use LL if it fits an existing LL project, exposes a required feature, or solves a measured overhead problem. |
| **CMSIS-Core and device headers** | Cortex-M facilities such as NVIC, SysTick and core registers, plus vendor-defined device register maps and symbols. | Use the device header and reference manual together when checking register state or implementing a hardware sequence below the driver API. |
| **Middleware and board support** | Code such as an RTOS port, USB class, filesystem integration or an evaluation-board device wrapper. | Review generated startup and glue, then implement product-facing behavior, memory ownership, timeouts and policy. Adapt evaluation-board examples to the custom PCB and its hardware assumptions. |

Give each peripheral instance one runtime owner. A HAL driver may track busy state, attached DMA handles and callbacks while hardware registers change. A parallel LL operation on that instance can violate those assumptions. If a driver deliberately combines HAL and LL, keep both calls inside the same owner and verify the interaction with the installed HAL source. [STM32G4 HAL and LL manual][g4-drivers] · [Arm CMSIS-Core][cmsis] · [STM32 example library][examples].

## 2. What the settings do

### Create or open the project

For an existing board, open its `.ioc` with the recorded CubeMX release and review any migration prompt before saving. For a new design, start with the exact MCU ordering code in the MCU Selector or the exact evaluation board in the Board Selector. Work through the schematic to assign pins and safe startup levels, choose oscillator sources and clocks, configure the peripherals in the first bring-up slice, and enable any DMA and interrupts that slice needs. In Project Manager, set the toolchain and MCU package, save the `.ioc`, generate, and inspect the startup, peripheral init and build files before flashing. [CubeMX 6.19 user interface, sections 4.2–4.5 and 4.10–4.11][mx-ui].

### How to resolve an unfamiliar setting

1. **Get the CubeMX meaning.** Open the matching user manual and use the parameter description in the tool. Record the exact peripheral instance, mode and value shown. Availability can depend on another mode, a pin conflict, a device limitation or the selected package.
2. **Find the translation.** Make one change on a clean baseline and compare the `.ioc` and generated code. Search for the `MX_*_Init()` name, then follow the struct field or LL call into the installed driver source. A field can land in `SystemClock_Config()`, an MSP function, an IRQ file, a config header or the build definitions.
3. **Check hardware meaning.** Look up the register field in the MCU reference manual. Use the datasheet for pins, electrical limits and frequency limits. Use the errata sheet for the silicon revision and the external device datasheet for the other end of the connection.
4. **Observe the result.** Read back registers if needed and measure a pin, bus transaction or event timestamp.

For example, changing a timer period changes the generated auto-reload value. The timer clock, count mode, prescaler and reload behavior determine the rate you see. Compare the rate calculated from the CubeMX tree with the waveform measured on hardware. [STM32CubeMX configuration and code generation][mx-ui] · [STM32 timer overview, AN4013][tim-overview].

### Pinout & Configuration

| Setting | Effect in firmware or hardware | What to check |
| --- | --- | --- |
| MCU selector, board selector and package | Selects available pins, peripherals, memory assumptions and templates. Board selection can preassign board functions. | Match the full ordering code and package to the schematic and fitted part. Pin signals tied to physical nets so automatic placement respects the PCB. |
| Pin mode and alternate function | Connects a pad to GPIO, analog or a peripheral signal. CubeMX can also configure internal routes without a package pin. | Check the datasheet AF table, pin number and schematic net. A label describes the signal in code and has no electrical effect. |
| GPIO output level, mode, pull and speed | Sets the initial GPIO latch value, driver type, internal bias and output edge-rate setting. Open-drain relies on a pull-up for high. GPIO speed affects edges and drive behavior. | Check active level, external pulls, level translation and leakage. Scope the pin across power-up, reset, and mode changes. External circuitry establishes safe levels before firmware takes control. |
| GPIO EXTI edge and route | Selects the input for an EXTI line and the edge that raises an event or interrupt. Several lines can share an IRQ vector. | Trace the peripheral flag and NVIC enable to the handler. Clear the relevant source and handle all enabled sources on a shared vector. Define debounce or event coalescing where relevant. |
| SYS debug and time base | Assigns SWD/JTAG pins and, on relevant targets, selects the HAL time-base source or related system options. | Keep a programming/debug route during bring-up. Identify who owns SysTick, any time-base timer and the RTOS tick. In LL, check whether the SysTick handler or another timer maintains an application millisecond counter. |
| RCC oscillator modes and PWR options | Makes clock sources available and selects options such as crystal versus bypass, voltage range, or device-specific power features. | Match the actual crystal or external clock circuit and input frequency. Verify supply limits and supported voltage scaling in the datasheet. |
| Middleware and software packs | Selects components and templates, which may add files, tasks, callbacks, descriptors and clocks. | Confirm the version and prerequisites. Inspect the init path and identify who services the component at runtime. |

[CubeMX pin, peripheral and system configuration][mx-ui] · [ST GPIO guidance, AN4899][gpio-note] · [STM32G4 hardware design, AN5093][g4-board] · [STM32G474 datasheet][g474-ds].

### Clock Configuration

- **Source → PLL → SYSCLK.** Identify the physical input frequency. On a device with integer PLL parameters, the input divider and multiplier set the VCO frequency and an output divider sets a downstream clock. Verify allowed VCO range, flash wait states and power setting for the chosen frequency.
- **SYSCLK → HCLK and peripheral bus clocks.** AHB and APB prescalers affect bus clocks. Many STM32 timers use a timer clock that differs from PCLK when the APB prescaler is divided. Some families add further timer-clock selection. Read the clock-tree timer output and confirm the family rule before doing timer math.
- **Peripheral kernel clock.** Some peripherals select an independent clock source. For baud rate, sampling rate, or a protocol-specific clock, follow the mux for the exact instance. Confirm the branch is active in generated RCC and peripheral init code.
- **Verify independently.** Check startup and final clock paths including reset and wake-up where applicable. Measure MCO if routed to a pin, estimate frequency from a hardware timer output, or verify serial bit time with a logic analyzer. Recompute dependent dividers when a clock changes.

[CubeMX clock configuration][mx-ui] · [STM32G4 reference manual, RM0440, RCC, PWR and FLASH chapters][g4-rm] · [ST timer overview][tim-overview].

### Peripheral Parameter Settings

| Peripheral | Common settings and what they change | First useful test and reading |
| --- | --- | --- |
| **Timer and PWM** | `PSC` divides the timer clock by `PSC + 1`. `ARR` sets the count limit. `CCR` sets a compare threshold. Count mode controls edge or center alignment. Preload delays writes taking effect until the applicable update event. TRGO can route events to another peripheral. Advanced timers may add complementary outputs, repetition count, dead time, break and main output enable. | Measure period, duty and update timing separately. Check which event drives the ISR or ADC. [AN4013][tim-overview] · [AN4776][tim-cookbook] · [RM0440 timer chapters][g4-rm]. |
| **ADC** | Selects channels and rank order, resolution, sampling time, trigger source and edge, conversion grouping, and optional oversampling or DMA. Sampling time interacts with source impedance. | Use a known input. Check raw counts, rank ordering, trigger phase, reference voltage and calibration requirements before conversion to engineering units. [AN2834][adc-accuracy] · [STM32G4 ADC guidance, AN5346][g4-adc]. |
| **SPI** | Clock polarity/phase and bit order govern framing. Prescaler sets SCK from the SPI clock in controller mode. Data width, full/half-duplex and NSS settings control the transfer format and selection behavior. | Capture chip-select, SCK, MOSI and MISO during a documented read. With GPIO chip select, the driver must assert and release the external GPIO according to device timing. [AN5543][spi-note] · [Example external-device datasheet][imu-ds]. |
| **I²C** | The timing value controls bus intervals using the I²C kernel clock and rise/fall/filter assumptions on applicable STM32 families. Addressing mode, filters and own address affect behavior. External pull-ups and capacitance shape the waveform. | Read a known device register. Inspect address, ACK/NACK, START, repeated START and STOP. Check how the installed driver represents a 7-bit address in its API. [RM0440 I²C chapter][g4-rm] · [ST examples][examples]. |
| **UART/USART** | Baud, data bits, parity, stop bits, oversampling and flow control define the electrical framing. Some devices support FIFO, receive timeout and idle detection. | Verify bit time and known bytes at the pins, then run RX loopback. Decide how to assemble bytes into frames and recover from UART errors. [RM0440 USART chapter][g4-rm] · [ST examples][examples]. |
| **DAC and comparator** | Channel and trigger determine when a DAC update occurs. Internal routing may feed a comparator, timer or another analog block. Comparator threshold and polarity determine which condition asserts its output. | Verify a known DAC level or comparator transition at a test point and trace the routed event to its destination. [RM0440 analog chapters][g4-rm]. |
| **FDCAN, USB and other stacks** | Timing, clock accuracy, message RAM, filters, endpoint or class selection and transceiver pins depend on the interface. Generated middleware can supply substantial protocol machinery. | Check one bus frame or host enumeration before implementing product messages. Verify board transceiver control and termination for the chosen bus, then test application-level timeouts and reconnection. [RM0440 peripheral chapters][g4-rm] · [ST examples][examples]. |
| **Watchdog, RTC and low power** | Chooses clock and interval, RTC clock/backup configuration, or wake-up sources depending on the peripheral. A watchdog can start during initialization or be selected by device configuration. | Check watchdog period and reset cause under controlled failure. Test sleep/wake with the intended clock restoration and check retained state. [RM0440 IWDG, RTC and PWR chapters][g4-rm]. |

For a simple edge-aligned upcounter with an internal timer clock, the overflow period is `(PSC + 1) × (ARR + 1) / f_TIM`. A center-aligned counter traverses up and down, and its PWM period and update-event interval can differ. With repetition counting, preload, slave modes or software-generated updates, calculate the cadence of the event that actually schedules the work. Match it against a scope trace. [AN4013][tim-overview] · [RM0440 timer chapters][g4-rm].

### DMA Settings and NVIC Settings

| Selection | Effect | Remaining runtime work |
| --- | --- | --- |
| DMA request and channel/stream | Connects a peripheral request to a DMA path, through DMAMUX on the gimbal. | Supply source, destination and length. Arm DMA and enable the peripheral request in the order required by the driver and MCU. |
| Direction, address increment and data width | Sets which side reads or writes and which address advances per item. Width controls alignment and how each transfer accesses data. | Match peripheral frame or register width and API length units. Allocate persistent, aligned memory the DMA engine can access. |
| Normal vs circular mode | A normal transfer ends at the programmed count. Circular mode wraps and continues while requests arrive. | Rearm finite jobs as needed. In circular mode track producer progress, consumer position, wraps and loss. Define what happens when the producer overtakes the consumer. |
| DMA priority | Affects DMA channel arbitration according to controller rules. | Measure worst-case service under simultaneous transfers. NVIC priority independently controls CPU interrupt servicing. |
| NVIC vector, priority and code generation | Enables or configures an interrupt line and can generate a handler or driver dispatch. Numerically smaller Cortex-M priorities have greater urgency given implemented priority bits and grouping. | Verify source event, peripheral interrupt enable, NVIC enable, vector and flag handling. Give IRQ handlers bounded work and hand off safely to foreground or an RTOS task. |
| DMA half/complete/error and peripheral status | These events depend on runtime enable bits and hardware flags. DMA completion means the programmed memory transfer completed. | Enable and service the required events. Independently check when a peripheral finishes on the wire before changing chip select or transceiver direction. |

For STM32 parts with a CPU data cache covering DMA buffers, follow device-specific cache maintenance or non-cacheable placement rules for both directions and cache-line ownership. Check the bus matrix because some RAM regions are unreachable by some DMA engines. [ST DMAMUX guide, AN5224][dmamux] · [Arm CMSIS-Core, NVIC][cmsis] · [STM32F7/H7 cache guidance, AN4839][cache-note] · [ST SPI transfer guidance][spi-note].

### Project Manager and Tools

| Setting | What it changes | How to review it |
| --- | --- | --- |
| **Project** → toolchain, firmware package | Chooses build files and vendor library and templates used for generation. | Record generator, database and package versions plus compiler and build tool versions. Confirm another checkout can obtain the same dependencies. |
| **Project** → stack and heap sizes | Supplies template-specific linker and memory settings. In common GNU linker scripts these values reserve space during linking. | Inspect the linker script and map. Budget stack for main, exceptions and RTOS tasks as applicable. Measure high-water marks under representative load. |
| **Code Generator** → per-peripheral `.c/.h` pair | Moves init code into files such as `spi.c` and `tim.c` for the chosen template. | Trace each `MX_*_Init()` call from `main()` and check the corresponding headers and build target. |
| **Code Generator** → library copy/link strategy | Controls which package files are copied or referenced externally. | Verify source availability on a fresh machine and CI. Keep package revisions traceable regardless of layout. |
| **Code Generator** → preserve user sections, backup, remove obsolete files | Affects what regeneration retains or removes. In CubeMX 6, the keep-user-code option applies to the generator's marked blocks. | Preserve the emitted marker names and keep application modules in project-owned files. Review modified and deleted files after regeneration. |
| **Advanced Settings** → HAL/LL, init call order, visibility, suppression | Selects the driver where supported, controls init call order and visibility, and can omit the generated call to selected init functions. | Respect dependencies. In the gimbal, DMA clocks are enabled before SPI/UART init configures DMA channels. If a call is omitted, identify the code that owns that initialization. |
| **Tools** → reports and power estimation where supported | Records configuration or estimates consumption from selected assumptions. | Use a pinout report in schematic and firmware review. Correlate power estimates with measured current in product modes. |

[CubeMX 6.19 Project Manager, Tools and generation settings][mx-ui] · [CMake presets reference][cmake-presets].

## 3. How to build on generated code

### Own the code at the right layer

A practical layout is a small generated entry point, application-owned modules for board I/O, services and behavior, and a host-buildable target for pure logic where useful. The names below are illustrative. Small systems can keep related responsibilities in one module while preserving the ownership boundaries.

```mermaid
flowchart LR
    A["CubeMX and MCU package"] --> B["Startup, clocks, pin mux, initial peripheral setup"]
    B --> C["Board I/O and runtime transfers"]
    C --> D["Device protocol, timestamps, calibration"]
    D --> E["State machine, estimator, controller"]
    E --> F["Limits and output commands"]
    F --> C
```

- **Generated integration.** Place includes, startup calls and ISR forwarding in existing `USER CODE` blocks. Place implementation in project-owned files. Check the build target for each new source and keep a single entry point.
- **Board I/O.** Keep pin names, active polarities, instance selection, HAL/LL calls and transfer sequencing here. Define who owns each SPI bus, DMA channel, chip select, timer and IRQ. Give bus clients an explicit busy result or a bounded queue.
- **Device driver.** Translate reads and writes into documented transactions. Implement reset and settle timing, expected identity, configuration, error handling and optional readback. Convert wire data explicitly by width, signedness and byte order.
- **Service and product logic.** Pass validated, timestamped samples in specified units and frames into algorithms. Put command validation, transitions, permitted outputs and fault policy here. Use function arguments and return values you can drive with recorded data on a host.
- **Output adapter.** Accept an engineering-unit command, apply allowed ranges and translate it into peripheral values. Check enable state at the boundary so stale queued commands cannot re-enable an output after a fault.

Track interfaces in a short resource table. For each resource record its physical net or pin, CubeMX instance, owner, interrupt context, expected rate, buffer size and observable error path. That table makes an SPI peripheral shared by two drivers, a reused timer or a conflicting DMA request visible in review.

### Establish a regeneration routine

1. Version the `.ioc`, application source and build inputs. Choose whether to track generated output or produce it in a controlled step. Either approach needs a clean checkout that can build with the selected MCU package and toolchain.
2. Save a baseline before changing the `.ioc` or migrating tool or package versions. Regenerate on an isolated branch or copy for comparison. Keep the generator change and manual feature changes distinguishable in the review.
3. Inspect the `.ioc`, generated initialization, linker and clock changes together. Check user markers, build inputs, pin moves, IRQ priorities, DMA routes, initialization order and files removed by the generator.
4. Build from a fresh directory and rerun the tests touched by the change. A change in an upstream clock can affect a UART, timer and timeout together. Record the versions and scope or bus traces with the firmware revision where relevant.

[CubeMX code generation settings and user blocks][mx-ui] · [NASA Systems Engineering Handbook, configuration management][nasa-cm].

### Write the runtime lifecycle

Start by identifying the runtime API for each generated initialization. These are HAL1 names found in STM32CubeG4, with the work an LL implementation would own.

| After initialization of… | Typical HAL1 runtime entry point | LL runtime responsibility |
| --- | --- | --- |
| Base timer | `HAL_TIM_Base_Start_IT()` starts counting with the update interrupt. `HAL_TIM_IRQHandler()` dispatches to `HAL_TIM_PeriodElapsedCallback()` for an update. | Start the counter, arm the update interrupt, check and clear the pending source in the handler. |
| Full-duplex SPI | `HAL_SPI_TransmitReceive()` is blocking with a timeout. `HAL_SPI_TransmitReceive_DMA()` uses the DMA path and reports completion via `HAL_SPI_TxRxCpltCallback()`. | Implement the polling or DMA sequence, chip-select timing, error handling and the end-of-transfer check. GPIO chip select also belongs to the application in a HAL project. |
| UART receive with idle detection | Where supported, `HAL_UARTEx_ReceiveToIdle_DMA()` arms reception. `HAL_UARTEx_RxEventCallback()` delivers RX events. Check the installed driver for the interpretation of its position/size argument and enabled events. | Arm DMA, handle UART idle and errors and track producer position and wrap for a circular buffer. |
| ADC with DMA | `HAL_ADC_Start_DMA()` arms the ADC and DMA for the configured trigger. `HAL_ADC_ConvCpltCallback()` can signal the end of the configured DMA buffer. | Observe device calibration and enable timing, configure the DMA buffer and arm the conversion group and trigger. Handle overruns and transfer events. |

[STM32G4 HAL and LL manual][g4-drivers] · [ST STM32G4 HAL driver source][g4-hal-src].

For each operation specify **who initiates it, where its data lives, what marks completion, its deadline and what recovery does**. For example, an SPI sensor driver starts with a bounded read of the device ID. After that path works, an asynchronous read can use the following states:

| State | Work and transition |
| --- | --- |
| Idle | Accept one request if the bus and a persistent buffer are available. Record the request time and transfer owner. |
| In flight | Assert chip select, start the transfer using the selected driver, and keep the buffers valid. Report an immediate start failure to the owner and restore an idle bus. |
| Completed | Receive the event, confirm the required end-of-transfer condition, release chip select, and publish the completed frame or an error. |
| Timeout or transfer error | Coordinate abort, disable requests and clear status according to the driver. Release chip select once the hardware is in a known state. Discard data from the failed request and prevent late completion from being accepted as a new one. |
| Recovery | Retry within an explicit policy or move the device offline. Report the failure and let the product state machine decide whether outputs may continue. |

On HAL1, start with a bounded blocking call when it serves the timing budget. An interrupt or DMA version of that call generally reports submission status first and completion later. Check the installed driver for any peripheral IRQ needed in addition to the DMA IRQ. On LL, use the device's initialization, reference manual and package example to establish flag and enable ordering. Copy the sequence and adapt buffer lifetime and fault handling to your driver. [STM32G4 HAL/LL manual][g4-drivers] · [ST SPI application note][spi-note] · [ST example library][examples].

### Choose the execution model and timing budget

- **Superloop.** Implement bounded `run_once` work and event processing. Release jobs from hardware times or elapsed counters. A fixed delay after work makes a period that includes execution time and can cause drift. Define what happens when a release is missed.
- **ISR and hardware events.** Use a timer or peripheral trigger when timing precision matters. For each ISR identify the source, acknowledge it in the documented manner, capture data or a timestamp and publish an event. Protect compound shared-state operations with a brief critical section, an appropriate atomic operation, or a queue with a documented producer/consumer discipline.
- **RTOS.** Use tasks when independently blocking workloads or scheduling needs justify them. Give each task a priority, stack budget and maximum block time. Keep a known owner for each bus and use the RTOS ISR-safe APIs only from interrupts within the priority range permitted by the selected port. Identify the HAL time-base and RTOS tick owners during integration. [FreeRTOS Cortex-M port guidance][freertos].
- **Timing and load.** Set a release period, a deadline, acceptable jitter and maximum data age for each timing-sensitive path. Add acquisition, scheduling, computation, output transfer and output latch delays. Example budget for a 1 ms deadline with 150 µs reserved margin leaves 850 µs for the entire path. Measure with representative simultaneous interrupts, DMA, telemetry and the release optimization settings. Record the test duration and worst observed result. A measured maximum depends on the conditions exercised.
- **Overload and timekeeping.** Set queue depth and choose what to do at overflow, such as dropping stale telemetry or rejecting a new command. For periodic work, choose whether to skip, coalesce or service missed releases. Timestamp samples at a defined point, use rollover-safe elapsed-time arithmetic over bounded intervals, and test wraparound and stale data.

## 4. Development milestones and exit criteria

Work in vertical slices. For instance, go from reset through a single sensor read to a visible telemetry value while actuation is disabled. Only then add continuous sampling and asynchronous transfers. Give each milestone evidence tied to requirements and repeat it when its assumptions change. This follows common systems-engineering practices for baselines, integration, verification against specified requirements, and validation in the intended operating scenario. [NASA Systems Engineering Handbook, product realization][nasa-vv] · [NASA technical management][nasa-cm].

| Milestone | Engineering and coding tasks | Exit evidence |
| --- | --- | --- |
| **M0 · Define behavior and hardware interfaces** | Describe boot, calibration, operating and fault states. Record board revision, schematic nets, supply and clock sources, expected rates, output limits, permitted recovery and observable failure behavior. Give important requirements an ID and a measurable criterion. | A reviewed pin/resource map, state diagram or transition table, timing budget, and requirement-to-test list. |
| **M1 · Generate, build and boot** | Pin the MCU package and toolchain. Generate the minimum useful configuration. Build and program through SWD or the intended programming path. Add a boot indication and inspect reset causes and early error paths. | Clean build, ELF/map and build version. Repeatable boot after debugger-free cold power-up and reset. GPIO or bus trace confirms a known time interval. |
| **M2 · Bring up peripheral paths individually** | Confirm connections and idle levels. Exercise known transactions with bounded waits, initially in the simplest runtime mode that meets the test. Verify peripheral errors and verify interrupts and DMA independently when introduced. | A known SPI register, UART loopback, ADC reference measurement, or oscilloscope waveform for each interface in use. Record pins, rates and test conditions. |
| **M3 · Build device drivers and acquisition** | Implement device initialization, required delays, readback, framing, unit conversion, calibration, timestamps and validity. Add bounded retries, async transfers, buffer ownership and counters where needed. | Repeatable measurements in engineering units, plus timeout, malformed frame, stale-data and disconnect/reconnect tests. Capture rate, jitter and loss under concurrent I/O. |
| **M4 · Integrate one product function** | Connect samples to one algorithm and its output path. Add state transitions, command limits, telemetry and enable conditions. Replay known measurements on the host and bench-test one complete path before adding features or axes. | A requirement links a stimulus to observed output through the deployed image. The log or trace records behavior in both nominal operation and an induced fault. |
| **M5 · Close timing and robustness** | Profile real execution and end-to-end latency. Exercise saturation, data loss, startup/restart, watchdog handling, peripheral reset, communication congestion and power interruption as applicable. Check flash, RAM, per-context stack and queue high-water marks. | Quantitative timing and memory results against budget, fault recovery evidence, regression results, and recorded critical silicon errata dispositions. |
| **M6 · Release and reproduce** | Build the production configuration from pinned inputs. Review warnings, static analysis and applicable coding rules. Archive artifacts, programming and recovery instructions, and verification results linked to the board and firmware versions. Exercise update and configuration migration if supported. | Someone can recreate and program the image and repeat its acceptance checks. The release identifies source revision, generator/package/compiler versions, image, hardware compatibility and known limitations. |

Scale reviews, traceability and documentation to product risks and contractual or regulatory obligations. Where a product requires formal functional-safety assurance, identify the applicable standard and evidence as part of the requirements. [IEC functional safety guidance][iec-safety].

### Verification on the host, bench and system

- **Host unit tests** exercise parser framing, endianness and signed conversion, calibration and coordinate transforms, control saturation, state transitions and timeout arithmetic. Include valid vectors, boundary values and malformed input.
- **Target integration tests** exercise actual interrupts, DMA, register interactions, memory placement and sample timing. Use an oscilloscope or analyzer for electrical and timing observations, and use firmware counters and error reporting to distinguish valid transfers from retries or data loss.
- **System and hardware-in-the-loop tests** drive the firmware with realistic inputs and vary timing and fault conditions. Include simultaneous load, sensor disconnect, an invalid sample stream, a missed deadline and restart from a fault where relevant. A recorded input stream is useful for deterministic regressions. A representative fixture can show physical response and timing.
- **Release checks** use the shipping optimization and boot path. Exercise a programmed board with the debugger disconnected. When parameters persist in flash, test erased/default values, bad records, interrupted writes and schema upgrades. For a watchdog, service it based on demonstrated forward progress and verify reset reason and restart behavior after a controlled failure.
- **Test record** includes requirement ID, hardware revision and silicon revision where relevant, firmware/build ID, fixture and instruments, input and operating conditions, expected limits, observed result and captured evidence. Define pass criteria before running the test.

For example, a sensor-driven product might specify that an enabled output switches to its defined inactive state within 5 ms of sample timeout. The test should name the event that starts the 5 ms interval, remove or suppress sensor updates, and measure from that reference to the physical output transition under representative load. Save the trace, output state and firmware version. Choose the limit and inactive state from the product's requirements and hardware design. [NASA product verification and validation][nasa-vv] · [ST guidance on STM32 PWM shutdown, AN4277][pwm-break].

## 5. Worked example on the STM32G474 gimbal

### Read what is already configured

The `.ioc` records an STM32G474MET6 in LQFP80, CubeMX 6.19.0, STM32CubeG4 v1.6.3 and a CMake target. Generated initialization uses LL. The C entry point calls the generated init routines and ends in an empty loop. The top-level build has a slot for application sources, and the `App/` tree has files for device drivers and control. A file under `App/` is compiled when the build target includes it. [CubeMX project](STM32g474MET6Gimbal.ioc#L225) · [Generated main](Core/Src/main.c#L95) · [Top-level CMake target](CMakeLists.txt#L35) · [Generated CMake support](cmake/stm32cubemx/CMakeLists.txt).

| Generated setup | Derived expectation | Firmware still needs |
| --- | --- | --- |
| HSI at nominal 16 MHz with PLL M = 4, N = 85, R = 2 and final AHB/APB divisors of 1. | `16 MHz ÷ 4 × 85 ÷ 2 = 170 MHz` nominal system clock. | Validate boot and clock-dependent rates on hardware. [Clock configuration](Core/Src/main.c#L134). |
| TIM6 upcounting with PSC = 169 and ARR = 999, 170 MHz timer input and NVIC enabled. | `170 MHz ÷ 170 ÷ 1000 = 1 kHz` update rate after the counter starts. | Enable the update interrupt and start the counter. Clear and handle updates in the shared TIM6/DAC vector. [TIM6 init](Core/Src/tim.c#L124) · [TIM6/DAC handler](Core/Src/stm32g4xx_it.c#L413). |
| TIM1, TIM8 and TIM20 configured for center-aligned PWM with PSC = 0 and ARR = 3400. | At 170 MHz, a full up/down cycle takes 6800 timer ticks, or 40 µs for 25 kHz nominal PWM. | Define output enable behavior, measure actual output waveforms and choose a deliberate event for each control or sampling schedule. [PWM timer settings](Core/Src/tim.c#L46) · [Timer behavior in RM0440][g4-rm]. |
| SPI1 and SPI2 use 8-bit full duplex, mode 0, a divide-by-16 prescaler, software NSS and DMA. | Nominal SCK is 10.625 MHz during a transfer. A 16-byte transaction occupies about 12.0 µs of wire time, excluding chip-select and software overhead. | Identify each attached device and chip-select net from the schematic. Check mode, clock limit and setup/hold times. Implement a bounded transaction, completion and recovery. [SPI configuration](Core/Src/spi.c#L115) · [SPI transfer guidance][spi-note]. |
| UART4 uses 921600 baud, 8 data bits, no parity and one stop bit, with circular RX DMA. | At full wire rate, 8N1 occupies 10 bits per byte, about 92.2 kB/s. For example, a 1024-byte ring takes about 11.1 ms to fill from empty if no bytes are consumed. | Provide the buffer, arm the request, track consumption and wrap, define framing and overflow policy, and test sustained bursts. [UART4 config](Core/Src/usart.c#L32). |

### Connect one generated timer to C++ application code

This example uses the gimbal's generated LL code and assumes TIM6 is the only active source on the shared TIM6/DAC vector. After generated initialization, the application arms the runtime event and receives it through the interrupt handler.

**Application header.** Create `App/app.h` so generated C and application C++ use the same ABI.

```c
#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

void App_Init(void);
void App_RunOnce(void);
void App_OnTim6Update(void);

#ifdef __cplusplus
}
#endif

#endif
```

**Application implementation.** Put these functions in `App/main.cpp`. CubeMX's C file continues to provide `main()`.

```cpp
#include "app.h"
#include "main.h"

#include <cstdint>

namespace {
volatile std::uint32_t timer_ticks = 0;
volatile std::uint32_t missed_releases = 0;
std::uint32_t last_serviced_tick = 0;
}

void App_Init(void)
{
    LL_TIM_ClearFlag_UPDATE(TIM6);
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    LL_TIM_EnableIT_UPDATE(TIM6);
    LL_TIM_EnableCounter(TIM6);
}

void App_OnTim6Update(void)
{
    timer_ticks = timer_ticks + 1U;
}

void App_RunOnce(void)
{
    const std::uint32_t now = timer_ticks;
    const std::uint32_t elapsed = now - last_serviced_tick;
    if (elapsed == 0U) {
        return;
    }

    last_serviced_tick = now;
    missed_releases = missed_releases + (elapsed - 1U);
    // Run one bounded, non-blocking periodic service here.
}
```

The TIM6 ISR is the sole writer of `timer_ticks`. Foreground code takes one aligned 32-bit snapshot on this Cortex-M4. The unsigned difference supports wraparound when the gap is less than a full counter cycle. When foreground falls behind it services the most recent counted release and records the ones it skipped. A sticky hardware update flag can merge multiple updates while an interrupt is masked, so this counter alone cannot measure all missed hardware periods. Use a hardware time reference if actual elapsed periods must be recovered or if the event deadline is part of the requirement.

**Generated hooks and build.**

1. Add `#include "app.h"` inside the `Includes` user sections in `Core/Src/main.c` and `Core/Src/stm32g4xx_it.c`.
2. Call `App_Init();` in `USER CODE BEGIN 2` after all init calls. Call `App_RunOnce();` in `USER CODE BEGIN 3` inside the foreground loop.
3. Put this inside the `TIM6_DAC_IRQn 0` user block. The generated vector remains the C entry point.

   ```c
   if (LL_TIM_IsEnabledIT_UPDATE(TIM6) && LL_TIM_IsActiveFlag_UPDATE(TIM6)) {
       LL_TIM_ClearFlag_UPDATE(TIM6);
       App_OnTim6Update();
   }
   ```

4. Add the C++ source and include directory to the project-owned sections of the top-level CMake target. The current project already enables C++ through its `project()` declaration. Use separate entries in the existing `target_sources` and `target_include_directories` blocks, or add these calls.

   ```cmake
   target_sources(${CMAKE_PROJECT_NAME} PRIVATE App/main.cpp)
   target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE App)
   ```

5. From the repository root with Ninja and the Arm GNU toolchain available, build and inspect the image and map.

   ```sh
   cmake --preset Debug
   cmake --build --preset Debug
   arm-none-eabi-size build/Debug/STM32g474MET6Gimbal.elf
   ```

6. Flash the bench board through its configured SWD/ST-LINK path. Check that `timer_ticks` advances during execution. To verify the rate, pulse a spare test GPIO on each serviced update and use a scope to measure the interval between corresponding edges. Keep the motor stage disabled for this test and check that the debug stop configuration is understood before interpreting results. [Gimbal CMake presets](CMakePresets.json) · [STM32CubeProgrammer][programmer].

### Extend the slice from a timer to stabilization

1. **Read one sensor.** Verify the fitted part and schematic nets. For the ICM-42688-P, follow the sensor's startup sequence and read its documented identity register with the motor stage disabled. Check chip select, clock, command and response on the analyzer. Read back active configuration and show a sensible raw signal before adding DMA. For the NCS32100, follow the device's own interface and configuration requirements. [TDK ICM-42688-P datasheet][imu-ds] · [onsemi NCS32100 product documentation][encoder].
2. **Publish a usable measurement.** Define the time of acquisition in relation to data-ready or sampling, byte order, scale, axis transform, sequence number and validity. Check expected axes on the bench and compare against a known fixture movement. If using a DMA ring or fixed buffers, stress it while other transfers run. Count late or dropped measurements and check recovery.
3. **Run estimation and control with outputs disabled.** Replay a recorded input sequence through the same algorithm used on target. Check elapsed time, wrap handling, calibration, state transitions, command limits and saturation. Capture raw measurements, estimated state and requested output on the bench to see where a discrepancy first appears.
4. **Prove the output path on one axis.** Establish board-defined inactive levels during reset and faults, the gate-driver enable sequence, and any board-dependent hardware protection path. The generated TIM1 setup has break inputs disabled. Decide how the board should shut down outputs and verify that physical behavior before enabling the power stage. Verify timing and output behavior on appropriate equipment with a controlled fixture. Distinguish PWM frequency, sensor sampling, the control update and telemetry rates. [TIM1 generated break settings](Core/Src/tim.c#L74) · [ST PWM shutdown guidance][pwm-break].
5. **Accept the product behavior.** Write acceptance cases for command tracking and disturbance response with the intended payload. Include startup, sensor stale/fault, communication backlog, reset, and defined recovery. Compare overshoot, settling time, steady-state error, control deadlines and fault response with the project's targets. Add axes and concurrency after the initial axis meets its criteria.

## 6. Debugging by following the signal path

Follow the chain from the **requirement → CubeMX selection → generated code → runtime register state → pin or DMA event → application state**. Find the first boundary where observation diverges from expectation.

| Symptom | Useful checks in order |
| --- | --- |
| Stops before the loop | Check boot address, stack/vector placement and the reset handler. Break at `main()`, then each startup step. Identify a stuck clock-ready or peripheral-ready wait, or inspect the fault status and stacked PC where the MCU provides them. Inspect the ELF and map for an unexpected linker region or symbol. |
| IRQ never fires | Check the hardware event and pending flag, peripheral source mask, NVIC enable, priority and global masks, vector name, and linked handler. For an LL timer, check both the interrupt enable and the running counter. |
| IRQ repeatedly reenters | Check the flag that really caused the IRQ, its prescribed clearing semantics, and other enabled sources on the same vector. Determine whether fresh events arrive faster than the handler clears them. |
| DMA never completes | Check peripheral request enable, DMAMUX route, selected channel, DMA addresses, count, width, channel enable and the request-producing event. Then read error flags and verify the DMA IRQ or polling path. |
| Transfer completes with bad data | Capture data and clocks at the pins. Check framing, chip select, direction, width, fill bytes, and wire completion. Verify memory lifetime, concurrent reuse, cache behavior where applicable, and host-side byte order. |
| PWM has the wrong rate or no output | Verify timer kernel clock, PSC/ARR, count mode, channel, alternate function and polarity. For advanced timers also check main output enable, break status and the external stage enable. Measure update and PWM events separately. |
| Works in Debug and fails in Release | Check undefined behavior, assumptions about ISR/foreground sharing, timeout dependencies, optimized timing, flash or stack layout and peripheral behavior when the debugger is attached. Reproduce with a timestamped trace or counters. |
| Nominal behavior passes and fails under load | Measure worst observed latency across each stage. Saturate logging and bus traffic. Examine IRQ urgency, long interrupt masking, queue high-water marks, overrun counters and sample age. |

## 7. Documentation and example code

| Question | Resource |
| --- | --- |
| Which generator and driver family apply? | [ST CubeMX device-support page][mx-product] · [STM32CubeMX2 generation guide][mx2]. |
| Which screen controls a particular generation option? | [UM1718, CubeMX 6.19 user interface][mx-ui] covers pinout, clock configuration, system and middleware configuration, Project Manager, and Tools. [UM1718, generated C code][mx-gen] explains the file layout and HAL/LL variants. |
| What does a G474 pin or register do? | [STM32G474 datasheet][g474-ds] for electrical and package data, [RM0440][g4-rm] for behavior and registers, [ES0430][g4-errata] for silicon limitations, and [AN5093][g4-board] for board design. |
| How do I start an actual operation? | [UM2570 STM32G4 HAL/LL manual][g4-drivers] · [STM32CubeG4 package and examples][g4-package] · [ST example library][examples]. In the matching package, look under board projects for an example with the same peripheral and transfer mode, such as `Projects/NUCLEO-G474RE/Examples_LL`. Match the example to the installed package when porting. |
| How do I configure timers, DMA, SPI and ADC? | [AN4013 timers][tim-overview] · [AN4776 timer cookbook][tim-cookbook] · [AN4277 PWM shutdown][pwm-break] · [AN5224 DMAMUX][dmamux] · [AN5543 SPI][spi-note] · [AN2834 ADC accuracy][adc-accuracy] · [AN5346 G4 ADC][g4-adc]. |
| How do I check the boot and debug chain? | [CMSIS-Core][cmsis] · [STM32CubeProgrammer][programmer] · [AN2606 system-memory bootloader][bootrom]. Check AN2606 for supported interfaces and boot conditions for the exact MCU before choosing a recovery procedure. |
| What supports the milestone and evidence practices? | [NASA product realization, integration and verification/validation][nasa-vv] · [NASA requirements and configuration management][nasa-cm]. |

[mx-product]: https://www.st.com/en/development-tools/stm32cubemx.html
[mx-ui]: https://dev.st.com/stm32cube-docs/stm32cubemx/6.19.0/en/docs/markup/CubeMX_UserManual/chapters/04_4_stm32cubemx_user_interface.html
[mx-gen]: https://dev.st.com/stm32cube-docs/stm32cubemx/6.19.0/en/docs/markup/CubeMX_UserManual/chapters/06_6_stm32cubemx_c_code_generation_overview.html
[mx2]: https://dev.st.com/stm32cube-docs/stm32cubemx2/1.2.0/en/docs/markup/STM32CubeMX2_How_To/STM32CubeMX2_How_To_Generate_Code.html
[g474-ds]: https://www.st.com/resource/en/datasheet/stm32g474me.pdf
[g4-rm]: https://www.st.com/resource/en/reference_manual/dm00355726-stm32g4-series-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf
[g4-errata]: https://www.st.com/resource/en/errata_sheet/es0430-stm32g471xx473xx474xx483xx484xx-device-errata-stmicroelectronics.pdf
[g4-board]: https://www.st.com/resource/en/application_note/an5093-getting-started-with-stm32g4-series-hardware-development-stmicroelectronics.pdf
[g4-drivers]: https://www.st.com/resource/en/user_manual/dm00610707.pdf
[g4-hal-src]: https://github.com/STMicroelectronics/stm32g4xx-hal-driver
[g4-package]: https://github.com/STMicroelectronics/STM32CubeG4
[examples]: https://dev.st.com/stm32-example-library/
[cmsis]: https://arm-software.github.io/CMSIS_6/latest/Core/index.html
[gpio-note]: https://www.st.com/resource/en/application_note/an4899-guidelines-for-gpio-hardware-settings-and-lowpower-consumption-on-stm32-mcus-stmicroelectronics.pdf
[tim-overview]: https://www.st.com/resource/en/application_note/an4013-stm32-crossseries-timer-overview-stmicroelectronics.pdf
[tim-cookbook]: https://www.st.com/resource/en/application_note/an4776-generalpurpose-timer-cookbook-for-stm32-microcontrollers-stmicroelectronics.pdf
[pwm-break]: https://www.st.com/resource/en/application_note/an4277-how-to-use-pwm-shutdown-for-motor-control-and-digital-power-conversion-on-stm32-mcus-stmicroelectronics.pdf
[adc-accuracy]: https://www.st.com/resource/en/application_note/an2834-how-to-get-the-best-adc-accuracy-in-stm32-microcontrollers-stmicroelectronics.pdf
[g4-adc]: https://www.st.com/resource/en/application_note/dm00625282.pdf
[spi-note]: https://www.st.com/resource/en/application_note/dm00725181-enhanced-methods-to-handle-spi-communication-on-stm32-devices-stmicroelectronics.pdf
[dmamux]: https://www.st.com/resource/en/application_note/an5224-introduction-to-dmamux-for-stm32-mcus-stmicroelectronics.pdf
[cache-note]: https://www.st.com/resource/en/application_note/an4839-level-1-cache-on-stm32f7-series-and-stm32h7-series-stmicroelectronics.pdf
[programmer]: https://www.st.com/en/development-tools/stm32cubeprog.html
[bootrom]: https://www.st.com/resource/en/application_note/an2606-introduction-to-system-memory-boot-mode-on-stm32-mcus-stmicroelectronics.pdf
[cmake-presets]: https://cmake.org/cmake/help/latest/manual/cmake-presets.7.html
[freertos]: https://www.freertos.org/media/2018/161204_Mastering_the_FreeRTOS_Real_Time_Kernel-A_Hands-On_Tutorial_Guide.pdf#page=255
[nasa-vv]: https://www.nasa.gov/reference/5-0-product-realization/
[nasa-cm]: https://www.nasa.gov/reference/6-0-crosscutting-technical-management/
[iec-safety]: https://iec.ch/functional-safety/faq
[imu-ds]: https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf
[encoder]: https://www.onsemi.com/products/sensors/inductive-sensing/ncs32100
