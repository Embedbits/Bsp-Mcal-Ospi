# OCTOSPI Peripheral Driver

This module provides an abstraction layer for the **Octo-SPI interface** (`OCTOSPIx`, in the newest devices called
Extended-SPI) of STM32 MCUs: the connection of the **external flash and RAM memories** over 1, 2, 4 or 8 data lines in the
single and the double transfer rate, including the HyperBus memories. It offers the three functional modes of the hardware -
the **indirect** commands with the data transfer in DMA, interrupt or polling mode, the **automatic status polling** and the
**memory-mapped** mode in which the external memory appears in the address space of the CPU (read, execute in place and
write). It is a low-level MCAL module: it owns the OCTOSPI hardware, the application and the other modules never touch the
registers.

The public interface (`Ospi_Port.h`, `Ospi_Types.h`) is **identical for all supported families**. The implementation
for a family lives in its own branch (`Dev/<Family>` for development, `Releases/<Family>` for the released versions), so
a module or an application written against the interface does not change when the MCU family changes.

This README is the landing page and the **specification of the interface** (master). The family branches contain their
own README with everything that is specific to the family: the instances of the device, their settings and the status of
the implementation.

> **Status: implemented for STM32H5 and STM32H7** (branches `Dev/STM32H5`, `Dev/STM32H7`, version 1.0.0): the indirect, the
> automatic polling and the memory-mapped mode, SDR and DTR, the data strobe, HyperBus and the tuning. Unit tests run on the 12
> STM32H5 device lines and on 7 STM32H7 lines (also STM32H7R / STM32H7S), the integration tests without a memory run on
> NUCLEO-H7A3ZI-Q, NUCLEO-H723ZG and NUCLEO-H755ZI-Q. The other families are planned; the interface below stays the
> specification, the sections "STM32H5 implementation" and "STM32H7 implementation" list the details and the deviations.

---

## Intent and purpose

- Typical users are the **external NOR flash** (code executed in place, graphics and audio assets, the file system, the
  firmware update image), the **external PSRAM / HyperRAM** (frame buffers, the heap, the audio buffers) and the
  **serial NAND**. The memory-mapped mode makes the external memory look like the internal one; the indirect mode is
  used for everything that the address space cannot express: the commands (read ID, write enable, erase, write status),
  the programming and the status polling.
- The interface is a **protocol engine** with a programmable frame: instruction, address, alternate bytes, dummy cycles
  and data, every phase with its own number of lines, size and rate. The user describes the command of the memory
  (`ospi_Command_t`) exactly as the datasheet of the memory does; the module sets the registers, starts the command, moves
  the data and reports the end. The knowledge of the memory commands (the sequences of an erase or a write) belongs to a
  **memory driver** on the top of this module, which is written once per memory type and works on all families.
- The user thinks in **hertz**: the module calculates the clock prescaler from the kernel clock for the required memory clock, sets the
  sampling shift, the chip-select high time and the data strobe, and reports the achieved frequency. The high speed
  double-rate modes need the tuning of the sampling with the delay block (the Dlyb module).
- The module hides the differences between the families: the number of instances, the I/O manager that connects the
  instances to the pins, the memory types, the address windows, the DMA and the kernel clock selection differ, the interface stays the same.

What the module is **not**: it does not know the commands of any particular memory, it does not implement a file system
or a flash translation layer, it does not configure the MPU attributes of the memory-mapped window (the memory is cacheable,
device or normal according to the use - the application / the Cache module decides) and it does not serve the
QUADSPI peripheral of the older families (the Qspi module does).

---

## Concept

An instance is identified by `ospi_PeriphId_t`. The module has three working modes of the interface (`ospi_Mode_t`):

| Mode | Functions | Meaning |
|---|---|---|
| **Indirect** | `Ospi_Set_Command`, `Ospi_Set_Read`, `Ospi_Set_Write` | A command with an optional data phase is executed on request; the data are moved by the CPU, the interrupt or the DMA. |
| **Automatic polling** | `Ospi_Set_AutoPolling` | The interface repeats a status read command and compares the answer with a mask and a match value; the callback comes when the memory is ready (the end of an erase or a write) or on the timeout. |
| **Memory-mapped** | `Ospi_Set_MemoryMapped`, `Ospi_Set_MemoryMappedStop` | The external memory is read (and written, where the memory allows it) by normal CPU and DMA accesses in an address window; the interface generates the commands by itself from a read command and a write command. |

The memory and the bus are described by `ospi_MemoryConfig_t`:

| Item | Meaning |
|---|---|
| **Memory type** | `OSPI_MEMORY_STANDARD`, `OSPI_MEMORY_MICRON`, `OSPI_MEMORY_MACRONIX`, `OSPI_MEMORY_MACRONIX_RAM`, `OSPI_MEMORY_APMEMORY`, `OSPI_MEMORY_HYPERBUS_MEMORY`, `OSPI_MEMORY_HYPERBUS_RAM` - selects the protocol details of the hardware (the data strobe and the byte order, the HyperBus latency). |
| **Size** | The size of the memory in bytes (a power of two), the address range of the instance. |
| **Clock** | The memory clock in Hz, the clock mode (idle low / idle high), the free running clock, the sampling shift and the hold delay. |
| **Chip select** | The high time between the commands in clock cycles, the maximum transfer length for the memories with a limited chip-select time (PSRAM, HyperRAM). |
| **Data strobe** | The use of the DQS signal and the double transfer rate (DTR) per phase. |
| **Dual-quad** | Two quad memories in parallel as one octal memory. |
| **Pins** | The clock, the chip select, the data strobe and the data lines from the lists of the device. |

A command (`ospi_Command_t`) has the phases:

| Phase | Items |
|---|---|
| **Instruction** | Value, lines (none / 1 / 2 / 4 / 8), size (8 ... 32 bits), DTR. |
| **Address** | Value, lines, size (8 ... 32 bits), DTR. |
| **Alternate bytes** | Value, lines, size, DTR (the mode bits of the quad read). |
| **Dummy cycles** | The number of the clock cycles before the data. |
| **Data** | Lines, the number of bytes, DTR, the data strobe on / off. |
| **Options** | Send the instruction only once (the continuous read), the HyperBus latency mode. |

Rules:

1. `Ospi_Init` configures the instance (the clock, the memory description, the pins, the interrupt, the DMA) and leaves the interface
   idle; one memory per instance is connected.
2. Only one mode is active at a time. The indirect commands and the polling are refused while the memory-mapped mode
   runs (`Ospi_Set_MemoryMappedStop` first); the module does not abort a running transfer silently. `Ospi_Set_Abort`
   aborts the current command of any mode.
3. A command is a **request**: `Ospi_Set_Read` and `Ospi_Set_Write` return at once, the data move in the DMA or the ISR mode (or are
   served by `Ospi_Task` in the POLL mode) and the complete callback reports the end; the same request and the same callbacks are used
   in all modes. The data phase longer than the hardware counter is split by the module.
4. The module checks the command before the first register write: the number of lines against the instance and the mode,
   the sizes, the DTR against the memory type, the address inside the size of the memory, the data buffer and the length.
5. The automatic polling ends with the callback `OSPI_POLL_MATCH` or `OSPI_POLL_TIMEOUT` (the timeout in cycles in the
   request); the polling can be stopped by `Ospi_Set_Abort`.
6. The memory-mapped mode needs a read command (and a write command for a writable memory, for example the PSRAM); an
   optional timeout deactivates the clock and the chip select after the period of the inactivity (the saving of the power).
   The base address of the window is given by `Ospi_Get_MappedBaseAddress`.
7. The errors (transfer error - an access beyond the size, a timeout, an invalid command, the FIFO error, the DMA error) are
   reported by the error callback with the error mask; the interface is brought back to the idle state.

---

## Supported families

Every family gets its own story, its own tasks and its own branches `Dev/<Family>` and `Releases/<Family>` cut from this
master.

| Family | Branch | Interface | Status |
|---|---|---|---|
| STM32H5 | `Dev/STM32H5` | `OCTOSPI1` on STM32H523, H533, H543, H553, H562, H563, H573; `OCTOSPI1`, `OCTOSPI2` and the I/O manager `OCTOSPIM` on STM32H5E / H5F; indirect, polling and memory-mapped mode with the read and the write, single / dual / quad / octal lines, SDR and DTR, data strobe, HyperBus, Xccela and XSPI memories, dual-quad configuration; not on STM32H503 | implemented, unit tests on 12 lines, integration tests not run on hardware |
| STM32U5 | `Dev/STM32U5` | `OCTOSPI1`, `OCTOSPI2` and the I/O manager (the hexadeca-SPI `HSPI1` of some lines is not covered) | planned |
| STM32H7 | `Dev/STM32H7` | `OCTOSPI1`, `OCTOSPI2` and the I/O manager `OCTOSPIM` on STM32H72x / H73x / H7A3 / H7B0 / H7B3, `XSPI1`, `XSPI2` and the `XSPIM` on STM32H7R / STM32H7S (the STM32H742 ... H757 have the QUADSPI - Qspi module), see "STM32H7 implementation" | implemented, unit tests on 7 lines, integration tests without a memory on 3 boards |
| STM32L4 | `Dev/STM32L4` | `OCTOSPI1`, `OCTOSPI2` on the L4+ lines that have them (the other lines have the QUADSPI - Qspi module) | planned |
| STM32F4, STM32F7, STM32G4 | `Dev/STM32F4` ... | the QUADSPI of these families is served by the Qspi module - this module is a stub that returns `OSPI_REQUEST_ERROR` | planned |
| STM32U3 | `Dev/STM32U3` | device dependent | planned |

A function without a meaning in a family stays in the interface, returns `OSPI_REQUEST_ERROR` and suppresses the unused
parameters (for example the octal lines on an interface with quad lines only, the HyperBus on an instance without it,
the second instance of a device that has one).

---

## Public interface in short (proposal)

| Group | Functions |
|---|---|
| Module management | `Ospi_Get_ModuleVersion`, `Ospi_Init`, `Ospi_Deinit`, `Ospi_Task`, `Ospi_Get_DefaultConfig` |
| Memory and clock | `Ospi_Set_ClkFreq` / `Get`, `Ospi_Set_MemoryConfig` / `Get`, `Ospi_Set_Tuning` |
| Indirect mode | `Ospi_Set_Command`, `Ospi_Set_Read`, `Ospi_Set_Write` |
| Automatic polling | `Ospi_Set_AutoPolling` |
| Memory-mapped mode | `Ospi_Set_MemoryMapped`, `Ospi_Set_MemoryMappedStop`, `Ospi_Get_MappedBaseAddress` |
| Control and state | `Ospi_Set_Abort`, `Ospi_Get_State`, `Ospi_Get_XferError` |
| Interrupts | `Ospi_Set_IrqPriority` / `Get`, the callbacks are a part of the configuration |
| Pins | `Ospi_InitClkGpio`, `Ospi_InitNcsGpio`, `Ospi_InitDqsGpio`, `Ospi_InitDataGpio`, `Ospi_InitIoManager` |

```c
ospi_ModuleVersion_t Ospi_Get_ModuleVersion     ( void );

ospi_RequestState_t  Ospi_Init                  ( const ospi_Config_t * const ospiConfig );
ospi_RequestState_t  Ospi_Deinit                ( ospi_PeriphId_t periphId );
void                 Ospi_Task                  ( void );
ospi_RequestState_t  Ospi_Get_DefaultConfig     ( ospi_Config_t * const ospiConfig );

ospi_RequestState_t  Ospi_Set_ClkFreq           ( ospi_PeriphId_t periphId, ospi_Frequency_Hz_t clkFreq );
ospi_RequestState_t  Ospi_Get_ClkFreq           ( ospi_PeriphId_t periphId, ospi_Frequency_Hz_t * const clkFreq );
ospi_RequestState_t  Ospi_Set_Tuning            ( ospi_PeriphId_t periphId );

ospi_RequestState_t  Ospi_Set_Command           ( ospi_PeriphId_t periphId, const ospi_Command_t * const command );
ospi_RequestState_t  Ospi_Set_Read              ( ospi_PeriphId_t periphId, const ospi_Command_t * const command, ospi_Data_t * const buffer );
ospi_RequestState_t  Ospi_Set_Write             ( ospi_PeriphId_t periphId, const ospi_Command_t * const command, const ospi_Data_t * const buffer );

ospi_RequestState_t  Ospi_Set_AutoPolling       ( ospi_PeriphId_t periphId, const ospi_Command_t * const command, const ospi_PollConfig_t * const pollConfig );

ospi_RequestState_t  Ospi_Set_MemoryMapped      ( ospi_PeriphId_t periphId, const ospi_MappedConfig_t * const mappedConfig );
ospi_RequestState_t  Ospi_Set_MemoryMappedStop  ( ospi_PeriphId_t periphId );
ospi_RequestState_t  Ospi_Get_MappedBaseAddress ( ospi_PeriphId_t periphId, ospi_Address_t * const baseAddress );

ospi_RequestState_t  Ospi_Set_Abort             ( ospi_PeriphId_t periphId );
ospi_RequestState_t  Ospi_Get_State             ( ospi_PeriphId_t periphId, ospi_State_t * const ospiState );
ospi_RequestState_t  Ospi_Get_XferError         ( ospi_PeriphId_t periphId, ospi_XferError_t * const xferError );
```

Every function returns `OSPI_REQUEST_OK` / `OSPI_REQUEST_ERROR` and checks its parameters and the state of the module
before it touches a register.

| Type | Meaning |
|---|---|
| `ospi_Config_t` | Instance, kernel clock source, memory description and clock, transfer mode (`OSPI_XFER_MODE_POLL` / `ISR` / `DMA`), DMA channel and priority, pins, callbacks, interrupt priority |
| `ospi_Command_t` | The phases of a command (see above) and the data length |
| `ospi_PollConfig_t` | Match value, mask, match mode (`AND` / `OR`), the polling interval in clock cycles, the automatic stop, the timeout |
| `ospi_MappedConfig_t` | Read command, write command, the timeout of the inactivity |
| `ospi_State_t` | `OSPI_STATE_IDLE`, `OSPI_STATE_BUSY`, `OSPI_STATE_POLLING`, `OSPI_STATE_MEMORY_MAPPED`, `OSPI_STATE_ERROR` |
| `ospi_XferError_t` | Bit mask: transfer error, timeout, invalid command, FIFO error, DMA error |
| Callbacks | `XferCompleteCallback`, `PollCallback( result )`, `ErrorCallback` |

---

## Usage

### Reading the identification of a NOR flash and switching to the memory-mapped quad read

```c
#include "Ospi_Port.h"

static ospi_Data_t jedecId[ 3u ];

ospi_Config_t ospiConfig;

(void)Ospi_Get_DefaultConfig( &ospiConfig );

ospiConfig.PeriphId           = OSPI_PERIPH_1;
ospiConfig.Memory.Type        = OSPI_MEMORY_STANDARD;
ospiConfig.Memory.SizeBytes   = 16u * 1024u * 1024u;          /* 128 Mbit */
ospiConfig.Memory.ClkFreq     = 50000000u;
ospiConfig.XferMode           = OSPI_XFER_MODE_DMA;
(void)Ospi_Init( &ospiConfig );

ospi_Address_t baseAddress = 0u;

const ospi_Command_t readId =
{
    .Instruction = 0x9Fu, .InstructionMode = OSPI_LINES_1, .InstructionSize = OSPI_SIZE_8_BIT,
    .DataMode    = OSPI_LINES_1, .DataLength = 3u,
};

(void)Ospi_Set_Read( OSPI_PERIPH_1, &readId, jedecId );           /* the complete callback reports the end */

const ospi_MappedConfig_t mapped =
{
    .ReadCommand = { .Instruction = 0xEBu, .InstructionMode = OSPI_LINES_1, .InstructionSize = OSPI_SIZE_8_BIT,
                     .AddressMode = OSPI_LINES_4, .AddressSize = OSPI_SIZE_24_BIT,
                     .DummyCycles = 6u, .DataMode = OSPI_LINES_4 },
};

(void)Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped );
(void)Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, &baseAddress );   /* the flash is read as the memory from baseAddress */
```

### Waiting for the end of a programming by the automatic polling

```c
const ospi_Command_t readStatus =
{
    .Instruction = 0x05u, .InstructionMode = OSPI_LINES_1, .InstructionSize = OSPI_SIZE_8_BIT,
    .DataMode    = OSPI_LINES_1, .DataLength = 1u,
};

const ospi_PollConfig_t waitReady =
{
    .Match = 0x00u, .Mask = 0x01u,                           /* the WIP bit is cleared    */
    .MatchMode = OSPI_MATCH_AND, .Interval = 0x10u,
    .TimeoutCycles = 500000u,
};

(void)Ospi_Set_AutoPolling( OSPI_PERIPH_1, &readStatus, &waitReady );   /* PollCallback( OSPI_POLL_MATCH ) */
```

---

## Behaviour and limits

- **Execute in place and writes.** A flash cannot be read while it is being programmed or erased. The programming and the erase
  need the indirect mode, so the memory-mapped mode is stopped first and the code that runs from this flash must be
  running from the RAM or from another memory meanwhile. The memory driver on the top of the module takes care of it.
- **Clock and tuning.** The memory clock is the kernel clock divided by the prescaler; the achieved frequency is read back.
  The double-rate and the high-frequency modes need the data strobe and the tuning of the sampling with the delay block
  (the Dlyb module); the module offers the modes that need the tuning only when it is available.
- **Memory-mapped writes and the chip select.** The PSRAM / HyperRAM limit the time of a transaction (the chip-select low
  time); the maximum transfer in the configuration splits the long accesses. The refresh rate parameter applies to these memories.
- **Cache and the MPU.** The window can be cacheable; the coherency of the data cache with the writes and the DMA, and the
  attributes of the region (the speculative accesses of the Cortex-M7 into the PSRAM window), are the task of the
  application (the Cache module, the MPU configuration).
- **Power.** The clock of the interface and the memory are stopped when the interface is idle (the free running clock off); the timeout of the memory-mapped
  mode saves the power of the memory.
- **Not part of the first version:** the commands of particular memories, the HSPI of STM32U5, the second memory on one
  instance beyond the dual-quad, the prefetch of the memory-mapped reads, the secure aliases of the registers.

---

## Dependencies

- **Rcc** - peripheral clock, kernel clock source selection and frequency, reset
- **Nvic** - interrupt of the instance
- **Gpio** - clock, chip select, data strobe and data pins (the I/O manager mapping where the device has it)
- **Gpdma** - DMA transfers of the indirect mode
- **Dlyb** - the delay block for the sampling tuning of the high speed modes (a module of its own, planned)
- **RAL (Register Abstraction Layer)** - used internally to access the registers

All mandatory RCC, NVIC, GPIO and DMA configurations are handled internally.

---

## Testing

- **Unit tests** (host, Unity + CMock + RegMem): the clock prescaler calculation, the validation of the commands (lines,
  sizes, DTR, address range), the mapping of the command to the registers for every phase combination, the transfer flow in
  the POLL / ISR / DMA mode, the splitting of a long data phase, the automatic polling (match, timeout, abort), the
  memory-mapped start / stop and the rejected calls in the wrong mode, the error mapping.
- **Integration tests** (target, probe-rs): the read of the identification, the erase - program - read back of a sector
  with the polling, the memory-mapped read compared with the indirect read, the execute-in-place of a test function, a
  PSRAM write / read pattern in the memory-mapped mode, the throughput measurement in every supported mode.

---

## Interface conventions

The module follows the common rules of the MCAL layer, so that it behaves like the other modules:

- **Lists instead of free members.** Everything that the hardware restricts (the pins, the kernel clock sources, the DMA
  channels, the triggers and the other selectable sources) is a `typedef enum` list with exactly the items that are valid
  for the device line; a pin is an item `OSPI_<SIGNAL>_PIN_<INSTANCE>_P<port><pin>` and there is an `*_UNUSED` item. A choice
  that is not in the list cannot be written.
- **Own peripheral only.** The module calls only the registers / LL functions of its own peripheral. The clocks, the
  interrupts, the pins, the DMA and the EXTI lines go through the API of the Rcc, Nvic, Gpio, Gpdma and Exti modules; a
  missing function is added to that module, it is not bypassed.
- **Init verifies itself.** `Ospi_Init` checks the result at the end; when it is not as required, the module is
  deinitialized and an error is returned. The waiting for the hardware is a loop on the register state with a timeout,
  never a blind delay.
- **Transfer modes.** Where the module moves data, the POLL (served by `Ospi_Task`), ISR and DMA modes have the same
  configuration structure, the same request and the same callbacks (error, half transfer, transfer complete).
- **Flags and states are enums of the module** (`ospi_FunctionState_t`, `ospi_FlagState_t`), the limits and the constants are
  named, there are no magic numbers in the interface.
- **Unsupported functions stay.** A function without a meaning in a family keeps its signature, suppresses the unused
  parameters and returns `OSPI_REQUEST_ERROR`.
- **Documentation.** Every function and type has a Doxygen description, the main header has the `\defgroup`.

---

## STM32H5 implementation

Instances and pins. `OCTOSPI1` exists on every STM32H5 line except STM32H503 (the module returns `OSPI_REQUEST_ERROR` there); the
STM32H5E4, H5E5, H5F4 and H5F5 have `OCTOSPI2` and the I/O manager `OCTOSPIM` as well. The pin lists (`Ospi_Pins.h`) are generated from the
STM32CubeMX database: on STM32H523, H533, H543, H553, H562, H563 and H573 the pins belong to the instance (`OSPI_CLK_PIN_OSPI1_PB2`), on
the STM32H5E / H5F lines they belong to a port of the I/O manager (`OSPI_CLK_PIN_PORT1_P<port><pin>`) and the instance that drives the port follows
from the I/O manager mode (`Ospi_InitIoManager`: direct, swapped, multiplexed to port 1 or 2). The kernel clock source is HCLK, PLL1Q, PLL2R or
PER (`OSPI_CLK_SRC_OSPIx_*`); the memory clock is the kernel clock divided by 1 .. 256, never above the required frequency.

Requests. A command is checked before the first register write: lines against the data pins of the instance (one line needs the pins of the
dual interface), sizes, dummy cycles (at least one for a dual, quad or octal read), the address and the length inside the memory, the
even address and length of the dual-quad configuration, the double transfer rate, the data strobe (needs its pin) and the HyperBus frame (address phase
of eight lines, 32 bits, DTR, data phase of eight lines, DTR, data strobe, no dummy cycles, even address and length). The data movement of
`Ospi_Set_Read` / `Ospi_Set_Write` runs in `Ospi_Task` (POLL), in the interrupt (ISR) or in a GPDMA channel (DMA, 32-bit words for an aligned buffer and
length, bytes otherwise); the DMA splits a data phase longer than 65532 bytes into commands that continue at the next address (a command without
an address phase cannot be split and is refused). The callbacks are the transfer complete, the poll (match / timeout) and the error callback.

Deviations from the specification above:

- `Ospi_InitNclkGpio` (the inverted clock pin of the 1.8 V HyperBus), `Ospi_Set_MemoryConfig` / `Ospi_Get_MemoryConfig` and the type
  `ospi_IoManagerConfig_t` of `Ospi_InitIoManager` are added; the chip select output (`ospi_ChipSelect_t`) exists on the lines with a second chip select.
- There is no half transfer callback: the interface moves the data of a command in one piece.
- `TimeoutCycles` of the polling counts the calls of `Ospi_Task` (the interface has no timeout of the polling); `AutoStop` is
  `ospi_PollStop_t` and the default (zero) stops the polling at the first match.
- `SendInstrOnce` is refused: the reference manuals of the STM32H5 do not describe the bit.
- `OSPI_MEMORY_APMEMORY` uses the standard mode of the hardware, `OSPI_MEMORY_HYPERBUS_RAM` selects the HyperBus register space (`MTYP` = 5).
- STM32H543 and STM32H553 have `OCTOSPI1` (RM0481 chapter 25), the proposal above lists them without it.
- The memory-mapped window of `OCTOSPI1` is at 0x90000000, of `OCTOSPI2` at 0x70000000, 256 MiB at most; `Ospi_Set_MemoryMappedStop` expects that
  the application has read back its last write.
- The tuning (`Ospi_Set_Tuning`) calibrates the delay block (Dlyb) for the kernel clock, tries the phases with the test of the application
  (`ospi_TuningConfig_t`) and keeps the delay block in the sampling path; a change of the memory clock drops it, an empty window returns an error.

Not part of the first version: the wrapped read (`WPCCR` registers), the address offset, the prefetch switch, the extended memory, the fairness counter
(`MAXTRAN`) of the multiplexed I/O manager mode (the refresh counter `RefreshCycles` is available for it), the bus error interrupt and the secure
aliases. The data cache is not touched: the data cache of the STM32H5 caches the external memory window only, so the application invalidates it
(Cache module) after an indirect write to the memory it reads in the memory-mapped mode.

Errata (checked in ES0621 Rev 2 for STM32H523 / H533 and ES0565 Rev 7 for STM32H562 / H563 / H573, section numbers ES0621 / ES0565; the STM32H503 has no
OCTOSPI, no errata sheet was available for the STM32H543, H553 and the H5E / H5F lines, the same handling is applied on every line). Applied in the module:
"memory-mapped write error response when DQS output is disabled" (2.4.1 / 2.5.1, bug AB#2094: DQSE is always set in the write frame of the
memory-mapped mode); "TCF set twice on an abort" (2.4.2 / 2.5.2, bug AB#2095: the flags are cleared after an abort and before every request);
"deadlock in clock mode 3 when prefetching the 64 upper memory bytes" (2.4.3 / 2.5.3, bug AB#2096: the memory-mapped mode is refused in clock mode 3);
"deadlock or write-data corruption after spurious write to a misaligned address in OCTOSPI_AR" (2.4.5 / 2.5.5, bug AB#2098: an indirect octal DTR write
with the data strobe at an odd address is refused, the dual-quad configuration refuses every odd address); "indirect write mode limited to 256 Mbytes"
(2.4.7 / 2.5.7, bug AB#2099: an indirect write beyond the first 256 Mbytes is refused); "ABORT does not generate an AHB error for undefined-length
incremental bursts" (2.4.9 / 2.5.9, bug AB#2101: a barrier ends the accesses of the CPU before the abort of the memory-mapped mode, the accesses of other
bus masters are finished by the application); "transactions limited to 8 Mbytes in OctaRAM" (2.4.11 / 2.5.11, bug AB#2103: a Macronix RAM above 8 Mbytes is
refused); "automatic status-polling and multiplexed modes, OCTOSPI_DLR cleared" (2.4.13 / 2.5.13, bug AB#2104: a one-byte status is polled with
DLR = 1 and the second byte masked when the I/O manager multiplexes the instances); "Octo-SPI memory data failure when using HCLK as kernel clock"
(2.2.12 / 2.2.26, bug AB#2105: the HCLK kernel clock is refused when the AHB divider is not 1). Avoided by design, with a unit test: the memory wrap
instruction without DQS (2.4.4 / 2.5.4, bug AB#2097) and the read data corruption after a wrap transaction (2.4.10 / 2.5.10, bug AB#2102) because the wrap
registers are never written, the MSEL bit (2.4.8 / 2.5.8, bug AB#2100) because the module never sets bit 7 or bit 30 of OCTOSPI_CR. Not applicable, no
bug: "deadlock on consecutive out-of-range memory-mapped write operations" (2.4.6 / 2.5.6) depends on the sequence of the writes of the bus masters to
the window, the application must not write consecutively across the end of the memory; "variable latency is not supported when a refresh collision
occurs during a write access to some OctaRAM memories" (2.4.12 / 2.5.12) is solved in the external memory (the application selects the fixed latency in
the configuration register of the memory with `Ospi_Set_Command`), the controller has no setting for it.

`Ospi_InitIoManager` enables the clock of the I/O manager itself (`RCC_PERIPH_OCTOSPIM` of the Rcc, `RCC_AHB4ENR.OCTOSPIMEN`) before it writes the
register and leaves it enabled; the DMA request of `OCTOSPI2` is `GPDMA_REQ_OCTOSPI2` of the Gpdma.

---

## STM32H7 implementation

Branch `Dev/STM32H7`, library `Ospi_Lib`. The port of the STM32H5 module (the same `Ospi_Port.h`, the logic of `Ospi.c`
kept; RM0468 / RM0455 chapters OCTOSPI and OCTOSPIM, RM0477 chapter 24 XSPI). The unit tests (77 cases) pass on STM32H723,
H743, H755, H7A3, H7B3, H7R3 and H7S7 (H743 / H755: the no-peripheral case). The integration tests without a memory (6
cases: version, initialization in the transfer modes, memory clock, memory description, abort and tuning refused,
memory-mapped start / stop) pass on NUCLEO-H7A3ZI-Q and NUCLEO-H723ZG; NUCLEO-H755ZI-Q (no OCTOSPI) runs the no-peripheral
behaviour; the firmware of STM32H7S3 builds.

### Not verified

- A transfer with a memory: no board of the IT agent has the fixture `OSPI_MEMORY` (the five memory cases are ignored).
- STM32H7R / STM32H7S on hardware (NUCLEO-H7S3L8 is not on the IT agent), with it the DMA mode and the calibration of the
  high-speed interface.

### Variants

| Lines | Instances | I/O manager | Tuning | DMA mode | Kernel clock |
|---|---|---|---|---|---|
| STM32H723 / H725 / H730 / H733 / H735, STM32H7A3 / H7B0 / H7B3 | `OCTOSPI1`, `OCTOSPI2` | `OCTOSPIM`, routing in `PCR1` / `PCR2` | delay block `DLYB_OCTOSPI1` / `2` (Dlyb module) | refused (the OCTOSPI has MDMA requests only) | one `OCTOSPISEL` for both: HCLK, PLL1Q, PLL2R, per_ck |
| STM32H7R3 / H7R7 / H7S3 / H7S7 | `XSPI1`, `XSPI2` (the IP of STM32H5) | `XSPIM`, `MODE` bit as on STM32H5 | automatic calibration of the high-speed interface | HPDMA1 only (GPDMA1 has no XSPI request) | `XSPI1SEL` / `XSPI2SEL`: HCLK5, PLL2S, PLL2T |
| STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757 | none (QUADSPI) | - | - | - | every function returns `OSPI_REQUEST_ERROR` |

- **Register names.** The module uses the OCTOSPI names of the STM32H5 CMSIS header, which defines them as aliases of the
  XSPI names; `Ospi_Reg.h` defines the same aliases for the CMSIS header of STM32H7R / STM32H7S (XSPI names only). The
  dual-memory bit of STM32H5 is the dual-quad bit `DQM` of the OCTOSPI.
- **Pins.** Every pin belongs to a port of the I/O manager (`OSPI_xxx_PIN_PORTn_Pyy`, generated from the CubeMX database by
  `work/Ospi/gen_ospi_pins_h7.py`). The OCTOSPI has no second chip select (`OSPI_CHIP_SELECT_2` is refused), the XSPI has
  `NCS1` / `NCS2` per port. The pins of the 16-bit memories of the XSPI (`DQS1`, `IO8` ... `IO15`) are not offered.
- **I/O manager of the OCTOSPI.** `Ospi_InitIoManager` writes `OCTOSPIM_PCR1` / `PCR2`: direct = the reset values,
  swapped = exchanged, multiplexed = the clock, DQS and data signals of the shared port are sourced from `OCTOSPI1` (the I/O
  matrix sees the multiplexed bus as `OCTOSPI1`) and the chip select of `OCTOSPIn` stays on the port n (RM0468 / RM0455
  "Pin mapping in Multiplexed mode"); the chip select pin of an instance belongs to its own port then.
- **Chip select high time.** `CSHT` has 3 bits on the OCTOSPI (`OSPI_CS_HIGH_TIME_MAX` = 8 cycles) and 6 bits on the XSPI.
- **Tuning of the XSPI.** `Ospi_Set_Tuning` writes the prescaler again with its value (RM0477 24.4.19: a new automatic
  calibration of the DLL at the next transfer) and runs the test of the application once; the phase range of the
  configuration is not used. Memories without DQS are sampled with the delay of the DLL master (`XSPI_CALMR`), which the
  module does not tune.
- **No cache maintenance.** The buffers of a DMA transfer have to be in a memory the HPDMA1 reads coherently.
- **Kernel clock HCLK.** The STM32H5 erratum of the HCLK below SYSCLK (ES0621 2.2.12, ES0565 2.2.26) is not in the errata
  sheets of STM32H7: the HCLK is accepted with any AHB divider.
- **Interrupts.** `OCTOSPI1` / `OCTOSPI2` or `XSPI1` / `XSPI2`, the handlers end with `__DSB()` (Cortex-M7).

### Errata (Bug AB#2462)

ES0491 section 2.8 (STM32H72x / H73x), ES0478 section 2.6 (STM32H7A3 / H7B0 / H7B3), ES0596 sections 2.4 / 2.5 (STM32H7R /
STM32H7S).

| Erratum | Sheets | Handling |
|---|---|---|
| Memory-mapped write error response when DQS output is disabled | all | `DQSE` is always set in the write frame of the memory-mapped mode |
| Deadlock or write-data corruption after spurious write to a misaligned address in the AR register | ES0491, ES0596 | an indirect octal DTR write without the data mask needs an even address and length |
| Transactions are limited to 8 Mbytes in OctaRAM memories | ES0491, ES0596 | a Macronix RAM above 8 Mbytes is refused |
| In automatic status-polling and multiplexed modes, the controller does not request the port if less than two bytes are sent per cycle when XSPI_DLR is cleared | ES0596 | a one-byte status is polled with two bytes |
| Hybrid wrap registers not functional; hybrid wrap data transfer corruption upon an internal event; memory wrap instruction not enabled when DQS is disabled; read data corruption when a wrap transaction is followed by a linear read to the same MSB address; read-modify-write operation does not clear the MSEL bit | ES0491, ES0478, ES0596 | avoided, the wrap registers and `MSEL` are never written |
| Byte possibly dropped during an SDR read in clock mode 3 when a transfer gets automatically split; received data corrupted after arbitration ownership toggles when using clock mode 3 and no DQS for read direction | ES0491, ES0478 | clock mode 3 is refused on the OCTOSPI (the multiplexed mode supports clock mode 0 only as well) |
| Single-, dual- and quad-SPI modes not functional with DQS input enabled | ES0491, ES0478 | the data strobe is accepted with an octal data phase only |
| OCTOSPI DDR mode not supported with DQS disabled | ES0478 | a DTR data phase without the data strobe is refused (not HyperBus) |
| Indirect read and automatic status-polling transfers without address phase not starting | ES0478 | an octal read / polling without an address phase is refused |
| Spurious interrupt in AND-match polling mode with full data masking | ES0491, ES0478 | the AND match with the mask 0 is refused |
| Automatic status-polling mode cannot be used with HyperFlash memories | ES0491 | the polling of a HyperBus memory is refused |
| At least six cycles memory latency must be set when DQS is used for HyperBus memories | ES0491 | the HyperBus access time starts at six cycles |
| DTR octal-SPI indirect read data corrupted if last two bytes are read at a specific condition | ES0478 | avoided: the CPU reads the FIFO byte by byte, no DMA mode |
| Odd address alignment and odd byte number not supported at specific conditions; data not sampled correctly on reads without DQS and with less than two cycles before the data phase; additional bytes read in indirect mode with DQS input enabled when data length is too short | ES0491, ES0478 | the application builds the commands accordingly (documented) |
| Deadlock can occur under certain conditions (multiplexed mode); period defined in MAXTRAN bitfield not respected in specific condition | ES0491, ES0478, ES0596 | the application enables MAXTRAN / REFRESH / CSBOUND / timeout or keeps room in the FIFO |
| XSPI deadlock or RAM content corrupted on CSBOUND split during prefetch, when DQS is disabled; CALMAX bit not set; variable latency not supported on a refresh collision of some OctaRAM memories; certain quad memories may be reset during arbitration while in single-SPI mode; IO states during the dummy cycles of a write (documentation) | ES0596 | the 16-bit / dual-octal modes are not offered, `CALMAX` is not read, the rest is application side |

The workarounds of STM32H5 that the STM32H7 sheets do not list are kept (the flags cleared before every request, the
memory-mapped mode refused in clock mode 3, the indirect write limited to 256 Mbytes, the barrier before the abort of the
memory-mapped mode).

---

## Repository layout and branches

The master holds this README and the license. The family branches (`Dev/<Family>`, `Releases/<Family>`) hold:

| Path | Content |
|---|---|
| `README.md` | README of the family: the instances of the device, specifics, errata, status |
| `Ospi_Port.h`, `Ospi_Types.h` | Public interface (identical in all families) |
| `Ospi*.c`, `Ospi.h` | Implementation of the family |
| `CMakeLists.txt` | Library `Ospi_Lib` of the EmBi platform |
| `Tests/UnitTests` | Unit tests (Unity + CMock + RegMem) |
| `Tests/IntegrationTests` | Integration tests on the target (probe-rs) |

A change of the public interface is made in all families.

---

## CMake integration

```cmake
target_link_libraries( User_Lib PRIVATE Ospi_Lib )
```

1. Link `Ospi_Lib` to your CMake library.
2. Include `Ospi_Port.h` in your project.
3. Configure the module as needed for your hardware.

---

## License

This project is licensed under the **Creative Commons Attribution-NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** - [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.
