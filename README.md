# SAI Peripheral Driver

This module provides an abstraction layer for the **serial audio interface** (`SAIx`) of STM32 MCUs: the transmission and
the reception of digital audio (I2S, MSB / LSB justified, PCM / DSP, TDM, AC'97, and where the instance has it SPDIF and PDM
microphones), the generation of the audio clocks for a given sample rate and the continuous streaming of the samples
through the DMA. It is a low-level MCAL module: it owns the SAI hardware, the application and the other modules never
touch the registers.

The public interface (`Sai_Port.h`, `Sai_Types.h`) is **identical for all supported families**. The implementation
for a family lives in its own branch (`Dev/<Family>` for development, `Releases/<Family>` for the released versions), so
a module or an application written against the interface does not change when the MCU family changes.

This README is the landing page and the **specification of the interface** (master). The family branches contain their
own README with everything that is specific to the family: the instances of the device, their settings and the status of
the implementation.

> **Status: STM32H5 and STM32H7 implemented** (branches `Dev/STM32H5`, `Dev/STM32H7`). STM32H5: instances SAI1 and SAI2
> of the STM32H562 / H563 / H573 and STM32H5E4 / H5E5 / H5F4 / H5F5 lines (the other STM32H5 lines have no SAI, every
> function returns `SAI_REQUEST_ERROR` there), unit tests on all 12 lines, integration tests compiled but not run on
> hardware. STM32H7: SAI1 .. SAI4 per line, unit tests on 7 lines, integration tests on NUCLEO-H7A3ZI-Q, NUCLEO-H723ZG
> and NUCLEO-H755ZI-Q, see [STM32H7 implementation](#stm32h7-implementation). Other families: design, the interface
> below is the specification.

---

## STM32H5 implementation

| Item | STM32H5 |
|---|---|
| Instances | `SAI1`, `SAI2` (two sub-blocks A and B, 8-word FIFO); SPDIF output on both, PDM interface on `SAI1` only (`D[3:1]`, `CK[2:1]`, up to three microphone pairs) |
| Kernel clock | PLL1 Q, PLL2 P or PLL3 P (`sai_ClkSrc_t`), one source for both sub-blocks of an instance, selected through the Rcc module |
| Transfer | DMA (Gpdma, one channel per sub-block), circular or one shot buffer; no POLL / ISR transfer mode |
| Protocols | I2S, MSB / LSB justified, PCM short / long, TDM, AC'97, SPDIF output (`SAI_PROTOCOL_*`), PDM |
| Files | `Sai.c` (module), `Sai_Cfg.c` (frame, clock and register value calculations without register access), `Sai_Reg.c` (register access), `Sai_Pins.h` (generated pin lists) |

How the interface behaves on STM32H5:

- `Sai_Init` checks everything before it writes a register (lists, role and synchronization rules, protocol rules, pins of
  the block, frame layout, kernel clock and the divider with the tolerance `MaxRateErrorPpm`), then configures the
  kernel clock and the interrupt of the instance, the registers (verified by the read-back) and the pins; a failed step
  deinitializes the block. The block is left stopped.
- The sample rate of a master block is the kernel clock divided by `MCKDIV` (1..63) and by 256 / 512 (master clock output,
  the frame is `2^n` bits) or by the frame length (no master clock output); the closer of the two neighbouring dividers is
  used, `Sai_Get_SampleRate` / `Sai_Get_SampleRateError` return the achieved rate and its error in ppm.
- Synchronization: `SAI_SYNC_INTERNAL` takes the clocks of the other sub-block of the instance, `SAI_SYNC_EXTERNAL` the
  clocks of the other instance (the providing block sets `SyncOutput`). The slave is enabled before the master; the master
  is disabled before the slave (RM0481 "Disabling the SAI"), the module checks both orders.
- PDM: `Sai_Set_PdmConfig` (SAI1 only) first, then `Sai_Init` of the block A with `SAI_PROTOCOL_PDM`; no other block is
  needed. `Sai_Set_PdmConfig` enables the kernel clock of SAI1 when no sub-block is initialized (the source of the block A
  replaces it in `Sai_Init`); the clock is released by `Sai_Deinit` of the last sub-block or by `Sai_Set_PdmInactive` when
  no sub-block is initialized. The block is a master
  receiver, `SampleRate` is the frame synchronization rate (the bitstream clock is `8 x SampleRate`), the frame is 16 bits per
  microphone pair. The first two frames after the start are invalid and the decimation is a task of the application.
- SPDIF: master transmitter, 32 bit items (`sai_Sample32_t`, bits 26..24 are the status bits, 23..0 the data), the buffer
  holds whole SPDIF blocks (a multiple of 384 items); after an underrun the stream is restarted by `Sai_Set_XferStop` and
  `Sai_Set_XferStart` (RM0481 recovery sequence).
- The module does no cache maintenance.

Deviations from the specification above (reasons):

- Added functions: `Sai_Get_DefaultPdmConfig`, `Sai_Get_SampleRateError`, `Sai_Get_MclkOutput`, `Sai_Set_XferErrorClear`.
  `Sai_InitPdmGpio` is split into `Sai_InitPdmClkGpio` and `Sai_InitPdmDataGpio` (two pin lists).
- The buffer of a stream is `void *`, its items are `sai_Sample_t` (16 bit, data sizes up to 16 bits) or `sai_Sample32_t`
  (32 bit); the callbacks `XferHalfCallback` / `XferCompleteCallback` take no parameter, `ErrorCallback` gets the
  `SAI_XFER_ERROR_*` bit mask.
- The README text "the master is stopped last" contradicts RM0481 59.4.15 (the master is disabled first); the hardware rule is
  implemented.
- Kernel clock sources are limited to the three PLL outputs: the Rcc module reports no frequency for the `PER` and the
  `CKIN` source of the SAI clock multiplexer.
- The sample rate and the master clock output change only on a stopped block (`MCKDIV` has to be configured with `SAIEN = 0`).
- The underrun sends zero slots in hardware; `MuteValue` applies to the mute mode, `AutoMute` mutes the transmitter after an
  underrun. A one shot buffer keeps the block running after the complete callback until `Sai_Set_XferStop`.
- Errata: ES0565 (STM32H562 / H563 / H573) and ES0621 (STM32H523 / H533) contain no SAI item; there is no errata sheet of the
  STM32H5E / H5F lines among the references, so for them the errata are not verified.

---

## STM32H7 implementation

Branch `Dev/STM32H7`, library `Sai_Lib`. The port of the STM32H5 module (the same interface; RM0433, RM0399, RM0455,
RM0468, RM0477 chapter SAI, the same registers as STM32H5). Status: implemented. The unit tests (102 cases) pass on
STM32H723, H743, H755, H7A3, H7B3, H7R3 and H7S7. The integration tests pass on NUCLEO-H7A3ZI-Q (9 pass), NUCLEO-H723ZG
(9 pass, SAI4 included) and NUCLEO-H755ZI-Q (10 pass): the initialization of the instances, the sample rate on the PLL2,
the one shot / circular / SPDIF streams on a DMA1 stream, the internal synchronization, the mute and the rejected SAI4
stream; the loop-back and the PDM microphone need fixtures that no board has. The firmware also builds for STM32H7S3
(NUCLEO-H7S3L8 not on the IT agent).

### Device lines

| Lines | Instances | Kernel clock multiplexers | DMA of the streams |
|---|---|---|---|
| STM32H742 / H743 / H745 / H747 / H750 / H753 / H755 / H757 | SAI1, SAI2, SAI3, SAI4 | SAI1SEL, SAI23SEL (shared by SAI2 and SAI3), SAI4ASEL / SAI4BSEL | DMA1 / DMA2 stream for SAI1 .. SAI3 (DMAMUX1); SAI4: none (BDMA only) |
| STM32H723 / H725 / H730 / H733 / H735 | SAI1, SAI4 | SAI1SEL, SAI4ASEL / SAI4BSEL | DMA1 / DMA2 stream for SAI1; SAI4: none |
| STM32H7A3 / H7B0 / H7B3 | SAI1, SAI2 | SAI1SEL, SAI2ASEL / SAI2BSEL | DMA1 / DMA2 stream |
| STM32H7R3 / H7R7 / H7S3 / H7S7 | SAI1, SAI2 | SAI1SEL, SAI2SEL | GPDMA1 channel (HPDMA1 has no SAI request and is rejected) |

- **Kernel clock.** The sources of the interface (PLL1 Q, PLL2 P, PLL3 P) exist on every instance. One source for both
  blocks of an instance with one multiplexer (as on STM32H5); SAI4 and the SAI2 of STM32H7A3 / H7B0 / H7B3 have one
  multiplexer per block: every block takes the source of its `Sai_Init`, `Sai_Set_ClkSrc` is rejected for such an
  instance (deinitialize and initialize the block again) and `Sai_Get_ClkSrc` returns the source of the initialized
  blocks when they agree. The multiplexer of a block keeps its source while the other block runs, so a block can come
  back with another source only after both blocks were released. SAI2 and SAI3 of STM32H74x / H75x share SAI23SEL: the
  Rcc module rejects a source that differs from the one of the running other instance (`Sai_Init` and `Sai_Set_ClkSrc`
  return an error). The sources per_ck, I2S_CKIN and SPDIFRX are not offered (as on STM32H5).
- **DMA.** Classic lines: one DMA1 / DMA2 stream per stream (`DmaPeriphId` = `DMA_PERIPH_1` / `DMA_PERIPH_2`,
  `DmaChannelId` = `DMA_STREAM_0` ... `DMA_STREAM_7`, default DMA1 stream 0), circular or normal mode, half transfer
  interrupt only with a half callback, the item size of the frame layout, at most 65535 bytes. STM32H7R / STM32H7S: the
  STM32H5 Gpdma code on GPDMA1. SAI4 is served by the BDMA only, which has no Mcal module: its blocks are configured,
  `Sai_Set_XferStart` returns `SAI_REQUEST_ERROR`.
- **Buffers.** No cache maintenance (as decided for the STM32H7 ports): the stream buffers are in a region the DMA can
  reach that is non-cacheable (MPU region of the application) or the application cleans / invalidates the range itself.
- **Synchronization.** SYNCIN selects the instance whose clocks a block takes (RM0433 / RM0455 / RM0468 / RM0477 external
  synchronization tables: the number of the instance minus one). On the lines with two instances "the other instance"
  of the interface is unique (SAI1 / SAI2, SAI1 / SAI4). STM32H74x / H75x have four instances and the interface cannot
  name the source: `SAI_SYNC_EXTERNAL` is rejected by `Sai_Init` there (`SyncOutput` stays available).
- **Interrupts.** One global line per instance on the classic lines; STM32H7R / STM32H7S have one line per audio block,
  both lines of an instance get the handler of the instance and the same priority.
- **PDM.** On SAI1 and SAI4 (RM0433 / RM0468: only D[3:1] and CK[2:1]), up to three microphone pairs as on STM32H5;
  `Sai_Set_PdmConfig` holds the clock of the block A multiplexer.
- **Pins.** Generated from the STM32CubeMX database per family (`Sai_Pins.h`, gen_sai_pins_h7.py).

### Device errata

| Erratum | Lines (section) | Handling |
|---|---|---|
| Last SAI_SCK clock pulse truncated upon disabling SAI master with NODIV set and MCKDIV greater than one | H742 / H743 / H750 / H753, silicon revision Y only (ES0392 Rev 15 2.23.1) | Documented: the workaround of the sheet is the master clock ratio mode (`MclkOutput` active, NODIV cleared) or MCKDIV at 0 / 1 in the bit clock mode; stop the stream before the block is disabled. Not applied by the module. |
| Last SAI_MCLK clock pulse truncated upon disabling SAI master | H742 / H743 / H750 / H753, silicon revision Y only (ES0392 Rev 15 2.23.2) | Documented: the workaround of the sheet is OUTDRIV set, which the module does not set (the outputs of the block would be driven before SAIEN); a codec that needs the last MCLK pulse is stopped before the block is disabled. |

ES0445 Rev 6 (STM32H745 / H755 / H747 / H757), ES0478 Rev 12 (STM32H7A3 / H7B0 / H7B3), ES0491 Rev 9 (STM32H72x / H73x)
and ES0596 Rev 10 (STM32H7R / STM32H7S) list no SAI erratum.

### Not verified

The kernel clock sources PLL1 Q and PLL3 P (the PLL2 only runs in the integration tests), the streams on STM32H7R /
STM32H7S (GPDMA1), the loop-back of a received stream and the PDM microphone (no fixture), SAI3 and the shared SAI23SEL
on hardware are verified by the unit tests only.

---

## Intent and purpose

- Audio is a **stream that never stops**: a buffer underrun is audible, a missing half of a buffer is a click. The module
  is designed around the continuous transfer - a circular buffer served by the DMA with the half and the complete
  callback (the application fills the half that is not played), the detection of the underrun / overrun and the defined
  behaviour after it (the mute value is sent instead of garbage).
- The user thinks in **sample rate, sample size and slots**, not in dividers: the module calculates the master clock
  divider, the bit clock and the frame length from the kernel clock and the audio format, and reports the achieved
  sample rate and its error.
- One SAI has **two independent sub-blocks** (A and B). They can be a transmitter and a receiver of a codec
  (full duplex), two transmitters, or one block can be the master that drives the clocks and the other a synchronous
  slave of it. The module describes the role of every sub-block separately and hides the synchronization wiring (also
  between two SAI instances).
- The module hides the differences between the families: the number of instances and the audio protocols, the kernel
  clock sources, the FIFO size, the PDM and SPDIF availability and the DMA request lines differ, the interface stays
  the same.

What the module is **not**: it does not configure the codec (an I2C / SPI driver of the codec is a middleware or an
application component), it does not run the audio PLL (the RCC module provides the kernel clock) and it does not
process the audio (mixing, filtering, sample rate conversion).

---

## Concept

A stream is described by the sub-block that carries it, `sai_PeriphId_t` (`SAI_PERIPH_1` ...) and `sai_BlockId_t`
(`SAI_BLOCK_A`, `SAI_BLOCK_B`), and by the configuration `sai_BlockConfig_t`:

| Item | Meaning |
|---|---|
| **Role** | `SAI_ROLE_MASTER_TX`, `SAI_ROLE_MASTER_RX`, `SAI_ROLE_SLAVE_TX`, `SAI_ROLE_SLAVE_RX`. A master drives the bit clock and the frame synchronization. |
| **Synchronization** | `SAI_SYNC_ASYNCHRONOUS` (own clocks), `SAI_SYNC_INTERNAL` (clocks of the other sub-block of the same SAI), `SAI_SYNC_EXTERNAL` (clocks of another SAI instance). |
| **Protocol** | `SAI_PROTOCOL_I2S`, `SAI_PROTOCOL_MSB_JUSTIFIED`, `SAI_PROTOCOL_LSB_JUSTIFIED`, `SAI_PROTOCOL_PCM_SHORT`, `SAI_PROTOCOL_PCM_LONG`, `SAI_PROTOCOL_TDM`, `SAI_PROTOCOL_AC97`, `SAI_PROTOCOL_SPDIF`, `SAI_PROTOCOL_PDM`; the module sets the frame, the slot and the frame-sync parameters of the protocol. |
| **Format** | Sample rate (Hz), data size (8, 10, 16, 20, 24, 32 bits), the number of slots (up to 16), the slot size, the active slots mask, mono / stereo, MSB / LSB first, the clock strobing edge, companding (µ-law / A-law). |
| **Master clock** | The output of the master clock (`MCLK`, a multiple of the sample rate: 256 x fs by default) on a pin for the codec. |
| **Stream** | `Sai_Set_XferStart` with a circular buffer (the half and the complete callback) or a one shot buffer; `Sai_Set_XferStop`. |

Rules:

1. `Sai_Init` configures the sub-block (the clocks, the frame, the slots, the pins, the interrupt) and leaves it stopped;
   the stream is started by `Sai_Set_XferStart`. A slave block is enabled **before** the master starts the clocks (the module
   enforces the order for the internal synchronization: the slave first, the master last).
2. The sample rate is calculated from the kernel clock (read from the RCC module) and the dividers of the master
   clock and the bit clock. If the required rate cannot be made exactly, the closest one is used and
   `Sai_Get_SampleRate` returns the achieved value and its error; a result outside of the tolerance of
   the configuration (`MaxRateErrorPpm`) is an error.
3. The audio format (data size, slots, protocol, role) is changed only on a stopped sub-block; the mute and the sample
   rate of a master block can be changed during the stream where the hardware allows it.
4. The **stream buffer** is an array of samples; the half and the complete callback tell the application which half
   is free. A transmitter that runs out of data (the underrun) sends the mute value (zero or the last sample, by the
   configuration), reports the error by the callback and continues.
5. A receiver that is not read in time (the overrun) reports the error by the callback; the stream continues.
6. The codec readiness (AC'97), the anticipated and the late frame synchronization of a slave and the wrong clock
   configuration are reported as errors of the sub-block.

---

## Supported families

Every family gets its own story, its own tasks and its own branches `Dev/<Family>` and `Releases/<Family>` cut from this
master.

| Family | Branch | Instances | Status |
|---|---|---|---|
| STM32H5 | `Dev/STM32H5` | `SAI1`, `SAI2` (STM32H562 / H563 / H573 and STM32H5E / H5F lines; not on STM32H503 / H523 / H533), two sub-blocks, 8-word FIFO, I2S, MSB / LSB justified, PCM / DSP, TDM, AC'97, SPDIF output, PDM (up to 3 microphone pairs), GPDMA | implemented, unit tests on 12 lines, integration tests not run on hardware |
| STM32U5 | `Dev/STM32U5` | `SAI1`, `SAI2` | planned |
| STM32H7 | `Dev/STM32H7` | `SAI1` ... `SAI4` per line (H74x / H75x: SAI1 .. SAI4, H72x / H73x: SAI1, SAI4, H7A3 / H7B: SAI1, SAI2, H7R / H7S: SAI1, SAI2), kernel clock per instance or per block, DMA1 / DMA2 stream (H7R / H7S: GPDMA1), SAI4 without a stream (BDMA only), PDM on SAI1 and SAI4; see [STM32H7 implementation](#stm32h7-implementation) | implemented, unit tests on 7 lines, integration tests on 3 boards |
| STM32L4 | `Dev/STM32L4` | `SAI1`, `SAI2` | planned |
| STM32G4 | `Dev/STM32G4` | `SAI1` | planned |
| STM32F7 | `Dev/STM32F7` | `SAI1`, `SAI2` | planned |
| STM32F4 | `Dev/STM32F4` | `SAI1`, `SAI2` on the lines that have it | planned |
| STM32U3 | `Dev/STM32U3` | device dependent | planned |

A function without a meaning in a family stays in the interface, returns `SAI_REQUEST_ERROR` and suppresses the unused
parameters (for example the PDM or the SPDIF on an instance that does not have them, a protocol or a slot size that the
hardware does not support).

---

## Public interface in short (proposal)

| Group | Functions |
|---|---|
| Module management | `Sai_Get_ModuleVersion`, `Sai_Init`, `Sai_Deinit`, `Sai_Task`, `Sai_Get_DefaultConfig` |
| Stream | `Sai_Set_XferStart`, `Sai_Set_XferStop`, `Sai_Get_XferState`, `Sai_Get_XferError`, `Sai_Get_XferCount` |
| Format and clocks | `Sai_Set_SampleRate`, `Sai_Get_SampleRate`, `Sai_Set_MclkOutput`, `Sai_Set_ClkSrc` / `Get` |
| Mute and control | `Sai_Set_Mute`, `Sai_Get_Mute`, `Sai_Set_BlockActive`, `Sai_Set_BlockInactive`, `Sai_Get_BlockState` |
| PDM | `Sai_Set_PdmConfig`, `Sai_Set_PdmActive`, `Sai_Set_PdmInactive` |
| Interrupts | `Sai_Set_IrqPriority` / `Get`, the callbacks are a part of the configuration |
| Pins | `Sai_InitSckGpio`, `Sai_InitFsGpio`, `Sai_InitSdGpio`, `Sai_InitMclkGpio`, `Sai_InitPdmGpio` |

```c
sai_ModuleVersion_t Sai_Get_ModuleVersion  ( void );

sai_RequestState_t  Sai_Init               ( const sai_BlockConfig_t * const saiConfig );
sai_RequestState_t  Sai_Deinit             ( sai_PeriphId_t periphId, sai_BlockId_t blockId );
void                Sai_Task               ( void );
sai_RequestState_t  Sai_Get_DefaultConfig  ( sai_BlockConfig_t * const saiConfig );

sai_RequestState_t  Sai_Set_XferStart      ( sai_PeriphId_t periphId, sai_BlockId_t blockId, const sai_XferRequest_t * const request );
sai_RequestState_t  Sai_Set_XferStop       ( sai_PeriphId_t periphId, sai_BlockId_t blockId );
sai_RequestState_t  Sai_Get_XferState      ( sai_PeriphId_t periphId, sai_BlockId_t blockId, sai_XferState_t * const xferState );
sai_RequestState_t  Sai_Get_XferError      ( sai_PeriphId_t periphId, sai_BlockId_t blockId, sai_XferError_t * const xferError );

sai_RequestState_t  Sai_Set_SampleRate     ( sai_PeriphId_t periphId, sai_BlockId_t blockId, sai_SampleRate_Hz_t sampleRate );
sai_RequestState_t  Sai_Get_SampleRate     ( sai_PeriphId_t periphId, sai_BlockId_t blockId, sai_SampleRate_Hz_t * const sampleRate );

sai_RequestState_t  Sai_Set_Mute           ( sai_PeriphId_t periphId, sai_BlockId_t blockId, sai_FunctionState_t muteState );
sai_RequestState_t  Sai_Set_PdmConfig      ( sai_PeriphId_t periphId, const sai_PdmConfig_t * const pdmConfig );
```

Every function returns `SAI_REQUEST_OK` / `SAI_REQUEST_ERROR` and checks its parameters and the state of the module
before it touches a register.

| Type | Meaning |
|---|---|
| `sai_BlockConfig_t` | Instance and sub-block, role, synchronization, protocol, format, kernel clock source, master clock, tolerance of the sample rate, pins, DMA channel and priority, interrupt priority, callbacks |
| `sai_XferRequest_t` | Buffer, the number of samples, the buffer mode (`SAI_BUFFER_CIRCULAR` / `SAI_BUFFER_ONE_SHOT`) |
| `sai_XferError_t` | Bit mask: overrun / underrun, anticipated frame sync, late frame sync, wrong clock configuration, codec not ready, DMA error |
| `sai_Sample_t` | The sample in the memory: 16 bit for data sizes up to 16 bits, 32 bit otherwise |
| Callbacks | `XferHalfCallback`, `XferCompleteCallback`, `ErrorCallback` |

---

## Usage

### Playback to a codec: full duplex with a master transmitter and a synchronous receiver

```c
#include "Sai_Port.h"

static sai_Sample_t playBuffer[ 2u * 480u * 2u ];       /* 2 halves x 480 frames x 2 channels */

static void App_PlayHalf( void )     { /* fill the first half of playBuffer  */ }
static void App_PlayComplete( void ) { /* fill the second half of playBuffer */ }

sai_BlockConfig_t txConfig;

(void)Sai_Get_DefaultConfig( &txConfig );

txConfig.PeriphId           = SAI_PERIPH_1;
txConfig.BlockId            = SAI_BLOCK_A;
txConfig.Role               = SAI_ROLE_MASTER_TX;
txConfig.Protocol           = SAI_PROTOCOL_I2S;
txConfig.SampleRate         = 48000u;
txConfig.DataSize           = SAI_DATA_SIZE_16;
txConfig.MclkOutput         = SAI_FUNCTION_ACTIVE;       /* 256 x fs for the codec */
txConfig.XferHalfCallback     = App_PlayHalf;
txConfig.XferCompleteCallback = App_PlayComplete;

(void)Sai_Init( &txConfig );

const sai_XferRequest_t play =
{
    .Buffer      = playBuffer,
    .SampleCount = sizeof( playBuffer ) / sizeof( playBuffer[ 0u ] ),
    .BufferMode  = SAI_BUFFER_CIRCULAR,
};

(void)Sai_Set_XferStart( SAI_PERIPH_1, SAI_BLOCK_A, &play );
```

The receiver is the second sub-block `SAI_BLOCK_B` with `SAI_ROLE_SLAVE_RX` and `SAI_SYNC_INTERNAL`: it takes the clocks
of the block A and is started the same way.

### Digital microphones

```c
sai_PdmConfig_t pdmConfig;

pdmConfig.MicPairs = 2u;                                 /* two pairs = four microphones */
(void)Sai_Set_PdmConfig( SAI_PERIPH_1, &pdmConfig );
```

---

## Behaviour and limits

- **Sample rate and clocks.** The accuracy follows from the kernel clock; the rates of the 44.1 kHz family need an
  audio PLL (11.2896 MHz multiples), the 48 kHz family the 12.288 MHz multiples. The RCC module provides the kernel
  clock, the Sai module chooses the dividers and returns the error in ppm. The application selects the clock source in the
  configuration.
- **Start order.** In a synchronous configuration the slave is enabled before the master (hardware rule), and the
  master is stopped last. `Sai_Set_XferStart` of the master starts the clocks of the whole group.
- **Callbacks** run in the interrupt of the DMA or of the SAI; keep them short and do the audio processing in a
  task that is signalled by them.
- **Buffer.** The buffer must be aligned and its size a multiple of the frame; for a cached memory use a non-cacheable
  region or the cache maintenance of the application.
- **Mute.** The transmitter can send the mute value (the output in a defined state) without stopping the clock; an
  automatic mute after the underrun is configurable, the receiver can report the detection of the mute frames.
- **SCK pin of a master block.** A master block with a free protocol (I2S, MSB / LSB justified, PCM, TDM) serializes only when its `SCK` pin is configured as the alternate function: with no `SCK` pin the FIFO of a transmitter stays full and the stream never completes (found on the NUCLEO-H563ZI). `Sai_Init` therefore rejects (`SAI_REQUEST_ERROR`) a master block of a free protocol without its `SCK` pin. The SPDIF output and the PDM interface have no `SCK` pin and are not affected.
- **Not part of the first version:** the audio processing, the codec drivers, the DMA scatter-gather for non-contiguous
  buffers, the SPDIF receiver (the hardware has the output only), the sample rate conversion, the dynamic reconfiguration
  of the slot map during the stream.

---

## Dependencies

- **Rcc** - peripheral clock, the kernel clock source selection and frequency (the audio PLL), reset
- **Nvic** - interrupts
- **Gpio** - `SCK`, `FS`, `SD`, `MCLK`, and the PDM clock and data pins
- **Gpdma** - DMA transfers of the samples (STM32H5, STM32H7R / STM32H7S)
- **Dma** - DMA transfers of the samples on the classic STM32H7 lines (DMA1 / DMA2 streams)
- **RAL (Register Abstraction Layer)** - used internally to access the registers

All mandatory RCC, NVIC, GPIO and DMA configurations are handled internally.

---

## Testing

- **Unit tests** (host, Unity + CMock + RegMem): the calculation of the dividers and the sample rate error for the
  kernel clocks, the frame and the slot parameters of every protocol, the start order of the synchronous group, the
  rejected configurations, the half and the complete callbacks of the circular transfer, the underrun / overrun
  handling.
- **Integration tests** (target, probe-rs): the loop-back of two sub-blocks (a transmitter feeding a receiver) with
  a counter pattern in every protocol and data size, the measurement of the sample rate, the underrun recovery, the
  PDM microphone stream.

---

## Interface conventions

The module follows the common rules of the MCAL layer, so that it behaves like the other modules:

- **Lists instead of free members.** Everything that the hardware restricts (the pins, the kernel clock sources, the DMA
  channels, the triggers and the other selectable sources) is a `typedef enum` list with exactly the items that are valid
  for the device line; a pin is an item `SAI_<SIGNAL>_PIN_<INSTANCE>_P<port><pin>` and there is an `*_UNUSED` item. A choice
  that is not in the list cannot be written.
- **Own peripheral only.** The module calls only the registers / LL functions of its own peripheral. The clocks, the
  interrupts, the pins, the DMA and the EXTI lines go through the API of the Rcc, Nvic, Gpio, Gpdma and Exti modules; a
  missing function is added to that module, it is not bypassed.
- **Init verifies itself.** `Sai_Init` checks the result at the end; when it is not as required, the module is
  deinitialized and an error is returned. The waiting for the hardware is a loop on the register state with a timeout,
  never a blind delay.
- **Transfer modes.** Where the module moves data, the POLL (served by `Sai_Task`), ISR and DMA modes have the same
  configuration structure, the same request and the same callbacks (error, half transfer, transfer complete).
- **Flags and states are enums of the module** (`sai_FunctionState_t`, `sai_FlagState_t`), the limits and the constants are
  named, there are no magic numbers in the interface.
- **Unsupported functions stay.** A function without a meaning in a family keeps its signature, suppresses the unused
  parameters and returns `SAI_REQUEST_ERROR`.
- **Documentation.** Every function and type has a Doxygen description, the main header has the `\defgroup`.

---

## Repository layout and branches

The master holds this README and the license. The family branches (`Dev/<Family>`, `Releases/<Family>`) hold:

| Path | Content |
|---|---|
| `README.md` | README of the family: the instances of the device, specifics, errata, status |
| `Sai_Port.h`, `Sai_Types.h` | Public interface (identical in all families) |
| `Sai*.c`, `Sai.h` | Implementation of the family |
| `CMakeLists.txt` | Library `Sai_Lib` of the EmBi platform |
| `Tests/UnitTests` | Unit tests (Unity + CMock + RegMem) |
| `Tests/IntegrationTests` | Integration tests on the target (probe-rs) |

A change of the public interface is made in all families.

---

## CMake integration

```cmake
target_link_libraries( User_Lib PRIVATE Sai_Lib )
```

1. Link `Sai_Lib` to your CMake library.
2. Include `Sai_Port.h` in your project.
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
