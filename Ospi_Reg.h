/**
 * \author Mr.Nobody
 * \file Ospi_Reg.h
 * \ingroup Ospi
 * \brief Ospi module Reg component header file
 *
 * This component contains the functionality for register operations. It is
 * private to the module (the register access is not shared with other
 * modules). The instances are multi-instance (OCTOSPI1 / OCTOSPI2 or XSPI1 / XSPI2): every
 * accessor takes the instance identification and addresses the register of that one instance
 * only. The I/O manager has the control register (OCTOSPIM_CR / XSPIM_CR) and, on STM32H72x /
 * H73x / H7A3 / H7B0 / H7B3, the port configuration registers OCTOSPIM_PCR1 / PCR2.
 *
 * Register and bit names: the module uses the OCTOSPI names of the STM32H5 CMSIS header (which
 * defines them as aliases of its XSPI names). The STM32H7R / STM32H7S CMSIS header has the XSPI
 * names only, the same aliases are defined below for the names the module uses. The dual-memory
 * bit of STM32H5 (DMM) is the dual-quad bit (DQM) of the OCTOSPI of STM32H72x / H7A3 (the same bit).
 *
 */

#ifndef OSPI_REG_OSPI_REG_H
#define OSPI_REG_OSPI_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Ospi_Types.h"                     /* Module types definition        */
#include "Stm32.h"                          /* Device registers definition    */

/* ======================== CMSIS NAME ALIASES ============================== */

#if defined(OSPI_LINE_XSPI)
/** Register type of the peripheral (XSPI on STM32H7R / H7S) */
typedef XSPI_TypeDef ospi_PeriphReg_t;

#define OCTOSPIM_CR_MODE                     ( XSPIM_CR_MODE )
#define OCTOSPIM_CR_MUXEN                    ( XSPIM_CR_MUXEN )
#define OCTOSPIM_CR_REQ2ACK_TIME             ( XSPIM_CR_REQ2ACK_TIME )
#define OCTOSPIM_CR_REQ2ACK_TIME_Pos         ( XSPIM_CR_REQ2ACK_TIME_Pos )
#define OCTOSPI_CCR_ABDTR                    ( XSPI_CCR_ABDTR )
#define OCTOSPI_CCR_ABMODE_Pos               ( XSPI_CCR_ABMODE_Pos )
#define OCTOSPI_CCR_ABSIZE_Pos               ( XSPI_CCR_ABSIZE_Pos )
#define OCTOSPI_CCR_ADDTR                    ( XSPI_CCR_ADDTR )
#define OCTOSPI_CCR_ADMODE_Pos               ( XSPI_CCR_ADMODE_Pos )
#define OCTOSPI_CCR_ADSIZE_Pos               ( XSPI_CCR_ADSIZE_Pos )
#define OCTOSPI_CCR_DDTR                     ( XSPI_CCR_DDTR )
#define OCTOSPI_CCR_DMODE_Pos                ( XSPI_CCR_DMODE_Pos )
#define OCTOSPI_CCR_DQSE                     ( XSPI_CCR_DQSE )
#define OCTOSPI_CCR_IDTR                     ( XSPI_CCR_IDTR )
#define OCTOSPI_CCR_IMODE_Pos                ( XSPI_CCR_IMODE_Pos )
#define OCTOSPI_CCR_ISIZE_Pos                ( XSPI_CCR_ISIZE_Pos )
#define OCTOSPI_CR_ABORT                     ( XSPI_CR_ABORT )
#define OCTOSPI_CR_APMS                      ( XSPI_CR_APMS )
#define OCTOSPI_CR_CSSEL                     ( XSPI_CR_CSSEL )
#define OCTOSPI_CR_CSSEL_Pos                 ( XSPI_CR_CSSEL_Pos )
#define OCTOSPI_CR_DMAEN                     ( XSPI_CR_DMAEN )
#define OCTOSPI_CR_DMM                       ( XSPI_CR_DMM )
#define OCTOSPI_CR_EN                        ( XSPI_CR_EN )
#define OCTOSPI_CR_FMODE                     ( XSPI_CR_FMODE )
#define OCTOSPI_CR_FMODE_Pos                 ( XSPI_CR_FMODE_Pos )
#define OCTOSPI_CR_FTHRES                    ( XSPI_CR_FTHRES )
#define OCTOSPI_CR_FTHRES_Pos                ( XSPI_CR_FTHRES_Pos )
#define OCTOSPI_CR_FTIE                      ( XSPI_CR_FTIE )
#define OCTOSPI_CR_PMM                       ( XSPI_CR_PMM )
#define OCTOSPI_CR_SMIE                      ( XSPI_CR_SMIE )
#define OCTOSPI_CR_TCEN                      ( XSPI_CR_TCEN )
#define OCTOSPI_CR_TCIE                      ( XSPI_CR_TCIE )
#define OCTOSPI_CR_TEIE                      ( XSPI_CR_TEIE )
#define OCTOSPI_CR_TOIE                      ( XSPI_CR_TOIE )
#define OCTOSPI_DCR1_CKMODE                  ( XSPI_DCR1_CKMODE )
#define OCTOSPI_DCR1_CKMODE_Pos              ( XSPI_DCR1_CKMODE_Pos )
#define OCTOSPI_DCR1_CSHT                    ( XSPI_DCR1_CSHT )
#define OCTOSPI_DCR1_CSHT_Pos                ( XSPI_DCR1_CSHT_Pos )
#define OCTOSPI_DCR1_DEVSIZE                 ( XSPI_DCR1_DEVSIZE )
#define OCTOSPI_DCR1_DEVSIZE_Pos             ( XSPI_DCR1_DEVSIZE_Pos )
#define OCTOSPI_DCR1_FRCK                    ( XSPI_DCR1_FRCK )
#define OCTOSPI_DCR1_MTYP                    ( XSPI_DCR1_MTYP )
#define OCTOSPI_DCR1_MTYP_Pos                ( XSPI_DCR1_MTYP_Pos )
#define OCTOSPI_DCR2_PRESCALER               ( XSPI_DCR2_PRESCALER )
#define OCTOSPI_DCR2_PRESCALER_Pos           ( XSPI_DCR2_PRESCALER_Pos )
#define OCTOSPI_DCR3_CSBOUND                 ( XSPI_DCR3_CSBOUND )
#define OCTOSPI_DCR3_CSBOUND_Pos             ( XSPI_DCR3_CSBOUND_Pos )
#define OCTOSPI_DCR4_REFRESH                 ( XSPI_DCR4_REFRESH )
#define OCTOSPI_FCR_CSMF                     ( XSPI_FCR_CSMF )
#define OCTOSPI_FCR_CTCF                     ( XSPI_FCR_CTCF )
#define OCTOSPI_FCR_CTEF                     ( XSPI_FCR_CTEF )
#define OCTOSPI_FCR_CTOF                     ( XSPI_FCR_CTOF )
#define OCTOSPI_HLCR_LM                      ( XSPI_HLCR_LM )
#define OCTOSPI_HLCR_TACC                    ( XSPI_HLCR_TACC )
#define OCTOSPI_HLCR_TACC_Pos                ( XSPI_HLCR_TACC_Pos )
#define OCTOSPI_HLCR_TRWR                    ( XSPI_HLCR_TRWR )
#define OCTOSPI_HLCR_TRWR_Pos                ( XSPI_HLCR_TRWR_Pos )
#define OCTOSPI_HLCR_WZL                     ( XSPI_HLCR_WZL )
#define OCTOSPI_LPTR_TIMEOUT                 ( XSPI_LPTR_TIMEOUT )
#define OCTOSPI_SR_BUSY                      ( XSPI_SR_BUSY )
#define OCTOSPI_SR_FLEVEL                    ( XSPI_SR_FLEVEL )
#define OCTOSPI_SR_FLEVEL_Pos                ( XSPI_SR_FLEVEL_Pos )
#define OCTOSPI_SR_FTF                       ( XSPI_SR_FTF )
#define OCTOSPI_SR_SMF                       ( XSPI_SR_SMF )
#define OCTOSPI_SR_TCF                       ( XSPI_SR_TCF )
#define OCTOSPI_SR_TEF                       ( XSPI_SR_TEF )
#define OCTOSPI_TCR_DCYC_Pos                 ( XSPI_TCR_DCYC_Pos )
#define OCTOSPI_TCR_DHQC                     ( XSPI_TCR_DHQC )
#define OCTOSPI_TCR_SSHIFT                   ( XSPI_TCR_SSHIFT )
#define OCTOSPI_WCCR_ADMODE_Pos              ( XSPI_WCCR_ADMODE_Pos )
#define OCTOSPI_WCCR_ADSIZE_Pos              ( XSPI_WCCR_ADSIZE_Pos )
#define OCTOSPI_WCCR_DMODE_Pos               ( XSPI_WCCR_DMODE_Pos )
#define OCTOSPI_WCCR_DQSE                    ( XSPI_WCCR_DQSE )
#define OCTOSPI_WCCR_IMODE_Pos               ( XSPI_WCCR_IMODE_Pos )
#define OCTOSPI_WTCR_DCYC_Pos                ( XSPI_WTCR_DCYC_Pos )
#elif defined(OSPI_LINE_HAS_PERIPH_1)
/** Register type of the peripheral (OCTOSPI) */
typedef OCTOSPI_TypeDef ospi_PeriphReg_t;

/** Dual-memory bit of STM32H5 = dual-quad bit (DQM) of the OCTOSPI of STM32H72x / H73x / H7A3 / H7B0 / H7B3 */
#define OCTOSPI_CR_DMM                       ( OCTOSPI_CR_DQM )
#else
/* No OCTOSPI on the device line, no alias required */
#endif /* OSPI_LINE_XSPI */

/* ============================= TYPEDEFS =================================== */

/** \brief List of the OCTOSPI registers used by the module (one set per instance) */
typedef enum
{
    OSPI_REG_CR = 0u, /**< OCTOSPI control register                              */
    OSPI_REG_DCR1,    /**< OCTOSPI device configuration register 1               */
    OSPI_REG_DCR2,    /**< OCTOSPI device configuration register 2               */
    OSPI_REG_DCR3,    /**< OCTOSPI device configuration register 3               */
    OSPI_REG_DCR4,    /**< OCTOSPI device configuration register 4               */
    OSPI_REG_SR,      /**< OCTOSPI status register                               */
    OSPI_REG_FCR,     /**< OCTOSPI flag clear register                           */
    OSPI_REG_DLR,     /**< OCTOSPI data length register                          */
    OSPI_REG_AR,      /**< OCTOSPI address register                              */
    OSPI_REG_DR,      /**< OCTOSPI data register                                 */
    OSPI_REG_PSMKR,   /**< OCTOSPI polling status mask register                  */
    OSPI_REG_PSMAR,   /**< OCTOSPI polling status match register                 */
    OSPI_REG_PIR,     /**< OCTOSPI polling interval register                     */
    OSPI_REG_CCR,     /**< OCTOSPI communication configuration register          */
    OSPI_REG_TCR,     /**< OCTOSPI timing configuration register                 */
    OSPI_REG_IR,      /**< OCTOSPI instruction register                          */
    OSPI_REG_ABR,     /**< OCTOSPI alternate bytes register                      */
    OSPI_REG_LPTR,    /**< OCTOSPI low-power timeout register                    */
    OSPI_REG_WCCR,    /**< OCTOSPI write communication configuration register    */
    OSPI_REG_WTCR,    /**< OCTOSPI write timing configuration register           */
    OSPI_REG_WIR,     /**< OCTOSPI write instruction register                    */
    OSPI_REG_WABR,    /**< OCTOSPI write alternate bytes register                */
    OSPI_REG_HLCR,    /**< OCTOSPI HyperBus latency configuration register       */
    OSPI_REG_CNT      /**< Count of available registers                          */
}   ospi_RegId_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

#if defined(OSPI_LINE_XSPI)
/** Delay block bypass bit of DCR1: none on the XSPI (the calibration of the high-speed interface replaces the DLYB) */
#define OSPI_DCR1_DELAY_BYPASS               ( 0u )
#else
/** Delay block bypass bit of DCR1 (the delay block DLYB_OCTOSPIx is not in the sampling path when it is set) */
#define OSPI_DCR1_DELAY_BYPASS               ( OCTOSPI_DCR1_DLYBYP )
#endif /* OSPI_LINE_XSPI */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                    Ospi_Set_RegBit             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
void                    Ospi_Reset_RegBit           ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
uint32_t                Ospi_Get_RegBit             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );

void                    Ospi_Set_RegVal             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t regMask,
                                                      uint32_t regValue );
uint32_t                Ospi_Get_RegVal             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t regMask );

ospi_Address_t          Ospi_Get_RegAddress         ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId );

/* ------------------------------ Data register ----------------------------- */

ospi_Data_t             Ospi_Get_DataByte           ( ospi_PeriphId_t periphId );
void                    Ospi_Set_DataByte           ( ospi_PeriphId_t periphId,
                                                      ospi_Data_t dataByte );

/* ----------------------------- Register protocol -------------------------- */

ospi_RequestState_t     Ospi_Reg_Wait_RegBitSet     ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
ospi_RequestState_t     Ospi_Reg_Wait_RegBitClr     ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
ospi_RequestState_t     Ospi_Reg_Set_Abort          ( ospi_PeriphId_t periphId );
ospi_RequestState_t     Ospi_Reg_Set_Disable        ( ospi_PeriphId_t periphId );

/* ---------------------------- I/O manager register ------------------------ */

void                    Ospi_Set_IoManagerRegVal    ( uint32_t regMask,
                                                      uint32_t regValue );
uint32_t                Ospi_Get_IoManagerRegVal    ( uint32_t regMask );

void                    Ospi_Set_IoManagerPortReg   ( ospi_IoPortId_t portId,
                                                      uint32_t regValue );
uint32_t                Ospi_Get_IoManagerPortReg   ( ospi_IoPortId_t portId );

#ifdef __cplusplus
}
#endif

#endif /* OSPI_REG_OSPI_REG_H */
