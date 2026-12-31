#ifndef CPPCHECK_CMSIS_INTRINSICS_H
#define CPPCHECK_CMSIS_INTRINSICS_H

/*--------------------------------------------------------------------
 * Bypass CMSIS 6 cmsis_compiler.h compiler/profile #error guards
 * during static analysis and provide portable Cppcheck equivalents.
 *-------------------------------------------------------------------*/
#ifndef __CMSIS_COMPILER_H
#define __CMSIS_COMPILER_H
#endif

#include <stdint.h>

#ifndef __ASM
#define __ASM             __asm
#endif

#ifndef __INLINE
#define __INLINE          inline
#endif

#ifndef __STATIC_INLINE
#define __STATIC_INLINE   static inline
#endif

#ifndef __STATIC_FORCEINLINE
#define __STATIC_FORCEINLINE static inline
#endif

#ifndef __NO_RETURN
#define __NO_RETURN
#endif

#ifndef CMSIS_DEPRECATED
#define CMSIS_DEPRECATED
#endif

#ifndef __USED
#define __USED
#endif

#ifndef __WEAK
#define __WEAK
#endif

#ifndef __PACKED
#define __PACKED
#endif

#ifndef __PACKED_STRUCT
#define __PACKED_STRUCT   struct
#endif

#ifndef __PACKED_UNION
#define __PACKED_UNION    union
#endif

#ifndef __UNALIGNED_UINT16_WRITE
#define __UNALIGNED_UINT16_WRITE(addr, val)    ((void)(addr), (void)(val))
#endif

#ifndef __UNALIGNED_UINT16_READ
#define __UNALIGNED_UINT16_READ(addr)          ((uint16_t)(*(const uint16_t *)(const void *)(addr)))
#endif

#ifndef __UNALIGNED_UINT32_WRITE
#define __UNALIGNED_UINT32_WRITE(addr, val)    ((void)(addr), (void)(val))
#endif

#ifndef __UNALIGNED_UINT32_READ
#define __UNALIGNED_UINT32_READ(addr)          ((uint32_t)(*(const uint32_t *)(const void *)(addr)))
#endif

#ifndef __ALIGNED
#define __ALIGNED(x)
#endif

#ifndef __RESTRICT
#define __RESTRICT
#endif

#ifndef __COMPILER_BARRIER
#define __COMPILER_BARRIER()                   ((void)0)
#endif

#ifndef __NO_INIT
#define __NO_INIT
#endif

#ifndef __ALIAS
#define __ALIAS(x)
#endif

#ifndef __packed
#define __packed
#endif

/*--------------------------------------------------------------------
 * Instruction barriers / no-operand instructions
 *-------------------------------------------------------------------*/
#ifndef __nop
#define __nop()           ((void)0)
#endif

#ifndef __NOP
#define __NOP()           ((void)0)
#endif

#ifndef __wfi
#define __wfi()           ((void)0)
#endif

#ifndef __WFI
#define __WFI()           ((void)0)
#endif

#ifndef __WFE
#define __WFE()           ((void)0)
#endif

#ifndef __SEV
#define __SEV()           ((void)0)
#endif

#ifndef __sev
#define __sev()           ((void)0)
#endif

#ifndef __ISB
#define __ISB()           ((void)0)
#endif

#ifndef __DSB
#define __DSB()           ((void)0)
#endif

#ifndef __DMB
#define __DMB()           ((void)0)
#endif

/*--------------------------------------------------------------------
 * ARM Compiler 6 (armclang) built-in intrinsics referenced by CMSIS V4
 * Declared as prototypes (instead of #define) to avoid MISRA 21.2
 *-------------------------------------------------------------------*/
void __builtin_arm_nop(void);
void __builtin_arm_wfi(void);
void __builtin_arm_wfe(void);
void __builtin_arm_sev(void);
void __builtin_arm_isb(unsigned int val);
void __builtin_arm_dsb(unsigned int val);
void __builtin_arm_dmb(unsigned int val);

#ifndef __CLREX
#define __CLREX()         ((void)0)
#endif

/*--------------------------------------------------------------------
 * Return uint32_t (special register reads)
 *-------------------------------------------------------------------*/
#ifndef __get_PRIMASK
#define __get_PRIMASK()         (0UL)
#endif

#ifndef __get_CONTROL
#define __get_CONTROL()         (0UL)
#endif

#ifndef __get_IPSR
#define __get_IPSR()            (0UL)
#endif

#ifndef __get_xPSR
#define __get_xPSR()            (0UL)
#endif

#ifndef __get_APSR
#define __get_APSR()            (0UL)
#endif

#ifndef __get_MSP
#define __get_MSP()             (0UL)
#endif

#ifndef __get_PSP
#define __get_PSP()             (0UL)
#endif

#ifndef __get_BASEPRI
#define __get_BASEPRI()         (0UL)
#endif

#ifndef __get_FAULTMASK
#define __get_FAULTMASK()       (0UL)
#endif

#ifndef __get_MSPLIM
#define __get_MSPLIM()          (0UL)
#endif

#ifndef __get_PSPLIM
#define __get_PSPLIM()          (0UL)
#endif

#ifndef __get_FPSCR
#define __get_FPSCR()           (0UL)
#endif

/*--------------------------------------------------------------------
 * Return modified value
 *-------------------------------------------------------------------*/
#ifndef __REV
#define __REV(x)                (x)
#endif

#ifndef __REV16
#define __REV16(x)              (x)
#endif

#ifndef __REVSH
#define __REVSH(x)              (x)
#endif

#ifndef __RBIT
#define __RBIT(x)               (x)
#endif

#ifndef __CLZ
#define __CLZ(x)                (0UL)
#endif

#ifndef __RRX
#define __RRX(x)                (x)
#endif

#ifndef __ROR
#define __ROR(op1, op2)         (op1)
#endif

/*--------------------------------------------------------------------
 * Saturate (return modified value)
 *-------------------------------------------------------------------*/
#ifndef __SSAT
#define __SSAT(val, sat)        (val)
#endif

#ifndef __USAT
#define __USAT(val, sat)        (val)
#endif

/*--------------------------------------------------------------------
 * Set special registers
 *-------------------------------------------------------------------*/
#ifndef __set_MSP
#define __set_MSP(x)            ((void)(x))
#endif

#ifndef __set_PSP
#define __set_PSP(x)            ((void)(x))
#endif

#ifndef __set_MSPLIM
#define __set_MSPLIM(x)         ((void)(x))
#endif

#ifndef __set_PSPLIM
#define __set_PSPLIM(x)         ((void)(x))
#endif

#ifndef __set_PRIMASK
#define __set_PRIMASK(x)        ((void)(x))
#endif

#ifndef __set_BASEPRI
#define __set_BASEPRI(x)        ((void)(x))
#endif

#ifndef __set_BASEPRI_MAX
#define __set_BASEPRI_MAX(x)    ((void)(x))
#endif

#ifndef __set_FAULTMASK
#define __set_FAULTMASK(x)      ((void)(x))
#endif

#ifndef __set_CONTROL
#define __set_CONTROL(x)        ((void)(x))
#endif

#ifndef __set_FPSCR
#define __set_FPSCR(x)          ((void)(x))
#endif

/*--------------------------------------------------------------------
 * Exclusive access (LDREX / STREX / CLREX family)
 *-------------------------------------------------------------------*/
#ifndef __LDREXB
#define __LDREXB(ptr)           (0U)
#endif

#ifndef __LDREXH
#define __LDREXH(ptr)           (0U)
#endif

#ifndef __LDREXW
#define __LDREXW(ptr)           (*(ptr))
#endif

#ifndef __STREXB
#define __STREXB(value, ptr)    (0UL)
#endif

#ifndef __STREXH
#define __STREXH(value, ptr)    (0UL)
#endif

#ifndef __STREXW
#define __STREXW(value, ptr)    (value, *(ptr))
#endif

/*--------------------------------------------------------------------
 * Load-Acquire / Store-Release (ARMv8-M)
 *-------------------------------------------------------------------*/
#ifndef __LDAB
#define __LDAB(ptr)              (0U)
#endif

#ifndef __LDAH
#define __LDAH(ptr)              (0U)
#endif

#ifndef __LDA
#define __LDA(ptr)               (0UL)
#endif

#ifndef __STLB
#define __STLB(value, ptr)       ((void)0)
#endif

#ifndef __STLH
#define __STLH(value, ptr)       ((void)0)
#endif

#ifndef __STL
#define __STL(value, ptr)        ((void)0)
#endif

#ifndef __LDAEXB
#define __LDAEXB(ptr)            (0U)
#endif

#ifndef __LDAEXH
#define __LDAEXH(ptr)            (0U)
#endif

#ifndef __LDAEX
#define __LDAEX(ptr)             (0UL)
#endif

#ifndef __STLEXB
#define __STLEXB(value, ptr)     (0UL)
#endif

#ifndef __STLEXH
#define __STLEXH(value, ptr)     (0UL)
#endif

#ifndef __STLEX
#define __STLEX(value, ptr)      (0UL)
#endif

/*--------------------------------------------------------------------
 * Unprivileged access
 *-------------------------------------------------------------------*/
#ifndef __LDRBT
#define __LDRBT(ptr)             (0U)
#endif

#ifndef __LDRHT
#define __LDRHT(ptr)             (0U)
#endif

#ifndef __LDRT
#define __LDRT(ptr)              (0UL)
#endif

#ifndef __STRBT
#define __STRBT(value, ptr)      ((void)0)
#endif

#ifndef __STRHT
#define __STRHT(value, ptr)      ((void)0)
#endif

#ifndef __STRT
#define __STRT(value, ptr)       ((void)0)
#endif

/*--------------------------------------------------------------------
 * IRQ / fault mask control
 *-------------------------------------------------------------------*/
#ifndef __enable_irq
#define __enable_irq()           ((void)0)
#endif

#ifndef __disable_irq
#define __disable_irq()          ((void)0)
#endif

#ifndef __enable_fault_irq
#define __enable_fault_irq()     ((void)0)
#endif

#ifndef __disable_fault_irq
#define __disable_fault_irq()    ((void)0)
#endif

/*--------------------------------------------------------------------
 * TrustZone Non-secure / Secure state accessors (ARMv8-M)
 *-------------------------------------------------------------------*/
#ifndef __TZ_get_CONTROL_NS
#define __TZ_get_CONTROL_NS()       (0UL)
#endif

#ifndef __TZ_set_CONTROL_NS
#define __TZ_set_CONTROL_NS(x)      ((void)(x))
#endif

#ifndef __TZ_get_PSP_NS
#define __TZ_get_PSP_NS()           (0UL)
#endif

#ifndef __TZ_set_PSP_NS
#define __TZ_set_PSP_NS(x)          ((void)(x))
#endif

#ifndef __TZ_get_MSP_NS
#define __TZ_get_MSP_NS()           (0UL)
#endif

#ifndef __TZ_set_MSP_NS
#define __TZ_set_MSP_NS(x)          ((void)(x))
#endif

#ifndef __TZ_get_SP_NS
#define __TZ_get_SP_NS()            (0UL)
#endif

#ifndef __TZ_set_SP_NS
#define __TZ_set_SP_NS(x)           ((void)(x))
#endif

#ifndef __TZ_get_PRIMASK_NS
#define __TZ_get_PRIMASK_NS()       (0UL)
#endif

#ifndef __TZ_set_PRIMASK_NS
#define __TZ_set_PRIMASK_NS(x)      ((void)(x))
#endif

#ifndef __TZ_get_FAULTMASK_NS
#define __TZ_get_FAULTMASK_NS()     (0UL)
#endif

#ifndef __TZ_set_FAULTMASK_NS
#define __TZ_set_FAULTMASK_NS(x)    ((void)(x))
#endif

#ifndef __TZ_get_BASEPRI_NS
#define __TZ_get_BASEPRI_NS()       (0UL)
#endif

#ifndef __TZ_set_BASEPRI_NS
#define __TZ_set_BASEPRI_NS(x)      ((void)(x))
#endif

#ifndef __TZ_get_MSPLIM_NS
#define __TZ_get_MSPLIM_NS()        (0UL)
#endif

#ifndef __TZ_set_MSPLIM_NS
#define __TZ_set_MSPLIM_NS(x)       ((void)(x))
#endif

#ifndef __TZ_get_PSPLIM_NS
#define __TZ_get_PSPLIM_NS()        (0UL)
#endif

#ifndef __TZ_set_PSPLIM_NS
#define __TZ_set_PSPLIM_NS(x)       ((void)(x))
#endif

#ifndef __TZ_set_STACKSEAL_S
#define __TZ_set_STACKSEAL_S(x)     ((void)(x))
#endif

/*--------------------------------------------------------------------
 * VECTOR Table Related Declaration
 *-------------------------------------------------------------------*/
#ifndef VECTOR_TABLE_Type
#define VECTOR_TABLE_Type           void(*)(void)
#endif

#ifndef __VECTOR_TABLE_ATTRIBUTE
#define __VECTOR_TABLE_ATTRIBUTE
#endif

/*--------------------------------------------------------------------
 * Stack linker-symbol mappings
 *-------------------------------------------------------------------*/
#ifndef __INITIAL_SP
#define __INITIAL_SP       __cppcheck_initial_stack_pointer
#endif

#ifndef __STACK_LIMIT
#define __STACK_LIMIT      __cppcheck_stack_limit
#endif

#endif  // CPPCHECK_CMSIS_INTRINSICS_H
