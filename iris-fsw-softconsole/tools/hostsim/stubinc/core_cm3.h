/* Minimal host stub of CMSIS core_cm3.h, for host builds of firmware modules (tools/hostsim). Not for target builds. */
#ifndef STUB_CORE_CM3_H
#define STUB_CORE_CM3_H
#include <stdint.h>
#define __I volatile const
#define __O volatile
#define __IO volatile
#define __IM volatile const
#define __OM volatile
#define __IOM volatile
#define __ASM __asm
#define __INLINE inline
#define __STATIC_INLINE static inline
typedef struct { __IO uint32_t CPUID, ICSR, VTOR, AIRCR, SCR, CCR; } SCB_Type;
#define SCB ((SCB_Type*)0)
#define SCB_AIRCR_SYSRESETREQ_Msk (1UL<<2)
static inline void NVIC_SetPriority(int i, uint32_t p){(void)i;(void)p;}
static inline void NVIC_EnableIRQ(int i){(void)i;}
static inline void NVIC_DisableIRQ(int i){(void)i;}
static inline void NVIC_ClearPendingIRQ(int i){(void)i;}
static inline void __disable_irq(void){}
static inline void __enable_irq(void){}
static inline void __DSB(void){}
static inline void __ISB(void){}
static inline void NVIC_SystemReset(void){}
#endif
