//------------------------------------------------------------------------------
//  SystemClock_Config for the custom STM32G431CBU6 board
//
//  Same clock tree as the CubeMX-generated Core/Src/main.c that was supplied
//  for this board. The STM32duino Arduino core declares SystemClock_Config()
//  as a __weak symbol and calls it once from its startup code before
//  setup() runs, so this strong definition simply replaces the core's
//  default clock tree with the one this board actually needs.
//
//  Clock tree:
//    HSE (16 MHz, see build_flags -DHSE_VALUE=16000000) --/4--> 4 MHz
//      --x80--> 320 MHz VCO --/2--> SYSCLK = 160 MHz (PLLR)
//    AHB  = SYSCLK /1 = 160 MHz
//    APB1 = HCLK   /1 = 160 MHz  <-- FDCAN kernel clock source (PCLK1)
//    APB2 = HCLK   /1 = 160 MHz
//    HSI48 + CRS   -> used for USB
//
//  IMPORTANT: this requires PWR boost mode (VOS1 boost) because 160 MHz is
//  above the non-boosted VOS1 limit (150 MHz) on the G4.
//------------------------------------------------------------------------------

#include <Arduino.h>

//------------------------------------------------------------------------------
//  Written with registers rather than HAL_RCC_OscConfig/HAL_RCC_ClockConfig:
//  those two are ~1.5 KB of flash and nothing else calls them. The steps are
//  the ones the HAL takes for this configuration. The firmware always starts
//  from a reset (the CAN bootloader starts it through one), so the clocks are
//  in their reset state here: HSI16 is SYSCLK and the PLL is off.
//  Error_Handler() is provided by the STM32duino core.
//------------------------------------------------------------------------------

static void waitClockReady (volatile uint32_t &reg, uint32_t bit, uint32_t timeoutMs) {
  const uint32_t start = HAL_GetTick () ;
  while (!(reg & bit)) {
    if (HAL_GetTick () - start > timeoutMs) Error_Handler () ;
  }
}

extern "C" void SystemClock_Config (void) {
  //--- Range 1 boost mode, needed above 150 MHz (VOS is range 1 after reset)
  RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN ;
  (void) RCC->APB1ENR1 ;
  PWR->CR5 &= ~PWR_CR5_R1MODE ;

  //--- Oscillators: HSE + HSI48
  RCC->CR |= RCC_CR_HSEON ;
  waitClockReady (RCC->CR, RCC_CR_HSERDY, HSE_STARTUP_TIMEOUT) ;
  RCC->CRRCR |= RCC_CRRCR_HSI48ON ;
  waitClockReady (RCC->CRRCR, RCC_CRRCR_HSI48RDY, 2) ;

  //--- PLL from HSE: /4 (PLLM field 3) x80, R /2 (PLLR field 0) -> 160 MHz
  RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSE | (3u << RCC_PLLCFGR_PLLM_Pos)
               | (80u << RCC_PLLCFGR_PLLN_Pos) | (2u << RCC_PLLCFGR_PLLPDIV_Pos) ;
  RCC->CR |= RCC_CR_PLLON ;
  waitClockReady (RCC->CR, RCC_CR_PLLRDY, 2) ;
  RCC->PLLCFGR |= RCC_PLLCFGR_PLLREN ;

  //--- 4 wait states before raising the clock
  FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_4WS ;
  while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS) { }

  //--- Switch to the PLL through AHB /2 (no step above 80 MHz), then AHB /1.
  //    APB1 and APB2 stay /1 (their reset value).
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_HPRE) | RCC_CFGR_HPRE_DIV2 ;
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL ;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) { }
  for (volatile int i = 0 ; i < 20 ; i++) { }   // >= 1 us at 80 MHz HCLK
  RCC->CFGR &= ~RCC_CFGR_HPRE ;

  SystemCoreClockUpdate () ;
  HAL_InitTick (uwTickPrio) ;

  //--- HSI48 trimmed against USB SOF via CRS, for USB reliability without a crystal on HSI48
  RCC->APB1ENR1 |= RCC_APB1ENR1_CRSEN ;
  (void) RCC->APB1ENR1 ;
  CRS->CFGR = CRS_CFGR_SYNCSRC_1                          // USB SOF, /1, rising edge
            | ((48000000u / 1000u) - 1u)                  // RELOAD
            | (34u << CRS_CFGR_FELIM_Pos) ;
  CRS->CR = (CRS->CR & ~CRS_CR_TRIM) | (32u << CRS_CR_TRIM_Pos) ;
  CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN ;
}

//------------------------------------------------------------------------------
