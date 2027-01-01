#pragma once

#if defined(STARDRIVE_BOARD_BTT_E3_RRF)
  #include "board_btt_e3_rrf.h"
#elif defined(STARDRIVE_BOARD_FYSETC_E4)
  #include "board_fysetc_e4.h"
#else
  #error "Define STARDRIVE_BOARD_BTT_E3_RRF or STARDRIVE_BOARD_FYSETC_E4 in platformio.ini"
#endif
