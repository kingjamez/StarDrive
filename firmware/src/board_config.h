#pragma once

#if defined(STARDRIVE_BOARD_BTT_E3_RRF)
  #include "board_btt_e3_rrf.h"
#elif defined(STARDRIVE_BOARD_FYSETC_E4)
  #include "board_fysetc_e4.h"
#elif defined(STARDRIVE_BOARD_MAXESP4)
  #include "board_maxesp4.h"
#elif defined(STARDRIVE_BOARD_MAXESP3)
  #include "board_maxesp3.h"
#else
  #error "Define STARDRIVE_BOARD_BTT_E3_RRF, STARDRIVE_BOARD_FYSETC_E4, STARDRIVE_BOARD_MAXESP4, or STARDRIVE_BOARD_MAXESP3 in platformio.ini"
#endif
