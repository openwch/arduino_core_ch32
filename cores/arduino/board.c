#include "Arduino.h"

#ifdef __cplusplus
extern "C" {
#endif


WEAK void pre_init(void)
{
  hw_config_init();
#if defined(USER_BTN_RESET) && !defined(NO_USER_BTN_RESET)
  user_btn_reset_init();
#endif
}


#ifdef __cplusplus
}
#endif
