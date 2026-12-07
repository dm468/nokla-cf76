/* per-firmware addresses: make FW=EL71v45 (default), FW=E71v45 (-DFW_E71V45) or FW=S75v52 (-DFW_S75V52) */
#ifndef FW_H
#define FW_H
#if defined(FW_E71V45)
#include "fw/E71v45.h"
#elif defined(FW_S75V52)
#include "fw/S75v52.h"
#else
#include "fw/EL71v45.h"
#endif
#endif
