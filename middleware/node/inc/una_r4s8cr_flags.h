/*
 * una_r4s8cr_flags.h
 *
 *  Created on: 06 dec. 2024
 *      Author: Ludo
 */

#ifndef __UNA_R4S8CR_FLAGS_H__
#define __UNA_R4S8CR_FLAGS_H__

#include "rs485_bridge_flags.h"

/*** UNA R4S8CR compilation flags ***/

#ifndef RS485_BRIDGE_ENABLE_UNA_R4S8CR
#define UNA_R4S8CR_DISABLE
#endif

#define UNA_R4S8CR_NODE_ACCESS_RETRY_MAX        1

#define UNA_R4S8CR_USE_REGISTER_ACCESS
#define UNA_R4S8CR_USE_REGISTER_ACCESS_TIMEOUT
#define UNA_R4S8CR_USE_REGISTER_ERROR_VALUE

#endif /* __UNA_R4S8CR_FLAGS_H__ */
