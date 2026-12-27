/*********************************************************************
*                   (c) SEGGER Microcontroller GmbH                  *
*                        The Embedded Experts                        *
*                           www.segger.com                           *
**********************************************************************
*                                                                    *
*        SEGGER RTT * Real Time Transfer for embedded targets        *
*                  https://github.com/SEGGERMicro/RTT                *
*                                                                    *
**********************************************************************

---------------------------END-OF-HEADER------------------------------
Purpose : User configuration file for RTT.
          For available configuration,
          refer to SEGGER_RTT_ConfDefaults.h.

----------------------------------------------------------------------
*/

#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H

/*********************************************************************
*
*       Defines, configurable
*
**********************************************************************
*/

// Values directly following are not actual RTT configurations,
// but are just useful constants for use in code
#define RTT_CHANNEL_CM7 (0)
#define RTT_CHANNEL_CM4 (1)
#define RTT_BUFFER_SECTION_CM7 ".rtt.cm7"
#define RTT_BUFFER_SECTION_CM4 ".rtt.cm4"

#define SEGGER_RTT_MAX_NUM_UP_BUFFERS (2)
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS (1)

#define BUFFER_SIZE_UP (2048)
#define BUFFER_SIZE_DOWN (16)

#define SEGGER_RTT_SECTION ".rtt.cb"

// Channel 0 is for CM7
#define SEGGER_RTT_BUFFER_SECTION RTT_BUFFER_SECTION_CM7

#endif
/*************************** End of file ****************************/
