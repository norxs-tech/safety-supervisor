/**
 * =====================================================================================
 * @file        app_idps.h
 * @brief       SOME/IP firewall for the application cores — public API.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   UN R155, ISO/SAE 21434
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * @history
 * Version      Date        Author          Modification
 * 0.10.0       2026-12-22  norxs-lab       Created (missing prototypes)
 * =====================================================================================
 */

#ifndef APP_IDPS_H
#define APP_IDPS_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief  Reset all rate limiters. Call once before the first packet.
 * @return 0 on success, else the error number of pthread_mutex_init().
 */
extern int IDPS_Init(void);

/**
 * @brief  Decide on one received datagram.
 * @param  src_ip    [in]  IPv4 source address, 0 is rejected.
 * @param  pkt_data  [in]  UDP payload that holds exactly one SOME/IP message.
 * @param  pkt_len   [in]  Length of the payload in bytes.
 * @return true to forward the datagram, false to drop it.
 * @note   Also writes diagnostic frames to IPC_CHANNEL_A53_TO_M7. The ring has a single
 *         producer: call this function from the context that writes the other frames of
 *         that channel.
 */
extern bool IDPS_ProcessPacket(
    uint32_t              src_ip,
    const uint8_t * const pkt_data,
    uint32_t              pkt_len);

/** @brief Sum of forwarded and dropped datagrams over all tracked sources. */
extern void IDPS_GetStats(uint32_t * const total_pass, uint32_t * const total_drop);

#endif /* APP_IDPS_H */
