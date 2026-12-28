/**
 * =====================================================================================
 * @file        app_idps.h
 * @brief       SOME/IP firewall for the application cores: public API.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   UN R155, ISO/SAE 21434
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef APP_IDPS_H
#define APP_IDPS_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Reset all rate limiters and the statistics. All checks work without this call.
 *         Nothing changes if the lock of the module fails. */
extern void IDPS_Init(void);

/**
 * @brief  Decide on one received datagram.
 * @param  src_ip    [in]  IPv4 source address, 0 is rejected.
 * @param  pkt_data  [in]  UDP payload that holds exactly one SOME/IP message.
 * @param  pkt_len   [in]  Length of the payload in bytes.
 * @return true to forward the datagram, false to drop it, also if the lock of the module fails.
 * @note   The MAC is checked for service 0x1235 (commands) and for no other one. A changed bit
 *         can turn 0x1235 into one of the services that are permitted without a MAC. The caller
 *         therefore reads the service ID of a forwarded datagram and takes commands from
 *         service 0x1235 only, as receive_packet() in tests/test_chain.c does.
 * @note   Also writes diagnostic frames to IPC_CHANNEL_A53_TO_M7. The ring has a single
 *         producer: call this function from the context that writes the other frames of
 *         that channel.
 */
extern bool IDPS_ProcessPacket(
    uint32_t              src_ip,
    const uint8_t * const pkt_data,
    uint32_t              pkt_len);

/** @brief Sum of forwarded and dropped datagrams over all tracked sources. Nothing is written
 *         with a NULL pointer, or if the lock of the module fails. */
extern void IDPS_GetStats(uint32_t * const total_pass, uint32_t * const total_drop);

#endif /* APP_IDPS_H */
