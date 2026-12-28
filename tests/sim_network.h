/**
 * =====================================================================================
 * @file        sim_network.h
 * @brief       Model of the network for the firewall: monotonic clock, lock, SOME/IP messages,
 *              and commands with the MAC of the perception computer.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification), UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#ifndef SIM_NETWORK_H
#define SIM_NETWORK_H

#include "Platform_Types.h"

#define SIM_NETWORK_HEADER_BYTES    (16U)       /**< Of a SOME/IP message                */
#define SIM_NETWORK_MAC_BYTES       (8U)        /**< At the end of a command             */
#define SIM_NETWORK_COMMANDS        (0x1235U)   /**< Service with the commands           */

typedef struct
{
    uint64  Time_ns;            /**< Clock of the firewall. It does not depend on the host */
    boolean ClockFails;         /**< TRUE: the clock gives an error, and a value that nobody
                                 *   may use                                             */
    boolean LockFails;          /**< TRUE: the lock gives an error                       */
    sint32  Locks;              /**< Locks that are taken now                            */
} SimNetwork_StateType;

extern SimNetwork_StateType SimNetwork;

/** @brief Message with a payload of zeros. Returns the length of the packet. */
extern uint32 SimNetwork_MakeMessage(uint8 *Packet, uint16 Service, uint32 PayloadBytes);

/** @brief Message with a command: the data, then the first 8 bytes of the CMAC over them.
 *         Returns the length of the packet. */
extern uint32 SimNetwork_MakeCommand(uint8 *Packet, const uint8 *Data, uint32 Bytes);

#endif /* SIM_NETWORK_H */
