/**
 * =====================================================================================
 * @file        sim_network.c
 * @brief       Model of the network, see sim_network.h.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 (unit verification), UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include <errno.h>
#include <pthread.h>
#include <string.h>
#include <time.h>
#include "sim_network.h"
#include "sim_hse.h"

SimNetwork_StateType SimNetwork = { .Time_ns = 1000000000ULL };

/* In the place of the function of the C library */
int clock_gettime(clockid_t ClockId, struct timespec *Time)
{
    int result = 0;

    (void)ClockId;
    if (SimNetwork.ClockFails == TRUE)
    {
        Time->tv_sec  = (time_t)0x7FFFFFFF;
        Time->tv_nsec = 0L;
        result        = -1;
    }
    else
    {
        Time->tv_sec  = (time_t)(SimNetwork.Time_ns / 1000000000ULL);
        Time->tv_nsec = (long)(SimNetwork.Time_ns % 1000000000ULL);
    }
    return result;
}

/* The same for the lock. The tests run on one thread, so counting is enough */
int pthread_mutex_lock(pthread_mutex_t *Mutex)
{
    int result = EINVAL;

    (void)Mutex;
    if (SimNetwork.LockFails == FALSE)
    {
        SimNetwork.Locks++;
        result = 0;
    }
    return result;
}

int pthread_mutex_unlock(pthread_mutex_t *Mutex)
{
    (void)Mutex;
    SimNetwork.Locks--;
    return 0;
}

uint32 SimNetwork_MakeMessage(uint8 *Packet, uint16 Service, uint32 PayloadBytes)
{
    const uint32 length = PayloadBytes + 8U;    /* The field counts from the client ID */

    (void)memset(Packet, 0, SIM_NETWORK_HEADER_BYTES + PayloadBytes);
    Packet[0]  = (uint8)(Service >> 8U);
    Packet[1]  = (uint8)(Service & 0xFFU);
    Packet[4]  = (uint8)(length >> 24U);
    Packet[5]  = (uint8)(length >> 16U);
    Packet[6]  = (uint8)(length >> 8U);
    Packet[7]  = (uint8)(length & 0xFFU);
    Packet[12] = 0x01U;                         /* Protocol version */
    return SIM_NETWORK_HEADER_BYTES + PayloadBytes;
}

uint32 SimNetwork_MakeCommand(uint8 *Packet, const uint8 *Data, uint32 Bytes)
{
    const uint32 length = SimNetwork_MakeMessage(Packet, SIM_NETWORK_COMMANDS, Bytes + SIM_NETWORK_MAC_BYTES);
    uint8        tag[SIM_HSE_TAG_BYTES];

    (void)memcpy(&Packet[SIM_NETWORK_HEADER_BYTES], Data, Bytes);
    SimHse_Tag(Data, Bytes, tag);
    (void)memcpy(&Packet[SIM_NETWORK_HEADER_BYTES + Bytes], tag, SIM_NETWORK_MAC_BYTES);
    return length;
}
