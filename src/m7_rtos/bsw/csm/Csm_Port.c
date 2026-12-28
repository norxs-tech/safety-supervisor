/**
 * =====================================================================================
 * @file        Csm_Port.c
 * @brief       Port of the crypto service manager for a build without HSE firmware.
 *
 *              The integrator replaces this file with one for the device: the two
 *              identifiers from the header files of the installed HSE firmware, and the
 *              key handles under which the keys have been installed. With this port
 *              Csm_Init() fails and every service returns CRYPTO_E_NOT_READY.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6, UN R155
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "Csm_Hse.h"

Std_ReturnType Csm_Port_GetFirmwareIds(Csm_HseFirmwareIdsType * const Ids)
{
    Ids->MacAlgorithmCmac = 0U;
    Ids->DirectionVerify  = 0U;
    return E_NOT_OK;
}

Std_ReturnType Csm_Port_GetKeyHandle(Csm_KeyIdType KeyId, uint32 * const KeyHandle)
{
    (void)KeyId; /* No key is installed in this port */
    *KeyHandle = HSE_KEY_HANDLE_INVALID;
    return E_NOT_OK;
}
