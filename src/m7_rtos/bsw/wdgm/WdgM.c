/**
 * =====================================================================================
 * @file        WdgM.c
 * @brief       Watchdog manager: supervision of the safety runnables and service of the
 *              hardware watchdog SWT (Software Watchdog Timer) of the NXP S32G.
 *
 *              Alive supervision    number of checkpoints of each entity in 10ms
 *              Deadline supervision time since the entry of the entity, and since the first
 *                                   checkpoint of the whole chain, at every checkpoint
 *              Logical supervision  order of all checkpoints of the chain. Each one has one
 *                                   predecessor. A checkpoint after another one than its
 *                                   predecessor shows that code was skipped, repeated or
 *                                   entered at a wrong place
 *
 *              A missed deadline and a wrong order are final: the entity that reports the
 *              checkpoint is EXPIRED until the reset (SWS_WdgM_00202). A failure is reported
 *              to the Dem, the SWT is not serviced any more, and it resets the device. The
 *              global status is FAILED from the wrong checkpoint on. The safe state manager
 *              is the last component of the chain and reads it, so no command of the
 *              driving function leaves a cycle with a wrong order.
 *
 *              The state of the module is stored twice (SafeData.h). A flipped bit has the
 *              same effect as a missed deadline.
 * @project     Autonomous Safety-Supervisor Gateway (SEooC)
 * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_WatchdogManager
 * @author      norxs-lab
 * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.
 *              Contact: contact@norxs.com | https://www.norxs.com/
 * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
 * =====================================================================================
 */

#include "WdgM.h"
#include "Os.h"
#include "Dem.h"
#include "SafeData.h"

/*=====================================================================================
 * NXP S32G Software Watchdog Timer (SWT)
 *====================================================================================*/
/* SWT instance for this core; address as in the public S32G2 device tree of Linux.
 * The integrator overrides it when the core uses another instance. */
#ifndef S32G_SWT0_BASE_ADDR
#define S32G_SWT0_BASE_ADDR           (0x40100000UL)
#endif
#define S32G_SWT_CR_OFFSET            (0x00UL)   /**< Control Register               */
#define S32G_SWT_TO_OFFSET            (0x08UL)   /**< Timeout Register               */
#define S32G_SWT_SR_OFFSET            (0x10UL)   /**< Service Register               */
#define S32G_SWT_SERVICE_KEY1         (0xA602U)  /**< First service word             */
#define S32G_SWT_SERVICE_KEY2         (0xB480U)  /**< Second service word            */

/* Control Register, bits as in NXP's driver for the SWT in Zephyr (wdt_nxp_s32.c) */
#define S32G_SWT_CR_WEN               (0x00000001U)  /**< Watchdog enabled           */
#define S32G_SWT_CR_STP               (0x00000004U)  /**< Stands still in sleep      */
#define S32G_SWT_CR_SLK               (0x00000010U)  /**< Soft lock                  */
#define S32G_SWT_CR_HLK               (0x00000020U)  /**< Hard lock until the reset  */
#define S32G_SWT_CR_ITR               (0x00000040U)  /**< Interrupt before the reset */
#define S32G_SWT_CR_WND               (0x00000080U)  /**< Window mode                */
#define S32G_SWT_CR_SMD               (0x00000600U)  /**< Service mode, 0: two words */
#define S32G_SWT_CR_LOCKED            (S32G_SWT_CR_SLK | S32G_SWT_CR_HLK)
/* Settings that would delay the reset, prevent it or need another service sequence */
#define S32G_SWT_CR_NOT_USED          (S32G_SWT_CR_STP | S32G_SWT_CR_ITR | \
                                       S32G_SWT_CR_WND | S32G_SWT_CR_SMD)

/* The SWT counts with the internal oscillator FIRC, 48 MHz with a tolerance of 5 % */
#ifndef S32G_SWT_CLOCK_HZ
#define S32G_SWT_CLOCK_HZ             (48000000UL)
#endif
#ifndef S32G_SWT_TIMEOUT_MS
#define S32G_SWT_TIMEOUT_MS           (50UL)     /**< AoU-04                         */
#endif
#define S32G_SWT_TIMEOUT_VALUE        ((S32G_SWT_CLOCK_HZ / 1000UL) * S32G_SWT_TIMEOUT_MS)

/* The unit tests put a model of the SWT in the place of the registers (tests/sim_swt.c) */
#ifdef UNIT_TEST_BUILD
extern uint32 SimSwt_ReadRegister(uint32 Offset);
extern void SimSwt_WriteRegister(uint32 Offset, uint32 Value);
#define SWT_READ(offset)              SimSwt_ReadRegister(offset)
#define SWT_WRITE(offset, value)      SimSwt_WriteRegister((offset), (value))
#else
#define SWT_READ(offset)              (*((volatile uint32 *)(S32G_SWT0_BASE_ADDR + (offset))))
#define SWT_WRITE(offset, value)      (*((volatile uint32 *)(S32G_SWT0_BASE_ADDR + (offset))) = (value))
#endif

/*=====================================================================================
 * Configuration of the supervision
 *====================================================================================*/
#define WDGM_NUM_ENTITIES             (4U)
#define WDGM_NUM_CHECKPOINTS          (11U)
#define WDGM_MAIN_FUNCTION_PERIOD_MS  (5U)
#define WDGM_SUPERVISION_WINDOW_MS    (10U)      /**< One cycle of the chain          */

/** Longest time of the chain. The ticks of start and end can lie up to 1ms before the real
 *  points in time, so 9 ticks prove that the chain has ended before the next activation */
#define WDGM_CHAIN_LIMIT_MS           (9U)
#define WDGM_CP_CHAIN_FIRST           WDGM_CP_IPC_RX
#define WDGM_CP_CHAIN_LAST            WDGM_CP_SSM_EXIT

typedef struct
{
    WdgM_SupervisedEntityIdType EntityId;
    WdgM_CheckpointIdType       EntryCheckpoint;
    uint32                      ExpectedIndications; /**< Checkpoints in one window       */
    uint32                      DeadlineLimit_ms;    /**< Longest time since the entry    */
} WdgM_EntityConfigType;

static const WdgM_EntityConfigType WdgM_EntityConfig[WDGM_NUM_ENTITIES] =
{
    { WDGM_SE_IPC_HANDLER,       WDGM_CP_IPC_RX,    2U, 3U },
    { WDGM_SE_VEHICLE_DYNAMICS,  WDGM_CP_VD_ENTRY,  3U, 5U },
    { WDGM_SE_SAFETY_ARBITRATOR, WDGM_CP_SA_ENTRY,  3U, 8U },
    { WDGM_SE_SAFE_STATE_MGR,    WDGM_CP_SSM_ENTRY, 3U, 9U }
};

typedef struct
{
    WdgM_CheckpointIdType CheckpointId;
    uint16                EntityIndex;               /**< In WdgM_EntityConfig            */
    WdgM_CheckpointIdType Predecessor;               /**< The only one that is allowed    */
} WdgM_CheckpointConfigType;

/** Graph of the chain. The first checkpoint follows the last one of the cycle before */
static const WdgM_CheckpointConfigType WdgM_CheckpointConfig[WDGM_NUM_CHECKPOINTS] =
{
    { WDGM_CP_IPC_RX,            0U, WDGM_CP_SSM_EXIT          },
    { WDGM_CP_IPC_TX,            0U, WDGM_CP_IPC_RX            },
    { WDGM_CP_VD_ENTRY,          1U, WDGM_CP_IPC_TX            },
    { WDGM_CP_VD_SENSOR_FUSION,  1U, WDGM_CP_VD_ENTRY          },
    { WDGM_CP_VD_EXIT,           1U, WDGM_CP_VD_SENSOR_FUSION  },
    { WDGM_CP_SA_ENTRY,          2U, WDGM_CP_VD_EXIT           },
    { WDGM_CP_SA_ENVELOPE_CHECK, 2U, WDGM_CP_SA_ENTRY          },
    { WDGM_CP_SA_EXIT,           2U, WDGM_CP_SA_ENVELOPE_CHECK },
    { WDGM_CP_SSM_ENTRY,         3U, WDGM_CP_SA_EXIT           },
    { WDGM_CP_SSM_INTERPOLATION, 3U, WDGM_CP_SSM_ENTRY         },
    { WDGM_CP_SSM_EXIT,          3U, WDGM_CP_SSM_INTERPOLATION }
};

/*=====================================================================================
 * State of the module, stored twice (SafeData.h)
 *====================================================================================*/
typedef struct
{
    uint32 AliveCounter;            /**< Checkpoints in the present window               */
    uint32 EntryTime_ms;            /**< Tick of the entry checkpoint                    */
    uint32 LocalStatus;             /**< WdgM_LocalStatusType                            */
} WdgM_EntityStateType;

typedef struct
{
    WdgM_EntityStateType Entity[WDGM_NUM_ENTITIES];
    uint32               LastCheckpoint;             /**< WdgM_CheckpointIdType           */
    uint32               ChainStart_ms;              /**< Tick of the first checkpoint    */
    uint32               WindowTime_ms;              /**< Elapsed time of the window      */
    uint32               GlobalStatus;               /**< WdgM_GlobalStatusType           */
} WdgM_StateType;

#define WDGM_START_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

STATIC_TESTABLE volatile WdgM_StateType WdgM_State;
STATIC_TESTABLE volatile WdgM_StateType WdgM_State_Inverse;

#define WDGM_STOP_SEC_VAR_INIT_UNSPECIFIED
#include "MemMap.h"

/*=====================================================================================
 * Internal: Service hardware SWT (NXP S32G SWT0)
 *====================================================================================*/
#define WDGM_START_SEC_CODE
#include "MemMap.h"

static void WdgM_ServiceHardwareWatchdog(void)
{
    /* Two-word service sequence per NXP S32G Reference Manual, chapter on the SWT */
    SWT_WRITE(S32G_SWT_SR_OFFSET, S32G_SWT_SERVICE_KEY1);
    SWT_WRITE(S32G_SWT_SR_OFFSET, S32G_SWT_SERVICE_KEY2);
}

/*=====================================================================================
 * Internal: Start the hardware SWT
 *  The hard lock keeps the setting until the next reset, so a faulty write cannot stop the
 *  watchdog. An SWT that the boot firmware has locked is checked and not written.
 *====================================================================================*/
static Std_ReturnType WdgM_StartHardwareWatchdog(void)
{
    Std_ReturnType retVal  = E_NOT_OK;
    uint32         control = SWT_READ(S32G_SWT_CR_OFFSET);
    uint32         timeout;

    if ((control & S32G_SWT_CR_LOCKED) == 0U)
    {
        control &= ~S32G_SWT_CR_NOT_USED;
        SWT_WRITE(S32G_SWT_CR_OFFSET, control);
        SWT_WRITE(S32G_SWT_TO_OFFSET, (uint32)S32G_SWT_TIMEOUT_VALUE);

        control |= S32G_SWT_CR_WEN;
        SWT_WRITE(S32G_SWT_CR_OFFSET, control);
        SWT_WRITE(S32G_SWT_CR_OFFSET, control | S32G_SWT_CR_HLK);
    }

    control = SWT_READ(S32G_SWT_CR_OFFSET);
    timeout = SWT_READ(S32G_SWT_TO_OFFSET);

    if (((control & (S32G_SWT_CR_WEN | S32G_SWT_CR_NOT_USED)) == S32G_SWT_CR_WEN) &&
        (timeout == (uint32)S32G_SWT_TIMEOUT_VALUE))
    {
        /* The start-up has the complete timeout, also if the boot firmware had started the
         * SWT before */
        WdgM_ServiceHardwareWatchdog();
        retVal = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * Internal: State of the module
 *====================================================================================*/
static void WdgM_StoreState(const WdgM_StateType * const State)
{
    SafeData_Store((volatile uint8 *)&WdgM_State, (volatile uint8 *)&WdgM_State_Inverse,
                   (const uint8 *)State, (uint32)sizeof(WdgM_StateType));
}

/* A state with a flipped bit, or from before WdgM_Init(), counts as EXPIRED */
static void WdgM_LoadState(WdgM_StateType * const State)
{
    uint32 i;

    if (SafeData_Load((uint8 *)State, (volatile uint8 *)&WdgM_State, (volatile uint8 *)&WdgM_State_Inverse,
                      (uint32)sizeof(*State)) == FALSE)
    {
        State->GlobalStatus = WDGM_GLOBAL_STATUS_EXPIRED;
        for (i = 0U; i < WDGM_NUM_ENTITIES; i++)
        {
            State->Entity[i].LocalStatus = WDGM_LOCAL_STATUS_EXPIRED;
        }
        (void)Dem_SetEventStatus(DEM_EVENT_DATA_CORRUPTED, DEM_EVENT_STATUS_FAILED);
    }
}

/*=====================================================================================
 * Internal: Evaluate the alive supervision of one entity at the end of a window
 *  EXPIRED is final: a missed deadline must lead to the hardware reset and may not be hidden
 *  by the next good window.
 *====================================================================================*/
static void WdgM_EvaluateAliveSupervision(WdgM_EntityStateType * const Entity, uint32 ExpectedIndications)
{
    if (Entity->LocalStatus != WDGM_LOCAL_STATUS_EXPIRED)
    {
        if (Entity->AliveCounter == ExpectedIndications)
        {
            Entity->LocalStatus = WDGM_LOCAL_STATUS_OK;
        }
        else
        {
            Entity->LocalStatus = WDGM_LOCAL_STATUS_FAILED;
            (void)Dem_SetEventStatus(
                DEM_EVENT_WDGM_ALIVE_SUPERVISION_FAIL,
                DEM_EVENT_STATUS_FAILED);
        }
    }

    Entity->AliveCounter = 0U;
}

/*=====================================================================================
 * Internal: Status of the module after a failure. EXPIRED is final, see WdgM_PerformReset()
 *====================================================================================*/
static void WdgM_SetGlobalFailure(WdgM_StateType * const State)
{
    if (State->GlobalStatus != WDGM_GLOBAL_STATUS_EXPIRED)
    {
        State->GlobalStatus = WDGM_GLOBAL_STATUS_FAILED;
    }
}

/*=====================================================================================
 * Internal: Record a final failure of an entity. It takes effect at once
 *====================================================================================*/
static void WdgM_Expire(WdgM_StateType * const State, uint32 EntityIndex, Dem_EventIdType EventId)
{
    State->Entity[EntityIndex].LocalStatus = WDGM_LOCAL_STATUS_EXPIRED;
    WdgM_SetGlobalFailure(State);
    (void)Dem_SetEventStatus(EventId, DEM_EVENT_STATUS_FAILED);
}

/*=====================================================================================
 * WdgM_Init
 *====================================================================================*/
Std_ReturnType WdgM_Init(void)
{
    /* The other members, with the status codes OK, are zero */
    static const WdgM_StateType start = { .LastCheckpoint = WDGM_CP_CHAIN_LAST };

    WdgM_StoreState(&start);

    return WdgM_StartHardwareWatchdog();
}

/*=====================================================================================
 * WdgM_MainFunction: called every 5ms by the scheduler
 *====================================================================================*/
void WdgM_MainFunction(void)
{
    WdgM_StateType state;
    boolean        windowEnds = FALSE;
    boolean        healthy    = TRUE;
    uint32         i;

    WdgM_LoadState(&state);

    state.WindowTime_ms += WDGM_MAIN_FUNCTION_PERIOD_MS;
    if (state.WindowTime_ms >= WDGM_SUPERVISION_WINDOW_MS)
    {
        state.WindowTime_ms = 0U;
        windowEnds          = TRUE;
    }

    for (i = 0U; i < WDGM_NUM_ENTITIES; i++)
    {
        if (windowEnds == TRUE)
        {
            WdgM_EvaluateAliveSupervision(&state.Entity[i], WdgM_EntityConfig[i].ExpectedIndications);
        }
        if (state.Entity[i].LocalStatus != WDGM_LOCAL_STATUS_OK)
        {
            healthy = FALSE;
        }
    }

    if (healthy == FALSE)
    {
        WdgM_SetGlobalFailure(&state);
    }
    else if (state.GlobalStatus == WDGM_GLOBAL_STATUS_FAILED)
    {
        /* The number of checkpoints was right again in the last window */
        state.GlobalStatus = WDGM_GLOBAL_STATUS_OK;
    }
    else
    {
        /* OK or EXPIRED stays */
    }

    if (state.GlobalStatus == WDGM_GLOBAL_STATUS_OK)
    {
        /* All entities healthy: service the hardware watchdog */
        WdgM_ServiceHardwareWatchdog();
    }
    /* In any other status the watchdog is not serviced → hardware reset after timeout */

    WdgM_StoreState(&state);
}

/*=====================================================================================
 * WdgM_CheckpointReached
 *  Time base is the tick of the scheduler. WdgM_MainFunction runs in the same loop as the
 *  runnables, so its own time stands still while a runnable executes.
 *====================================================================================*/
Std_ReturnType WdgM_CheckpointReached(
    WdgM_SupervisedEntityIdType SEID,
    WdgM_CheckpointIdType       CPID)
{
    Std_ReturnType retVal = E_NOT_OK;
    uint32         i;

    for (i = 0U; i < WDGM_NUM_CHECKPOINTS; i++)
    {
        const uint32                        index  = WdgM_CheckpointConfig[i].EntityIndex;
        const WdgM_EntityConfigType * const config = &WdgM_EntityConfig[index];

        if ((WdgM_CheckpointConfig[i].CheckpointId == CPID) && (config->EntityId == SEID))
        {
            const uint32         now = Os_GetTickMs();
            WdgM_StateType       state;
            WdgM_EntityStateType *entity = &state.Entity[index];

            WdgM_LoadState(&state);

            /* Alive supervision */
            entity->AliveCounter++;

            /* Logical supervision */
            if (state.LastCheckpoint != WdgM_CheckpointConfig[i].Predecessor)
            {
                WdgM_Expire(&state, index, DEM_EVENT_WDGM_LOGICAL_FAIL);
            }
            state.LastCheckpoint = CPID;

            /* Deadline supervision */
            if (CPID == config->EntryCheckpoint)
            {
                entity->EntryTime_ms = now;
            }
            if (CPID == WDGM_CP_CHAIN_FIRST)
            {
                state.ChainStart_ms = now;
            }
            if (((now - entity->EntryTime_ms) > config->DeadlineLimit_ms) ||
                ((now - state.ChainStart_ms) > WDGM_CHAIN_LIMIT_MS))
            {
                WdgM_Expire(&state, index, DEM_EVENT_WDGM_DEADLINE_FAIL);
            }

            WdgM_StoreState(&state);
            retVal = E_OK;
        }
    }

    return retVal;
}

/*=====================================================================================
 * WdgM_GetGlobalStatus
 *====================================================================================*/
Std_ReturnType WdgM_GetGlobalStatus(WdgM_GlobalStatusType * const Status)
{
    Std_ReturnType retVal = E_NOT_OK;
    WdgM_StateType state;

    if (Status != NULL_PTR)
    {
        WdgM_LoadState(&state);
        *Status = (WdgM_GlobalStatusType)state.GlobalStatus;
        retVal  = E_OK;
    }

    return retVal;
}

/*=====================================================================================
 * WdgM_GetLocalStatus
 *====================================================================================*/
Std_ReturnType WdgM_GetLocalStatus(
    WdgM_SupervisedEntityIdType  SEID,
    WdgM_LocalStatusType        * const Status)
{
    Std_ReturnType retVal = E_NOT_OK;
    WdgM_StateType state;
    uint32         i;

    if (Status != NULL_PTR)
    {
        WdgM_LoadState(&state);
        for (i = 0U; i < WDGM_NUM_ENTITIES; i++)
        {
            if (WdgM_EntityConfig[i].EntityId == SEID)
            {
                *Status = (WdgM_LocalStatusType)state.Entity[i].LocalStatus;
                retVal  = E_OK;
            }
        }
    }

    return retVal;
}

/*=====================================================================================
 * WdgM_PerformReset: Emergency path (fault handlers, refused start)
 *  Stores a complete state. The call can come from a fault handler in the middle of an
 *  access to the old one.
 *====================================================================================*/
void WdgM_PerformReset(void)
{
    static const WdgM_StateType expired = { .GlobalStatus = WDGM_GLOBAL_STATUS_EXPIRED };

    WdgM_StoreState(&expired);
    /* The SWT is not serviced any more. Its reset follows after S32G_SWT_TIMEOUT_MS */
}

#define WDGM_STOP_SEC_CODE
#include "MemMap.h"
