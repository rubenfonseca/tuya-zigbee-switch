#pragma pack(push, 1)
#include "tl_common.h"
#include "zb_api.h"
#include "zcl_include.h"
#pragma pack(pop)

#include "ota.h"

#include "telink_size_t_hack.h"

#include "hal/tasks.h"
#include "hal/timer.h"
#include "hal/zigbee.h"
#include "telink_zigbee_hal.h"
#include "version_cfg.h"

// Forward definitions
void bdb_init_callback(u8 status, u8 joinedNetwork);
void bdb_commissioning_callback(u8 status, void *arg);
void bdb_identify_callback(u8 endpoint, u16 srcAddr, u16 identifyTime);

void zdo_leave_indication_callback(nlme_leave_ind_t *pLeaveInd);
void zdo_leave_confirmation_callback(nlme_leave_cnf_t *pLeaveCnf);
void zdo_nwk_status_indication_callback(zdo_nwk_status_ind_t *pNwkStatusInd);

// Network status tracking
static hal_network_status_change_callback_t network_status_change_callback =
    NULL;
static bool steeringInProgress = 0;

// Telink ZDO callbacks
zdo_appIndCb_t zdo_callbacks = {
    bdb_zdoStartDevCnf,                 // start device cnf cb
    NULL,                               // reset cnf cb
    NULL,                               // device announce indication cb
    zdo_leave_indication_callback,      // leave ind cb
    zdo_leave_confirmation_callback,    // leave cnf cb
    NULL,                               // nwk update ind cb
    NULL,                               // permit join ind cb
    NULL,                               // nlme sync cnf cb
    NULL,                               // tc join ind cb
    NULL,                               // tc detects that the frame counter is near limit
    zdo_nwk_status_indication_callback, // nwk status ind cb
};

/*
 * Silent parent loss recovery (end devices).
 *
 * The stack only declares the parent lost when data polls go unanswered at
 * the MAC layer. If the parent forgets this child while staying on air (for
 * example, the coordinator is restored from backup and its child table is
 * empty), the radio keeps auto-ACKing polls, so the stack never notices and
 * every frame the device sends is dropped upstream until some much longer
 * timeout fires.
 *
 * To catch that, frames to bound destinations request an APS ACK (see
 * zigbee_zcl.c). After LINK_RECOVERY_NO_ACK_THRESHOLD frames in a row go
 * unacknowledged, the device does a secure rejoin, which makes the parent
 * re-add it and sends a device announce. Recoveries are rate-limited so a
 * coordinator that is really down does not drain the battery.
 */
#define LINK_RECOVERY_NO_ACK_THRESHOLD    3
#define LINK_RECOVERY_MIN_INTERVAL_MS     (60 * 1000)
#define LEAVE_REJOIN_CHECK_DELAY_MS       (10 * 1000)

#ifdef ZB_ED_ROLE
static u8         aps_no_ack_count        = 0;
static bool       link_recovery_attempted = false;
static uint32_t   last_link_recovery_ms   = 0;
static hal_task_t leave_rejoin_check_task;

static void start_link_recovery(u8 rejoin_sec_mode, const char *reason) {
    if (zb_isDeviceFactoryNew()) {
        return;
    }

    uint32_t now = hal_millis();
    if (link_recovery_attempted &&
        (now - last_link_recovery_ms) < LINK_RECOVERY_MIN_INTERVAL_MS) {
        return;
    }
    link_recovery_attempted = true;
    last_link_recovery_ms   = now;
    aps_no_ack_count        = 0;

    printf("Link recovery: rejoining (%s)\r\n", reason);
    zb_rejoinSecModeSet(rejoin_sec_mode);
    zb_rejoinReq(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
}

static void leave_rejoin_check_handler(void *arg) {
    // The stack normally rejoins by itself after a leave-with-rejoin. If it
    // has not, rejoin here instead of staying off the network.
    if (!zb_isDeviceJoinedNwk() && !zb_isDeviceFactoryNew()) {
        start_link_recovery(REJOIN_SECURITY, "leave with rejoin");
    }
}

#endif

void telink_zigbee_hal_on_aps_data_confirm(void *arg) {
#ifdef ZB_ED_ROLE
    apsdeDataConf_t *cnf = (apsdeDataConf_t *)arg;

    if (cnf == NULL) {
        return;
    }
    // OTA traffic is sent without an APS ACK, so its success says nothing
    // about whether the coordinator can hear us. Ignore it.
    if (cnf->clusterId == ZCL_CLUSTER_OTA) {
        return;
    }
    if (cnf->status == APS_STATUS_SUCCESS) {
        aps_no_ack_count = 0;
        return;
    }
    if (cnf->status != APS_STATUS_NO_ACK) {
        // Other failures (no binding, busy, etc.) are not link problems.
        return;
    }
    if (aps_no_ack_count < 0xff) {
        aps_no_ack_count++;
    }
    printf("APS frame not acknowledged (%d in a row)\r\n", aps_no_ack_count);
    if (aps_no_ack_count >= LINK_RECOVERY_NO_ACK_THRESHOLD) {
        start_link_recovery(REJOIN_SECURITY, "frames not acknowledged");
    }
#endif
}

void telink_zigbee_hal_on_data_received(void) {
#ifdef ZB_ED_ROLE
    // Anything delivered to us proves the parent still knows this child.
    aps_no_ack_count = 0;
#endif
}

// Telink BDB storage
static bdb_commissionSetting_t bdb_commission_setting = {
    .linkKey.tcLinkKey.keyType = SS_GLOBAL_LINK_KEY,
    .linkKey.tcLinkKey.key     = (u8 *)tcLinkKeyCentralDefault,

    .linkKey.distributeLinkKey.keyType = MASTER_KEY,
    .linkKey.distributeLinkKey.key     = (u8 *)linkKeyDistributedMaster,

    .linkKey.touchLinkKey.keyType = MASTER_KEY,
    .linkKey.touchLinkKey.key     = (u8 *)touchLinkKeyMaster,

    .touchlinkEnable       =                              0,
    .touchlinkChannel      = DEFAULT_CHANNEL,
    .touchlinkLqiThreshold =                           0xA0,
};

static bdb_appCb_t device_bdb_cb = {
    bdb_init_callback,
    bdb_commissioning_callback,
    bdb_identify_callback,
    NULL,
};

static void notify_about_network_status_change() {
    if (network_status_change_callback != NULL) {
        network_status_change_callback(hal_zigbee_get_network_status());
    }
}

void zdo_leave_indication_callback(nlme_leave_ind_t *pLeaveInd) {
#ifdef ZB_ED_ROLE
    // An end device has no children, so a leave indication is about itself
    // or its parent. When asked to leave and come back (rejoin set), make
    // sure we actually do; the check is a no-op if the stack already rejoined.
    if (pLeaveInd != NULL && pLeaveInd->rejoin) {
        printf("Leave with rejoin requested\r\n");
        leave_rejoin_check_task.handler = leave_rejoin_check_handler;
        leave_rejoin_check_task.arg     = NULL;
        hal_tasks_schedule(&leave_rejoin_check_task,
                           LEAVE_REJOIN_CHECK_DELAY_MS);
    }
#endif
}

void zdo_nwk_status_indication_callback(zdo_nwk_status_ind_t *pNwkStatusInd) {
#ifdef ZB_ED_ROLE
    if (pNwkStatusInd == NULL) {
        return;
    }
    switch (pNwkStatusInd->status) {
    case NWK_COMMAND_STATUS_PARENT_LINK_FAILURE:
        // The parent no longer has us as a child.
        start_link_recovery(REJOIN_SECURITY, "parent link failure");
        break;
    case NWK_COMMAND_STATUS_BAD_KEY_SEQUENCE_NUMBER:
        // Network key changed while we were away; same handling as
        // Telink's reference end device (sampleSwitch).
        start_link_recovery(REJOIN_INSECURITY, "bad key sequence number");
        break;
    default:
        break;
    }
#endif
}

void zdo_leave_confirmation_callback(nlme_leave_cnf_t *pLeaveCnf) {
    notify_about_network_status_change();
}

void bdb_init_callback(u8 status, u8 joinedNetwork) {
    if (status == BDB_INIT_STATUS_SUCCESS) {
        if (joinedNetwork) {
            ota_queryStart(OTA_QUERY_INTERVAL);
      #ifdef ZB_ED_ROLE
            zb_setPollRate(POLL_RATE);
      #endif
        }
    } else {
        if (joinedNetwork) {
            zb_rejoinReqWithBackOff(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
        }
    }
    notify_about_network_status_change();
}

void bdb_commissioning_callback(u8 status, void *arg) {
    printf("BDB commissioning callback, status: %d\r\n", status);
    switch (status) {
    case BDB_COMMISSION_STA_SUCCESS:
        ota_queryStart(OTA_QUERY_INTERVAL);
#ifdef ZB_ED_ROLE
        // Need set poll rate manually,
        // to avoid bugs related to no poll task
        // after fast re-connect.
        zb_setPollRate(POLL_RATE);
        printf("Set poll rate to %d\r\n", POLL_RATE);
        aps_no_ack_count = 0;
#endif
        steeringInProgress = 0;
        break;
    case BDB_COMMISSION_STA_IN_PROGRESS:
        break;
    case BDB_COMMISSION_STA_NOT_AA_CAPABLE:
        break;
    case BDB_COMMISSION_STA_NO_NETWORK:
    case BDB_COMMISSION_STA_TCLK_EX_FAILURE:
    case BDB_COMMISSION_STA_TARGET_FAILURE: {
        steeringInProgress = 0;
    } break;
    case BDB_COMMISSION_STA_FORMATION_FAILURE:
        break;
    case BDB_COMMISSION_STA_NO_IDENTIFY_QUERY_RESPONSE:
        break;
    case BDB_COMMISSION_STA_BINDING_TABLE_FULL:
        break;
    case BDB_COMMISSION_STA_NOT_PERMITTED:
        break;
    case BDB_COMMISSION_STA_NO_SCAN_RESPONSE:
    case BDB_COMMISSION_STA_PARENT_LOST:
        zb_rejoinReqWithBackOff(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
        break;
    case BDB_COMMISSION_STA_REJOIN_FAILURE:
        if (!zb_isDeviceFactoryNew()) {
            zb_rejoinReqWithBackOff(zb_apsChannelMaskGet(), g_bdbAttrs.scanDuration);
        }
        break;
    default:
        break;
    }
    notify_about_network_status_change();
}

void bdb_identify_callback(u8 endpoint, u16 srcAddr, u16 identifyTime) {
    // Not implemented
}

hal_zigbee_network_status_t hal_zigbee_get_network_status(void) {
    if (zb_isDeviceJoinedNwk()) {
        return HAL_ZIGBEE_NETWORK_JOINED;
    }
    if (steeringInProgress) {
        return HAL_ZIGBEE_NETWORK_JOINING;
    }
    return HAL_ZIGBEE_NETWORK_NOT_JOINED;
}

void hal_register_on_network_status_change_callback(
    hal_network_status_change_callback_t callback) {
    network_status_change_callback = callback;
    notify_about_network_status_change();
}

void hal_zigbee_leave_network(void) {
    nlme_leave_req_t leaveReq;

    TL_SETSTRUCTCONTENT(leaveReq, 0);
    leaveReq.removeChildren = 1;
    leaveReq.rejoin         = 0;
    zb_nlmeLeaveReq(&leaveReq);
    notify_about_network_status_change();
}

void hal_zigbee_start_network_steering(void) {
    printf("Starting network steering\r\n");
    u8 res = bdb_networkSteerStart();
    if (res == 0) {
        steeringInProgress = 1;
    } else {
        printf("Failed to start network steering, status: %d\r\n", res);
    }
}

hal_zigbee_status_t hal_zigbee_send_announce(void) {
    if (zb_zdoSendDevAnnance() != RET_OK) {
        return HAL_ZIGBEE_ERR_SEND_FAILED;
    }
    return HAL_ZIGBEE_OK;
}

void hal_zigbee_set_poll_rate_ms(uint32_t poll_rate_ms) {
    zb_setPollRate(poll_rate_ms);
}

uint32_t hal_zigbee_get_poll_rate_ms(void) {
    return zb_getPollRate();
}

// Internal interface functions

void telink_zigbee_hal_network_init(void) {
    zb_init();
    zb_zdoCbRegister(&zdo_callbacks);
    af_powerDescPowerModeUpdate(POWER_MODE_RECEIVER_COMES_PERIODICALLY);
#ifdef ZB_ED_ROLE
    hal_tasks_init(&leave_rejoin_check_task);
#endif
}

void telink_zigbee_hal_bdb_init(af_simple_descriptor_t *endpoint_descriptor) {
    // BDB init
    // TODO: Support from restore from deep sleep here
    bdb_init(endpoint_descriptor, &bdb_commission_setting, &device_bdb_cb, 1);
}
