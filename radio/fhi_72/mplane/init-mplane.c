/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "init-mplane.h"
#include "radio/fhi_72/oran-params.h"
#include "get-mplane.h"
#include "connect-mplane.h"
#include "subscribe-mplane.h"
#include "config-mplane.h"
#include "xml/get-xml.h"
#include "yang/get-yang.h"
#include "yang/create-yang-config.h"

#include <libyang/libyang.h>
#include <nc_client.h>

static void lnc2_print_clb(NC_VERB_LEVEL level, const char *msg)
{
  switch (level) {
    case NC_VERB_ERROR:
      MP_LOG_I("[LIBNETCONF2] ERROR: %s.\n", msg);
      break;
    case NC_VERB_WARNING:
      MP_LOG_I("[LIBNETCONF2] WARNING: %s.\n", msg);
      break;
    case NC_VERB_VERBOSE:
      MP_LOG_I("[LIBNETCONF2] VERBOSE: %s.\n", msg);
      break;
    case NC_VERB_DEBUG:
    case NC_VERB_DEBUG_LOWLVL:
      MP_LOG_I("[LIBNETCONF2] DEBUG: %s.\n", msg);
      break;
    default:
      assert(false && "[LIBNETCONF2] Unknown log level.");
  }
}

static void ly_print_clb(LY_LOG_LEVEL level, const char *msg, const char *path)
{
  switch (level) {
    case LY_LLERR:
      MP_LOG_I("[LIBYANG] ERROR: %s (path: %s).\n", msg, path);
      break;
    case LY_LLWRN:
      MP_LOG_I("[LIBYANG] WARNING: %s (path: %s).\n", msg, path);
      break;
    case LY_LLVRB:
      MP_LOG_I("[LIBYANG] VERBOSE: %s (path: %s).\n", msg, path);
      break;
    case LY_LLDBG:
      MP_LOG_I("[LIBYANG] DEBUG: %s (path: %s).\n", msg, path);
      break;
    default:
      assert(false && "[LIBYANG] Unknown log level.");
  }
}

bool init_mplane(ru_session_list_t *ru_session_list)
{
  paramdef_t fhip[] = ORAN_GLOBALPARAMS_DESC;
  int nump = sizeofArray(fhip);
  int ret = config_get(config_get_if(), fhip, nump, CONFIG_STRING_ORAN);
  if (ret <= 0) {
    MP_LOG_I("Problem reading section \"%s\".\n", CONFIG_STRING_ORAN);
    return false;
  }

  ru_session_list->du_key_pair = gpd(fhip, nump, ORAN_CONFIG_DU_KEYPAIR)->strlistptr;
  int num_keys = gpd(fhip, nump, ORAN_CONFIG_DU_KEYPAIR)->numelt;
  AssertError(num_keys == 2, return false, "[MPLANE] Expected {pub-key-path, priv-key-path}. Loaded {%s, %s}.\n", ru_session_list->du_key_pair[0], ru_session_list->du_key_pair[1]);

  char **ru_ip_addrs = gpd(fhip, nump, ORAN_CONFIG_RU_IP_ADDR)->strlistptr;
  int num_rus = gpd(fhip, nump, ORAN_CONFIG_RU_IP_ADDR)->numelt;
  char **ru_usernames = gpd(fhip, nump, ORAN_CONFIG_RU_USERNAME)->strlistptr;
  int num_ru_users = gpd(fhip, nump, ORAN_CONFIG_RU_USERNAME)->numelt;
  char **du_mac_addr = gpd(fhip, nump, ORAN_CONFIG_DU_ADDR)->strlistptr;
  int num_dus = gpd(fhip, nump, ORAN_CONFIG_DU_ADDR)->numelt;
  int32_t *vlan_tag = gpd(fhip, nump, ORAN_CONFIG_VLAN_TAG)->iptr;
  int num_vlan_tags = gpd(fhip, nump, ORAN_CONFIG_VLAN_TAG)->numelt;

  AssertError(num_rus == num_ru_users, return false, "[MPLANE] Number of RUs should be equal to the number of users, one for each.\n");
  AssertError(num_dus == num_vlan_tags, return false, "[MPLANE] Number of DU MAC addresses should be equal to the number of VLAN tags.\n");
 
  int num_cu_planes = num_dus / num_rus;

  ru_session_list->num_rus = num_rus;
  ru_session_list->ru_session = calloc(num_rus, sizeof(ru_session_t));
  for (size_t i = 0; i < num_rus; i++) {
    ru_session_t *ru_session = &ru_session_list->ru_session[i];
    ru_session->session = NULL;
    ru_session->ru_ip_add = calloc(strlen(ru_ip_addrs[i]) + 1, sizeof(char));
    memcpy(ru_session->ru_ip_add, ru_ip_addrs[i], strlen(ru_ip_addrs[i]) + 1);
    ru_session->username = calloc(strlen(ru_usernames[i]) + 1, sizeof(char));
    memcpy(ru_session->username, ru_usernames[i], strlen(ru_usernames[i]) + 1);

    // store DU MAC addresses and VLAN tags
    ru_session->ru_mplane_config.num_cu_planes = num_cu_planes;
    ru_session->ru_mplane_config.du_mac_addr = calloc_or_fail(num_cu_planes, sizeof(char*));
    ru_session->ru_mplane_config.vlan_tag = calloc_or_fail(num_cu_planes, sizeof(int32_t));
    for (int j = 0; j < num_cu_planes; j++) {
      const int idx = i*num_cu_planes+j;
      ru_session->ru_mplane_config.du_mac_addr[j] = calloc(1, strlen(du_mac_addr[idx]) + 1);
      memcpy(ru_session->ru_mplane_config.du_mac_addr[j], du_mac_addr[idx], strlen(du_mac_addr[idx]) + 1);
      ru_session->ru_mplane_config.vlan_tag[j] = vlan_tag[idx];
    }

    // get compression parameters from the config file, if any
    paramdef_t rup[] = ORAN_RU_DESC;
    int nru = sizeofArray(rup);
    int comp_type_idx = config_paramidx_fromname(rup, nru, ORAN_RU_COMP_HDR_TYPE);
    AssertError(comp_type_idx >= 0, return false, "[MPLANE] Index for %s config option not found!\n", ORAN_RU_COMP_HDR_TYPE);
    const paramdef_t *comp_type_pd = gpd(rup, nru, ORAN_RU_COMP_HDR_TYPE);
    ru_session->xran_mplane.comp_hdr_type = comp_type_pd->paramflags & PARAMFLAG_PARAMSET ? config_get_processedint(config_get_if(), &rup[comp_type_idx]) : 1; // 0 -> XRAN_COMP_HDR_TYPE_DYNAMIC, 1 -> XRAN_COMP_HDR_TYPE_STATIC
    const paramdef_t *iq_pd = gpd(rup, nru, ORAN_RU_CONFIG_IQWIDTH);
    ru_session->xran_mplane.iq_width = iq_pd->paramflags & PARAMFLAG_PARAMSET ? *iq_pd->u8ptr : 255; // 255 if nothing set via config file
    AssertError(ru_session->xran_mplane.iq_width <= 16 || ru_session->xran_mplane.iq_width == 255, return false, "[MPLANE] IQ bitwidth cannot be higher than 16.\n");
  }

  nc_client_init();
  int keypair_ret = nc_client_ssh_add_keypair(ru_session_list->du_key_pair[0], ru_session_list->du_key_pair[1]);
  AssertError(keypair_ret == 0, return false, "[MPLANE] Unable to add DU ssh key pair.\n");

  // logs for netconf2 and yang libraries
  nc_set_print_clb(lnc2_print_clb); 
  ly_set_log_clb(ly_print_clb, 1);

  return true;
}

static void init_ru_notif(ru_session_t *ru_session, const char* buffer)
{
  char* usage_state = get_ru_xml_node(buffer, "usage-state");
  if (usage_state != NULL && strcmp(usage_state, "busy") == 0) {
    ru_session->ru_notif.rx_carrier_state = BUSY_CARRIER;
    ru_session->ru_notif.tx_carrier_state = BUSY_CARRIER;
    ru_session->ru_notif.config_change = true;
  } else if (usage_state != NULL && strcmp(usage_state, "active") == 0) {
    ru_session->ru_notif.rx_carrier_state = READY_CARRIER;
    ru_session->ru_notif.tx_carrier_state = READY_CARRIER;
    ru_session->ru_notif.config_change = true;
  } else { // "idle" or NULL
    ru_session->ru_notif.rx_carrier_state = DISABLED_CARRIER;
    ru_session->ru_notif.tx_carrier_state = DISABLED_CARRIER;
    ru_session->ru_notif.config_change = false;
  }

  char *oper_state = get_ru_xml_node(buffer, "oper-state");
  ru_session->ru_notif.hardware.oper_state = (str_to_enum_oper(oper_state) != OPER_COUNT) ? str_to_enum_oper(oper_state) : ENABLED_OPER;

  char *admin_state = get_ru_xml_node(buffer, "admin-state");
  ru_session->ru_notif.hardware.admin_state = (str_to_enum_admin(admin_state) != ADMIN_COUNT) ? str_to_enum_admin(admin_state) : UNLOCKED_ADMIN;

  char *avail_state = get_ru_xml_node(buffer, "availability-state");
  ru_session->ru_notif.hardware.avail_state = (str_to_enum_avail(avail_state) != AVAIL_COUNT) ? str_to_enum_avail(avail_state) : NORMAL_AVAIL;

  char *ptp_state = get_ru_xml_node(buffer, "sync-state");
  ru_session->ru_notif.ptp_state = str_to_enum_ptp(ptp_state);
  MP_LOG_I("RU is in \"%s\" sync state.\n", ptp_state);

  free(usage_state);
  free(oper_state);
  free(admin_state);
  free(avail_state);
  free(ptp_state);
}

/* Read the carriers' real state back from the O-RU.

   The Metanoia Cobra reports hardware usage-state "idle" even when its carriers
   are READY, so the state init_ru_notif() derives at connect time is wrong. On
   top of that, a configuration that already matches the running one produces no
   carrier-state-change notification at all, so nothing would ever correct it and
   the readiness gate in transport_init() would wait forever.

   Called after the configuration is committed, once any reconfiguration has had
   time to take the carriers down: if the O-RU is still resetting we store
   DISABLED/BUSY here and the notification-driven gate takes over as before; if
   nothing changed we store READY and the gate passes straight through. */
static bool refresh_carrier_state(ru_session_t *ru_session)
{
  char *answer = NULL;
  bool all_ready = false;
  bool read_ok = true;

  /* The read-back is best-effort: an O-RU that reconfigures itself on our
     commit tears the NETCONF session down while it resets, so this <get> can
     legitimately fail. Treat a failure like carriers that are not ready yet -
     the notification-driven gate in transport_init() then waits for them to
     come back, which is what it did before this read-back existed. Aborting
     here instead would throw away a configuration the O-RU has just accepted. */
  if (get_mplane_filter(ru_session, "/o-ran-uplane-conf:user-plane-configuration", &answer)) {
    for (const char *p = answer; (p = strstr(p, "<state>")) != NULL; p += 7) {
      const char *value = p + 7;
      if (strncmp(value, "READY<", 6) != 0) {
        all_ready = false;
        break;
      }
      all_ready = true;
    }
    free(answer);
  } else {
    read_ok = false;
    MP_LOG_I("Could not read the carrier states back from RU \"%s\" - assuming it is still reconfiguring.\n",
             ru_session->ru_ip_add);
  }

  const carrier_state_e state = all_ready ? READY_CARRIER : DISABLED_CARRIER;
  ru_session->ru_notif.tx_carrier_state = state;
  ru_session->ru_notif.rx_carrier_state = state;
  ru_session->ru_notif.config_change = true;
  MP_LOG_I("Carriers of RU \"%s\" are %s after configuration.\n",
           ru_session->ru_ip_add, all_ready ? "READY" : "not yet READY");

  return read_ok;
}

/* An O-RU that resets itself to apply our configuration drops the NETCONF
   session with it, taking the subscription along: the carrier-state-change
   notifications the readiness gate in transport_init() waits for are then never
   delivered, and the DU waits forever on an O-RU that is in fact back up. Poll
   the carrier states instead, rebuilding the session whenever a read fails. */
#define CARRIER_POLL_PERIOD_S 5
#define CARRIER_POLL_TIMEOUT_S 300

static void reconnect_mplane(ru_session_t *ru_session)
{
  if (ru_session->session != NULL) {
    nc_session_free((struct nc_session *)ru_session->session, NULL);
    ru_session->session = NULL;
  }

  if (!connect_mplane(ru_session))
    return;

  /* the subscription died with the previous session */
  if (!subscribe_mplane(ru_session, "NETCONF", NULL, (void *)&ru_session->ru_notif))
    MP_LOG_I("Could not re-subscribe to notifications from RU \"%s\".\n", ru_session->ru_ip_add);
}

static void wait_for_carriers(ru_session_t *ru_session)
{
  for (int elapsed = 0; elapsed < CARRIER_POLL_TIMEOUT_S; elapsed += CARRIER_POLL_PERIOD_S) {
    if (!refresh_carrier_state(ru_session)) {
      reconnect_mplane(ru_session);
    } else if (ru_session->ru_notif.tx_carrier_state == READY_CARRIER
               && ru_session->ru_notif.rx_carrier_state == READY_CARRIER) {
      return;
    }
    sleep(CARRIER_POLL_PERIOD_S);
  }

  MP_LOG_I("Carriers of RU \"%s\" are still not READY after %d s - leaving it to the notifications.\n",
           ru_session->ru_ip_add, CARRIER_POLL_TIMEOUT_S);
}

bool manage_ru(ru_session_t *ru_session, const openair0_config_t *oai, const size_t num_rus)
{
  bool success = false;

  char *operational_ds = NULL;
  success = get_mplane(ru_session, &operational_ds);
  AssertError(success, return false, "[MPLANE] Unable to continue: could not get RU answer via get_mplane().\n");

  // init RU notifications
  init_ru_notif(ru_session, operational_ds);

  /* 1) as per M-plane spec, RU must be in supervised mode,
        where stream = NULL && filter = "/o-ran-supervision:supervision-notification";
     2) additionally, we want to subscribe to PTP state change,
        where stream = NULL && filter = "/o-ran-sync:synchronization-state-change";
    => since more than one subscription at the time within one session is not possible, we will subscribe to all notifications */
  const char *stream = "NETCONF";
  const char *filter = NULL;
  success = subscribe_mplane(ru_session, stream, filter, (void *)&ru_session->ru_notif);
  AssertError(success, return false, "[MPLANE] Unable to continue: could not get RU answer via subscribe_mplane().\n");

  // when subscribed to the supervision notification, the watchdog timer needs to be updated
  char *watchdog_answer = NULL;
  success = update_timer_mplane(ru_session, &watchdog_answer);
  AssertError(success, return false, "[MPLANE] Unable to update the watchdog timer. RU will do a reset after default supervision timer of (60+10)[s] expires.\n");
  MP_LOG_I("Watchdog timer answer: \n\t%s\n", watchdog_answer);

  // save RU info for xran
  const int max_num_ant = max(oai->tx_num_channels/num_rus, oai->rx_num_channels/num_rus);
  success = get_config_for_xran(operational_ds, max_num_ant, &ru_session->xran_mplane);
  AssertError(success, return false, "[MPLANE] Unable to retrieve required info for xran from RU \"%s\".\n", ru_session->ru_ip_add);

  // save the U-plane info
  success = get_uplane_info(operational_ds, &ru_session->ru_mplane_config);
  AssertError(success, return false, "[MPLANE] Unable to get U-plane info from RU operational datastore.\n");

  // Performance Management
  success = get_pm_object_list(operational_ds, &ru_session->pm_stats);
  AssertError(success, return false, "[MPLANE] Unable to retrieve performance measurement names from RU \"%s\".\n", ru_session->ru_ip_add);

  success = load_yang_models(ru_session, operational_ds);
  AssertError(success, return false, "[MPLANE] Unable to load yang models.\n");

  while (1) {
    sleep(5);
    if (!ru_session->ru_notif.ptp_state && !ru_session->ru_notif.hardware.oper_state && !ru_session->ru_notif.hardware.admin_state && !ru_session->ru_notif.hardware.avail_state) {
      /* get_running_u_plane_config() wipes the O-RU's U-plane configuration before
         we push ours. On the Metanoia Cobra that wipe is a configuration change of
         its own: the O-RU runs its full reset path and comes back activating the
         carriers through the M-plane "active-only" route
         ("AP 0 ORAN ACTIVE bypass due to MPlane enabled!") instead of its own
         "AP 0 ORAN ACTIVE success!" sequence. The AP is then only half activated
         and its DSP stops answering on OpenAMP ~20 s into the traffic, after which
         rumanager starts an AP recovery that fails. Merging straight onto the
         running configuration avoids the intermediate empty state, and leaves an
         already-correct configuration as an empty diff. */
      if (ru_session->xran_mplane.vendor != RU_VENDOR_METANOIA) {
        success = get_running_u_plane_config(ru_session);
        AssertError(success, return false, "[MPLANE] Unable to get running U-plane configuration.\n");
      }

      char *content = NULL;
      success = configure_ru_from_yang(ru_session, oai, num_rus, &content);
      AssertError(success, return false, "[MPLANE] Unable to create content for <edit-config> RPC for start-up procedure.\n");

      success = edit_val_commmit_rpc(ru_session, content, NC_RPC_EDIT_DFLTOP_MERGE);
      AssertError(success, return false, "[MPLANE] Unable to continue.\n");
      free(content);

      /* give a reconfiguration, if the commit triggered one, the time to take the
         carriers down before sampling their state */
      sleep(10);
      wait_for_carriers(ru_session);
      break;
    }
  }

  free(operational_ds);
  free(watchdog_answer);

  return true;
}

bool pm_conf(ru_session_t *ru_session, const char *active)
{
  char *content = get_pm_content(ru_session, active);

  bool success = edit_val_commmit_rpc(ru_session, content, NC_RPC_EDIT_DFLTOP_MERGE);
  AssertError(success, return false, "[MPLANE] Cannot continue.\n");

  free(content);

  return true;
}
