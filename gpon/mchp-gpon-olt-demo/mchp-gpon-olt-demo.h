/* SPDX-License-Identifier: MIT */
/*
 * mchp-gpon-olt-demo.h
 *
 * Shared types, constants and prototypes of the multi-ONU GPON demo.
 * See mchp-gpon-olt-demo.c for the architecture overview.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#ifndef MCHP_GPON_OLT_DEMO_H
#define MCHP_GPON_OLT_DEMO_H

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <unistd.h>
#include <pthread.h>
#include <errno.h>
#include <signal.h>
#include <fcntl.h>
#include <ctype.h>
#include <linux/types.h>
#include "microchip-gponoltmac-api.h"
#include "microchip-gponoltmac-omci_msg.h"
#include "microchip-gponoltmac-omci_attr_table.h"
#include "microchip-gponoltmac-omci_classid_names.h"
#include "microchip-gponoltmac-omci_table_rows.h"
#include <stdbool.h>

/*
 * Single "discover" command. After the MIB reset and the settle wait, the
 * ONU equipment ID (ONU2-G attr 1) selects the OMCI path:
 *   any ID in KNOWN_ONU_EQUIPMENT_IDS -> known ONU: fixed veip_config_msgs[]
 *                             frames (discover_known_onu.c)
 *   anything else          -> generic ONU: MIB upload + MIB-driven VEIP
 *                             (discover_generic_onu.c)
 */
#define KNOWN_ONU_EQUIPMENT_IDS { "HSGQ-X410DW", "1K14B" }
#define KNOWN_ONU_EQUIPMENT_COUNT 2
/* Settle time after the MIB reset before the equipment ID is read. */
#define OMCI_SETTLE_AFTER_MIB_RESET_S 7

/* RTD (round-trip delay) to nanoseconds: rtd_ns = (NS_PER_GPON_FRAME * rtd) / GPON_US_BITS_PER_FRAME.
 * GPON line rate is 1.24416 Gbit/s downstream; one 125 us frame carries
 * 155520 bits (19440 bytes), so GPON_US_BITS_PER_FRAME bits take NS_PER_GPON_FRAME ns.
 */
#define NS_PER_GPON_FRAME	125000.0
#define GPON_US_BITS_PER_FRAME	155520

/* Bandwidth limits / defaults (fbw is in bytes/sec, see microchip-gponoltmac-ploam.c). */
/* Default datapath fbw = 819200 bytes/sec ~ 6.5 Mbps. */
#define DATAPATH_DEFAULT_FBW_BPS	819200u
/* Hard cap enforced by the CLI: 100 Mbps per ONU. */
#define DATAPATH_MAX_BW_BITS_PER_SEC	100000000u
/* Default mgmt-path fbw (bytes/sec). Equivalent to 100 baseline OMCI messages per second. */
#define MGMT_BW	5300

#define MAX_ONUS 8               /* array capacity, max --numslots */
#define DEFAULT_NUM_SLOTS 8

/* PLOAM password field is exactly 10 bytes (the library reads 10 bytes). */
#define PLOAM_PASSWORD_LEN 10
#define PLOAM_PASSWORD_DEFAULT "1234567890"
/* Returns 1 if pw is a valid PLOAM password (exactly PLOAM_PASSWORD_LEN chars). */
int ploam_password_valid(const char *pw);

/* ONU-ID range handed to mchp_gpon_olt_port_set_onuid_range(). */
#define ONU_ID_FIRST	0x15
#define ONU_ID_NUM	0x10

/* Mailbox between the ploam, omci and main threads. */
typedef enum {
	MSG_NONE = 0,
	MSG_ONU_ACTIVATED,
	MSG_ONU_ACT_FAILED,
	MSG_OMCI_DONE_OK,
	MSG_OMCI_DONE_FAIL,
	MSG_OMCI_DONE_PLOAM_ONLY,	/* MIB reset failed: keep ONU active on PLOAM */
	MSG_SHUTDOWN,
} mbox_msg_type_t;

typedef struct {
	mbox_msg_type_t type;
	uint32_t	portid;
	uint8_t		onu_id;
	uint16_t	datapath_alloc_id;
	uint16_t	datapath_gem_port_id;
} mbox_msg_t;

typedef struct {
	pthread_mutex_t	lock;
	pthread_cond_t	cv_not_empty;
	pthread_cond_t	cv_not_full;
	int		has_msg;
	mbox_msg_t	msg;
} mbox_t;

typedef enum {
	ONU_SLOT_FREE = 0,
	ONU_SLOT_ACTIVATING,	/* ploam running                      */
	ONU_SLOT_OMCI_RUNNING,	/* ploam ok, omci running             */
	ONU_SLOT_ACTIVE,	/* fully activated, OMCI up           */
	ONU_SLOT_ACTIVE_PLOAM_ONLY,	/* PLOAM active, OMCI not configured  */
	ONU_SLOT_FAILED,	/* something went wrong               */
} onu_slot_state_t;

typedef struct onu_slot_s {
	int		 in_use;
	onu_slot_state_t state;
	int		 local_id;		/* 1..g_num_slots               */
	uint32_t	 portid;
	uint8_t		 onu_id;		/* driver-assigned           */
	char		 serial[8];		/* raw 8-byte serial         */
	int		 have_serial;
	uint16_t	 datapath_alloc_id;
	uint16_t	 datapath_gem_port_id;
	uint16_t	 omci_gem_port_id;
	int		 omci_path_known;	/* 1: OMCI stage used the known-ONU frames */
	int		 ignore_password;	/* 1: discover --ignore-password, skip password verify */
	char		 password[PLOAM_PASSWORD_LEN + 1];	/* password sent in verify (NUL terminated) */

	/* Progress flags.  Each flag is set ONLY after the corresponding
	 * driver call has succeeded, and slot_teardown() undoes exactly the
	 * steps whose flag is set (in reverse order).  This makes the same
	 * teardown path correct for user deactivation, for a failure at
	 * any point of the PLOAM / OMCI pipeline, and for quit.
	 */
	int		 onu_id_acquired;	/* get_available_onuid() ok   */
	int		 omci_gem_configured;	/* set_omci_gem_port_id() ok  */
	int		 alloc_assigned;	/* assign_allocid() ok        */
	int		 dp_gem_assigned;	/* assign_gem_port_id() ok    */
	int		 dg_cb_registered;	/* dying_gasp cb registered   */
	int		 dg_pending;		/* Dying_Gasp seen, teardown not yet run (set by RX thread) */
	int		 omci_alarm_cb_registered;	/* OMCI alarm cb registered */
	int		 omci_avc_cb_registered;	/* OMCI AVC cb registered   */

	/* Per-ONU DBA profiles.  Each slot owns its own mgmt & datapath
	 * profile with a unique name so the driver never sees two profiles
	 * with the same name and there is no cross-ONU ownership.
	 * "created" and "assigned" are tracked separately so a failed
	 * assign still deletes the profile, and a failed create never
	 * deletes / unbinds a profile id that belongs to someone else.
	 */
	int		 mgmt_dba_profile_id;
	int		 mgmt_dba_created;
	int		 mgmt_dba_assigned;
	int		 datapath_dba_profile_id;
	int		 datapath_dba_created;
	int		 datapath_dba_assigned;
	uint32_t	 datapath_fbw;		/* bytes/sec, 0 if unknown    */
	pthread_t	 ploam_tid;
	pthread_t	 omci_tid;
	mbox_t		 mbox_ploam_to_omci;
	mbox_t		 mbox_omci_to_main;
	uint8_t		 *mib_mem;		/* application memory for this ONU's MIB, NULL until first use */
} onu_slot_t;

/* Fixed per-index IDs (index is 0-based, local_id = index + 1). */
#define SLOT_DP_ALLOC_ID(idx)	((uint16_t)(400 + (idx) + 1))	/* 401..408 */
#define SLOT_DP_GEM_ID(idx)	((uint16_t)((idx) + 1 + 1))	/* 2..9     */
#define SLOT_OMCI_GEM_ID(idx)	((uint16_t)(123 + (idx) + 1))	/* 124..131 */

typedef struct {
	int alloc_id;		/* SLOT_DP_ALLOC_ID(idx) pool bit held  */
	int dp_gem_id;		/* SLOT_DP_GEM_ID(idx) pool bit held    */
	int omci_gem_id;	/* SLOT_OMCI_GEM_ID(idx) pool bit held  */
	int quarantined;	/* a deassign failed after retries: index is not reused */
} slot_id_ownership_t;

/* ---- Globals (defined in the file named in each comment) ---- */
extern int g_num_slots;                           /* mchp-gpon-olt-demo.c */
extern onu_slot_t g_slots[MAX_ONUS];              /* slot.c */
extern pthread_mutex_t g_slots_lock;              /* slot.c */
extern pthread_mutex_t g_teardown_mu;             /* slot.c */
extern slot_id_ownership_t g_slot_ids[MAX_ONUS];  /* slot.c */

/* ---- slot.c ---- */
void mbox_init(mbox_t *m);
void mbox_destroy(mbox_t *m);
void mbox_post(mbox_t *m, const mbox_msg_t *msg);
void mbox_recv(mbox_t *m, mbox_msg_t *out);
const char *slot_state_name(onu_slot_state_t s);
onu_slot_t *slot_alloc(uint32_t portid);
void slot_free(onu_slot_t *s);
int find_slot_by_local_id(int local_id, onu_slot_t **out);

/* Copy of the fields a command needs, taken under g_slots_lock. Commands read
 * from this copy, never from a slot pointer that may be freed or reused. */
typedef struct {
	int		 local_id;
	uint32_t	 portid;
	uint8_t		 onu_id;
	onu_slot_state_t state;
	int		 datapath_dba_created;
	int		 datapath_dba_profile_id;
	uint32_t	 datapath_fbw;
} slot_snapshot_t;

/* Copy the slot with this local id. Returns 0 on success, -1 if no ONU is
 * active in that slot. */
int slot_snapshot(int local_id, slot_snapshot_t *out);
/* Set the datapath fixed bandwidth of the ONU with onu_id in local slot
 * local_id, if it still owns that slot. Returns 0 on success. */
int slot_set_datapath_fbw(int local_id, uint8_t onu_id, uint32_t fbw_bytes_per_sec);

/* ---- dying_gasp.c ---- */
void dg_start(uint32_t portid);
void dg_stop(void);
void dg_destroy(void);
void dying_gasp_cb(uint8_t onu_id, const uint8_t *frame, uint16_t len);

/* ---- dba_profile.c ---- */
int dba_datapath_bind(onu_slot_t *slot);
void dba_datapath_unbind(onu_slot_t *slot);
int dba_datapath_modify_fbw(onu_slot_t *slot, uint32_t fbw_bytes_per_sec);
int mchp_gpon_dba_mgmt_enable_slot(onu_slot_t *slot);
void mchp_gpon_dba_mgmt_disable_slot(onu_slot_t *slot);

/* ---- onu_activate.c ---- */
int slot_start_pipeline(onu_slot_t *slot);
void slot_join_ploam(onu_slot_t *slot);
int slot_finish_pipeline(onu_slot_t *slot);
void slot_post_activate(onu_slot_t *slot);

/* ---- onu_teardown.c ---- */
void slot_deactivate(onu_slot_t *slot);
void slot_deactivate_if_onu(onu_slot_t *slot, uint8_t onu_id);
/* Deactivate the slot with this local id only if it still belongs to onu_id.
 * Safe to call from commands that hold only a snapshot. */
void slot_deactivate_by_id(int local_id, uint8_t onu_id);

/* ---- discover.c ---- */
void cli_discover(uint32_t portid, int n, int ignore_password, const char *password);

/* ---- discover_known_onu.c ---- */
int discover_known_omci_apply(onu_slot_t *slot, uint32_t portid, uint8_t onu_id,
			      uint16_t datapath_alloc_id, uint16_t datapath_gem_port_id);

/* ---- discover_generic_onu.c ---- */
int discover_generic_omci_apply(onu_slot_t *slot, uint32_t portid, uint8_t onu_id,
				uint16_t datapath_alloc_id, uint16_t datapath_gem_port_id);

/* ---- cli.c ---- */
void cli_loop(uint32_t portid);

/* Set by the SIGINT/SIGTERM handler (mchp-gpon-olt-demo.c). The CLI loop
 * exits when it is set, so main() runs the normal quit sequence. */
extern volatile sig_atomic_t g_quit_requested;
void cli_deactivate_all(void);

/* ---- omci_cmds.c ---- */
int omci_read_equipment_id(uint32_t portid, uint8_t onu_id, char *key, size_t key_len);
int omci_is_known_equipment_id(const char *eqid);
void cli_identity(int local_id);
void cli_omcc(int local_id);
void cli_aes(int local_id);
void cli_stats(int local_id);
void cli_mibupload(int local_id);
void print_onu_map(uint32_t portid);

#endif /* MCHP_GPON_OLT_DEMO_H */
