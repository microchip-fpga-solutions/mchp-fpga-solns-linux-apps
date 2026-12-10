/* SPDX-License-Identifier: MIT */
/*
 * dba_profile.c - per-ONU mgmt and datapath DBA profile helpers.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/* Not declared in microchip-gponoltmac-api.h but defined in microchip-gponoltmac-ploam.c:
 * updates an existing DBA profile's parameters in place and pushes the new
 * bandwidth values into every DBA table row currently bound to the profile.
 */
extern int mchp_gpon_olt_modify_dba_profile(uint32_t portid, uint8_t type,
					    int dba_profile_id, uint32_t fbw,
					    uint32_t abw, uint32_t maxbw,
					    uint32_t cbs, uint32_t ebs);

/* ------------------------------------------------------------------ */
/* Per-slot DBA profile helpers (definitions).                         */
/* Each ONU gets its own mgmt / datapath profile with a unique name    */
/* like "mgmt_1" or "datapath_2".                                      */
/* ------------------------------------------------------------------ */
/*
 * Common create+assign helper.  Every step is checked and recorded
 * separately:
 *   *created  = 1 only if create_dba_profile() succeeded
 *               (so teardown never deletes profile id 0 / someone else's
 *               profile after a failed create);
 *   *assigned = 1 only if assign_dba_profile() succeeded
 *               (so teardown never calls remove on an unbound alloc-id).
 * If the assign fails, the freshly created profile is deleted right away.
 * Returns 0 on success, -1 on failure.
 */
static int dba_profile_create_assign(onu_slot_t *slot, const char *kind,
				     uint32_t fbw, uint16_t allocid,
				     int *profile_id, int *created,
				     int *assigned)
{
	char name[32];
	int  id = -1;
	int  ret;

	snprintf(name, sizeof(name), "%s_%d", kind, slot->local_id);
	ret = mchp_gpon_olt_create_dba_profile(slot->portid, 1, fbw, 0, 0, 0, 0,
					       name, &id);
	if (ret != MCHP_GPON_SUCCESS || id < 0) {
		printf("[dba  ] slot %d : create %s profile '%s' FAILED (ret=0x%x)\n",
		       slot->local_id, kind, name, (unsigned)ret);
		return -1;
	}
	*profile_id = id;
	*created    = 1;
	printf("[dba  ] slot %d : %s profile '%s' created id=%d\n",
	       slot->local_id, kind, name, id);

	ret = mchp_gpon_olt_assign_dba_profile(slot->portid, allocid, id);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[dba  ] slot %d : assign %s profile id=%d to alloc_id %u FAILED (ret=0x%x)\n",
		       slot->local_id, kind, id, allocid, (unsigned)ret);
		mchp_gpon_olt_delete_dba_profile(slot->portid, id);
		*created    = 0;
		*profile_id = 0;
		return -1;
	}
	*assigned = 1;
	return 0;
}

/* Undo dba_profile_create_assign().  Must run while the alloc-id is still
 * mapped in the driver (i.e. BEFORE deassign_allocid / deactivate_onu),
 * because both of those wipe the ao_map entry and remove_dba_profile()
 * then refuses to run, leaving a stale DBA table row behind.
 */
static void dba_profile_remove_delete(onu_slot_t *slot, const char *kind,
				      uint16_t allocid, int *profile_id,
				      int *created, int *assigned)
{
	int ret;
	int unbound = 1;	/* profile no longer bound to the alloc-id */

	if (*assigned) {
		ret = mchp_gpon_olt_remove_dba_profile(slot->portid, allocid);
		/* NOT_FOUND / NOT_MAPPED mean nothing is bound any more. Any other
		 * failure leaves the binding in place, so delete would fail with
		 * DBA_PROFILE_IN_USE. */
		if (ret != MCHP_GPON_SUCCESS &&
		    ret != MCHP_GPON_DBA_PROFILE_NOT_FOUND &&
		    ret != MCHP_GPON_ALLOC_ID_NOT_MAPPED) {
			unbound = 0;
			printf("[dba  ] slot %d : remove %s profile from alloc_id %u failed (ret=0x%x), profile id=%d kept\n",
			       slot->local_id, kind, allocid, (unsigned)ret, *profile_id);
		}
		if (unbound)
			*assigned = 0;
	}
	/* Delete only when unbound, so the profile ID is not dropped while the
	 * driver still holds it. */
	if (*created && unbound) {
		ret = mchp_gpon_olt_delete_dba_profile(slot->portid,
						       *profile_id);
		if (ret != MCHP_GPON_SUCCESS)
			printf("[dba  ] slot %d : delete %s profile id=%d failed (ret=0x%x)\n",
			       slot->local_id, kind, *profile_id, (unsigned)ret);
		else
			printf("[dba  ] slot %d : %s profile id=%d deleted\n",
			       slot->local_id, kind, *profile_id);
		*created    = 0;
		*profile_id = 0;
	}
}

/* mgmt path: the default alloc-id equals the onu-id. */
int mchp_gpon_dba_mgmt_enable_slot(onu_slot_t *slot)
{
	return dba_profile_create_assign(slot, "mgmt", MGMT_BW, slot->onu_id,
					 &slot->mgmt_dba_profile_id,
					 &slot->mgmt_dba_created,
					 &slot->mgmt_dba_assigned);
}

void mchp_gpon_dba_mgmt_disable_slot(onu_slot_t *slot)
{
	dba_profile_remove_delete(slot, "mgmt", slot->onu_id,
				  &slot->mgmt_dba_profile_id,
				  &slot->mgmt_dba_created,
				  &slot->mgmt_dba_assigned);
}

int dba_datapath_bind(onu_slot_t *slot)
{
	int ret = dba_profile_create_assign(slot, "datapath",
					    DATAPATH_DEFAULT_FBW_BPS,
					    slot->datapath_alloc_id,
					    &slot->datapath_dba_profile_id,
					    &slot->datapath_dba_created,
					    &slot->datapath_dba_assigned);
	if (ret == 0)
		slot->datapath_fbw = DATAPATH_DEFAULT_FBW_BPS;
	return ret;
}

/* Modify an existing datapath DBA profile's fixed bandwidth. The driver
 * pushes the new value into every DBA table row that is bound to the
 * profile, so the change takes effect on the next DBA cycle.
 * fbw is expressed in bytes/sec.
 * Returns 0 on success, -1 on failure.
 */
int dba_datapath_modify_fbw(onu_slot_t *slot, uint32_t fbw_bytes_per_sec)
{
	int ret;

	if (!slot->datapath_dba_created) {
		printf("[dba  ] slot %d : datapath profile not created, cannot modify\n",
		       slot->local_id);
		return -1;
	}

	ret = mchp_gpon_olt_modify_dba_profile(slot->portid, 1,
					       slot->datapath_dba_profile_id,
					       fbw_bytes_per_sec, 0, 0, 0, 0);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[dba  ] slot %d : modify datapath profile id=%d fbw=%u FAILED (ret=0x%x)\n",
		       slot->local_id, slot->datapath_dba_profile_id,
		       fbw_bytes_per_sec, (unsigned)ret);
		return -1;
	}
	slot->datapath_fbw = fbw_bytes_per_sec;
	printf("[dba  ] slot %d : datapath profile id=%d fbw updated to %u bytes/s (%u bps)\n",
	       slot->local_id, slot->datapath_dba_profile_id,
	       fbw_bytes_per_sec, fbw_bytes_per_sec * 8u);
	return 0;
}

/* Bandwidth write by local id. The slot is re-found under g_teardown_mu and
 * must still hold onu_id, so a reused slot is never modified. */
int slot_set_datapath_fbw(int local_id, uint8_t onu_id, uint32_t fbw_bytes_per_sec)
{
	onu_slot_t *slot;
	int ret = -1;

	if (local_id < 1 || local_id > g_num_slots)
		return -1;

	pthread_mutex_lock(&g_teardown_mu);
	slot = &g_slots[local_id - 1];
	pthread_mutex_lock(&g_slots_lock);
	if (slot->in_use && slot->onu_id == onu_id &&
	    (slot->state == ONU_SLOT_ACTIVE || slot->state == ONU_SLOT_ACTIVE_PLOAM_ONLY))
		ret = 0;
	pthread_mutex_unlock(&g_slots_lock);
	if (ret == 0)
		ret = dba_datapath_modify_fbw(slot, fbw_bytes_per_sec);
	pthread_mutex_unlock(&g_teardown_mu);
	return ret;
}

void dba_datapath_unbind(onu_slot_t *slot)
{
	dba_profile_remove_delete(slot, "datapath", slot->datapath_alloc_id,
				  &slot->datapath_dba_profile_id,
				  &slot->datapath_dba_created,
				  &slot->datapath_dba_assigned);
}
