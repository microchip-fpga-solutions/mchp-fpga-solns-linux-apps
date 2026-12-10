/* SPDX-License-Identifier: MIT */
/*
 * onu_teardown.c - deassign / release / deactivate of one ONU slot.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/*
 * Single teardown path for a slot, used by:
 *   - user "deactivate <n>"
 *   - failure at ANY point of discover (ploam or omci stage, thread
 *     creation, datapath DBA bind)
 *   - "quit" / EOF (cli_deactivate_all)
 *
 * The original driver's deactivate_onu() only disables mgmt recv,
 * unmaps the default alloc-id and releases the onu-id.  It does NOT
 * touch datapath alloc-ids, GEM ports or DBA bindings, so the app tears
 * the hierarchy down explicitly, children first, while the ONU is still
 * in the driver's table (deassign_allocid() looks the ONU up):
 *
 *   1. datapath DBA  : unbind + delete (alloc-id must still be mapped).
 *   2. datapath GEMs : deassign_mapped_gem_ids()  - unmap + release.
 *   3. datapath alloc: deassign_mapped_alloc_ids() - HW recv off, PLOAM
 *                      de-allocate, unmap + release.
 *   4. mgmt DBA      : unbind + delete (default alloc-id still mapped).
 *   5. OMCI GEM      : deassign_omci_gem_id() - OMCI recv off and PLOAM
 *                      deassign, then release the pool bit.
 *   6. deactivate_onu(): PLOAM Deactivate, mgmt recv off, default
 *                      alloc-id unmap, onu-id pool bit.
 *
 * Pool IDs that were reserved but never mapped (activation failed before
 * the assign step) are not touched here; they stay owned by this slot
 * index in g_slot_ids[] and are reused by the next discover on the same
 * index.
 */

/* Deassign/release retry policy for the alloc-id and ONU-ID. The driver call
 * is retried so a transient error does not leave the ID held. If every
 * attempt fails, the index is quarantined (see slot_alloc) instead of being
 * reused. The GEM ports are not covered: see deassign_mapped_gem_ids() and
 * deassign_omci_gem_id(). */
#define TEARDOWN_RETRIES     3
#define TEARDOWN_RETRY_MS    200

static void teardown_retry_wait(void)
{
	usleep(TEARDOWN_RETRY_MS * 1000);
}

/* Deassign the slot's datapath GEM port (child of the datapath
 * alloc-id).  Must run before deassign_mapped_alloc_ids().
 *
 * A failed deassign is not retried and does not quarantine the index: it is
 * logged and teardown continues. The release is skipped in that case (the
 * SDK rejects it while the port is mapped), so the pool bit stays owned by
 * this slot index and the next discover on the same index reuses it. */
static void deassign_mapped_gem_ids(onu_slot_t *slot)
{
	int ret;
	slot_id_ownership_t *o = &g_slot_ids[slot->local_id - 1];

	if (!slot->dp_gem_assigned)
		return;

	printf("[main ] slot %d : deassign datapath gem_id %u (alloc_id %u)\n",
	       slot->local_id, slot->datapath_gem_port_id,
	       slot->datapath_alloc_id);
	ret = mchp_gpon_olt_deassign_gem_port_id(slot->portid,
						 slot->datapath_gem_port_id);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[main ] slot %d : deassign gem_id %u failed (ret=0x%x), continuing\n",
		       slot->local_id, slot->datapath_gem_port_id, (unsigned)ret);
	} else {
		/* unmapped: return the pool bit to the driver */
		ret = mchp_gpon_olt_release_gem_port_id(slot->portid,
							slot->datapath_gem_port_id);
		if (ret != MCHP_GPON_SUCCESS)
			printf("[main ] slot %d : release gem_id %u failed (ret=0x%x)\n",
			       slot->local_id, slot->datapath_gem_port_id, (unsigned)ret);
		else
			o->dp_gem_id = 0;
	}
	slot->dp_gem_assigned = 0;
}

/* Deassign the slot's datapath alloc-id.  Its GEMs and DBA binding must
 * already be gone. */
static void deassign_mapped_alloc_ids(onu_slot_t *slot)
{
	int ret = MCHP_GPON_FAIL;
	int attempt;
	slot_id_ownership_t *o = &g_slot_ids[slot->local_id - 1];

	if (!slot->alloc_assigned)
		return;

	printf("[main ] slot %d : deassign datapath alloc_id %u (onu_id %u)\n",
	       slot->local_id, slot->datapath_alloc_id, slot->onu_id);
	for (attempt = 1; attempt <= TEARDOWN_RETRIES; attempt++) {
		ret = mchp_gpon_olt_deassign_allocid(slot->portid,
						     slot->datapath_alloc_id);
		if (ret == MCHP_GPON_SUCCESS)
			break;
		printf("[main ] slot %d : deassign alloc_id %u attempt %d/%d failed (ret=0x%x)\n",
		       slot->local_id, slot->datapath_alloc_id,
		       attempt, TEARDOWN_RETRIES, (unsigned)ret);
		if (attempt < TEARDOWN_RETRIES)
			teardown_retry_wait();
	}
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[main ] slot %d : deassign alloc_id %u still mapped, index quarantined\n",
		       slot->local_id, slot->datapath_alloc_id);
		o->quarantined = 1;
		return;
	}

	/* unmapped: return the pool bit to the driver */
	ret = mchp_gpon_olt_release_allocid(slot->portid,
					    slot->datapath_alloc_id);
	if (ret != MCHP_GPON_SUCCESS)
		printf("[main ] slot %d : release alloc_id %u failed (ret=0x%x)\n",
		       slot->local_id, slot->datapath_alloc_id, (unsigned)ret);
	else
		o->alloc_id = 0;
	slot->alloc_assigned = 0;
}

/* Stop OMCI receive and deassign the OMCI GEM port (child of the
 * default alloc-id).  Must run before deactivate_onu().
 *
 * If the ONU does not ACK the Configure Port-ID, that is not treated as an
 * error: it is logged, not retried, and the index is not quarantined.
 * deactivate_onu() unmaps the OMCI GEM locally afterwards. The release is
 * skipped in that case, so the pool bit stays owned by this slot index and
 * the next discover on the same index reuses it. */
static void deassign_omci_gem_id(onu_slot_t *slot)
{
	int ret;
	slot_id_ownership_t *o = &g_slot_ids[slot->local_id - 1];

	if (!slot->omci_gem_configured)
		return;

	printf("[main ] slot %d : deassign OMCI gem_id %u (onu_id %u)\n",
	       slot->local_id, slot->omci_gem_port_id, slot->onu_id);
	/* Disables OMCI RX for the GEM and sends the Configure Port-ID
	 * deactivate over PLOAM; the mapping is removed on ACK. */
	ret = mchp_gpon_olt_deassign_omci_gem_port_id(slot->portid, slot->onu_id);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[main ] slot %d : deassign OMCI gem_id %u failed (ret=0x%x), continuing\n",
		       slot->local_id, slot->omci_gem_port_id, (unsigned)ret);
	} else {
		/* unmapped: return the pool bit to the driver */
		ret = mchp_gpon_olt_release_gem_port_id(slot->portid,
							slot->omci_gem_port_id);
		if (ret != MCHP_GPON_SUCCESS)
			printf("[main ] slot %d : release OMCI gem_id %u failed (ret=0x%x)\n",
			       slot->local_id, slot->omci_gem_port_id, (unsigned)ret);
		else
			o->omci_gem_id = 0;
	}
	slot->omci_gem_configured = 0;
}

static void slot_teardown(onu_slot_t *slot)
{
	int ret;
	int attempt;

	/* Disarm the Dying_Gasp callback first so a late PLOAM 0x03
	 * arriving while we are tearing the slot down cannot be enqueued
	 * for a second teardown of the same (soon-to-be-freed) slot.
	 * Any event already sitting in g_dg.onu_ids will be ignored by
	 * dg_worker once the slot's in_use bit is cleared by slot_free(). */
	if (slot->dg_cb_registered) {
		mchp_gpon_olt_unregister_ploam_dying_gasp_cb(slot->portid,
							     slot->onu_id);
		slot->dg_cb_registered = 0;
	}

	if (slot->omci_alarm_cb_registered) {
		mchp_gpon_olt_unregister_omci_alarm_cb(slot->portid, slot->onu_id);
		slot->omci_alarm_cb_registered = 0;
	}
	if (slot->omci_avc_cb_registered) {
		mchp_gpon_olt_unregister_omci_avc_cb(slot->portid, slot->onu_id);
		slot->omci_avc_cb_registered = 0;
	}

	/* 1-3. datapath: DBA, then GEMs, then alloc-id */
	dba_datapath_unbind(slot);
	deassign_mapped_gem_ids(slot);
	deassign_mapped_alloc_ids(slot);

	/* 4. mgmt DBA on the default alloc-id */
	if (slot->mgmt_dba_created || slot->mgmt_dba_assigned) {
		printf("[main ] slot %d : stopping DBA mgmt for onu_id=%u\n",
		       slot->local_id, slot->onu_id);
		mchp_gpon_dba_mgmt_disable_slot(slot);
		/* 1 sec settle time to let the mgmt DBA disable take effect
		 * before releasing the dependent OMCI GEM/alloc-id resources */
		sleep(1);
	}

	/* 5. OMCI GEM on the default alloc-id */
	deassign_omci_gem_id(slot);

	/* 6. the ONU itself */
	if (slot->onu_id_acquired) {
		printf("[main ] slot %d : deactivate onu_id=%u\n",
		       slot->local_id, slot->onu_id);
		ret = mchp_gpon_olt_deactivate_onu(slot->portid, slot->onu_id);
		if (ret != MCHP_GPON_SUCCESS)
			printf("[main ] slot %d : deactivate onu_id %u failed (ret=0x%x)\n",
			       slot->local_id, slot->onu_id, (unsigned)ret);

		/* deactivate_onu() clears only the active bit. The pool bit is
		 * dropped by release_onuid(), which fails with
		 * MCHP_GPON_ONU_ID_STILL_ACTIVE while the ONU is still active.
		 * NOT_RESERVED / NOT_ALLOCATED mean the ID is already free.
		 * Any other failure after the retries leaves the ID held, so the
		 * index is quarantined rather than reused. */
		for (attempt = 1; attempt <= TEARDOWN_RETRIES; attempt++) {
			ret = mchp_gpon_olt_release_onuid(slot->portid, slot->onu_id);
			if (ret == MCHP_GPON_SUCCESS ||
			    ret == MCHP_GPON_ONU_ID_NOT_RESERVED ||
			    ret == MCHP_GPON_ONU_ID_NOT_ALLOCATED)
				break;
			printf("[main ] slot %d : release onu_id %u attempt %d/%d failed (ret=0x%x)\n",
			       slot->local_id, slot->onu_id,
			       attempt, TEARDOWN_RETRIES, (unsigned)ret);
			if (attempt < TEARDOWN_RETRIES)
				teardown_retry_wait();
		}

		if (ret == MCHP_GPON_SUCCESS ||
		    ret == MCHP_GPON_ONU_ID_NOT_RESERVED ||
		    ret == MCHP_GPON_ONU_ID_NOT_ALLOCATED) {
			slot->onu_id_acquired = 0;
		} else {
			printf("[main ] slot %d : onu_id %u still held, index quarantined\n",
			       slot->local_id, slot->onu_id);
			g_slot_ids[slot->local_id - 1].quarantined = 1;
		}
		/* 1 sec settle time after ONU deactivation and ID release
		 * before completing the slot teardown */
		sleep(1);
	}
}

/* Tear down and free a slot.  Caller holds g_teardown_mu. */
static void slot_teardown_and_free_locked(onu_slot_t *slot)
{
	int local_id = slot->local_id;

	printf("[main ] slot %d : deactivating ONU onu_id=%u (state=%s)\n",
	       local_id, slot->onu_id, slot_state_name(slot->state));

	slot_teardown(slot);
	slot_free(slot);
	printf("[main ] slot %d : is now free\n", local_id);
}

/* Deactivate a slot (CLI, failed discover, quit).  A slot that is already
 * free is ignored, so a second caller cannot tear down a freed slot. */
void slot_deactivate(onu_slot_t *slot)
{
	int in_use;

	pthread_mutex_lock(&g_teardown_mu);
	pthread_mutex_lock(&g_slots_lock);
	in_use = slot->in_use;
	pthread_mutex_unlock(&g_slots_lock);
	if (in_use)
		slot_teardown_and_free_locked(slot);
	pthread_mutex_unlock(&g_teardown_mu);
}

/* Dying_Gasp path.  The event was queued for onu_id; the slot may have been
 * torn down, or reused for another ONU, before the worker got to it.  Tear
 * it down only if it still belongs to onu_id and is fully active. */
/* Deactivate by local id, but only if that slot still holds onu_id. The slot
 * is re-found under g_teardown_mu, so a slot freed and reused for another ONU
 * since the caller's snapshot is not torn down. */
void slot_deactivate_by_id(int local_id, uint8_t onu_id)
{
	onu_slot_t *slot;
	int match = 0;

	if (local_id < 1 || local_id > g_num_slots)
		return;

	pthread_mutex_lock(&g_teardown_mu);
	slot = &g_slots[local_id - 1];
	pthread_mutex_lock(&g_slots_lock);
	match = slot->in_use && slot->onu_id == onu_id &&
		(slot->state == ONU_SLOT_ACTIVE ||
		 slot->state == ONU_SLOT_ACTIVE_PLOAM_ONLY);
	pthread_mutex_unlock(&g_slots_lock);
	if (match)
		slot_teardown_and_free_locked(slot);
	else
		printf("[main ] slot %d : onu_id=%u no longer active here, nothing to deactivate\n",
		       local_id, (unsigned)onu_id);
	pthread_mutex_unlock(&g_teardown_mu);
}

void slot_deactivate_if_onu(onu_slot_t *slot, uint8_t onu_id)
{
	int match;

	pthread_mutex_lock(&g_teardown_mu);
	pthread_mutex_lock(&g_slots_lock);
	match = slot->in_use && slot->onu_id == onu_id &&
		(slot->state == ONU_SLOT_ACTIVE ||
		 slot->state == ONU_SLOT_ACTIVE_PLOAM_ONLY);
	pthread_mutex_unlock(&g_slots_lock);
	if (match)
		slot_teardown_and_free_locked(slot);
	else
		printf("[dg   ] onu_id=%u : slot no longer owns this ONU, ignoring\n",
		       (unsigned)onu_id);
	pthread_mutex_unlock(&g_teardown_mu);
}
