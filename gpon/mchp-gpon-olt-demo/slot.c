/* SPDX-License-Identifier: MIT */
/*
 * slot.c - ONU slot table, mailboxes and pool-ID ownership.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

void mbox_init(mbox_t *m)
{
	pthread_mutex_init(&m->lock, NULL);
	pthread_cond_init(&m->cv_not_empty, NULL);
	pthread_cond_init(&m->cv_not_full, NULL);
	m->has_msg = 0;
	memset(&m->msg, 0, sizeof(m->msg));
}

void mbox_destroy(mbox_t *m)
{
	pthread_mutex_destroy(&m->lock);
	pthread_cond_destroy(&m->cv_not_empty);
	pthread_cond_destroy(&m->cv_not_full);
}

void mbox_post(mbox_t *m, const mbox_msg_t *msg)
{
	pthread_mutex_lock(&m->lock);
	while (m->has_msg)
		pthread_cond_wait(&m->cv_not_full, &m->lock);
	m->msg = *msg;
	m->has_msg = 1;
	pthread_cond_signal(&m->cv_not_empty);
	pthread_mutex_unlock(&m->lock);
}

void mbox_recv(mbox_t *m, mbox_msg_t *out)
{
	pthread_mutex_lock(&m->lock);
	while (!m->has_msg)
		pthread_cond_wait(&m->cv_not_empty, &m->lock);
	*out = m->msg;
	m->has_msg = 0;
	pthread_cond_signal(&m->cv_not_full);
	pthread_mutex_unlock(&m->lock);
}

const char *slot_state_name(onu_slot_state_t s)
{
	switch (s) {
	case ONU_SLOT_FREE:		return "FREE";
	case ONU_SLOT_ACTIVATING:	return "ACTIVATING";
	case ONU_SLOT_OMCI_RUNNING:	return "OMCI_RUNNING";
	case ONU_SLOT_ACTIVE:		return "ACTIVE(OMCI)";
	case ONU_SLOT_ACTIVE_PLOAM_ONLY:	return "ACTIVE(PLOAM ONLY)";
	case ONU_SLOT_FAILED:		return "FAILED";
	default:			return "?";
	}
}

onu_slot_t g_slots[MAX_ONUS];
pthread_mutex_t g_slots_lock = PTHREAD_MUTEX_INITIALIZER;
/* Serialises slot teardown between the CLI and the Dying_Gasp worker. */
pthread_mutex_t g_teardown_mu = PTHREAD_MUTEX_INITIALIZER;

slot_id_ownership_t g_slot_ids[MAX_ONUS];

static int slot_reserve_ids(onu_slot_t *s)
{
	slot_id_ownership_t *o = &g_slot_ids[s->local_id - 1];

	if (!o->alloc_id) {
		/* reserve_* returns MCHP_GPON_SUCCESS on success, otherwise
		 * the MCHP_GPON_* error code. */
		if (mchp_gpon_olt_reserve_allocid(s->portid,
						  s->datapath_alloc_id) != MCHP_GPON_SUCCESS) {
			printf("[pool ] slot %d : failed to reserve alloc_id %u\n",
			       s->local_id, s->datapath_alloc_id);
			return -1;
		}
		o->alloc_id = 1;
	}

	if (!o->dp_gem_id) {
		if (mchp_gpon_olt_reserve_gem_port_id(s->portid,
					s->datapath_gem_port_id) != MCHP_GPON_SUCCESS) {
			printf("[pool ] slot %d : failed to reserve datapath gem_id %u\n",
			       s->local_id, s->datapath_gem_port_id);
			return -1;
		}
		o->dp_gem_id = 1;
	}

	if (!o->omci_gem_id) {
		if (mchp_gpon_olt_reserve_gem_port_id(s->portid,
					s->omci_gem_port_id) != MCHP_GPON_SUCCESS) {
			printf("[pool ] slot %d : failed to reserve OMCI gem_id %u\n",
			       s->local_id, s->omci_gem_port_id);
			return -1;
		}
		o->omci_gem_id = 1;
	}
	return 0;
}

/* Allocate the LOWEST-index free slot and reserve all of its pool IDs.
 * The lowest free index is always the one used: if its IDs can't be
 * obtained, the discover fails.  It does NOT fall through to a higher
 * index.
 * Returns NULL if no slot is free or the IDs could not be reserved.
 */
onu_slot_t *slot_alloc(uint32_t portid)
{
	int i;
	onu_slot_t *s = NULL;

	pthread_mutex_lock(&g_slots_lock);
	for (i = 0; i < g_num_slots; i++) {
		if (g_slot_ids[i].quarantined) {
			printf("[main ] slot index %d is quarantined (restart the app to reuse it)\n",
			       i + 1);
			continue;
		}
		if (!g_slots[i].in_use)
			break;
	}

	if (i == g_num_slots) {
		printf("[main ] No free ONU slot (max %d).\n", g_num_slots);
		goto out;
	}

	s = &g_slots[i];
	memset(s, 0, sizeof(*s));
	s->local_id		= i + 1;
	s->portid		= portid;
	s->datapath_alloc_id	= SLOT_DP_ALLOC_ID(i);
	s->datapath_gem_port_id	= SLOT_DP_GEM_ID(i);
	s->omci_gem_port_id	= SLOT_OMCI_GEM_ID(i);

	if (slot_reserve_ids(s) != 0) {
		printf("[main ] slot %d : pool IDs unavailable, discover aborted\n",
		       i + 1);
		memset(s, 0, sizeof(*s));
		s = NULL;
		goto out;
	}

	s->in_use = 1;
	s->state  = ONU_SLOT_ACTIVATING;
out:
	pthread_mutex_unlock(&g_slots_lock);
	return s;
}

/* Reset slot to unused state.  Caller must have already stopped any
 * associated threads and torn down PLOAM/OMCI resources (slot_teardown).
 */
void slot_free(onu_slot_t *s)
{
	if (s->mib_mem) {
		mchp_gpon_olt_omci_mib_storage_set(s->portid, s->onu_id, NULL, 0);
		free(s->mib_mem);
		s->mib_mem = NULL;
	}
	pthread_mutex_lock(&g_slots_lock);
	memset(s, 0, sizeof(*s));
	pthread_mutex_unlock(&g_slots_lock);
}

/* Return 1-based local id if any slot is active, else -1 */
int find_slot_by_local_id(int local_id, onu_slot_t **out)
{
	if (local_id < 1 || local_id > g_num_slots)
		return -1;
	pthread_mutex_lock(&g_slots_lock);
	if (!g_slots[local_id - 1].in_use) {
		pthread_mutex_unlock(&g_slots_lock);
		return -1;
	}
	*out = &g_slots[local_id - 1];
	pthread_mutex_unlock(&g_slots_lock);
	return 0;
}

int slot_snapshot(int local_id, slot_snapshot_t *out)
{
	onu_slot_t *s;

	if (local_id < 1 || local_id > g_num_slots)
		return -1;
	pthread_mutex_lock(&g_slots_lock);
	s = &g_slots[local_id - 1];
	if (!s->in_use) {
		pthread_mutex_unlock(&g_slots_lock);
		return -1;
	}
	out->local_id             = s->local_id;
	out->portid               = s->portid;
	out->onu_id               = s->onu_id;
	out->state                = s->state;
	out->datapath_dba_created = s->datapath_dba_created;
	out->datapath_dba_profile_id = s->datapath_dba_profile_id;
	out->datapath_fbw         = s->datapath_fbw;
	pthread_mutex_unlock(&g_slots_lock);
	return 0;
}
