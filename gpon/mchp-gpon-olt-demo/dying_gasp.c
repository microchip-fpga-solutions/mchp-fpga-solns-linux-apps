/* SPDX-License-Identifier: MIT */
/*
 * dying_gasp.c - Dying_Gasp queue and worker thread (auto-deactivation).
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/* ================================================================== */
/* Dying Gasp handling                                                 */
/* ================================================================== */
void slot_deactivate(onu_slot_t *slot);
void slot_deactivate_if_onu(onu_slot_t *slot, uint8_t onu_id);

/*
 * The library delivers Dying_Gasp (upstream PLOAM 0x03) on the internal
 * gpon_rx_thread.  slot_teardown() calls API functions that themselves
 * wait on PLOAM / OMCI responses delivered by the SAME thread, so we
 * MUST NOT call slot_teardown() from the callback directly.  Instead we
 * push the onu_id onto a lossy, non-blocking ring and let a dedicated
 * dg_worker thread perform the actual deactivation + slot removal.
 *
 * Design points:
 *   - The ring is bounded (DG_QUEUE_LEN).  The callback never blocks.
 *     Each event also sets slot->dg_pending under g_slots_lock, so a full
 *     ring does not lose it: the worker sweeps every pending slot on each
 *     wake-up, whether or not its queue entry was stored.
 *   - On quit, the main thread sets shutdown + broadcasts the condvar;
 *     the worker drains any pending events and exits, after which main
 *     joins the worker and then runs cli_deactivate_all().  That order
 *     guarantees that no DG teardown runs concurrently with a user- or
 *     quit-driven teardown of the same slot.
 */
#define DG_QUEUE_LEN 16

static struct {
	pthread_mutex_t lock;
	pthread_cond_t  cv;
	uint8_t         onu_ids[DG_QUEUE_LEN];
	int             head;			/* index of oldest entry   */
	int             count;			/* number of valid entries */
	int             shutdown;
	uint32_t        portid;
	pthread_t       tid;
	int             started;
} g_dg;

/* Non-blocking push.  Returns 1 on enqueue, 0 if full / shutdown. */
static int dg_queue_push(uint8_t onu_id)
{
	int ok = 0;

	pthread_mutex_lock(&g_dg.lock);
	if (!g_dg.shutdown && g_dg.count < DG_QUEUE_LEN) {
		int tail = (g_dg.head + g_dg.count) % DG_QUEUE_LEN;
		g_dg.onu_ids[tail] = onu_id;
		g_dg.count++;
		pthread_cond_signal(&g_dg.cv);
		ok = 1;
	}
	pthread_mutex_unlock(&g_dg.lock);
	return ok;
}

/*
 * Dying_Gasp PLOAM 0x03 handler.  Runs on gpon_rx_thread; MUST return
 * fast and MUST NOT call slot_teardown()/driver blocking APIs here.
 */

/* Mark the slot owning onu_id as pending. Non-blocking: g_slots_lock is only
 * held for the scan. */
static void dg_mark_pending(uint8_t onu_id)
{
	int i;

	pthread_mutex_lock(&g_slots_lock);
	for (i = 0; i < g_num_slots; i++) {
		if (g_slots[i].in_use && g_slots[i].onu_id == onu_id) {
			g_slots[i].dg_pending = 1;
			break;
		}
	}
	pthread_mutex_unlock(&g_slots_lock);
}

void dying_gasp_cb(uint8_t onu_id, const uint8_t *frame, uint16_t len)
{
	(void)frame;
	(void)len;

	printf("[dg   ] onu_id=%u : Dying_Gasp received, queueing deactivation\n",
	       (unsigned)onu_id);
	dg_mark_pending(onu_id);
	if (!dg_queue_push(onu_id))
		printf("[dg   ] onu_id=%u : queue full or shutdown, worker will sweep\n",
		       (unsigned)onu_id);
}

/* Tear down every slot flagged as pending. Called by the worker on each
 * wake-up, so a Dying_Gasp that did not fit in the ring is still handled. */
static void dg_sweep_pending(void)
{
	int i;

	for (i = 0; i < g_num_slots; i++) {
		onu_slot_t *slot = &g_slots[i];
		int  pending = 0, active = 0, local_id = 0;
		uint8_t onu_id = 0;

		/* Snapshot everything under g_slots_lock: slot->state and
		 * slot->onu_id are written by the CLI and activation threads
		 * under this lock, so they must not be read after it is
		 * released. */
		pthread_mutex_lock(&g_slots_lock);
		if (slot->in_use && slot->dg_pending) {
			pending  = 1;
			slot->dg_pending = 0;
			onu_id   = slot->onu_id;
			local_id = slot->local_id;
			active   = (slot->state == ONU_SLOT_ACTIVE ||
				    slot->state == ONU_SLOT_ACTIVE_PLOAM_ONLY);
		}
		pthread_mutex_unlock(&g_slots_lock);

		if (!pending)
			continue;
		if (!active) {
			/* Flag cleared without a teardown: report it so the event
			 * is not lost silently. */
			printf("[dg   ] slot %d : Dying_Gasp for onu_id=%u ignored, slot not active\n",
			       local_id, (unsigned)onu_id);
			continue;
		}
		printf("[dg   ] slot %d : auto-deactivating on Dying_Gasp (onu_id=%u, swept)\n",
		       local_id, (unsigned)onu_id);
		/* slot_deactivate_if_onu() re-checks ownership and state under
		 * g_teardown_mu and g_slots_lock, so a slot freed or reused
		 * since the snapshot is not torn down. */
		slot_deactivate_if_onu(slot, onu_id);
	}
}

/*
 * Worker thread: dequeue onu_ids and deactivate the matching slot.
 * On shutdown, drains any remaining events before returning.
 */
static void *dg_worker(void *arg)
{
	(void)arg;

	for (;;) {
		uint8_t onu_id;
		onu_slot_t *slot = NULL;
		int i;

		pthread_mutex_lock(&g_dg.lock);
		while (!g_dg.count && !g_dg.shutdown)
			pthread_cond_wait(&g_dg.cv, &g_dg.lock);
		if (!g_dg.count && g_dg.shutdown) {
			pthread_mutex_unlock(&g_dg.lock);
			dg_sweep_pending();	/* catch any flag set after the last wake */
			break;
		}
		onu_id = g_dg.onu_ids[g_dg.head];
		g_dg.head = (g_dg.head + 1) % DG_QUEUE_LEN;
		g_dg.count--;
		pthread_mutex_unlock(&g_dg.lock);

		/* Sweep first: this also covers events whose ring entry was
		 * dropped because the ring was full. */
		dg_sweep_pending();

		/* Find slot owning this onu_id (may already be freed by a
		 * concurrent CLI deactivate; harmless if so). */
		pthread_mutex_lock(&g_slots_lock);
		for (i = 0; i < g_num_slots; i++) {
			if (g_slots[i].in_use &&
			    g_slots[i].onu_id == onu_id) {
				slot = &g_slots[i];
				break;
			}
		}
		pthread_mutex_unlock(&g_slots_lock);

		if (!slot) {
			printf("[dg   ] onu_id=%u : no active slot, ignoring\n",
			       (unsigned)onu_id);
			continue;
		}

		/* Only tear down slots that are fully ACTIVE.  During the
		 * activation pipeline the ploam/omci threads still own the
		 * slot; the dying_gasp cb is only registered on success, so
		 * this check is belt-and-braces. */
		if (slot->state != ONU_SLOT_ACTIVE &&
		    slot->state != ONU_SLOT_ACTIVE_PLOAM_ONLY) {
			printf("[dg   ] slot %d : state=%s, deferring to normal teardown\n",
			       slot->local_id,
			       slot_state_name(slot->state));
			continue;
		}

		printf("[dg   ] slot %d : auto-deactivating on Dying_Gasp (onu_id=%u)\n",
		       slot->local_id, (unsigned)onu_id);
		slot_deactivate_if_onu(slot, onu_id);
	}
	return NULL;
}

void dg_start(uint32_t portid)
{
	pthread_mutex_init(&g_dg.lock, NULL);
	pthread_cond_init(&g_dg.cv,    NULL);
	g_dg.head     = 0;
	g_dg.count    = 0;
	g_dg.shutdown = 0;
	g_dg.portid   = portid;
	if (pthread_create(&g_dg.tid, NULL, dg_worker, NULL) != 0) {
		printf("[dg   ] failed to start worker thread\n");
		g_dg.started = 0;
		pthread_mutex_destroy(&g_dg.lock);
		pthread_cond_destroy(&g_dg.cv);
		return;
	}
	g_dg.started = 1;
	printf("[dg   ] worker thread started\n");
}

/*
 * Stop the worker thread. The lock and condvar stay initialised: the DG
 * callback can still run on gpon_rx_thread until the slots are
 * deactivated and their callbacks unregistered, and it locks g_dg.lock.
 * dg_destroy() must be called after that point.
 */
void dg_stop(void)
{
	if (!g_dg.started)
		return;
	pthread_mutex_lock(&g_dg.lock);
	g_dg.shutdown = 1;
	pthread_cond_broadcast(&g_dg.cv);
	pthread_mutex_unlock(&g_dg.lock);
	pthread_join(g_dg.tid, NULL);
	g_dg.started = 0;
	printf("[dg   ] worker thread stopped\n");
}

/* Destroy the lock and condvar. Call only after dg_stop() and after no
 * dying-gasp callback can run (all slots deactivated and unregistered). */
void dg_destroy(void)
{
	pthread_mutex_destroy(&g_dg.lock);
	pthread_cond_destroy(&g_dg.cv);
}
