/* SPDX-License-Identifier: MIT */
/*
 * onu_activate.c - PLOAM and OMCI threads of one ONU, and the
 * start / join / finish steps of the activation pipeline.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/* OMCI alarm and AVC frames are dropped here; this app does not use them. */
static void omci_alarm_drop_cb(uint8_t onu_id, const uint8_t *frame, uint16_t len)
{
	(void)onu_id;
	(void)frame;
	(void)len;
}

static void omci_avc_drop_cb(uint8_t onu_id, const uint8_t *frame, uint16_t len)
{
	(void)onu_id;
	(void)frame;
	(void)len;
}

static void *ploam_thread(void *arg)
{
	onu_slot_t *slot = (onu_slot_t *)arg;
	uint32_t    portid = slot->portid;
	uint32_t    rtd;
	double	    rtd_ns;
	char	    serialno[16];
	int	    ret;
	uint8_t	    onu_id;
	mbox_msg_t  out;

	printf("[ploam] slot %d : thread started\n", slot->local_id);

	/* onu-id range is now configured once in main() before any alloc-id
	 * range is added; nothing to do here. */

	printf("[ploam] slot %d : setting UOH params\n", slot->local_id);
	ret = mchp_gpon_olt_set_upstream_overhead_params(portid, 0x20,
			0x0, 0x0,
			0xAA, 0xAB5983,
			0x0, 0x0,
			0x0, 0x0,
			0x0);
	if (ret != MCHP_GPON_UOH_SET_SUCCESS) {
		printf("[ploam] slot %d : upstream overhead params FAILED (ret=0x%x)\n",
		       slot->local_id, (unsigned)ret);
		goto fail;
	}

	printf("[ploam] slot %d : setting EBL params\n", slot->local_id);
	ret = mchp_gpon_olt_set_extended_burst_overhead_params(portid,
							       0x28, 0x28);
	if (ret != MCHP_GPON_EBL_SET_SUCCESS) {
		printf("[ploam] slot %d : extended burst overhead FAILED (ret=0x%x)\n",
		       slot->local_id, (unsigned)ret);
		goto fail;
	}

	ret = mchp_gpon_olt_get_discovered_onu(portid, (uint8_t *)serialno);
	if (ret != MCHP_GPON_DISCOVER_ONU_AVAILABLE) {
		printf("[ploam] slot %d : ONU not discovered : %08x\n",
		       slot->local_id, ret);
		goto fail;
	}

	memcpy(slot->serial, serialno, 8);
	slot->have_serial = 1;
	printf("[ploam] slot %d : serial no : %02x %02x %02x %02x %02x %02x %02x %02x\n",
	       slot->local_id,
	       (uint8_t)serialno[0], (uint8_t)serialno[1],
	       (uint8_t)serialno[2], (uint8_t)serialno[3],
	       (uint8_t)serialno[4], (uint8_t)serialno[5],
	       (uint8_t)serialno[6], (uint8_t)serialno[7]);

	/* reserve_available_onuid() picks and reserves an ID inside the range
	 * configured in main() (first_onu_id .. +num_onus). Using the bounded
	 * reserve avoids the leaked pool bit of get_available_onuid() when the
	 * app rejects a result. The range check below is kept as a guard.
	 */
	ret = mchp_gpon_olt_reserve_available_onuid(portid);
	if (ret == MCHP_GPON_ONU_ID_NO_FREE || ret < ONU_ID_FIRST ||
	    ret >= ONU_ID_FIRST + ONU_ID_NUM) {
		printf("[ploam] slot %d : No ONU ID available (ret=0x%x)\n",
		       slot->local_id, (unsigned)ret);
		goto fail;
	}

	onu_id = (uint8_t)ret;
	slot->onu_id = onu_id;
	/* From here on the onu-id pool bit is held and must be released by
	 * mchp_gpon_olt_deactivate_onu() in slot_teardown(). */
	slot->onu_id_acquired = 1;
	printf("[ploam] slot %d : onu id : %d\n", slot->local_id, onu_id);

	ret = mchp_gpon_olt_activate_onu(portid, onu_id, (uint8_t *)serialno);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[ploam] slot %d : activate onu_id %u failed (ret=0x%x)\n",
		       slot->local_id, onu_id, (unsigned)ret);
		goto fail;
	}
	/* 100 ms would be sufficient time for ONU to get ready for Ranging
	 * activity after ONU ID assignment */
	usleep(100000);

	ret = mchp_gpon_olt_perform_ranging(portid, onu_id);
	if (ret != MCHP_GPON_RANGING_RESPONSE_SUCCESS) {
		printf("[ploam] slot %d : Ranging failed for ONU\n",
		       slot->local_id);
		goto fail;
	}

	ret = mchp_gpon_olt_get_rtd(portid, onu_id, &rtd);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[ploam] slot %d : get_rtd failed (ret=0x%x)\n",
		       slot->local_id, (unsigned)ret);
		goto fail;
	}
	rtd_ns = (NS_PER_GPON_FRAME * rtd) / GPON_US_BITS_PER_FRAME;
	printf("[ploam] slot %d : rtd : %u bits and %lf ns\n",
	       slot->local_id, rtd, rtd_ns);

	printf("[ploam] slot %d : ONU in operation state\n", slot->local_id);

	/* 100 ms settle time for ONU to stabilize in Operation state before
	 * enabling the management DBA profile */
	usleep(100000);
	if (mchp_gpon_dba_mgmt_enable_slot(slot) != 0) {
		printf("[ploam] slot %d : mgmt DBA setup failed\n",
		       slot->local_id);
		goto fail;
	}
	/* 1 sec delay to allow the mgmt DBA profile to take effect before
	 * proceeding with password verification */
	sleep(1);

	/* Password verify. A mismatch or timeout stops activation unless the
	 * user skipped the check with "discover ... --ignore-password".
	 * "--password=<10 chars>" replaces the default password. The two
	 * options are mutually exclusive. */
	if (slot->ignore_password) {
		printf("[ploam] slot %d : password verify skipped (--ignore-password)\n",
		       slot->local_id);
	} else {
		ret = mchp_gpon_olt_verify_password(portid, onu_id, (uint8_t *)slot->password);
		if (ret != MCHP_GPON_PASSWORD_VERIFY_SUCCESS) {
			printf("[ploam] slot %d : Password verification failed : %08x\n",
			       slot->local_id, (unsigned)ret);
			goto fail;
		}
		printf("[ploam] slot %d : Password verified\n", slot->local_id);
	}


	printf("[ploam] slot %d : Assigning OMCI GEM Port ID = %u\n",
	       slot->local_id, slot->omci_gem_port_id);
	/* The OMCI GEM port-ID pool bit is owned by this slot index
	 * (slot_reserve_ids).  Once mapped here, slot_teardown() deassigns
	 * it explicitly; if this fails it stays owned and is reused. */
	ret = mchp_gpon_olt_assign_omci_gem_port_id(portid, onu_id,
						 slot->omci_gem_port_id);
	if (ret != MCHP_GPON_SUCCESS) {
		printf("[ploam] slot %d : Failed to get ack for set OMCI gem port id (ret=0x%x)\n",
		       slot->local_id, (unsigned)ret);
		goto fail;
	}
	slot->omci_gem_configured = 1;

	/* OMCI requests (MIB upload, AES, ...) get no response until the
	 * driver passes OMCI RX frames to userspace. */
	ret = mchp_gpon_olt_omci_recv_enable(portid, onu_id, 1);
	if (ret != MCHP_GPON_OMCI_SUCCESS) {
		printf("[ploam] slot %d : Failed to enable OMCI recv (ret=0x%x)\n",
		       slot->local_id, (unsigned)ret);
		goto fail;
	}

	/* Success – notify omci thread */
	memset(&out, 0, sizeof(out));
	out.type		 = MSG_ONU_ACTIVATED;
	out.portid		 = portid;
	out.onu_id		 = onu_id;
	out.datapath_alloc_id	 = slot->datapath_alloc_id;
	out.datapath_gem_port_id = slot->datapath_gem_port_id;
	mbox_post(&slot->mbox_ploam_to_omci, &out);

	printf("[ploam] slot %d : activation complete, notified omci thread\n",
	       slot->local_id);
	return NULL;

fail:
	memset(&out, 0, sizeof(out));
	out.type   = MSG_ONU_ACT_FAILED;
	out.portid = portid;
	mbox_post(&slot->mbox_ploam_to_omci, &out);
	printf("[ploam] slot %d : activation failed, notified omci thread\n",
	       slot->local_id);
	return NULL;
}

static void *omci_thread(void *arg)
{
	onu_slot_t *slot = (onu_slot_t *)arg;
	mbox_msg_t  in, out;
	int	    ret;
	int	    mib_retry_count;
	int	    mib_reset_failed = 0;
	uint32_t    portid;
	uint8_t	    onu_id;
	uint16_t    datapath_alloc_id;
	uint16_t    datapath_gem_port_id;

	printf("[omci ] slot %d : thread started, waiting for ploam activation ...\n",
	       slot->local_id);

	mbox_recv(&slot->mbox_ploam_to_omci, &in);

	if (in.type == MSG_SHUTDOWN) {
		printf("[omci ] slot %d : shutdown before activation\n",
		       slot->local_id);
		return NULL;
	}

	if (in.type != MSG_ONU_ACTIVATED) {
		printf("[omci ] slot %d : ploam signalled activation failure\n",
		       slot->local_id);
		memset(&out, 0, sizeof(out));
		out.type = MSG_OMCI_DONE_FAIL;
		mbox_post(&slot->mbox_omci_to_main, &out);
		return NULL;
	}

	portid		     = in.portid;
	onu_id		     = in.onu_id;
	datapath_alloc_id    = in.datapath_alloc_id;
	datapath_gem_port_id = in.datapath_gem_port_id;

	slot->state = ONU_SLOT_OMCI_RUNNING;

	printf("[omci ] slot %d : ONU activated (onu_id=%u) – starting OMCI pipeline\n",
	       slot->local_id, onu_id);

	/* 5 sec delay to allow the ONU's OMCI channel to become ready after
	 * PLOAM activation before starting MIB reset */
	ret = sleep(5);
	if (ret)
		printf("[omci ] slot %d : sleep interrupted and timeleft = %d\n",
		       slot->local_id, ret);

	ret = MCHP_GPON_OMCI_TIMEDOUT;
	mib_retry_count = 5;
	while (ret != MCHP_GPON_OMCI_SUCCESS) {
		ret = mchp_gpon_olt_omci_mib_reset(portid, onu_id);
		if (ret != MCHP_GPON_OMCI_SUCCESS) {
			printf("[omci ] slot %d : MIB reset response not received\n",
			       slot->local_id);
			/* 2 sec backoff before retrying the MIB reset after a
			 * failed/timed-out response */
			sleep(2);
		}
		mib_retry_count--;
		if (!mib_retry_count)
			break;
	}

	if (ret == MCHP_GPON_OMCI_SUCCESS)
		sleep(OMCI_SETTLE_AFTER_MIB_RESET_S);
	else
		printf("[omci ] slot %d : MIB reset failed, keeping ONU ACTIVE(PLOAM ONLY), "
		       "OMCI not configured\n", slot->local_id);
	mib_reset_failed = (ret != MCHP_GPON_OMCI_SUCCESS) ? 1 : 0;

	if (ret == MCHP_GPON_OMCI_SUCCESS) {
		ret = mchp_gpon_olt_assign_allocid(portid, onu_id,
						  datapath_alloc_id);
		if (ret == MCHP_GPON_SUCCESS) {
			/* alloc-id now mapped in ao_map; slot_teardown()
			 * deassigns it, which also clears its pool bit. */
			slot->alloc_assigned = 1;
		}
		if (ret == MCHP_GPON_SUCCESS) {
			char eqid[24] = "";
			int known;

			/* The MIB reset above was followed by the settle wait; read
			 * the equipment ID now and choose the path by it. */
			known = (omci_read_equipment_id(portid, onu_id, eqid,
							sizeof(eqid)) == 0) &&
				omci_is_known_equipment_id(eqid);
			printf("[omci ] slot %d : equipment ID \"%s\" -> %s ONU\n",
			       slot->local_id, eqid, known ? "known" : "generic");
			slot->omci_path_known = known;

			if (known)
				ret = discover_known_omci_apply(slot, portid, onu_id,
								datapath_alloc_id,
								datapath_gem_port_id) ? -1 : MCHP_GPON_OMCI_SUCCESS;
			else
				ret = discover_generic_omci_apply(slot, portid, onu_id,
								  datapath_alloc_id,
								  datapath_gem_port_id) ? -1 : MCHP_GPON_OMCI_SUCCESS;
		} else {
			printf("[omci ] slot %d : Assign alloc id failed\n",
			       slot->local_id);
		}
	}
	/* 2 sec settle time after the VEIP OMCI configuration pipeline
	 * completes, before reporting the activation result to main */
	sleep(2);

	memset(&out, 0, sizeof(out));
	/* ret is MCHP_GPON_OMCI_SUCCESS (from the OMCI MIB upload) or MCHP_GPON_SUCCESS/error
	 * (from assign_allocid). Both success codes mean OK. */
	if (mib_reset_failed)
		out.type	 = MSG_OMCI_DONE_PLOAM_ONLY;
	else
		out.type	 = (ret == MCHP_GPON_OMCI_SUCCESS || ret == MCHP_GPON_SUCCESS)
					? MSG_OMCI_DONE_OK
					: MSG_OMCI_DONE_FAIL;
	out.portid		 = portid;
	out.onu_id		 = onu_id;
	out.datapath_alloc_id	 = datapath_alloc_id;
	out.datapath_gem_port_id = datapath_gem_port_id;
	mbox_post(&slot->mbox_omci_to_main, &out);

	printf("[omci ] slot %d : pipeline done, notified main thread\n",
	       slot->local_id);
	return NULL;
}

/* Blocks until the ploam+omci pipeline for the given slot completes.
 * Returns 0 on success, -1 on failure.
 */
/*
 * Pipeline of one slot is split in three steps so that several ONUs can be
 * discovered one after another while the OMCI stage of each runs in the
 * background:
 *   slot_start_pipeline()  - create the ploam and omci threads
 *   slot_join_ploam()      - wait for the PLOAM stage (discovery, activation)
 *   slot_finish_pipeline() - wait for the OMCI stage, then DBA bind
 */
int slot_start_pipeline(onu_slot_t *slot)
{
	mbox_init(&slot->mbox_ploam_to_omci);
	mbox_init(&slot->mbox_omci_to_main);

	if (pthread_create(&slot->ploam_tid, NULL, ploam_thread, slot) != 0) {
		printf("[main ] slot %d : failed to create ploam thread\n",
		       slot->local_id);
		mbox_destroy(&slot->mbox_ploam_to_omci);
		mbox_destroy(&slot->mbox_omci_to_main);
		slot->state = ONU_SLOT_FAILED;
		return -1;
	}
	if (pthread_create(&slot->omci_tid, NULL, omci_thread, slot) != 0) {
		printf("[main ] slot %d : failed to create omci thread\n",
		       slot->local_id);
		/* ploam thread always posts exactly one message into the
		 * (empty, 1-deep) ploam->omci mailbox and exits, so joining
		 * it can't deadlock.  Whatever it acquired is recorded in
		 * the slot flags and released by slot_teardown(). */
		pthread_join(slot->ploam_tid, NULL);
		mbox_destroy(&slot->mbox_ploam_to_omci);
		mbox_destroy(&slot->mbox_omci_to_main);
		slot->state = ONU_SLOT_FAILED;
		return -1;
	}

	return 0;
}

/* Wait for the PLOAM stage of the slot. The ploam thread posts its result
 * to the OMCI thread and exits, so this does not wait for the OMCI stage. */
void slot_join_ploam(onu_slot_t *slot)
{
	pthread_join(slot->ploam_tid, NULL);
}

/* Wait for the OMCI stage of the slot, release the mailboxes and bind the
 * datapath DBA. Returns 0 when the slot is ACTIVE, -1 otherwise. */
int slot_finish_pipeline(onu_slot_t *slot)
{
	mbox_msg_t rx;

	printf("[main ] slot %d : waiting for omci pipeline to finish ...\n",
	       slot->local_id);
	mbox_recv(&slot->mbox_omci_to_main, &rx);

	pthread_join(slot->omci_tid, NULL);

	mbox_destroy(&slot->mbox_ploam_to_omci);
	mbox_destroy(&slot->mbox_omci_to_main);

	if (rx.type == MSG_OMCI_DONE_PLOAM_ONLY) {
		printf("[main ] slot %d : MIB reset failed, ONU kept ACTIVE(PLOAM ONLY)\n",
		       slot->local_id);
		slot->state = ONU_SLOT_ACTIVE_PLOAM_ONLY;
		return 0;
	}

	if (rx.type == MSG_OMCI_DONE_OK && slot->alloc_assigned) {
		printf("[main ] slot %d : omci pipeline OK\n",
		       slot->local_id);
		if (dba_datapath_bind(slot) == 0) {
			slot->state = ONU_SLOT_ACTIVE;
			return 0;
		}
		printf("[main ] slot %d : datapath DBA bind FAILED\n",
		       slot->local_id);
	} else {
		printf("[main ] slot %d : omci pipeline FAILED (type=%d)\n",
		       slot->local_id, rx.type);
	}

	slot->state = ONU_SLOT_FAILED;
	return -1;
}

/* Callbacks and Dying_Gasp handler of a slot that is fully activated. */
void slot_post_activate(onu_slot_t *slot)
{
	/* Arm the Dying_Gasp auto-deactivate callback.
	 * Deliberately NOT registered earlier so a dying_gasp during the
	 * ploam/omci pipeline doesn't race against the activating threads
	 * (which still own the slot). */
	if (slot->onu_id_acquired &&
	    mchp_gpon_olt_register_ploam_dying_gasp_cb(slot->portid,
						       slot->onu_id,
						       dying_gasp_cb) == MCHP_GPON_SUCCESS) {
		slot->dg_cb_registered = 1;
		printf("[dg   ] slot %d : Dying_Gasp handler armed for onu_id=%u\n",
		       slot->local_id, slot->onu_id);
	} else {
		printf("[dg   ] slot %d : failed to register Dying_Gasp handler for onu_id=%u\n",
		       slot->local_id, slot->onu_id);
	}

	/* These return MCHP_GPON_OMCI_SUCCESS on success (see microchip-gponoltmac-api.h).
	 * Each callback is tracked separately, so a partial failure is unregistered
	 * correctly in teardown. */
	if (mchp_gpon_olt_register_omci_alarm_cb(slot->portid, slot->onu_id,
						 omci_alarm_drop_cb) == MCHP_GPON_OMCI_SUCCESS)
		slot->omci_alarm_cb_registered = 1;
	else
		printf("[omci ] slot %d : failed to register OMCI alarm handler for onu_id=%u\n",
		       slot->local_id, slot->onu_id);

	if (mchp_gpon_olt_register_omci_avc_cb(slot->portid, slot->onu_id,
					       omci_avc_drop_cb) == MCHP_GPON_OMCI_SUCCESS)
		slot->omci_avc_cb_registered = 1;
	else
		printf("[omci ] slot %d : failed to register OMCI AVC handler for onu_id=%u\n",
		       slot->local_id, slot->onu_id);
}
