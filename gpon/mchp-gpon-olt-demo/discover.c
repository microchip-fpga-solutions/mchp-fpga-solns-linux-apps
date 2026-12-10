/* SPDX-License-Identifier: MIT */
/*
 * discover.c - the "discover" command: PLOAM discovery of up to n ONUs, each
 * OMCI stage selects the known or generic path by equipment ID.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/*
 * discover [n]: discover up to n ONUs, one after another.
 *
 * For each ONU the PLOAM stage (serial number request, ONU-ID assignment,
 * ranging, activation, password, key) runs in the ploam thread and is waited
 * for before the next ONU is discovered, so PLOAM exchanges never overlap.
 * The OMCI stage (MIB reset, VEIP configuration) of each ONU runs in its own
 * omci thread in the background while the next ONU is being discovered.
 * Discovery stops early when no further ONU answers. After all discoveries
 * the OMCI stages are collected in discovery order; each ONU that fails is
 * torn down, each ONU that succeeds is bound to its DBA and armed.
 */
/*
 * Password validation shared by the default and --password= values: the
 * library sends a fixed 10-byte field, so the string must be exactly
 * PLOAM_PASSWORD_LEN characters. Returns 1 if valid, 0 otherwise.
 */
int ploam_password_valid(const char *pw)
{
	return pw && strlen(pw) == PLOAM_PASSWORD_LEN;
}

void cli_discover(uint32_t portid, int n, int ignore_password, const char *password)
{
	onu_slot_t **pend;
	int started = 0, ok = 0, ploam_only = 0, k;
	const char *pw = password ? password : PLOAM_PASSWORD_DEFAULT;

	if (!ignore_password && !ploam_password_valid(pw)) {
		printf("[main ] discover: password is %zu characters, must be exactly %d\n",
		       strlen(pw), PLOAM_PASSWORD_LEN);
		return;
	}

	pend = calloc((size_t)n, sizeof(*pend));
	if (!pend) {
		printf("[main ] discover: out of memory\n");
		return;
	}

	for (k = 0; k < n; k++) {
		onu_slot_t *slot = slot_alloc(portid);

		if (!slot)
			break;	/* reason already printed by slot_alloc() */
		slot->ignore_password = ignore_password;
		snprintf(slot->password, sizeof(slot->password), "%s", pw);

		printf("[main ] slot %d : discovering ONU %d of %d (alloc_id=%u, gem_id=%u, omci_gem=%u)\n",
		       slot->local_id, k + 1, n, slot->datapath_alloc_id,
		       slot->datapath_gem_port_id, slot->omci_gem_port_id);

		if (slot_start_pipeline(slot) != 0) {
			printf("[main ] slot %d : discover failed, releasing resources\n",
			       slot->local_id);
			slot_deactivate(slot);
			break;
		}
		pend[started++] = slot;

		slot_join_ploam(slot);
		if (!slot->onu_id_acquired) {
			/* No ONU answered: nothing more to discover. */
			printf("[main ] slot %d : no ONU discovered, stopping discover\n",
			       slot->local_id);
			break;
		}
	}

	for (k = 0; k < started; k++) {
		onu_slot_t *slot = pend[k];

		if (slot_finish_pipeline(slot) != 0) {
			/* Undo exactly what was set up (progress flags), then
			 * free the slot so the next discover reuses its index. */
			printf("[main ] slot %d : discover failed, releasing resources\n",
			       slot->local_id);
			slot_deactivate(slot);
			continue;
		}
		slot_post_activate(slot);
		if (slot->state == ONU_SLOT_ACTIVE_PLOAM_ONLY)
			ploam_only++;	/* PLOAM up, no OMCI/datapath configuration */
		else
			ok++;
	}

	printf("[main ] discover: %d of %d requested ONU(s) fully activated, "
	       "%d PLOAM-only (no OMCI/datapath)\n", ok, n, ploam_only);
	free(pend);
}
