/* SPDX-License-Identifier: MIT */
/*
 * omci_cmds.c - OMCI Get / MIB / stats commands for an ONU slot
 * (omcc, identity, aes, mibupload, map, stats).
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/* Returns 1 if eqid is one of KNOWN_ONU_EQUIPMENT_IDS, 0 otherwise. */
int omci_is_known_equipment_id(const char *eqid)
{
	static const char *const known[] = KNOWN_ONU_EQUIPMENT_IDS;
	size_t i;

	for (i = 0; i < KNOWN_ONU_EQUIPMENT_COUNT; i++)
		if (strcmp(eqid, known[i]) == 0)
			return 1;
	return 0;
}

/*
 * MIB cache key of an ONU: its equipment ID (ONU2-G attribute 1, 20 bytes,
 * read with OMCI Get).  Several ONUs of one model share an equipment ID and
 * therefore one cache file, which is the point: the MIB is the same.
 *
 * The field is fixed width and NUL/space padded, so the key is the text up to
 * the first NUL with trailing spaces removed.  Characters outside
 * [A-Za-z0-9._-] become '_' so the result is a safe file name part.
 * Returns 0 and fills key on success, -1 if the equipment ID cannot be read
 * (the MIB is then uploaded without caching).
 */
#define EQID_TIMEOUT_MS 5000

int omci_read_equipment_id(uint32_t portid, uint8_t onu_id, char *key, size_t key_len)
{
	uint8_t eq[20];
	struct mchp_gpon_omci_attr attr;
	size_t i, len = 0, n = 0;

	if (key_len < sizeof(eq) + 1)
		return -1;

	memset(&attr, 0, sizeof(attr));
	attr.attr_desc = OMCI_ATTR_ONU2G_EQUIPMENTID;
	attr.value     = eq;
	attr.value_len = sizeof(eq);
	if (mchp_gpon_olt_omci_get(portid, onu_id, 0, &attr, 1, EQID_TIMEOUT_MS) != MCHP_GPON_OMCI_SUCCESS)
		return -1;

	for (i = 0; i < sizeof(eq) && eq[i] != 0; i++)
		if (eq[i] != ' ')
			len = i + 1;			/* last non-space before NUL */
	for (i = 0; i < len; i++) {
		unsigned char c = eq[i];
		key[n++] = (isalnum(c) || c == '.' || c == '-' || c == '_') ? (char)c : '_';
	}
	if (n == 0)
		return -1;
	key[n] = '\0';
	return 0;
}

/* How long to wait for the ONU's OMCI Get Response. */
#define OMCI_GET_TIMEOUT_MS 5000

/*
 * Example: read the OMCC version with an OMCI Get Request.
 * The OMCC version is attribute 2 of ONU2-G (class 0x0101, instance 0), 1 byte.
 */
static int omci_get_omcc_version(uint32_t portid, uint8_t onu_id)
{
    uint8_t version = 0;
    struct mchp_gpon_omci_attr attr = {
        .attr_desc = OMCI_ATTR_ONU2G_OPTICALNETWORKUNITMANAGEMENTANDCONTROLCHANNELOMCCVERSION,
        .value     = &version,
        .value_len = sizeof(version),
    };

    if (mchp_gpon_olt_omci_get(portid, onu_id, 0, &attr, 1, OMCI_GET_TIMEOUT_MS) != MCHP_GPON_OMCI_SUCCESS) {
        printf("[get] OMCC version could not be read\n");
        return -1;
    }

    printf("OMCC version: %u (0x%02x)\n", (unsigned)version, (unsigned)version);
    return 0;
}

/* Per-request timeout for the security capability checks. */
#define OMCI_SECURITY_TIMEOUT_MS 2000

/*
 * Check whether the ONU advertises AES-128 payload encryption. Reads
 * SecurityCapability (ONU2-G, class 0x0101, instance 0, attribute 4): code
 * point 1 = AES-128 supported, 0 and 2..255 = reserved, i.e. not AES.
 * SecurityMode (attribute 5) is read separately so a failure to read it does
 * not hide the capability. Returns 1 if AES-128 is supported, 0 if not, -1 if
 * the capability could not be read.
 */
static int omci_check_aes_support(uint32_t portid, uint8_t onu_id)
{
	uint8_t cap = 0;
	uint8_t mode = 0;
	int have_mode;
	struct mchp_gpon_omci_attr cap_attr = {
		.attr_desc = OMCI_ATTR_ONU2G_SECURITYCAPABILITY,
		.value     = &cap,
		.value_len = sizeof(cap),
	};
	struct mchp_gpon_omci_attr mode_attr = {
		.attr_desc = OMCI_ATTR_ONU2G_SECURITYMODE,
		.value     = &mode,
		.value_len = sizeof(mode),
	};

	if (mchp_gpon_olt_omci_get(portid, onu_id, 0, &cap_attr, 1, OMCI_SECURITY_TIMEOUT_MS) != MCHP_GPON_OMCI_SUCCESS) {
		printf("[security] SecurityCapability could not be read (ONU may not implement ONU2-G)\n");
		return -1;
	}

	have_mode = (mchp_gpon_olt_omci_get(portid, onu_id, 0, &mode_attr, 1,
					    OMCI_SECURITY_TIMEOUT_MS) == MCHP_GPON_OMCI_SUCCESS);

	printf("SecurityCapability: %u (%s)\n", (unsigned)cap,
	       cap == 1 ? "AES-128 payload encryption supported" :
	       "AES-128 not advertised (reserved code point)");
	if (have_mode)
		printf("SecurityMode      : %u (%s)\n", (unsigned)mode,
		       mode == 1 ? "AES-128 algorithm" : "not AES-128");
	else
		printf("SecurityMode      : could not be read\n");

	printf("AES-128 encryption: %s\n", cap == 1 ? "SUPPORTED" : "NOT SUPPORTED");
	return cap == 1 ? 1 : 0;
}

/* Size of the application memory that holds one ONU's MIB. */
#define MIB_MEM_SIZE (64 * 1024)

/*
 * Full MIB upload into application memory, driven from here:
 * start, one upload_next per entry (stored with store_entry), finish.
 */
static int mib_upload_run(uint32_t portid, uint8_t onu_id, uint8_t *mib_mem)
{
	struct mchp_gpon_mib_entry e;
	uint16_t n = 0, seq;
	int stored = 0;

	if (!mib_mem)
		return -1;
	if (mchp_gpon_olt_omci_mib_storage_set(portid, onu_id, mib_mem, MIB_MEM_SIZE) != MCHP_GPON_OMCI_SUCCESS) {
		printf("[mib] cannot set MIB storage\n");
		return -1;
	}
	if (mchp_gpon_olt_omci_mib_upload_start(portid, onu_id, &n) != MCHP_GPON_OMCI_SUCCESS) {
		printf("[mib] MIB upload did not start\n");
		return -1;
	}

	for (seq = 0; seq < n; seq++) {
		if (mchp_gpon_olt_omci_mib_upload_next(portid, onu_id, seq, &e) != MCHP_GPON_OMCI_SUCCESS) {
			printf("[mib] entry %u not received, stopping\n", (unsigned)seq);
			break;
		}
		if (mchp_gpon_olt_omci_mib_store_entry(portid, onu_id, e.class_id, e.instance_id,
						       e.attr_mask, e.data, e.data_len) != MCHP_GPON_OMCI_SUCCESS) {
			printf("[mib] entry %u could not be stored, stopping\n", (unsigned)seq);
			break;
		}
		stored++;
	}

	mchp_gpon_olt_omci_mib_upload_finish(portid, onu_id);
	printf("[mib] stored %d of %u entries\n", stored, (unsigned)n);
	return (stored == n) ? 0 : -1;
}

static int cli_snapshot_for_omci(int local_id, slot_snapshot_t *snap)
{
	if (slot_snapshot(local_id, snap) != 0) {
		printf("[main ] No active ONU at slot %d\n", local_id);
		return -1;
	}
	return 0;
}

/*
 * ONU identity via OMCI Get: ONU-G Version (class 0x0100 attr 2), ONU2-G
 * Equipment ID (class 0x0101 attr 1) and ONU Manufacturing Data Model Name
 * (class 0x01C8 attr 4).  Each attribute is read with its own Get, so one
 * ONU that does not support an ME does not hide the others.
 */
static void print_ascii_field(const char *label, const uint8_t *v, size_t n)
{
	size_t len = n, i;
	char   hex[2 * 64 + 1];

	/* Text: drop trailing NUL/space padding, show the rest as ASCII. */
	while (len > 0 && (v[len - 1] == 0 || v[len - 1] == ' '))
		len--;
	printf("  %-18s: \"", label);
	for (i = 0; i < len; i++)
		putchar((v[i] >= 0x20 && v[i] < 0x7f) ? v[i] : '.');
	printf("\"\n");

	/* Raw: every byte of the field, so padding and binary content are visible. */
	for (i = 0; i < n && i < 64; i++)
		snprintf(hex + 2 * i, sizeof(hex) - 2 * i, "%02x", v[i]);
	printf("  %-18s  %s\n", "(hex)", hex);
}

static void omci_print_onu_identity(uint32_t portid, uint8_t onu_id)
{
	uint8_t version[14];
	uint8_t equip[20];
	uint8_t model[25];
	struct mchp_gpon_omci_attr attr;

	printf("ONU identity (OMCI Get, onu_id=%u):\n", (unsigned)onu_id);

	memset(&attr, 0, sizeof(attr));
	attr.attr_desc = OMCI_ATTR_ONUG_VERSION;
	attr.value     = version;
	attr.value_len = sizeof(version);
	if (mchp_gpon_olt_omci_get(portid, onu_id, 0, &attr, 1, OMCI_GET_TIMEOUT_MS) == MCHP_GPON_OMCI_SUCCESS)
		print_ascii_field("ONU-G version", version, sizeof(version));
	else
		printf("  %-18s: not available\n", "ONU-G version");

	memset(&attr, 0, sizeof(attr));
	attr.attr_desc = OMCI_ATTR_ONU2G_EQUIPMENTID;
	attr.value     = equip;
	attr.value_len = sizeof(equip);
	if (mchp_gpon_olt_omci_get(portid, onu_id, 0, &attr, 1, OMCI_GET_TIMEOUT_MS) == MCHP_GPON_OMCI_SUCCESS)
		print_ascii_field("ONU equipment ID", equip, sizeof(equip));
	else
		printf("  %-18s: not available\n", "ONU equipment ID");

	memset(&attr, 0, sizeof(attr));
	attr.attr_desc = OMCI_ATTR_ONUMANUFACTURINGDATA_MODELNAME;
	attr.value     = model;
	attr.value_len = sizeof(model);
	if (mchp_gpon_olt_omci_get(portid, onu_id, 0, &attr, 1, OMCI_GET_TIMEOUT_MS) == MCHP_GPON_OMCI_SUCCESS)
		print_ascii_field("ONU model name", model, sizeof(model));
	else
		printf("  %-18s: not available\n", "ONU model name");
}

void cli_identity(int local_id)
{
	slot_snapshot_t snap;

	if (cli_snapshot_for_omci(local_id, &snap))
		return;
	omci_print_onu_identity(snap.portid, snap.onu_id);
}

void cli_omcc(int local_id)
{
	slot_snapshot_t snap;

	if (cli_snapshot_for_omci(local_id, &snap))
		return;
	omci_get_omcc_version(snap.portid, snap.onu_id);
}

/*
 * Print the ONU / alloc-ID / GEM-ID map of a port as a table.
 * One line per alloc-ID; the ONU ID is shown on the first line of each ONU.
 * GEM column: GEM IDs of the alloc-ID, "(omci)" marks the OMCI GEM, "-"
 * means the alloc-ID has no GEM.
 */
void print_onu_map(uint32_t portid)
{
	static struct mchp_gpon_map map;
	int o, i, k;

	if (mchp_gpon_olt_get_map(portid, &map) != MCHP_GPON_SUCCESS) {
		printf("map: could not read the port map\n");
		return;
	}

	printf("%-6s %-8s %s\n", "ONU", "ALLOC", "GEM");
	for (o = 0; o <= 255; o++) {
		int first_of_onu = 1;

		for (i = 0; i < map.n_alloc; i++) {
			char gbuf[256];
			size_t len = 0;
			int any = 0, overflow = 0;

			if (map.alloc[i].onu_id != o)
				continue;

			gbuf[0] = '\0';
			for (k = 0; k < map.n_gem && !overflow; k++) {
				int w;

				if (map.gem[k].onu_id != o ||
				    map.gem[k].alloc_id != map.alloc[i].alloc_id)
					continue;
				w = snprintf(gbuf + len, sizeof(gbuf) - len, "%s%u%s",
					     any ? "," : "", map.gem[k].gem_id,
					     map.gem[k].is_omci ? "(omci)" : "");
				if (w < 0 || len + (size_t)w >= sizeof(gbuf) - 4)
					overflow = 1;
				else {
					len += (size_t)w;
					any = 1;
				}
			}
			if (overflow)
				snprintf(gbuf + len, sizeof(gbuf) - len, "...");

			if (first_of_onu)
				printf("%-6d %-8u %s\n", o, map.alloc[i].alloc_id,
				       any || overflow ? gbuf : "-");
			else
				printf("%-6s %-8u %s\n", "", map.alloc[i].alloc_id,
				       any || overflow ? gbuf : "-");
			first_of_onu = 0;
		}
	}
}

void cli_aes(int local_id)
{
	slot_snapshot_t snap;

	if (cli_snapshot_for_omci(local_id, &snap))
		return;
	omci_check_aes_support(snap.portid, snap.onu_id);
}

/* Return the slot's MIB buffer, allocating it on first use. Looked up by local
 * id and checked against onu_id under g_teardown_mu, so a slot that was torn
 * down or reused since the snapshot is not touched. */
static uint8_t *cli_slot_mib_mem_by_id(int local_id, uint8_t onu_id)
{
	uint8_t *mem = NULL;
	onu_slot_t *slot;

	if (local_id < 1 || local_id > g_num_slots)
		return NULL;
	pthread_mutex_lock(&g_teardown_mu);
	slot = &g_slots[local_id - 1];
	if (slot->in_use && slot->onu_id == onu_id) {
		if (!slot->mib_mem) {
			slot->mib_mem = calloc(1, MIB_MEM_SIZE);
			if (!slot->mib_mem)
				printf("[mib  ] slot %d : cannot allocate MIB memory\n", local_id);
		}
		mem = slot->mib_mem;
	} else {
		printf("[mib  ] slot %d : ONU no longer active here\n", local_id);
	}
	pthread_mutex_unlock(&g_teardown_mu);
	return mem;
}

/* OMCI message type names for MT 0..31; "unknown" for unused codes. */
static const char *omci_mt_name(unsigned mt)
{
	static const char *const names[MCHP_GPON_STAT_MSG_MAX] = {
		[4] = "create", [5] = "create complete", [6] = "delete",
		[7] = "delete complete", [8] = "set", [9] = "get",
		[10] = "get complete", [11] = "get all alarms",
		[12] = "get all alarms next", [13] = "mib upload",
		[14] = "mib upload next", [15] = "mib reset",
		[16] = "alarm notification", [17] = "attribute value change",
		[18] = "test", [19] = "start sw download", [20] = "download section",
		[21] = "end sw download", [22] = "activate sw", [23] = "commit sw",
		[24] = "synchronize time", [25] = "reboot", [26] = "get next",
		[27] = "test result", [28] = "get current data", [29] = "set table",
	};

	return (mt < MCHP_GPON_STAT_MSG_MAX && names[mt]) ? names[mt] : "unknown";
}

/* True when the message type is defined (has a name), so it is listed even
 * when its count is 0. Undefined IDs are not listed. */
static int ploam_defined(int downstream, unsigned k)
{
	return strcmp(mchp_gpon_olt_ploam_msg_name(downstream, (uint8_t)k), "unknown") != 0;
}

static int omci_defined(unsigned k)
{
	return strcmp(omci_mt_name(k), "unknown") != 0;
}

/* PLOAM and OMCI counters of one ONU. Every defined message type is listed,
 * including zero counts.
 * Alarm and AVC are ONU autonomous, so their tx column is "-". */
static void print_onu_stats(uint32_t portid, uint8_t onu_id)
{
	struct mchp_gpon_msg_stats st;
	unsigned k;
	int any;

	if (mchp_gpon_olt_get_msg_stats(portid, onu_id, &st) != MCHP_GPON_SUCCESS) {
		printf("stats: not available for ONU %u\n", (unsigned)onu_id);
		return;
	}

	printf("PLOAM tx, downstream to ONU %u:\n", (unsigned)onu_id);
	printf("  %-6s %-24s %-12s\n", "id", "message", "count");
	any = 0;
	for (k = 0; k < MCHP_GPON_STAT_MSG_MAX; k++) {
		if (!ploam_defined(1, k))
			continue;
		printf("  0x%02x   %-24s %-12u\n", k,
		       mchp_gpon_olt_ploam_msg_name(1, (uint8_t)k), st.ploam_tx[k]);
		any = 1;
	}
	if (!any)
		printf("  (none)\n");

	printf("PLOAM rx, upstream from ONU %u:\n", (unsigned)onu_id);
	printf("  %-6s %-24s %-12s\n", "id", "message", "count");
	any = 0;
	for (k = 0; k < MCHP_GPON_STAT_MSG_MAX; k++) {
		if (!ploam_defined(0, k))
			continue;
		printf("  0x%02x   %-24s %-12u\n", k,
		       mchp_gpon_olt_ploam_msg_name(0, (uint8_t)k), st.ploam_rx[k]);
		any = 1;
	}
	if (!any)
		printf("  (none)\n");

	{
		printf("  Acknowledge (0x09) by the downstream message it acknowledges:\n");
		for (k = 0; k < MCHP_GPON_STAT_MSG_MAX; k++) {
			if (!ploam_defined(1, k))
				continue;
			printf("    0x%02x   %-24s %-12u\n", k,
			       mchp_gpon_olt_ploam_msg_name(1, (uint8_t)k), st.ploam_ack_rx[k]);
		}
	}

	printf("OMCI counters, ONU %u (message type):\n", (unsigned)onu_id);
	printf("  %-4s %-24s %-12s %-12s\n", "mt", "name", "tx", "rx");
	any = 0;
	for (k = 0; k < MCHP_GPON_STAT_MSG_MAX; k++) {
		if (!omci_defined(k))
			continue;
		if (k == 16 || k == 17)
			printf("  %-4u %-24s %-12s %-12u\n", k, omci_mt_name(k), "-", st.omci_rx[k]);
		else
			printf("  %-4u %-24s %-12u %-12u\n", k, omci_mt_name(k),
			       st.omci_tx[k], st.omci_rx[k]);
		any = 1;
	}
	if (!any)
		printf("  (none)\n");
}

/* stats <slot>: counters of the active ONU in this slot. */
void cli_stats(int local_id)
{
	slot_snapshot_t snap;

	if (cli_snapshot_for_omci(local_id, &snap))
		return;
	print_onu_stats(snap.portid, snap.onu_id);
}

void cli_mibupload(int local_id)
{
	slot_snapshot_t snap;
	uint8_t *mem;

	if (cli_snapshot_for_omci(local_id, &snap))
		return;
	/* Known gap: the upload runs after g_teardown_mu is released, so a
	 * concurrent teardown of this slot could free mib_mem during a long
	 * upload. Holding the lock across the upload would block all teardown
	 * for its duration, so this is left as a documented limit. */
	mem = cli_slot_mib_mem_by_id(local_id, snap.onu_id);
	if (!mem)
		return;
	mib_upload_run(snap.portid, snap.onu_id, mem);
}
