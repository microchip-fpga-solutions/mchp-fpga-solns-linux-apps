/* SPDX-License-Identifier: MIT */
/*
 * discover_generic_onu.c - generic ONU path of "discover": MIB upload
 * (or MIB cache file) and MIB-driven generation of the VEIP configuration.
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/*
 * VEIP generate (MIB-driven): upload the ONU's MIB into application memory, analyse
 * the stored MIB, then send the 12 VEIP operations of omci_veip_config.c.
 * Entity IDs come from the stored MIB where the ME is already present;
 * missing MEs are created with the fixed IDs below. An ME that is already
 * present is not created again.
 *
 * The common per-slot pipeline above already performs the MIB reset and the
 * post-reset settle delay before this code runs, so omci_veip_generate_apply()
 * below only does the MIB upload, analysis and configuration steps.
 *
 * All state is kept on the caller's stack / heap (no static/global buffers)
 * so this is safe to call concurrently from more than one ploam+omci thread
 * pair (one per discovered ONU).
 */
#define GEN_TIMEOUT_MS       1000
#define GEN_MAX_ATTRS        16
#define GEN_MAX_VALUE        26
#define GEN_MAX_INST         512
#define GEN_STEP_CREATE      0
#define GEN_STEP_SET         1

/* Application memory that holds one ONU's MIB during a generate step. */
#define GEN_MIB_MEM_SIZE (64 * 1024)

/* Fixed IDs used when the ONU's MIB has no such ME. */
#define GEN_ID_BRIDGE        0x0001u   /* MAC bridge service profile */
#define GEN_ID_MBP_VEIP      0x0101u   /* MAC bridge port, VEIP side (TpType 11) */
#define GEN_ID_MAPPER        0x1001u   /* IEEE 802.1p mapper service profile */
#define GEN_ID_MBP_MAPPER    0x1001u   /* MAC bridge port, mapper side (TpType 3) */
#define GEN_ID_EVTOCD        0x0201u   /* extended VLAN tagging operation config */
#define GEN_ID_GAL_PROFILE   0x0001u   /* GAL Ethernet profile, if none in MIB */

/* One Create or Set request built from attribute descriptors. */
struct gen_step {
	int      kind;                        /* GEN_STEP_CREATE or GEN_STEP_SET */
	uint16_t class_id;
	uint16_t inst_id;
	uint8_t  num;
	uint32_t desc[GEN_MAX_ATTRS];
	uint8_t  len[GEN_MAX_ATTRS];
	uint8_t  val[GEN_MAX_ATTRS][GEN_MAX_VALUE];
};

static void gs_begin(struct gen_step *s, int kind, uint16_t class_id, uint16_t inst_id)
{
	memset(s, 0, sizeof(*s));
	s->kind = kind;
	s->class_id = class_id;
	s->inst_id = inst_id;
}

/* Add an unsigned attribute, big-endian, sized from the descriptor. */
static void gs_u(struct gen_step *s, uint32_t desc, uint64_t v)
{
	uint32_t size = OMCI_ATTR_GET_SIZE(desc);
	uint32_t k;

	if (s->num >= GEN_MAX_ATTRS || size == 0 || size > 8) {
		printf("[gen] attribute not added (index %u)\n",
		       (unsigned)OMCI_ATTR_GET_INDEX(desc));
		return;
	}
	for (k = size; k > 0; k--) {
		s->val[s->num][k - 1] = (uint8_t)(v & 0xFFu);
		v >>= 8;
	}
	s->desc[s->num] = desc;
	s->len[s->num] = (uint8_t)size;
	s->num++;
}

/* Add an attribute from raw bytes; the descriptor gives the size. */
static void gs_raw(struct gen_step *s, uint32_t desc, const uint8_t *v)
{
	uint32_t size = OMCI_ATTR_GET_SIZE(desc);

	if (s->num >= GEN_MAX_ATTRS || size == 0 || size > GEN_MAX_VALUE) {
		printf("[gen] attribute not added (index %u)\n",
		       (unsigned)OMCI_ATTR_GET_INDEX(desc));
		return;
	}
	memcpy(s->val[s->num], v, size);
	s->desc[s->num] = desc;
	s->len[s->num] = (uint8_t)size;
	s->num++;
}

static int gs_send(uint32_t portid, uint8_t onu_id, const struct gen_step *s)
{
	struct mchp_gpon_omci_attr a[GEN_MAX_ATTRS];
	unsigned int i;
	int ret;

	for (i = 0; i < s->num; i++) {
		a[i].attr_desc = s->desc[i];
		a[i].value = (uint8_t *)s->val[i];
		a[i].value_len = s->len[i];
	}
	printf("[gen] onu %u : %s class=0x%04x inst=0x%04x attrs=%u\n",
	       onu_id, (s->kind == GEN_STEP_CREATE) ? "CREATE" : "SET",
	       (unsigned)s->class_id, (unsigned)s->inst_id, (unsigned)s->num);

	if (s->kind == GEN_STEP_CREATE)
		ret = mchp_gpon_olt_omci_create(portid, onu_id, s->inst_id, a, s->num,
						GEN_TIMEOUT_MS);
	else
		ret = mchp_gpon_olt_omci_set(portid, onu_id, s->inst_id, a, s->num,
					     GEN_TIMEOUT_MS);
	if (ret != MCHP_GPON_OMCI_SUCCESS) {
		printf("[gen] onu %u : step failed: class 0x%04x inst 0x%04x ret=0x%08x\n",
		       onu_id, (unsigned)s->class_id, (unsigned)s->inst_id,
		       (unsigned)ret);
		return -1;
	}
	return 0;
}

static uint64_t gen_be(const uint8_t *b, uint32_t n)
{
	uint64_t r = 0;
	uint32_t k;

	for (k = 0; k < n; k++)
		r = (r << 8) | b[k];
	return r;
}

static const omci_attr_info_t *gen_attr_info(uint16_t class_id, uint32_t index)
{
	const omci_class_attrs_t *c = omci_get_class_attrs(class_id);
	unsigned int k;

	if (!c)
		return NULL;
	for (k = 0; k < c->count; k++) {
		if (c->attrs[k].index == index)
			return &c->attrs[k];
	}
	return NULL;
}

/*
 * Read one attribute of a stored MIB entry. The record holds the packed
 * values of the present attributes in index order, so the offset is the sum
 * of the sizes of the lower present attributes (from microchip-gponoltmac-omci_attr_table.h).
 * Returns 0 and the value on success, -1 if the attribute is not stored or
 * its offset cannot be computed.
 */
static int gen_mib_attr(uint32_t portid, uint8_t onu_id, uint16_t class_id,
			uint16_t inst_id, uint32_t desc, uint8_t *out)
{
	uint8_t data[MCHP_GPON_MIB_DATA_MAX];
	uint16_t mask = 0;
	uint32_t idx = OMCI_ATTR_GET_INDEX(desc);
	uint32_t size = OMCI_ATTR_GET_SIZE(desc);
	uint32_t i;
	size_t off = 0;
	int n;

	n = mchp_gpon_olt_omci_mib_retrieve_entry(portid, onu_id, class_id, inst_id,
						  &mask, data, sizeof(data));
	if (MCHP_GPON_RET_IS_STATUS(n) || !(mask & OMCI_ATTR_MASK_BIT(idx)))
		return -1;
	for (i = 1; i < idx; i++) {
		const omci_attr_info_t *ai;

		if (!(mask & OMCI_ATTR_MASK_BIT(i)))
			continue;
		ai = gen_attr_info(class_id, i);
		if (!ai || ai->is_table)
			return -1;
		off += ai->size_bytes;
	}
	if (off + size > (size_t)n)
		return -1;
	memcpy(out, data + off, size);
	return 0;
}

/* Instance IDs of a class in the stored MIB. Returns the count, or -1. */
static int gen_instances(uint32_t portid, uint8_t onu_id, uint16_t class_id,
			 uint16_t *inst, int max)
{
	int n = mchp_gpon_olt_omci_mib_get_instance_count(portid, onu_id, class_id);

	if (MCHP_GPON_RET_IS_STATUS(n))
		return -1;
	if (n > max) {
		printf("[gen] onu %u : class 0x%04x: %d instances in MIB, buffer holds %d\n",
		       onu_id, (unsigned)class_id, n, max);
		return -1;
	}
	if (n == 0)
		return 0;
	if (mchp_gpon_olt_omci_mib_get_instance_numbers(portid, onu_id, class_id, inst) != MCHP_GPON_OMCI_SUCCESS)
		return -1;
	return n;
}

static int gen_has(const uint16_t *inst, int n, uint16_t id)
{
	int k;

	for (k = 0; k < n; k++) {
		if (inst[k] == id)
			return 1;
	}
	return 0;
}

/* Log the instances of one class found in the MIB. */
static void gen_log_list(uint8_t onu_id, const char *name, int n, const uint16_t *inst)
{
	int k;

	if (n < 0) {
		printf("[gen] onu %u : %s: lookup error\n", onu_id, name);
		return;
	}
	if (n == 0) {
		printf("[gen] onu %u : %s: not found in MIB\n", onu_id, name);
		return;
	}
	printf("[gen] onu %u : %s: found %d instance(s):", onu_id, name, n);
	for (k = 0; k < n; k++)
		printf(" 0x%04x", (unsigned)inst[k]);
	printf("\n");
}

/*
 * MIB cache file, one per ONU serial number, in the working directory:
 *   initial_mib_<equipment ID>.txt   (ONU2-G equipment ID, see omci_read_equipment_id)
 * Written after a complete MIB upload that follows the MIB reset, and read
 * on later runs instead of uploading again. Format:
 *   MIBFILE 1 <count>
 *   <class> <instance> <attr_mask> <data_len> <data bytes in hex>   (count lines)
 * Decimal for class, instance, mask and length; hex bytes for the data.
 */
#define GEN_MIB_FILE_FMT "initial_mib_%s.txt"

/* Serialises access to the cache files: OMCI threads of ONUs with the same
 * equipment ID share one file and may run at the same time. */
static pthread_mutex_t g_mib_file_mu = PTHREAD_MUTEX_INITIALIZER;

static int gen_mib_file_name(const char *serial_hex, char *buf, size_t len)
{
	int w;

	if (!serial_hex)
		return -1;
	w = snprintf(buf, len, GEN_MIB_FILE_FMT, serial_hex);
	return (w > 0 && (size_t)w < len) ? 0 : -1;
}

/*
 * Load the MIB cache file into the ONU's MIB storage. Returns 0 on success.
 * On failure the storage may hold a partial MIB; the caller must then run a
 * full upload, which clears it again.
 */
static int gen_mib_file_load(uint32_t portid, uint8_t onu_id, const char *path,
			     uint8_t *mem, size_t mem_len, unsigned int *loaded)
{
	FILE *f;
	unsigned int count, i, k;
	int ok = 0;

	f = fopen(path, "r");
	if (!f)
		return -1;
	if (fscanf(f, "MIBFILE 1 %u", &count) != 1 || count == 0)
		goto out;
	if (mchp_gpon_olt_omci_mib_storage_set(portid, onu_id, mem, mem_len) != MCHP_GPON_OMCI_SUCCESS)
		goto out;

	for (i = 0; i < count; i++) {
		unsigned int c, ins, m, dl;
		uint8_t data[MCHP_GPON_MIB_DATA_MAX];

		if (fscanf(f, "%u %u %u %u", &c, &ins, &m, &dl) != 4 ||
		    dl > MCHP_GPON_MIB_DATA_MAX)
			goto out;
		for (k = 0; k < dl; k++) {
			unsigned int v;

			if (fscanf(f, " %x", &v) != 1 || v > 0xFFu)
				goto out;
			data[k] = (uint8_t)v;
		}
		if (mchp_gpon_olt_omci_mib_store_entry(portid, onu_id, (uint16_t)c,
						       (uint16_t)ins, (uint16_t)m,
						       data, (uint16_t)dl) != MCHP_GPON_OMCI_SUCCESS)
			goto out;
	}
	ok = 1;
	*loaded = count;

out:
	fclose(f);
	return ok ? 0 : -1;
}

static int gen_mib_file_write_entry(FILE *f, const struct mchp_gpon_mib_entry *e)
{
	unsigned int k;

	if (fprintf(f, "%u %u %u %u", (unsigned)e->class_id, (unsigned)e->instance_id,
		    (unsigned)e->attr_mask, (unsigned)e->data_len) < 0)
		return -1;
	for (k = 0; k < e->data_len && k < MCHP_GPON_MIB_DATA_MAX; k++) {
		if (fprintf(f, " %02x", (unsigned)e->data[k]) < 0)
			return -1;
	}
	return fprintf(f, "\n") < 0 ? -1 : 0;
}

/*
 * Full MIB upload into application memory, driven from here: start, one
 * upload_next per entry (stored with store_entry), finish. The buffer is
 * caller-supplied so this is safe for concurrent per-ONU threads.
 * If path is not NULL and the upload is complete, the entries are also
 * written to that file (via a .tmp file renamed on success).
 */
static int gen_mib_upload_run(uint32_t portid, uint8_t onu_id, uint8_t *mem, size_t mem_len,
			      const char *path)
{
	struct mchp_gpon_mib_entry e;
	uint16_t n = 0, seq;
	int stored = 0;
	int write_ok = 1;
	int finish_ret;
	FILE *f = NULL;
	char tmp[256];
	int ok;

	if (mchp_gpon_olt_omci_mib_storage_set(portid, onu_id, mem, mem_len) != MCHP_GPON_OMCI_SUCCESS) {
		printf("[gen] onu %u : cannot set MIB storage\n", onu_id);
		return -1;
	}
	if (mchp_gpon_olt_omci_mib_upload_start(portid, onu_id, &n) != MCHP_GPON_OMCI_SUCCESS) {
		printf("[gen] onu %u : MIB upload did not start\n", onu_id);
		return -1;
	}

	if (path) {
		snprintf(tmp, sizeof(tmp), "%s.tmp", path);
		f = fopen(tmp, "w");
		if (!f)
			printf("[gen] onu %u : cannot create %s, MIB not saved\n", onu_id, tmp);
		else if (fprintf(f, "MIBFILE 1 %u\n", (unsigned)n) < 0)
			write_ok = 0;
	}

	for (seq = 0; seq < n; seq++) {
		if (mchp_gpon_olt_omci_mib_upload_next(portid, onu_id, seq, &e) != MCHP_GPON_OMCI_SUCCESS) {
			printf("[gen] onu %u : entry %u not received, stopping\n",
			       onu_id, (unsigned)seq);
			break;
		}
		if (mchp_gpon_olt_omci_mib_store_entry(portid, onu_id, e.class_id, e.instance_id,
						       e.attr_mask, e.data, e.data_len) != MCHP_GPON_OMCI_SUCCESS) {
			printf("[gen] onu %u : entry %u could not be stored, stopping\n",
			       onu_id, (unsigned)seq);
			break;
		}
		if (f && write_ok && gen_mib_file_write_entry(f, &e) != 0)
			write_ok = 0;
		stored++;
	}

	finish_ret = mchp_gpon_olt_omci_mib_upload_finish(portid, onu_id);
	printf("[gen] onu %u : stored %d of %u MIB entries\n", onu_id, stored, (unsigned)n);
	ok = (finish_ret == MCHP_GPON_OMCI_SUCCESS) && (n > 0) && (stored == n);
	if (!ok)
		printf("[gen] onu %u : MIB upload incomplete (finish=0x%x, entries=%u)\n",
		       onu_id, (unsigned)finish_ret, (unsigned)n);

	if (f) {
		if (fclose(f) != 0)
			write_ok = 0;
		if (ok && write_ok && rename(tmp, path) == 0) {
			printf("[gen] onu %u : MIB saved to %s\n", onu_id, path);
		} else {
			unlink(tmp);
			printf("[gen] onu %u : MIB not saved to %s\n", onu_id, path);
		}
	}
	return ok ? 0 : -1;
}

/*
 * Use the MIB cache file for this equipment ID when present; otherwise do
 * a full upload and save it. key is NULL when the equipment ID could not be
 * read, in which case no file is read or written.
 */
static int gen_mib_load_or_upload(uint32_t portid, uint8_t onu_id, uint8_t *mem,
				  size_t mem_len, const char *key)
{
	char path[64];
	unsigned int count = 0;
	int ret;

	if (gen_mib_file_name(key, path, sizeof(path)) != 0)
		return gen_mib_upload_run(portid, onu_id, mem, mem_len, NULL);

	pthread_mutex_lock(&g_mib_file_mu);
	ret = -1;
	if (access(path, R_OK) == 0 &&
	    gen_mib_file_load(portid, onu_id, path, mem, mem_len, &count) == 0) {
		printf("[gen] onu %u : MIB loaded from %s (%u entries), MIB upload skipped\n",
		       onu_id, path, count);
		ret = 0;
	} else {
		if (access(path, R_OK) == 0)
			printf("[gen] onu %u : %s is not valid, doing MIB upload\n", onu_id, path);
		ret = gen_mib_upload_run(portid, onu_id, mem, mem_len, path);
	}
	pthread_mutex_unlock(&g_mib_file_mu);
	return ret;
}

/*
 * Analyse the stored MIB and send the 12 VEIP operations for this ONU.
 * Returns 0 if every operation was acknowledged, -1 otherwise.
 */
static int omci_veip_generate_apply(uint32_t portid, uint8_t onu_id,
				    uint16_t alloc_id, uint16_t gem_id,
				    const char *serial_hex)
{
	uint16_t *inst = NULL, *tmp = NULL;
	uint8_t *mib_mem = NULL;
	static const uint8_t row_rule_a[16] = {
		0xF8, 0x00, 0x00, 0x00,   /* filter outer: prio 15 (ignore), vid 4096 */
		0xE8, 0x00, 0x00, 0x00,   /* filter inner: prio 14 (single-tag default) */
		0x00, 0x0F, 0x00, 0x00,   /* treat outer: TTR 0 (pass-through) */
		0x00, 0x0F, 0x00, 0x04    /* treat inner: no tag add, TPID 0x8100 */
	};
	static const uint8_t row_rule_b[16] = {
		0xF8, 0x00, 0x00, 0x00,   /* filter outer: ignore */
		0xF8, 0x00, 0x00, 0x00,   /* filter inner: prio 15 = untagged */
		0x00, 0x0F, 0x00, 0x00,
		0x00, 0x0F, 0x00, 0x04
	};
	uint8_t b[8];
	uint16_t tcont = 0xFFFF, veip = 0xFFFF, bridge = GEN_ID_BRIDGE;
	uint16_t mbp_veip = 0, mbp_mapper = 0, mapper = GEN_ID_MAPPER, evtocd = 0;
	uint16_t up_q = 0, dn_q = 0, gal = GEN_ID_GAL_PROFILE;
	int have_bridge = 0, have_mapper = 0, have_evtocd = 0;
	int have_mbp_veip = 0, have_mbp_mapper = 0;
	int have_gem_ctp = 0, have_iw_tp = 0;
	int n, k, ret = -1;
	struct gen_step s;

	printf("[gen] onu %u : VEIP generate: MIB upload, analyse, configure\n", onu_id);

	inst = calloc(GEN_MAX_INST, sizeof(*inst));
	tmp  = calloc(GEN_MAX_INST, sizeof(*tmp));
	mib_mem = calloc(1, GEN_MIB_MEM_SIZE);
	if (!inst || !tmp || !mib_mem) {
		printf("[gen] onu %u : out of memory\n", onu_id);
		goto out;
	}

	/* ── MIB upload (MIB reset already done by the common pipeline) ──── */
	if (gen_mib_load_or_upload(portid, onu_id, mib_mem, GEN_MIB_MEM_SIZE, serial_hex) != 0) {
		printf("[gen] onu %u : MIB upload incomplete, VEIP not configured\n", onu_id);
		goto out;
	}

	/* ── Analyse the stored MIB ───────────────────────────────────────── */

	/*
	 * T-CONT (262): first instance in the MIB, as omci_veip_config.c does
	 * (its AllocId == 0xFFFF check is commented out). The AllocId is printed
	 * for reference only.
	 */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_TCONT, inst, GEN_MAX_INST);
	if (n < 0) {
		printf("[gen] onu %u : cannot read T-CONT instances from MIB\n", onu_id);
		goto out;
	}
	if (n == 0) {
		printf("[gen] onu %u : no T-CONT (ME 262) in MIB, VEIP not configured\n", onu_id);
		goto out;
	}
	gen_log_list(onu_id, "TCONT ME 262", n, inst);
	tcont = inst[0];
	printf("[gen] onu %u :   -> using first T-CONT 0x%04x (step 5)\n", onu_id, tcont);
	if (gen_mib_attr(portid, onu_id, OMCI_CLASSID_TCONT, tcont,
			 OMCI_ATTR_TCONT_ALLOCID, b) == 0)
		printf("[gen] onu %u : T-CONT 0x%04x (of %d) AllocId in MIB 0x%04x\n",
		       onu_id, (unsigned)tcont, n, (unsigned)gen_be(b, 2));
	else
		printf("[gen] onu %u : T-CONT 0x%04x (of %d) AllocId not in MIB\n",
		       onu_id, (unsigned)tcont, n);

	/* VEIP (329): must be in the MIB. */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_VIRTUALETHERNETINTERFACEPOINT, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "VEIP  ME 329", n, inst);
	if (n <= 0) {
		printf("[gen] onu %u : VEIP (ME 329) not found in MIB, VEIP not configured\n", onu_id);
		goto out;
	}
	veip = inst[0];
	printf("[gen] onu %u :   -> VEIP 0x%04x used as TpPointer / AssociatedMePointer\n",
	       onu_id, veip);

	/* MAC bridge service profile (45). */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_MACBRIDGESERVICEPROFILE, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "BRIDGE ME 45", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : bridge ME 45 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	if (n > 0) {
		have_bridge = 1;
		bridge = inst[0];
		printf("[gen] onu %u :   -> found, using 0x%04x\n", onu_id, bridge);
	} else {
		printf("[gen] onu %u :   -> not found, will create 0x%04x (step 1)\n", onu_id, bridge);
	}

	/* MAC bridge ports (47): TpType 11 = VEIP side, 3 = mapper side. */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_MACBRIDGEPORTCONFIGURATIONDATA, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "MBP   ME 47", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : bridge port ME 47 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	for (k = 0; k < n; k++) {
		if (gen_mib_attr(portid, onu_id, OMCI_CLASSID_MACBRIDGEPORTCONFIGURATIONDATA,
				 inst[k], OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, b) != 0) {
			printf("[gen] onu %u :   ME 47 0x%04x: TpType not in MIB record\n",
			       onu_id, (unsigned)inst[k]);
			continue;
		}
		printf("[gen] onu %u :   ME 47 0x%04x: TpType %u\n",
		       onu_id, (unsigned)inst[k], (unsigned)b[0]);
		if (b[0] == 11 && !have_mbp_veip) {
			mbp_veip = inst[k];
			have_mbp_veip = 1;
		} else if (b[0] == 3 && !have_mbp_mapper) {
			mbp_mapper = inst[k];
			have_mbp_mapper = 1;
		}
	}
	if (!have_mbp_veip)
		mbp_veip = GEN_ID_MBP_VEIP;
	if (!have_mbp_mapper)
		mbp_mapper = GEN_ID_MBP_MAPPER;
	printf("[gen] onu %u :   -> VEIP side (TpType 11): %s 0x%04x\n",
	       onu_id, have_mbp_veip ? "found" : "not found, will create", mbp_veip);
	printf("[gen] onu %u :   -> mapper side (TpType 3): %s 0x%04x\n",
	       onu_id, have_mbp_mapper ? "found" : "not found, will create", mbp_mapper);

	/* 802.1p mapper (130). */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_IEEE8021PMAPPERSERVICEPROFILE, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "MAPPER ME 130", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : mapper ME 130 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	if (n > 0) {
		have_mapper = 1;
		mapper = inst[0];
		printf("[gen] onu %u :   -> found, using 0x%04x\n", onu_id, mapper);
	} else {
		printf("[gen] onu %u :   -> not found, will create 0x%04x (step 3)\n", onu_id, mapper);
	}

	/* EVTOCD (171): one whose AssociatedMePointer is the VEIP. */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "EVTOCD ME 171", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : EVTOCD ME 171 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	for (k = 0; k < n && !have_evtocd; k++) {
		if (gen_mib_attr(portid, onu_id,
				 OMCI_CLASSID_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA, inst[k],
				 OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_ASSOCIATEDMEPOINTER,
				 b) != 0) {
			printf("[gen] onu %u :   ME 171 0x%04x: AssociatedMePointer not in MIB record\n",
			       onu_id, (unsigned)inst[k]);
			continue;
		}
		printf("[gen] onu %u :   ME 171 0x%04x: AssociatedMePointer 0x%04x (VEIP 0x%04x) %s\n",
		       onu_id, (unsigned)inst[k], (unsigned)gen_be(b, 2), veip,
		       (gen_be(b, 2) == veip) ? "match" : "no match");
		if (gen_be(b, 2) == veip) {
			have_evtocd = 1;
			evtocd = inst[k];
		}
	}
	if (!have_evtocd)
		evtocd = GEN_ID_EVTOCD;
	printf("[gen] onu %u :   -> EVTOCD for VEIP: %s 0x%04x\n",
	       onu_id, have_evtocd ? "found" : "not found, will create", evtocd);

	/* Priority queues (277): upstream >= 0x8000, downstream < 0x8000. */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_PRIORITYQUEUE, tmp, GEN_MAX_INST);
	gen_log_list(onu_id, "PRIOQ ME 277", n, tmp);
	if (n < 0) {
		printf("[gen] onu %u : priority queue ME 277 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	for (k = 0; k < n; k++) {
		if (tmp[k] >= 0x8000u && !up_q) {
			up_q = tmp[k];
			printf("[gen] onu %u :   queue 0x%04x -> upstream, selected\n", onu_id, up_q);
		} else if (tmp[k] != 0 && tmp[k] < 0x8000u && !dn_q) {
			dn_q = tmp[k];
			printf("[gen] onu %u :   queue 0x%04x -> downstream, selected\n", onu_id, dn_q);
		}
	}
	if (!up_q) {
		up_q = 0x8001u;
		printf("[gen] onu %u :   no upstream queue (>= 0x8000) in MIB, default 0x%04x\n",
		       onu_id, up_q);
	}
	if (!dn_q) {
		dn_q = 0x0001u;
		printf("[gen] onu %u :   no downstream queue (< 0x8000) in MIB, default 0x%04x\n",
		       onu_id, dn_q);
	}

	/* GAL Ethernet profile (272): first in MIB, else entity 1. */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_GALETHERNETPROFILE, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "GAL   ME 272", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : GAL ME 272 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	if (n > 0) {
		gal = inst[0];
		printf("[gen] onu %u :   -> found, using 0x%04x\n", onu_id, gal);
	} else {
		printf("[gen] onu %u :   -> not found, default 0x%04x\n", onu_id, gal);
	}

	/* GEM CTP (268) and GEM IW TP (266) for this GEM port. */
	n = gen_instances(portid, onu_id, OMCI_CLASSID_GEMPORTNETWORKCTP, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "GEMCTP ME 268", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : GEM CTP ME 268 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	have_gem_ctp = gen_has(inst, n, gem_id);
	printf("[gen] onu %u :   -> GEM 0x%04x CTP %s\n", onu_id, (unsigned)gem_id,
	       have_gem_ctp ? "found (step 6 skipped)" : "not found (step 6 will create)");
	n = gen_instances(portid, onu_id, OMCI_CLASSID_GEMINTERWORKINGTERMINATIONPOINT, inst, GEN_MAX_INST);
	gen_log_list(onu_id, "GEMIW ME 266", n, inst);
	if (n < 0) {
		printf("[gen] onu %u : GEM IW TP ME 266 lookup failed, VEIP not configured\n", onu_id);
		goto out;
	}
	have_iw_tp = gen_has(inst, n, gem_id);
	printf("[gen] onu %u :   -> GEM 0x%04x IW TP %s\n", onu_id, (unsigned)gem_id,
	       have_iw_tp ? "found (step 7 skipped)" : "not found (step 7 will create)");

	printf("[gen] onu %u : IDs: bridge=0x%04x veip=0x%04x mbp_veip=0x%04x mapper=0x%04x "
	       "mbp_mapper=0x%04x evtocd=0x%04x tcont=0x%04x upQ=0x%04x dnQ=0x%04x gal=%u\n",
	       onu_id, bridge, veip, mbp_veip, mapper, mbp_mapper, evtocd, tcont,
	       up_q, dn_q, (unsigned)gal);

	/* ── Step 1: MAC bridge service profile (45), create if absent ─────── */
	if (!have_bridge) {
		printf("[gen] onu %u : step 1: ME 45 0x%04x not in MIB, creating\n", onu_id, bridge);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_MACBRIDGESERVICEPROFILE, bridge);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_SPANNINGTREEIND, 0);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_LEARNINGIND, 1);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_PORTBRIDGINGIND, 0);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_PRIORITY, 0x8000);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_MAXAGE, 0x1400);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_HELLOTIME, 0x0200);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_FORWARDDELAY, 0x0F00);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_UNKNOWNMACADDRESSDISCARD, 0);
		gs_u(&s, OMCI_ATTR_MACBRIDGESERVICEPROFILE_MACLEARNINGDEPTH, 0);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 2: MAC bridge port, VEIP side (47), create if absent ────── */
	if (!have_mbp_veip) {
		printf("[gen] onu %u : step 2: ME 47 TpType 11 not in MIB, creating 0x%04x\n",
		       onu_id, mbp_veip);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_MACBRIDGEPORTCONFIGURATIONDATA, mbp_veip);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_BRIDGEIDPOINTER, bridge);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTNUM, 1);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, 11);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPPOINTER, veip);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 3: 802.1p mapper service profile (130), create if absent ── */
	if (!have_mapper) {
		printf("[gen] onu %u : step 3: ME 130 not in MIB, creating 0x%04x\n", onu_id, mapper);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_IEEE8021PMAPPERSERVICEPROFILE, mapper);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_TPPOINTER, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY0, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY1, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY2, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY3, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY4, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY5, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY6, 0xFFFF);
		gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY7, 0xFFFF);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 4: MAC bridge port, mapper side (47), create if absent ──── */
	if (!have_mbp_mapper) {
		printf("[gen] onu %u : step 4: ME 47 TpType 3 not in MIB, creating 0x%04x\n",
		       onu_id, mbp_mapper);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_MACBRIDGEPORTCONFIGURATIONDATA, mbp_mapper);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_BRIDGEIDPOINTER, bridge);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTNUM, 2);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, 3);
		gs_u(&s, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPPOINTER, mapper);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 5: T-CONT AllocId (262) ─────────────────────────────────── */
	gs_begin(&s, GEN_STEP_SET, OMCI_CLASSID_TCONT, tcont);
	gs_u(&s, OMCI_ATTR_TCONT_ALLOCID, alloc_id);
	if (gs_send(portid, onu_id, &s)) goto out;

	/* ── Step 6: GEM port network CTP (268), create if absent ─────────── */
	if (!have_gem_ctp) {
		printf("[gen] onu %u : step 6: ME 268 0x%04x not in MIB, creating\n",
		       onu_id, (unsigned)gem_id);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_GEMPORTNETWORKCTP, gem_id);
		gs_u(&s, OMCI_ATTR_GEMPORTNETWORKCTP_PORTID, gem_id);
		gs_u(&s, OMCI_ATTR_GEMPORTNETWORKCTP_TCONTPOINTER, tcont);
		gs_u(&s, OMCI_ATTR_GEMPORTNETWORKCTP_DIRECTION, 3);
		gs_u(&s, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICMANAGEMENTPOINTERFORUPSTREAM, up_q);
		gs_u(&s, OMCI_ATTR_GEMPORTNETWORKCTP_PRIORITYQUEUEPOINTERFORDOWNSTREAM, dn_q);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 7: GEM interworking TP (266), create if absent ──────────── */
	if (!have_iw_tp) {
		printf("[gen] onu %u : step 7: ME 266 0x%04x not in MIB, creating\n",
		       onu_id, (unsigned)gem_id);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_GEMINTERWORKINGTERMINATIONPOINT, gem_id);
		gs_u(&s, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_GEMPORTNETWORKCTPCONNECTIVITYPOINTER, gem_id);
		gs_u(&s, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGOPTION, 5);
		gs_u(&s, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_SERVICEPROFILEPOINTER, mapper);
		gs_u(&s, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGTERMINATIONPOINTPOINTER, 0);
		gs_u(&s, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_GALPROFILEPOINTER, gal);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 8: mapper P-bits 0..7 -> GEM IW TP (130) ────────────────── */
	gs_begin(&s, GEN_STEP_SET, OMCI_CLASSID_IEEE8021PMAPPERSERVICEPROFILE, mapper);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY0, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY1, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY2, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY3, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY4, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY5, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY6, gem_id);
	gs_u(&s, OMCI_ATTR_IEEE8021PMAPPERSERVICEPROFILE_INTERWORKTPPOINTERFORPBITPRIORITY7, gem_id);
	if (gs_send(portid, onu_id, &s)) goto out;

	/* ── Step 9: EVTOCD (171), create if absent ───────────────────────── */
	if (!have_evtocd) {
		printf("[gen] onu %u : step 9: ME 171 not in MIB, creating 0x%04x\n", onu_id, evtocd);
		gs_begin(&s, GEN_STEP_CREATE, OMCI_CLASSID_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA, evtocd);
		gs_u(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_ASSOCIATIONTYPE, 10);
		gs_u(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_ASSOCIATEDMEPOINTER, veip);
		if (gs_send(portid, onu_id, &s)) goto out;
	}

	/* ── Step 10: EVTOCD TPIDs and downstream mode ────────────────────── */
	gs_begin(&s, GEN_STEP_SET, OMCI_CLASSID_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA, evtocd);
	gs_u(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_INPUTTPID, 0x8100);
	gs_u(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_OUTPUTTPID, 0x8100);
	gs_u(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_DOWNSTREAMMODE, 0);
	if (gs_send(portid, onu_id, &s)) goto out;

	/* ── Step 11: received-frame VLAN table, rule A (tagged) ──────────── */
	gs_begin(&s, GEN_STEP_SET, OMCI_CLASSID_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA, evtocd);
	gs_raw(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_RECEIVEDFRAMEVLANTAGGINGOPERATIONTABLE,
	       row_rule_a);
	if (gs_send(portid, onu_id, &s)) goto out;

	/* ── Step 12: received-frame VLAN table, rule B (untagged) ────────── */
	gs_begin(&s, GEN_STEP_SET, OMCI_CLASSID_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA, evtocd);
	gs_raw(&s, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_RECEIVEDFRAMEVLANTAGGINGOPERATIONTABLE,
	       row_rule_b);
	if (gs_send(portid, onu_id, &s)) goto out;

	printf("[gen] onu %u : VEIP configuration complete: 12 operations acknowledged\n", onu_id);
	ret = 0;

out:
	/* The library keeps a pointer to mib_mem once it is set; detach it
	 * before the memory is released so no later access reads freed data. */
	if (mib_mem)
		mchp_gpon_olt_omci_mib_storage_set(portid, onu_id, NULL, 0);
	free(inst);
	free(tmp);
	free(mib_mem);
	return ret;
}
/* ######################TXT############## end of VEIP generate ###################### */

/*
 * OMCI stage of one generic ONU. Registers the datapath GEM port,
 * then runs the MIB-driven VEIP configuration. Returns 0 on success, -1 on
 * failure.
 */
int discover_generic_omci_apply(onu_slot_t *slot, uint32_t portid, uint8_t onu_id,
				uint16_t datapath_alloc_id, uint16_t datapath_gem_port_id)
{
	char serial_hex[24];	/* MIB key: equipment ID, up to 20 chars + NUL */
	const char *sh = NULL;
	int gem_ret;

	/* The datapath GEM must be mapped or no traffic flows: a failure
	 * stops the stage. ALREADY_MAPPED means the mapping is present. */
	gem_ret = mchp_gpon_olt_assign_gem_port_id(portid, datapath_alloc_id,
						   datapath_gem_port_id);
	if (gem_ret != MCHP_GPON_SUCCESS && gem_ret != MCHP_GPON_GEM_ID_ALREADY_MAPPED) {
		printf("[omci ] slot %d : assign datapath gem %u to alloc %u failed (ret=0x%x)\n",
		       slot->local_id, datapath_gem_port_id, datapath_alloc_id,
		       (unsigned)gem_ret);
		return -1;
	}
	slot->dp_gem_assigned = 1;

	if (omci_read_equipment_id(portid, onu_id, serial_hex, sizeof(serial_hex)) == 0)
		sh = serial_hex;
	return omci_veip_generate_apply(portid, onu_id, datapath_alloc_id,
					datapath_gem_port_id, sh) ? -1 : 0;
}
