/* SPDX-License-Identifier: MIT */
/*
 * discover_known_onu.c - known ONU path of "discover" (equipment ID
 * KNOWN_ONU_EQUIPMENT_IDS).
 *
 * The VEIP configuration is sent with the OMCI create / set API. Each step
 * names its ME class, instance and attribute values, the library builds the
 * frame and waits for its response. The T-CONT alloc-id and the GEM Port Net
 * CTP port ID depend on the ONU slot and are passed in as arguments.
 *
 * Steps follow the order of the former fixed frame list (see the git history
 * of this file for the byte frames).
 *
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

#define KNOWN_TIMEOUT_MS          1000

#define KNOWN_TCONT_ID            0x8000u
#define KNOWN_GEM_CTP_ID          0x0101u   /* GEM Port Net CTP and GEM IWTP */
#define KNOWN_EVTOCD_ID           0x0601u   /* ExtVlan tagging config, VEIP side */
#define KNOWN_MBP_VEIP_ID         0x0601u   /* bridge port, TpType 11 (VEIP) */
#define KNOWN_MBP_GEM_ID          0x0041u   /* bridge port, TpType 5 (GEM IWTP) */
#define KNOWN_MBP_MC_ID           0x0042u   /* bridge port, TpType 6 (multicast IWTP) */
#define KNOWN_MBP_DROP_ID         0x0043u   /* bridge port, TpType 5 (drop IWTP) */
#define KNOWN_MC_CTP_ID           0x0FFEu   /* multicast GEM port CTP and IWTP */
#define KNOWN_DROP_ID             0x0FFFu   /* drop GEM port CTP and IWTP */

/* Argument block for one create or set. Built on the caller's stack so
 * concurrent ONU threads never share state. */
#define KNOWN_MAX_ATTRS      12
#define KNOWN_MAX_ATTR_LEN   24   /* largest attribute sent: VLANFILTERLIST */

struct known_req {
	uint16_t                    inst;
	uint8_t                     num;
	int                         overflow;     /* set when an attribute could not be added */
	struct mchp_gpon_omci_attr  a[KNOWN_MAX_ATTRS];
	uint8_t                     buf[KNOWN_MAX_ATTRS][KNOWN_MAX_ATTR_LEN];   /* value storage, one per attribute */
};

static void req_begin(struct known_req *r, uint16_t inst)
{
	memset(r, 0, sizeof(*r));
	r->inst = inst;
}

/* Add an unsigned attribute; wire format is big-endian, sized by the descriptor. */
static void req_u(struct known_req *r, uint32_t desc, uint32_t value)
{
	uint32_t size = OMCI_ATTR_GET_SIZE(desc);
	uint32_t k;
	uint8_t *b;

	if (r->num >= KNOWN_MAX_ATTRS || size == 0 || size > KNOWN_MAX_ATTR_LEN) {
		r->overflow = 1;
		return;
	}
	b = r->buf[r->num];
	for (k = size; k > 0; k--) {
		b[k - 1] = (uint8_t)(value & 0xFFu);
		value >>= 8;
	}
	r->a[r->num].attr_desc = desc;
	r->a[r->num].value = b;
	r->a[r->num].value_len = (uint8_t)size;
	r->num++;
}

/* Add an attribute from raw bytes (table row or fixed-size field). */
static void req_raw(struct known_req *r, uint32_t desc, const uint8_t *src)
{
	uint32_t size = OMCI_ATTR_GET_SIZE(desc);
	uint8_t *b;

	if (r->num >= KNOWN_MAX_ATTRS || size == 0 || size > KNOWN_MAX_ATTR_LEN) {
		r->overflow = 1;
		return;
	}
	b = r->buf[r->num];
	memcpy(b, src, size);
	r->a[r->num].attr_desc = desc;
	r->a[r->num].value = b;
	r->a[r->num].value_len = (uint8_t)size;
	r->num++;
}

static int req_create(uint32_t portid, uint8_t onu_id, const struct known_req *r, const char *what)
{
	int ret;

	if (r->overflow) {
		printf("[known] onu %u : create %s not sent (attribute did not fit)\n", onu_id, what);
		return -1;
	}
	ret = mchp_gpon_olt_omci_create(portid, onu_id, r->inst, r->a, r->num, KNOWN_TIMEOUT_MS);

	if (ret != MCHP_GPON_OMCI_SUCCESS) {
		printf("[known] onu %u : create %s failed (ret=0x%x)\n", onu_id, what, (unsigned)ret);
		return -1;
	}
	return 0;
}

static int req_set(uint32_t portid, uint8_t onu_id, const struct known_req *r, const char *what)
{
	int ret;

	if (r->overflow) {
		printf("[known] onu %u : set %s not sent (attribute did not fit)\n", onu_id, what);
		return -1;
	}
	ret = mchp_gpon_olt_omci_set(portid, onu_id, r->inst, r->a, r->num, KNOWN_TIMEOUT_MS);

	if (ret != MCHP_GPON_OMCI_SUCCESS) {
		printf("[known] onu %u : set %s failed (ret=0x%x)\n", onu_id, what, (unsigned)ret);
		return -1;
	}
	return 0;
}

/*
 * Known-ONU VEIP configuration. Sends the create/set steps in order and stops
 * at the first step the ONU does not acknowledge. Returns 0 when every step is
 * acknowledged, -1 otherwise. The GEM port ID is registered in the driver map
 * before the first step (non-fatal if that fails).
 */
int discover_known_omci_apply(onu_slot_t *slot, uint32_t portid, uint8_t onu_id,
			      uint16_t datapath_alloc_id, uint16_t datapath_gem_port_id)
{
	struct known_req r;
	const uint8_t row_rule_a[16] = {0xF8, 0x00, 0x00, 0x00, 0xF8, 0x00, 0x00, 0x00,
					0x00, 0x0F, 0x00, 0x00, 0x00, 0x0F, 0x00, 0x00};
	const uint8_t row_rule_b[16] = {0xF8, 0x00, 0x00, 0x00, 0xE8, 0x00, 0x00, 0x00,
					0x00, 0x0F, 0x00, 0x00, 0x00, 0x0F, 0x00, 0x00};
	const uint8_t empty_filter[24] = {0};
	int gem_ret;

	/* The datapath GEM must be mapped or no traffic flows: a failure
	 * stops the stage. ALREADY_MAPPED means the mapping is present. */
	gem_ret = mchp_gpon_olt_assign_gem_port_id(portid, datapath_alloc_id,
						   datapath_gem_port_id);
	if (gem_ret != MCHP_GPON_SUCCESS && gem_ret != MCHP_GPON_GEM_ID_ALREADY_MAPPED) {
		printf("[known] slot %d : assign datapath gem %u to alloc %u failed (ret=0x%x)\n",
		       slot->local_id, datapath_gem_port_id, datapath_alloc_id,
		       (unsigned)gem_ret);
		return -1;
	}
	slot->dp_gem_assigned = 1;

	/* 1. GAL Ethernet profile 1: max GEM payload 1600 */
	req_begin(&r, 0x0001);
	req_u(&r, OMCI_ATTR_GALETHERNETPROFILE_MAXIMUMGEMPAYLOADSIZE, 1600);
	if (req_create(portid, onu_id, &r, "GAL Ethernet profile")) return -1;

	/* 2. ExtVlan tagging operation config 0x0601: association type 10, mapper to VEIP 0x0601 */
	req_begin(&r, KNOWN_EVTOCD_ID);
	req_u(&r, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_ASSOCIATIONTYPE, 0x0A);
	req_u(&r, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_ASSOCIATEDMEPOINTER, 0x0601);
	req_u(&r, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_ENHANCEDMODE, 0);
	if (req_create(portid, onu_id, &r, "ExtVlan tagging config")) return -1;

	/* 3. MAC bridge service profile 1 */
	req_begin(&r, 0x0001);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_SPANNINGTREEIND, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_LEARNINGIND, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_PORTBRIDGINGIND, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_PRIORITY, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_MAXAGE, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_HELLOTIME, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_FORWARDDELAY, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_UNKNOWNMACADDRESSDISCARD, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGESERVICEPROFILE_MACLEARNINGDEPTH, 0);
	if (req_create(portid, onu_id, &r, "MAC bridge service profile")) return -1;

	/* 4. MAC bridge port 1 -> VEIP (TpType 11) */
	req_begin(&r, KNOWN_MBP_VEIP_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_BRIDGEIDPOINTER, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTNUM, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, 0x0B);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPPOINTER, 0x0601);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPRIORITY, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPATHCOST, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTSPANNINGTREEIND, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED1, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED2, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_MACLEARNINGDEPTH, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_LASPIDPOINTER, 0);
	if (req_create(portid, onu_id, &r, "MAC bridge port (VEIP)")) return -1;

	/* 5. T-CONT alloc-id (per slot) */
	req_begin(&r, KNOWN_TCONT_ID);
	req_u(&r, OMCI_ATTR_TCONT_ALLOCID, datapath_alloc_id);
	if (req_set(portid, onu_id, &r, "T-CONT alloc-id")) return -1;

	/* 6. GEM Port Net CTP (per slot port ID) on T-CONT 0x8000 */
	req_begin(&r, KNOWN_GEM_CTP_ID);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_PORTID, datapath_gem_port_id);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TCONTPOINTER, KNOWN_TCONT_ID);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_DIRECTION, 3);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICMANAGEMENTPOINTERFORUPSTREAM, 0x8000);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICDESCRIPTORPROFILEPOINTERFORUPSTREAM, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_PRIORITYQUEUEPOINTERFORDOWNSTREAM, 0x0601);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICDESCRIPTORPROFILEPOINTERFORDOWNSTREAM, 0);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_ENCRYPTIONKEYRING, 0);
	if (req_create(portid, onu_id, &r, "GEM Port Net CTP")) return -1;

	/* 7. GEM interworking TP 0x0101 (GAL profile 1, mapper service profile 1) */
	req_begin(&r, KNOWN_GEM_CTP_ID);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_GEMPORTNETWORKCTPCONNECTIVITYPOINTER, KNOWN_GEM_CTP_ID);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGOPTION, 1);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_SERVICEPROFILEPOINTER, 1);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGTERMINATIONPOINTPOINTER, 0);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_GALPROFILEPOINTER, 1);
	if (req_create(portid, onu_id, &r, "GEM interworking TP")) return -1;

	/* 8. MAC bridge port 0x41 -> GEM IWTP 0x0101 */
	req_begin(&r, KNOWN_MBP_GEM_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_BRIDGEIDPOINTER, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTNUM, 0x41);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, 5);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPPOINTER, KNOWN_GEM_CTP_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPRIORITY, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPATHCOST, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTSPANNINGTREEIND, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED1, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED2, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_MACLEARNINGDEPTH, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_LASPIDPOINTER, 0);
	if (req_create(portid, onu_id, &r, "MAC bridge port (GEM)")) return -1;

	/* 9. VLAN tagging filter data for port 0x41: empty filter */
	req_begin(&r, KNOWN_MBP_GEM_ID);
	req_raw(&r, OMCI_ATTR_VLANTAGGINGFILTERDATA_VLANFILTERLIST, empty_filter);
	req_u(&r, OMCI_ATTR_VLANTAGGINGFILTERDATA_FORWARDOPERATION, 0);
	req_u(&r, OMCI_ATTR_VLANTAGGINGFILTERDATA_NUMBEROFENTRIES, 0);
	if (req_create(portid, onu_id, &r, "VLAN tagging filter")) return -1;

	/* 10-11. Received-frame VLAN tagging operation table rows, rules A and B */
	req_begin(&r, KNOWN_EVTOCD_ID);
	req_raw(&r, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_RECEIVEDFRAMEVLANTAGGINGOPERATIONTABLE, row_rule_a);
	if (req_set(portid, onu_id, &r, "ExtVlan RX table rule A")) return -1;

	req_begin(&r, KNOWN_EVTOCD_ID);
	req_raw(&r, OMCI_ATTR_EXTENDEDVLANTAGGINGOPERATIONCONFIGURATIONDATA_RECEIVEDFRAMEVLANTAGGINGOPERATIONTABLE, row_rule_b);
	if (req_set(portid, onu_id, &r, "ExtVlan RX table rule B")) return -1;

	/* 12. Multicast GEM port CTP 0x0FFE and multicast IWTP 0x0FFE */
	req_begin(&r, KNOWN_MC_CTP_ID);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_PORTID, KNOWN_MC_CTP_ID);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TCONTPOINTER, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_DIRECTION, 2);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICMANAGEMENTPOINTERFORUPSTREAM, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICDESCRIPTORPROFILEPOINTERFORUPSTREAM, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_PRIORITYQUEUEPOINTERFORDOWNSTREAM, 0x0601);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICDESCRIPTORPROFILEPOINTERFORDOWNSTREAM, 0);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_ENCRYPTIONKEYRING, 0);
	if (req_create(portid, onu_id, &r, "multicast GEM port CTP")) return -1;

	req_begin(&r, KNOWN_MC_CTP_ID);
	req_u(&r, OMCI_ATTR_MULTICASTGEMINTERWORKINGTERMINATIONPOINT_GEMPORTNETWORKCTPCONNECTIVITYPOINTER, KNOWN_MC_CTP_ID);
	req_u(&r, OMCI_ATTR_MULTICASTGEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGOPTION, 1);
	req_u(&r, OMCI_ATTR_MULTICASTGEMINTERWORKINGTERMINATIONPOINT_SERVICEPROFILEPOINTER, 1);
	req_u(&r, OMCI_ATTR_MULTICASTGEMINTERWORKINGTERMINATIONPOINT_NOTUSED1, 0);
	req_u(&r, OMCI_ATTR_MULTICASTGEMINTERWORKINGTERMINATIONPOINT_GALPROFILEPOINTER, 1);
	req_u(&r, OMCI_ATTR_MULTICASTGEMINTERWORKINGTERMINATIONPOINT_NOTUSED2, 0);
	if (req_create(portid, onu_id, &r, "multicast GEM IWTP")) return -1;

	/* 13. MAC bridge port 0x42 -> multicast IWTP 0x0FFE */
	req_begin(&r, KNOWN_MBP_MC_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_BRIDGEIDPOINTER, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTNUM, 0x42);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, 6);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPPOINTER, KNOWN_MC_CTP_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPRIORITY, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPATHCOST, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTSPANNINGTREEIND, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED1, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED2, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_MACLEARNINGDEPTH, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_LASPIDPOINTER, 0);
	if (req_create(portid, onu_id, &r, "MAC bridge port (multicast)")) return -1;

	/* 14. Drop GEM port CTP 0x0FFF and interworking TP 0x0FFF */
	req_begin(&r, KNOWN_DROP_ID);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_PORTID, KNOWN_DROP_ID);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TCONTPOINTER, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_DIRECTION, 2);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICMANAGEMENTPOINTERFORUPSTREAM, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICDESCRIPTORPROFILEPOINTERFORUPSTREAM, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_PRIORITYQUEUEPOINTERFORDOWNSTREAM, 0xFFFF);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_TRAFFICDESCRIPTORPROFILEPOINTERFORDOWNSTREAM, 0);
	req_u(&r, OMCI_ATTR_GEMPORTNETWORKCTP_ENCRYPTIONKEYRING, 0);
	if (req_create(portid, onu_id, &r, "drop GEM port CTP")) return -1;

	req_begin(&r, KNOWN_DROP_ID);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_GEMPORTNETWORKCTPCONNECTIVITYPOINTER, KNOWN_DROP_ID);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGOPTION, 6);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_SERVICEPROFILEPOINTER, 0);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_INTERWORKINGTERMINATIONPOINTPOINTER, 0);
	req_u(&r, OMCI_ATTR_GEMINTERWORKINGTERMINATIONPOINT_GALPROFILEPOINTER, 0xFFFF);
	if (req_create(portid, onu_id, &r, "drop GEM IWTP")) return -1;

	/* 15. MAC bridge port 0x43 -> drop IWTP 0x0FFF */
	req_begin(&r, KNOWN_MBP_DROP_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_BRIDGEIDPOINTER, 1);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTNUM, 0x43);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPTYPE, 5);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_TPPOINTER, KNOWN_DROP_ID);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPRIORITY, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTPATHCOST, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_PORTSPANNINGTREEIND, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED1, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_DEPRECATED2, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_MACLEARNINGDEPTH, 0);
	req_u(&r, OMCI_ATTR_MACBRIDGEPORTCONFIGURATIONDATA_LASPIDPOINTER, 0);
	if (req_create(portid, onu_id, &r, "MAC bridge port (drop)")) return -1;

	printf("[known] onu %u : known-ONU VEIP configuration complete\n", onu_id);
	return 0;
}
