/* SPDX-License-Identifier: MIT */
/*
 * cli.c - interactive command loop and the non-OMCI commands
 * (help, displayonus, bandwidth, deactivate, reboot, version).
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 */
#include "mchp-gpon-olt-demo.h"

/* ================================================================== */
/* Interactive CLI                                                     */
/* ================================================================== */

/* Print the version of every SDK component: kernel module and libraries. */
static void print_sdk_version(uint32_t portid)
{
	const char *kver = mchp_gpon_olt_get_kernel_version(portid);

	if (kver)
		printf("kernel  : %s\n", kver);
	else
		printf("kernel  : not available (%s)\n", strerror(errno));
	printf("libploam: %s\n", mchp_gpon_olt_get_version());
	printf("libomci : %s\n", mchp_gpon_olt_omci_get_version());
	printf("libdba  : %s\n", mchp_gpon_olt_dba_get_version());
}

static void cli_help(void)
{
	printf("\nCommands:\n");
	printf("  discover [n] [--ignore-password | --password=<%d chars>]\n", PLOAM_PASSWORD_LEN);
	printf("                     - discover up to n ONUs one by one (default 1, max %d)\n",
	       g_num_slots);
	printf("                       --ignore-password skips the PLOAM password verify\n");
	printf("                       --password=STR    verify with STR instead of the default (not with --ignore-password)\n");
	printf("                       after MIB reset, equipment ID HSGQ-X410DW or 1K14B selects the\n");
	printf("                       fixed VEIP frames, any other ONU gets MIB upload + generated VEIP\n");
	printf("  displayonus        - list all local ONUs\n");
	printf("  stats <n>          - PLOAM and OMCI message counters of ONU slot n\n");
	printf("  version            - SDK version: kernel, libploam, libomci, libdba\n");
	printf("  deactivate <n>     - deactivate local ONU slot n (1..%d)\n", g_num_slots);
	printf("  reboot <n>         - OMCI reboot ONU slot n, wait for response, then deactivate\n");
	printf("  bandwidth <n>      - show current datapath bandwidth of ONU slot n (bps)\n");
	printf("  setbandwidth <n> <val>\n");
	printf("                     - set datapath bandwidth for ONU slot n (max 100 Mbps)\n");
	printf("                       val examples: 100000, 100000bps, 1000K, 1Kbps, 1M, 1Mbps\n");
	printf("  omcc <n>           - read OMCC version (code point) of ONU slot n via OMCI Get\n");
	printf("  identity <n>       - print ONU version, equipment ID and model name (OMCI Get)\n");
	printf("  aes <n>            - check AES-128 encryption support of ONU slot n (SecurityCapability)\n");
	printf("  map                - show ONU / alloc-ID / GEM-ID mapping table\n");
	printf("  mibupload <n>      - upload ONU slot n MIB into application memory\n");
	printf("  help               - show this help\n");
	printf("  quit               - deactivate all ONUs and exit\n\n");
}

static void cli_display_onus(void)
{
	int i;

	pthread_mutex_lock(&g_slots_lock);
	printf("\n Local ONUs:\n");
	printf(" %-5s %-8s %-24s %-12s %-10s %-12s %-10s %-10s %-20s %-6s %-16s\n",
	       "slot", "onu_id", "serial",
	       "dp_alloc_id", "dp_gem_id", "omci_gem_id",
	       "rtd_bits", "eqd_bits",
	       "state", "omci", "bw_bps");
	printf(" ---------------------------------------------------------------------------------------------------------------------------------\n");
	for (i = 0; i < g_num_slots; i++) {
		onu_slot_t *s = &g_slots[i];
		char serstr[32] = "-";
		char bwstr[32]  = "-";
		char rtdstr[16] = "-";
		char eqdstr[16] = "-";
		uint32_t rtd = 0, eqd = 0;

		if (!s->in_use) {
			printf(" %-5d %-8s %-24s %-12s %-10s %-12s %-10s %-10s %-20s %-6s %-16s\n",
			       i + 1, "-", "-", "-", "-", "-", "-", "-", "FREE", "-", "-");
			continue;
		}
		if (mchp_gpon_olt_get_rtd(s->portid, s->onu_id, &rtd) == MCHP_GPON_SUCCESS)
			snprintf(rtdstr, sizeof(rtdstr), "%u", (unsigned)rtd);
		if (mchp_gpon_olt_get_eqd(s->portid, s->onu_id, &eqd) == MCHP_GPON_SUCCESS)
			snprintf(eqdstr, sizeof(eqdstr), "%u", (unsigned)eqd);
		if (s->have_serial) {
			snprintf(serstr, sizeof(serstr),
				 "%02x%02x%02x%02x%02x%02x%02x%02x",
				 (uint8_t)s->serial[0], (uint8_t)s->serial[1],
				 (uint8_t)s->serial[2], (uint8_t)s->serial[3],
				 (uint8_t)s->serial[4], (uint8_t)s->serial[5],
				 (uint8_t)s->serial[6], (uint8_t)s->serial[7]);
		}
		if (s->datapath_dba_created && s->datapath_fbw) {
			/* datapath_fbw is in bytes/sec; show in bps */
			uint64_t bps = (uint64_t)s->datapath_fbw * 8ull;
			snprintf(bwstr, sizeof(bwstr), "%llu",
				 (unsigned long long)bps);
		}
		printf(" %-5d %-8u %-24s %-12u %-10u %-12u %-10s %-10s %-20s %-6s %-16s\n",
		       s->local_id, s->onu_id, serstr,
		       s->datapath_alloc_id, s->datapath_gem_port_id,
		       s->omci_gem_port_id, rtdstr, eqdstr,
		       slot_state_name(s->state),
		       s->state == ONU_SLOT_ACTIVE ? "up" :
		       s->state == ONU_SLOT_ACTIVE_PLOAM_ONLY ? "down" : "-",
		       bwstr);
	}
	printf("\n");
	pthread_mutex_unlock(&g_slots_lock);
}

/* Trim trailing/leading whitespace in-place */
static char *str_trim(char *s)
{
	char *e;
	while (*s && isspace((unsigned char)*s))
		s++;
	if (!*s)
		return s;
	e = s + strlen(s) - 1;
	while (e > s && isspace((unsigned char)*e))
		*e-- = '\0';
	return s;
}

/*
 * Parse a user-supplied bandwidth string into a bits-per-second value.
 *
 * Accepted forms (case-insensitive, optional trailing "bps"):
 *   "100000"       -> 100000 bps
 *   "100000bps"    -> 100000 bps
 *   "1000K"        -> 1,000,000 bps (K = kilo = *1000)
 *   "1000Kbps"     -> 1,000,000 bps
 *   "1M"           -> 1,000,000 bps
 *   "1Mbps"        -> 1,000,000 bps
 *   "100M"         -> 100,000,000 bps
 *
 * Returns 0 on success and stores the parsed value in *bps_out; returns -1
 * on parse error (and prints a message).
 */
static int parse_bandwidth_bps(const char *in, uint64_t *bps_out)
{
	char   buf[64];
	size_t n;
	char  *endp;
	unsigned long long val;
	uint64_t mult = 1;

	if (!in || !*in) {
		printf("[bw   ] empty bandwidth value\n");
		return -1;
	}

	/* copy & lowercase into a local buffer */
	n = strlen(in);
	if (n >= sizeof(buf)) {
		printf("[bw   ] bandwidth value too long: '%s'\n", in);
		return -1;
	}
	for (size_t i = 0; i < n; i++)
		buf[i] = (char)tolower((unsigned char)in[i]);
	buf[n] = '\0';

	/* strip trailing "bps" if present */
	if (n >= 3 && strcmp(buf + n - 3, "bps") == 0) {
		buf[n - 3] = '\0';
		n -= 3;
	}
	if (n == 0) {
		printf("[bw   ] missing numeric part in bandwidth value\n");
		return -1;
	}

	/* trailing unit suffix: k / m / g */
	switch (buf[n - 1]) {
	case 'k': mult = 1000ull;             buf[n - 1] = '\0'; break;
	case 'm': mult = 1000000ull;          buf[n - 1] = '\0'; break;
	case 'g': mult = 1000000000ull;       buf[n - 1] = '\0'; break;
	default:
		if (!isdigit((unsigned char)buf[n - 1])) {
			printf("[bw   ] unknown bandwidth unit in '%s' (use bps, K, M, G)\n",
			       in);
			return -1;
		}
		break;
	}

	errno = 0;
	val = strtoull(buf, &endp, 10);
	if (errno != 0 || endp == buf || *endp != '\0') {
		printf("[bw   ] invalid bandwidth number: '%s'\n", in);
		return -1;
	}

	/* Reject before multiplying: a product above UINT64_MAX wraps and could
	 * land under the bandwidth cap (e.g. "18446744073709552k" -> 384 bps). */
	if ((uint64_t)val > UINT64_MAX / mult) {
		printf("[bw   ] bandwidth value too large: '%s'\n", in);
		return -1;
	}
	*bps_out = (uint64_t)val * mult;
	return 0;
}

static void cli_bandwidth_show(int local_id)
{
	slot_snapshot_t snap;
	uint32_t    fbw_bps;
	uint64_t    bps;

	if (slot_snapshot(local_id, &snap) != 0) {
		printf("[bw   ] No active ONU at slot %d\n", local_id);
		return;
	}
	if (!snap.datapath_dba_created) {
		printf("[bw   ] slot %d : datapath DBA profile not yet created\n",
		       local_id);
		return;
	}

	fbw_bps = snap.datapath_fbw;	/* bytes/sec */
	bps     = (uint64_t)fbw_bps * 8ull;
	printf("[bw   ] slot %d : datapath DBA profile id=%d\n",
	       local_id, snap.datapath_dba_profile_id);
	printf("[bw   ] slot %d : fixed bandwidth = %u bytes/s = %llu bps (%.3f Mbps)\n",
	       local_id, fbw_bps, (unsigned long long)bps, bps / 1000000.0);
}

static void cli_bandwidth_set(int local_id, const char *value)
{
	slot_snapshot_t snap;
	uint64_t    bps;
	uint32_t    bytes_per_sec;

	if (slot_snapshot(local_id, &snap) != 0) {
		printf("[bw   ] No active ONU at slot %d\n", local_id);
		return;
	}

	if (parse_bandwidth_bps(value, &bps) != 0)
		return;

	if (bps == 0) {
		printf("[bw   ] bandwidth must be greater than 0\n");
		return;
	}
	if (bps > (uint64_t)DATAPATH_MAX_BW_BITS_PER_SEC) {
		printf("[bw   ] requested %llu bps exceeds hard cap of %u bps (100 Mbps)\n",
		       (unsigned long long)bps, DATAPATH_MAX_BW_BITS_PER_SEC);
		return;
	}

	/* API expects bytes/sec; round down. */
	bytes_per_sec = (uint32_t)(bps / 8ull);
	if (bytes_per_sec == 0) {
		printf("[bw   ] %llu bps rounds to 0 bytes/sec, refusing\n",
		       (unsigned long long)bps);
		return;
	}

	printf("[bw   ] slot %d : setting bandwidth to %llu bps (%u bytes/s)\n",
	       local_id, (unsigned long long)bps, bytes_per_sec);

	/* slot_set_datapath_fbw() re-checks that the slot still holds snap.onu_id. */
	if (slot_set_datapath_fbw(local_id, snap.onu_id, bytes_per_sec) == 0)
		printf("[bw   ] slot %d : bandwidth updated OK\n", local_id);
	else
		printf("[bw   ] slot %d : bandwidth update FAILED\n", local_id);
}

static void cli_deactivate(int local_id)
{
	slot_snapshot_t snap;

	if (slot_snapshot(local_id, &snap) != 0) {
		printf("[main ] No active ONU at slot %d\n", local_id);
		return;
	}
	slot_deactivate_by_id(local_id, snap.onu_id);
}

void cli_deactivate_all(void)
{
	int i;

	for (i = 0; i < g_num_slots; i++) {
		if (g_slots[i].in_use)
			slot_deactivate(&g_slots[i]);
	}
}

/* How long to wait for the ONU's OMCI Reboot Response before deactivating. */
#define OMCI_REBOOT_TIMEOUT_MS 5000

/*
 * OMCI ONU-G reboot for a slot: send the reboot request (condition 0,
 * unconditional), wait for the ONU's Reboot Response, then run the normal
 * slot deactivation (same as "deactivate <n>").
 */
static void cli_reboot(int local_id)
{
	slot_snapshot_t snap;
	int ret;

	if (slot_snapshot(local_id, &snap) != 0) {
		printf("[main ] No active ONU at slot %d\n", local_id);
		return;
	}

	/* No lock is held during the OMCI wait. The ONU ID is taken from the
	 * snapshot; deactivate below re-checks it. */
	printf("[reboot] slot %d : OMCI reboot, waiting for Reboot Response\n", local_id);
	ret = mchp_gpon_olt_omci_reboot(snap.portid, snap.onu_id, 0,
					OMCI_REBOOT_TIMEOUT_MS);
	if (ret == MCHP_GPON_OMCI_SUCCESS)
		printf("[reboot] slot %d : ONU acknowledged reboot, deactivating\n", local_id);
	else
		printf("[reboot] slot %d : no successful Reboot Response, deactivating anyway\n", local_id);

	slot_deactivate_by_id(local_id, snap.onu_id);
}

#define INPUT_SIZE 128
void cli_loop(uint32_t portid)
{
	char  input[INPUT_SIZE];
	char *cmd, *arg, *saveptr;

	cli_help();

	for (;;) {
		printf("gpon> ");
		fflush(stdout);
		if (fgets(input, sizeof(input), stdin) == NULL) {
			if (g_quit_requested) {
				printf("\n[main ] signal received, shutting down\n");
				break;
			}
			printf("\n[main ] EOF on stdin\n");
			break;
		}
		if (g_quit_requested) {
			printf("\n[main ] signal received, shutting down\n");
			break;
		}

		char *line = str_trim(input);
		if (*line == '\0')
			continue;

		cmd = strtok_r(line, " \t", &saveptr);
		if (!cmd)
			continue;

		if (strcmp(cmd, "discover") == 0) {
			int dn = 1, ignore_pw = 0, bad = 0;
			const char *pw = NULL;
			char *rest;

			/* discover [n] [--ignore-password | --password=<10 chars>], any order */
			while ((arg = strtok_r(NULL, " \t", &saveptr)) != NULL) {
				if (strcmp(arg, "--ignore-password") == 0) {
					ignore_pw = 1;
				} else if (strncmp(arg, "--password=", 11) == 0) {
					size_t l;

					pw = arg + 11;
					/* tolerate surrounding quotes: --password="abc..." */
					if (*pw == '"' || *pw == '\'') {
						l = strlen(pw);
						if (l >= 2 && pw[l - 1] == pw[0]) {
							arg[11 + l - 1] = '\0';
							pw++;
						}
					}
					l = strlen(pw);
					if (!ploam_password_valid(pw)) {
						/* report length and direction only; never echo the password */
						printf("discover: --password has %zu characters, must be exactly %d (%s)\n",
						       l, PLOAM_PASSWORD_LEN,
						       l < PLOAM_PASSWORD_LEN ? "too short" : "too long");
						bad = 2;
						break;
					}
				} else if (isdigit((unsigned char)arg[0])) {
					dn = (int)strtol(arg, &rest, 10);
					if (*rest != '\0')
						bad = 1;
				} else {
					bad = 1;
				}
				if (bad)
					break;
			}
			if (!bad && ignore_pw && pw) {
				printf("discover: --ignore-password and --password are mutually exclusive\n");
				continue;
			}
			if (bad == 2)
				continue;
			if (bad || dn < 1 || dn > g_num_slots) {
				printf("Usage: discover [n] [--ignore-password | --password=<%d chars>]  (n = 1..%d)\n",
				       PLOAM_PASSWORD_LEN, g_num_slots);
				continue;
			}
			cli_discover(portid, dn, ignore_pw, pw);
		} else if (strcmp(cmd, "displayonus") == 0) {
			cli_display_onus();
		} else if (strcmp(cmd, "deactivate") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: deactivate <slot 1..%d>\n",
				       g_num_slots);
				continue;
			}
			cli_deactivate(atoi(arg));
		} else if (strcmp(cmd, "reboot") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: reboot <slot 1..%d>\n", g_num_slots);
				continue;
			}
			cli_reboot(atoi(arg));
			} else if (strcmp(cmd, "bandwidth") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: bandwidth <slot 1..%d>\n",
				       g_num_slots);
				continue;
			}
			cli_bandwidth_show(atoi(arg));
		} else if (strcmp(cmd, "setbandwidth") == 0) {
			char *slot_arg = strtok_r(NULL, " \t", &saveptr);
			char *bw_arg   = strtok_r(NULL, " \t", &saveptr);
			if (!slot_arg || !bw_arg) {
				printf("Usage: setbandwidth <slot 1..%d> <value>\n",
				       g_num_slots);
				printf("  value examples: 100000, 100000bps, 1000K, 1Kbps, 1M, 1Mbps\n");
				printf("  maximum: 100 Mbps\n");
				continue;
			}
			cli_bandwidth_set(atoi(slot_arg), bw_arg);
		} else if (strcmp(cmd, "map") == 0) {
			print_onu_map(portid);
		} else if (strcmp(cmd, "stats") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: stats <n>  (n = 1..%d)\n", g_num_slots);
				continue;
			}
			cli_stats(atoi(arg));
		} else if (strcmp(cmd, "aes") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: aes <slot 1..%d>\n", g_num_slots);
				continue;
			}
			cli_aes(atoi(arg));
		} else if (strcmp(cmd, "identity") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: identity <slot 1..%d>\n", g_num_slots);
				continue;
			}
			cli_identity(atoi(arg));
		} else if (strcmp(cmd, "omcc") == 0 ||
			   strcmp(cmd, "mibupload") == 0) {
			arg = strtok_r(NULL, " \t", &saveptr);
			if (!arg) {
				printf("Usage: %s <slot 1..%d>\n", cmd, g_num_slots);
				continue;
			}
			if (strcmp(cmd, "omcc") == 0)
				cli_omcc(atoi(arg));
			else
				cli_mibupload(atoi(arg));
		} else if (strcmp(cmd, "help") == 0 ||
			   strcmp(cmd, "?") == 0) {
			cli_help();
		} else if (strcmp(cmd, "version") == 0) {
			print_sdk_version(portid);
		} else if (strcmp(cmd, "quit") == 0 ||
			   strcmp(cmd, "exit") == 0) {
			break;
		} else {
			printf("Unknown command: %s (type 'help')\n", cmd);
		}
	}
}
