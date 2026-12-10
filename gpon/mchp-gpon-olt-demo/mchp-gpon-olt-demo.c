/* SPDX-License-Identifier: MIT */
/*
 * mchp-gpon-olt-demo.c
 *
 * Multi-ONU (up to 8, default 8, see --numslots) interactive version of pipeline2.
 *
 * Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
 * Author: svc-fpga-sol <svc-fpga-sol@microchip.com>
 *
 * Architecture:
 *   - main thread : owns port bring-up / tear-down and an interactive CLI.
 *                   For every "discover" command it spawns a fresh
 *                   ploam+omci thread pair that runs the PLOAM discovery /
 *                   activation followed by the OMCI VEIP configuration for
 *                   that single ONU, and waits for them to finish before
 *                   returning to the prompt.
 *   - ploam thread: (one instance per discover) discovery, activation,
 *                   ranging, password verify, key request, OMCI GEM-Port
 *                   assignment (per-ONU value).  Posts activation result
 *                   to the omci thread via a mailbox.
 *   - omci thread : (one instance per discover) waits for activation,
 *                   runs MIB reset, alloc-id / gem-port assign, VEIP OMCI
 *                   pipeline (with per-ONU alloc-id and gem-port-id patched
 *                   into the T-CONT Set and GEM Port Net CTP Create
 *                   messages).  Posts pipeline result back to main.
 *
 *   Each ONU gets its own local slot (1..N) with per-ONU IDs:
 *       onu_id                : driver-assigned (via
 *                               mchp_gpon_olt_get_available_onuid())
 *       datapath_alloc_id     = 400 + local_id     (401..416)
 *       omci_gem_port_id      = 123 + local_id     (124..139)
 *       datapath_gem_port_id  = local_id + 1       (2..17)
 *
 *   VEIP configuration is selected per ONU at activation:
 *     known ONU (equipment ID in KNOWN_ONU_EQUIPMENT_IDS):
 *                          the fixed veip_config_msgs[] frames, with the
 *                          T-CONT alloc-id and GEM Port Net CTP port id
 *                          runtime-patched per ONU (discover_known_onu.c).
 *     any other ONU: MIB reset, MIB upload and the MIB-driven
 *                          VEIP operations (discover_generic_onu.c).
 *
 *   All OMCI ME instance IDs inside the hardcoded veip_config_msgs[]
 *   are ONU-local and therefore do not need per-slot patching.
 *
 * Interactive CLI (typed to the main thread, one command per line):
 *   Run with --numslots N (1..8, default 8) to set the number of slots.
 *   discover [n]       - discover up to n ONUs one by one into free slots
 *                        (default 1). After the MIB reset and settle wait the
 *                        equipment ID selects the OMCI path: known ONU
 *                        (KNOWN_ONU_EQUIPMENT_IDS) gets the fixed VEIP frames,
 *                        any other ONU gets MIB upload + generated VEIP.
 *   displayonus        - list all local ONUs and their state
 *   deactivate <n>     - deactivate the ONU in local slot n (1..N)
 *   reboot <n>         - OMCI reboot the ONU in slot n, wait for the Reboot
 *                        Response, then deactivate it
 *   help               - print help
 *   quit               - deactivate all remaining ONUs and exit
 */
#include "mchp-gpon-olt-demo.h"

/* Set from the signal handler; see g_quit_requested in the header. */
volatile sig_atomic_t g_quit_requested = 0;

/* Only async-signal-safe work here: set the flag. The CLI loop, which is
 * blocked in fgets(), returns with EINTR and runs the normal quit path. */
static void quit_signal_handler(int sig)
{
	(void)sig;
	g_quit_requested = 1;
}

/* Install SIGINT and SIGTERM handlers without SA_RESTART, so a blocked
 * read on stdin is interrupted instead of being restarted. */
static void install_quit_handlers(void)
{
	struct sigaction sa;

	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = quit_signal_handler;
	sigemptyset(&sa.sa_mask);
	sa.sa_flags = 0;
	sigaction(SIGINT, &sa, NULL);
	sigaction(SIGTERM, &sa, NULL);
}

/* Log file names; set from --ploam-log=FILE and --omci-log=FILE.
 * NULL (option not given) keeps that category on the console. */
static const char *g_ploam_log_path = NULL;
static const char *g_omci_log_path  = NULL;

/* Accepts --ploam-log=FILE and --omci-log=FILE. Returns 1 if arg is one. */
static int log_option(const char *arg)
{
	if (strncmp(arg, "--ploam-log=", 12) == 0) {
		g_ploam_log_path = arg + 12;
		return 1;
	}
	if (strncmp(arg, "--omci-log=", 11) == 0) {
		g_omci_log_path = arg + 11;
		return 1;
	}
	return 0;
}

/*
 * Send every library PLOAM message to the --ploam-log file and every OMCI
 * message to the --omci-log file (append mode). A category whose option was
 * not given stays on the console. The library dup()s each descriptor, so they
 * are closed here.
 */
static void log_redirect_setup(void)
{
	static const struct {
		enum mchp_gpon_log_cat cat;
		const char **path;
	} files[] = {
		{ MCHP_GPON_LOG_PLOAM, &g_ploam_log_path },
		{ MCHP_GPON_LOG_OMCI,  &g_omci_log_path },
	};
	unsigned int i;
	int fd;

	for (i = 0; i < sizeof(files) / sizeof(files[0]); i++) {
		if (!*files[i].path)
			continue;	/* not requested: console */
		fd = open(*files[i].path, O_WRONLY | O_CREAT | O_APPEND, 0644);
		if (fd < 0) {
			printf("log file %s: %s\n", *files[i].path, strerror(errno));
			continue;
		}
		if (mchp_gpon_olt_log_set_fd(files[i].cat, fd) != MCHP_GPON_SUCCESS)
			printf("log redirect to %s failed\n", *files[i].path);
		close(fd);
	}
}

/* Active slot count, set by --numslots (1..MAX_ONUS). */
int g_num_slots = DEFAULT_NUM_SLOTS;

static void usage(const char *prog)
{
	fprintf(stderr,
		"Usage: %s [--numslots N] [--ploam-log=FILE] [--omci-log=FILE]\n"
		"  --numslots N        number of ONU slots, 1..%d (default %d)\n"
		"  --ploam-log=FILE    PLOAM TX/RX trace file (default: console)\n"
		"  --omci-log=FILE     OMCI TX/RX trace file (default: console)\n",
		prog, MAX_ONUS, DEFAULT_NUM_SLOTS);
}

/* Parse command line. Accepts "--numslots N" and "--numslots=N".
 * Returns 0 on success, -1 on invalid usage. */
static int parse_args(int argc, char **argv)
{
	int i;

	for (i = 1; i < argc; i++) {
		const char *val = NULL;
		char *end = NULL;
		long n;

		if (strcmp(argv[i], "--numslots") == 0) {
			if (i + 1 >= argc) {
				fprintf(stderr, "--numslots requires a value\n");
				return -1;
			}
			val = argv[++i];
		} else if (strncmp(argv[i], "--numslots=", 11) == 0) {
			val = argv[i] + 11;
		} else if (log_option(argv[i])) {
			continue;
		} else {
			fprintf(stderr, "unknown option: %s\n", argv[i]);
			return -1;
		}

		errno = 0;
		n = strtol(val, &end, 10);
		if (errno != 0 || end == val || *end != '\0' ||
		    n < 1 || n > MAX_ONUS) {
			fprintf(stderr, "--numslots: '%s' is not in 1..%d\n",
				val, MAX_ONUS);
			return -1;
		}
		g_num_slots = (int)n;
	}
	return 0;
}

int main(int argc, char **argv)
{
	uint32_t  portid[32];
	int	  np, i;
	int	  ret;

	if (parse_args(argc, argv) != 0) {
		usage(argv[0]);
		return 1;
	}
	log_redirect_setup();
	printf("[main ] ONU slots : %d\n", g_num_slots);

	np = mchp_gpon_olt_get_ports(portid, 32);
	printf("number of ports : %d\n", np);
	if (np <= 0) {
		printf("No ports detected\n");
		return 1;
	}

	for (i = 0; i < np; i++)
		printf("%02d. portid %08x\n", i, portid[i]);

	ret = mchp_gpon_olt_port_enable(portid[0]);
	if (ret != MCHP_GPON_PORT_ENABLED) {
		printf("port enable failed : %08x\n", ret);
		return 1;
	}

	if (mchp_gpon_olt_dba_start(portid[0]) != MCHP_GPON_SUCCESS) {
		printf("ERROR: start DBA failed\n");
		mchp_gpon_olt_port_disable(portid[0]);
		return 1;
	}

	/* Order matters: onu-id range must be configured before any
	 * alloc-id range (default-mgmt alloc-ids == onu-ids).
	 *
	 *   onu-ids    ONU_ID_FIRST..ONU_ID_FIRST+ONU_ID_NUM-1
	 *   alloc-IDs  SLOT_DP_ALLOC_ID(0)..SLOT_DP_ALLOC_ID(0)+N-1, num=g_num_slots
	 * Register the two non-contiguous GEM port-ID ranges separately:
	 *   range 1: datapath GEM IDs SLOT_DP_GEM_ID(0)..+N-1   (g_num_slots entries)
	 *   range 2: OMCI GEM IDs    SLOT_OMCI_GEM_ID(0)..+N-1 (g_num_slots entries) */
	ret = mchp_gpon_olt_port_set_onuid_range(portid[0], ONU_ID_FIRST, ONU_ID_NUM);
	if (ret != MCHP_GPON_ONU_ID_RANGE_SET_SUCCESS) {
		printf("ERROR: onu-id range not set : %08x\n", ret);
		goto out_dba;
	}
	ret = mchp_gpon_olt_port_clear_allocid_ranges(portid[0]);
	if (ret != MCHP_GPON_ALLOC_ID_RANGE_SET_SUCCESS) {
		printf("ERROR: clear alloc-id ranges : %08x\n", ret);
		goto out_dba;
	}
	ret = mchp_gpon_olt_port_add_allocid_range(portid[0], SLOT_DP_ALLOC_ID(0), g_num_slots);
	if (ret != MCHP_GPON_ALLOC_ID_RANGE_SET_SUCCESS) {
		printf("ERROR: alloc-id range not set : %08x\n", ret);
		goto out_dba;
	}
	ret = mchp_gpon_olt_port_clear_gem_port_id_ranges(portid[0]);
	if (ret != MCHP_GPON_GEM_ID_RANGE_SET_SUCCESS) {
		printf("ERROR: clear gem-id ranges : %08x\n", ret);
		goto out_dba;
	}
	ret = mchp_gpon_olt_port_add_gem_port_id_range(portid[0], SLOT_DP_GEM_ID(0), g_num_slots);
	if (ret != MCHP_GPON_GEM_ID_RANGE_SET_SUCCESS) {
		printf("ERROR: datapath gem-id range not set : %08x\n", ret);
		goto out_dba;
	}
	ret = mchp_gpon_olt_port_add_gem_port_id_range(portid[0], SLOT_OMCI_GEM_ID(0), g_num_slots);
	if (ret != MCHP_GPON_GEM_ID_RANGE_SET_SUCCESS) {
		printf("ERROR: OMCI gem-id range not set : %08x\n", ret);
		goto out_dba;
	}

	memset(g_slots, 0, sizeof(g_slots));

	/* Launch the Dying_Gasp worker before accepting CLI commands so
	 * the auto-deactivate pipeline is ready as soon as the first ONU
	 * is discovered. */
	dg_start(portid[0]);
	install_quit_handlers();

	cli_loop(portid[0]);

	/* Order on quit matters: stop accepting new DG events and drain
	 * the worker FIRST, then run cli_deactivate_all().  Otherwise the
	 * worker could tear down a slot concurrently with the quit-time
	 * teardown of the same slot. The DG lock stays valid until every
	 * slot has unregistered its callback, so it is destroyed last. */
	dg_stop();

	printf("[main ] Deactivating any remaining ONUs before exit\n");
	cli_deactivate_all();
	dg_destroy();

	if (mchp_gpon_olt_dba_stop(portid[0]) != MCHP_GPON_SUCCESS)
		printf("ERROR: stop DBA failed\n");
	ret = mchp_gpon_olt_port_disable(portid[0]);
	if (ret != MCHP_GPON_PORT_DISABLED)
		printf("port disable failed : %08x\n", ret);

	return 0;

out_dba:
	mchp_gpon_olt_dba_stop(portid[0]);
	mchp_gpon_olt_port_disable(portid[0]);
	return 1;
}
