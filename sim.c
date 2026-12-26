/*
 * MAC Protocol Simulation in an Autonomous Port Network
 * Student ID: 150240007
 *
 * Implements:
 *   1. Slotted ALOHA (fixed attempt probability p = 0.5 per non-empty node)
 *   2. Priority-Based TDMA (14-slot frame: cranes get 2 slots, AGVs get 1 slot)
 *   3. Bonus: Simplified Slotted CSMA with Binary Exponential Backoff (CSMA-BEB)
 *
 * Bonus CSMA-BEB assumptions:
 *   - One 128-byte packet takes 0.512 ms over 2 Mbps, leaving 0.488 ms in a 1 ms slot.
 *   - We model CSMA_MINI_SLOTS = 8 carrier-sensing mini-slots of 50 us each
 *     (0.400 ms total contention window overhead, each > 10 us propagation delay at 3 km).
 *   - Perfect carrier sensing is assumed at the mini-slot boundary (hidden terminals ignored
 *     for the bonus protocol so carrier sensing can prevent non-tied collisions).
 *   - Each ready node (queue non-empty, backoff_slots == 0) picks a random sensing mini-slot
 *     uniformly in [0, CSMA_MINI_SLOTS - 1]. Nodes choosing a later mini-slot sense the
 *     channel busy and defer without changing their backoff state.
 *   - If exactly one node picks the earliest mini-slot, it transmits successfully and resets
 *     its backoff stage/counter. If two or more nodes tie on the earliest mini-slot, they
 *     collide; packets remain in queue and each colliding node picks a uniform backoff
 *     in [0, CW - 1], where CW = min(CSMA_CW_MAX, CSMA_CW_MIN << backoff_stage), then
 *     increments backoff_stage up to CSMA_MAX_STAGE.
 *
 * Reproducibility seeds:
 *   - Pre-generated arrival table seed : 150240007u (STUDENT_ID)
 *   - Slotted ALOHA attempt RNG seed   : 150240008u (STUDENT_ID + 1u)
 *   - Bonus CSMA-BEB RNG seed          : 150240009u (STUDENT_ID + 2u)
 *
 * Compile:
 *   gcc -std=c11 -Wall -Wextra -Wpedantic -Werror sim.c -o sim
 */

#include <stdio.h>
#include <stdlib.h>

/* ---- Reproducibility Seeds ---- */
#define STUDENT_ID      150240007u
#define ALOHA_SEED      (STUDENT_ID + 1u)
#define CSMA_SEED       (STUDENT_ID + 2u)

/* ---- System Parameters (from Project Guide) ---- */
#define NUM_AGV         10
#define NUM_CRANE       2
#define NUM_NODES       (NUM_AGV + NUM_CRANE)
#define QUEUE_CAPACITY  10
#define TOTAL_SLOTS     10000
#define PACKET_BYTES    128
#define SLOT_DURATION_MS 1
#define CRANE_P         0.01
#define CRANE_DEADLINE_MS 15
#define ALOHA_ATTEMPT_P 0.5
#define FRAME_SIZE      14

/* ---- Bonus CSMA-BEB Parameters ---- */
#define CSMA_MINI_SLOTS 8
#define CSMA_CW_MIN     2
#define CSMA_CW_MAX     64
#define CSMA_MAX_STAGE  5

/* Required 14-slot TDMA schedule: cranes (10, 11) twice, AGVs (0..9) once. */
static const int TDMA_SCHEDULE[FRAME_SIZE] = {
    10, 11, 0, 1, 2, 3, 4,
    10, 11, 5, 6, 7, 8, 9
};

/* ---- Data Structures ---- */
typedef struct {
    int created_slot;
} Packet;

typedef struct {
    int id;                          /* 0-9: AGV; 10-11: crane */
    int is_crane;                    /* 0 = AGV, 1 = crane */
    Packet queue[QUEUE_CAPACITY];
    int count;                       /* number of waiting packets */
    int backoff_slots;               /* bonus CSMA-BEB remaining backoff slots */
    int backoff_stage;               /* bonus CSMA-BEB exponential backoff stage */
} Node;

typedef struct {
    int generated;
    int delivered;
    int dropped;
    int pending;
    int collision_slots;
    int idle_slots;
    long long total_delay_ms;
    int crane_delivered;
    int max_crane_delay_ms;
    int crane_late;
} Stats;

typedef struct {
    const char *name;
    double p_agv;
} TrafficLevel;

typedef struct {
    unsigned char data[TOTAL_SLOTS][NUM_NODES];
} ArrivalTable;

/* ---- Random Number Helpers ---- */
static double random01(void) {
    return (double)rand() / ((double)RAND_MAX + 1.0);
}

static int random_int(int bound) {
    int value = (int)(random01() * (double)bound);
    if (value >= bound) {
        value = bound - 1;
    }
    if (value < 0) {
        value = 0;
    }
    return value;
}

/* ---- Node & FIFO Queue Helpers ---- */
static void initialize_nodes(Node nodes[], int num_nodes, int num_agv) {
    for (int i = 0; i < num_nodes; i++) {
        nodes[i].id = i;
        nodes[i].is_crane = (i >= num_agv) ? 1 : 0;
        nodes[i].count = 0;
        nodes[i].backoff_slots = 0;
        nodes[i].backoff_stage = 0;
    }
}

static int enqueue(Node *node, int slot) {
    if (node->count >= QUEUE_CAPACITY) {
        return 0;
    }
    node->queue[node->count].created_slot = slot;
    node->count++;
    return 1;
}

static Packet dequeue(Node *node) {
    Packet pkt = node->queue[0];
    for (int i = 1; i < node->count; i++) {
        node->queue[i - 1] = node->queue[i];
    }
    node->count--;
    return pkt;
}

static int compute_pending(const Node nodes[], int num_nodes) {
    int total = 0;
    for (int i = 0; i < num_nodes; i++) {
        total += nodes[i].count;
    }
    return total;
}

/* ---- Statistics & Invariants ---- */
static void record_delivery(const Node *node, Packet pkt, int current_slot, Stats *stats) {
    int delay_ms = (current_slot + 1) - pkt.created_slot;
    stats->delivered++;
    stats->total_delay_ms += delay_ms;

    if (node->is_crane) {
        stats->crane_delivered++;
        if (delay_ms > stats->max_crane_delay_ms) {
            stats->max_crane_delay_ms = delay_ms;
        }
        if (delay_ms > CRANE_DEADLINE_MS) {
            stats->crane_late++;
        }
    }
}

static int verify_invariants(const Stats *stats, int total_slots) {
    int packet_ok = (stats->generated == stats->delivered + stats->dropped + stats->pending);
    int slot_ok = (total_slots == stats->delivered + stats->collision_slots + stats->idle_slots);
    return packet_ok && slot_ok;
}

/* ---- Arrival Pre-Generation (Fair Comparison) ---- */
static void make_arrivals(ArrivalTable *arrivals,
                          double p_agv,
                          double p_crane,
                          unsigned int seed) {
    srand(seed);
    for (int t = 0; t < TOTAL_SLOTS; t++) {
        for (int i = 0; i < NUM_NODES; i++) {
            double p = (i >= NUM_AGV) ? p_crane : p_agv;
            arrivals->data[t][i] = (unsigned char)(random01() < p);
        }
    }
}

/* ---- Protocol 1: Slotted ALOHA ---- */
static Stats run_aloha(const ArrivalTable *arrivals,
                       unsigned int aloha_seed) {
    Node nodes[NUM_NODES] = {0};
    Stats stats = {0};

    initialize_nodes(nodes, NUM_NODES, NUM_AGV);
    srand(aloha_seed);

    for (int t = 0; t < TOTAL_SLOTS; t++) {
        /* 1. Generate/enqueue arrivals for slot t. */
        for (int i = 0; i < NUM_NODES; i++) {
            if (arrivals->data[t][i]) {
                stats.generated++;
                if (!enqueue(&nodes[i], t)) {
                    stats.dropped++;
                }
            }
        }

        /* 2. Count all transmission attempts before removing any packet. */
        int attempts = 0;
        int sender = -1;
        for (int i = 0; i < NUM_NODES; i++) {
            if (nodes[i].count > 0 && random01() < ALOHA_ATTEMPT_P) {
                attempts++;
                sender = i;
            }
        }

        /* 3. Resolve slot and update statistics. */
        if (attempts == 0) {
            stats.idle_slots++;
        } else if (attempts == 1) {
            Packet pkt = dequeue(&nodes[sender]);
            record_delivery(&nodes[sender], pkt, t, &stats);
        } else {
            stats.collision_slots++;
        }
    }

    stats.pending = compute_pending(nodes, NUM_NODES);
    return stats;
}

/* ---- Protocol 2: Priority-Based TDMA ---- */
static Stats run_tdma(const ArrivalTable *arrivals) {
    Node nodes[NUM_NODES] = {0};
    Stats stats = {0};

    initialize_nodes(nodes, NUM_NODES, NUM_AGV);

    for (int t = 0; t < TOTAL_SLOTS; t++) {
        /* 1. Generate/enqueue arrivals for slot t. */
        for (int i = 0; i < NUM_NODES; i++) {
            if (arrivals->data[t][i]) {
                stats.generated++;
                if (!enqueue(&nodes[i], t)) {
                    stats.dropped++;
                }
            }
        }

        /* 2. Transmit only if the assigned owner has a waiting packet. */
        int sender = TDMA_SCHEDULE[t % FRAME_SIZE];
        if (nodes[sender].count > 0) {
            Packet pkt = dequeue(&nodes[sender]);
            record_delivery(&nodes[sender], pkt, t, &stats);
        } else {
            stats.idle_slots++;
        }
    }

    stats.pending = compute_pending(nodes, NUM_NODES);
    return stats;
}

/* ---- Bonus Protocol: Simplified Slotted CSMA with Binary Exponential Backoff ---- */
static Stats run_csma_beb(const ArrivalTable *arrivals,
                          unsigned int csma_seed) {
    Node nodes[NUM_NODES] = {0};
    Stats stats = {0};

    initialize_nodes(nodes, NUM_NODES, NUM_AGV);
    srand(csma_seed);

    for (int t = 0; t < TOTAL_SLOTS; t++) {
        /* 1. Generate/enqueue arrivals for slot t. */
        for (int i = 0; i < NUM_NODES; i++) {
            if (arrivals->data[t][i]) {
                int was_empty = (nodes[i].count == 0);
                stats.generated++;
                if (!enqueue(&nodes[i], t)) {
                    stats.dropped++;
                } else if (was_empty) {
                    /* New head-of-line packet starts with a fresh backoff state. */
                    nodes[i].backoff_stage = 0;
                    nodes[i].backoff_slots = 0;
                }
            }
        }

        /* 2. Backoff countdown and mini-slot carrier sensing contention. */
        int sense_slot[NUM_NODES];
        int min_sense = -1;
        for (int i = 0; i < NUM_NODES; i++) {
            sense_slot[i] = -1;
            if (nodes[i].count == 0) {
                continue;
            }
            if (nodes[i].backoff_slots > 0) {
                nodes[i].backoff_slots--;
            } else {
                sense_slot[i] = random_int(CSMA_MINI_SLOTS);
                if (min_sense == -1 || sense_slot[i] < min_sense) {
                    min_sense = sense_slot[i];
                }
            }
        }

        /* 3. Resolve slot: only nodes tied on the earliest mini-slot transmit. */
        if (min_sense == -1) {
            stats.idle_slots++;
        } else {
            int transmitters = 0;
            int winner = -1;
            for (int i = 0; i < NUM_NODES; i++) {
                if (sense_slot[i] == min_sense) {
                    transmitters++;
                    winner = i;
                }
            }

            if (transmitters == 1) {
                Packet pkt = dequeue(&nodes[winner]);
                record_delivery(&nodes[winner], pkt, t, &stats);
                nodes[winner].backoff_stage = 0;
                nodes[winner].backoff_slots = 0;
            } else {
                stats.collision_slots++;
                for (int i = 0; i < NUM_NODES; i++) {
                    if (sense_slot[i] == min_sense) {
                        int cw = CSMA_CW_MIN << nodes[i].backoff_stage;
                        if (cw > CSMA_CW_MAX) {
                            cw = CSMA_CW_MAX;
                        }
                        if (nodes[i].backoff_stage < CSMA_MAX_STAGE) {
                            nodes[i].backoff_stage++;
                        }
                        nodes[i].backoff_slots = random_int(cw);
                    }
                }
            }
        }
    }

    stats.pending = compute_pending(nodes, NUM_NODES);
    return stats;
}

/* ---- Metric Formatting & CSV Output ---- */
static double calc_throughput_mbps(const Stats *stats, int total_slots) {
    double duration_seconds = (double)total_slots * (double)SLOT_DURATION_MS / 1000.0;
    if (duration_seconds <= 0.0) {
        return 0.0;
    }
    return ((double)stats->delivered * (double)PACKET_BYTES * 8.0) / duration_seconds / 1000000.0;
}

static void print_results(const char *protocol,
                          const char *level,
                          int num_nodes,
                          int total_slots,
                          const Stats *stats) {
    double throughput = calc_throughput_mbps(stats, total_slots);

    printf("Protocol: %-24s Traffic: %s\n", protocol, level);
    printf("Nodes: %-27d Slots: %d\n", num_nodes, total_slots);
    printf("Generated: %-10d Delivered: %-10d Dropped: %d\n",
           stats->generated, stats->delivered, stats->dropped);
    printf("Pending: %-12d Collisions: %-9d Idle: %d\n",
           stats->pending, stats->collision_slots, stats->idle_slots);

    printf("Throughput: %.6f Mbps   ", throughput);
    if (stats->generated > 0) {
        double loss_pct = 100.0 * (double)stats->dropped / (double)stats->generated;
        printf("Loss: %.2f %%\n", loss_pct);
    } else {
        printf("Loss: N/A\n");
    }

    if (stats->delivered > 0) {
        double avg_delay = (double)stats->total_delay_ms / (double)stats->delivered;
        printf("Average delay: %.2f ms     ", avg_delay);
    } else {
        printf("Average delay: N/A          ");
    }

    if (stats->crane_delivered > 0) {
        printf("Max crane delay: %d ms\n", stats->max_crane_delay_ms);
        printf("Crane delivered: %-10d Late crane deliveries: %d\n",
               stats->crane_delivered, stats->crane_late);
    } else {
        printf("Max crane delay: N/A\n");
        printf("Crane delivered: %-10d Late crane deliveries: N/A\n",
               stats->crane_delivered);
    }
    printf("Invariants: %s\n\n", verify_invariants(stats, total_slots) ? "PASS" : "FAIL");
}

static void write_csv_header(FILE *fp) {
    fprintf(fp,
            "protocol,level,p_agv,seed,generated,delivered,dropped,pending,"
            "collision_slots,idle_slots,throughput_mbps,loss_pct,avg_delay_ms,"
            "crane_delivered,max_crane_delay_ms,crane_late\n");
}

static void write_csv_row(FILE *fp,
                          const char *protocol,
                          const char *level,
                          double p_agv,
                          unsigned int seed,
                          int total_slots,
                          const Stats *stats) {
    double throughput = calc_throughput_mbps(stats, total_slots);

    fprintf(fp, "%s,%s,%.2f,%u,%d,%d,%d,%d,%d,%d,%.6f,",
            protocol, level, p_agv, seed,
            stats->generated, stats->delivered, stats->dropped, stats->pending,
            stats->collision_slots, stats->idle_slots, throughput);

    if (stats->generated > 0) {
        fprintf(fp, "%.2f,", 100.0 * (double)stats->dropped / (double)stats->generated);
    } else {
        fprintf(fp, "N/A,");
    }

    if (stats->delivered > 0) {
        fprintf(fp, "%.2f,", (double)stats->total_delay_ms / (double)stats->delivered);
    } else {
        fprintf(fp, "N/A,");
    }

    fprintf(fp, "%d,", stats->crane_delivered);

    if (stats->crane_delivered > 0) {
        fprintf(fp, "%d,%d\n", stats->max_crane_delay_ms, stats->crane_late);
    } else {
        fprintf(fp, "N/A,N/A\n");
    }
}

/* ---- Deterministic Mini-Test (Section 9, Page 10) ---- */
static int run_deterministic_mini_test(void) {
    const int test_nodes = 3;
    const int test_slots = 6;
    const unsigned char test_arrivals[6][3] = {
        {1, 1, 0}, /* Slot 0: A1, A2 */
        {0, 0, 0}, /* Slot 1: None */
        {0, 0, 1}, /* Slot 2: A3 */
        {0, 0, 0}, /* Slot 3: None */
        {1, 0, 0}, /* Slot 4: A1 */
        {0, 0, 0}  /* Slot 5: None */
    };
    const unsigned char test_attempts[6][3] = {
        {1, 1, 0}, /* Slot 0: A1, A2 -> Collision */
        {1, 0, 0}, /* Slot 1: A1 -> Delivered (delay 2 ms) */
        {0, 1, 0}, /* Slot 2: A2 -> Delivered (delay 3 ms) */
        {0, 0, 0}, /* Slot 3: None -> Idle */
        {1, 0, 1}, /* Slot 4: A1, A3 -> Collision */
        {0, 0, 1}  /* Slot 5: A3 -> Delivered (delay 4 ms) */
    };

    Node nodes[3] = {0};
    Stats stats = {0};
    initialize_nodes(nodes, test_nodes, test_nodes);

    for (int t = 0; t < test_slots; t++) {
        for (int i = 0; i < test_nodes; i++) {
            if (test_arrivals[t][i]) {
                stats.generated++;
                if (!enqueue(&nodes[i], t)) {
                    stats.dropped++;
                }
            }
        }

        int attempts = 0;
        int sender = -1;
        for (int i = 0; i < test_nodes; i++) {
            if (nodes[i].count > 0 && test_attempts[t][i]) {
                attempts++;
                sender = i;
            }
        }

        if (attempts == 0) {
            stats.idle_slots++;
        } else if (attempts == 1) {
            Packet pkt = dequeue(&nodes[sender]);
            record_delivery(&nodes[sender], pkt, t, &stats);
        } else {
            stats.collision_slots++;
        }
    }
    stats.pending = compute_pending(nodes, test_nodes);

    double throughput = calc_throughput_mbps(&stats, test_slots);
    double loss_pct = 100.0 * (double)stats.dropped / (double)stats.generated;
    double avg_delay = (double)stats.total_delay_ms / (double)stats.delivered;

    printf("TEST: Slotted ALOHA, %d nodes, %d slots\n", test_nodes, test_slots);
    printf("Generated packets : %d\n", stats.generated);
    printf("Delivered packets : %d\n", stats.delivered);
    printf("Dropped packets   : %d\n", stats.dropped);
    printf("Pending packets   : %d\n", stats.pending);
    printf("Collision slots   : %d\n", stats.collision_slots);
    printf("Idle slots        : %d\n", stats.idle_slots);
    printf("Throughput        : %.6f Mbps\n", throughput);
    printf("Packet loss rate  : %.2f %%\n", loss_pct);
    printf("Average delay     : %.2f ms\n", avg_delay);
    printf("Max crane delay   : %s\n", stats.crane_delivered > 0 ? "ERR" : "N/A");
    printf("Late crane packets: %s\n", stats.crane_delivered > 0 ? "ERR" : "N/A");

    int ok = verify_invariants(&stats, test_slots)
             && stats.generated == 4
             && stats.delivered == 3
             && stats.dropped == 0
             && stats.pending == 1
             && stats.collision_slots == 2
             && stats.idle_slots == 1
             && stats.total_delay_ms == 9
             && stats.crane_delivered == 0;

    printf("Mini-test result  : %s\n\n", ok ? "PASS" : "FAIL");
    return ok;
}

/* ---- Additional Edge-Case Verification Tests ---- */
static int run_edge_case_tests(void) {
    static ArrivalTable zero_arrivals;
    int all_ok = 1;

    /* 1. Empty queues must yield only idle slots across all protocols. */
    Stats empty_aloha = run_aloha(&zero_arrivals, ALOHA_SEED);
    Stats empty_tdma  = run_tdma(&zero_arrivals);
    Stats empty_csma  = run_csma_beb(&zero_arrivals, CSMA_SEED);
    int test_empty = (empty_aloha.idle_slots == TOTAL_SLOTS && verify_invariants(&empty_aloha, TOTAL_SLOTS))
                  && (empty_tdma.idle_slots  == TOTAL_SLOTS && empty_tdma.collision_slots == 0 && verify_invariants(&empty_tdma, TOTAL_SLOTS))
                  && (empty_csma.idle_slots  == TOTAL_SLOTS && verify_invariants(&empty_csma, TOTAL_SLOTS));
    if (!test_empty) {
        fprintf(stderr, "Edge test FAILED: empty queues\n");
        all_ok = 0;
    }

    /* 2. Full queue (capacity 10) must reject the 11th arrival. */
    Node n = {0};
    int inserted = 0;
    for (int k = 0; k < QUEUE_CAPACITY; k++) {
        inserted += enqueue(&n, k);
    }
    int overflow_insert = enqueue(&n, QUEUE_CAPACITY);
    int test_queue = (inserted == QUEUE_CAPACITY && overflow_insert == 0 && n.count == QUEUE_CAPACITY);
    if (!test_queue) {
        fprintf(stderr, "Edge test FAILED: full queue rejection\n");
        all_ok = 0;
    }

    /* 3. Collided packet remains at head of queue (FIFO preserved). */
    Packet head_before = n.queue[0];
    Packet popped = dequeue(&n);
    int test_fifo = (head_before.created_slot == 0 && popped.created_slot == 0 && n.count == QUEUE_CAPACITY - 1);
    if (!test_fifo) {
        fprintf(stderr, "Edge test FAILED: FIFO preservation\n");
        all_ok = 0;
    }

    /* 4. Slot-0 arrival delivered at slot 0 has exactly 1 ms delay. */
    Node crane = {0};
    crane.id = NUM_AGV;
    crane.is_crane = 1;
    Stats s_one = {0};
    enqueue(&crane, 0);
    s_one.generated = 1;
    record_delivery(&crane, dequeue(&crane), 0, &s_one);
    int test_delay1 = (s_one.total_delay_ms == 1 && s_one.max_crane_delay_ms == 1 && s_one.crane_late == 0);
    if (!test_delay1) {
        fprintf(stderr, "Edge test FAILED: slot-0 delay\n");
        all_ok = 0;
    }

    /* 5. Crane deadline boundary: 15 ms is on time, 16 ms is late. */
    Stats s_bound = {0};
    Packet p15 = {0};  /* delivered at slot 14 -> (14 + 1) - 0 = 15 ms */
    Packet p16 = {0};  /* delivered at slot 15 -> (15 + 1) - 0 = 16 ms */
    record_delivery(&crane, p15, 14, &s_bound);
    int test_b15 = (s_bound.crane_late == 0 && s_bound.max_crane_delay_ms == 15);
    record_delivery(&crane, p16, 15, &s_bound);
    int test_b16 = (s_bound.crane_late == 1 && s_bound.max_crane_delay_ms == 16);
    if (!(test_b15 && test_b16)) {
        fprintf(stderr, "Edge test FAILED: crane deadline boundary\n");
        all_ok = 0;
    }

    /* 6. TDMA must never produce collisions even with saturated queues. */
    static ArrivalTable full_arrivals;
    for (int t = 0; t < TOTAL_SLOTS; t++) {
        for (int i = 0; i < NUM_NODES; i++) {
            full_arrivals.data[t][i] = 1;
        }
    }
    Stats sat_tdma = run_tdma(&full_arrivals);
    Stats sat_csma = run_csma_beb(&full_arrivals, CSMA_SEED);
    int test_sat = (sat_tdma.collision_slots == 0 && sat_tdma.delivered == TOTAL_SLOTS && verify_invariants(&sat_tdma, TOTAL_SLOTS))
                && (verify_invariants(&sat_csma, TOTAL_SLOTS) && sat_csma.collision_slots > 0);
    if (!test_sat) {
        fprintf(stderr, "Edge test FAILED: saturated TDMA/CSMA sanity\n");
        all_ok = 0;
    }

    printf("Edge-case tests   : %s\n\n", all_ok ? "ALL PASS" : "FAIL");
    return all_ok;
}

/* ---- Main Entry Point ---- */
int main(void) {
    printf("=== MAC Protocol Simulation (Student ID: %u) ===\n", STUDENT_ID);
    printf("Seeds -> Arrivals: %u | ALOHA: %u | CSMA-BEB: %u\n\n",
           STUDENT_ID, ALOHA_SEED, CSMA_SEED);

    if (!run_deterministic_mini_test()) {
        fprintf(stderr, "Aborting: deterministic mini-test failed.\n");
        return 1;
    }
    if (!run_edge_case_tests()) {
        fprintf(stderr, "Aborting: edge-case verification tests failed.\n");
        return 1;
    }

    const TrafficLevel levels[] = {
        {"Low",    0.01},
        {"Medium", 0.05},
        {"High",   0.10}
    };
    const int num_levels = (int)(sizeof(levels) / sizeof(levels[0]));

    FILE *csv = fopen("results.csv", "w");
    if (!csv) {
        perror("Failed to open results.csv for writing");
        return 1;
    }
    write_csv_header(csv);

    static ArrivalTable arrivals;

    for (int l = 0; l < num_levels; l++) {
        const char *level_name = levels[l].name;
        double p_agv = levels[l].p_agv;

        /* Pre-generate arrivals once per traffic level for fair comparison. */
        make_arrivals(&arrivals, p_agv, CRANE_P, STUDENT_ID);

        printf("------------------------------------------------------------\n");
        printf("Traffic Level: %s (AGV p = %.2f, Crane p = %.2f)\n",
               level_name, p_agv, CRANE_P);
        printf("------------------------------------------------------------\n");

        Stats aloha_stats = run_aloha(&arrivals, ALOHA_SEED);
        print_results("Slotted ALOHA", level_name, NUM_NODES, TOTAL_SLOTS, &aloha_stats);
        write_csv_row(csv, "Slotted ALOHA", level_name, p_agv, STUDENT_ID, TOTAL_SLOTS, &aloha_stats);
        if (!verify_invariants(&aloha_stats, TOTAL_SLOTS)) {
            fprintf(stderr, "Invariant failure in Slotted ALOHA (%s)\n", level_name);
            fclose(csv);
            return 1;
        }

        Stats tdma_stats = run_tdma(&arrivals);
        print_results("Priority-Based TDMA", level_name, NUM_NODES, TOTAL_SLOTS, &tdma_stats);
        write_csv_row(csv, "Priority-Based TDMA", level_name, p_agv, STUDENT_ID, TOTAL_SLOTS, &tdma_stats);
        if (!verify_invariants(&tdma_stats, TOTAL_SLOTS) || tdma_stats.collision_slots != 0) {
            fprintf(stderr, "Invariant failure in Priority-Based TDMA (%s)\n", level_name);
            fclose(csv);
            return 1;
        }

        Stats csma_stats = run_csma_beb(&arrivals, CSMA_SEED);
        print_results("CSMA-BEB (Bonus)", level_name, NUM_NODES, TOTAL_SLOTS, &csma_stats);
        write_csv_row(csv, "CSMA-BEB", level_name, p_agv, STUDENT_ID, TOTAL_SLOTS, &csma_stats);
        if (!verify_invariants(&csma_stats, TOTAL_SLOTS)) {
            fprintf(stderr, "Invariant failure in CSMA-BEB (%s)\n", level_name);
            fclose(csv);
            return 1;
        }
    }

    fclose(csv);
    printf("Saved 9 experiment rows (6 required + 3 bonus) to results.csv.\n");
    return 0;
}
