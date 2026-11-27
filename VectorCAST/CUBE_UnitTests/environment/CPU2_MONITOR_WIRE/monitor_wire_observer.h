#ifndef MONITOR_WIRE_OBSERVER_H
#define MONITOR_WIRE_OBSERVER_H

/* Times are elapsed milliseconds relative to the point named in each member. */
typedef struct {
    unsigned int bench_entry;
    unsigned int admitted;
    unsigned int unarmed;
    unsigned int seed_frame;
    unsigned int tick_only;
    unsigned int wire_bytes;
    unsigned int decoded_bytes;
    unsigned int sof_from_start;
    unsigned int receive_ms;
    unsigned int publish_delay_ms;
    unsigned int reported_age;
    unsigned int read_from_sof;
    unsigned int tick_from_start;
    unsigned int wrong_source;
    unsigned int repeat_seq;
} Cpu2MonitorWirePlan;

typedef struct {
    unsigned int arm_status;
    unsigned int seed_status;
    unsigned int action_status;
    unsigned int action_ok;
    unsigned int read_status;
    unsigned int read_ok;
    unsigned int valid;
    unsigned int armed;
    unsigned int publish_count;
    unsigned int invalidations;
    unsigned int snapshot_sof;
    unsigned int snapshot_last_byte;
    unsigned int snapshot_expiry;
    unsigned int snapshot_age;
    unsigned int stream_seq;
    unsigned int payload_len;
    unsigned int payload_sum;
    unsigned int payload_first;
    unsigned int payload_last;
} Cpu2MonitorWireResult;

Cpu2MonitorWireResult Cpu2MonitorWire_Run(Cpu2MonitorWirePlan plan);

#endif
