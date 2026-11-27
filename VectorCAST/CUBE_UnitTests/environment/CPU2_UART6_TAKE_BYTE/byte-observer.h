/* Included after the original STOP observer in VectorCAST's UART6 unit appendix. */
enum {
    BYTE_EMPTY = 1, BYTE_FIFO, BYTE_NULL_DATA, BYTE_NULL_TIME, BYTE_ISR,
    BYTE_HELLO, BYTE_STOP_ACK, BYTE_PARTIAL, BYTE_OWNER, BYTE_GENERATION,
    BYTE_CLOCK_LOST, BYTE_OVERFLOW, BYTE_INACTIVE, BYTE_SILENCE
};

static void Byte_Run(unsigned int scenario)
{
    static const uint8_t pair[] = {0xA5U, 0x5AU};
    static const uint64_t first = 4294967295ULL;
    const uint64_t untouched = 0x123456789ULL;
    SensorSafeUart6Event event;
    uint8_t byte = 0xCCU;
    uint64_t captured = untouched;
    unsigned int i;

    if (scenario == BYTE_INACTIVE) {
        Probe_Observed[0] = Probe_Prepare();
        Probe_Observed[1] = 999U;
        Probe_Observed[2] = 999U;
    } else {
        Stop_Begin(scenario == BYTE_HELLO ? 0U : 1U);
    }

    switch (scenario) {
    case BYTE_FIFO:
        Probe_Observed[3] = Stop_ReceiveBytes(pair, 2U, first);
        break;
    case BYTE_OVERFLOW:
        for (i = 0U; i < 257U; ++i) {
            Probe_Observed[3] += Stop_ReceiveBytes(pair, 1U, first + i);
        }
        break;
    case BYTE_PARTIAL:
        Probe_Observed[3] = Stop_ReceiveBytes(pair, 1U, first);
        Probe_Observed[4] = SensorSafeUart6_TakeEvent(&event);
        Probe_Observed[5] = s_uart6.receive.partial_length;
        Probe_Observed[3] += Stop_ReceiveBytes(&pair[1], 1U, first + 1U);
        break;
    case BYTE_CLOCK_LOST:
        Probe_ClockValid = 0U;
        Probe_Observed[3] = Stop_ReceiveBytes(pair, 1U, first);
        break;
    case BYTE_EMPTY:
    case BYTE_INACTIVE:
        break;
    default:
        Probe_Observed[3] = Stop_ReceiveBytes(pair, 1U, first);
        break;
    }
    if (scenario == BYTE_STOP_ACK || scenario == BYTE_SILENCE) {
        Probe_Observed[4] = SensorSafeUart6_BeginHelloProbeStop();
        if (scenario == BYTE_SILENCE) {
            Probe_Observed[5] = SensorSafeUart6_ObserveHelloProbeStopSilence();
        }
    } else if (scenario == BYTE_OWNER) {
        Probe_Observed[4] = SensorUart6Owner_Release(SENSOR_UART6_OWNER_SENSOR_SAFE);
    } else if (scenario == BYTE_GENERATION) {
        /* Model a stale capture without changing the current authority generation. */
        s_uart6.byte_queue[s_uart6.byte_tail].generation = 6U;
    } else if (scenario == BYTE_ISR) {
        Uart6Ports_GetCpuContext()->ipsr = 53U;
    }
    Probe_Observed[6] = s_uart6.byte_count;
    Probe_Observed[11] = s_uart6.event_ready;
    Probe_Now = first + 12345U;
    Probe_Observed[7] = SensorSafeUart6_TakeHelloProbeByte(
        scenario == BYTE_NULL_DATA ? NULL : &byte,
        scenario == BYTE_NULL_TIME ? NULL : &captured);
    Uart6Ports_GetCpuContext()->ipsr = 0U;
    Probe_Observed[8] = byte;
    Probe_Observed[9] = captured;
    Probe_Observed[10] = s_uart6.byte_count;
    Probe_Observed[12] = s_uart6.event_ready;
    Probe_Observed[13] = s_uart6.faulted;
    Probe_Observed[14] = SensorUart6Owner_Get();
    byte = 0xCCU;
    captured = untouched;
    Probe_Observed[15] = SensorSafeUart6_TakeHelloProbeByte(&byte, &captured);
    Probe_Observed[16] = byte;
    Probe_Observed[17] = captured;
    Probe_Observed[18] = s_uart6.byte_count;
    Probe_Observed[19] = s_uart6.receive.partial_length;
}
