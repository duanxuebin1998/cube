TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_STOP_CURRENT_HELLO_ONLY_DENIED
TEST.VALUE_USER_CODE:<<testcase>>
{    Stop_RejectHelloOnly(); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.silenceBefore", Probe_Observed[3], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.begin", Probe_Observed[4], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.tx", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_HELLO_ONLY_DENIED.owner", Probe_Observed[6], 6ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_STOP_CURRENT_TX_PHASE
TEST.VALUE_USER_CODE:<<testcase>>
{    Stop_TxPhase(); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.beginFromIsr", Probe_Observed[3], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.begin", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.repeatBegin", Probe_Observed[5], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.start", Probe_Observed[6], 22ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.hello", Probe_Observed[7], 22ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.stop", Probe_Observed[8], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.tx", Probe_Observed[9], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.count", Probe_Observed[10], 24ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.budget", Probe_Observed[11], 12ULL);
    Probe_Emit("UART6_STOP_CURRENT_TX_PHASE.opcode", Probe_Observed[12], 33ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_STOP_CURRENT_QUEUED_TAIL_699_700
TEST.VALUE_USER_CODE:<<testcase>>
{    Stop_QueuedTailAndRelease(); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.partialIsr", Probe_Observed[3], 2ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.partialRead", Probe_Observed[4], 23ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.partialBefore", Probe_Observed[5], 2ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.tailIsr", Probe_Observed[6], 3ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.begin", Probe_Observed[7], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.partialAfter", Probe_Observed[8], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.tailQueued", Probe_Observed[9], 3ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.sent", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.ackIsr", Probe_Observed[11], 24ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.take", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.kind", Probe_Observed[13], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.length", Probe_Observed[14], 24ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.generation", Probe_Observed[15], 7ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.timestamp", Probe_Observed[16], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.sof", Probe_Observed[17], 1110ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.end", Probe_Observed[18], 1133ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.exact", Probe_Observed[19], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.silence", Probe_Observed[20], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.release699", Probe_Observed[21], 21ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.owner699", Probe_Observed[22], 6ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.abort699", Probe_Observed[23], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.release700", Probe_Observed[24], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.owner700", Probe_Observed[25], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_QUEUED_TAIL_699_700.abort700", Probe_Observed[26], 1ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_STOP_CURRENT_RESYNC_SPLIT_ACK
TEST.VALUE_USER_CODE:<<testcase>>
{    Stop_ResyncAcrossCalls(); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.begin", Probe_Observed[3], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.rejectedIsr", Probe_Observed[4], 9ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.rejectedRead", Probe_Observed[5], 23ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.rejectedEvent", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.firstIsr", Probe_Observed[7], 8ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.firstRead", Probe_Observed[8], 23ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.firstEvent", Probe_Observed[9], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.secondIsr", Probe_Observed[10], 16ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.take", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.kind", Probe_Observed[12], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.length", Probe_Observed[13], 24ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.generation", Probe_Observed[14], 7ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.timestamp", Probe_Observed[15], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.sof", Probe_Observed[16], 1110ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.end", Probe_Observed[17], 1133ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.exact", Probe_Observed[18], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_RESYNC_SPLIT_ACK.noSecondEvent", Probe_Observed[19], 23ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_STOP_CURRENT_SILENCE_EMPTY
TEST.VALUE_USER_CODE:<<testcase>>
{    Stop_NoByteWhileSilent(); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.begin", Probe_Observed[3], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.ackIsr", Probe_Observed[4], 24ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.take", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.silence", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.repeatedSilence", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.send", Probe_Observed[8], 22ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.poll", Probe_Observed[9], 23ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.kind", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.fault", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_EMPTY.owner", Probe_Observed[12], 6ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_STOP_CURRENT_SILENCE_BYTE
TEST.VALUE_USER_CODE:<<testcase>>
{    Stop_ByteWhileSilent(); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.begin", Probe_Observed[3], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.ackIsr", Probe_Observed[4], 24ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.take", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.silence", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.byteIsr", Probe_Observed[7], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.poll", Probe_Observed[8], 0ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.kind", Probe_Observed[9], 2ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.fault", Probe_Observed[10], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.timestamp", Probe_Observed[11], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.capturedAt", Probe_Observed[12], 1124ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.latched", Probe_Observed[13], 1ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.release", Probe_Observed[14], 27ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.owner", Probe_Observed[15], 6ULL);
    Probe_Emit("UART6_STOP_CURRENT_SILENCE_BYTE.abort", Probe_Observed[16], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END


TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_EMPTY
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(1U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_EMPTY.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.isrCount", Probe_Observed[3], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.queuedBefore", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.result", Probe_Observed[7], 23ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.queuedAfter", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.nextResult", Probe_Observed[15], 23ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_EMPTY.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_FIFO_CAPTURE64
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(2U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.isrCount", Probe_Observed[3], 2ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.queuedBefore", Probe_Observed[6], 2ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.result", Probe_Observed[7], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.byte", Probe_Observed[8], 165ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.capture", Probe_Observed[9], 4294967295ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.nextResult", Probe_Observed[15], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.nextByte", Probe_Observed[16], 90ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.nextCapture", Probe_Observed[17], 4294967296ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIFO_CAPTURE64.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_NULL_BYTE
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(3U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.nextResult", Probe_Observed[15], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.nextByte", Probe_Observed[16], 165ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.nextCapture", Probe_Observed[17], 4294967295ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_BYTE.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_NULL_CAPTURE
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(4U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.nextResult", Probe_Observed[15], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.nextByte", Probe_Observed[16], 165ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.nextCapture", Probe_Observed[17], 4294967295ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_NULL_CAPTURE.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(5U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.nextResult", Probe_Observed[15], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.nextByte", Probe_Observed[16], 165ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.nextCapture", Probe_Observed[17], 4294967295ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_ISR_REJECT_THEN_THREAD.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_HELLO_ONLY
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(6U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.nextCount", Probe_Observed[18], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_HELLO_ONLY.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_STOP_ACK_MODE
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(7U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.nextCount", Probe_Observed[18], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_ACK_MODE.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_PARTIAL_FRAME
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(8U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.isrCount", Probe_Observed[3], 2ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.setupResult", Probe_Observed[4], 23ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.setupValue", Probe_Observed[5], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.nextCount", Probe_Observed[18], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_PARTIAL_FRAME.partialAfter", Probe_Observed[19], 1ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_OWNER_LOST
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(9U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.setupResult", Probe_Observed[4], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.queuedAfter", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.owner", Probe_Observed[14], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OWNER_LOST.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_OLD_GENERATION
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(10U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.queuedAfter", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.nextResult", Probe_Observed[15], 23ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_OLD_GENERATION.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(11U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.queuedBefore", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.queuedAfter", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.eventBefore", Probe_Observed[11], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.fault", Probe_Observed[13], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_MISSING_CAPTURE_CLOCK.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(12U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.isrCount", Probe_Observed[3], 257ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.queuedBefore", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.result", Probe_Observed[7], 2ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.queuedAfter", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.eventBefore", Probe_Observed[11], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.fault", Probe_Observed[13], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_FIRST_ERROR_OVERFLOW.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_PROBE_INACTIVE
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(13U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.reserved", Probe_Observed[1], 999ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.activated", Probe_Observed[2], 999ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.isrCount", Probe_Observed[3], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.queuedBefore", Probe_Observed[6], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.queuedAfter", Probe_Observed[10], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.owner", Probe_Observed[14], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.nextCount", Probe_Observed[18], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_PROBE_INACTIVE.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:sensor_safe_uart6
TEST.SUBPROGRAM:SensorSafeUart6_IsActive
TEST.NEW
TEST.NAME:UART6_RAW_BYTE_STOP_SILENCE_MODE
TEST.VALUE_USER_CODE:<<testcase>>
{    Byte_Run(14U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.prepared", Probe_Observed[0], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.reserved", Probe_Observed[1], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.activated", Probe_Observed[2], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.isrCount", Probe_Observed[3], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.setupResult", Probe_Observed[4], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.setupValue", Probe_Observed[5], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.queuedBefore", Probe_Observed[6], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.result", Probe_Observed[7], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.byte", Probe_Observed[8], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.capture", Probe_Observed[9], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.queuedAfter", Probe_Observed[10], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.eventBefore", Probe_Observed[11], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.eventAfter", Probe_Observed[12], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.fault", Probe_Observed[13], 0ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.owner", Probe_Observed[14], 6ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.nextResult", Probe_Observed[15], 27ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.nextByte", Probe_Observed[16], 204ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.nextCapture", Probe_Observed[17], 4886718345ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.nextCount", Probe_Observed[18], 1ULL);
    Probe_Emit("UART6_RAW_BYTE_STOP_SILENCE_MODE.partialAfter", Probe_Observed[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

