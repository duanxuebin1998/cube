TEST.SCRIPT_FEATURE:MULTIPLE_UUT_SUPPORT
TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PLAIN_FIRST_96
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(0U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.expires", Flow_Actual[8], 1849ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_FIRST_96.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PADDED_FIRST_148
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(1U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.consumed", Flow_Actual[4], 142ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.expires", Flow_Actual[8], 1849ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_FIRST_148.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_FIRST_SOF_151
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(2U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_FIRST_SOF_151.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PLAIN_WIRE_97
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(3U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_WIRE_97.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PADDED_WIRE_149
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(4U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.result", Flow_Actual[3], 4ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.consumed", Flow_Actual[4], 142ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_WIRE_149.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_NO_FIRST_AT_1322
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(5U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.consumed", Flow_Actual[4], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1322.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_NO_FIRST_AT_1323
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(6U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.consumed", Flow_Actual[4], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_NO_FIRST_AT_1323.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PLAIN_VALIDATION_AT_1270
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(7U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PLAIN_VALIDATION_AT_1270.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PADDED_VALIDATION_AT_1323
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(8U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.consumed", Flow_Actual[4], 142ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PADDED_VALIDATION_AT_1323.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_SENDER_AGE_50
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(9U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.expires", Flow_Actual[8], 1849ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_50.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_SENDER_AGE_51
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(10U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.result", Flow_Actual[3], 19ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_SENDER_AGE_51.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PREVIOUS_LIVE_1798
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(11U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.consumed", Flow_Actual[4], 142ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.publishes", Flow_Actual[5], 2ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.sequence", Flow_Actual[7], 2ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.expires", Flow_Actual[8], 2349ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_LIVE_1798.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(12U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.consumed", Flow_Actual[4], 142ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.expires", Flow_Actual[8], 1799ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(13U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.result", Flow_Actual[3], 26ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.consumed", Flow_Actual[4], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.expires", Flow_Actual[8], 1799ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.starts", Flow_Actual[16], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_PREVIOUS_EXPIRES_BEFORE_POLL.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_BUSINESS_ACCEPTS_ONE
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(14U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.expires", Flow_Actual[8], 1849ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.samples", Flow_Actual[9], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.counter", Flow_Actual[13], 500ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.age", Flow_Actual[14], 116ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.frequency", Flow_Actual[15], 5210000ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.starts", Flow_Actual[16], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_ACCEPTS_ONE.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_BUSINESS_PADDED_AGE_50
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(15U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.result", Flow_Actual[3], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.consumed", Flow_Actual[4], 142ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.valid", Flow_Actual[6], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.expires", Flow_Actual[8], 1849ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.samples", Flow_Actual[9], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.faults", Flow_Actual[10], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.stops", Flow_Actual[11], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.faultCode", Flow_Actual[12], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.counter", Flow_Actual[13], 500ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.age", Flow_Actual[14], 198ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.frequency", Flow_Actual[15], 5210000ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.starts", Flow_Actual[16], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_PADDED_AGE_50.consumedBeforeStop", Flow_Actual[19], 0ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_BUSINESS_REJECTS_AGE_51
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(16U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.result", Flow_Actual[3], 19ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.faults", Flow_Actual[10], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.stops", Flow_Actual[11], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.faultCode", Flow_Actual[12], 19ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.starts", Flow_Actual[16], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_AGE_51.consumedBeforeStop", Flow_Actual[19], 92ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(17U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.result", Flow_Actual[3], 19ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.faults", Flow_Actual[10], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.stops", Flow_Actual[11], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.faultCode", Flow_Actual[12], 19ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.starts", Flow_Actual[16], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99.consumedBeforeStop", Flow_Actual[19], 92ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_BUSINESS_REJECTS_VERSION_02
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(18U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.result", Flow_Actual[3], 6ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.publishes", Flow_Actual[5], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.sequence", Flow_Actual[7], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.expires", Flow_Actual[8], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.faults", Flow_Actual[10], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.stops", Flow_Actual[11], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.faultCode", Flow_Actual[12], 6ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.starts", Flow_Actual[16], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REJECTS_VERSION_02.consumedBeforeStop", Flow_Actual[19], 92ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:app_sensor_safe_bench
TEST.SUBPROGRAM:AppSensorSafeBench_OutputsSuspended
TEST.NEW
TEST.NAME:SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS
TEST.VALUE_USER_CODE:<<testcase>>
{ Flow_Exercise(19U); }
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED_USER_CODE:<<testcase>>
{
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.profile", Flow_Actual[0], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.arm", Flow_Actual[1], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.prior", Flow_Actual[2], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.result", Flow_Actual[3], 19ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.consumed", Flow_Actual[4], 92ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.publishes", Flow_Actual[5], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.valid", Flow_Actual[6], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.sequence", Flow_Actual[7], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.expires", Flow_Actual[8], 1799ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.samples", Flow_Actual[9], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.faults", Flow_Actual[10], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.stops", Flow_Actual[11], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.faultCode", Flow_Actual[12], 19ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.counter", Flow_Actual[13], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.age", Flow_Actual[14], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.frequency", Flow_Actual[15], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.starts", Flow_Actual[16], 1ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.resultValid", Flow_Actual[17], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.cleanupFailed", Flow_Actual[18], 0ULL);
    Flow_Check("SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS.consumedBeforeStop", Flow_Actual[19], 92ULL);
}
TEST.END_EXPECTED_USER_CODE:
TEST.END

