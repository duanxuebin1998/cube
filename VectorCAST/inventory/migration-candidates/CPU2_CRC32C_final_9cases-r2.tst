-- VectorCAST 26.sp3 (07/19/26)
-- Test Case Script
--
-- Environment    : CPU2_CRC32C
-- Unit(s) Under Test: sensor_safe_crc32c
--
-- Script Features
TEST.SCRIPT_FEATURE:C_DIRECT_ARRAY_INDEXING
TEST.SCRIPT_FEATURE:CPP_CLASS_OBJECT_REVISION
TEST.SCRIPT_FEATURE:MULTIPLE_UUT_SUPPORT
TEST.SCRIPT_FEATURE:REMOVED_CL_PREFIX
TEST.SCRIPT_FEATURE:MIXED_CASE_NAMES
TEST.SCRIPT_FEATURE:STATIC_HEADER_FUNCS_IN_UUTS
TEST.SCRIPT_FEATURE:VCAST_MAIN_NOT_RENAMED
--

-- Unit: sensor_safe_crc32c

-- Subprogram: SensorSafeCrc32c_Calculate

-- Test Case: CRC32C_CASTAGNOLI_123456789
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_Calculate
TEST.NEW
TEST.NAME:CRC32C_CASTAGNOLI_123456789
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data:<<malloc 9>>
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[0]:49
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[1]:50
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[2]:51
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[3]:52
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[4]:53
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[5]:54
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[6]:55
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[7]:56
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[8]:57
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.length:9
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.return:0xE3069283
TEST.END

-- Test Case: CRC32C_EMPTY_NULL
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_Calculate
TEST.NEW
TEST.NAME:CRC32C_EMPTY_NULL
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data:<<null>>
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.length:0
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.return:0
TEST.END

-- Test Case: CRC32C_NULL_NONZERO_LENGTH
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_Calculate
TEST.NEW
TEST.NAME:CRC32C_NULL_NONZERO_LENGTH
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data:<<null>>
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.length:1
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.return:0
TEST.END

-- Test Case: CRC32C_EMPTY_VALID_BUFFER
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_Calculate
TEST.NEW
TEST.NAME:CRC32C_EMPTY_VALID_BUFFER
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data:<<malloc 1>>
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[0]:165
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.length:0
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.return:0x0
TEST.END

-- Test Case: CRC32C_EMPTY_CATALOG_BYTES
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_Calculate
TEST.NEW
TEST.NAME:CRC32C_EMPTY_CATALOG_BYTES
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data:<<malloc 4>>
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[0]:1
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[1]:0
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[2]:0
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.data[3]:0
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.length:4
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_Calculate.return:0x9522E17F
TEST.END

-- Test Case: CRC32C_UPDATE_ZERO
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_UpdateByte
TEST.NEW
TEST.NAME:CRC32C_UPDATE_ZERO
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.crc:0x0
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.value:0x0
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.return:0x0
TEST.END

-- Test Case: CRC32C_UPDATE_LOW_BIT
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_UpdateByte
TEST.NEW
TEST.NAME:CRC32C_UPDATE_LOW_BIT
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.crc:0x1
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.value:0x0
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.return:0xF26B8303
TEST.END

-- Test Case: CRC32C_UPDATE_INIT_ASCII_1
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_UpdateByte
TEST.NEW
TEST.NAME:CRC32C_UPDATE_INIT_ASCII_1
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.crc:0xFFFFFFFF
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.value:0x31
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.return:0x6F0A661C
TEST.END

-- Test Case: CRC32C_UPDATE_VALUE_XOR
TEST.UNIT:sensor_safe_crc32c
TEST.SUBPROGRAM:SensorSafeCrc32c_UpdateByte
TEST.NEW
TEST.NAME:CRC32C_UPDATE_VALUE_XOR
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.crc:0x12345678
TEST.VALUE:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.value:0x78
TEST.EXPECTED:sensor_safe_crc32c.SensorSafeCrc32c_UpdateByte.return:0x123456
TEST.END
