-- Candidate migration. Installed VectorCAST import and execution remain to be verified.
TEST.SCRIPT_FEATURE:C_DIRECT_ARRAY_INDEXING
TEST.SCRIPT_FEATURE:MULTIPLE_UUT_SUPPORT

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_001
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:73
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:73
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_002
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:71
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:71
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_003
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:75
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:75
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_004
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:82
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_005
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:87
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:87
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_006
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:79
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_007
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:80
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_001_008
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:81
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_FORMAL
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.formal_command:81
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_001
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_STOP
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_002
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:72
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_HELP
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_003
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_VERSION
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_004
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_STATUS
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_005
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_ERROR
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_006
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:87
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_POWER_STATUS
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_007
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_ENCODER_STATUS
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_002_008
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:87
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_POWER_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_001
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_002
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_003
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_004
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_005
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 16>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:68
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:73
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:95
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[12]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[13]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[14]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[15]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_006
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_007
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_008
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_009
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_010
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 11>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_011
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 10>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_012
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_013
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:43
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_014
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:45
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_015
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_016
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_017
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_018
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_019
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_020
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_021
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_022
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 10>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_023
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 12>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_024
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 11>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:74
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:43
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:46
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_025
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 11>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:74
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:45
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:46
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_026
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 12>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:74
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:46
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_027
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_028
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_029
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:73
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_030
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_031
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:68
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_032
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_033
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_034
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_035
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:71
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_036
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_037
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_038
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_039
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_040
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_041
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_042
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_043
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_044
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:57
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_045
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_046
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_047
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:68
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_048
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_049
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_050
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:72
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_051
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:74
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_052
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_053
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_054
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_055
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_056
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_057
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_058
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_059
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_060
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_061
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_062
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_063
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:85
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_064
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:89
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_065
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:89
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_066
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:89
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_067
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:89
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_068
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:89
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_069
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:51
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_070
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_071
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_003_072
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 2>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_TEST
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_001
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<null>>
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_002
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 1>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_003
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:81
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_004
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:73
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:120
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_005
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:87
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_006
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 9>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:80
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:87
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:83
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_007
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:63
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_008
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:84
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_009
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:89
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_010
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:67
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_011
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:43
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_012
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 18>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:103
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[12]:114
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[13]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[14]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[15]:103
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[16]:101
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[17]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_013
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 14>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:74
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:43
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:46
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[12]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[13]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_014
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:51
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:57
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_015
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_016
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 9>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_017
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 3>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_018
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_019
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_020
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 6>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_021
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:77
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_022
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_023
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_024
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 7>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_025
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_026
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:86
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:52
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:82
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_027
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:88
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_028
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_029
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 5>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_030
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_031
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 10>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_032
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 13>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[12]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_033
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 14>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:76
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:70
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:61
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:53
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:97
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[11]:98
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[12]:99
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[13]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_034
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:65
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:43
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_035
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 4>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_036
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 10>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:54
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:46
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_037
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 11>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:66
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:69
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:48
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:44
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[8]:50
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[9]:49
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[10]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_INVALID
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandParser_Parse
TEST.NEW
TEST.NAME:MIG_SERIAL_004_038
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.command:<<malloc 8>>
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[0]:85
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[1]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[2]:75
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[3]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[4]:79
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[5]:87
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[6]:78
TEST.VALUE:serial_command_parser.SerialCommandParser_Parse.*command[7]:0
TEST.EXPECTED:serial_command_parser.SerialCommandParser_Parse.return.kind:SERIAL_COMMAND_KIND_UNSUPPORTED
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_Init
TEST.NEW
TEST.NAME:RX_INIT_STATE
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_Init.state:<<malloc 1>>
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_Init
TEST.NEW
TEST.NAME:RX_INIT_NULL
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_Init.state:<<null>>
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_S
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:83
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_T
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:84
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_A
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:65
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_QUERY
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:63
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_CR
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:13
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_H
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:72
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_E
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:69
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_L
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:76
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_BYTE_P
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:80
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_A_NONE
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:65
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_NONE
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_LF_STAT
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:10
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_READY
TEST.EXPECTED_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
{{ strcmp((const char *)<<serial_command_parser.SerialCommandRx_PushByte.state>>[0].buffer, "STAT?") == 0 }}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_LF_CAPACITY
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:10
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_READY
TEST.EXPECTED_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
{{ strlen((const char *)<<serial_command_parser.SerialCommandRx_PushByte.state>>[0].buffer) == 63U }}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_LF_OVERFLOW
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:10
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_TOO_LONG
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_LF_HELP
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:10
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_READY
TEST.EXPECTED_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
{{ strcmp((const char *)<<serial_command_parser.SerialCommandRx_PushByte.state>>[0].buffer, "HELP") == 0 }}
TEST.END_EXPECTED_USER_CODE:
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_LF_EMPTY
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:10
TEST.VALUE_USER_CODE:serial_command_parser.SerialCommandRx_PushByte.state
<<serial_command_parser.SerialCommandRx_PushByte.state>> = <<serial_command_parser.SerialCommandRx_Init.state>>;
TEST.END_VALUE_USER_CODE:
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_NONE
TEST.END

TEST.UNIT:serial_command_parser
TEST.SUBPROGRAM:SerialCommandRx_PushByte
TEST.NEW
TEST.NAME:RX_PUSH_NULL
TEST.COMPOUND_ONLY
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.state:<<null>>
TEST.VALUE:serial_command_parser.SerialCommandRx_PushByte.byte:65
TEST.EXPECTED:serial_command_parser.SerialCommandRx_PushByte.return:SERIAL_COMMAND_RX_NONE
TEST.END

TEST.SUBPROGRAM:<<COMPOUND>>
TEST.NEW
TEST.NAME:MIG_SERIAL_005_RX_LINE_ENDINGS
TEST.SLOT: "1", "serial_command_parser", "SerialCommandRx_Init", "1", "RX_INIT_STATE"
TEST.SLOT: "2", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_S"
TEST.SLOT: "3", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_T"
TEST.SLOT: "4", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_A"
TEST.SLOT: "5", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_T"
TEST.SLOT: "6", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_QUERY"
TEST.SLOT: "7", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_CR"
TEST.SLOT: "8", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_LF_STAT"
TEST.SLOT: "9", "serial_command_parser", "SerialCommandRx_Init", "1", "RX_INIT_STATE"
TEST.SLOT: "10", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_LF_EMPTY"
TEST.SLOT: "11", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_PUSH_NULL"
TEST.SLOT: "12", "serial_command_parser", "SerialCommandRx_Init", "1", "RX_INIT_NULL"
TEST.END

TEST.SUBPROGRAM:<<COMPOUND>>
TEST.NEW
TEST.NAME:MIG_SERIAL_006_RX_CAPACITY
TEST.SLOT: "1", "serial_command_parser", "SerialCommandRx_Init", "1", "RX_INIT_STATE"
TEST.SLOT: "2", "serial_command_parser", "SerialCommandRx_PushByte", "63", "RX_A_NONE"
TEST.SLOT: "3", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_LF_CAPACITY"
TEST.END

TEST.SUBPROGRAM:<<COMPOUND>>
TEST.NEW
TEST.NAME:MIG_SERIAL_007_RX_OVERFLOW_RECOVERY
TEST.SLOT: "1", "serial_command_parser", "SerialCommandRx_Init", "1", "RX_INIT_STATE"
TEST.SLOT: "2", "serial_command_parser", "SerialCommandRx_PushByte", "64", "RX_A_NONE"
TEST.SLOT: "3", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_LF_OVERFLOW"
TEST.SLOT: "4", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_H"
TEST.SLOT: "5", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_E"
TEST.SLOT: "6", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_L"
TEST.SLOT: "7", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_BYTE_P"
TEST.SLOT: "8", "serial_command_parser", "SerialCommandRx_PushByte", "1", "RX_LF_HELP"
TEST.END

