# CPU2 motion protection candidate

The candidate contains20 named Native cases and628 comparisons.389 comparisons use literal expectations.239 comparisons preserve original operand relations in Native expected user code.

## Scope

The six declared UUTs are the observation fixture, real motion protection, real input snapshot, real CRC, real DM4 Profile and real common Profile. The source closure resolves every nonstandard function symbol. Only memcpy, memset and memcmp remain for the C runtime.

The primary product source implements both retired motion test families. No product source, permanent VectorCAST artifact, helper whitelist or frozen gate value has been changed.

## Retired behavior

The16 original execution groups preserve86 outer check sites and their helper field/byte predicates. The rounding loop retains all7 vectors and the direction loop retains all3 directions. Native user code compares observed raw left/right operands. Signed memcmp results remain signed and zero-byte predicates remain byte predicates.

The fixture extracts only the original literal MakeInputAssembly initializer. The original real Build and Projection calls remain in their original sequence. Every owned output is initialized before observation. The fixture records all conditions in each group, so an earlier mismatch is reported together with later defined observations.

## Additional public boundaries

The new cases exercise bidirectional distance input/output adjacency, partial-distance sum overflow, final-ceiling overflow and both NULL arguments. Their expected values were fixed before Native execution using independent unbounded arithmetic.

## Promotion inputs

Copy only CPU2_MOTION_PROTECTION.env/.cfg/.mfg/.tst, cpu2_motion_observer.c/.h, motion-case-oracles.json and motion-closure-and-boundary-analysis.json to the permanent environment. The legacy subdirectory preserves raw archive evidence and is outside the declared testable source list. Before building, relocate the first MFG source directory to the permanent environment and bind all actual compiled sources and headers.

The intended configuration leaves engineering and simulation macros undefined. It uses STATEMENT+BRANCH and WHITEBOX, all real dependency bodies and no Native stub or ignored-name option.

## Evidence and remaining work

Strict object compilation passed for all6 UUTs and the Native member-path compilation. No SUT executable or VectorCAST/QAC command was run by the author. Independent math checks cover21 distance and17 clearance vectors. The independent MSB CRC of the216B base input fixture is BB4AC071. That golden does not replace any genuine source construction or validation call.

Native execution, loaded-configuration identity, actual per-unit coverage and independent requirement review remain pending. Keep actual coverage denominators. Three source-derived unreachable candidates are documented in motion-closure-and-boundary-analysis.json and require independent disposition.

Public pure-value results do not establish deployed entry permissions, motion authorization, hardware validation, production Profile admission or SIL certification closure.
