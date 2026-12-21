# NMEA parser

The NMEA parser turns a byte stream from a GNSS receiver, a log file or a UART, into `GnssFix` values for the filter. It is header-only, under [include/sensor_fusion/io/nmea/](../include/sensor_fusion/io/nmea/), allocates no memory and throws no exceptions. Success criterion 6 of [the project](project.md) is about it: the parser rejects corrupt records, the tests pass, and they cover at least 95% of its lines and at least 95% of its branches.

The NMEA 0183 format, the state machine of the framer and the API are described in Ukrainian in [the parser's readme](../include/sensor_fusion/io/nmea/readme.md). This page covers what each layer rejects, the tests and how the coverage is measured.

## Layers

| Layer | Header | Input | Output |
| --- | --- | --- | --- |
| Framer `NmeaParser` | [nmea_framer.h](../include/sensor_fusion/io/nmea/nmea_framer.h) | one byte per `ReceiveByte()` call | the body between `$` and `*` of a sentence whose checksum matches |
| Tokeniser `SplitFields()` | [nmea_tokeniser.h](../include/sensor_fusion/io/nmea/nmea_tokeniser.h) | a body | up to `kMaxFields = 32` views of the fields |
| `ParseGga()`, `ParseRmc()` | [nmea_sentences.h](../include/sensor_fusion/io/nmea/nmea_sentences.h) | fields or a body | `GgaSentence` or `RmcSentence` |
| `NmeaGnssProjector` | [nmea_sentences.h](../include/sensor_fusion/io/nmea/nmea_sentences.h) | a body, or a parsed sentence | `GnssFix` (`t`, `east`, `north`) relative to the first valid fix |

Every layer returns `false` or `std::nullopt` for input it rejects. Nothing is repaired or guessed.

## What is rejected

A checksum is an XOR of the body bytes. It catches any single corrupted byte, but not two swapped bytes, so the fields are validated again after the checksum.

| Layer | Rejected |
| --- | --- |
| Framer | a wrong checksum; a checksum digit that is not hex; a missing `*`; a byte after the checksum other than `\r` or `\n`; a control byte, DEL or a byte above `0x7E` in the body; a body longer than 76 bytes. A `$` anywhere starts a new sentence |
| Tokeniser | more than 32 fields |
| Sentence type | a tag that is not five bytes, a talker ID that is not two upper-case letters, another sentence type; GGA without exactly 15 fields, RMC without 12 to 14 |
| Time `hhmmss[.sss]` | fewer than six bytes, a non-digit, hours above 23, minutes or seconds above 59, a byte other than `.` after the seconds, an empty or non-digit fraction |
| Coordinates `ddmm[.mmm]`, `dddmm[.mmm]` | a hemisphere other than `N`/`S` or `E`/`W`, too few digits, minutes of 60 or more, a byte other than `.` after the minutes, a bad fraction, latitude above 90° or longitude above 180° |
| Numbers | fix quality, satellites: not plain digits or too large for `int`; HDOP, speed, course: a sign, an exponent, a leading or trailing `.`, `nan`, `inf`; a course above 360° |
| Validity | GGA with fix quality 0 or above 8; RMC with a status other than `A` (such as `V`) |
| Projector | a time outside `[0, 86400)` or not finite; a latitude outside `[-90, 90]` or a longitude outside `[-180, 180]`, or not finite; hand-built sentences with quality `<= 0` or a status other than `A`; any sentence other than GGA and RMC |

## Tests

[tests/nmea_tests.cpp](../tests/nmea_tests.cpp) is the `nmea_tests` target of `ctest`. Its 43 test functions are in four groups:

- **Framer**: valid sentences, both line endings, hex digits in either case, a single flipped bit, a swapped pair (which XOR cannot detect, so the test expects it to pass), every malformed checksum, the length limit, junk between sentences, a stream of sentences, and how long `sentence()` stays valid.
- **Tokeniser**: empty fields, the field count, the 32-field limit, the space delimiter of KITTI OXTS lines, and views that point into the input.
- **GGA and RMC**: one valid sentence of each, whole numbers without a fraction, and one sentence with a correct checksum for every rejection in the table above.
- **Projector**: invalid fixes before and after the origin exists, a crossing of UTC midnight, the same projection as `KittiScenario()`, and an end-to-end stream from bytes to `GnssFix`.

Every rejection case is a sentence that differs from a valid one in a single field, so a test fails only if that one check is missing.

## Measuring the coverage

`tools/report.py` measures the coverage with LLVM source-based coverage and judges criterion 6 against `kCriterion6MinCoverage = 0.95` in [targets.h](../include/sensor_fusion/ekf/targets.h). It builds `nmea_tests` alone in `<build>/coverage` with clang, runs it, and counts the lines and branches of `include/sensor_fusion/io/nmea/`. The same steps by hand:

```bash
cmake -S . -B build/coverage -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_BUILD_TYPE=Debug \
  "-DCMAKE_CXX_FLAGS=-fprofile-instr-generate -fcoverage-mapping"
cmake --build build/coverage --target nmea_tests
LLVM_PROFILE_FILE=build/coverage/nmea_tests.profraw build/coverage/nmea_tests
llvm-profdata merge -sparse build/coverage/nmea_tests.profraw -o build/coverage/nmea_tests.profdata
llvm-cov report build/coverage/nmea_tests -instr-profile build/coverage/nmea_tests.profdata \
  include/sensor_fusion/io/nmea/
```

On macOS, prefix `llvm-profdata` and `llvm-cov` with `xcrun`. `llvm-cov show ... -show-branches=count` marks every branch that no test took.

Only `nmea_tests` runs in this build. Lines that other tests reach, such as the CLI's, do not count.

## Result at the time of writing

Apple clang 21, macOS, 2026-12-21.

| File | Lines | Branches |
| --- | --- | --- |
| `nmea_framer.h` | 67/67 | 38/38 |
| `nmea_sentences.h` | 299/299 | 164/164 |
| `nmea_tokeniser.h` | 31/31 | 10/10 |
| Total | 397/397, 100% | 212/212, 100% |

[docs/report/summary.md](report/summary.md) has the numbers of the last report run. Other LLVM versions count a few lines differently.

Before this work the report showed 94.1% of the lines and 89.6% of the branches. Two changes closed the gap:

- **Tests** for every rejection that a sentence can reach and the earlier tests missed. These include the talker ID, a byte other than `.` after the seconds or minutes, a satellite count that overflows `int`, too many fields, and the projector's range checks.
- **Guards that no input reaches were removed** rather than worked around:
  - `ptr != end` after `std::from_chars`: the field is all digits, so it is read whole or reported as out of range.
  - The length check of the sentence type: the callers pass `"GGA"` or `"RMC"`, and a longer type cannot equal the three bytes after the talker ID anyway.
  - `std::isfinite` of a coordinate: at most 999 degrees and under 60 minutes.
  - The framer's `switch` over its four states became an `if` chain. A `switch` that names every state still has an implicit default that no byte reaches, and its `return false` after the `switch` was dead code.

## Limits

- The tests are hand-written. There is no fuzzing yet.
- Full coverage shows that every check runs at least once. It does not show that the checks are complete.
- Only GGA and RMC are parsed. The projector skips other sentence types without an error.
- XOR does not catch two swapped bytes in the same sentence. Such a sentence is rejected only if a field check fails.
