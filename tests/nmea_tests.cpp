#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "sensor_fusion/ekf/scenario.h"
#include "sensor_fusion/io/imu/imu.h"
#include "sensor_fusion/io/kitti/kitti_scenario.h"
#include "sensor_fusion/io/nmea/nmea_framer.h"
#include "sensor_fusion/io/nmea/nmea_sentences.h"
#include "sensor_fusion/io/nmea/nmea_tokeniser.h"

namespace {

using sensor_fusion::GgaSentence;
using sensor_fusion::GnssFix;
using sensor_fusion::ImuSample;
using sensor_fusion::kKnotsToMps;
using sensor_fusion::kMaxFields;
using sensor_fusion::KittiReadResult;
using sensor_fusion::KittiScenario;
using sensor_fusion::NmeaFields;
using sensor_fusion::NmeaGnssProjector;
using sensor_fusion::NmeaParser;
using sensor_fusion::OxtsRecord;
using sensor_fusion::ParseGga;
using sensor_fusion::ParseRmc;
using sensor_fusion::RmcSentence;
using sensor_fusion::Scenario;
using sensor_fusion::SplitFields;

int failure_count = 0;

void Check(bool ok, const char* text, int line) {
  if (!ok) {
    std::cerr << "line " << line << ": " << text << '\n';
    ++failure_count;
  }
}

#define CHECK(condition) \
  Check(static_cast<bool>(condition), #condition, __LINE__)

using Sentences = std::vector<std::string>;

constexpr std::string_view kGgaBody =
    "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
constexpr std::string_view kGga =
    "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
constexpr std::string_view kRmcBody =
    "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";
constexpr std::string_view kRmc =
    "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n";

constexpr std::size_t kMaxBodySize = NmeaParser::kMaxBodySize;

// Sentences are copied on the byte that completes them, because sentence()
// is only a view of the parser's buffer.
Sentences Collect(NmeaParser& parser, std::string_view input) {
  Sentences sentences;
  for (const char byte : input) {
    if (parser.ReceiveByte(static_cast<unsigned char>(byte))) {
      sentences.emplace_back(parser.sentence());
    }
  }
  return sentences;
}

Sentences Collect(std::string_view input) {
  NmeaParser parser;
  return Collect(parser, input);
}

bool Accepts(std::string_view input, std::string_view expected) {
  const Sentences sentences = Collect(input);
  return sentences.size() == 1 && sentences.front() == expected;
}

// A rejected input yields nothing and must not break the sentence after it.
bool Rejects(std::string_view input) {
  NmeaParser parser;
  return Collect(parser, input).empty() &&
         Collect(parser, "$AB*03\r\n") == Sentences{"AB"};
}

// Builds a sentence with a correct checksum, so that a test can reject it for
// another reason. The literal sentences above keep this helper honest.
std::string Frame(std::string_view body) {
  constexpr std::string_view kDigits = "0123456789ABCDEF";

  std::uint8_t checksum = 0;
  for (const char byte : body) {
    checksum ^= static_cast<std::uint8_t>(byte);
  }

  std::string sentence = "$";
  sentence += body;
  sentence += '*';
  sentence += kDigits[checksum / 16];
  sentence += kDigits[checksum % 16];
  sentence += "\r\n";
  return sentence;
}

void TestInitialState() {
  const NmeaParser parser;
  CHECK(parser.sentence().empty());
}

void TestValidSentences() {
  CHECK(Accepts("$AB*03\r\n", "AB"));
  CHECK(Accepts(kGga, kGgaBody));
  CHECK(Accepts(kRmc, kRmcBody));
}

void TestLineEndings() {
  CHECK(Accepts("$AB*03\n", "AB"));
  CHECK(Accepts("$AB*03\r\n", "AB"));
  CHECK(Accepts("$AB*03\r\r\n", "AB"));
  CHECK(Collect("$AB*03").empty());
  CHECK(Collect("$AB*03\r").empty());
}

void TestHexCase() {
  CHECK(Accepts("$AJ*0B\r\n", "AJ"));
  CHECK(Accepts("$AJ*0b\r\n", "AJ"));
  CHECK(Accepts("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,"
                "003.1,W*6a\r\n",
                kRmcBody));
}

void TestEmptyBodyAndFields() {
  CHECK(Accepts("$*00\r\n", ""));
  CHECK(Accepts("$,,,*2C\r\n", ",,,"));
  CHECK(Accepts(Frame("GPGGA,,,,,,0,,,,,,,,"), "GPGGA,,,,,,0,,,,,,,,"));
}

void TestTrueOnlyOnLastByte() {
  NmeaParser parser;
  for (std::size_t index = 0; index + 1 < kGga.size(); ++index) {
    CHECK(!parser.ReceiveByte(static_cast<unsigned char>(kGga[index])));
  }
  CHECK(parser.ReceiveByte(static_cast<unsigned char>(kGga.back())));
  CHECK(parser.sentence() == kGgaBody);
}

void TestChecksumMismatch() {
  CHECK(Rejects("$AB*04\r\n"));
  CHECK(Rejects("$AB*13\r\n"));
  CHECK(Rejects("$AB*30\r\n"));
  CHECK(Rejects("$AB*00\r\n"));
  CHECK(Rejects("$AB*FF\r\n"));
  CHECK(Rejects("$*01\r\n"));
  CHECK(Rejects("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,"
                ",*48\r\n"));
}

void TestSingleBitCorruption() {
  for (std::size_t index = 0; index < kGga.size(); ++index) {
    for (int bit = 0; bit < 8; ++bit) {
      std::string corrupted(kGga);
      const int flipped = static_cast<unsigned char>(kGga[index]) ^ (1 << bit);
      corrupted[index] = static_cast<char>(flipped);
      CHECK(Rejects(corrupted));
    }
  }
}

void TestTranspositionIsNotDetected() { CHECK(Accepts("$BA*03\r\n", "BA")); }

void TestMalformedChecksum() {
  CHECK(Rejects("$AB*0G\r\n"));
  CHECK(Rejects("$AB*G3\r\n"));
  CHECK(Rejects("$AB*\r\n"));
  CHECK(Rejects("$AB*3\r\n"));
  CHECK(Rejects("$AB*033\r\n"));
  CHECK(Rejects("$AB**03\r\n"));
  CHECK(Rejects("$AB*0 3\r\n"));
}

void TestMissingChecksum() {
  CHECK(Rejects("$AB\r\n"));
  CHECK(Rejects("$AB\n"));
  CHECK(Rejects("$AB\r*03\r\n"));
  CHECK(Rejects("$AB\n*03\r\n"));
}

void TestJunkAfterChecksum() {
  CHECK(Rejects("$AB*03X\r\n"));
  CHECK(Rejects("$AB*03 \r\n"));
  CHECK(Rejects("$AB*03\rX\n"));
}

void TestBodyByteRange() {
  for (int value = 0; value <= 0xFF; ++value) {
    if (value == '$' || value == '*') {
      continue;
    }

    std::string body = "A";
    body += static_cast<char>(value);
    body += 'B';

    const bool printable = value >= 0x20 && value <= 0x7E;
    CHECK(printable ? Accepts(Frame(body), body) : Rejects(Frame(body)));
  }
}

void TestBytesOutsideSentences() {
  CHECK(Accepts("garbage$AB*03\r\n", "AB"));
  CHECK(Accepts("\r\n\r\n$AB*03\r\n", "AB"));
  CHECK(Accepts("\xFF\x80*03\r\n$AB*03\r\n", "AB"));
  CHECK(Rejects("AB*03\r\n"));
  CHECK(Rejects("*03\r\n"));
  CHECK(Rejects("\r\n"));
}

void TestDollarRestartsSentence() {
  CHECK(Accepts("$$AB*03\r\n", "AB"));
  CHECK(Accepts("$XY$AB*03\r\n", "AB"));
  CHECK(Accepts("$XY*$AB*03\r\n", "AB"));
  CHECK(Accepts("$XY*0$AB*03\r\n", "AB"));
  CHECK(Accepts("$XY*03$AB*03\r\n", "AB"));
  CHECK(Accepts("$XY*03\r$AB*03\r\n", "AB"));
}

void TestLengthLimit() {
  const std::string longest(kMaxBodySize, 'A');
  const std::string too_long(kMaxBodySize + 1, 'A');
  const std::string far_too_long(kMaxBodySize * 4, 'A');

  CHECK(Accepts(Frame(longest), longest));
  CHECK(Rejects(Frame(too_long)));
  CHECK(Rejects(Frame(far_too_long)));
}

// NMEA 0183 allows 82 characters per sentence, including '$' and CR LF.
void TestStandardSentenceLength() {
  CHECK(kMaxBodySize == 76);

  const std::string longest = Frame(std::string(kMaxBodySize, 'A'));
  CHECK(longest.size() == 82);
  CHECK(Accepts(longest, std::string(kMaxBodySize, 'A')));

  const std::string too_long = Frame(std::string(kMaxBodySize + 1, 'A'));
  CHECK(too_long.size() == 83);
  CHECK(Rejects(too_long));
}

void TestStreamOfSentences() {
  std::string stream = "noise";
  stream += kGga;
  stream += "$AB*04\r\n";
  stream += "$AB*03\r\n";
  stream += "$AB*03\n";
  stream += "$AB";
  stream += kRmc;

  const Sentences expected = {std::string(kGgaBody), "AB", "AB",
                              std::string(kRmcBody)};
  CHECK(Collect(stream) == expected);
}

void TestSentenceSurvivesUntilNextDollar() {
  NmeaParser parser;
  CHECK(Collect(parser, "$AB*03\r\n") == Sentences{"AB"});
  CHECK(parser.sentence() == "AB");

  CHECK(Collect(parser, "noise*\r\n").empty());
  CHECK(parser.sentence() == "AB");

  CHECK(Collect(parser, "$").empty());
  CHECK(parser.sentence().empty());
}

bool SplitsInto(std::string_view sentence,
                const std::vector<std::string_view>& expected,
                char delimiter = ',') {
  const std::optional<NmeaFields> fields = SplitFields(sentence, delimiter);
  if (!fields.has_value() || fields->size() != expected.size()) {
    return false;
  }
  for (std::size_t index = 0; index < expected.size(); ++index) {
    if (fields->field(index) != expected[index]) {
      return false;
    }
  }
  return true;
}

// Joins `count` copies of "X" with commas, giving exactly count - 1 commas.
std::string RepeatedFields(std::size_t count) {
  std::string sentence = "X";
  for (std::size_t index = 1; index < count; ++index) {
    sentence += ",X";
  }
  return sentence;
}

void TestSplitPlainFields() {
  CHECK(SplitsInto("A", {"A"}));
  CHECK(SplitsInto("A,B", {"A", "B"}));
  CHECK(SplitsInto("GGA,1,2.5,N", {"GGA", "1", "2.5", "N"}));
}

void TestSplitEmptyFields() {
  CHECK(SplitsInto("", {""}));
  CHECK(SplitsInto(",", {"", ""}));
  CHECK(SplitsInto(",,,", {"", "", "", ""}));
  CHECK(SplitsInto(",A", {"", "A"}));
  CHECK(SplitsInto("A,", {"A", ""}));
  CHECK(SplitsInto("A,,B", {"A", "", "B"}));
}

void TestSplitKeepsContentAsIs() {
  CHECK(SplitsInto(" A , B ", {" A ", " B "}));
  CHECK(SplitsInto("AB*03", {"AB*03"}));
  CHECK(SplitsInto("$GP,GGA\r\n", {"$GP", "GGA\r\n"}));
}

void TestSplitRealSentences() {
  CHECK(SplitsInto(kGgaBody, {"GPGGA", "123519", "4807.038", "N", "01131.000",
                              "E", "1", "08", "0.9", "545.4", "M", "46.9", "M",
                              "", ""}));
  CHECK(SplitsInto(kRmcBody, {"GPRMC", "123519", "A", "4807.038", "N",
                              "01131.000", "E", "022.4", "084.4", "230394",
                              "003.1", "W"}));
}

void TestSplitSpaceDelimiter() {
  CHECK(SplitsInto("A", {"A"}, ' '));
  CHECK(SplitsInto("A B C", {"A", "B", "C"}, ' '));
  CHECK(SplitsInto("", {""}, ' '));
  CHECK(SplitsInto(" ", {"", ""}, ' '));
  CHECK(SplitsInto("A  B", {"A", "", "B"}, ' '));
  CHECK(SplitsInto(" A", {"", "A"}, ' '));
  CHECK(SplitsInto("A ", {"A", ""}, ' '));
}

void TestSplitSpaceDelimiterIgnoresOtherSeparators() {
  CHECK(SplitsInto("1,5 2", {"1,5", "2"}, ' '));
  CHECK(SplitsInto("A\tB C", {"A\tB", "C"}, ' '));
  CHECK(SplitsInto("1 2\r\n", {"1", "2\r\n"}, ' '));
  CHECK(SplitsInto("A,B C", {"A", "B C"}, ','));
  CHECK(SplitsInto("A,B C", {"A", "B C"}));
}

void TestSplitKittiOxtsLine() {
  // Shaped like a KITTI oxts record: 30 space-separated values. The numbers
  // are illustrative, not taken from a real drive.
  constexpr std::string_view kLine =
      "49.015003823272 8.4342971002335 116.43032836914 0.035752 0.00903 "
      "-2.6087069803847 -4.1729700268209 2.4888127772796 0.12542351318744 "
      "4.8216164543621 0.081180209286318 0.26213843786713 0.2068395575419 "
      "9.7920389437861 -0.35232463246227 0.67116108941043 9.7487722519064 "
      "-0.0070934627317466 -0.0034766233853478 0.030541962571628 "
      "-0.0057622734932009 -0.0049123227213927 0.030683538040474 "
      "0.21650295197093 0.12401215202203 4 10 4 4 0";

  const std::optional<NmeaFields> fields = SplitFields(kLine, ' ');
  CHECK(fields.has_value());
  if (fields.has_value()) {
    CHECK(fields->size() == 30);
    CHECK(fields->field(0) == "49.015003823272");
    CHECK(fields->field(5) == "-2.6087069803847");
    CHECK(fields->field(26) == "10");
    CHECK(fields->field(29) == "0");
    CHECK(fields->field(30).empty());
  }

  CHECK(SplitsInto(kLine, {kLine}));
}

void TestFieldCountIsCommasPlusOne() {
  for (std::size_t count = 1; count <= kMaxFields; ++count) {
    const std::optional<NmeaFields> fields = SplitFields(RepeatedFields(count));
    CHECK(fields.has_value() && fields->size() == count);
  }
}

void TestTooManyFields() {
  CHECK(!SplitFields(RepeatedFields(kMaxFields + 1)).has_value());
  CHECK(!SplitFields(std::string(kMaxFields, ',')).has_value());
  CHECK(SplitFields(std::string(kMaxFields - 1, ',')).has_value());
  CHECK(!SplitFields(std::string(kMaxBodySize, ',')).has_value());
}

void TestFieldOutOfRange() {
  const NmeaFields empty;
  CHECK(empty.size() == 0);
  CHECK(empty.field(0).empty());

  const std::optional<NmeaFields> fields = SplitFields("A,B");
  CHECK(fields.has_value());
  if (fields.has_value()) {
    CHECK(fields->field(1) == "B");
    CHECK(fields->field(2).empty());
    CHECK(fields->field(kMaxFields).empty());
    CHECK(fields->field(static_cast<std::size_t>(-1)).empty());
  }
}

void TestPushCapacity() {
  NmeaFields fields;
  for (std::size_t index = 0; index < kMaxFields; ++index) {
    CHECK(fields.Push(index + 1 == kMaxFields ? "last" : "X"));
  }
  CHECK(!fields.Push("extra"));
  CHECK(fields.size() == kMaxFields);
  CHECK(fields.field(kMaxFields - 1) == "last");
}

void TestFieldsPointIntoSentence() {
  constexpr std::string_view kSentence = "AB,,C";
  const std::optional<NmeaFields> fields = SplitFields(kSentence);
  CHECK(fields.has_value());
  if (fields.has_value()) {
    CHECK(fields->field(0).data() == kSentence.data());
    CHECK(fields->field(1).data() == kSentence.data() + 3);
    CHECK(fields->field(2).data() == kSentence.data() + 4);
  }
}

void TestFramerOutputIntoTokeniser() {
  NmeaParser parser;
  bool completed = false;
  for (const char byte : kGga) {
    completed = parser.ReceiveByte(static_cast<unsigned char>(byte));
  }
  CHECK(completed);

  const std::optional<NmeaFields> fields = SplitFields(parser.sentence());
  CHECK(fields.has_value());
  if (fields.has_value()) {
    CHECK(fields->size() == 15);
    CHECK(fields->field(0) == "GPGGA");
    CHECK(fields->field(2) == "4807.038");
    CHECK(fields->field(3) == "N");
    CHECK(fields->field(6) == "1");
    CHECK(fields->field(14).empty());
  }
}

bool Near(double actual, double expected, double tolerance = 1e-9) {
  return std::abs(actual - expected) <= tolerance;
}

void TestParseGgaValid() {
  const std::optional<GgaSentence> gga = ParseGga(kGgaBody);
  CHECK(gga.has_value());
  if (gga.has_value()) {
    CHECK(Near(gga->utc_seconds, 12.0 * 3600.0 + 35.0 * 60.0 + 19.0));
    CHECK(Near(gga->latitude_deg, 48.0 + 7.038 / 60.0));
    CHECK(Near(gga->longitude_deg, 11.0 + 31.0 / 60.0));
    CHECK(gga->fix_quality == 1);
    CHECK(gga->satellites == 8);
    CHECK(Near(gga->hdop, 0.9));
  }

  // Modern talker IDs, southern/western hemispheres, fractional time.
  for (const std::string_view tag : {"GNGGA", "GLGGA", "GAGGA", "GBGGA", "BDGGA"}) {
    const std::string body = std::string(tag) + ",000102.50,3352.1234,S,15112.5678,W,4,12,0.75,10.0,M,0.0,M,,";
    const std::optional<GgaSentence> parsed = ParseGga(body);
    CHECK(parsed.has_value());
    if (parsed.has_value()) {
      CHECK(Near(parsed->utc_seconds, 62.5));
      CHECK(Near(parsed->latitude_deg, -(33.0 + 52.1234 / 60.0)));
      CHECK(Near(parsed->longitude_deg, -(151.0 + 12.5678 / 60.0)));
      CHECK(parsed->fix_quality == 4);
      CHECK(parsed->satellites == 12);
      CHECK(Near(parsed->hdop, 0.75));
    }
  }

  // Zero coordinates on S/W hemispheres must not produce negative zero, and
  // boundary valid values are accepted.
  const std::optional<GgaSentence> boundary = ParseGga("GPGGA,235959.999,0000.000,S,00000.000,W,8,0,0.0,,,,,,");
  CHECK(boundary.has_value());
  if (boundary.has_value()) {
    CHECK(Near(boundary->utc_seconds, 86399.999));
    CHECK(boundary->latitude_deg == 0.0 && !std::signbit(boundary->latitude_deg));
    CHECK(boundary->longitude_deg == 0.0 && !std::signbit(boundary->longitude_deg));
    CHECK(boundary->fix_quality == 8);
    CHECK(boundary->satellites == 0);
    CHECK(boundary->hdop == 0.0);
  }

  // Exact pole and antimeridian coordinates.
  CHECK(ParseGga("GNGGA,120000,9000.000,N,18000.000,E,2,10,1.2,,,,,,").has_value());
}

void TestParseGgaRejectsQualityZeroAndCorruptFields() {
  // Zero fix quality must be rejected.
  CHECK(!ParseGga("GPGGA,123519,4807.038,N,01131.000,E,0,08,0.9,545.4,M,46.9,M,,").has_value());

  // Wrong sentence type, talker ID, or field count.
  CHECK(!ParseGga(kRmcBody).has_value());
  CHECK(!ParseGga("GGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,").has_value());
  CHECK(!ParseGga("12GGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,").has_value());
  CHECK(!ParseGga("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,").has_value());
  CHECK(!ParseGga("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,,").has_value());

  // Corrupted UTC time.
  for (const std::string_view bad_time : {"", "12351", "240000", "126000", "120060", "123519.", "123519.a", "+123519", "12:35:19", "ab3519"}) {
    const std::string body = "GPGGA," + std::string(bad_time) + ",4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }

  // Corrupted latitude / hemisphere.
  for (const std::string_view bad_lat : {"", "480.038", "4860.000", "9000.001", "9100.000", "4807.", "4807.03a", "+4807.038", "48.07038"}) {
    const std::string body = "GPGGA,123519," + std::string(bad_lat) + ",N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
  for (const std::string_view bad_ns : {"", "E", "W", "n", "NN"}) {
    const std::string body = "GPGGA,123519,4807.038," + std::string(bad_ns) + ",01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }

  // Corrupted longitude / hemisphere.
  for (const std::string_view bad_lon : {"", "1131.000", "01160.000", "18000.001", "18100.000", "01131.", "01131.00a", "-01131.000"}) {
    const std::string body = "GPGGA,123519,4807.038,N," + std::string(bad_lon) + ",E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
  for (const std::string_view bad_ew : {"", "N", "S", "e", "EE"}) {
    const std::string body = "GPGGA,123519,4807.038,N,01131.000," + std::string(bad_ew) + ",1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }

  // Corrupted quality, satellites, HDOP.
  for (const std::string_view bad_qual : {"", "0", "9", "-1", "+1", "1.0", "x"}) {
    const std::string body = "GPGGA,123519,4807.038,N,01131.000,E," + std::string(bad_qual) + ",08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
  for (const std::string_view bad_sats : {"", "-1", "+8", "8.5", "08a", " 8"}) {
    const std::string body = "GPGGA,123519,4807.038,N,01131.000,E,1," + std::string(bad_sats) + ",0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
  for (const std::string_view bad_hdop : {"", "-0.0", "-0.1", "+0.9", ".9", "1.", "1e2", "1.2.3", "nan", "inf", "0.9x", " 0.9"}) {
    const std::string body = "GPGGA,123519,4807.038,N,01131.000,E,1,08," + std::string(bad_hdop) + ",545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
}

void TestParseRmcValid() {
  const std::optional<RmcSentence> rmc = ParseRmc(kRmcBody);
  CHECK(rmc.has_value());
  if (rmc.has_value()) {
    CHECK(Near(rmc->utc_seconds, 12.0 * 3600.0 + 35.0 * 60.0 + 19.0));
    CHECK(rmc->status == 'A');
    CHECK(Near(rmc->latitude_deg, 48.0 + 7.038 / 60.0));
    CHECK(Near(rmc->longitude_deg, 11.0 + 31.0 / 60.0));
    CHECK(Near(rmc->speed_knots, 22.4));
    CHECK(Near(rmc->speed_mps(), 22.4 * kKnotsToMps));
    CHECK(Near(rmc->course_deg, 84.4));
  }

  // NMEA 2.3+ (13 fields with mode indicator) and NMEA 4.10 (14 fields).
  const std::optional<RmcSentence> rmc_gn = ParseRmc("GNRMC,081530.25,A,4900.560865,N,00826.228065,E,0.0,360.0,260911,,,A");
  CHECK(rmc_gn.has_value());
  if (rmc_gn.has_value()) {
    CHECK(Near(rmc_gn->utc_seconds, 8.0 * 3600.0 + 15.0 * 60.0 + 30.25));
    CHECK(Near(rmc_gn->speed_knots, 0.0));
    CHECK(Near(rmc_gn->course_deg, 360.0));
  }

  CHECK(ParseRmc("GLRMC,081530,A,4900.000,S,00826.000,W,10.5,0.0,260911,,,A,V").has_value());
}

void TestParseRmcRejectsStatusVAndCorruptFields() {
  // Status 'V' (void) must be rejected.
  CHECK(!ParseRmc("GPRMC,123519,V,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W").has_value());

  // Other invalid status values.
  for (const std::string_view bad_status : {"", "a", "AA", "N", "0"}) {
    const std::string body = "GPRMC,123519," + std::string(bad_status) + ",4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";
    CHECK(!ParseRmc(body).has_value());
  }

  // Wrong sentence type or field count.
  CHECK(!ParseRmc(kGgaBody).has_value());
  CHECK(!ParseRmc("GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,0").has_value());
  CHECK(!ParseRmc("GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,,,A,V,X").has_value());

  // Corrupted time and coordinates.
  CHECK(!ParseRmc("GPRMC,250000,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W").has_value());
  CHECK(!ParseRmc("GPRMC,123519,A,4865.038,N,01131.000,E,022.4,084.4,230394,003.1,W").has_value());
  CHECK(!ParseRmc("GPRMC,123519,A,4807.038,N,18500.000,E,022.4,084.4,230394,003.1,W").has_value());

  // Corrupted speed or course.
  for (const std::string_view bad_speed : {"", "-0.0", "-1.0", "+5.0", ".9", "1.", "1e2", "1.2.3", "nan", "inf", "abc"}) {
    const std::string body = "GPRMC,123519,A,4807.038,N,01131.000,E," + std::string(bad_speed) + ",084.4,230394,003.1,W";
    CHECK(!ParseRmc(body).has_value());
  }
  for (const std::string_view bad_course : {"", "-0.0", "-0.1", "360.1", "+84.4", ".9", "1.", "1e2", "1.2.3", "nan", "inf", "abc"}) {
    const std::string body = "GPRMC,123519,A,4807.038,N,01131.000,E,022.4," + std::string(bad_course) + ",230394,003.1,W";
    CHECK(!ParseRmc(body).has_value());
  }
}

// Each case below reaches one rejection that the tests above do not: the
// coverage of criterion 6 counts every branch of nmea_sentences.h.
void TestParseGgaRejectsRemainingCorruptFields() {
  // A talker ID must be two upper-case letters.
  for (const std::string_view bad_tag : {"gpGGA", "G1GGA", "GpGGA"}) {
    const std::string body = std::string(bad_tag) + ",123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
  // Fifteen fields, but another sentence type.
  CHECK(!ParseGga("GPXYZ,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,").has_value());

  // Time: a non-digit in the minutes or seconds, a byte other than '.' after
  // the seconds, a fraction byte below '0'.
  for (const std::string_view bad_time : {"12a519", "1235a9", "123519x5", "123519,5", "123519.5-", "123519./"}) {
    const std::string body = "GPGGA," + std::string(bad_time) + ",4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }

  // Coordinates: a byte other than '.' after the minutes, a fraction byte
  // below '0'.
  for (const std::string_view bad_lat : {"4807x038", "4807.0-3", "4807./"}) {
    const std::string body = "GPGGA,123519," + std::string(bad_lat) + ",N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
    CHECK(!ParseGga(body).has_value());
  }
  CHECK(!ParseGga("GPGGA,123519,4807.038,N,01131x000,E,1,08,0.9,545.4,M,46.9,M,,").has_value());

  // A count of satellites that does not fit in int.
  CHECK(!ParseGga("GPGGA,123519,4807.038,N,01131.000,E,1,99999999999,0.9,545.4,M,46.9,M,,").has_value());

  // More fields than SplitFields() keeps.
  const std::string too_many = "GPGGA" + std::string(sensor_fusion::kMaxFields, ',');
  CHECK(!ParseGga(too_many).has_value());
}

void TestParseAcceptsWholeNumbers() {
  // Time and coordinates without a fraction, HDOP, speed and course without
  // a decimal point.
  const std::optional<GgaSentence> gga = ParseGga("GPGGA,123519,4807,N,01131,E,1,08,1,545.4,M,46.9,M,,");
  CHECK(gga.has_value());
  if (gga.has_value()) {
    CHECK(Near(gga->latitude_deg, 48.0 + 7.0 / 60.0));
    CHECK(Near(gga->longitude_deg, 11.0 + 31.0 / 60.0));
    CHECK(gga->hdop == 1.0);
  }
  const std::optional<RmcSentence> rmc = ParseRmc("GPRMC,123519,A,4807.038,N,01131.000,E,22,84,230394,003.1,W");
  CHECK(rmc.has_value());
  if (rmc.has_value()) {
    CHECK(rmc->speed_knots == 22.0);
    CHECK(rmc->course_deg == 84.0);
  }
}

void TestParseRmcRejectsRemainingCorruptFields() {
  // Twelve fields, but another sentence type.
  CHECK(!ParseRmc("GPXYZ,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W").has_value());
  // More fields than SplitFields() keeps.
  const std::string too_many = "GPRMC" + std::string(sensor_fusion::kMaxFields, ',');
  CHECK(!ParseRmc(too_many).has_value());
}

void TestProjectorRejectsRemainingInvalidFixes() {
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  NmeaGnssProjector projector;
  // Every coordinate check, before and after the origin exists.
  for (int pass = 0; pass < 2; ++pass) {
    CHECK(!projector.ProjectFix(1000.0, kNan, 11.0).has_value());
    CHECK(!projector.ProjectFix(1000.0, -91.0, 11.0).has_value());
    CHECK(!projector.ProjectFix(1000.0, 48.0, kNan).has_value());
    CHECK(!projector.ProjectFix(1000.0, 48.0, 181.0).has_value());
    CHECK(!projector.ProjectFix(std::numeric_limits<double>::infinity(), 48.0, 11.0).has_value());
    CHECK(projector.has_origin() == (pass == 1));
    if (pass == 0) {
      CHECK(projector.ProjectFix(1000.0, 48.0, 11.0).has_value());
    }
  }

  // Parsed sentences are valid, but Push() also guards hand-made ones.
  NmeaGnssProjector fresh;
  GgaSentence gga;
  gga.fix_quality = 0;
  CHECK(!fresh.Push(gga).has_value());
  RmcSentence rmc;
  rmc.status = 'V';
  CHECK(!fresh.Push(rmc).has_value());
  CHECK(!fresh.PushSentence("GPGGA" + std::string(sensor_fusion::kMaxFields, ',')).has_value());
  CHECK(!fresh.has_origin());
}

void TestProjectionMatchesKittiScenario() {
  // Build a two-point KITTI drive and verify NmeaGnssProjector gives the exact
  // same east/north values as KittiScenario().
  KittiReadResult drive;
  const double lat0 = 49.0 + 0.560865 / 60.0;
  const double lon0 = 8.0 + 26.228065 / 60.0;
  const double lat1 = 49.0 + 0.566865 / 60.0;
  const double lon1 = 8.0 + 26.238065 / 60.0;

  OxtsRecord r0;
  r0.lat = lat0;
  r0.lon = lon0;
  OxtsRecord r1;
  r1.lat = lat1;
  r1.lon = lon1;
  drive.records = {r0, r1};
  drive.samples = {ImuSample{.t = 0.0, .accel = {}, .gyro = {}}, ImuSample{.t = 1.0, .accel = {}, .gyro = {}}};
  const Scenario kitti = KittiScenario(drive);

  NmeaGnssProjector projector;
  const std::optional<GnssFix> fix0 = projector.ProjectFix(1000.0, lat0, lon0);
  const std::optional<GnssFix> fix1 = projector.ProjectFix(1001.5, lat1, lon1);
  CHECK(fix0.has_value() && fix1.has_value());
  if (fix0.has_value() && fix1.has_value()) {
    CHECK(fix0->t == 0.0);
    CHECK(fix0->east == 0.0 && fix0->north == 0.0);
    CHECK(Near(fix1->t, 1.5));
    CHECK(Near(fix1->east, kitti.reference[1].state.east, 1e-12));
    CHECK(Near(fix1->north, kitti.reference[1].state.north, 1e-12));
  }

  // Invalid inputs to ProjectFix are rejected.
  CHECK(!projector.ProjectFix(std::numeric_limits<double>::quiet_NaN(), lat1, lon1).has_value());
  CHECK(!projector.ProjectFix(-1.0, lat1, lon1).has_value());
  CHECK(!projector.ProjectFix(86400.0, lat1, lon1).has_value());
  CHECK(!projector.ProjectFix(1002.0, 91.0, lon1).has_value());
  CHECK(!projector.ProjectFix(1002.0, lat1, -181.0).has_value());
}

void TestProjectorOriginIgnoresInvalidAndHandlesMidnight() {
  NmeaGnssProjector projector;
  CHECK(!projector.has_origin());

  // Invalid fixes and non-GGA/RMC sentences before the first valid fix must not
  // establish the origin.
  CHECK(!projector.PushSentence("GPGGA,235950,4807.038,N,01131.000,E,0,00,99.9,545.4,M,46.9,M,,").has_value());
  CHECK(!projector.PushSentence("GPRMC,235951,V,4807.038,N,01131.000,E,0.0,0.0,230394,,,N").has_value());
  CHECK(!projector.PushSentence("GPVTG,054.7,T,034.4,M,005.5,N,010.2,K").has_value());
  CHECK(!projector.has_origin());

  // First valid fix sets the origin.
  const std::optional<GnssFix> first = projector.PushSentence("GNGGA,235958.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
  CHECK(projector.has_origin());
  CHECK(first.has_value());
  if (first.has_value()) {
    CHECK(first->t == 0.0 && first->east == 0.0 && first->north == 0.0);
  }

  // Next fix crosses UTC midnight (23:59:58 -> 00:00:02.5 = +4.5 s).
  const std::optional<GnssFix> after_midnight = projector.PushSentence("GNRMC,000002.50,A,4807.098,N,01131.060,E,010.0,045.0,240394,,,A");
  CHECK(after_midnight.has_value());
  if (after_midnight.has_value()) {
    CHECK(Near(after_midnight->t, 4.5));
    CHECK(after_midnight->east > 0.0);
    CHECK(after_midnight->north > 0.0);
  }

  projector.Reset();
  CHECK(!projector.has_origin());
}

void TestEndToEndNmeaStreamToGnssFixes() {
  std::string stream = "noise";
  // Bad checksum (should be dropped by framer).
  stream += "$GPGGA,120000,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*00\r\n";
  // Quality 0 (framed OK, rejected by GGA parser).
  stream += Frame("GPGGA,120001,4807.038,N,01131.000,E,0,00,99.9,545.4,M,46.9,M,,");
  // Status V (framed OK, rejected by RMC parser).
  stream += Frame("GNRMC,120002,V,4807.038,N,01131.000,E,0.0,0.0,230394,,,N");
  // Valid GGA -> becomes origin (t = 0, east = 0, north = 0).
  stream += Frame("GNGGA,120005.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,");
  // Unsupported sentence type -> ignored.
  stream += Frame("GPGSV,1,1,04,01,40,083,46");
  // Valid RMC 1 second later, moved north by 1 arcminute (~1855.3 m).
  stream += Frame("GNRMC,120006.00,A,4808.038,N,01131.000,E,012.0,000.0,230394,,,A");

  NmeaParser framer;
  NmeaGnssProjector projector;
  std::vector<GnssFix> fixes;
  for (const char byte : stream) {
    if (framer.ReceiveByte(static_cast<unsigned char>(byte))) {
      const std::optional<GnssFix> fix = projector.PushSentence(framer.sentence());
      if (fix.has_value()) {
        fixes.push_back(*fix);
      }
    }
  }

  CHECK(fixes.size() == 2);
  if (fixes.size() == 2) {
    CHECK(fixes[0].t == 0.0 && fixes[0].east == 0.0 && fixes[0].north == 0.0);
    CHECK(Near(fixes[1].t, 1.0));
    CHECK(Near(fixes[1].east, 0.0));
    CHECK(Near(fixes[1].north, sensor_fusion::kEarthRadiusM * sensor_fusion::internal::Radians(1.0 / 60.0), 1e-9));
  }
}

}  // namespace

int main() {
  TestInitialState();
  TestValidSentences();
  TestLineEndings();
  TestHexCase();
  TestEmptyBodyAndFields();
  TestTrueOnlyOnLastByte();
  TestChecksumMismatch();
  TestSingleBitCorruption();
  TestTranspositionIsNotDetected();
  TestMalformedChecksum();
  TestMissingChecksum();
  TestJunkAfterChecksum();
  TestBodyByteRange();
  TestBytesOutsideSentences();
  TestDollarRestartsSentence();
  TestLengthLimit();
  TestStandardSentenceLength();
  TestStreamOfSentences();
  TestSentenceSurvivesUntilNextDollar();

  TestSplitPlainFields();
  TestSplitEmptyFields();
  TestSplitKeepsContentAsIs();
  TestSplitRealSentences();
  TestSplitSpaceDelimiter();
  TestSplitSpaceDelimiterIgnoresOtherSeparators();
  TestSplitKittiOxtsLine();
  TestFieldCountIsCommasPlusOne();
  TestTooManyFields();
  TestFieldOutOfRange();
  TestPushCapacity();
  TestFieldsPointIntoSentence();
  TestFramerOutputIntoTokeniser();

  TestParseGgaValid();
  TestParseGgaRejectsQualityZeroAndCorruptFields();
  TestParseRmcValid();
  TestParseRmcRejectsStatusVAndCorruptFields();
  TestParseGgaRejectsRemainingCorruptFields();
  TestParseAcceptsWholeNumbers();
  TestParseRmcRejectsRemainingCorruptFields();
  TestProjectorRejectsRemainingInvalidFixes();
  TestProjectionMatchesKittiScenario();
  TestProjectorOriginIgnoresInvalidAndHandlesMidnight();
  TestEndToEndNmeaStreamToGnssFixes();

  if (failure_count != 0) {
    std::cerr << failure_count << " checks failed\n";
    return 1;
  }

  std::cout << "All tests passed\n";
  return 0;
}
