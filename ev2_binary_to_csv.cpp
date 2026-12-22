// EV2 binary log to CSV.
// Build: g++ -std=c++17 -O2 ev2_binary_to_csv.cpp -o ev2_binary_to_csv
// Run:   ./ev2_binary_to_csv input.bin output_prefix

#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using Bytes = std::vector<std::uint8_t>;
using Columns = std::vector<std::string>;
using Record = std::map<std::string, std::string>;

// Little-endian value readers
// Offsets are relative to the start of a frame. Call only after length validation.
std::uint16_t u16(const Bytes& b, std::size_t p) {
    return std::uint16_t(b[p]) | (std::uint16_t(b[p + 1]) << 8);
}

std::uint32_t u32(const Bytes& b, std::size_t p) {
    return std::uint32_t(b[p]) | (std::uint32_t(b[p + 1]) << 8) |
           (std::uint32_t(b[p + 2]) << 16) | (std::uint32_t(b[p + 3]) << 24);
}

std::int16_t i16(const Bytes& b, std::size_t p) {
    auto v = u16(b, p);
    std::int16_t result;
    std::memcpy(&result, &v, sizeof(result));
    return result;
}

std::int32_t i32(const Bytes& b, std::size_t p) {
    auto v = u32(b, p);
    std::int32_t result;
    std::memcpy(&result, &v, sizeof(result));
    return result;
}

float f32(const Bytes& b, std::size_t p) {
    auto v = u32(b, p);
    float result;
    static_assert(sizeof(result) == sizeof(v), "32-bit float required");
    std::memcpy(&result, &v, sizeof(result));
    return result;
}

std::uint16_t crc16(const Bytes& b, std::size_t begin, std::size_t end) {
    std::uint16_t crc = 0xffff;
    for (auto i = begin; i < end; ++i) {
        crc ^= std::uint16_t(b[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? std::uint16_t((crc << 1) ^ 0x1021)
                                 : std::uint16_t(crc << 1);
        }
    }
    return crc;
}

void put(Record& r, const std::string& key, double v) {
    std::ostringstream s;
    s << std::setprecision(12) << v;
    r[key] = s.str();
}

const std::map<std::string, Columns> columns = {
    {"euler", {"device_timestamp_ms", "yaw_deg", "pitch_deg", "roll_deg"}},
    {"quaternion", {"device_timestamp_ms", "w", "x", "y", "z"}},
    {"imu",
     {"device_timestamp_ms", "gx_deg_s", "gy_deg_s", "gz_deg_s",
      "ax_m_s2", "ay_m_s2", "az_m_s2", "temperature_raw", "temperature_c"}},
    {"gnss",
     {"device_timestamp_ms", "systime_ms", "fix_time_ms", "receiver",
      "fix_type", "svnum", "sat_view_cnt", "enb", "version",
      "year", "month", "day", "hour", "minute", "second", "subsec_raw",
      "subsec_sec", "latitude_raw", "latitude_deg", "longitude_raw",
      "longitude_deg", "altitude_m", "geoid_m", "course_deg", "velocity_m_s",
      "up_velocity_m_s", "accuracy_m", "alt_accuracy_m", "spd_accuracy_m_s",
      "dir_accuracy_deg", "up_spd_accuracy_m_s", "major_axis_m", "minor_axis_m",
      "orient_deg", "hdop", "pdop", "vdop", "true_heading_deg",
      "heading_accuracy_deg", "diff_age_s", "latency_ms", "sv_type",
      "data_exist", "pos_fix_mode", "fix_indicator", "vel_fix_mode", "status",
      "hdg_sol", "baseline_m", "baseline_accuracy_m"}},
    {"fusion",
     {"device_timestamp_ms", "latitude_raw", "longitude_raw", "latitude_deg",
      "longitude_deg", "altitude_m", "course_deg", "velocity_m_s",
      "confidence_raw", "reliability_raw"}}
};

// LEN includes CMD and CRC. GNSS v1 and v2 have different lengths.
bool valid_length(std::uint8_t cmd, std::uint8_t len, const Bytes& b, std::size_t p) {
    switch (cmd) {
    case 0x10:
        return len == 19;
    case 0x11:
        return len == 23;
    case 0x12:
        return len == 33;
    case 0x14:
        return len == 29;
    case 0x18:
        // Version byte at offset 121 exists in both documented layouts.
        if (len == 123) {
            return b[p + 121] == 1;
        }
        // Later versions may append fields after the documented v2 fields.
        return len >= 131 && b[p + 121] >= 2;
    default:
        return false;
    }
}

void decode(std::uint8_t cmd, const Bytes& b, std::size_t p, Record& r) {
    auto U16 = [&](std::size_t o) { return u16(b, p + o); };
    auto U32 = [&](std::size_t o) { return u32(b, p + o); };
    auto I32 = [&](std::size_t o) { return i32(b, p + o); };
    auto F = [&](std::size_t o) { return f32(b, p + o); };
    auto B = [&](std::size_t o) { return b[p + o]; };
    auto P = [&](const std::string& k, double v) { put(r, k, v); };
    P("device_timestamp_ms", U32(4));
    switch (cmd) {
    case 0x10:
        P("yaw_deg", F(8));
        P("pitch_deg", F(12));
        P("roll_deg", F(16));
        break;
    case 0x11:
        P("w", F(8));
        P("x", F(12));
        P("y", F(16));
        P("z", F(20));
        break;
    case 0x12: {
        P("gx_deg_s", F(8));
        P("gy_deg_s", F(12));
        P("gz_deg_s", F(16));
        P("ax_m_s2", F(20));
        P("ay_m_s2", F(24));
        P("az_m_s2", F(28));
        auto t = i16(b, p + 32);
        P("temperature_raw", t);
        P("temperature_c", t * 0.01);
        break;
    }
    case 0x14:
        P("latitude_raw", I32(8));
        P("longitude_raw", I32(12));
        P("latitude_deg", I32(8) * 1e-7);
        P("longitude_deg", I32(12) * 1e-7);
        P("altitude_m", F(16));
        P("course_deg", F(20));
        P("velocity_m_s", F(24));
        P("confidence_raw", B(28));
        P("reliability_raw", B(29));
        break;
    case 0x18: {
        const auto enb = U32(16);
        const auto has = [&](unsigned bit) { return (enb & (std::uint32_t(1) << bit)) != 0; };
        P("systime_ms", U32(8));
        P("receiver", B(12));
        P("fix_type", B(13));
        P("sat_cnt", B(14));
        P("sat_view_cnt", B(15));
        P("enb", enb);
        P("version", B(121));
        P("sv_type", U16(114));
        P("data_exist", B(116));
        P("pos_fix_mode", B(117));
        P("fix_indicator", B(118));
        P("vel_fix_mode", B(119));
        P("status", B(120));
        if (has(0)) {
            P("year", U16(20));
            P("month", B(22));
            P("day", B(23));
            P("hour", B(24));
            P("minute", B(25));
            P("second", B(26));
            P("subsec_raw", B(27));
            P("subsec_sec", B(27) * 0.01);
        }
        if (has(1)) {
            P("latitude_raw", I32(28));
            P("longitude_raw", I32(32));
            P("latitude_deg", I32(28) * 1e-7);
            P("longitude_deg", I32(32) * 1e-7);
        }
        if (has(2)) {
            P("course_deg", F(44));
        }
        if (has(3)) {
            P("velocity_m_s", F(48));
        }
        if (has(4)) {
            P("altitude_m", F(36));
        }
        if (has(5)) {
            P("accuracy_m", F(56));
        }
        if (has(6)) {
            P("spd_accuracy_m_s", F(64));
        }
        if (has(7)) {
            P("up_velocity_m_s", F(52));
        }
        if (has(8)) {
            P("alt_accuracy_m", F(60));
        }
        if (has(9)) {
            P("dir_accuracy_deg", F(68));
        }
        if (has(10)) {
            P("major_axis_m", F(76));
            P("minor_axis_m", F(80));
            P("orient_deg", F(84));
        }
        if (has(11)) {
            P("geoid_m", F(40));
        }
        if (has(12)) {
            P("heading_deg", F(100));
            P("heading_accuracy_deg", F(104));
        }
        if (has(13)) {
            P("latency_ms", U16(112));
            // Unsigned subtraction handles the 32-bit millisecond counter rollover.
            P("fix_time_ms", std::uint32_t(U32(8) - U16(112)));
        } else {
            P("fix_time_ms", U32(8));
        }
        if (has(14)) {
            P("diff_age_s", F(108));
        }
        if (B(121) >= 2) {
            P("hdg_sol", B(122));
            if (has(15)) {
                P("baseline_m", F(124));
                P("baseline_accuracy_m", F(128));
            }
        }
        // DOP fields have no corresponding ENB bits in the specification.
        P("hdop", F(88));
        P("pdop", F(92));
        P("vdop", F(96));
        break;
    }
    }
}

void header(std::ostream& out, const Columns& c) {
    for (std::size_t i = 0; i < c.size(); ++i) out << (i ? "," : "") << c[i];
    out << '\n';
}

void row(std::ostream& out, const Columns& c, const Record& r) {
    for (std::size_t i = 0; i < c.size(); ++i) {
        if (i) out << ',';
        auto it = r.find(c[i]);
        if (it != r.end()) out << it->second;
    }
    out << '\n';
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " input.bin output_prefix\n";
        return 1;
    }
    std::ifstream input(argv[1], std::ios::binary);
    if (!input) {
        std::cerr << "Cannot open input\n";
        return 1;
    }
    Bytes b((std::istreambuf_iterator<char>(input)), {});
    if (input.bad()) {
        std::cerr << "Input read failed\n";
        return 1;
    }
    std::string prefix = argv[2];
    if (prefix.size() >= 4 && prefix.substr(prefix.size() - 4) == ".csv") {
        prefix.erase(prefix.size() - 4);
    }
    const std::map<std::uint8_t, std::string> types = {
        {0x10, "euler"},
        {0x11, "quaternion"},
        {0x12, "imu"},
        {0x18, "gnss"},
        {0x14, "fusion"}
    };
    std::map<std::string, std::ofstream> outputs;
    for (const auto& item : types) {
        auto path = prefix + "_" + item.second + ".csv";
        auto& out = outputs[item.second];
        out.open(path);
        if (!out) {
            std::cerr << "Cannot create " << path << '\n';
            return 1;
        }
        header(out, columns.at(item.second));
    }
    std::uint64_t crc_errors = 0, length_errors = 0, skipped = 0, unknown = 0, truncated = 0;
    std::map<std::string, std::uint64_t> counts;
    std::size_t p = 0;
    while (p + 3 <= b.size()) {
        if (b[p] != 0xaa || b[p + 1] != 0x55) {
            ++skipped;
            ++p;
            continue;
        }
        auto len = b[p + 2];
        if (len < 3) {
            ++length_errors;
            ++p;
            continue;
        }
        std::size_t size = std::size_t(len) + 3;
        if (size > b.size() - p) {
            ++truncated;
            ++p;
            continue;
        }
        if (crc16(b, p, p + size - 2) != u16(b, p + size - 2)) {
            ++crc_errors;
            ++p;
            continue;
        }
        auto cmd = b[p + 3];
        auto type = types.find(cmd);
        if (type == types.end()) {
            ++unknown;
            p += size;
            continue;
        }
        if (!valid_length(cmd, len, b, p)) {
            ++length_errors;
            p += size;
            continue;
        }
        Record r;
        decode(cmd, b, p, r);
        row(outputs.at(type->second), columns.at(type->second), r);
        ++counts[type->second];
        p += size;
    }
    skipped += b.size() - p;
    for (auto& item : outputs) {
        item.second.close();
        if (!item.second) {
            std::cerr << "CSV write failed: " << item.first << '\n';
            return 1;
        }
    }
    for (const auto& item : types) {
        std::cout << item.second << ": " << counts[item.second] << " rows\n";
    }
    std::cout << "CRC errors: " << crc_errors << "\nLength/version errors: " << length_errors
              << "\nUnknown commands skipped: " << unknown << "\nTruncated candidates: " << truncated
              << "\nBytes skipped: " << skipped << '\n';
}
