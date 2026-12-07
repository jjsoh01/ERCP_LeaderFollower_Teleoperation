// AL.Robot 6-axis F/T sensor (FTR series, RS485 over USB serial) reader, Linux.
//
// Protocol reconstructed from AL-View (FT6STANDARD251124) by static analysis.
//
// Wire:   1,000,000 bps, 8N1, request/response (PC polls; sensor never streams)
// Frame:  55 | dst | src | len | payload(len) | CRC16 hi | CRC16 lo | AA
//         request : dst = sensor ID (default 0x10), src = 0x01, len = 9
//                   payload = cmd, p0..p3, 4-char ASCII tag
//         CRC16   : over bytes [1 .. end of payload], init 0,
//                   per byte: crc ^= b; 8x { crc = (crc>>1) ^ 0x1021 if crc&1 else crc>>1 }
//                   (right-shift with 0x1021 -- not a standard CRC variant)
// F/T response (34 bytes, cmd 0x0D):
//         [4]=0x0D, [5]=status (bit4 = sensor fail, low nibble = rolling index),
//         [6]=temperature, [7..30] = Fx Fy Fz Tx Ty Tz as float32 little-endian (N, N·m),
//         [31..32]=CRC (big-endian), [33]=0xAA
#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

using Bytes = std::vector<uint8_t>;
using Wrench = std::array<double, 6>;   // Fx Fy Fz [N], Tx Ty Tz [N·m]

constexpr uint8_t FT_HDR = 0x55, FT_TAIL = 0xAA, FT_SRC_PC = 0x01, FT_DEFAULT_ID = 0x10;

struct FTCmd {
  const char* name;
  uint8_t cmd;
  const char* tag;
  int reply_len;   // -1 = unknown
};
// from AL-View. Not exposed on purpose: 0x11 "ZERO" (writes flash), 0x0C "CHBR", 0x15 "WRID"
extern const FTCmd FT_CMDS[];
const FTCmd& ft_cmd(const std::string& name);

uint16_t ft_crc16(const uint8_t* data, size_t n);
Bytes ft_build_request(uint8_t sensor_id, uint8_t cmd, const char* tag,
                       const uint8_t params[4] = nullptr);
// empty string = OK, else the reason
std::string ft_check_reply(const Bytes& buf, uint8_t cmd);

struct FTData {
  bool fail;
  int index;
  int temp;
  Wrench ft;
};
FTData ft_parse(const Bytes& buf);
std::string hex(const Bytes& b);

struct PortInfo {
  std::string device, description, hwid;
  bool usb;
};
std::vector<PortInfo> list_ports();
std::string pick_port(const std::string& port);   // throws Fatal if ambiguous / none

class FTSensor {
 public:
  explicit FTSensor(const std::string& port = "", int sensor_id = FT_DEFAULT_ID,
                    double timeout = 0.02);
  ~FTSensor();
  FTSensor(const FTSensor&) = delete;
  FTSensor& operator=(const FTSensor&) = delete;

  void close();
  Bytes transact(const std::string& name, int resp_len = -1, int sensor_id = -1);
  std::optional<FTData> read_ft();      // one poll; nullopt on error (err++)
  Wrench set_bias(int n = 200);         // software zero (RAM only)
  std::vector<int> scan(int first = 1, int last = 255);

  int id;
  Wrench bias{};
  long err = 0;
  std::string port;

 private:
  int fd_ = -1;
  double timeout_;
  void write_all(const Bytes& b);
  Bytes read_n(size_t n);              // until n bytes or timeout
  size_t in_waiting();
};
