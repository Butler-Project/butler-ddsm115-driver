#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace ddsm115 {

enum class ControlMode : uint8_t {
  IDLE = 0,
  POSITION = 1,
  VELOCITY = 2
};

#pragma pack(push, 1)
struct Status {
  int16_t left_cmd_rpm;
  int16_t left_actual_rpm;
  int16_t right_cmd_rpm;
  int16_t right_actual_rpm;
  int16_t flow_vel_x;
  int16_t flow_vel_y;
  uint8_t flow_quality;
  uint8_t flow_status;
  uint16_t reserved;
};
#pragma pack(pop)

class DDSM115 {
public:
  explicit DDSM115(const std::string &device_path);
  ~DDSM115();

  void close();

  void set_mode(ControlMode mode);
  void set_velocity(int16_t left_rpm, int16_t right_rpm);
  // Optional: void set_position(int16_t left_deg, int16_t right_deg);

  // Polls for new status. Returns true if status was updated.
  // The status is passed by reference.
  bool get_feedback(Status &status);

private:
  int fd_;
  std::string device_path_;

  // Buffer for incoming data
  std::vector<uint8_t> rx_buffer_;
  Status latest_status_;

  void configure_serial();
  void write_packet(uint8_t type, const std::vector<uint8_t> &payload);
  uint8_t crc8(const std::vector<uint8_t> &data);
};

} // namespace ddsm115
